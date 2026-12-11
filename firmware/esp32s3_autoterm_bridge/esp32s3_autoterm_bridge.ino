#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <string.h>
#include "secrets.h"

// Topics MQTT - Air 2D
static const char* TOPIC_AIR_CMD_MODE    = "autoterm/cmd/mode";
static const char* TOPIC_AIR_CMD_POWER   = "autoterm/cmd/power";
static const char* TOPIC_AIR_STATE_MODE  = "autoterm/state/mode";
static const char* TOPIC_AIR_STATE_POWER = "autoterm/state/power";
static const char* TOPIC_AIR_STATE_TELEM = "autoterm/state/telemetry";

// Topics MQTT - Flow 5D
static const char* TOPIC_FLOW_CMD_POWER   = "flow5d/cmd/power";
static const char* TOPIC_FLOW_CMD_TEMP    = "flow5d/cmd/temp";
static const char* TOPIC_FLOW_CMD_PUMP    = "flow5d/cmd/pump";
static const char* TOPIC_FLOW_STATE_POWER = "flow5d/state/power";
static const char* TOPIC_FLOW_STATE_TEMP  = "flow5d/state/temp";
static const char* TOPIC_FLOW_STATE_TELEM = "flow5d/state/telemetry";

// Trames pompe seule Flow 5D (registre 0x21, CRC-16 Modbus Big-Endian)
static const uint8_t FLOW_PUMP_ON_PAYLOAD[]  = { 0xAA, 0x03, 0x02, 0x00, 0x21, 0x00, 0x3C };
static const uint8_t FLOW_PUMP_OFF_PAYLOAD[] = { 0xAA, 0x03, 0x02, 0x00, 0x21, 0x00, 0x00 };

// --- Bus Série 1 : Autoterm Air 2D (9600 bauds) ---
HardwareSerial Air2DBus(1);
static const int      PIN_AIR_TX   = 1;
static const int      PIN_AIR_RX   = 2;
static const uint32_t AIR_BAUD     = 9600;
static const uint32_t AIR_GAP_MS   = 25;
static const uint32_t AIR_POLL_MS  = 2000;

// --- Bus Série 2 : Autoterm Flow 5D (2400 bauds, IO4 = WHITE TX, IO5 = GREEN RX) ---
HardwareSerial Flow5DBus(2);
static const int      PIN_FLOW_TX_WHITE = 4;
static const int      PIN_FLOW_RX_GREEN = 5;
static const uint32_t FLOW_BAUD         = 2400;
static const uint32_t FLOW_GAP_MS       = 150;
static const uint32_t FLOW_POLL_0F_MS   = 6000;
static const uint32_t FLOW_PING_11_MS   = 2000;

enum HeaterMode {
  MODE_OFF = 0,
  MODE_VENT = 1,
  MODE_HEAT = 2
};

// État Air 2D
static HeaterMode airActiveMode = MODE_OFF;
static uint8_t    airPowerLevel = 1; // 1..9

// État Flow 5D
static bool       flowIsOn            = false;
static bool       flowPumpOnlyOn      = false;
static bool       flowWaterPumpActive = false;
static uint8_t    flowTargetTempC     = 60;   // 30..90 °C
static char       flowLastState[20]   = "OFF";
static const uint8_t FLOW_HEAT_PARAM  = 0x1E;
static const uint8_t FLOW_PING_BYTE   = 0x11;

WiFiClient espClient;
PubSubClient mqttClient(espClient);

// --- CRC-16 Modbus (poly 0xA001, init 0xFFFF, big-endian) ---
uint16_t calcModbusCrc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

void appendCrc(uint8_t* frame, size_t payloadLen) {
  uint16_t crc = calcModbusCrc16(frame, payloadLen);
  frame[payloadLen]     = static_cast<uint8_t>((crc >> 8) & 0xFF);
  frame[payloadLen + 1] = static_cast<uint8_t>(crc & 0xFF);
}

bool isFrameCrcValid(const uint8_t* frame, size_t totalLen) {
  if (totalLen < 4) return false;
  uint16_t crc = calcModbusCrc16(frame, totalLen - 2);
  uint8_t hi = static_cast<uint8_t>((crc >> 8) & 0xFF);
  uint8_t lo = static_cast<uint8_t>(crc & 0xFF);
  return (frame[totalLen - 2] == hi) && (frame[totalLen - 1] == lo);
}

void printHex(const char* prefix, const uint8_t* data, size_t len) {
  Serial.printf("[%8lu ms] %-11s (%2u o.) : ", millis(), prefix, static_cast<unsigned>(len));
  for (size_t i = 0; i < len; i++) {
    Serial.printf("%02X", data[i]);
    if (i + 1 < len) Serial.print(" ");
  }
  Serial.println();
}

// ============================================================================
// Fonctions Autoterm Air 2D
// ============================================================================
void sendAirFrame(const char* label, const uint8_t* frame, size_t len, bool quiet = false) {
  Air2DBus.write(frame, len);
  Air2DBus.flush();
  if (!quiet) {
    printHex(label, frame, len);
  }
}

uint8_t levelToPowerByte(uint8_t level1to9) {
  if (level1to9 <= 1) return 0x00;
  if (level1to9 >= 9) return 0x08;
  return static_cast<uint8_t>(level1to9 - 1);
}

void sendAirStopCmd() {
  uint8_t frame[7] = {0xAA, 0x03, 0x00, 0x00, 0x03, 0x00, 0x00};
  appendCrc(frame, 5);
  sendAirFrame("AIR_OFF", frame, sizeof(frame));
}

void sendAirVentCmd(uint8_t level1to9) {
  uint8_t pByte = levelToPowerByte(level1to9);
  if (pByte > 0x09) pByte = 0x09;
  uint8_t frame[10] = {0xAA, 0x03, 0x03, 0x00, 0x23, 0x00, 0x1E, pByte, 0x00, 0x00};
  appendCrc(frame, 8);
  sendAirFrame("AIR_VENT", frame, sizeof(frame));
}

void sendAirHeatSettingsCmd(uint8_t cmdByte, uint8_t level1to9, const char* label) {
  uint8_t pByte = levelToPowerByte(level1to9);
  uint8_t frame[13] = {
    0xAA, 0x03, 0x06, 0x00, cmdByte, 0xFF, 0xFF, 0x04, 0xFF, 0x02, pByte, 0x00, 0x00
  };
  appendCrc(frame, 11);
  sendAirFrame(label, frame, sizeof(frame));
}

void publishAirPowerState() {
  if (!mqttClient.connected()) return;
  char buf[4];
  snprintf(buf, sizeof(buf), "%u", airPowerLevel);
  mqttClient.publish(TOPIC_AIR_STATE_POWER, buf, true);
}

void publishAirModeState(const char* modeStr) {
  if (!mqttClient.connected()) return;
  mqttClient.publish(TOPIC_AIR_STATE_MODE, modeStr, true);
}

void onAirModeChange() {
  Serial.print("[AIR STATE] Mode=");
  if (airActiveMode == MODE_OFF) {
    Serial.println("OFF");
    sendAirStopCmd();
    publishAirModeState("OFF");
  } else if (airActiveMode == MODE_VENT) {
    Serial.printf("VENT | niv=%u\n", airPowerLevel);
    sendAirVentCmd(airPowerLevel);
    publishAirModeState("VENT");
  } else {
    Serial.printf("HEAT (start) | niv=%u\n", airPowerLevel);
    sendAirHeatSettingsCmd(0x01, airPowerLevel, "AIR_HEAT");
    publishAirModeState("HEAT");
  }
  publishAirPowerState();
}

void onAirPowerChange() {
  Serial.printf("[AIR STATE] Power niv=%u\n", airPowerLevel);
  if (airActiveMode == MODE_VENT) {
    sendAirVentCmd(airPowerLevel);
  } else if (airActiveMode == MODE_HEAT) {
    sendAirHeatSettingsCmd(0x02, airPowerLevel, "AIR_SET_02");
  }
  publishAirPowerState();
}

const char* decodeAirPhase(uint8_t e1, uint8_t e2) {
  if (e1 == 0x00 && e2 == 0x01) return "REPOS";
  if (e1 == 0x01) return "PRECHAUFFAGE";
  if (e1 == 0x02) return "ALLUMAGE";
  if (e1 == 0x03 && e2 == 0x23) return "VENTILATION";
  if (e1 == 0x03) return "CHAUFFE";
  if (e1 == 0x04 && e2 == 0x00) return "REFROIDISSEMENT";
  return "AUTRE";
}

void decodeAndPublishAirTelemetry0F(const uint8_t* f, size_t len) {
  if (len != 26 || f[3] != 0x00 || f[4] != 0x0F) return;

  const char* phase = decodeAirPhase(f[5], f[6]);
  int tempAmb = f[8];
  float volt = ((static_cast<uint16_t>(f[10]) << 8) | f[11]) / 10.0f;
  float tempInt = ((static_cast<uint16_t>(f[12]) << 8) | f[13]) / 10.0f;
  uint8_t fanA = f[16];
  uint8_t fanB = f[17];
  int turbine = (static_cast<int>(fanA) + static_cast<int>(fanB)) / 2;

  Serial.printf("  -> AIR STATUT : %s (0x%02X 0x%02X) | Amb: %d C | Int: %.1f C | Batt: %.1f V | Turbine: %d\n",
                phase, f[5], f[6], tempAmb, tempInt, volt, turbine);

  if (mqttClient.connected()) {
    mqttClient.publish(TOPIC_AIR_STATE_MODE, phase, true);

    char payload[240];
    snprintf(
      payload,
      sizeof(payload),
      "{\"phase\":\"%s\",\"err\":0,\"temp_amb\":%d,\"temp_int\":%.1f,\"batt_v\":%.1f,\"turbine\":%d,\"turbine_a\":%u,\"turbine_b\":%u,\"power\":%u}",
      phase, tempAmb, tempInt, volt, turbine, fanA, fanB, airPowerLevel
    );
    mqttClient.publish(TOPIC_AIR_STATE_TELEM, payload, false);
  }
}

void handleAirRxFrame(const uint8_t* rxBuf, size_t rxLen) {
  bool crcOk = isFrameCrcValid(rxBuf, rxLen);
  printHex(crcOk ? "AIR_RX_OK" : "AIR_RX_CRC", rxBuf, rxLen);
  if (crcOk) {
    decodeAndPublishAirTelemetry0F(rxBuf, rxLen);
  }
}

// ============================================================================
// Fonctions Autoterm Flow 5D
// ============================================================================
void sendFlowPayload(const char* tag, const uint8_t* payload, size_t lenPayload, bool quiet = false) {
  uint8_t frame[32];
  if (lenPayload + 2 > sizeof(frame)) return;

  memcpy(frame, payload, lenPayload);
  appendCrc(frame, lenPayload);

  if (!quiet) {
    printHex(tag, frame, lenPayload + 2);
  }

  Flow5DBus.write(frame, lenPayload + 2);
  Flow5DBus.flush();
}

void publishFlowStates() {
  if (!mqttClient.connected()) return;
  mqttClient.publish(TOPIC_FLOW_STATE_POWER, flowIsOn ? "ON" : "OFF", true);
  char tBuf[8];
  snprintf(tBuf, sizeof(tBuf), "%u", flowTargetTempC);
  mqttClient.publish(TOPIC_FLOW_STATE_TEMP, tBuf, true);
}

bool canControlFlowPump() {
  if (flowIsOn) return false;
  if (strcmp(flowLastState, "OFF") != 0 && strcmp(flowLastState, "PUMP_ONLY") != 0) {
    return false;
  }
  return true;
}

void sendFlowPoll0F(bool quiet = true) {
  uint8_t pkt[] = { 0xAA, 0x03, 0x00, 0x00, 0x0F };
  sendFlowPayload("FLOW_POLL", pkt, sizeof(pkt), quiet);
}

void sendFlowPing11(bool quiet = true) {
  uint8_t pkt[] = { 0xAA, 0x03, 0x01, 0x00, 0x11, FLOW_PING_BYTE };
  sendFlowPayload("FLOW_PING", pkt, sizeof(pkt), quiet);
}

void sendFlowSetTemp02(uint8_t tempC) {
  if (tempC < 30) tempC = 30;
  if (tempC > 90) tempC = 90;
  flowTargetTempC = tempC;
  uint8_t pkt[] = { 0xAA, 0x03, 0x02, 0x00, 0x02, 0x00, flowTargetTempC };
  sendFlowPayload("FLOW_SET02", pkt, sizeof(pkt), false);
  publishFlowStates();
}

void sendFlowStart01(uint8_t tempC) {
  if (tempC < 30) tempC = 30;
  if (tempC > 90) tempC = 90;

  // Priorité chaudière : désactive l'état logique de pompe seule avant démarrage
  flowIsOn = true;
  flowPumpOnlyOn = false;

  uint8_t pkt01[] = { 0xAA, 0x03, 0x02, 0x00, 0x01, 0x00, FLOW_HEAT_PARAM };
  sendFlowPayload("FLOW_ST01", pkt01, sizeof(pkt01), false);
  delay(80);
  sendFlowSetTemp02(tempC);
  publishFlowStates();
}

void sendFlowStop03() {
  flowIsOn = false;
  flowPumpOnlyOn = false;
  uint8_t pkt[] = { 0xAA, 0x03, 0x00, 0x00, 0x03 };
  sendFlowPayload("FLOW_STOP03", pkt, sizeof(pkt), false);
  publishFlowStates();
}

void sendFlowPumpCmd(bool enable) {
  if (!canControlFlowPump()) {
    if (!enable) {
      flowPumpOnlyOn = false;
    }
    Serial.printf("[FLOW] Commande pompe seule (%s) BLOQUEE : cycle/refroidissement actif (etat=%s)\n",
                  enable ? "ON" : "OFF", flowLastState);
    return;
  }

  flowPumpOnlyOn = enable;
  if (enable) {
    Serial.println("[FLOW] Commande pompe seule : ON");
    sendFlowPayload("FLOW_PUMP_ON", FLOW_PUMP_ON_PAYLOAD, sizeof(FLOW_PUMP_ON_PAYLOAD), false);
  } else {
    Serial.println("[FLOW] Commande pompe seule : OFF");
    sendFlowPayload("FLOW_PUMP_OFF", FLOW_PUMP_OFF_PAYLOAD, sizeof(FLOW_PUMP_OFF_PAYLOAD), false);
  }
}

const char* decodeFlowStateLabel(uint8_t s1, uint8_t s2, uint8_t waterPump, uint8_t fuelPump) {
  if (s1 == 0x00 && s2 == 0x01) return "OFF";
  if (s1 == 0x02 && s2 == 0x01) return "PREHEAT_WATER";
  if (s1 == 0x02 && s2 == 0x03) return "IGNITION";
  if (s1 == 0x02 && s2 == 0x06) return "HEATING";
  if (s1 == 0x03 && s2 == 0x07 && fuelPump == 0 && (waterPump > 0 || flowPumpOnlyOn)) {
    return "PUMP_ONLY";
  }
  if ((s1 == 0x01 && s2 == 0x00) || (s1 == 0x03 && s2 == 0x04) || s1 == 0x04) {
    return "COOLDOWN";
  }
  return "OTHER";
}

void decodeAndPublishFlowTelemetry0F(uint32_t now, const uint8_t* b, size_t len) {
  if (len < 25 || b[0] != 0xAA || b[4] != 0x0F) return;

  uint8_t  errCode   = b[7];
  uint8_t  tempA     = b[8];
  uint8_t  tempB     = b[9];
  float    battV     = b[11] / 10.0f;
  uint8_t  tempC     = b[12];
  uint8_t  powerLvl  = b[14];
  uint8_t  fanPwm    = b[16];
  uint8_t  waterPump = b[17];
  uint8_t  fuelPump  = b[18];
  uint16_t counterW  = (static_cast<uint16_t>(b[20]) << 8) | b[21];
  const char* stateLbl = decodeFlowStateLabel(b[5], b[6], waterPump, fuelPump);

  strlcpy(flowLastState, stateLbl, sizeof(flowLastState));
  flowWaterPumpActive = (waterPump > 0);

  if (strcmp(stateLbl, "PUMP_ONLY") == 0) {
    flowPumpOnlyOn = true;
    flowIsOn = false;
  } else if (strcmp(stateLbl, "OFF") == 0) {
    flowIsOn = false;
    if (waterPump == 0) {
      flowPumpOnlyOn = false;
    }
  } else {
    flowIsOn = (strcmp(stateLbl, "COOLDOWN") != 0);
    flowPumpOnlyOn = false;
  }

  Serial.printf("[%8lu ms] 0x0F | State=%02X %02X (%s) Err=%u | TA=%uC TB=%uC TC=%uC | Batt=%.1fV | Pwr=%u Fan=0x%02X Water=0x%02X Fuel=0x%02X Cnt=%u\n",
                now, b[5], b[6], stateLbl, errCode, tempA, tempB, tempC, battV, powerLvl, fanPwm, waterPump, fuelPump, counterW);

  if (mqttClient.connected()) {
    char payload[280];
    snprintf(
      payload,
      sizeof(payload),
      "{\"state_hex\":\"%02X%02X\",\"state\":\"%s\",\"err\":%u,\"temp_a\":%u,\"temp_b\":%u,\"temp_c\":%u,\"target_temp\":%u,\"batt_v\":%.1f,\"pwr\":%u,\"fan\":%u,\"water\":%u,\"fuel\":%u,\"cnt\":%u}",
      b[5], b[6], stateLbl, errCode, tempA, tempB, tempC, flowTargetTempC, battV, powerLvl, fanPwm, waterPump, fuelPump, counterW
    );
    mqttClient.publish(TOPIC_FLOW_STATE_TELEM, payload, false);
  }
}

void handleFlowRxFrame(uint32_t now, const uint8_t* buf, size_t len) {
  if (len < 4) return;
  bool crcOk = isFrameCrcValid(buf, len);

  if (len == 25 && buf[0] == 0xAA && buf[4] == 0x0F && crcOk) {
    decodeAndPublishFlowTelemetry0F(now, buf, len);
    return;
  }

  printHex(crcOk ? "FLOW_RX_OK" : "FLOW_RX_CRC", buf, len);
}

// ============================================================================
// MQTT & Moniteur Série
// ============================================================================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length);
  for (unsigned int i = 0; i < length; i++) {
    msg += static_cast<char>(payload[i]);
  }
  msg.trim();

  Serial.printf("[MQTT] %s -> %s\n", topic, msg.c_str());
  String tStr(topic);

  // Commandes Air 2D
  if (tStr == TOPIC_AIR_CMD_MODE) {
    if (msg.equalsIgnoreCase("off") || msg.equalsIgnoreCase("arret") || msg == "0") {
      airActiveMode = MODE_OFF;
      onAirModeChange();
    } else if (msg.equalsIgnoreCase("vent") || msg.equalsIgnoreCase("ventilation") || msg == "1") {
      airActiveMode = MODE_VENT;
      onAirModeChange();
    } else if (msg.equalsIgnoreCase("heat") || msg.equalsIgnoreCase("chauffage") || msg == "2") {
      airActiveMode = MODE_HEAT;
      onAirModeChange();
    }
  } else if (tStr == TOPIC_AIR_CMD_POWER) {
    int val = msg.toInt();
    if (val >= 1 && val <= 9) {
      airPowerLevel = static_cast<uint8_t>(val);
      onAirPowerChange();
    }
  }
  // Commandes Flow 5D
  else if (tStr == TOPIC_FLOW_CMD_POWER) {
    if (msg.equalsIgnoreCase("on") || msg.equalsIgnoreCase("start") || msg.equalsIgnoreCase("heat") || msg == "1") {
      sendFlowStart01(flowTargetTempC);
    } else if (msg.equalsIgnoreCase("off") || msg.equalsIgnoreCase("stop") || msg == "0") {
      sendFlowStop03();
    }
  } else if (tStr == TOPIC_FLOW_CMD_TEMP) {
    int tempC = msg.toInt();
    if (tempC >= 30 && tempC <= 90) {
      if (flowIsOn) {
        sendFlowSetTemp02(static_cast<uint8_t>(tempC));
      } else {
        flowTargetTempC = static_cast<uint8_t>(tempC);
        publishFlowStates();
      }
    }
  } else if (tStr == TOPIC_FLOW_CMD_PUMP) {
    if (msg.equalsIgnoreCase("on") || msg.equalsIgnoreCase("start") || msg.equalsIgnoreCase("true") || msg == "1") {
      sendFlowPumpCmd(true);
    } else if (msg.equalsIgnoreCase("off") || msg.equalsIgnoreCase("stop") || msg.equalsIgnoreCase("false") || msg == "0") {
      sendFlowPumpCmd(false);
    }
  }
}

void ensureWiFiAndMqtt() {
  if (WiFi.status() != WL_CONNECTED) {
    static uint32_t lastWifiMs = 0;
    if (millis() - lastWifiMs >= 5000) {
      lastWifiMs = millis();
      Serial.println("[WIFI] Reconnexion en cours...");
    }
    return;
  }

  if (!mqttClient.connected()) {
    static uint32_t lastMqttMs = 0;
    if (millis() - lastMqttMs >= 3000) {
      lastMqttMs = millis();
      Serial.print("[MQTT] Connexion au broker... ");
      if (mqttClient.connect(MQTT_CLIENT_ID)) {
        Serial.println("OK");
        mqttClient.subscribe(TOPIC_AIR_CMD_MODE);
        mqttClient.subscribe(TOPIC_AIR_CMD_POWER);
        mqttClient.subscribe(TOPIC_FLOW_CMD_POWER);
        mqttClient.subscribe(TOPIC_FLOW_CMD_TEMP);
        mqttClient.subscribe(TOPIC_FLOW_CMD_PUMP);
        publishAirPowerState();
        publishFlowStates();
      } else {
        Serial.printf("echec rc=%d\n", mqttClient.state());
      }
    }
  }
}

void processSerialLine(const String& line) {
  String s = line;
  s.trim();
  if (s.length() == 0) return;

  String low = s;
  low.toLowerCase();

  if (low.startsWith("fstart")) {
    int t = (low.length() > 6) ? low.substring(6).toInt() : static_cast<int>(flowTargetTempC);
    sendFlowStart01(static_cast<uint8_t>(t));
  } else if (low.startsWith("fset ")) {
    int t = low.substring(5).toInt();
    sendFlowSetTemp02(static_cast<uint8_t>(t));
  } else if (low == "fstop") {
    sendFlowStop03();
  } else if (low == "fpump on" || low == "fpump 1") {
    sendFlowPumpCmd(true);
  } else if (low == "fpump off" || low == "fpump 0") {
    sendFlowPumpCmd(false);
  } else if (low == "fpoll") {
    sendFlowPoll0F(false);
  } else if (s.length() == 1) {
    char c = s.charAt(0);
    if (c == 'o' || c == 'O') {
      airActiveMode = MODE_OFF;
      onAirModeChange();
    } else if (c == 'v' || c == 'V') {
      airActiveMode = MODE_VENT;
      onAirModeChange();
    } else if (c == 'c' || c == 'C') {
      airActiveMode = MODE_HEAT;
      onAirModeChange();
    } else if (c == '+') {
      if (airPowerLevel < 9) {
        airPowerLevel++;
        onAirPowerChange();
      }
    } else if (c == '-') {
      if (airPowerLevel > 1) {
        airPowerLevel--;
        onAirPowerChange();
      }
    }
  }
}

void processSerial() {
  static String serialLine;
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      processSerialLine(serialLine);
      serialLine = "";
    } else if (c != '\r') {
      serialLine += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  Air2DBus.begin(AIR_BAUD, SERIAL_8N1, PIN_AIR_RX, PIN_AIR_TX, false);
  Flow5DBus.begin(FLOW_BAUD, SERIAL_8N1, PIN_FLOW_RX_GREEN, PIN_FLOW_TX_WHITE, false);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setBufferSize(512);
  mqttClient.setCallback(mqttCallback);

  Serial.println("=== ESP32-S3 Air 2D + Flow 5D MQTT pret ===");
  Serial.println("Air 2D : 'o' arret | 'v' vent | 'c' chauffe | '+'/'-' niveau 1..9");
  Serial.println("Flow 5D: 'fstart [30..90]' | 'fset [30..90]' | 'fstop' | 'fpump on/off' | 'fpoll'");
}

void loop() {
  const uint32_t now = millis();

  ensureWiFiAndMqtt();
  mqttClient.loop();
  processSerial();

  // --- Polling périodique Air 2D ---
  static uint32_t lastAirPollMs = 0;
  static uint8_t  airPollStep   = 0;
  if (now - lastAirPollMs >= AIR_POLL_MS) {
    lastAirPollMs = now;
    uint8_t frame[10];
    if (airPollStep % 3 == 0) {
      memcpy(frame, "\xAA\x03\x00\x00\x02", 5);
      appendCrc(frame, 5);
      sendAirFrame("AIR_TX_02", frame, 7, true);
    } else if (airPollStep % 3 == 1) {
      memcpy(frame, "\xAA\x03\x00\x00\x0F", 5);
      appendCrc(frame, 5);
      sendAirFrame("AIR_TX_0F", frame, 7, true);
    } else {
      memcpy(frame, "\xAA\x03\x01\x00\x11\x16", 6);
      appendCrc(frame, 6);
      sendAirFrame("AIR_TX_11", frame, 8, true);
    }
    airPollStep++;
  }

  // --- Polling & Ping périodiques Flow 5D ---
  static uint32_t lastFlowPoll0F = 0;
  static uint32_t lastFlowPing11 = 0;
  if (now - lastFlowPoll0F >= FLOW_POLL_0F_MS) {
    lastFlowPoll0F = now;
    sendFlowPoll0F(true);
  }
  if (now - lastFlowPing11 >= FLOW_PING_11_MS) {
    lastFlowPing11 = now;
    sendFlowPing11(true);
  }

  // --- Réception Air 2D ---
  static uint8_t  airRxBuf[64];
  static size_t   airRxLen = 0;
  static uint32_t airLastByteMs = 0;

  while (Air2DBus.available() > 0) {
    uint8_t b = static_cast<uint8_t>(Air2DBus.read());
    if (airRxLen < sizeof(airRxBuf)) {
      airRxBuf[airRxLen++] = b;
    }
    airLastByteMs = now;
  }

  if (airRxLen > 0 && (now - airLastByteMs >= AIR_GAP_MS)) {
    handleAirRxFrame(airRxBuf, airRxLen);
    airRxLen = 0;
  }

  // --- Réception Flow 5D (avec gestion trame 25 B 0x0F) ---
  static uint8_t  flowRxBuf[256];
  static size_t   flowRxLen = 0;
  static uint32_t flowLastByteMs = 0;
  static uint32_t flowFrameStartMs = 0;

  while (Flow5DBus.available() > 0) {
    uint8_t b = static_cast<uint8_t>(Flow5DBus.read());
    if (flowRxLen == 0 && b != 0xAA) {
      continue;
    }
    if (flowRxLen == 0) {
      flowFrameStartMs = now;
    }
    if (flowRxLen < sizeof(flowRxBuf)) {
      flowRxBuf[flowRxLen++] = b;
    }
    flowLastByteMs = now;
  }

  bool is0F = (flowRxLen >= 5 && flowRxBuf[0] == 0xAA && flowRxBuf[4] == 0x0F);
  bool flowFrameReady = false;
  if (flowRxLen > 0) {
    if (is0F) {
      if (flowRxLen >= 25 || (now - flowFrameStartMs >= 350)) {
        flowFrameReady = true;
      }
    } else if (now - flowLastByteMs >= FLOW_GAP_MS) {
      flowFrameReady = true;
    }
  }

  if (flowFrameReady) {
    handleFlowRxFrame(now, flowRxBuf, flowRxLen);
    flowRxLen = 0;
  }
}