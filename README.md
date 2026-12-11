# Autoterm Air 2D & Flow 5D — ESP32-S3 & Node-RED Bridge

Pont MQTT bidirectionnel entre un **ESP32-S3** (connecté aux bus série des chauffages **Autoterm Air 2D** et **Autoterm Flow 5D**) et **Node-RED** sur **Victron Cerbo GX** (appareils et indicateurs virtuels).
> **Note sur le décodage du protocole :** Les trames et correspondances d'octets ci-dessous ont été établies par rétro-ingénierie (analyse logique et sniffing du bus entre les panneaux de commande et les calculateurs). Bien que fonctionnelles dans cette configuration, certaines interprétations restent partielles ou empiriques et ne sont pas garanties exhaustives selon les révisions de cartes électroniques ou de firmwares Autoterm. À utiliser en connaissance de cause, en conservant les sécurités matérielles d'origine des appareils.

## Architecture du système

```text
[Autoterm Air 2D]  <-- UART 1 (9600 bauds) -->  +----------------+
                                               |   ESP32-S3     | <-- Wi-Fi / MQTT --> [Broker MQTT / Cerbo GX]
[Autoterm Flow 5D] <-- UART 2 (2400 bauds) -->  +----------------+                             |
                                                                                       [Node-RED + UI Victron]
```

## Fonctionnalités

### Autoterm Air 2D (Chauffage à air pulsé)
- **Pilotage** : sélection du mode (`OFF`, `VENT`, `HEAT`) et réglage de la puissance (`1` à `9`).
- **Télémétrie** : phase de fonctionnement (`REPOS`, `PRECHAUFFAGE`, `ALLUMAGE`, `CHAUFFE`, `VENTILATION`, `REFROIDISSEMENT`), température ambiante, température interne, tension batterie et vitesse turbine.

### Autoterm Flow 5D (Chaudière hydronique)
- **Pilotage** : marche/arrêt (`ON` / `OFF`), consigne de température liquide de refroidissement (`30` à `90 °C`) et mode circulation pompe seule (`PUMP_ONLY`).
- **Sécurité anti-conflit** : verrouillage dans le firmware (`canControlFlowPump()`) bloquant toute commande de pompe seule pendant un cycle de chauffe ou de refroidissement, avec priorité automatique à la chaudière au démarrage.
- **Télémétrie** : phase (`OFF`, `PREHEAT_WATER`, `IGNITION`, `HEATING`, `COOLDOWN`, `PUMP_ONLY`), températures sondes (`temp_a`, `temp_b`, `temp_c`), tension batterie, état pompe à eau et pompe carburant.

## Matériel & Câblage

- **Carte** : Waveshare ESP32-S3-RS485-CAN
- **Bus Air 2D** (`HardwareSerial 1`, `9600 8N1`, CRC-16 Modbus Big-Endian) :
  - `TX` : `GPIO 1`
  - `RX` : `GPIO 2`
- **Bus Flow 5D** (`HardwareSerial 2`, `2400 8N1`, CRC-16 Modbus Big-Endian) :
  - `TX (Fil blanc)` : `GPIO 4`
  - `RX (Fil vert)` : `GPIO 5`

## Structure du dépôt

```text
autoterm-cerbo-bridge/
├── README.md
├── .gitignore
├── firmware/
│   └── esp32s3_autoterm_bridge/
│       ├── esp32s3_autoterm_bridge.ino
│       └── secrets.example.h
└── nodered/
    ├── flow5d_flows.json
    └── air2d_flows.json
```
## Protocole Série & Trames Autoterm

Les deux chauffages communiquent via un bus UART TTL asynchrone (`8N1`) avec une structure de trame commune terminée par un **CRC-16 Modbus Big-Endian** :

* **Autoterm Air 2D** : `9600 bauds` (`GPIO 1` TX / `GPIO 2` RX)
* **Autoterm Flow 5D** : `2400 bauds` (`GPIO 4` TX blanc / `GPIO 5` RX vert)

### Structure générale d'une trame

| Octet | Champ | Description |
| :--- | :--- | :--- |
| `0` | **Start** | Toujours `0xAA` |
| `1` | **Device / Type** | `0x03` (commande / requête vers le chauffage) ou `0x04` (réponse du chauffage) |
| `2` | **Length** | Nombre d'octets de données utiles (*payload*) qui suivent l'octet `4` |
| `3` | **Dest / Src** | `0x00` |
| `4` | **Command ID** | Identifiant de la commande ou du registre (`0x01`, `0x02`, `0x03`, `0x0F`, `0x11`, `0x21`, `0x23`...) |
| `5 .. 4+N` | **Payload** | Paramètres de la commande ou données de télémétrie (`N = Length` octets) |
| `5+N` | **CRC High** | Octet de poids fort du CRC-16 Modbus (polynôme `0xA001`, init `0xFFFF`) |
| `6+N` | **CRC Low** | Octet de poids faible du CRC-16 Modbus |

---

### 1. Trames Autoterm Air 2D (9600 bauds)

#### Commandes TX (ESP32 -> Air 2D)

| Action | Trame hexadécimale (hors CRC) | Détails |
| :--- | :--- | :--- |
| **Arrêt (`OFF`)** | `AA 03 00 00 03` | Extinction du brûleur et lancement de la phase de refroidissement |
| **Démarrage Chauffage** | `AA 03 06 00 01 FF FF 04 FF 02 <PWR>` | Mode puissance (`0x04`), `<PWR>` de `0x00` (niv. 1) à `0x08` (niv. 9) |
| **Réglage Puissance** | `AA 03 06 00 02 FF FF 04 FF 02 <PWR>` | Modification à la volée du niveau de puissance (`0x00` à `0x08`) |
| **Ventilation (`VENT`)** | `AA 03 03 00 23 00 1E <PWR>` | Ventilation seule sans combustion (`<PWR>` de `0x00` à `0x09`) |
| **Polling statut (`0x0F`)** | `AA 03 00 00 0F` | Demande de la trame complète de télémétrie (26 octets en réponse) |
| **Polling panneau (`0x02`)** | `AA 03 00 00 02` | Interrogation périodique des réglages actifs |
| **Keep-alive (`0x11`)** | `AA 03 01 00 11 16` | Maintien de la présence du panneau de commande sur le bus |

#### Décodage télémétrie `0x0F` RX (Air 2D -> ESP32, 26 octets)

| Octet(s) | Paramètre | Décodage / Unité |
| :--- | :--- | :--- |
| `5` - `6` | **État / Phase** | `00 01` : `REPOS` • `01 xx` : `PRECHAUFFAGE` • `02 xx` : `ALLUMAGE` • `03 23` : `VENTILATION` • `03 xx` : `CHAUFFE` • `04 00` : `REFROIDISSEMENT` |
| `8` | **Température ambiante** | Valeur entière en `°C` (sonde panneau / entrée d'air) |
| `10` - `11` | **Tension batterie** | Entier 16 bits Big-Endian divisé par `10.0` (`V`) |
| `12` - `13` | **Température échangeur** | Entier 16 bits Big-Endian divisé par `10.0` (`°C`) |
| `16` - `17` | **Vitesse turbine** | Moyenne des octets `16` et `17` (consigne / mesure ventilateur) |

---

### 2. Trames Autoterm Flow 5D (2400 bauds)

#### Commandes TX (ESP32 -> Flow 5D)

| Action | Trame hexadécimale (hors CRC) | Détails |
| :--- | :--- | :--- |
| **Démarrage Chaudière** | `AA 03 02 00 01 00 1E` | Lancement du cycle de chauffe (suivi à `80 ms` par la trame `0x02`) |
| **Consigne Température** | `AA 03 02 00 02 00 <TEMP>` | Température cible du liquide caloporteur (`<TEMP>` de `0x1E` = 30 °C à `0x5A` = 90 °C) |
| **Arrêt Chaudière** | `AA 03 00 00 03` | Arrêt de la combustion et lancement du refroidissement |
| **Pompe seule ON** | `AA 03 02 00 21 00 3C` | Active uniquement la pompe de circulation (registre `0x21`, valeur `0x3C`) |
| **Pompe seule OFF** | `AA 03 02 00 21 00 00` | Coupe la pompe de circulation (autorisé uniquement à l'état `OFF` ou `PUMP_ONLY`) |
| **Polling statut (`0x0F`)** | `AA 03 00 00 0F` | Demande de la trame complète de télémétrie (25 octets en réponse) |
| **Ping / Keep-alive (`0x11`)** | `AA 03 01 00 11 11` | Maintien de session toutes les `2000 ms` |

#### Décodage télémétrie `0x0F` RX (Flow 5D -> ESP32, 25 octets)

| Octet(s) | Paramètre | Décodage / Unité |
| :--- | :--- | :--- |
| `5` - `6` | **État chaudière** | `00 01` : `OFF` • `02 01` : `PREHEAT_WATER` • `02 03` : `IGNITION` • `02 06` : `HEATING` • `03 07` (sans pompe carburant) : `PUMP_ONLY` • `01 00` / `03 04` / `04 xx` : `COOLDOWN` |
| `7` | **Code erreur** | `0` = Aucun défaut |
| `8` | **Température A (`temp_a`)** | Sonde circuit eau (`°C`) |
| `9` | **Température B (`temp_b`)** | Sonde échangeur / retour (`°C`) |
| `11` | **Tension batterie** | Valeur divisée par `10.0` (`V`) |
| `12` | **Température C (`temp_c`)** | Sonde interne (`°C`) |
| `14` | **Niveau de puissance** | Puissance modulée actuelle du brûleur |
| `16` | **Ventilateur brûleur** | Signal PWM soufflante |
| `17` | **Pompe à eau** | `> 0` lorsque la pompe de circulation tourne |
| `18` | **Pompe à carburant** | Fréquence / activité pompe doseuse diesel |
| `20` - `21` | **Compteur interne** | Entier 16 bits Big-Endian |
## Topics MQTT

### Air 2D
| Direction | Topic | Payload | Description |
| :--- | :--- | :--- | :--- |
| Cmd | `autoterm/cmd/mode` | `OFF`, `VENT`, `HEAT` (`0`/`1`/`2`) | Mode de fonctionnement |
| Cmd | `autoterm/cmd/power` | `1` .. `9` | Niveau de puissance / ventilation |
| State | `autoterm/state/mode` | `REPOS`, `CHAUFFE`, ... | Phase courante |
| State | `autoterm/state/power` | `1` .. `9` | Puissance active |
| State | `autoterm/state/telemetry` | JSON | Températures, tension, turbine |

### Flow 5D
| Direction | Topic | Payload | Description |
| :--- | :--- | :--- | :--- |
| Cmd | `flow5d/cmd/power` | `ON` / `OFF` (`1` / `0`) | Démarrage / arrêt chaudière |
| Cmd | `flow5d/cmd/temp` | `30` .. `90` | Consigne température LDR (°C) |
| Cmd | `flow5d/cmd/pump` | `ON` / `OFF` (`1` / `0`) | Forçage pompe seule (si chaudière à l'arrêt) |
| State | `flow5d/state/power` | `ON` / `OFF` | État logique chaudière |
| State | `flow5d/state/temp` | `30` .. `90` | Consigne active (°C) |
| State | `flow5d/state/telemetry` | JSON | Phase, sondes `temp_a/b/c`, tension, pompes |

## Installation

1. **Firmware ESP32-S3** :
   - Copier `firmware/esp32s3_autoterm_bridge/secrets.example.h` vers `secrets.h`.
   - Renseigner vos identifiants Wi-Fi et l'adresse IP du broker MQTT dans `secrets.h`.
   - Dépendances Arduino : `WiFi`, `PubSubClient`.
   - Compiler et téléverser sur l'ESP32-S3.
2. **Node-RED (Cerbo GX)** :
   - Importer les fichiers JSON du dossier `nodered/` dans Node-RED.
   - Vérifier la configuration du nœud broker MQTT (`localhost:1883`).