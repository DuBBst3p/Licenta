// =====================================================================
// ESP-WROOM-32 — OBD2 Reader (ELM327 via BT Classic SPP) + BLE Server
// =====================================================================
//
// Arhitectura:
//   [ELM327 BT Classic] <--SPP-- [ESP-WROOM-32] --BLE Notify--> [ESP32-S3]
//
// Librarii necesare (Board Manager: esp32 by Espressif >= 2.0.x):
//   - BluetoothSerial  (built-in in esp32 core)
//   - BLEDevice        (built-in in esp32 core)
//
// IMPORTANT: In Arduino IDE, Tools > Partition Scheme
//            alege "Minimal SPIFFS (1.9MB APP...)" sau orice schema cu
//            suficient spatiu pentru ambele stive BT Classic + BLE.
//            Schema implicita "Default" este de obicei suficienta.
//
// =====================================================================

#include "BluetoothSerial.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ── Configuratie BT Classic (catre ELM327) ──────────────────────────
// Numele exact asa cum apare ELM327-ul tau in lista Bluetooth.
// Cele mai comune variante:
#define ELM327_BT_NAME   "OBDBLE"      // schimba daca al tau e diferit
// Alternativ, poti specifica adresa MAC daca o stii:
 uint8_t ELM327_ADDR[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};

// ── Configuratie BLE (catre ESP32-S3) ───────────────────────────────
#define BLE_DEVICE_NAME     "OBD2-SIM"
#define SERVICE_UUID        BLEUUID((uint16_t)0xFFE0)
#define CHARACTERISTIC_UUID BLEUUID((uint16_t)0xFFE1)

// ── Intervale ───────────────────────────────────────────────────────
#define OBD_POLL_INTERVAL_MS   500   // cat de des interogam ELM327
#define BT_CONNECT_RETRY_MS   5000   // retry BT Classic daca se pierde

// ── PID-uri OBD Mode 01 interogati ──────────────────────────────────
// Adauga sau elimina dupa nevoie
struct OBDParam {
  const char *cmd;   // comanda AT/PID trimisa catre ELM327
  const char *key;   // cheia din JSON
};

// Comenzi trimise in ordine, round-robin
static const OBDParam PIDS[] = {
  { "010C\r", "rpm"   },   // Engine RPM
  { "010D\r", "spd"   },   // Vehicle Speed
  { "0105\r", "clt"   },   // Coolant Temp
  { "0111\r", "thr"   },   // Throttle Position
  { "012F\r", "fuel"  },   // Fuel Tank Level
  { "0110\r", "maf"   },   // MAF Air Flow Rate
  { "0104\r", "load"  },   // Calculated Engine Load
};
static const int NUM_PIDS = sizeof(PIDS) / sizeof(PIDS[0]);

// ── Stare globala ────────────────────────────────────────────────────
BluetoothSerial BTClassic;         // conexiune catre ELM327
BLECharacteristic *pCharacteristic = nullptr;
bool               bleClientConnected = false;
bool               elmConnected       = false;
unsigned long      lastPollMs         = 0;
unsigned long      lastRetryMs        = 0;
int                pidIndex           = 0;

// Valorile curente (actualizate pe masura ce vin raspunsuri)
int val_rpm  = 0, val_spd = 0, val_clt  = 0;
int val_thr  = 0, val_fuel= 0, val_maf  = 0, val_load = 0;

// ── BLE Callbacks ────────────────────────────────────────────────────
class WroomBLEServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pSrv) override {
    bleClientConnected = true;
    Serial.println("[BLE] Client S3 conectat!");
    BLEDevice::stopAdvertising();
  }
  void onDisconnect(BLEServer *pSrv) override {
    bleClientConnected = false;
    Serial.println("[BLE] Client S3 deconectat. Repornim advertising...");
    delay(300);
    BLEDevice::startAdvertising();
  }
};

// ── Initializare BLE ─────────────────────────────────────────────────
void initBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setPower(ESP_PWR_LVL_P9);

  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new WroomBLEServerCallbacks());

  BLEService *pService = pServer->createService(SERVICE_UUID);
  pCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pCharacteristic->addDescriptor(new BLE2902());
  pCharacteristic->setValue("{}");
  pService->start();

  BLEAdvertising *pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setMinPreferred(0x06);
  pAdv->setMaxPreferred(0x12);
  BLEAdvertisementData scanResp;
  scanResp.setName(BLE_DEVICE_NAME);
  pAdv->setScanResponseData(scanResp);
  BLEDevice::startAdvertising();

  Serial.println("[BLE] Advertising ca '" BLE_DEVICE_NAME "' ...");
}

// ── Conectare la ELM327 via BT Classic ──────────────────────────────
bool connectToELM() {
  Serial.printf("[BT] Caut ELM327 cu numele '%s'...\n", ELM327_BT_NAME);
  bool ok = BTClassic.connect(ELM327_BT_NAME);
  // Daca vrei sa te conectezi prin adresa MAC, inlocuieste cu:
  // bool ok = BTClassic.connect(ELM327_ADDR);
  if (!ok) {
    Serial.println("[BT] Conectare esuata.");
    return false;
  }
  Serial.println("[BT] Conectat la ELM327!");
  initELM();
  return true;
}

// ── Secventa de initializare ELM327 ─────────────────────────────────
void initELM() {
  Serial.println("[ELM] Initializare...");
  sendATCmd("ATZ\r",    2000);  // reset
  sendATCmd("ATE0\r",    500);  // echo off
  sendATCmd("ATL0\r",    500);  // linefeed off
  sendATCmd("ATS0\r",    500);  // spaces off (mai usor de parseuit)
  sendATCmd("ATH0\r",    500);  // headers off
  sendATCmd("ATSP0\r",   500);  // auto protocol
  Serial.println("[ELM] Initializare completa.");
}

// ── Trimite comanda AT si asteapta raspuns ───────────────────────────
String sendATCmd(const char *cmd, unsigned long timeoutMs) {
  // Golim buffer-ul de intrare
  while (BTClassic.available()) BTClassic.read();

  BTClassic.print(cmd);

  String resp = "";
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    while (BTClassic.available()) {
      char c = BTClassic.read();
      resp += c;
      // ELM327 termina raspunsul cu '>'
      if (c == '>') goto done;
    }
    delay(1);
  }
done:
  resp.trim();
  return resp;
}

// ── Parseaza raspuns hex ELM327 pentru un PID dat ────────────────────
// Returneaza valoarea calculata sau -1 daca eroare/no data
int parseOBDResponse(const String &resp, const char *key) {
  // Raspunsul valid arata ca: "410C1A2B" (fara spatii, headers off)
  // Verificam ca nu e eroare
  if (resp.length() == 0)            return -1;
  if (resp.indexOf("NO DATA") >= 0)  return -1;
  if (resp.indexOf("ERROR")   >= 0)  return -1;
  if (resp.indexOf("UNABLE")  >= 0)  return -1;

  // Extragem octetii de date (sarim primii 4 caractere = "41XX")
  if (resp.length() < 6) return -1;
  String data = resp;
  data.trim();
  // Eliminam orice caractere non-hex
  String hex = "";
  for (char c : data) {
    if (isxdigit(c)) hex += c;
  }
  if (hex.length() < 4) return -1;

  // Primii 4 hex = header raspuns (41 + PID), restul = date
  // Byte A = hex[4..5], Byte B = hex[6..7] (daca exista)
  int A = -1, B = -1;
  if (hex.length() >= 6) A = strtol(hex.substring(4, 6).c_str(), nullptr, 16);
  if (hex.length() >= 8) B = strtol(hex.substring(6, 8).c_str(), nullptr, 16);

  // Calcule conform standardului OBD-II SAE J1979
  if      (strcmp(key, "rpm")  == 0 && A >= 0 && B >= 0) return ((A * 256 + B) / 4);
  else if (strcmp(key, "spd")  == 0 && A >= 0)            return A;
  else if (strcmp(key, "clt")  == 0 && A >= 0)            return (A - 40);
  else if (strcmp(key, "thr")  == 0 && A >= 0)            return (A * 100 / 255);
  else if (strcmp(key, "fuel") == 0 && A >= 0)            return (A * 100 / 255);
  else if (strcmp(key, "maf")  == 0 && A >= 0 && B >= 0) return ((A * 256 + B) / 100);
  else if (strcmp(key, "load") == 0 && A >= 0)            return (A * 100 / 255);

  return -1;
}

// ── Actualizeaza valoarea unui parametru ────────────────────────────
void updateValue(const char *key, int val) {
  if (val < 0) return;  // ignora erori
  if      (strcmp(key, "rpm")  == 0) val_rpm  = val;
  else if (strcmp(key, "spd")  == 0) val_spd  = val;
  else if (strcmp(key, "clt")  == 0) val_clt  = val;
  else if (strcmp(key, "thr")  == 0) val_thr  = val;
  else if (strcmp(key, "fuel") == 0) val_fuel = val;
  else if (strcmp(key, "maf")  == 0) val_maf  = val;
  else if (strcmp(key, "load") == 0) val_load = val;
}

// ── Construieste si trimite JSON via BLE ─────────────────────────────
void publishBLE() {
  char payload[128];
  snprintf(payload, sizeof(payload),
    "{\"rpm\":%d,\"spd\":%d,\"clt\":%d,\"thr\":%d,\"fuel\":%d,\"maf\":%d,\"load\":%d}",
    val_rpm, val_spd, val_clt, val_thr, val_fuel, val_maf, val_load
  );
  pCharacteristic->setValue(payload);
  pCharacteristic->notify();
  Serial.print("[BLE TX] ");
  Serial.println(payload);
}

// ── SETUP ────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("=== OBD2 Reader — ESP-WROOM-32 ===");
  Serial.println("Mode: ELM327 BT Classic -> BLE -> ESP32-S3");

  // Pornire BLE intai (nu blocheaza)
  initBLE();

  // Pornire BT Classic (SPP client)
  BTClassic.begin("ESP-OBD-CLIENT", true);  // true = mod client
  Serial.println("[BT] BT Classic pornit in mod client.");

  // Prima incercare de conectare la ELM327
  elmConnected = connectToELM();
}

// ── LOOP ─────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── Reconectare BT Classic daca e pierduta ──────────────────────
  if (!elmConnected || !BTClassic.connected()) {
    elmConnected = false;
    if (now - lastRetryMs >= BT_CONNECT_RETRY_MS) {
      lastRetryMs = now;
      Serial.println("[BT] Incerc reconectarea la ELM327...");
      elmConnected = connectToELM();
    }
    // Cat timp nu suntem conectati la ELM, nu facem nimic altceva
    delay(100);
    return;
  }

  // ── Pollingul OBD (round-robin pe PID-uri) ──────────────────────
  if (now - lastPollMs >= OBD_POLL_INTERVAL_MS) {
    lastPollMs = now;

    const OBDParam &p = PIDS[pidIndex];
    String resp = sendATCmd(p.cmd, 200);

    Serial.printf("[OBD] PID %s -> raw: %s\n", p.key, resp.c_str());

    int val = parseOBDResponse(resp, p.key);
    updateValue(p.key, val);

    // Dupa ce am completat un ciclu complet de PID-uri, trimitem BLE
    pidIndex++;
    if (pidIndex >= NUM_PIDS) {
      pidIndex = 0;
      if (bleClientConnected) {
        publishBLE();
      } else {
        Serial.println("[BLE] Niciun client S3 conectat, asteptam...");
      }
    }
  }
}
