// ================================================================
// main.ino  -  ESP32-S3: FreeRTOS + MPU6500 + HMC5883L +
//              NEO-M8N GPS + BLE OBD2 + TFLite Micro
//
// Arhitectura FreeRTOS:
//   Core 1: taskIMU (50Hz) + taskInfer (2Hz / 0.2Hz)
//   Core 0: taskBLE + taskGPS + taskDash
//
// Fisiere necesare in acelasi folder:
//   tflite_engine.h, feature_extractor.h, driving_style.h
//   gps_compass.h, rtos_tasks.h
//   driving_model_data.h, wear_model_data.h, model_params.h
//
// Library-uri necesare:
//   - TFLiteMicro_ArduinoESP32S3  (ZIP GitHub j-siderius)
//   - TinyGPS++                   (Library Manager)
//   - ESP32 BLE Arduino           (inclusa in board package)
// ================================================================
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include "tflite_engine.h"
#include "feature_extractor.h"
#include "driving_style.h"
#include "gps_compass.h"
#include "wear_model.h"
#include "rtos_tasks.h"

// ── Config ───────────────────────────────────────────────────────
#define IMU_SDA           8
#define IMU_SCL           9
#define IMU_ADDR          0x68
#define TARGET_NAME       "OBD2-SIM"
#define SERVICE_UUID       BLEUUID((uint16_t)0xFFE0)
#define CHARACTERISTIC_UUID BLEUUID((uint16_t)0xFFE1)

// ── Obiecte globale (declarate extern in rtos_tasks.h) ───────────
TFLiteEngine         engine;
FeatureExtractor     extractor;
DrivingStyleAnalyzer styleAnalyzer;
GpsManager           gpsManager;
HMC5883L             compass;
PhysicalWearModel    wearModel;

// ── Date partajate ───────────────────────────────────────────────
OBD2Data      gObd       = {800.f, 0.f, 85.f, 20.f, 5.f, 15.f, 10.f, false};
GpsData       gGps       = {};
CompassData   gCompass   = {};
DrivingResult gDriving   = {0, "NORMAL", 0.f, {1,0,0,0}};
WearResult    gWear      = {0,0,0,0,"OK"};
PhysicalWear  gPhysWear  = {0,0,0,0,"OK",0,0,0};
bool          gObdFresh  = false;
bool          gBleConnected = false;
uint32_t      evtCount[4] = {0,0,0,0};
volatile float gImuAx    = 0.f;

// ── Mutex handles ────────────────────────────────────────────────
SemaphoreHandle_t xMutexObd;
SemaphoreHandle_t xMutexGps;
SemaphoreHandle_t xMutexStyle;

// ── BLE state ────────────────────────────────────────────────────
BLEAddress  *pServerAddr = nullptr;
bool         doConnect   = false;
BLEClient   *pClient     = nullptr;
BLERemoteCharacteristic *pRemoteChar = nullptr;

// ── BLE: parsare JSON OBD2 ───────────────────────────────────────
static int parseJson(const String &js, const String &key) {
  String s = "\"" + key + "\":";
  int i = js.indexOf(s); if (i < 0) return -1;
  int st = i + s.length();
  int en = js.indexOf(',', st);
  if (en < 0) en = js.indexOf('}', st);
  return js.substring(st, en).toInt();
}

void onOBD2(BLERemoteCharacteristic*, uint8_t *d, size_t len, bool) {
  char buf[160];
  memcpy(buf, d, min(len, (size_t)159));
  buf[min(len, (size_t)159)] = 0;
  String js = buf;

  int rpm  = parseJson(js, "rpm"); if (rpm < 0) return;
  int spd  = parseJson(js, "spd");
  int clt  = parseJson(js, "clt");
  int load = parseJson(js, "load");
  int maf  = parseJson(js, "maf");

  if (xSemaphoreTake(xMutexObd, pdMS_TO_TICKS(5)) == pdTRUE) {
    gObd = {(float)rpm, (float)spd, (float)clt,
            (float)load, (float)max(maf,0), 15.f, 10.f, true};
    gObdFresh = true;
    xSemaphoreGive(xMutexObd);
  }

  styleAnalyzer.updateObd((float)rpm);
}

// ── BLE helpers ──────────────────────────────────────────────────
class ScanCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if ((dev.haveName() && dev.getName() == TARGET_NAME) ||
        (dev.haveServiceUUID() && dev.isAdvertisingService(SERVICE_UUID))) {
      dev.getScan()->stop();
      pServerAddr = new BLEAddress(dev.getAddress());
      doConnect = true;
    }
  }
};

bool bleConnect() {
  if (pClient) { pClient->disconnect(); delete pClient; pClient = nullptr; }
  pClient = BLEDevice::createClient();
  if (!pClient->connect(*pServerAddr)) return false;
  auto *svc = pClient->getService(SERVICE_UUID);
  if (!svc) { pClient->disconnect(); return false; }
  pRemoteChar = svc->getCharacteristic(CHARACTERISTIC_UUID);
  if (!pRemoteChar) { pClient->disconnect(); return false; }
  if (pRemoteChar->canNotify()) pRemoteChar->registerForNotify(onOBD2);
  gBleConnected = true;
  return true;
}

void bleScan() {
  BLEScan *sc = BLEDevice::getScan();
  sc->setAdvertisedDeviceCallbacks(new ScanCB(), true);
  sc->setActiveScan(true);
  sc->setInterval(100);
  sc->setWindow(99);
  sc->start(5, false);
}

// ── Dashboard ────────────────────────────────────────────────────
void printDashboard() {
  auto bar = [](float v) -> String {
    String s = "[";
    for (int i = 0; i < 10; i++) s += (i < (int)(v*10)) ? "#" : "-";
    return s + "] " + String((int)(v*100)) + "%";
  };

  DrivingResult dr;
  WearResult    wr;
  GpsData       gd;

  if (xSemaphoreTake(xMutexStyle, pdMS_TO_TICKS(10)) == pdTRUE) {
    dr = gDriving; wr = gWear; xSemaphoreGive(xMutexStyle);
  }
  if (xSemaphoreTake(xMutexGps, pdMS_TO_TICKS(10)) == pdTRUE) {
    gd = gGps; xSemaphoreGive(xMutexGps);
  }

  const TripStats &st = styleAnalyzer.stats();

  Serial.println();
  Serial.println("╔═════════════════════════════════════════════════════════╗");
  Serial.println("║     ESP32-S3  MPU6500 + HMC5883L + GPS + TFLite        ║");
  Serial.println("╠═══════════════════════════════╦═════════════════════════╣");
  Serial.printf( "║  TFLite: %-14s %4.0f%%  ║  BLE: %-3s  RPM: %5.0f  ║\n",
    dr.label, dr.confidence*100, gBleConnected?"OK":"---", gObd.rpm);
  Serial.printf( "║  Stil: %-8s  Scor: %3d/100  ║  T: %4.0fC  Load: %3.0f%%  ║\n",
    kStyleLabel[styleAnalyzer.lastStyle()], styleAnalyzer.lastScore(),
    gObd.cTemp, gObd.eLoad);
  Serial.println("╠═══════════════════════════════╩═════════════════════════╣");
  if (gd.valid) {
    Serial.printf("║  GPS: %.5f, %.5f   Sats: %d             ║\n",
      gd.lat, gd.lng, gd.satellites);
    Serial.printf("║  Viteza GPS: %5.1f km/h   Heading: %5.1f deg           ║\n",
      gd.speed_kmh, gd.heading_gps);
  } else {
    Serial.println("║  GPS: astept fix...                                     ║");
  }
  if (gCompass.valid) {
    Serial.printf("║  Busola: %5.1f deg   Mx:%.1f My:%.1f Mz:%.1f uT       ║\n",
      gCompass.heading_mag, gCompass.mx, gCompass.my, gCompass.mz);
  }
  Serial.println("╠═════════════════════════════════════════════════════════╣");
  Serial.printf( "║  Manevre: Accel=%-3lu  Franare=%-3lu  Viraj=%-3lu           ║\n",
    st.harshAccel, st.harshBrake, st.harshCorner);
  Serial.println("╠═════════════════════════════════════════════════════════╣");
  Serial.printf( "║  Suspensie  : %s  ║\n", bar(wr.suspension).c_str());
  Serial.printf( "║  Frane      : %s  ║\n", bar(wr.brakes).c_str());
  Serial.printf( "║  Transmisie : %s  ║\n", bar(wr.drivetrain).c_str());
  Serial.printf( "║  Compozit   : %s  %-8s  ║\n",
    bar(wr.composite).c_str(), wr.severity);
  Serial.println("╠═════════════════════════════════════════════════════════╣");
  // Valori brute model fizic
  PhysicalWear pw;
  if (xSemaphoreTake(xMutexStyle, pdMS_TO_TICKS(10)) == pdTRUE) {
    pw = gPhysWear; xSemaphoreGive(xMutexStyle);
  }
  Serial.printf( "║  [Fizic] BrakeE: %8.1f  ANRRF: %.5f  TH: %.4fh  ║\n",
    pw.brakeEnergyProxy, pw.anrrf, pw.torqueHours);
  Serial.printf( "║  [Fizic] Dist: %.2f km                                 ║\n",
    wearModel.distanceKm());
  Serial.println("╠═════════════════════════════════════════════════════════╣");
  Serial.printf( "║  Buf: %3d/125  Nrm=%lu Vb=%lu Va=%lu Fv=%lu                 ║\n",
    extractor.count(), evtCount[0], evtCount[1], evtCount[2], evtCount[3]);
  Serial.println("╚═════════════════════════════════════════════════════════╝");
}

// ── Setup ────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("=== ESP32-S3 FreeRTOS + MPU6500 + HMC5883L + NEO-M8N + TFLite ===");

  // ── Mutex-uri ────────────────────────────────────────────────
  xMutexObd   = xSemaphoreCreateMutex();
  xMutexGps   = xSemaphoreCreateMutex();
  xMutexStyle = xSemaphoreCreateMutex();

  // ── I2C: MPU6500 + HMC5883L ──────────────────────────────────
  Wire.begin(IMU_SDA, IMU_SCL, 400000);

  // MPU6500 init
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);
  Wire.endTransmission();
  delay(100);
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x1B); Wire.write(0x08);   // GYRO +-500 deg/s
  Wire.endTransmission();
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x1C); Wire.write(0x08);   // ACCEL +-4G
  Wire.endTransmission();
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x1A); Wire.write(0x03);   // DLPF 41Hz
  Wire.endTransmission();
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x75);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)1);
  uint8_t who = Wire.available() ? Wire.read() : 0xFF;
  Serial.printf("[IMU] WHO_AM_I=0x%02X %s\n", who,
    (who==0x70||who==0x71||who==0x73) ? "OK" : "EROARE");

  // HMC5883L init
  compass.begin();

  // ── GPS ──────────────────────────────────────────────────────
  gpsManager.begin();

  // ── TFLite ───────────────────────────────────────────────────
  if (!engine.begin()) Serial.println("[TFLITE] EROARE modele!");
  engine.printMemInfo();

  // ── Stil de condus ───────────────────────────────────────────
  styleAnalyzer.begin(millis());

  // ── BLE ──────────────────────────────────────────────────────
  BLEDevice::init("ESP32S3-TFLite");
  BLEDevice::setPower(ESP_PWR_LVL_P9);
  bleScan();

  // ── Taskuri FreeRTOS ─────────────────────────────────────────
  // Core 1: senzori + inferenta TFLite
  xTaskCreatePinnedToCore(taskIMU,   "IMU",   STACK_IMU,   nullptr, PRIO_IMU,   nullptr, 1);
  xTaskCreatePinnedToCore(taskInfer, "INFER", STACK_INFER, nullptr, PRIO_INFER, nullptr, 1);
  // Core 0: protocol + dashboard
  xTaskCreatePinnedToCore(taskBLE,   "BLE",   STACK_BLE,   nullptr, PRIO_BLE,   nullptr, 0);
  xTaskCreatePinnedToCore(taskGPS,   "GPS",   STACK_GPS,   nullptr, PRIO_GPS,   nullptr, 0);
  xTaskCreatePinnedToCore(taskDash,  "DASH",  STACK_DASH,  nullptr, PRIO_DASH,  nullptr, 0);

  Serial.println("[SYS] Taskuri FreeRTOS pornite.");
}

// ── loop() nu este folosit - FreeRTOS preia controlul ────────────
void loop() {
  vTaskDelete(nullptr);
}
