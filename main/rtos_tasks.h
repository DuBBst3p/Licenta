// ================================================================
// rtos_tasks.h  -  Definitii taskuri FreeRTOS si date partajate
//
// Arhitectura taskuri:
//
//  Core 0 (Protocol):
//   - taskBLE     : scan, connect, reconnect, parsare OBD2
//   - taskGPS     : citire Serial2, parsare NMEA TinyGPS++
//   - taskDash    : serial dashboard + raport stil @ 2s / 30s
//
//  Core 1 (Senzori + Inferenta):
//   - taskIMU     : citire MPU6500 + HMC5883L @ 50Hz
//                   -> styleAnalyzer (50Hz direct)
//                   -> extractor.push (25Hz dupa decimare)
//   - taskInfer   : TFLite driving @ 2Hz + wear @ 0.2Hz
//
// Sincronizare:
//   - xMutexObd   : protejeaza gObd (scrisa din taskBLE, citita din taskInfer)
//   - xMutexGps   : protejeaza gGps (scrisa din taskGPS, citita din taskDash)
//   - xMutexImu   : protejeaza gImuRaw (scrisa din taskIMU, citita din taskInfer)
//   - xMutexStyle : protejeaza gDriving, gWear (scrise din taskInfer, citite din taskDash)
// ================================================================
#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

#include "tflite_engine.h"
#include "feature_extractor.h"
#include "driving_style.h"
#include "gps_compass.h"
#include "wear_model.h"

// ── Stack sizes (words = 4 bytes fiecare) ───────────────────────
#define STACK_IMU       4096
#define STACK_INFER     8192   // TFLite are nevoie de mai mult stack
#define STACK_BLE       4096
#define STACK_GPS       3072
#define STACK_DASH      3072

// ── Prioritati taskuri ───────────────────────────────────────────
// Mai mare = prioritate mai mare in FreeRTOS
#define PRIO_IMU        5      // cel mai critic - timing strict 50Hz
#define PRIO_INFER      3
#define PRIO_BLE        4
#define PRIO_GPS        3
#define PRIO_DASH       1

// ── Obiecte globale partajate ────────────────────────────────────
extern TFLiteEngine         engine;
extern FeatureExtractor     extractor;
extern DrivingStyleAnalyzer styleAnalyzer;
extern GpsManager           gpsManager;
extern HMC5883L             compass;
extern PhysicalWearModel    wearModel;

// ── Date partajate intre taskuri ─────────────────────────────────
extern OBD2Data      gObd;
extern GpsData       gGps;
extern CompassData   gCompass;
extern DrivingResult gDriving;
extern WearResult    gWear;
extern PhysicalWear  gPhysWear;

extern bool          gObdFresh;
extern bool          gBleConnected;
extern uint32_t      evtCount[4];
extern volatile float gImuAx;   // ax longitudinal curent [G], actualizat in taskIMU

// ── Mutex handles ────────────────────────────────────────────────
extern SemaphoreHandle_t xMutexObd;
extern SemaphoreHandle_t xMutexGps;
extern SemaphoreHandle_t xMutexStyle;

// ── BLE state (accesat din taskBLE) ──────────────────────────────
extern BLEAddress  *pServerAddr;
extern bool         doConnect;
extern BLEClient   *pClient;
extern BLERemoteCharacteristic *pRemoteChar;

// ── Declaratii functii BLE (implementate in main.ino) ────────────
bool  bleConnect();
void  bleScan();

// ════════════════════════════════════════════════════════════════
// TASK: IMU (Core 1, 50Hz)
// Citeste MPU6500 si HMC5883L, alimenteaza styleAnalyzer
// si FeatureExtractor (cu decimare 50->25Hz)
// ════════════════════════════════════════════════════════════════
void taskIMU(void *pvParams) {
  const TickType_t period = pdMS_TO_TICKS(1000 / 50);  // 20ms = 50Hz
  TickType_t       lastWake = xTaskGetTickCount();

  int   decimCnt = 0;

  for (;;) {
    // Citire MPU6500 — 14 bytes de la 0x3B
    Wire.beginTransmission(0x68);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)0x68, (uint8_t)14);

    if (Wire.available() == 14) {
      int16_t ax_r = (Wire.read()<<8)|Wire.read();
      int16_t ay_r = (Wire.read()<<8)|Wire.read();
      int16_t az_r = (Wire.read()<<8)|Wire.read();
      Wire.read(); Wire.read();  // temperatura
      Wire.read(); Wire.read();  // gx
      Wire.read(); Wire.read();  // gy
      int16_t gz_r = (Wire.read()<<8)|Wire.read();

      float ax = ax_r / 8192.0f;
      float ay = ay_r / 8192.0f;
      float az = az_r / 8192.0f;
      float gz = gz_r / 65.5f;   // deg/s

      // Actualizeaza ax global pentru modelul de uzura frane
      gImuAx = ax;

      // ── StyleAnalyzer la 50Hz (fara decimare) ──────────────
      styleAnalyzer.updateImu(ax, ay, millis());

      // ── Decimare 50Hz -> 25Hz pentru FeatureExtractor ──────
      if (++decimCnt >= 2) {
        decimCnt = 0;

        LevinSample s;
        s.ax = ax; s.ay = ay; s.az = az;

        // Citire HMC5883L — date reale de magnetometru
        CompassData cd;
        if (compass.read(cd)) {
          s.mx = cd.mx;
          s.my = cd.my;
          s.mz = cd.mz;   // feature_extractor calculeaza d(mz)/dt * IMU_HZ = yaw real
          // Actualizeaza starea globala compass
          gCompass = cd;
        } else {
          // Fallback: integram gz daca HMC nu are date noi
          static float headingFallback = 0.f;
          headingFallback += gz * (1.f / IMU_HZ);
          s.mx = 0.f; s.my = 0.f;
          s.mz = headingFallback * 0.001f;
        }

        extractor.push(s);

        // ── Model fizic uzura: actualizeaza RMS vibratie verticala
        float speedNow = 0.f;
        if (xSemaphoreTake(xMutexObd, pdMS_TO_TICKS(2)) == pdTRUE) {
          speedNow = gObd.speed;
          xSemaphoreGive(xMutexObd);
        }
        wearModel.updateImu(az, speedNow, millis());
      }
    }

    // Sleep exact pana la urmatoarea perioada (jitter minim)
    vTaskDelayUntil(&lastWake, period);
  }
}

// ════════════════════════════════════════════════════════════════
// TASK: Inferenta TFLite (Core 1)
// Driving @ 2Hz + Wear @ 0.2Hz
// ════════════════════════════════════════════════════════════════
void taskInfer(void *pvParams) {
  TickType_t lastDriving = xTaskGetTickCount();
  TickType_t lastWear    = xTaskGetTickCount();

  for (;;) {
    TickType_t now = xTaskGetTickCount();

    // ── Driving Events @ 2Hz (500ms) ───────────────────────────
    if ((now - lastDriving) >= pdMS_TO_TICKS(500)) {
      lastDriving = now;
      float feat[N_FEAT_DRIVING];
      if (extractor.extractDriving(feat)) {
        DrivingResult dr = engine.predictDriving(feat);

        if (xSemaphoreTake(xMutexStyle, pdMS_TO_TICKS(10)) == pdTRUE) {
          gDriving = dr;
          evtCount[dr.event]++;
          xSemaphoreGive(xMutexStyle);
        }

        extractor.registerEvent(dr.event);
        styleAnalyzer.updateTFLite(dr.event);

        if (dr.event != 0)
          Serial.printf("[EVT] %-20s  %.0f%%\n", dr.label, dr.confidence * 100);
      }
    }

    // ── Model fizic uzura @ 2Hz (in sync cu OBD2) ──────────────
    if ((now - lastWear) >= pdMS_TO_TICKS(500)) {
      lastWear = now;

      OBD2Data obdCopy;
      if (xSemaphoreTake(xMutexObd, pdMS_TO_TICKS(10)) == pdTRUE) {
        obdCopy = gObd;
        xSemaphoreGive(xMutexObd);
      }

      if (obdCopy.valid) {
        // ax longitudinal din ultima inferenta driving (feat[0] = mean ax)
        // Folosim gDriving.scores ca proxy sau citim direct din styleAnalyzer
        // Cel mai simplu: trimitem ax din IMU via styleAnalyzer
        // wearModel.updateObd primeste ax din ultima citire IMU
        // Stocam ax curent in gImuAx (adaugat mai jos)
        wearModel.updateObd(
          gImuAx,           // ax longitudinal [G] — actualizat in taskIMU
          obdCopy.speed,
          obdCopy.rpm,
          obdCopy.eLoad,
          millis()
        );
      }

      // Calculeaza si publica uzura fizica
      PhysicalWear pw = wearModel.compute();
      if (xSemaphoreTake(xMutexStyle, pdMS_TO_TICKS(10)) == pdTRUE) {
        gPhysWear = pw;
        // Compatibilitate cu dashboard existent: copiem in WearResult
        gWear.suspension = pw.suspension;
        gWear.brakes     = pw.brakes;
        gWear.drivetrain = pw.drivetrain;
        gWear.composite  = pw.composite;
        gWear.severity   = pw.severity;
        xSemaphoreGive(xMutexStyle);
      }

      // Debug la fiecare 10s (20 cicluri × 500ms)
      static int _wearDbgCnt = 0;
      if (++_wearDbgCnt >= 20) {
        _wearDbgCnt = 0;
        wearModel.printDebug();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(50));  // yield
  }
}

// ════════════════════════════════════════════════════════════════
// TASK: GPS (Core 0)
// Parseaza NMEA de la NEO-M8N, actualizeaza gGps
// ════════════════════════════════════════════════════════════════
void taskGPS(void *pvParams) {
  for (;;) {
    gpsManager.update();  // non-blocking, consuma bytes disponibili

    // Actualizeaza datele globale la 1Hz
    static TickType_t lastRead = 0;
    TickType_t now = xTaskGetTickCount();
    if ((now - lastRead) >= pdMS_TO_TICKS(1000)) {
      lastRead = now;
      GpsData gd = gpsManager.read();
      if (xSemaphoreTake(xMutexGps, pdMS_TO_TICKS(10)) == pdTRUE) {
        gGps = gd;
        // Viteza GPS mai precisa decat OBD2 — actualizeaza
        if (gd.valid && gd.speed_kmh > 0) {
          if (xSemaphoreTake(xMutexObd, pdMS_TO_TICKS(5)) == pdTRUE) {
            gObd.speed = gd.speed_kmh;
            xSemaphoreGive(xMutexObd);
          }
        }
        xSemaphoreGive(xMutexGps);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));  // 10ms yield - GPS are date la ~100ms
  }
}

// ════════════════════════════════════════════════════════════════
// TASK: BLE (Core 0)
// Scan, connect, reconnect
// ════════════════════════════════════════════════════════════════
void taskBLE(void *pvParams) {
  for (;;) {
    if (doConnect) {
      doConnect = false;
      if (bleConnect()) Serial.println("[BLE] Conectat!");
      else { vTaskDelay(pdMS_TO_TICKS(2000)); bleScan(); }
    }

    if (gBleConnected && pClient && !pClient->isConnected()) {
      Serial.println("[BLE] Conexiune pierduta. Rescan...");
      gBleConnected = false;
      pRemoteChar = nullptr;
      vTaskDelay(pdMS_TO_TICKS(500));
      bleScan();
    }

    if (!gBleConnected && !doConnect) {
      static TickType_t lastScan = 0;
      TickType_t now = xTaskGetTickCount();
      if ((now - lastScan) > pdMS_TO_TICKS(7000)) {
        lastScan = now;
        bleScan();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ════════════════════════════════════════════════════════════════
// TASK: Dashboard (Core 0, prioritate minima)
// ════════════════════════════════════════════════════════════════
extern void printDashboard();  // implementata in main.ino

void taskDash(void *pvParams) {
  TickType_t lastDash = xTaskGetTickCount();

  for (;;) {
    TickType_t now = xTaskGetTickCount();

    // Dashboard @ 2s
    if ((now - lastDash) >= pdMS_TO_TICKS(2000)) {
      lastDash = now;
      printDashboard();
    }

    // Raport stil de condus @ 30s
    styleAnalyzer.checkReport(millis());

    vTaskDelay(pdMS_TO_TICKS(500));
  }
}
