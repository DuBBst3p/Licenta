// ================================================================
// tflite_engine.h  —  TFLite Micro + GPS pentru ESP32-S3
//
// Library j-siderius expune acelasi API standard TFLite Micro,
// doar precompilat. Include-ul principal ramine:
//   #include <TFLiteMicro_ArduinoESP32S3.h>
// care la randul lui include toate headerele tensorflow/lite/micro/
//
// GPS: NEO-6M / NEO-8M pe Serial2
//   GPS TX -> GPIO 16 (RX2)
//   GPS RX -> GPIO 17 (TX2)  [optional]
//   Library: TinyGPS++ (Library Manager)
// ================================================================
#pragma once

// ── TFLite Micro — prin library-ul j-siderius (precompilat ESP-NN)
#include <TFLiteMicro_ArduinoESP32S3.h>
// Dupa include-ul de mai sus, toate headerele standard sunt disponibile:
// tflite::GetModel, tflite::MicroInterpreter,
// tflite::MicroMutableOpResolver, TFLITE_SCHEMA_VERSION etc.

// ── Model data si parametrii
#include "driving_model_data.h"
#include "wear_model_data.h"
#include "model_params.h"
#include "feature_extractor.h"

// ── Arena sizes (model_size * 6 + 4KB padding)
#define DRIVING_ARENA_KB   30
#define WEAR_ARENA_KB      32
#define ARENA_SIZE(kb)     ((kb) * 1024)

// ── Etichete clase driving
static const char* kDrivingLabels[] = {
  "NORMAL", "VIRAJ_BRUSC", "VIRAJ_AGRESIV", "FRANARE_IN_VIRAJ"
};

// ── Structuri rezultate
struct DrivingResult {
  int         event;
  const char* label;
  float       confidence;
  float       scores[4];
};

struct WearResult {
  float       suspension;
  float       brakes;
  float       drivetrain;
  float       composite;
  const char* severity;
};

// ════════════════════════════════════════════════════════════════
// TFLite Engine — API standard TFLite Micro (via j-siderius lib)
// ════════════════════════════════════════════════════════════════
class TFLiteEngine {
public:

  bool begin() {
    if (!_loadDriving()) return false;
    if (!_loadWear())    return false;
    Serial.println("[TFLITE] Ambele modele OK (ESP-NN)");
    return true;
  }

  // ── Driving Events (12 features -> 4 clase softmax) ──────────
  DrivingResult predictDriving(const float raw[N_FEAT_DRIVING]) {
    DrivingResult res = {0, kDrivingLabels[0], 0.f, {0,0,0,0}};

    // Normalizeaza
    float norm[N_FEAT_DRIVING];
    for (int i = 0; i < N_FEAT_DRIVING; i++)
      norm[i] = (raw[i] - kDrivingMean[i]) / kDrivingStd[i];

    // Quantizeaza -> INT8 si copiaza in tensorul de input
    TfLiteTensor *in = _drvInterp->input(0);
    for (int i = 0; i < N_FEAT_DRIVING; i++) {
      int q = (int)roundf(norm[i] / in->params.scale) + in->params.zero_point;
      in->data.int8[i] = (int8_t)constrain(q, -128, 127);
    }

    if (_drvInterp->Invoke() != kTfLiteOk) {
      Serial.println("[TFLITE] Driving invoke FAILED"); return res;
    }

    TfLiteTensor *out = _drvInterp->output(0);
    float best = -1e9f;
    for (int i = 0; i < 4; i++) {
      res.scores[i] = (out->data.int8[i] - out->params.zero_point)
                      * out->params.scale;
      if (res.scores[i] > best) { best = res.scores[i]; res.event = i; }
    }
    res.confidence = best;
    res.label = kDrivingLabels[res.event];
    return res;
  }

  // ── Wear Estimator (10 features -> 3 scoruri sigmoid) ────────
  WearResult predictWear(const float raw[N_FEAT_WEAR]) {
    WearResult res = {0, 0, 0, 0, "OK"};

    float norm[N_FEAT_WEAR];
    for (int i = 0; i < N_FEAT_WEAR; i++)
      norm[i] = (raw[i] - kWearMean[i]) / kWearStd[i];

    TfLiteTensor *in = _wearInterp->input(0);
    for (int i = 0; i < N_FEAT_WEAR; i++) {
      int q = (int)roundf(norm[i] / in->params.scale) + in->params.zero_point;
      in->data.int8[i] = (int8_t)constrain(q, -128, 127);
    }

    if (_wearInterp->Invoke() != kTfLiteOk) {
      Serial.println("[TFLITE] Wear invoke FAILED"); return res;
    }

    TfLiteTensor *out = _wearInterp->output(0);
    res.suspension = constrain((out->data.int8[0] - out->params.zero_point)
                               * out->params.scale, 0.f, 1.f);
    res.brakes     = constrain((out->data.int8[1] - out->params.zero_point)
                               * out->params.scale, 0.f, 1.f);
    res.drivetrain = constrain((out->data.int8[2] - out->params.zero_point)
                               * out->params.scale, 0.f, 1.f);
    res.composite  = 0.40f*res.suspension + 0.35f*res.brakes + 0.25f*res.drivetrain;

    if      (res.composite >= 0.75f) res.severity = "CRITIC";
    else if (res.composite >= 0.50f) res.severity = "RIDICAT";
    else if (res.composite >= 0.30f) res.severity = "MODERAT";
    else                             res.severity = "OK";
    return res;
  }

  void printMemInfo() {
    Serial.printf("[TFLITE] Heap liber: %lu KB\n", ESP.getFreeHeap() / 1024);
    if (_drvInterp)
      Serial.printf("[TFLITE] Arena driving folosit: %d bytes\n",
                    (int)_drvInterp->arena_used_bytes());
    if (_wearInterp)
      Serial.printf("[TFLITE] Arena wear folosit:    %d bytes\n",
                    (int)_wearInterp->arena_used_bytes());
  }

private:
  // ── Op Resolvers — doar ops reale din modele ─────────────────
  // Driving: FULLY_CONNECTED + SOFTMAX  (2 ops)
  // Wear:    FULLY_CONNECTED + LOGISTIC (2 ops)
  // <N> = numarul maxim de ops inregistrate — trebuie sa fie >= ops adaugate
  tflite::MicroMutableOpResolver<3> _drvResolver;   // FC + Softmax + Quantize
  tflite::MicroMutableOpResolver<3> _wearResolver;  // FC + Logistic + Quantize

  // ── Arene statice (fara heap fragmentation) ──────────────────
  alignas(16) uint8_t _drvArena[ARENA_SIZE(DRIVING_ARENA_KB)];
  alignas(16) uint8_t _wearArena[ARENA_SIZE(WEAR_ARENA_KB)];

  // ── Interpretoare statice (placement new) ────────────────────
  alignas(8) uint8_t _drvInterpBuf[sizeof(tflite::MicroInterpreter)];
  alignas(8) uint8_t _wearInterpBuf[sizeof(tflite::MicroInterpreter)];

  tflite::MicroInterpreter *_drvInterp  = nullptr;
  tflite::MicroInterpreter *_wearInterp = nullptr;

  bool _loadDriving() {
    const tflite::Model *model = tflite::GetModel(g_driving_model);
    if (model->version() != TFLITE_SCHEMA_VERSION) {
      Serial.println("[TFLITE] Schema mismatch (driving)"); return false;
    }
    _drvResolver.AddQuantize();
    _drvResolver.AddFullyConnected();
    _drvResolver.AddSoftmax();
    _drvInterp = new (_drvInterpBuf) tflite::MicroInterpreter(
      model, _drvResolver, _drvArena, ARENA_SIZE(DRIVING_ARENA_KB));
    if (_drvInterp->AllocateTensors() != kTfLiteOk) {
      Serial.println("[TFLITE] AllocateTensors FAILED (driving)");
      Serial.println("[TFLITE] Incearca sa maresti DRIVING_ARENA_KB");
      return false;
    }
    Serial.printf("[TFLITE] Driving OK — arena: %d bytes\n",
                  (int)_drvInterp->arena_used_bytes());
    return true;
  }

  bool _loadWear() {
    const tflite::Model *model = tflite::GetModel(g_wear_model);
    if (model->version() != TFLITE_SCHEMA_VERSION) {
      Serial.println("[TFLITE] Schema mismatch (wear)"); return false;
    }
    _wearResolver.AddQuantize();
    _wearResolver.AddFullyConnected();
    _wearResolver.AddLogistic();
    _wearInterp = new (_wearInterpBuf) tflite::MicroInterpreter(
      model, _wearResolver, _wearArena, ARENA_SIZE(WEAR_ARENA_KB));
    if (_wearInterp->AllocateTensors() != kTfLiteOk) {
      Serial.println("[TFLITE] AllocateTensors FAILED (wear)");
      Serial.println("[TFLITE] Incearca sa maresti WEAR_ARENA_KB");
      return false;
    }
    Serial.printf("[TFLITE] Wear OK — arena: %d bytes\n",
                  (int)_wearInterp->arena_used_bytes());
    return true;
  }
};
