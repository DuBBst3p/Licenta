// ================================================================
// driving_style.h  —  Detectare manevre bruste + stil de condus
//
// Detecteaza in timp real (din date IMU brute):
//   • Acceleratie brusca   → ax > prag    (longitudinal pozitiv)
//   • Franare brusca       → ax < -prag   (longitudinal negativ)
//   • Viraj brusc          → ay > prag    (lateral)
//
// Acumuleaza per trip si calculeaza un scor 0-100:
//   0-35  → ECO
//   36-65 → NORMAL
//   66-100→ AGRESIV
//
// Pragurile pot fi ajustate in fusion_config.h sau direct mai jos.
// ================================================================
#pragma once
#include <Arduino.h>
#include "fusion_config.h"

// ── Praguri detectie manevre (G) ─────────────────────────────────
// Ajusteaza dupa masina si sensibilitatea dorita
#ifndef ACCEL_HARSH_G
  #define ACCEL_HARSH_G      0.25f   // acceleratie brusca [G]
#endif
#ifndef BRAKE_HARSH_G
  #define BRAKE_HARSH_G      0.30f   // franare brusca [G] (valoare pozitiva, ax va fi negativ)
#endif
#ifndef CORNER_HARSH_G
  #define CORNER_HARSH_G     0.45f   // viraj brusc [G]
#endif

// Durata minima intre doua evenimente de acelasi tip (ms)
// Evita numararea multipla a aceluiasi eveniment
#define EVENT_COOLDOWN_MS    1500

// Interval raportare stil de condus (ms) — 30s pt. verificare
#define STYLE_REPORT_INTERVAL_MS  30000UL

// ── Structura statistici trip ────────────────────────────────────
struct TripStats {
  uint32_t harshAccel;      // nr. acceleratii bruste detectate
  uint32_t harshBrake;      // nr. franari bruste detectate
  uint32_t harshCorner;     // nr. virajuri bruste detectate

  // Din TFLite (clasa 1/2/3)
  uint32_t tflVirajBrusc;
  uint32_t tflVirajAgresiv;
  uint32_t tflFranareViraj;

  uint32_t totalInferente;  // nr. total inferente driving efectuate

  unsigned long startMs;    // millis() la inceputul trip-ului

  // OBD2 agregat
  float    rpmSumNorm;      // suma rpm/6500 pt. medie
  uint32_t rpmSamples;

  void reset(unsigned long now) {
    harshAccel = harshBrake = harshCorner = 0;
    tflVirajBrusc = tflVirajAgresiv = tflFranareViraj = 0;
    totalInferente = 0;
    startMs = now;
    rpmSumNorm = 0; rpmSamples = 0;
  }

  unsigned long durationMs(unsigned long now) const {
    return now - startMs;
  }

  uint32_t totalHarsh() const {
    return harshAccel + harshBrake + harshCorner;
  }

  uint32_t totalTflEvents() const {
    return tflVirajBrusc + tflVirajAgresiv + tflFranareViraj;
  }
};

// ── Clase stil de condus ─────────────────────────────────────────
enum DrivingStyle { STYLE_ECO = 0, STYLE_NORMAL, STYLE_AGRESIV };

static const char* kStyleLabel[] = { "ECO", "NORMAL", "AGRESIV" };
static const char* kStyleEmoji[] = { "🌿", "🚗", "🔥" };  // pt. Serial UTF8

// ── Clasa principala ─────────────────────────────────────────────
class DrivingStyleAnalyzer {
public:
  DrivingStyleAnalyzer() {
    _lastAccelTs  = 0;
    _lastBrakeTs  = 0;
    _lastCornerTs = 0;
    _lastReportTs = 0;
    _lastScore    = 0;
    _lastStyle    = STYLE_ECO;
    _stats.reset(0);
  }

  void begin(unsigned long now) {
    _stats.reset(now);
    _lastReportTs = now;
    Serial.println("[STYLE] Analyzer pornit. Raportare la fiecare 30s.");
  }

  // ── Apelat la fiecare esantion IMU brut (50Hz sau 25Hz) ──────
  // ax, ay in G, direct din MPU6500 (fara filtrare complementara)
  // Returneaza true daca s-a detectat un eveniment NOU
  bool updateImu(float ax, float ay, unsigned long now) {
    bool evt = false;

    // Acceleratie brusca: ax pozitiv (tracțiune)
    if (ax > ACCEL_HARSH_G && (now - _lastAccelTs) > EVENT_COOLDOWN_MS) {
      _lastAccelTs = now;
      _stats.harshAccel++;
      evt = true;
      Serial.printf("[STYLE] ⚡ ACCELERATIE BRUSCA  ax=%.3fG  (total: %lu)\n",
                    ax, _stats.harshAccel);
    }

    // Franare brusca: ax negativ (deceleratie)
    if (ax < -BRAKE_HARSH_G && (now - _lastBrakeTs) > EVENT_COOLDOWN_MS) {
      _lastBrakeTs = now;
      _stats.harshBrake++;
      evt = true;
      Serial.printf("[STYLE] 🛑 FRANARE BRUSCA      ax=%.3fG  (total: %lu)\n",
                    ax, _stats.harshBrake);
    }

    // Viraj brusc: ay (lateral) depaseste pragul
    if (fabsf(ay) > CORNER_HARSH_G && (now - _lastCornerTs) > EVENT_COOLDOWN_MS) {
      _lastCornerTs = now;
      _stats.harshCorner++;
      evt = true;
      const char *dir = (ay > 0) ? "DREAPTA" : "STANGA";
      Serial.printf("[STYLE] ↩️  VIRAJ BRUSC %-7s  ay=%.3fG  (total: %lu)\n",
                    dir, fabsf(ay), _stats.harshCorner);
    }

    return evt;
  }

  // ── Apelat la fiecare rezultat TFLite driving ─────────────────
  void updateTFLite(int cls) {
    _stats.totalInferente++;
    if (cls == 1) _stats.tflVirajBrusc++;
    if (cls == 2) _stats.tflVirajAgresiv++;
    if (cls == 3) _stats.tflFranareViraj++;
  }

  // ── Actualizare OBD2 (RPM) ────────────────────────────────────
  void updateObd(float rpm) {
    if (rpm > 0) {
      _stats.rpmSumNorm += rpm / 6500.0f;
      _stats.rpmSamples++;
    }
  }

  // ── Verifica daca trebuie raportare periodica ─────────────────
  // Apeleaza in loop(); returneaza true cand a printat raportul
  bool checkReport(unsigned long now) {
    if (now - _lastReportTs < STYLE_REPORT_INTERVAL_MS) return false;
    _lastReportTs = now;
    _compute(now);
    _printReport(now);
    return true;
  }

  // ── Acces date ────────────────────────────────────────────────
  const TripStats&  stats()      const { return _stats; }
  DrivingStyle      lastStyle()  const { return _lastStyle; }
  uint8_t           lastScore()  const { return _lastScore; }

  // Reseteaza statisticile (nou trip)
  void resetTrip(unsigned long now) {
    _stats.reset(now);
    _lastReportTs = now;
    Serial.println("[STYLE] --- Trip nou resetat ---");
  }

private:
  TripStats     _stats;
  unsigned long _lastAccelTs, _lastBrakeTs, _lastCornerTs;
  unsigned long _lastReportTs;
  uint8_t       _lastScore;
  DrivingStyle  _lastStyle;

  // ── Calcul scor 0-100 ─────────────────────────────────────────
  // Logica: penalizari per eveniment, normalizate la durata trip-ului
  // Scorul creste cu numarul de manevre agresive si RPM mediu ridicat.
  void _compute(unsigned long now) {
    unsigned long dur = _stats.durationMs(now);
    float durMin = max((float)dur / 60000.f, 0.1f);  // durata in minute (min 6s)

    // ── Rate manevre bruste per minut ──────────────────────────
    float rateAccel  = _stats.harshAccel  / durMin;
    float rateBrake  = _stats.harshBrake  / durMin;
    float rateCorner = _stats.harshCorner / durMin;

    // Contributii individuale (cap la 30 pt. fiecare pentru a nu satura)
    int scoreAccel  = (int)constrain(rateAccel  * 12.f, 0, 30);
    int scoreBrake  = (int)constrain(rateBrake  * 14.f, 0, 30);
    int scoreCorner = (int)constrain(rateCorner * 10.f, 0, 25);

    // ── Contributie TFLite (clasele 1-3 din model) ─────────────
    int scoreTfl = 0;
    if (_stats.totalInferente > 0) {
      float agresivRate = (float)(_stats.tflVirajAgresiv + _stats.tflFranareViraj)
                          / (float)_stats.totalInferente;
      float brutalRate  = (float)_stats.tflVirajBrusc
                          / (float)_stats.totalInferente;
      scoreTfl = (int)constrain((agresivRate * 20.f + brutalRate * 10.f), 0, 25);
    }

    // ── RPM mediu (penalizeaza condus la turatie mare) ──────────
    int scoreRpm = 0;
    if (_stats.rpmSamples > 0) {
      float rpmMeanNorm = _stats.rpmSumNorm / _stats.rpmSamples;
      // rpmMeanNorm: 0.0 (relanti) → 1.0 (6500 rpm)
      // Penalizam semnificativ daca media depaseste 0.40 (2600 rpm)
      scoreRpm = (int)constrain((rpmMeanNorm - 0.20f) * 40.f, 0, 20);
    }

    int total = scoreAccel + scoreBrake + scoreCorner + scoreTfl + scoreRpm;
    _lastScore = (uint8_t)constrain(total, 0, 100);

    if      (_lastScore >= 66) _lastStyle = STYLE_AGRESIV;
    else if (_lastScore >= 36) _lastStyle = STYLE_NORMAL;
    else                       _lastStyle = STYLE_ECO;
  }

  // ── Raport Serial formatat ─────────────────────────────────────
  void _printReport(unsigned long now) {
    unsigned long dur = _stats.durationMs(now);
    uint32_t sec = dur / 1000;
    uint32_t m   = sec / 60;
    uint32_t s   = sec % 60;

    // Bara vizuala scor
    auto bar = [](uint8_t v, uint8_t total=100) -> String {
      int n = (int)((float)v / total * 20);
      String b = "[";
      for (int i = 0; i < 20; i++) {
        if      (i < 7  && i < n) b += '#';   // zona ECO
        else if (i < 13 && i < n) b += '=';   // zona NORMAL
        else if (i < 20 && i < n) b += '!';   // zona AGRESIV
        else b += '-';
      }
      b += "] ";
      b += String(v);
      b += "/100";
      return b;
    };

    Serial.println();
    Serial.println("╔════════════════════════════════════════════════════════╗");
    Serial.println("║           RAPORT STIL DE CONDUS                        ║");
    Serial.println("╠════════════════════════════════════════════════════════╣");
    Serial.printf( "║  Durata trip:  %02lu:%02lu                                   ║\n", m, s);
    Serial.println("╠════════════════════════════════════════════════════════╣");
    Serial.println("║  MANEVRE DETECTATE (IMU direct):                       ║");
    Serial.printf( "║   Acceleratii bruste : %-5lu                            ║\n",
                   _stats.harshAccel);
    Serial.printf( "║   Franari bruste     : %-5lu                            ║\n",
                   _stats.harshBrake);
    Serial.printf( "║   Virajuri bruste    : %-5lu                            ║\n",
                   _stats.harshCorner);
    Serial.println("╠════════════════════════════════════════════════════════╣");
    Serial.println("║  MANEVRE DETECTATE (TFLite model):                     ║");
    Serial.printf( "║   Viraj brusc        : %-5lu                            ║\n",
                   _stats.tflVirajBrusc);
    Serial.printf( "║   Viraj agresiv      : %-5lu                            ║\n",
                   _stats.tflVirajAgresiv);
    Serial.printf( "║   Franare in viraj   : %-5lu / %lu inferente            ║\n",
                   _stats.tflFranareViraj, _stats.totalInferente);
    Serial.println("╠════════════════════════════════════════════════════════╣");

    // Bara scor cu culori text
    Serial.print(  "║  Scor agresivitate : ");
    Serial.print(bar(_lastScore));
    Serial.println("  ║");

    // Stil final cu ASCII art simplu
    const char *styleStr;
    if      (_lastStyle == STYLE_ECO)    styleStr = ">>> ECO     <<<  Condus economic, eficient";
    else if (_lastStyle == STYLE_NORMAL) styleStr = ">>> NORMAL  <<<  Condus echilibrat";
    else                                  styleStr = ">>> AGRESIV <<<  Condus sportiv/agresiv!";

    Serial.printf( "║  Stil: %-48s║\n", styleStr);
    Serial.println("╚════════════════════════════════════════════════════════╝");
    Serial.println();
  }
};
