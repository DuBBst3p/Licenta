// ================================================================
// wear_model.h  —  Modele fizice reale pentru uzura componentelor
//
// Inlocuieste estimatorul TFLite wear cu formule din literatura:
//
//  FRANE       — Energie cinetica cumulata disipata (Work-Energy theorem)
//                Ref: US Patent 9416835 (brake energy partitioning model)
//                     E_brake += |ax| × speed × dt
//
//  SUSPENSIE   — ANRRF (Accumulated Normalized Rough Road Function)
//                Ref: US Patent 7941256 (GM suspension wear prediction)
//                     ANRRF += RMS_az × dist × (speed/speed_nom)^k / dist_nom
//
//  TRANSMISIE  — Torque-Hours acumulat
//                Ref: US Patent 9558600 (drivetrain duty cycle + damage)
//                     TH += (rpm/rpm_max) × (load/100) × dt
//
// Toate valorile sunt normalizate [0..1] relativ la viata estimata
// a componentei (configurabila mai jos).
// ================================================================
#pragma once
#include <Arduino.h>
#include <math.h>
#include "feature_extractor.h"   // pentru OBD2Data

// ── Parametri model — ajusteaza pentru masina ta ─────────────────

// Frane: energia totala estimata a placutelor pe viata lor [J proxy]
// Valoare tipica placute fata: ~200.000 km × frana medie
// Ca proxy fara masa: unitati = G×(km/h)×s  acumulate
// Am normalizat la o valoare practica obtinuta experimental
#define BRAKE_LIFE_PROXY       500000.0f   // unitati proxy pana la uzura totala

// Suspensie: distanta nominala de viata amortizoare [km]
// Amortizoare tipice: 80.000-120.000 km, folosim 100.000 km
#define SUSP_LIFE_KM           100000.0f
// Viteza nominala de referinta ANRRF [km/h] — 80 km/h standard
#define SUSP_SPEED_NOM_KMH     80.0f
// Exponent k ANRRF — 1.5 recomandat in literatura pt. amortizoare
#define SUSP_K_EXPONENT        1.5f
// Prag RMS vibratie verticala "drum neted" [G] — sub acesta nu acumuleaza
#define SUSP_RMS_THRESHOLD_G   0.03f

// Transmisie: torque-hours estimate viata [h echivalente la sarcina max]
// Cutie de viteze manuala tipica: 150.000-200.000 km
// Convertit in torque-hours la sarcina medie ~50%: ~3000h
#define DRIVETRAIN_LIFE_TH     3000.0f     // torque-hours pana la uzura
// RPM maxim de referinta pentru normalizare
#define DRIVETRAIN_RPM_MAX     6500.0f

// ── Fereastra RMS pentru suspensie (nr. sample-uri IMU la 25Hz) ──
// 1 secunda = 25 sample-uri → RMS actualizat la 1Hz
#define WEAR_RMS_WINDOW        25

// ── Structura rezultat uzura fizica ──────────────────────────────
struct PhysicalWear {
  // Uzura normalizata per componenta [0.0 = nou, 1.0 = uzat complet]
  float brakes;        // energie cinetica cumulata / viata estimata
  float suspension;    // ANRRF acumulat / distanta viata
  float drivetrain;    // torque-hours acumulate / viata estimata

  // Compozit ponderat
  float composite;     // 0.40*frane + 0.35*suspensie + 0.25*transmisie

  // Eticheta severitate
  const char* severity;

  // Valori brute acumulate (pentru debug/log)
  float brakeEnergyProxy;    // unitati proxy energie frana
  float anrrf;               // valoare ANRRF curenta [0..100]
  float torqueHours;         // torque-hours acumulate
};

// ── Clasa principala ─────────────────────────────────────────────
class PhysicalWearModel {
public:
  PhysicalWearModel() {
    _brakeEnergy  = 0.f;
    _anrrf        = 0.f;
    _torqueHours  = 0.f;
    _distKm       = 0.f;
    _lastTs       = 0;
    memset(_azBuf, 0, sizeof(_azBuf));
    _azIdx        = 0;
    _azCount      = 0;
    _lastSpeed    = 0.f;
  }

  // ── Apelat la fiecare sample IMU @ 25Hz ──────────────────────
  // az in G (axa verticala a masinii — perpendicular pe sosea)
  // speed in km/h (din OBD2 sau GPS)
  void updateImu(float az, float speed, unsigned long nowMs) {
    // Buffer RMS vibratie verticala
    // Eliminam componenta statica de gravitatie (1G)
    float az_dyn = az - 1.0f;
    _azBuf[_azIdx] = az_dyn;
    _azIdx = (_azIdx + 1) % WEAR_RMS_WINDOW;
    if (_azCount < WEAR_RMS_WINDOW) _azCount++;

    // Calcul distanta parcursa in acest interval
    unsigned long dt_ms = (_lastTs == 0) ? 40 : (nowMs - _lastTs);
    _lastTs = nowMs;
    float dt_s  = dt_ms * 0.001f;
    float dt_h  = dt_s  / 3600.0f;

    // Distanta = viteza × timp [km]
    float v_kmh = (speed > 0.f) ? speed : _lastSpeed;
    float dDist = v_kmh * dt_h;
    _distKm += dDist;
    _lastSpeed = v_kmh;

    // ── ANRRF: actualizam la fiecare fereastra completa (1Hz) ───
    if (_azCount >= WEAR_RMS_WINDOW && _azIdx == 0) {
      float rms = _rms(_azBuf, WEAR_RMS_WINDOW);

      // Sub pragul de drum neted nu acumulam uzura
      if (rms > SUSP_RMS_THRESHOLD_G && dDist * WEAR_RMS_WINDOW > 0) {
        // Distanta parcursa in aceasta fereastra de 1s
        float segDist = v_kmh / 3600.0f;  // km in 1 secunda

        // Formula ANRRF: contribuie proportional cu rms, distanta si viteza
        float speedRatio = (SUSP_SPEED_NOM_KMH > 0)
          ? (v_kmh / SUSP_SPEED_NOM_KMH)
          : 1.0f;
        float speedFactor = powf(constrain(speedRatio, 0.1f, 3.0f), SUSP_K_EXPONENT);

        // ANRRF += 100 × RRE × dist_seg × speedFactor / dist_nom
        _anrrf += 100.0f * rms * segDist * speedFactor / SUSP_LIFE_KM;
      }
    }
  }

  // ── Apelat la fiecare sample OBD2 @ ~2Hz ─────────────────────
  // ax in G (longitudinal: pozitiv=acceleratie, negativ=franare)
  // speed in km/h, rpm, load in %
  void updateObd(float ax, float speed, float rpm, float load,
                 unsigned long nowMs) {
    float dt_s = 0.5f;  // OBD2 vine la ~2Hz = 0.5s interval tipic

    // ── FRANE: acumuleaza energie doar la deceleratie ──────────
    // E_proxy += |ax_decel| × speed × dt  [G × km/h × s]
    if (ax < -0.05f && speed > 2.0f) {  // ignora zgomot sub 0.05G
      float ax_decel = -ax;             // valoare pozitiva
      _brakeEnergy += ax_decel * speed * dt_s;
    }

    // ── TRANSMISIE: torque-hours ───────────────────────────────
    // TH += (rpm/rpm_max) × (load/100) × dt_h
    if (rpm > 500.f && load > 5.f) {   // ignora relanti si sarcina minima
      float rpmNorm  = constrain(rpm  / DRIVETRAIN_RPM_MAX, 0.f, 1.f);
      float loadNorm = constrain(load / 100.0f,             0.f, 1.f);
      _torqueHours  += rpmNorm * loadNorm * (dt_s / 3600.0f);
    }
  }

  // ── Calculeaza si returneaza starea curenta de uzura ──────────
  PhysicalWear compute() const {
    PhysicalWear w;

    // Normalizare [0..1], cap la 1.0
    w.brakes     = constrain(_brakeEnergy / BRAKE_LIFE_PROXY, 0.f, 1.f);
    w.suspension = constrain(_anrrf,                          0.f, 1.f);
    w.drivetrain = constrain(_torqueHours / DRIVETRAIN_LIFE_TH, 0.f, 1.f);

    // Compozit ponderat (identic cu TFLite anterior)
    w.composite  = 0.40f * w.brakes
                 + 0.35f * w.suspension
                 + 0.25f * w.drivetrain;

    // Severitate
    if      (w.composite >= 0.75f) w.severity = "CRITIC";
    else if (w.composite >= 0.50f) w.severity = "RIDICAT";
    else if (w.composite >= 0.30f) w.severity = "MODERAT";
    else                           w.severity = "OK";

    // Valori brute pentru debug
    w.brakeEnergyProxy = _brakeEnergy;
    w.anrrf            = _anrrf * SUSP_LIFE_KM;   // valoare ANRRF nenormalizata
    w.torqueHours      = _torqueHours;

    return w;
  }

  // Distanta totala estimata [km]
  float distanceKm() const { return _distKm; }

  void printDebug() const {
    Serial.printf("[WEAR] BrakeE=%.1f/%.0f  ANRRF=%.4f  TH=%.4f/%.0f  Dist=%.2fkm\n",
      _brakeEnergy, BRAKE_LIFE_PROXY,
      _anrrf,
      _torqueHours, DRIVETRAIN_LIFE_TH,
      _distKm);
  }

private:
  // Acumulatori
  float _brakeEnergy;   // energie proxy frana [G×km/h×s]
  float _anrrf;         // ANRRF normalizat [0..1]
  float _torqueHours;   // torque-hours
  float _distKm;        // distanta totala [km]

  // Timestamp pentru calcul dt
  unsigned long _lastTs;
  float         _lastSpeed;

  // Buffer RMS vibratie verticala
  float _azBuf[WEAR_RMS_WINDOW];
  int   _azIdx;
  int   _azCount;

  // RMS pe un buffer de N valori
  static float _rms(const float *buf, int n) {
    float s = 0.f;
    for (int i = 0; i < n; i++) s += buf[i] * buf[i];
    return sqrtf(s / n);
  }
};
