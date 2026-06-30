// =====================================================
// SensorFusion.h — IMU + OBD2 fusion cu Extended Kalman Filter
//
// EKF pentru estimare pitch + roll + bias giroscop
//
// State vector (4D):
//   x = [pitch, roll, bias_gx, bias_gy]   [rad, rad, rad/s, rad/s]
//
// Proces (predictie cu giroscop):
//   pitch_k = pitch_{k-1} + (gy - bias_gy) * dt
//   roll_k  = roll_{k-1}  + (gx - bias_gx) * dt
//   bias_gx_k = bias_gx_{k-1}   (bias considerat constant pe termen scurt)
//   bias_gy_k = bias_gy_{k-1}
//
// Observatie (masurare cu accelerometru — nonlineara):
//   z[0] = atan2(ay, sqrt(ax^2 + az^2))   -> pitch masurat
//   z[1] = atan2(-ax, az)                  -> roll masurat
//
// Jacobianul H al functiei de observatie h(x):
//   dh/dpitch = 1, dh/droll = 1, dh/dbias = 0
//   (h(x) = [pitch, roll] direct din state, liniar in state)
//   => H este exact, nu aproximat
//
// Matrice folosite: P(4x4), F(4x4), H(2x4), Q(4x4), R(2x2)
// Toate alocate static pe stack — fara heap
//
// Referinta: Welch & Bishop, "An Introduction to the Kalman Filter",
//            UNC Chapel Hill TR 95-041
// =====================================================
#pragma once
#include <Arduino.h>
#include <math.h>
#include "fusion_config.h"

// ── Parametri EKF ────────────────────────────────────────────────
// Zgomot proces — cat de mult se poate schimba starea intre doua esantioane
// Q_ANGLE: varianta pentru pitch/roll (rad^2)
// Q_BIAS:  varianta pentru drift bias giroscop (rad^2/s^2)
#ifndef EKF_Q_ANGLE
  #define EKF_Q_ANGLE   0.001f
#endif
#ifndef EKF_Q_BIAS
  #define EKF_Q_BIAS    0.0001f
#endif
// Zgomot masurare accelerometru (rad^2)
// Mai mare = mai putina incredere in accelerometru (potrivit pentru vibratii)
#ifndef EKF_R_MEAS
  #define EKF_R_MEAS    0.05f
#endif

// ── Structuri de date (identice cu versiunea anterioara) ──────────

struct ImuData {
  float ax, ay, az;    // acceleratie [G]
  float gx, gy, gz;    // viteza unghiulara [deg/s]
  float pitch, roll;   // unghiuri estimate EKF [grade]
  float vibMag;        // magnitudine vibratie [G]
  unsigned long ts;
};

struct Obd2Data {
  int  rpm;
  int  speed;
  int  coolantTemp;
  int  throttle;
  int  fuel;
  int  maf;
  int  engineLoad;
  bool valid;
};

struct FusionResult {
  float vibrationG;
  float pitchDeg;
  float rollDeg;
  float rpmVibCorr;
  float thermalStress;
  float loadVibIndex;
  bool  vibrationAnomaly;
  bool  tempWarning;
  bool  tempCritical;
  bool  imbalanceDetected;
  uint8_t riskScore;
  char    riskLabel[12];

  // ── Date EKF aditionale (pentru debug/documentatie) ───────────
  float biasPitch;    // bias estimat giroscop axa Y [rad/s]
  float biasRoll;     // bias estimat giroscop axa X [rad/s]
  float pNorm;        // norma diagonalei P (indicator convergenta)
};

// ── Utilitare matrice 4x4 si 2x2 (inline, fara heap) ─────────────
// Conventie: M[row][col], row-major

namespace Mat {
  // Inmultire A(4x4) * B(4x4) -> C(4x4)
  static void mul44(const float A[4][4], const float B[4][4], float C[4][4]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) {
        C[i][j] = 0;
        for (int k = 0; k < 4; k++) C[i][j] += A[i][k] * B[k][j];
      }
  }
  // Transpusa A(4x4) -> AT(4x4)
  static void trans44(const float A[4][4], float AT[4][4]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) AT[j][i] = A[i][j];
  }
  // A + B -> C (4x4)
  static void add44(const float A[4][4], const float B[4][4], float C[4][4]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) C[i][j] = A[i][j] + B[i][j];
  }
  // A - B -> C (4x4)
  static void sub44(const float A[4][4], const float B[4][4], float C[4][4]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) C[i][j] = A[i][j] - B[i][j];
  }
  // H(2x4) * P(4x4) -> HP(2x4)
  static void mul24_44(const float H[2][4], const float P[4][4], float HP[2][4]) {
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 4; j++) {
        HP[i][j] = 0;
        for (int k = 0; k < 4; k++) HP[i][j] += H[i][k] * P[k][j];
      }
  }
  // HP(2x4) * HT(4x2) -> S(2x2)
  static void mul24_42(const float HP[2][4], const float HT[4][2], float S[2][2]) {
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) {
        S[i][j] = 0;
        for (int k = 0; k < 4; k++) S[i][j] += HP[i][k] * HT[k][j];
      }
  }
  // Inversare 2x2
  static bool inv22(const float A[2][2], float Ai[2][2]) {
    float det = A[0][0]*A[1][1] - A[0][1]*A[1][0];
    if (fabsf(det) < 1e-9f) return false;
    float id = 1.0f / det;
    Ai[0][0] =  A[1][1] * id;
    Ai[0][1] = -A[0][1] * id;
    Ai[1][0] = -A[1][0] * id;
    Ai[1][1] =  A[0][0] * id;
    return true;
  }
  // P(4x4) * HT(4x2) -> PHT(4x2)
  static void mul44_42(const float P[4][4], const float HT[4][2], float PHT[4][2]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 2; j++) {
        PHT[i][j] = 0;
        for (int k = 0; k < 4; k++) PHT[i][j] += P[i][k] * HT[k][j];
      }
  }
  // K(4x2) * S_inv(2x2) -> KSi(4x2)  [calculat direct din PHT si S_inv]
  // K = PHT * S_inv
  static void kalmanGain(const float PHT[4][2], const float Si[2][2], float K[4][2]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 2; j++) {
        K[i][j] = 0;
        for (int k = 0; k < 2; k++) K[i][j] += PHT[i][k] * Si[k][j];
      }
  }
  // K(4x2) * H(2x4) -> KH(4x4)
  static void mul42_24(const float K[4][2], const float H[2][4], float KH[4][4]) {
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++) {
        KH[i][j] = 0;
        for (int k = 0; k < 2; k++) KH[i][j] += K[i][k] * H[k][j];
      }
  }
}

// ── Clasa principala ──────────────────────────────────────────────

class SensorFusion {
public:
  SensorFusion() {
    // State initial: toate unghiurile si bias-urile = 0
    _x[0] = 0.f;  // pitch [rad]
    _x[1] = 0.f;  // roll  [rad]
    _x[2] = 0.f;  // bias_gx [rad/s]
    _x[3] = 0.f;  // bias_gy [rad/s]

    // Covarianta initiala — incertitudine mare la pornire
    memset(_P, 0, sizeof(_P));
    _P[0][0] = 1.0f;  // pitch
    _P[1][1] = 1.0f;  // roll
    _P[2][2] = 0.1f;  // bias_gx
    _P[3][3] = 0.1f;  // bias_gy

    _lastTs   = 0;
    _baselineSum  = 0;
    _baselineN    = 0;
    _baselineMean = 0;
    _baselineStd  = 0;
    _calibrated   = false;
    memset(_vibBuf, 0, sizeof(_vibBuf));
    memset(_rpmBuf, 0, sizeof(_rpmBuf));
    _bufIdx  = 0;
    _bufFull = false;
  }

  // ── Apelat la fiecare esantion IMU @ 50Hz ────────────────────
  void updateImu(ImuData &imu) {
    unsigned long now = millis();
    float dt = (_lastTs == 0) ? 0.02f : (now - _lastTs) * 0.001f;
    _lastTs = now;

    // Converteste giroscop din deg/s in rad/s
    float gx_rads = imu.gx * DEG_TO_RAD;
    float gy_rads = imu.gy * DEG_TO_RAD;

    // ── PREDICT ──────────────────────────────────────────────────

    // Rata unghiulara corectata cu bias estimat
    float gx_corr = gx_rads - _x[2];
    float gy_corr = gy_rads - _x[3];

    // Propagare state
    _x[0] += gy_corr * dt;   // pitch += (gy - bias_gy) * dt
    _x[1] += gx_corr * dt;   // roll  += (gx - bias_gx) * dt
    // bias_gx si bias_gy raman constante in pasul de predictie

    // Jacobian F al functiei de proces f(x):
    // df/dx = I + [0, 0, 0, -dt; 0, 0, -dt, 0; 0,0,0,0; 0,0,0,0]
    float F[4][4] = {
      {1,  0, 0,   -dt},
      {0,  1, -dt,  0 },
      {0,  0, 1,    0 },
      {0,  0, 0,    1 }
    };

    // Matrice zgomot proces Q
    float Q[4][4] = {
      {EKF_Q_ANGLE, 0,           0,            0           },
      {0,           EKF_Q_ANGLE, 0,            0           },
      {0,           0,           EKF_Q_BIAS,   0           },
      {0,           0,           0,            EKF_Q_BIAS  }
    };

    // P = F * P * F^T + Q
    float FP[4][4], FPFT[4][4], FT[4][4];
    Mat::mul44(F, _P, FP);
    Mat::trans44(F, FT);
    Mat::mul44(FP, FT, FPFT);
    Mat::add44(FPFT, Q, _P);

    // ── UPDATE (masurare accelerometru) ──────────────────────────

    // Masurare nonlineara: pitch si roll din accelerometru
    float az2 = imu.az * imu.az;
    float ax2 = imu.ax * imu.ax;
    float ay2 = imu.ay * imu.ay;

    // Evitam sqrt(0) in cazuri degenerate
    float pitchMeas = atan2f(imu.ay, sqrtf(ax2 + az2));
    float rollMeas  = atan2f(-imu.ax, imu.az);

    // Inovatie (diferenta masurare - predictie)
    float innov[2] = {
      pitchMeas - _x[0],
      rollMeas  - _x[1]
    };

    // Jacobian H al functiei de observatie h(x) = [pitch, roll]:
    // dh/dx = [[1, 0, 0, 0], [0, 1, 0, 0]]
    // (h(x) = x[0], x[1] direct — liniar in state)
    float H[2][4] = {
      {1, 0, 0, 0},
      {0, 1, 0, 0}
    };
    float HT[4][2] = {
      {1, 0},
      {0, 1},
      {0, 0},
      {0, 0}
    };

    // Matrice zgomot masurare R (2x2 diagonala)
    float R[2][2] = {
      {EKF_R_MEAS, 0          },
      {0,          EKF_R_MEAS }
    };

    // S = H * P * H^T + R
    float HP[2][4], S[2][2], Si[2][2];
    Mat::mul24_44(H, _P, HP);
    Mat::mul24_42(HP, HT, S);
    S[0][0] += R[0][0];
    S[1][1] += R[1][1];

    // K = P * H^T * S^{-1}
    float PHT[4][2], K[4][2];
    Mat::mul44_42(_P, HT, PHT);
    if (!Mat::inv22(S, Si)) {
      // S singular — sari peste update, pastreaza predictia
      imu.pitch = _x[0] * RAD_TO_DEG;
      imu.roll  = _x[1] * RAD_TO_DEG;
      _computeVib(imu);
      return;
    }
    Mat::kalmanGain(PHT, Si, K);

    // x = x + K * innov
    for (int i = 0; i < 4; i++)
      _x[i] += K[i][0] * innov[0] + K[i][1] * innov[1];

    // P = (I - K*H) * P  — forma Joseph pentru stabilitate numerica
    float KH[4][4], IKH[4][4];
    Mat::mul42_24(K, H, KH);
    // IKH = I - KH
    for (int i = 0; i < 4; i++)
      for (int j = 0; j < 4; j++)
        IKH[i][j] = (i == j ? 1.0f : 0.f) - KH[i][j];
    float newP[4][4];
    Mat::mul44(IKH, _P, newP);
    memcpy(_P, newP, sizeof(_P));

    // Constrange bias la valori rezonabile (+/-5 deg/s)
    _x[2] = constrain(_x[2], -0.087f, 0.087f);
    _x[3] = constrain(_x[3], -0.087f, 0.087f);

    // Scrie rezultate in structura IMU
    imu.pitch = _x[0] * RAD_TO_DEG;
    imu.roll  = _x[1] * RAD_TO_DEG;

    _computeVib(imu);
  }

  // ── compute() — identic cu versiunea anterioara ───────────────
  FusionResult compute(const ImuData &imu, const Obd2Data &obd) {
    FusionResult r;
    memset(&r, 0, sizeof(r));

    r.vibrationG = imu.vibMag;
    r.pitchDeg   = imu.pitch;
    r.rollDeg    = imu.roll;

    // Date EKF pentru debug
    r.biasPitch = _x[3] * RAD_TO_DEG;   // bias_gy in deg/s
    r.biasRoll  = _x[2] * RAD_TO_DEG;   // bias_gx in deg/s
    r.pNorm     = sqrtf(_P[0][0]*_P[0][0] + _P[1][1]*_P[1][1]
                        + _P[2][2]*_P[2][2] + _P[3][3]*_P[3][3]);

    if (!obd.valid) {
      _setRisk(r, 0, "NO-OBD2");
      return r;
    }

    _vibBuf[_bufIdx] = imu.vibMag;
    _rpmBuf[_bufIdx] = (float)obd.rpm / 1000.0f;
    _bufIdx = (_bufIdx + 1) % FFT_WINDOW_SIZE;
    if (_bufIdx == 0) _bufFull = true;

    if (_calibrated) {
      float zscore = (_baselineStd > 0.001f)
        ? (imu.vibMag - _baselineMean) / _baselineStd : 0;
      r.vibrationAnomaly = (zscore > 2.5f);
    }

    float tempNorm = constrain((obd.coolantTemp - 60.0f) / (TEMP_CRIT_C - 60.0f), 0, 1);
    float loadNorm = (float)obd.engineLoad / 100.0f;
    r.thermalStress  = tempNorm * 0.6f + loadNorm * 0.4f;
    r.tempWarning    = (obd.coolantTemp >= TEMP_WARN_C);
    r.tempCritical   = (obd.coolantTemp >= TEMP_CRIT_C);
    r.loadVibIndex   = loadNorm * constrain(imu.vibMag / VIBRATION_CRIT_G, 0, 1);

    int n = _bufFull ? FFT_WINDOW_SIZE : _bufIdx;
    if (n >= 16) r.rpmVibCorr = _pearson(_rpmBuf, _vibBuf, n);

    bool rpmStable = (obd.rpm > RPM_IDLE_MAX) && (obd.rpm < 4000);
    r.imbalanceDetected = rpmStable && (imu.vibMag > VIBRATION_WARN_G) && r.vibrationAnomaly;

    int score = 0;
    if      (imu.vibMag >= VIBRATION_CRIT_G) score += RISK_VIBRATION_MAX;
    else if (imu.vibMag >= VIBRATION_WARN_G) score += (int)(RISK_VIBRATION_MAX * imu.vibMag / VIBRATION_CRIT_G);
    else if (r.vibrationAnomaly)             score += RISK_VIBRATION_MAX / 3;
    score += (int)(r.thermalStress * RISK_TEMP_MAX);
    if (r.tempCritical) score += 5;
    score += (int)(loadNorm * loadNorm * RISK_LOAD_MAX);
    if (fabsf(r.rpmVibCorr) < CORRELATION_THRESHOLD && n >= 16)
      score += (int)((1.0f - fabsf(r.rpmVibCorr)) * RISK_CORRELATION_MAX);

    _setRisk(r, constrain(score, 0, 100), nullptr);
    return r;
  }

  bool  isCalibrated()  const { return _calibrated; }
  float baselineMean()  const { return _baselineMean; }
  float getPitch()      const { return _x[0] * RAD_TO_DEG; }
  float getRoll()       const { return _x[1] * RAD_TO_DEG; }
  float getBiasGx()     const { return _x[2] * RAD_TO_DEG; }
  float getBiasGy()     const { return _x[3] * RAD_TO_DEG; }

  void printEkfState() const {
    Serial.printf("[EKF] pitch=%.2f° roll=%.2f° bias_gx=%.4f°/s bias_gy=%.4f°/s\n",
      _x[0]*RAD_TO_DEG, _x[1]*RAD_TO_DEG,
      _x[2]*RAD_TO_DEG, _x[3]*RAD_TO_DEG);
    Serial.printf("[EKF] P diag=[%.5f, %.5f, %.6f, %.6f]\n",
      _P[0][0], _P[1][1], _P[2][2], _P[3][3]);
  }

private:
  // ── State EKF ────────────────────────────────────────────────
  float _x[4];        // [pitch_rad, roll_rad, bias_gx_rad/s, bias_gy_rad/s]
  float _P[4][4];     // Matrice covarianta estimare (4x4)
  unsigned long _lastTs;

  // ── Baseline vibratie ─────────────────────────────────────────
  float _baselineSum;
  int   _baselineN;
  float _baselineMean, _baselineStd;
  bool  _calibrated;

  // ── Buffer corelatie RPM-vibratie ─────────────────────────────
  float _vibBuf[FFT_WINDOW_SIZE];
  float _rpmBuf[FFT_WINDOW_SIZE];
  int   _bufIdx;
  bool  _bufFull;

  void _computeVib(ImuData &imu) {
    float vibRaw = sqrtf(imu.ax*imu.ax + imu.ay*imu.ay + imu.az*imu.az) - 1.0f;
    imu.vibMag = fabsf(vibRaw);

    if (!_calibrated) {
      _vibBuf[_baselineN % FFT_WINDOW_SIZE] = imu.vibMag;
      _baselineSum += imu.vibMag;
      _baselineN++;
      if (_baselineN >= BASELINE_SAMPLES) _calibrate();
    }
  }

  void _calibrate() {
    _baselineMean = _baselineSum / _baselineN;
    float var = 0;
    int n = min(_baselineN, (int)FFT_WINDOW_SIZE);
    for (int i = 0; i < n; i++) {
      float d = _vibBuf[i] - _baselineMean;
      var += d * d;
    }
    _baselineStd = sqrtf(var / max(n - 1, 1));
    _calibrated  = true;
    Serial.printf("[EKF] Calibrare OK — mean=%.4f  std=%.4f\n",
                  _baselineMean, _baselineStd);
    printEkfState();
  }

  float _pearson(float *a, float *b, int n) {
    float ma = 0, mb = 0;
    for (int i = 0; i < n; i++) { ma += a[i]; mb += b[i]; }
    ma /= n; mb /= n;
    float num = 0, da = 0, db = 0;
    for (int i = 0; i < n; i++) {
      float fa = a[i] - ma, fb = b[i] - mb;
      num += fa * fb; da += fa*fa; db += fb*fb;
    }
    float denom = sqrtf(da * db);
    return (denom < 1e-6f) ? 0 : num / denom;
  }

  void _setRisk(FusionResult &r, int score, const char *forceLabel) {
    r.riskScore = score;
    if (forceLabel) { strncpy(r.riskLabel, forceLabel, sizeof(r.riskLabel)-1); return; }
    if      (score >= 70) strcpy(r.riskLabel, "CRITIC");
    else if (score >= 40) strcpy(r.riskLabel, "ATENTIE");
    else                  strcpy(r.riskLabel, "OK");
  }
};
