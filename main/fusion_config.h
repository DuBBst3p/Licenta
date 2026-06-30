// =====================================================
// fusion_config.h — Parametri centralizați
// Modifică DOAR acest fișier pentru a calibra sistemul
// =====================================================
#pragma once

// ── Hardware IMU ──────────────────────────────────────
// Conectare MPU6050 / ICM42688 / LSM6DSO pe I2C
#define IMU_SDA_PIN        8     // ESP32-S3 default I2C SDA
#define IMU_SCL_PIN        9     // ESP32-S3 default I2C SCL
#define IMU_SAMPLE_HZ      50    // frecventa esantionare IMU (Hz)
#define IMU_ADDR_MPU6050   0x68  // AD0=GND; 0x69 daca AD0=VCC

// ── Ferestre de analiză ───────────────────────────────
#define FFT_WINDOW_SIZE    256   // puncte FFT (putere a lui 2)
#define BASELINE_SAMPLES   100   // nr. esantioane pentru calibrare initiala

// ── Praguri de alertă ─────────────────────────────────
// Ajusteaza dupa calibrare pe vehiculul tau real
#define VIBRATION_WARN_G        0.35f  // G — vibratie ridicata
#define VIBRATION_CRIT_G        0.80f  // G — vibratie critica
#define TEMP_WARN_C             95.0f  // grade C — temperatura ridicata motor
#define TEMP_CRIT_C            108.0f  // grade C — temperatura critica motor
#define RPM_IDLE_MAX           900     // RPM considerat relanti
#define ENGINE_LOAD_HIGH        75     // % sarcina motor ridicata
#define CORRELATION_THRESHOLD   0.75f  // coeficient Pearson minim pt. anomalie

// ── Extended Kalman Filter ────────────────────────────
// Q_ANGLE: zgomot proces pentru pitch/roll [rad^2]
//   Mai mare = model de proces mai incert = mai multa incredere in accelerometru
//   Mai mic  = mai multa incredere in giroscop (risc drift)
#define EKF_Q_ANGLE            0.001f

// Q_BIAS: zgomot proces pentru bias giroscop [rad^2/s^2]
//   Mai mare = bias se poate schimba mai repede (adaptare mai rapida)
//   Mai mic  = bias considerat stabil (filtru mai lin)
#define EKF_Q_BIAS             0.0001f

// R_MEAS: zgomot masurare accelerometru [rad^2]
//   Mai mare = mai putina incredere in accelerometru (potrivit pt vibratii)
//   Mai mic  = accelerometrul corecteaza mai agresiv giroscopul
//   Recomandat: 0.01 (drum neted) ... 0.1 (vibratii puternice)
#define EKF_R_MEAS             0.05f

// CF_ALPHA pastrat pentru compatibilitate cu cod legacy (neutilizat de EKF)
#define CF_ALPHA               0.96f

// ── Scoring risc ─────────────────────────────────────
// Fiecare factor contribuie cu max N puncte la scorul 0-100
#define RISK_VIBRATION_MAX     35
#define RISK_TEMP_MAX          25
#define RISK_LOAD_MAX          20
#define RISK_CORRELATION_MAX   20

// ── BLE (identic cu WROOM) ────────────────────────────
#define TARGET_NAME         "OBD2-SIM"
#define SERVICE_UUID        BLEUUID((uint16_t)0xFFE0)
#define CHARACTERISTIC_UUID BLEUUID((uint16_t)0xFFE1)

// ── Serial output ─────────────────────────────────────
#define DASHBOARD_INTERVAL_MS  1000   // cat de des se printeaza dashboard-ul
#define FUSION_INTERVAL_MS      200   // cat de des ruleaza algoritmul fusion
