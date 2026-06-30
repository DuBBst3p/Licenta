// ================================================================
// gps_compass.h  -  NEO-M8N (UART) + HMC5883L (I2C)
//
// NEO-M8N JY-GPSMV2:
//   TX  -> GPIO 16 (RX2 ESP32-S3)
//   RX  -> GPIO 17 (TX2)  [optional]
//   VCC -> 3.3V / 5V
//   GND -> GND
//
// HMC5883L (busola pe aceeasi placa):
//   SDA -> GPIO 8   (acelasi bus I2C cu MPU6500)
//   SCL -> GPIO 9
//   VCC -> 3.3V
//   GND -> GND
//   Adresa I2C: 0x1E  (nu conflicteaza cu MPU6500 la 0x68)
//
// Library: TinyGPS++ (Library Manager)
// ================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <TinyGPS++.h>

// ── GPS config ───────────────────────────────────────────────────
#define GPS_SERIAL      Serial2
#define GPS_RX_PIN      16
#define GPS_TX_PIN      17
#define GPS_BAUD        9600

// ── HMC5883L registre ────────────────────────────────────────────
#define HMC_ADDR        0x1E
#define HMC_REG_CFGA    0x00   // Config A: output rate, samples
#define HMC_REG_CFGB    0x01   // Config B: gain
#define HMC_REG_MODE    0x02   // Mode: continuous / single
#define HMC_REG_DATAX_H 0x03   // Date inceput (6 bytes: X,Z,Y)
#define HMC_REG_STATUS  0x09
#define HMC_REG_IDA     0x0A   // WHO_AM_I: 'H','4','3'

// ── Structuri date ───────────────────────────────────────────────
struct GpsData {
  double  lat;
  double  lng;
  float   speed_kmh;
  float   heading_gps;    // heading din directia de miscare [grade]
  float   altitude_m;
  uint8_t satellites;
  bool    valid;
  bool    fresh;
};

struct CompassData {
  float   mx, my, mz;     // camp magnetic raw [uT]
  float   heading_mag;    // heading magnetic fata de Nord [grade]
  bool    valid;
};

// ════════════════════════════════════════════════════════════════
// HMC5883L Manager
// ════════════════════════════════════════════════════════════════
class HMC5883L {
public:
  bool begin() {
    // Verifica WHO_AM_I
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(HMC_REG_IDA);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)HMC_ADDR, (uint8_t)3);
    if (Wire.available() < 3) {
      Serial.println("[HMC] EROARE: nu raspunde la 0x1E");
      return false;
    }
    char id[3];
    id[0] = Wire.read(); id[1] = Wire.read(); id[2] = Wire.read();
    if (id[0] != 'H' || id[1] != '4' || id[2] != '3') {
      Serial.printf("[HMC] EROARE: ID necunoscut: %c%c%c\n", id[0], id[1], id[2]);
      return false;
    }

    // Config A: 8 sample average, 15 Hz output rate, normal measurement
    _writeReg(HMC_REG_CFGA, 0x70);
    // Config B: gain = 1090 LSB/Gauss (±1.3 Ga range)
    _writeReg(HMC_REG_CFGB, 0x20);
    // Mode: continuous measurement
    _writeReg(HMC_REG_MODE, 0x00);

    delay(10);
    Serial.println("[HMC] HMC5883L OK - busola activa");
    return true;
  }

  // Citeste magnetometrul — apelat in task IMU
  // Returneaza true daca date noi sunt disponibile
  bool read(CompassData &d) {
    // Verifica data-ready bit
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(HMC_REG_STATUS);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)HMC_ADDR, (uint8_t)1);
    if (!Wire.available()) { d.valid = false; return false; }
    uint8_t status = Wire.read();
    if (!(status & 0x01)) { d.valid = false; return false; }

    // Citeste 6 bytes: XH,XL,ZH,ZL,YH,YL (ordinea HMC5883L)
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(HMC_REG_DATAX_H);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)HMC_ADDR, (uint8_t)6);
    if (Wire.available() < 6) { d.valid = false; return false; }

    int16_t rx = (Wire.read() << 8) | Wire.read();
    int16_t rz = (Wire.read() << 8) | Wire.read();
    int16_t ry = (Wire.read() << 8) | Wire.read();

    // Conversie la uT (gain 1090 LSB/Gauss, 1 Gauss = 100 uT)
    const float scale = 100.0f / 1090.0f;
    d.mx = rx * scale;
    d.my = ry * scale;
    d.mz = rz * scale;

    // Heading magnetic in plan orizontal (compensatie inclinare nu e implementata)
    // Pentru vehicul pe suprafata plana e suficient
    d.heading_mag = atan2f(d.my, d.mx) * 180.0f / PI;
    if (d.heading_mag < 0) d.heading_mag += 360.0f;

    d.valid = true;
    return true;
  }

private:
  void _writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(reg); Wire.write(val);
    Wire.endTransmission();
  }
};

// ════════════════════════════════════════════════════════════════
// GPS Manager - NEO-M8N via TinyGPS++
// ════════════════════════════════════════════════════════════════
class GpsManager {
public:
  void begin() {
    GPS_SERIAL.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    Serial.println("[GPS] Serial2 OK (NEO-M8N, 9600 baud)");
  }

  // Non-blocking — apelat in task GPS
  bool update() {
    bool newData = false;
    while (GPS_SERIAL.available() > 0)
      if (_gps.encode(GPS_SERIAL.read())) newData = true;
    return newData;
  }

  GpsData read() {
    GpsData d;
    d.valid        = _gps.location.isValid() && _gps.location.age() < 2000;
    d.fresh        = _gps.location.isUpdated();
    d.lat          = d.valid ? _gps.location.lat()          : 0.0;
    d.lng          = d.valid ? _gps.location.lng()          : 0.0;
    d.speed_kmh    = _gps.speed.isValid()    ? (float)_gps.speed.kmph()      : 0.f;
    d.heading_gps  = _gps.course.isValid()   ? (float)_gps.course.deg()      : 0.f;
    d.altitude_m   = _gps.altitude.isValid() ? (float)_gps.altitude.meters() : 0.f;
    d.satellites   = _gps.satellites.isValid() ? (uint8_t)_gps.satellites.value() : 0;
    return d;
  }

  bool hasFix() {
    return _gps.location.isValid() && _gps.location.age() < 2000;
  }

  static float distanceM(double lat1, double lon1, double lat2, double lon2) {
    return (float)TinyGPSPlus::distanceBetween(lat1, lon1, lat2, lon2);
  }

  void printStats() {
    Serial.printf("[GPS] Chars=%lu  Fix=%lu  Fail=%lu  Sats=%d  Valid=%s\n",
      _gps.charsProcessed(), _gps.sentencesWithFix(), _gps.failedChecksum(),
      _gps.satellites.isValid() ? (int)_gps.satellites.value() : 0,
      hasFix() ? "YES" : "NO");
  }

private:
  TinyGPSPlus _gps;
};
