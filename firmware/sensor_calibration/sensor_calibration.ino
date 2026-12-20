// Kalibrasi MPU6050 -> 6 posisi (accel) + bias gyro
// Board : TTGO T-OI PLUS (ESP32-C3)
//
// Konfigurasi sensor HARUS sama dengan imu_data_logger.ino (+-16 g, +-1000 dps, DLPF 21 Hz).
//
// Cara pakai:
//   1. Upload, buka Serial Monitor 115200.
//   2. Alat dibiarkan diam selama WARMUP_MS (sensor menghangat, bias gyro bergeser terhadap suhu).
//   3. Untuk tiap dari 6 posisi: letakkan alat sesuai instruksi di Serial, tekan tombol,
//      LED berkedip (jeda SETTLE_MS agar getaran tombol hilang), lalu LED menyala selama
//      pengukuran (N_SAMPLES). JANGAN menyentuh alat saat LED menyala.
//   4. Salin blok konstanta yang tercetak ke datalogger. Tekan tombol lagi untuk mencetak ulang.
//
// Hasil:
//   ACC_OFFSET[i] (LSB), ACC_SENS[i] (LSB/g), GYRO_BIAS[i] (LSB)
//   Koreksi: acc_g   = (raw - ACC_OFFSET) / ACC_SENS
//            gyro_dps = (raw - GYRO_BIAS) / GYRO_LSB    (GYRO_LSB = 32.8 untuk +-1000 dps)

#include <Wire.h>

// ---------- PIN TTGO T-OI PLUS (ESP32-C3) ----------
#define I2C_SDA 19
#define I2C_SCL 18
#define BUTTON_PIN 4
#define LED_PIN 3

// ---------- KONFIGURASI ----------
const int      MPU_ADDR        = 0x68;
const uint8_t  ACCEL_RANGE_IDX = 3;          // 3 = +-16 g
const uint8_t  GYRO_RANGE_IDX  = 2;          // 2 = +-1000 dps
const uint8_t  DLPF_IDX        = 4;          // 4 = 21 Hz
const int      ACCEL_LSB_NOM   = 16384 >> ACCEL_RANGE_IDX;   // 2048 LSB/g (nominal)

const uint32_t WARMUP_MS    = 60000;         // 0 = lewati pemanasan
const uint32_t SETTLE_MS    = 3000;          // jeda setelah tombol ditekan
const int      N_SAMPLES    = 500;           // 500 x 20 ms = 10 detik per posisi
const uint32_t SAMPLE_US    = 20000;         // 50 Hz

// Batas kelayakan: jika alat bergerak, posisi diulang
const float ACC_STD_MAX  = 20.0f;            // LSB
const float GYRO_STD_MAX = 6.0f;             // LSB

// ---------- POSISI ----------
// Sumbu yang menghadap ATAS membaca +1 g, yang menghadap BAWAH membaca -1 g.
struct Pose { const char* name; int axis; int sign; };
const Pose POSES[6] = {
  { "Z+  (sumbu Z menghadap ATAS, alat datar)",   2, +1 },
  { "Z-  (sumbu Z menghadap BAWAH, alat dibalik)", 2, -1 },
  { "X+  (sumbu X menghadap ATAS)",               0, +1 },
  { "X-  (sumbu X menghadap BAWAH)",              0, -1 },
  { "Y+  (sumbu Y menghadap ATAS)",               1, +1 },
  { "Y-  (sumbu Y menghadap BAWAH)",              1, -1 },
};

// ---------- DATA HASIL ----------
double meanV[6][6];                          // [posisi][ax ay az gx gy gz]
double accOffset[3], accSens[3], gyroBias[3];

// ---------- MPU6050 ----------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool initMPU() {
  bool ok = mpuWrite(0x6B, 0x80);
  delay(100);
  ok &= mpuWrite(0x6B, 0x01);
  delay(50);
  ok &= mpuWrite(0x1A, DLPF_IDX);
  ok &= mpuWrite(0x19, 0x00);
  ok &= mpuWrite(0x1B, GYRO_RANGE_IDX << 3);
  ok &= mpuWrite(0x1C, ACCEL_RANGE_IDX << 3);
  return ok;
}

// v = {ax, ay, az, gx, gy, gz}
bool readRaw(int16_t* v) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  v[0] = (int16_t)((b[0]  << 8) | b[1]);
  v[1] = (int16_t)((b[2]  << 8) | b[3]);
  v[2] = (int16_t)((b[4]  << 8) | b[5]);
  v[3] = (int16_t)((b[8]  << 8) | b[9]);
  v[4] = (int16_t)((b[10] << 8) | b[11]);
  v[5] = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

// ---------- TOMBOL & LED ----------
void waitPress() {
  while (digitalRead(BUTTON_PIN) == LOW) delay(10);          // pastikan sudah dilepas
  while (true) {
    digitalWrite(LED_PIN, (millis() / 500) % 2);             // kedip pelan = menunggu
    if (digitalRead(BUTTON_PIN) == LOW) {
      delay(30);
      if (digitalRead(BUTTON_PIN) == LOW) break;
    }
    delay(5);
  }
  while (digitalRead(BUTTON_PIN) == LOW) delay(10);          // tunggu dilepas
  delay(30);
  digitalWrite(LED_PIN, LOW);
}

void blinkFor(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    digitalWrite(LED_PIN, ((millis() - t0) / 150) % 2 == 0);
    delay(10);
  }
  digitalWrite(LED_PIN, LOW);
}

void fatalBlink() {
  while (true) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

// ---------- PENGUKURAN ----------
bool measurePose(int p) {
  double sum[6] = {0}, sq[6] = {0};
  digitalWrite(LED_PIN, HIGH);
  uint32_t next = micros();

  for (int i = 0; i < N_SAMPLES; i++) {
    while ((int32_t)(micros() - next) < 0) { }
    next += SAMPLE_US;
    int16_t v[6];
    if (!readRaw(v)) {
      digitalWrite(LED_PIN, LOW);
      Serial.println("  Error I2C, ulangi posisi ini.");
      return false;
    }
    for (int k = 0; k < 6; k++) { sum[k] += v[k]; sq[k] += (double)v[k] * v[k]; }
  }
  digitalWrite(LED_PIN, LOW);

  double m[6], sd[6];
  for (int k = 0; k < 6; k++) {
    m[k]  = sum[k] / N_SAMPLES;
    double var = sq[k] / N_SAMPLES - m[k] * m[k];
    sd[k] = sqrt(var > 0 ? var : 0);
  }

  Serial.printf("  rata-rata: ax=%.1f ay=%.1f az=%.1f | gx=%.1f gy=%.1f gz=%.1f\n",
                m[0], m[1], m[2], m[3], m[4], m[5]);
  Serial.printf("  std      : ax=%.1f ay=%.1f az=%.1f | gx=%.1f gy=%.1f gz=%.1f\n",
                sd[0], sd[1], sd[2], sd[3], sd[4], sd[5]);

  // 1. Alat harus diam
  for (int k = 0; k < 3; k++) {
    if (sd[k] > ACC_STD_MAX || sd[k + 3] > GYRO_STD_MAX) {
      Serial.println("  DITOLAK: alat bergerak/bergetar. Ulangi posisi ini.");
      return false;
    }
  }

  // 2. Orientasi harus sesuai instruksi (sumbu dominan benar dan tandanya benar)
  int ax = POSES[p].axis, sg = POSES[p].sign;
  int dom = 0;
  for (int k = 1; k < 3; k++) if (fabs(m[k]) > fabs(m[dom])) dom = k;
  if (dom != ax || m[ax] * sg < 0.8 * ACCEL_LSB_NOM) {
    Serial.println("  DITOLAK: orientasi tidak sesuai instruksi. Periksa sumbu yang menghadap atas.");
    return false;
  }

  for (int k = 0; k < 6; k++) meanV[p][k] = m[k];
  return true;
}

// ---------- HITUNG & CETAK ----------
void computeResults() {
  // Sumbu a: posisi (+) dan (-) ada di indeks berpasangan
  const int plusIdx[3]  = { 2, 4, 0 };   // posisi untuk X+, Y+, Z+
  const int minusIdx[3] = { 3, 5, 1 };   // posisi untuk X-, Y-, Z-
  for (int a = 0; a < 3; a++) {
    double hi = meanV[plusIdx[a]][a];
    double lo = meanV[minusIdx[a]][a];
    accOffset[a] = (hi + lo) / 2.0;
    accSens[a]   = (hi - lo) / 2.0;
  }
  // Bias gyro tidak bergantung orientasi: rata-rata dari semua 6 posisi
  for (int g = 0; g < 3; g++) {
    double s = 0;
    for (int p = 0; p < 6; p++) s += meanV[p][3 + g];
    gyroBias[g] = s / 6.0;
  }
}

void printResults() {
  Serial.println("\n================ HASIL KALIBRASI ================");
  Serial.println("// Salin ke datalogger (config: +-16 g, +-1000 dps, DLPF 21 Hz)");
  Serial.printf("const float ACC_OFFSET[3] = { %.2ff, %.2ff, %.2ff };   // LSB\n",
                accOffset[0], accOffset[1], accOffset[2]);
  Serial.printf("const float ACC_SENS[3]   = { %.2ff, %.2ff, %.2ff };   // LSB per g\n",
                accSens[0], accSens[1], accSens[2]);
  Serial.printf("const float GYRO_BIAS[3]  = { %.2ff, %.2ff, %.2ff };   // LSB\n",
                gyroBias[0], gyroBias[1], gyroBias[2]);

  Serial.println("\n-- Cek: besar vektor accel tiap posisi setelah dikoreksi (harus ~1.00 g) --");
  for (int p = 0; p < 6; p++) {
    double s2 = 0;
    for (int a = 0; a < 3; a++) {
      double g = (meanV[p][a] - accOffset[a]) / accSens[a];
      s2 += g * g;
    }
    Serial.printf("  %s -> %.4f g\n", POSES[p].name, sqrt(s2));
  }

  Serial.println("\n-- Cek: bias gyro per posisi (selisih antar posisi harus kecil, beberapa LSB) --");
  for (int p = 0; p < 6; p++)
    Serial.printf("  %s -> gx=%.1f gy=%.1f gz=%.1f\n", POSES[p].name,
                  meanV[p][3], meanV[p][4], meanV[p][5]);
  Serial.println("=================================================\n");
}

// ---------- SETUP & LOOP ----------
void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 2000) delay(10);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.println("\n--- Kalibrasi MPU6050 6 posisi ---");
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!initMPU()) {
    Serial.println("Gagal konfigurasi MPU6050. Cek kabel!");
    fatalBlink();
  }
  Serial.println("MPU6050 siap.");

  // Pemanasan: biarkan alat diam
  if (WARMUP_MS > 0) {
    Serial.printf("Pemanasan %lu detik, biarkan alat DIAM...\n", (unsigned long)(WARMUP_MS / 1000));
    uint32_t t0 = millis(), lastPrint = 0;
    while (millis() - t0 < WARMUP_MS) {
      digitalWrite(LED_PIN, ((millis() - t0) / 1000) % 2 == 0);
      if (millis() - lastPrint >= 10000) {
        lastPrint = millis();
        Serial.printf("  sisa %lu detik\n", (unsigned long)((WARMUP_MS - (millis() - t0)) / 1000));
      }
      delay(20);
    }
    digitalWrite(LED_PIN, LOW);
  }

  for (int p = 0; p < 6; p++) {
    bool ok = false;
    while (!ok) {
      Serial.printf("\n[%d/6] Posisikan: %s\n", p + 1, POSES[p].name);
      Serial.println("  Tekan tombol bila sudah siap, lalu jangan sentuh alat.");
      waitPress();
      Serial.printf("  Menunggu %lu detik agar tenang...\n", (unsigned long)(SETTLE_MS / 1000));
      blinkFor(SETTLE_MS);
      Serial.println("  Mengukur...");
      ok = measurePose(p);
    }
    Serial.println("  OK.");
  }

  computeResults();
  printResults();
  Serial.println("Selesai. Tekan tombol untuk mencetak ulang hasil.");
}

void loop() {
  if (digitalRead(BUTTON_PIN) == LOW) {
    delay(30);
    if (digitalRead(BUTTON_PIN) == LOW) {
      printResults();
      while (digitalRead(BUTTON_PIN) == LOW) delay(10);
    }
  }
  delay(10);
}
