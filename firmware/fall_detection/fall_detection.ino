// =====================================================================
// fall_detection.ino  -  Deteksi jatuh real-time (1D-CNN int8 + Complementary Filter)
// Board : TTGO T-OI PLUS (ESP32-C3)  |  Core esp32 3.3.0  |  Board: ESP32C3 Dev Module
//
// Alur: MPU6050 50 Hz -> kalibrasi -> g/dps -> Complementary Filter -> z-score -> int8
//       -> ring buffer 100 sampel -> TFLite Micro tiap 50 sampel -> peringatan buzzer.
//
// Bagian sensor (konfigurasi, kalibrasi, konversi) meniru imu_data_logger.ino
// yang dipakai merekam dataset. Dua task FreeRTOS:
//   - sensorTask  (prioritas tinggi): baca sensor tiap 20 ms, filter, isi ring buffer.
//   - inferTask   (prioritas rendah): jalankan model, putuskan jatuh/tidak, bunyikan buzzer,
//                                     catat log ke microSD, buka/tutup file sesi.
//
// Session logging behavior used for the formal device evaluation:
//   1. Tombol = MULAI / BERHENTI sesi rekam (tekan singkat, aksi saat tombol DILEPAS). Penanda 'M' dihapus.
//        - 1 sesi = 1 file /LOG_nnn.csv (nomor naik tiap SESI, bukan tiap boot).
//        - Di luar sesi: sensor tetap berjalan (filter & buffer terus terisi), tetapi TIDAK ada
//          inferensi, log, atau alarm.
//        - Counter (n_window, n_positif, n_normal, n_alarm, tick_terlewat, error_i2c) di-nol-kan
//          di awal tiap sesi, jadi syarat sesi valid (tick_terlewat = 0, error_i2c = 0) berlaku per sesi.
//   2. Kolom baru t_sampel_ms = millis() sampel TERBARU di window (bukan waktu inferensi selesai).
//        Window mencakup 2 detik sampai t_sampel_ms. t_ms tetap dicatat (waktu inferensi selesai).
//   3. Baris '#' di awal log memuat nama file, sesi_mulai_ms, dan parameter (threshold dst.).
//        Subjek/skenario TIDAK dicatat di firmware: catat di lembar pencatatan (nomor file -> subjek, skenario, ulangan).
//        Semua waktu (t_ms, t_sampel_ms, sesi_mulai_ms) = millis() sejak boot.
//   4. Deteksi tidak bergantung pada SD: bila file log gagal dibuka, sesi tetap mulai (3 bip pendek
//        = PERINGATAN tanpa log). Untuk pengujian, 3 bip pendek setelah tombol dilepas = trial TIDAK terekam.
//   5. SD diinisialisasi sekali saat boot; file dibuka/ditutup oleh inferTask.
//        (Stack inferTask dinaikkan ke 16 KB karena operasi file kini terjadi di task itu.)
//
// LOG SD: tipe W = hasil tiap window | A = alarm
//   Kolom: tipe,t_ms,t_sampel_ms,p,puncak_a_g,puncak_gyro_dps,infer_ms,total_ms,push_maks_us,
//          tick_terlewat,error_i2c,n_window,n_positif,n_normal,n_alarm
//     total_ms = waktu siklus inferensi (salin window + Invoke + keputusan)
//     push_maks_us = waktu pushSample terlama sejak baris sebelumnya
//     n_* = COUNTER KUMULATIF sejak awal sesi (n_positif = window dengan p >= threshold;
//           n_alarm = keputusan akhir setelah konfirmasi & cooldown)
//
// ISYARAT (LED + buzzer):
//   boot siap                     : 1 bip pendek
//   boot siap, SD gagal           : 3 bip pendek
//   tekan+lepas tombol -> sesi MULAI    : 1 bip pendek, LED menyala terus selama sesi
//   tekan+lepas tombol -> sesi BERHENTI : 2 bip pendek, LED mati
//   sesi mulai TANPA log (SD gagal): 3 bip pendek; deteksi & alarm tetap jalan, tetapi TIDAK ada file log
//   alarm jatuh                   : 3 bip panjang
//   LED berkedip cepat            : penulisan SD gagal di tengah sesi (berlanjut sampai sesi berikutnya dimulai)
//
// The frozen model_data.h and scaler.h are included next to this sketch.
// Participant-derived test vectors are not included in the public package. Serial Monitor: 115200 baud.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>

#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/system_setup.h"
#include "tensorflow/lite/schema/schema_generated.h"

#include "model_data.h"
#include "scaler.h"

// ---------- PIN TTGO T-OI PLUS (ESP32-C3), sama dengan datalogger ----------
#define I2C_SDA    19
#define I2C_SCL    18
#define LED_PIN    3
#define BUZZER_PIN 5      // buzzer aktif: HIGH = bunyi
#define BUTTON_PIN 4      // tombol (aktif LOW): tekan singkat (aksi saat dilepas) = mulai/berhenti sesi
#define SD_MISO    2
#define SD_MOSI    7
#define SD_SCK     6
#define SD_CS      10

// ---------- SENSOR (HARUS sama dengan datalogger saat merekam dataset) ----------
const int      MPU_ADDR        = 0x68;
const uint32_t SAMPLE_MS       = 20;       // 50 Hz
const uint8_t  ACCEL_RANGE_IDX = 3;        // +-16 g
const uint8_t  GYRO_RANGE_IDX  = 2;        // +-1000 dps
const uint8_t  DLPF_IDX        = 4;        // 21 Hz
const float    ACCEL_LSB       = 2048.0f;  // nominal, sama dengan konversi di notebook
const float    GYRO_LSB        = 32.8f;    // nominal, sama dengan konversi di notebook

// Kalibrasi 6 posisi (sama dengan imu_data_logger.ino). Nilai ini khusus untuk perangkat ini.
const bool  APPLY_CAL = true;
const float ACC_OFFSET[3] = { -7.13f, 11.68f, 129.99f };       // LSB
const float ACC_SENS[3]   = { 2044.67f, 2049.70f, 2072.49f };  // LSB per g
const float GYRO_BIAS[3]  = { 51.14f, 50.00f, 4.82f };         // LSB

// ---------- INFERENSI & PERINGATAN ----------
constexpr int      kInferEvery     = 50;      // inferensi tiap 50 sampel baru (1 detik), sama dengan stride data latih
constexpr int      kConfirmWindows = 1;       // jumlah window berurutan di atas threshold sebelum alarm (naikkan untuk mengurangi alarm palsu)
constexpr uint32_t kCooldownMs     = 5000;    // jeda minimal antar alarm
constexpr int      kTensorArenaSize = 12 * 1024;  // model memakai sekitar 5,8 KB
constexpr bool     kPrintEveryInference = true;   // cetak 1 baris tiap inferensi ke Serial (bila USB terpasang)
constexpr uint32_t kLongPressMs    = 30;      // lama tekan minimum (ms) agar dihitung; aksi terjadi saat tombol dilepas

alignas(16) static uint8_t tensor_arena[kTensorArenaSize];

// ---------- KALIBRASI (identik dengan datalogger) ----------
static inline int16_t clamp16(float v) {
  long r = lroundf(v);
  if (r > 32767) r = 32767;
  if (r < -32768) r = -32768;
  return (int16_t)r;
}
static inline int16_t calAcc(int16_t raw, int i) {
  return clamp16(((float)raw - ACC_OFFSET[i]) * (ACCEL_LSB / ACC_SENS[i]));
}
static inline int16_t calGyro(int16_t raw, int i) {
  return clamp16((float)raw - GYRO_BIAS[i]);
}

// ---------- MPU6050 (identik dengan datalogger) ----------
static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}
static bool initMPU() {
  bool ok = mpuWrite(0x6B, 0x80);               // reset perangkat
  delay(100);
  ok &= mpuWrite(0x6B, 0x01);                   // bangun, clock = PLL gyro X
  delay(50);
  ok &= mpuWrite(0x1A, DLPF_IDX);               // low-pass filter 21 Hz
  ok &= mpuWrite(0x19, 0x00);                   // SMPLRT_DIV = 0
  ok &= mpuWrite(0x1B, GYRO_RANGE_IDX << 3);
  ok &= mpuWrite(0x1C, ACCEL_RANGE_IDX << 3);
  return ok;
}
// Baca sensor lalu kalibrasi -> int16 pada skala nominal (seperti isi CSV dataset)
static bool readMPU(int16_t out[6]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  int16_t ax = (int16_t)((b[0] << 8) | b[1]);
  int16_t ay = (int16_t)((b[2] << 8) | b[3]);
  int16_t az = (int16_t)((b[4] << 8) | b[5]);
  int16_t gx = (int16_t)((b[8] << 8) | b[9]);
  int16_t gy = (int16_t)((b[10] << 8) | b[11]);
  int16_t gz = (int16_t)((b[12] << 8) | b[13]);
  if (APPLY_CAL) {
    ax = calAcc(ax, 0); ay = calAcc(ay, 1); az = calAcc(az, 2);
    gx = calGyro(gx, 0); gy = calGyro(gy, 1); gz = calGyro(gz, 2);
  }
  out[0] = ax; out[1] = ay; out[2] = az; out[3] = gx; out[4] = gy; out[5] = gz;
  return true;
}

// ---------- RING BUFFER FITUR (int8, sudah ternormalisasi & terkuantisasi) ----------
static int8_t   ring[kWindow][kChannels];
static float    ringMagA[kWindow];       // |a| per sampel (g)
static float    ringMagG[kWindow];       // |gyro| per sampel (dps)
static uint32_t ringT[kWindow];          // millis() tiap sampel
static int      ringHead = 0;            // indeks tulis berikutnya (= sampel tertua bila sudah penuh)
static uint32_t totalSamples = 0;
static uint32_t sinceInfer = 0;
static portMUX_TYPE ringMux = portMUX_INITIALIZER_UNLOCKED;

static TaskHandle_t inferTaskHandle = nullptr;
static volatile uint32_t missedTicks = 0, i2cErrors = 0;
static volatile uint32_t gPushMaxUs = 0;       // pushSample terlama sejak inferensi terakhir (us); hanya statistik
static volatile bool     gSdFail    = false;   // true bila penulisan ke SD gagal di tengah sesi
static volatile bool     gToggleReq = false;   // diset oleh pollButton (saat tombol dilepas), dilayani inferTask
// Counter hasil inferensi (kumulatif sejak awal sesi), hanya diubah oleh inferTask
static uint32_t gNWindow = 0, gNPositif = 0, gNNormal = 0, gNAlarm = 0;

static int8_t quantizeInput(float x, int ch) {
  float z = (x - kMean[ch]) / kStd[ch];
  long q = lrintf(z / kInScale) + kInZeroPoint;
  if (q < -128) q = -128;
  if (q > 127) q = 127;
  return (int8_t)q;
}

// Proses satu sampel TERKALIBRASI (int16 skala nominal): konversi satuan -> Complementary Filter -> 9 fitur -> int8
// tMs = millis() saat sampel diambil
static void pushSample(const int16_t s[6], uint32_t tMs) {
  static bool  cfInit = false;
  static float u[3];

  float acc[3] = { s[0] / ACCEL_LSB, s[1] / ACCEL_LSB, s[2] / ACCEL_LSB };        // g
  float gyr[3] = { s[3] / GYRO_LSB,  s[4] / GYRO_LSB,  s[5] / GYRO_LSB };         // dps

  float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (an < 1e-6f) return;                                                          // sensor error: lewati
  float a_hat[3] = { acc[0] / an, acc[1] / an, acc[2] / an };

  if (!cfInit) {
    for (int i = 0; i < 3; i++) u[i] = a_hat[i];
    cfInit = true;
  } else {
    const float kDeg2Rad = 0.017453292519943295f;
    float w[3] = { gyr[0] * kDeg2Rad, gyr[1] * kDeg2Rad, gyr[2] * kDeg2Rad };
    float c[3] = { w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0] };   // w x u
    float un[3];
    for (int i = 0; i < 3; i++) un[i] = kAlpha * (u[i] - c[i] * kDt) + (1.0f - kAlpha) * a_hat[i];
    float nn = sqrtf(un[0] * un[0] + un[1] * un[1] + un[2] * un[2]);
    for (int i = 0; i < 3; i++) u[i] = un[i] / nn;
  }

  // Urutan kanal sama dengan data latih: ax ay az | gx gy gz | ux uy uz
  float f[kChannels] = { acc[0], acc[1], acc[2], gyr[0], gyr[1], gyr[2], u[0], u[1], u[2] };
  int8_t q[kChannels];
  for (int c = 0; c < kChannels; c++) q[c] = quantizeInput(f[c], c);

  float magG = sqrtf(gyr[0] * gyr[0] + gyr[1] * gyr[1] + gyr[2] * gyr[2]);

  bool notify = false;
  portENTER_CRITICAL(&ringMux);
  for (int c = 0; c < kChannels; c++) ring[ringHead][c] = q[c];
  ringMagA[ringHead] = an;
  ringMagG[ringHead] = magG;
  ringT[ringHead] = tMs;
  ringHead = (ringHead + 1) % kWindow;
  totalSamples++;
  if (totalSamples >= (uint32_t)kWindow) {
    // Inferensi pertama saat window pertama penuh, lalu tiap kInferEvery sampel
    if (totalSamples == (uint32_t)kWindow || ++sinceInfer >= (uint32_t)kInferEvery) { sinceInfer = 0; notify = true; }
  }
  portEXIT_CRITICAL(&ringMux);

  if (notify && inferTaskHandle) xTaskNotifyGive(inferTaskHandle);
}

// Salin 100 sampel terakhir ke dst sesuai urutan waktu (tertua -> terbaru)
// dan hitung puncak |a| (g) dan puncak |gyro| (dps) pada window itu.
// tLast = millis() sampel terbaru di window.
static void snapshotWindow(int8_t* dst, float* peakA, float* peakG, uint32_t* tLast) {
  static float ca[kWindow], cg[kWindow];                  // salinan lokal (hanya dipakai inferTask)
  uint32_t tl;
  portENTER_CRITICAL(&ringMux);
  int first = ringHead;                                   // sampel tertua
  int n1 = kWindow - first;
  memcpy(dst, &ring[first][0], (size_t)n1 * kChannels);
  memcpy(dst + (size_t)n1 * kChannels, &ring[0][0], (size_t)first * kChannels);
  memcpy(ca, &ringMagA[first], (size_t)n1 * sizeof(float));
  memcpy(ca + n1, &ringMagA[0], (size_t)first * sizeof(float));
  memcpy(cg, &ringMagG[first], (size_t)n1 * sizeof(float));
  memcpy(cg + n1, &ringMagG[0], (size_t)first * sizeof(float));
  tl = ringT[(first + kWindow - 1) % kWindow];            // sampel terbaru
  portEXIT_CRITICAL(&ringMux);
  float ma = 0.0f, mg = 0.0f;                             // pencarian maksimum di luar bagian kritis
  for (int i = 0; i < kWindow; i++) { if (ca[i] > ma) ma = ca[i]; if (cg[i] > mg) mg = cg[i]; }
  *peakA = ma; *peakG = mg; *tLast = tl;
}

// ---------- TASK SENSOR ----------
static void sensorTask(void*) {
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    if (!xTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_MS))) missedTicks++;   // jadwal absolut, tidak drift
    uint32_t ts = millis();                                                  // waktu sampel
    int16_t s[6];
    if (!readMPU(s)) { i2cErrors++; continue; }
    uint32_t tp0 = micros();
    pushSample(s, ts);
    uint32_t tp = micros() - tp0;
    if (tp > gPushMaxUs) gPushMaxUs = tp;
  }
}

// ---------- BUZZER ----------
static void beep(int n, uint32_t onMs, uint32_t offMs) {
  for (int i = 0; i < n; i++) {
    digitalWrite(BUZZER_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(onMs));
    digitalWrite(BUZZER_PIN, LOW);
    if (i < n - 1) vTaskDelay(pdMS_TO_TICKS(offMs));
  }
}
static void alertFall() {                                 // hanya dipanggil saat sesi aktif
  digitalWrite(LED_PIN, HIGH);
  beep(3, 200, 100);                                      // 3 bip panjang = alarm jatuh
  digitalWrite(LED_PIN, HIGH);                            // LED tetap menyala selama sesi
}

// ---------- LOG KE microSD (satu file per sesi) ----------
static File     logFile;
static bool     sdOk = false;            // SD.begin berhasil
static bool     gSession = false;        // true selama sesi (deteksi aktif); hanya diubah inferTask
static bool     gLogging = false;        // true bila file log sesi berhasil dibuka (deteksi tetap jalan bila false)
static int      gFileIdx = 1;            // nomor file berikutnya yang dicoba
static uint32_t gSessionStartMs = 0;

static bool openSession() {
  if (!sdOk) sdOk = SD.begin(SD_CS);                      // coba lagi bila saat boot gagal
  if (!sdOk) return false;
  char name[24];
  int idx = gFileIdx;
  do { snprintf(name, sizeof(name), "/LOG_%03d.csv", idx++); } while (SD.exists(name) && idx < 1000);
  if (SD.exists(name)) return false;                      // semua nomor terpakai
  logFile = SD.open(name, FILE_WRITE);
  if (!logFile) return false;
  gSessionStartMs = millis();
  size_t n = logFile.printf("# deteksi_jatuh_v3 file=%s sesi_mulai_ms=%lu threshold=%.2f konfirmasi=%d cooldown_ms=%lu infer_tiap=%d_sampel\n",
                            name, (unsigned long)gSessionStartMs, kThreshold, kConfirmWindows,
                            (unsigned long)kCooldownMs, kInferEvery);
  if (n == 0) { logFile.close(); return false; }
  logFile.print("tipe,t_ms,t_sampel_ms,p,puncak_a_g,puncak_gyro_dps,infer_ms,total_ms,push_maks_us,tick_terlewat,error_i2c,n_window,n_positif,n_normal,n_alarm\n");
  logFile.flush();
  gFileIdx = idx;
  Serial.printf("Sesi MULAI -> %s\n", name);
  return true;
}
static void closeSession() {
  if (logFile) { logFile.flush(); logFile.close(); }
  Serial.printf("Sesi BERHENTI | window=%lu positif=%lu alarm=%lu tick terlewat=%lu error I2C=%lu\n",
                (unsigned long)gNWindow, (unsigned long)gNPositif, (unsigned long)gNAlarm,
                (unsigned long)missedTicks, (unsigned long)i2cErrors);
}
// Cek hasil penulisan: bila gagal, tandai agar LED memberi peringatan
static inline void sdCheck(size_t n) {
  if (!logFile || n == 0 || logFile.getWriteError()) gSdFail = true;
}
static void logWindow(char type, uint32_t tMs, uint32_t tSampelMs, float p, float pa, float pg,
                      float inferMs, float totalMs, uint32_t pushMaxUs) {
  if (!gSession || !gLogging) return;
  size_t n = logFile.printf("%c,%lu,%lu,%.4f,%.2f,%.0f,%.1f,%.1f,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
                            type, (unsigned long)tMs, (unsigned long)tSampelMs, p, pa, pg, inferMs, totalMs,
                            (unsigned long)pushMaxUs, (unsigned long)missedTicks, (unsigned long)i2cErrors,
                            (unsigned long)gNWindow, (unsigned long)gNPositif, (unsigned long)gNNormal, (unsigned long)gNAlarm);
  sdCheck(n);
  logFile.flush();
}

// ---------- INFERENSI ----------
static tflite::MicroInterpreter* gInterp = nullptr;
static TfLiteTensor* gInput = nullptr;
static TfLiteTensor* gOutput = nullptr;

static int      gConsecutive = 0;
static uint32_t gLastAlertMs = 0;
static bool     gEverAlerted = false;

// Nol-kan semua state sesi (dipanggil tepat setelah file sesi berhasil dibuka)
static void resetSessionState() {
  gConsecutive = 0; gLastAlertMs = 0; gEverAlerted = false;
  gNWindow = 0; gNPositif = 0; gNNormal = 0; gNAlarm = 0;
  missedTicks = 0; i2cErrors = 0; gPushMaxUs = 0;
  gSdFail = false;
}

// Mulai/berhenti sesi (dipanggil dari inferTask)
static void toggleSession() {
  if (!gSession) {
    gLogging = openSession();                             // false bila SD tidak ada / gagal
    resetSessionState();
    gSession = true;                                      // deteksi tetap dimulai walau tanpa log
    digitalWrite(LED_PIN, HIGH);                          // LED menyala selama sesi
    if (gLogging) {
      beep(1, 100, 0);                                    // 1 bip pendek = sesi mulai, log aktif
    } else {
      Serial.println("PERINGATAN: sesi mulai TANPA log (SD tidak bisa dibuka)");
      beep(3, 80, 80);                                    // 3 bip pendek = mendeteksi tetapi tidak merekam
    }
  } else {
    gSession = false;
    closeSession();                                       // aman bila tidak ada file (logFile kosong)
    gLogging = false;
    digitalWrite(LED_PIN, LOW);
    beep(2, 100, 100);                                    // 2 bip pendek = sesi berhenti
  }
}

// Satu siklus: ambil window -> Invoke -> keputusan -> log -> alarm (hanya saat sesi aktif)
static void handleInference() {
  if (!gSession) return;

  uint32_t tCycle0 = micros();                            // awal siklus (salin window + Invoke + keputusan)
  float peakA, peakG;
  uint32_t tLast;
  snapshotWindow(gInput->data.int8, &peakA, &peakG, &tLast);
  uint32_t t0 = micros();
  TfLiteStatus st = gInterp->Invoke();
  uint32_t dtUs = micros() - t0;
  if (st != kTfLiteOk) { Serial.println("Invoke() GAGAL"); return; }

  int   qo = gOutput->data.int8[0];
  float p  = (qo - kOutZeroPoint) * kOutScale;
  bool  positive = (p >= kThreshold);
  gConsecutive = positive ? gConsecutive + 1 : 0;
  uint32_t now = millis();
  float inferMs = dtUs / 1000.0f;
  float totalMs = (micros() - tCycle0) / 1000.0f;
  uint32_t pushMaxUs = gPushMaxUs; gPushMaxUs = 0;        // baca & reset (statistik, benturan kecil dengan sensorTask tidak masalah)

  gNWindow++;
  if (positive) gNPositif++; else gNNormal++;

  logWindow('W', now, tLast, p, peakA, peakG, inferMs, totalMs, pushMaxUs);
  if (kPrintEveryInference) {
    Serial.printf("[%7.1f s] p=%.3f %s | |a|max=%.2f g | |gyro|max=%.0f dps | infer=%.1f ms | tick terlewat=%lu | error I2C=%lu\n",
                  now / 1000.0f, p, positive ? "<<JATUH?" : "       ", peakA, peakG, inferMs,
                  (unsigned long)missedTicks, (unsigned long)i2cErrors);
  }

  if (gConsecutive >= kConfirmWindows && (!gEverAlerted || now - gLastAlertMs >= kCooldownMs)) {
    Serial.printf("!!! JATUH TERDETEKSI (p=%.3f) pada t=%.1f s\n", p, now / 1000.0f);
    gNAlarm++;
    logWindow('A', now, tLast, p, peakA, peakG, inferMs, totalMs, pushMaxUs);
    gEverAlerted = true;
    gLastAlertMs = now;
    gConsecutive = 0;
    alertFall();
  }
}

static void inferTask(void*) {
  for (;;) {
    // Bangun tiap ada sinyal dari sensorTask, atau tiap 50 ms supaya permintaan tombol cepat dilayani
    uint32_t got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
    if (gToggleReq) { gToggleReq = false; toggleSession(); }
    if (got) handleInference();
  }
}

// ---------- TOMBOL: tekan singkat = mulai/berhenti sesi, aksi saat tombol DILEPAS (seperti datalogger) ----------
static void pollButton() {
  static int      lastRead = HIGH, stable = HIGH;
  static uint32_t tChange = 0, tDown = 0;
  int r = digitalRead(BUTTON_PIN);
  uint32_t now = millis();
  if (r != lastRead) { tChange = now; lastRead = r; }
  if ((now - tChange) > 30 && r != stable) {              // debounce 30 ms
    stable = r;
    if (stable == LOW) {
      tDown = tChange;                                     // tombol baru ditekan (waktu tepi turun)
    } else if (tChange - tDown >= kLongPressMs) {          // dilepas: lama tekan = tepi naik - tepi turun
      gToggleReq = true;                                   // satu tekan+lepas = satu permintaan
    }
  }
}

// ---------- SETUP & LOOP ----------
void setup() {
  Serial.begin(115200);
  uint32_t tw = millis();
  while (!Serial && millis() - tw < 2000) delay(10);
  delay(500);

  pinMode(LED_PIN, OUTPUT);   digitalWrite(LED_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Serial.println("\n--- Deteksi Jatuh 1D-CNN int8 (ESP32-C3) v3 ---");

  // Model
  const tflite::Model* model = tflite::GetModel(g_model_data);
  if (model->version() != TFLITE_SCHEMA_VERSION) {
    Serial.println("Versi skema model tidak cocok!");
    while (true) delay(1000);
  }
  static tflite::MicroMutableOpResolver<7> resolver;
  resolver.AddConv2D(); resolver.AddExpandDims(); resolver.AddFullyConnected(); resolver.AddLogistic();
  resolver.AddMaxPool2D(); resolver.AddMean(); resolver.AddReshape();

  static tflite::MicroInterpreter interpreter(model, resolver, tensor_arena, kTensorArenaSize);
  if (interpreter.AllocateTensors() != kTfLiteOk) {
    Serial.println("AllocateTensors() GAGAL - perbesar kTensorArenaSize");
    while (true) delay(1000);
  }
  gInterp = &interpreter;
  gInput = interpreter.input(0);
  gOutput = interpreter.output(0);
  bool ok = gInput->type == kTfLiteInt8 && gInput->dims->size == 3 && gInput->dims->data[1] == kWindow &&
            gInput->dims->data[2] == kChannels;
  if (!ok) { Serial.println("Bentuk input model tidak cocok dengan scaler.h!"); while (true) delay(1000); }
  Serial.printf("Model siap. Arena terpakai %u dari %d byte\n", (unsigned)interpreter.arena_used_bytes(), kTensorArenaSize);

  // Sensor
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!initMPU()) {
    Serial.println("Gagal konfigurasi MPU6050. Cek kabel!");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
  }
  delay(200);
  Serial.println("MPU6050 siap.");
  Serial.printf("Inferensi tiap %d sampel | threshold %.2f | konfirmasi %d window | cooldown %lu ms\n",
                kInferEvery, kThreshold, kConfirmWindows, (unsigned long)kCooldownMs);

  // SD: diinisialisasi sekali di sini; file sesi dibuka saat tombol dilepas
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdOk = SD.begin(SD_CS);
  if (!sdOk) Serial.println("PERINGATAN: SD gagal dibuka. Deteksi tetap bisa jalan tetapi tanpa log (SD dicoba lagi saat sesi dimulai).");

  // Task: sensor lebih tinggi dari inferensi supaya sampling 50 Hz tidak terganggu
  xTaskCreate(inferTask,  "infer",  16384, nullptr, 2, &inferTaskHandle);
  xTaskCreate(sensorTask, "sensor", 4096,  nullptr, 4, nullptr);

  Serial.println("Siap. Diamkan perangkat ~2 detik, lalu tekan singkat tombol (aksi saat dilepas) untuk MULAI/BERHENTI sesi.\n");

  // Isyarat siap (karena saat pengujian tanpa USB tidak ada Serial Monitor)
  digitalWrite(LED_PIN, HIGH);
  if (!sdOk) { for (int i = 0; i < 3; i++) { digitalWrite(BUZZER_PIN, HIGH); delay(80); digitalWrite(BUZZER_PIN, LOW); delay(80); } }
  else { digitalWrite(BUZZER_PIN, HIGH); delay(100); digitalWrite(BUZZER_PIN, LOW); }
  digitalWrite(LED_PIN, LOW);
}

// LED berkedip cepat terus-menerus bila penulisan SD gagal di tengah sesi
static void ledSdFail() {
  if (!gSdFail) return;
  static uint32_t t = 0;
  uint32_t now = millis();
  if (now - t >= 100) { t = now; digitalWrite(LED_PIN, !digitalRead(LED_PIN)); }
}

void loop() {
  pollButton();
  ledSdFail();
  delay(10);
}
