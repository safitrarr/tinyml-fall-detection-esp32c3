// Datalogger MPU6050 -> microSD (CSV) untuk dataset deteksi jatuh + ADL  (chunked RAM buffer)
// Board : TTGO T-OI PLUS (ESP32-C3)
//
// Cara kerja:
//   - Selama merekam, semua sampel disimpan di RAM (SD tidak disentuh sama sekali).
//   - Buffer dipecah jadi potongan 8 KB (bukan 1 blok besar), sehingga memakai heap yang
//     terfragmentasi dan kapasitasnya jauh lebih besar daripada versi satu-blok.
//   - Saat tombol stop ditekan (atau buffer penuh), seluruh data ditulis ke SD sebagai CSV.
//   - Sampling 50 Hz memakai jadwal absolut micros(), tanpa RTOS dan tanpa FSM.
//
// Tombol: tekan singkat = mulai rekam (setelah jeda START_DELAY_MS) / berhenti rekam
//         tekan lama (>= 800 ms, saat tidak merekam) = ganti label (LED berkedip sesuai nomor label)
// File  : /L<label>_<nomor>.csv  (contoh: /L02_005.csv), nama sesuai 8.3
//
// Kalibrasi: nilai offset/skala accel (6 posisi) dan bias gyro dari sensor_calibration.ino
//   diterapkan langsung di firmware. Data CSV tetap berupa int16 pada skala NOMINAL
//   (2048 LSB/g, 32.8 LSB/dps), jadi format kolom tidak berubah. APPLY_CAL = false -> data mentah.
//
// PERINGATAN: jika daya terputus / alat reset sebelum rekaman dihentikan, seluruh sesi hilang.

#include <Wire.h>
#include <SPI.h>
#include <SD.h>

// ---------- PIN TTGO T-OI PLUS (ESP32-C3) ----------
#define I2C_SDA 19
#define I2C_SCL 18
#define SD_MISO 2
#define SD_MOSI 7
#define SD_SCK  6
#define SD_CS   10
#define BUTTON_PIN 4
#define LED_PIN 3
#define BUZZER_PIN 5   // buzzer aktif: GPIO5 -> buzzer -> GND (HIGH = bunyi)

// ---------- KONFIGURASI ----------
const int      MPU_ADDR       = 0x68;
const uint32_t SAMPLE_US      = 20000;       // 50 Hz
const uint32_t START_DELAY_MS = 3000;        // jeda LED berkedip setelah tombol ditekan; 0 = langsung rekam
const size_t   MAX_SAMPLES    = 9000;        // batas atas buffer: 9000 x 20 ms = 180 detik
const size_t   RESERVE_BYTES  = 40 * 1024;   // heap yang disisakan untuk SD/file/printf

// Konfigurasi sensor (header CSV dan faktor konversi dihitung otomatis dari nilai ini)
const uint8_t  ACCEL_RANGE_IDX = 3;          // 0=+-2g  1=+-4g  2=+-8g  3=+-16g
const uint8_t  GYRO_RANGE_IDX  = 2;          // 0=+-250 1=+-500 2=+-1000 3=+-2000 dps
const uint8_t  DLPF_IDX        = 4;          // 3=44 Hz, 4=21 Hz, 5=10 Hz  (register CONFIG 0x1A)
const uint16_t DLPF_HZ[]       = {260, 184, 94, 44, 21, 10, 5};

const int   ACCEL_G   = 2 << ACCEL_RANGE_IDX;
const int   ACCEL_LSB = 16384 >> ACCEL_RANGE_IDX;
const int   GYRO_DPS  = 250 << GYRO_RANGE_IDX;
const float GYRO_LSB  = 131.0f / (1 << GYRO_RANGE_IDX);

// ---------- KALIBRASI (hasil sensor_calibration.ino; hanya berlaku untuk +-16 g, +-1000 dps, DLPF 21 Hz) ----------
const bool  APPLY_CAL = true;
const float ACC_OFFSET[3] = { -7.13f, 11.68f, 129.99f };       // LSB
const float ACC_SENS[3]   = { 2044.67f, 2049.70f, 2072.49f };  // LSB per g
const float GYRO_BIAS[3]  = { 51.14f, 50.00f, 4.82f };         // LSB

// Daftar label (ganti sesuai protokol pengambilan data). Indeks = nomor di nama file.
const char* LABELS[] = { "ADL", "FALL" };   // hanya kelas; kode tugas (D/H/F) dan subjek dicatat di luar alat
const int NUM_LABELS = sizeof(LABELS) / sizeof(LABELS[0]);
int labelIdx = 0;

const uint32_t DEBOUNCE_MS   = 30;
const uint32_t LONG_PRESS_MS = 800;

// ---------- DATA ----------
struct Sample {          // 16 byte per sampel
  uint32_t t_us;
  int16_t ax, ay, az, gx, gy, gz;
};

// Harus didefinisikan SEBELUM fungsi pertama (Arduino menyisipkan prototipe otomatis di sana)
enum ButtonEvent { EV_NONE, EV_SHORT, EV_LONG };

// Buffer dipecah jadi potongan kecil: malloc blok besar gagal bila heap terfragmentasi,
// sedangkan potongan 8 KB bisa mengisi sisa-sisa heap.
const size_t CHUNK_SAMPLES = 500;                                    // 500 x 16 B = 8 KB per potong
const size_t MAX_CHUNKS    = (MAX_SAMPLES + CHUNK_SAMPLES - 1) / CHUNK_SAMPLES;
Sample* chunks[MAX_CHUNKS];
size_t  capacity = 0;
inline Sample& S(size_t i) { return chunks[i / CHUNK_SAMPLES][i % CHUNK_SAMPLES]; }
char    namaFile[24];


// ---------- KOREKSI KALIBRASI ----------
inline int16_t clamp16(float v) {
  long r = lroundf(v);
  if (r > 32767) r = 32767;
  if (r < -32768) r = -32768;
  return (int16_t)r;
}
// Koreksi ke skala nominal: (raw - offset) / sens * LSB_nominal
inline int16_t calAcc(int16_t raw, int i) {
  return clamp16(((float)raw - ACC_OFFSET[i]) * ((float)ACCEL_LSB / ACC_SENS[i]));
}
inline int16_t calGyro(int16_t raw, int i) {
  return clamp16((float)raw - GYRO_BIAS[i]);
}

// ---------- MPU6050 ----------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool initMPU() {
  bool ok = mpuWrite(0x6B, 0x80);               // reset perangkat
  delay(100);
  ok &= mpuWrite(0x6B, 0x01);                   // bangun, clock = PLL gyro X
  delay(50);
  ok &= mpuWrite(0x1A, DLPF_IDX);               // CONFIG: low-pass filter
  ok &= mpuWrite(0x19, 0x00);                   // SMPLRT_DIV=0: register diperbarui 1 kHz, kita poll 50 Hz
  ok &= mpuWrite(0x1B, GYRO_RANGE_IDX << 3);    // GYRO_CONFIG
  ok &= mpuWrite(0x1C, ACCEL_RANGE_IDX << 3);   // ACCEL_CONFIG
  return ok;
}

// Baca 14 byte (accel, suhu, gyro). Mengisi s kecuali t_us.
bool readMPU(Sample& s) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();   // urutan pengambilan byte pasti

  s.ax = (int16_t)((b[0]  << 8) | b[1]);
  s.ay = (int16_t)((b[2]  << 8) | b[3]);
  s.az = (int16_t)((b[4]  << 8) | b[5]);
  // b[6], b[7] = suhu (dilewati)
  s.gx = (int16_t)((b[8]  << 8) | b[9]);
  s.gy = (int16_t)((b[10] << 8) | b[11]);
  s.gz = (int16_t)((b[12] << 8) | b[13]);

  if (APPLY_CAL) {
    s.ax = calAcc(s.ax, 0); s.ay = calAcc(s.ay, 1); s.az = calAcc(s.az, 2);
    s.gx = calGyro(s.gx, 0); s.gy = calGyro(s.gy, 1); s.gz = calGyro(s.gz, 2);
  }
  return true;
}

// ---------- TOMBOL (non-blocking, event saat tombol dilepas) ----------
ButtonEvent pollButton() {
  static int lastRead = HIGH, stable = HIGH;
  static uint32_t tChange = 0, tPress = 0;

  int r = digitalRead(BUTTON_PIN);
  uint32_t now = millis();
  if (r != lastRead) { tChange = now; lastRead = r; }

  if ((now - tChange) > DEBOUNCE_MS && r != stable) {
    stable = r;
    if (stable == LOW) {
      tPress = now;
    } else {
      return (now - tPress >= LONG_PRESS_MS) ? EV_LONG : EV_SHORT;
    }
  }
  return EV_NONE;
}

// ---------- LED ----------
void blinkN(int n) {
  for (int i = 0; i < n; i++) {
    digitalWrite(LED_PIN, HIGH); delay(150);
    digitalWrite(LED_PIN, LOW);  delay(150);
  }
}

// Bip buzzer (blocking, hanya dipanggil di luar loop sampling atau sebelum t0 diset)
void beepN(int n, uint32_t onMs = 100, uint32_t offMs = 100) {
  for (int i = 0; i < n; i++) {
    digitalWrite(BUZZER_PIN, HIGH); delay(onMs);
    digitalWrite(BUZZER_PIN, LOW);
    if (i < n - 1) delay(offMs);
  }
}

void fatalBlink() {   // kesalahan fatal saat startup: LED berkedip cepat terus
  while (true) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

void countdown(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    digitalWrite(LED_PIN, ((millis() - t0) / 250) % 2 == 0);
    delay(10);
  }
  digitalWrite(LED_PIN, LOW);
}

// ---------- TULIS BUFFER KE SD ----------
bool saveToFile(File& f, size_t count) {
  static char chunk[1024];
  size_t pos = 0;
  uint32_t lastBlink = millis();
  bool led = false;

  for (size_t i = 0; i < count; i++) {
    const Sample& s = S(i);
    pos += snprintf(chunk + pos, sizeof(chunk) - pos, "%lu,%d,%d,%d,%d,%d,%d\n",
                    (unsigned long)s.t_us, s.ax, s.ay, s.az, s.gx, s.gy, s.gz);

    if (pos > sizeof(chunk) - 64 || i == count - 1) {
      if (f.write((const uint8_t*)chunk, pos) != pos) return false;
      pos = 0;
      if (millis() - lastBlink >= 150) {            // LED berkedip = sedang menyimpan
        lastBlink = millis();
        led = !led;
        digitalWrite(LED_PIN, led);
      }
    }
  }
  f.flush();
  return true;
}

// ---------- SATU SESI REKAM ----------
void recordSession() {
  // 1. Buat file baru (sekalian memastikan SD berfungsi sebelum merekam)
  int idx = 1;
  do {
    snprintf(namaFile, sizeof(namaFile), "/L%02d_%03d.csv", labelIdx, idx);
    idx++;
  } while (SD.exists(namaFile));

  File f = SD.open(namaFile, FILE_WRITE);
  if (!f) {
    Serial.println("Error: gagal membuat file!");
    beepN(1, 800);                              // bip panjang = gagal
    blinkN(3);
    return;
  }
  f.printf("# label=%s fs=%d Hz accel=+-%d g (%d LSB/g) gyro=+-%d dps (%.1f LSB/dps) dlpf=%d Hz",
           LABELS[labelIdx], (int)(1000000UL / SAMPLE_US), ACCEL_G, ACCEL_LSB,
           GYRO_DPS, GYRO_LSB, (int)DLPF_HZ[DLPF_IDX]);
  if (APPLY_CAL) {
    f.printf(" cal=6pos acc_offset=%.2f,%.2f,%.2f acc_sens=%.2f,%.2f,%.2f gyro_bias=%.2f,%.2f,%.2f\n",
             ACC_OFFSET[0], ACC_OFFSET[1], ACC_OFFSET[2],
             ACC_SENS[0], ACC_SENS[1], ACC_SENS[2],
             GYRO_BIAS[0], GYRO_BIAS[1], GYRO_BIAS[2]);
  } else {
    f.print(" cal=none\n");
  }
  f.print("t_us,ax,ay,az,gx,gy,gz\n");

  Serial.printf(">>> SIAP: %s  label=%s\n", namaFile, LABELS[labelIdx]);
  if (START_DELAY_MS > 0) countdown(START_DELAY_MS);
  beepN(1);                                     // 1 bip = mulai rekam (sebelum t0 diset)

  // 2. Rekam ke RAM. Tidak ada Serial / SD di bagian ini.
  size_t   count = 0;
  uint32_t i2cErrors = 0, missedTicks = 0;
  bool     bufferFull = false;

  Serial.println(">>> MEREKAM (tekan tombol untuk berhenti)");
  digitalWrite(LED_PIN, HIGH);
  uint32_t t0 = micros();
  uint32_t nextTick = t0;                       // sampel pertama langsung

  while (true) {
    if (pollButton() != EV_NONE) break;         // tombol apa pun = berhenti

    uint32_t now = micros();
    int32_t remain = (int32_t)(nextTick - now);
    if (remain > 0) {
      if (remain > 2500) delay(1);              // tidur kasar; 2,5 ms terakhir busy-wait
      continue;
    }

    nextTick += SAMPLE_US;                      // jadwal absolut, tidak drift
    if ((int32_t)(now - nextTick) >= 0) {       // tertinggal >= 1 interval
      missedTicks++;
      nextTick = now + SAMPLE_US;
    }

    if (readMPU(S(count))) {
      S(count).t_us = now - t0;
      count++;
      if (count >= capacity) { bufferFull = true; break; }
    } else {
      i2cErrors++;
    }
  }
  digitalWrite(LED_PIN, LOW);
  beepN(2);                                     // 2 bip = rekam berhenti (sebelum simpan ke SD)

  if (count == 0) {
    Serial.println(">>> BERHENTI: tidak ada sampel, file dihapus.");
    f.close();
    SD.remove(namaFile);
    return;
  }

  // 3. Statistik interval dan simpan ke SD
  uint32_t dtMin = 0xFFFFFFFF, dtMax = 0;
  for (size_t i = 1; i < count; i++) {
    uint32_t dt = S(i).t_us - S(i - 1).t_us;
    if (dt < dtMin) dtMin = dt;
    if (dt > dtMax) dtMax = dt;
  }

  Serial.printf(">>> BERHENTI%s. Menyimpan %u sampel...\n",
                bufferFull ? " (buffer penuh)" : "", (unsigned)count);
  uint32_t tSave = millis();
  bool ok = saveToFile(f, count);
  f.close();
  digitalWrite(LED_PIN, LOW);
  tSave = millis() - tSave;

  Serial.printf("File: %s | sampel: %u | durasi: %.1f s | waktu simpan: %lu ms\n",
                namaFile, (unsigned)count, S(count - 1).t_us / 1e6f, (unsigned long)tSave);
  if (count > 1) {
    float meanMs = (S(count - 1).t_us - S(0).t_us) / 1000.0f / (count - 1);
    Serial.printf("Interval ms  min=%.2f  rata2=%.2f  maks=%.2f\n",
                  dtMin / 1000.0f, meanMs, dtMax / 1000.0f);
  }
  Serial.printf("Tick terlewat: %lu | error I2C: %lu\n",
                (unsigned long)missedTicks, (unsigned long)i2cErrors);
  if (!ok) Serial.println("PERINGATAN: gagal menulis ke SD, data tidak lengkap!");

  if (ok) {
    blinkN(2);
  } else {
    beepN(1, 800);                              // bip panjang = gagal simpan
    blinkN(5);
  }
}

void cycleLabel() {
  labelIdx = (labelIdx + 1) % NUM_LABELS;
  Serial.print("Label aktif: "); Serial.print(labelIdx);
  Serial.print(" = "); Serial.println(LABELS[labelIdx]);
  blinkN(labelIdx + 1);
}

// ---------- SETUP & LOOP ----------
void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 2000) delay(10);   // jangan menggantung jika tanpa USB

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println("\n--- Datalogger MPU6050 50 Hz (buffer penuh per sesi) ---");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!initMPU()) {
    Serial.println("Gagal konfigurasi MPU6050. Cek kabel!");
    fatalBlink();
  }
  Serial.println("MPU6050 siap.");

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS)) {
    Serial.println("Gagal membaca SD Card!");
    fatalBlink();
  }
  Serial.println("SD Card siap.");

  // Alokasi buffer setelah SD siap, supaya sisa heap yang dihitung akurat.
  // Ambil potongan 8 KB sampai heap bebas tinggal RESERVE_BYTES (atau MAX_SAMPLES tercapai).
  Serial.printf("Heap bebas: %u B | blok terbesar: %u B\n",
                (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMaxAllocHeap());

  size_t nChunks = 0;
  while (nChunks < MAX_CHUNKS &&
         ESP.getFreeHeap() > RESERVE_BYTES + CHUNK_SAMPLES * sizeof(Sample)) {
    Sample* p = (Sample*)malloc(CHUNK_SAMPLES * sizeof(Sample));
    if (p == nullptr) break;
    chunks[nChunks++] = p;
  }
  capacity = nChunks * CHUNK_SAMPLES;
  if (capacity > MAX_SAMPLES) capacity = MAX_SAMPLES;
  if (capacity < 500) {
    Serial.println("Gagal mengalokasikan buffer RAM!");
    fatalBlink();
  }
  Serial.printf("Buffer: %u sampel (~%u detik per sesi) | heap sisa: %u B\n",
                (unsigned)capacity, (unsigned)(capacity * SAMPLE_US / 1000000UL),
                (unsigned)ESP.getFreeHeap());

  Serial.println("Daftar label (tekan lama untuk ganti):");
  for (int i = 0; i < NUM_LABELS; i++) {
    Serial.print("  "); Serial.print(i); Serial.print(" = "); Serial.println(LABELS[i]);
  }
  Serial.print("Label aktif: "); Serial.println(LABELS[labelIdx]);
  Serial.println("Tekan singkat tombol untuk mulai/stop rekam.\n");
}

void loop() {
  ButtonEvent e = pollButton();
  if (e == EV_SHORT)     recordSession();
  else if (e == EV_LONG) cycleLabel();
  delay(5);
}
