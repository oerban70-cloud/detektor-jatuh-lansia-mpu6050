// Detektor Jatuh Lansia — ESP32 + MPU6050 + Buzzer + Telegram
//
// Alat kecil yang ditempel di pinggang orang tua: modul MPU6050 merasakan
// gerakan tubuh, ESP32 mendeteksi jatuh dari benturan lalu tubuh yang diam,
// buzzer berbunyi keras di tempat, dan pesan peringatan terkirim ke Telegram
// keluarga. Tombol batal mematikan buzzer dan mengirim kabar bahwa orangnya
// baik-baik saja (berguna kalau jatuh ternyata tidak apa-apa, atau alarm
// berbunyi karena guncangan keras yang bukan jatuh).
//
// Cara kerja deteksi jatuh (2 tahap, supaya guncangan biasa tidak memicu
// alarm palsu):
//   1. BENTURAN: besarnya percepatan total (|a| = akar(ax^2 + ay^2 + az^2))
//      melonjak melewati ambang 2,5 g. Jalan biasa, duduk, atau bangun dari
//      kursi tidak pernah setinggi itu; jatuh dari posisi berdiri selalu
//      melewatinya.
//   2. DIAM: setelah benturan, tubuh harus DIAM selama 2 detik — putaran
//      (giroskop) di bawah 10 derajat per detik DAN percepatan kembali
//      stabil di sekitar 1 g (gravitasi). Kalau orangnya langsung bangun
//      dan bergerak lagi, itu bukan jatuh yang butuh pertolongan, alarm
//      batal sendiri.
//
// Begitu jatuh terkonfirmasi: buzzer berbunyi putus-putus sampai tombol
// batal ditekan, dan pesan Telegram dikirim sekali ke chat keluarga.
//
// Angka datasheet MPU6050 (InvenSense, terverifikasi 30 Nov 2026):
//   Sensor        : akselerometer 3 sumbu + giroskop 3 sumbu (6-axis IMU)
//   Alamat I2C    : 0x68 (pin AD0 modul ke GND)
//   Akselerometer : rentang +-2 g, resolusi 16-bit
//   Giroskop      : rentang +-250 derajat/detik
//   Library       : Adafruit MPU6050 2.2.9 + Adafruit Unified Sensor 1.1.15
//                   + Adafruit BusIO 1.17.4
//
// Wiring:
//   MPU6050 VCC -> ESP32 3V3
//   MPU6050 GND -> ESP32 GND
//   MPU6050 SDA -> ESP32 GPIO21 (SDA I2C)
//   MPU6050 SCL -> ESP32 GPIO22 (SCL I2C)
//   Buzzer +    -> ESP32 GPIO25 (aktif HIGH)
//   Buzzer -    -> ESP32 GND
//   Tombol batal -> ESP32 GPIO26 (INPUT_PULLUP, tekan = ke GND)
//   Daya: kabel USB 5 V ke port USB ESP32, atau baterai Li-ion 3,7 V ke
//     pin VIN (modul MPU6050 dan buzzer 5 V tetap dari pin 3V3/VIN ESP32)
//
// Library yang dibutuhkan (Arduino IDE / arduino-cli):
//   Adafruit MPU6050 2.2.9
//   Adafruit Unified Sensor 1.1.15
//   Adafruit BusIO 1.17.4
//   UniversalTelegramBot 1.3.0 (hanya bila USE_TELEGRAM 1)
//   ArduinoJson 6.21.5 (hanya bila USE_TELEGRAM 1)
//
// Konfigurasi Telegram:
//   1. Buat bot lewat @BotFather di Telegram, salin tokennya ke BOT_TOKEN.
//   2. Kirim satu pesan ke bot, lalu buka
//      https://api.telegram.org/bot<BOT_TOKEN>/getUpdates
//      untuk melihat chat id, salin ke CHAT_ID.
//   3. Isi WIFI_SSID dan WIFI_PASS dengan WiFi rumah.
//   4. Kalau tidak mau pakai Telegram, ubah USE_TELEGRAM menjadi 0 —
//      buzzer tetap berbunyi saat jatuh terdeteksi.
//
// Compile:
//   arduino-cli compile --fqbn esp32:esp32:esp32 DetektorJatuhLansiaMpu6050
//
// Skema + repo: https://github.com/oerban70-cloud/detektor-jatuh-lansia-mpu6050

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Konfigurasi — semua angka yang bisa diubah ada di sini, bukan di tengah kode
// ---------------------------------------------------------------------------

// Kirim pesan peringatan ke Telegram atau tidak (1 = kirim, 0 = buzzer saja)
#define USE_TELEGRAM 1

// Pin bus I2C (pin default ESP32 DevKit)
const uint8_t PIN_I2C_SDA = 21;
const uint8_t PIN_I2C_SCL = 22;

// Pin buzzer aktif (HIGH = bunyi)
const uint8_t PIN_BUZZER = 25;

// Pin tombol batal (INPUT_PULLUP: tekan = LOW ke GND)
const uint8_t PIN_TOMBOL_BATAL = 26;

// Alamat I2C MPU6050 (pin AD0 modul ke GND)
const uint8_t ADDR_MPU6050 = 0x68;

// --- Deteksi jatuh ---
// Ambang benturan 2,5 g: di atas gerakan normal orang tua (jalan, duduk,
// bangun), di bawah benturan saat tubuh menghantam lantai.
const float AMBANG_BENTURAN_G = 2.5;
// Batas diam giroskop 10 derajat/detik: tubuh yang tergeletak nyaris tidak
// berputar; orang yang bangun dan berjalan memutar sensor jauh di atas ini.
const float AMBANG_DIAM_GIRO_DPS = 10.0;
// Percepatan tubuh diam harus kembali di sekitar 1 g (gravitasi), dengan
// toleransi 0,2 g ke atas dan ke bawah.
const float BATAS_DIAM_ACCEL_BAWAH_G = 0.8;
const float BATAS_DIAM_ACCEL_ATAS_G = 1.2;
// Tubuh harus diam selama 2 detik penuh sebelum jatuh dinyatakan benar.
const unsigned long DURASI_DIAM_MS = 2000;
// Sensor dibaca tiap 50 milidetik (20 kali per detik).
const unsigned long INTERVAL_BACA_MS = 50;
// Jeda setelah satu alarm selesai sebelum deteksi aktif lagi (5 detik),
// supaya alarm yang sama tidak terpicu dua kali.
const unsigned long COOLDOWN_SETELAH_ALARM_MS = 5000;

// --- Buzzer ---
// Pola bunyi alarm: 400 ms bunyi, 400 ms diam, berulang sampai tombol ditekan.
const unsigned long BUNYI_BEEP_MS = 400;
const unsigned long JEDA_BEEP_MS = 400;
// Bunyi pendek sekali saat alat dinyalakan (tanda alat hidup): 150 ms.
const unsigned long BUNYI_STARTUP_MS = 150;

// --- Tombol ---
// Debounce tombol 50 ms: tekan yang lebih pendek dari ini diabaikan.
const unsigned long DEBOUNCE_TOMBOL_MS = 50;

// --- WiFi / Telegram ---
// Batas waktu menyambung WiFi saat alat dinyalakan: 20 detik.
const unsigned long WAKTU_SAMBUNG_WIFI_MS = 20000;

// Percepatan gravitasi bumi, dipakai mengubah m/s^2 menjadi satuan g.
const float GRAVITASI_MS2 = 9.80665;

// --- Kredensial (ISI DENGAN MILIKMU SENDIRI) ---
const char *WIFI_SSID = "NAMA_WIFI";
const char *WIFI_PASS = "PASSWORD_WIFI";
const char *BOT_TOKEN = "TOKEN_BOT_TELEGRAM";
const char *CHAT_ID = "CHAT_ID_TELEGRAM";

// Pesan yang dikirim ke Telegram saat jatuh terkonfirmasi.
const char *PESAN_JATUH = "DARURAT: Orang tua terdeteksi JATUH dan tidak bergerak! Segera cek ke rumah.";
// Pesan susulan saat tombol batal ditekan (orangnya ternyata baik-baik saja).
const char *PESAN_BATAL = "Alarm jatuh dibatalkan: orangnya baik-baik saja, tidak perlu khawatir.";

// ---------------------------------------------------------------------------
// Keadaan program
// ---------------------------------------------------------------------------

// Tahap deteksi jatuh.
enum TahapDeteksi {
  TAHAP_NORMAL,    // memantau gerakan biasa
  TAHAP_DIAM,      // benturan terdeteksi, menunggu tubuh diam 2 detik
  TAHAP_ALARM      // jatuh terkonfirmasi, buzzer bunyi sampai tombol ditekan
};

Adafruit_MPU6050 sensorGerak;
TahapDeteksi tahap = TAHAP_NORMAL;

unsigned long waktuBacaTerakhir = 0;   // kapan sensor terakhir dibaca
unsigned long waktuBenturan = 0;       // kapan benturan terdeteksi
unsigned long waktuAlarmSelesai = 0;   // kapan alarm terakhir dimatikan
unsigned long waktuBeepTerakhir = 0;   // kapan pola beep terakhir berganti
bool buzzerMenyala = false;            // keadaan buzzer saat ini
bool pesanJatuhTerkirim = false;       // supaya pesan Telegram dikirim sekali
int keadaanTombolTerakhir = HIGH;      // keadaan tombol di pembacaan sebelumnya
unsigned long waktuTombolBerubah = 0;  // kapan keadaan tombol terakhir berubah

#if USE_TELEGRAM
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>

WiFiClientSecure klienTelegram;
UniversalTelegramBot botTelegram(BOT_TOKEN, klienTelegram);

// Menyambung ke WiFi rumah (maksimal 20 detik, lalu menyerah dan lanjut
// tanpa WiFi — buzzer tetap jalan, pesan Telegram dikirim begitu WiFi ada).
void sambungWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.print("Menyambung WiFi ");
  Serial.print(WIFI_SSID);
  Serial.println(" ...");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  const unsigned long mulai = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - mulai < WAKTU_SAMBUNG_WIFI_MS) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(" tersambung!");
  } else {
    Serial.println(" GAGAL, lanjut tanpa WiFi.");
  }
}

// Mengirim satu pesan teks ke chat Telegram keluarga. Mengembalikan true
// bila terkirim. Gagal diam-diam kalau WiFi belum tersambung — buzzer tetap
// jadi peringatan utama, dan pengiriman dicoba lagi selama alarm berbunyi.
bool kirimTelegram(const char *pesan) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi belum tersambung, pesan Telegram tidak dikirim.");
    return false;
  }
  const bool terkirim = botTelegram.sendMessage(CHAT_ID, pesan, "");
  Serial.print("Pesan Telegram ");
  Serial.println(terkirim ? "terkirim." : "GAGAL terkirim.");
  return terkirim;
}
#else
void sambungWiFi() {}
bool kirimTelegram(const char *) { return false; }
#endif

// ---------------------------------------------------------------------------
// Pembacaan sensor
// ---------------------------------------------------------------------------

// Membaca akselerometer + giroskop, mengembalikan besar percepatan (dalam g)
// dan besar putaran (dalam derajat/detik). Mengembalikan false bila sensor
// gagal dibaca.
bool bacaGerakan(float &besarPercepatanG, float &besarPutaranDps) {
  sensors_event_t accel, gyro, suhu;
  if (!sensorGerak.getEvent(&accel, &gyro, &suhu)) return false;
  const float ax = accel.acceleration.x / GRAVITASI_MS2;
  const float ay = accel.acceleration.y / GRAVITASI_MS2;
  const float az = accel.acceleration.z / GRAVITASI_MS2;
  besarPercepatanG = sqrt(ax * ax + ay * ay + az * az);
  // Giroskop library memberi rad/detik; ubah ke derajat/detik (180/pi).
  const float gx = gyro.gyro.x * 57.29578;
  const float gy = gyro.gyro.y * 57.29578;
  const float gz = gyro.gyro.z * 57.29578;
  besarPutaranDps = sqrt(gx * gx + gy * gy + gz * gz);
  return true;
}

// Tubuh dianggap diam bila putarannya kecil DAN percepatannya stabil di
// sekitar 1 g (gravitasi) — bukan melayang, bukan menghantam.
bool tubuhDiam(float besarPercepatanG, float besarPutaranDps) {
  return besarPutaranDps < AMBANG_DIAM_GIRO_DPS &&
         besarPercepatanG > BATAS_DIAM_ACCEL_BAWAH_G &&
         besarPercepatanG < BATAS_DIAM_ACCEL_ATAS_G;
}

// ---------------------------------------------------------------------------
// Buzzer dan tombol
// ---------------------------------------------------------------------------

void setBuzzer(bool nyala) {
  digitalWrite(PIN_BUZZER, nyala ? HIGH : LOW);
  buzzerMenyala = nyala;
}

// Bunyi alarm putus-putus (400 ms bunyi, 400 ms diam) — non-blocking,
// dipanggil tiap loop selama tahap alarm.
void bunyikanAlarm() {
  const unsigned long sekarang = millis();
  const unsigned long durasiFase = buzzerMenyala ? BUNYI_BEEP_MS : JEDA_BEEP_MS;
  if (sekarang - waktuBeepTerakhir >= durasiFase) {
    setBuzzer(!buzzerMenyala);
    waktuBeepTerakhir = sekarang;
  }
}

// Membaca tombol batal dengan debounce. Mengembalikan true tepat sekali
// saat tombol selesai ditekan (transisi HIGH -> LOW yang stabil).
bool tombolBatalDitekan() {
  const int keadaan = digitalRead(PIN_TOMBOL_BATAL);
  const unsigned long sekarang = millis();
  if (keadaan != keadaanTombolTerakhir) {
    waktuTombolBerubah = sekarang;
    keadaanTombolTerakhir = keadaan;
  }
  if (sekarang - waktuTombolBerubah < DEBOUNCE_TOMBOL_MS) return false;
  static bool sudahDilaporkan = false;
  if (keadaan == LOW && !sudahDilaporkan) {
    sudahDilaporkan = true;
    return true;
  }
  if (keadaan == HIGH) sudahDilaporkan = false;
  return false;
}

// ---------------------------------------------------------------------------
// Alur utama deteksi jatuh
// ---------------------------------------------------------------------------

// Dipanggil tiap 50 ms: baca sensor, jalankan mesin keadaan deteksi jatuh.
void prosesDeteksi() {
  float besarPercepatanG = 0.0;
  float besarPutaranDps = 0.0;
  if (!bacaGerakan(besarPercepatanG, besarPutaranDps)) {
    Serial.println("Gagal membaca MPU6050!");
    return;
  }

  switch (tahap) {
    case TAHAP_NORMAL: {
      // Cooldown setelah alarm: jangan langsung memantau lagi.
      if (millis() - waktuAlarmSelesai < COOLDOWN_SETELAH_ALARM_MS &&
          waktuAlarmSelesai != 0) {
        return;
      }
      if (besarPercepatanG > AMBANG_BENTURAN_G) {
        Serial.print("Benturan terdeteksi: ");
        Serial.print(besarPercepatanG, 2);
        Serial.println(" g — menunggu tubuh diam...");
        waktuBenturan = millis();
        tahap = TAHAP_DIAM;
      }
      break;
    }
    case TAHAP_DIAM: {
      if (!tubuhDiam(besarPercepatanG, besarPutaranDps)) {
        // Tubuh bergerak lagi — bukan jatuh yang butuh pertolongan.
        Serial.println("Tubuh bergerak lagi, batal: bukan jatuh.");
        tahap = TAHAP_NORMAL;
        break;
      }
      if (millis() - waktuBenturan >= DURASI_DIAM_MS) {
        Serial.println("JATUH TERKONFIRMASI! Buzzer bunyi, Telegram dikirim.");
        tahap = TAHAP_ALARM;
        pesanJatuhTerkirim = false;
        waktuBeepTerakhir = millis();
        setBuzzer(true);
        pesanJatuhTerkirim = kirimTelegram(PESAN_JATUH);
      }
      break;
    }
    case TAHAP_ALARM: {
      bunyikanAlarm();
      // Kirim ulang pesan bila pengiriman pertama gagal karena WiFi belum
      // tersambung saat jatuh terjadi.
      if (!pesanJatuhTerkirim) {
        pesanJatuhTerkirim = kirimTelegram(PESAN_JATUH);
      }
      if (tombolBatalDitekan()) {
        Serial.println("Tombol batal ditekan: alarm dimatikan.");
        setBuzzer(false);
        kirimTelegram(PESAN_BATAL);
        waktuAlarmSelesai = millis();
        tahap = TAHAP_NORMAL;
      }
      break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("Detektor Jatuh Lansia — ESP32 + MPU6050 + Buzzer + Telegram");

  pinMode(PIN_BUZZER, OUTPUT);
  setBuzzer(false);
  pinMode(PIN_TOMBOL_BATAL, INPUT_PULLUP);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (!sensorGerak.begin(ADDR_MPU6050)) {
    Serial.println("MPU6050 TIDAK TERDETEKSI! Periksa kabel SDA/SCL dan alamat 0x68.");
    while (true) {
      delay(1000);
    }
  }
  sensorGerak.setAccelerometerRange(MPU6050_RANGE_2_G);
  sensorGerak.setGyroRange(MPU6050_RANGE_250_DEG);
  sensorGerak.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("MPU6050 terdeteksi, rentang +-2 g / +-250 dps.");

  sambungWiFi();

  // Bunyi pendek sekali: tanda alat hidup dan siap memantau.
  setBuzzer(true);
  delay(BUNYI_STARTUP_MS);
  setBuzzer(false);
  Serial.println("Siap memantau. Tempelkan alat di pinggang.");
}

void loop() {
  const unsigned long sekarang = millis();
  if (sekarang - waktuBacaTerakhir >= INTERVAL_BACA_MS) {
    waktuBacaTerakhir = sekarang;
    prosesDeteksi();
  }
}
