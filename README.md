# Detektor Jatuh Lansia — ESP32 + MPU6050 + Buzzer + Telegram

Alat kecil yang ditempel di pinggang orang tua: sensor gerak MPU6050 merasakan
tubuh, ESP32 mendeteksi jatuh dari benturan lalu tubuh yang diam, buzzer
berbunyi keras di tempat, dan pesan peringatan langsung masuk ke Telegram
keluarga. Tombol batal mematikan buzzer dan mengirim kabar bahwa orangnya
baik-baik saja.

Video penjelasan (60 detik): https://www.youtube.com/shorts/oEJGGN5QOFc

## Cara kerja

Deteksi jatuh berjalan dalam 2 tahap, supaya guncangan biasa (jalan, duduk,
bangun dari kursi) tidak memicu alarm palsu:

1. **Benturan** — besarnya percepatan total
   (|a| = akar(ax² + ay² + az²)) melonjak melewati ambang **2,5 g**.
   Jalan biasa atau duduk tidak pernah setinggi itu; jatuh dari posisi
   berdiri selalu melewatinya.
2. **Diam** — setelah benturan, tubuh harus **diam selama 2 detik**:
   putaran (giroskop) di bawah 10 derajat/detik DAN percepatan kembali
   stabil di sekitar 1 g. Kalau orangnya langsung bangun dan bergerak lagi,
   itu bukan jatuh yang butuh pertolongan — alarm batal sendiri.

Begitu jatuh terkonfirmasi: buzzer berbunyi putus-putus (400 ms bunyi,
400 ms diam) sampai tombol batal ditekan, dan pesan Telegram dikirim sekali
ke chat keluarga. Kalau pengiriman pertama gagal karena WiFi belum
tersambung, pesan dicoba lagi selama alarm berbunyi. Tombol batal juga
mengirim pesan susulan "orangnya baik-baik saja" supaya keluarga tidak
panik.

Sensor dibaca tiap 50 milidetik (20 kali per detik). Setelah satu alarm
selesai, deteksi istirahat 5 detik sebelum memantau lagi.

## Wiring

| MPU6050 | ESP32 |
|---------|-------|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

| Komponen lain | ESP32 |
|---------------|-------|
| Buzzer + (aktif HIGH) | GPIO25 |
| Buzzer - | GND |
| Tombol batal kaki 1 | GPIO26 (INPUT_PULLUP, tekan = ke GND) |
| Tombol batal kaki 2 | GND |
| Adaptor USB 5 V | VIN ESP32 |

Alamat I2C MPU6050: **0x68** (pin AD0 modul ke GND). Skema lengkap:
`schematic.png`.

## Konfigurasi

Semua angka yang bisa diubah ada di bagian atas sketch
(`DetektorJatuhLansiaMpu6050.ino`): ambang benturan, batas diam giroskop,
durasi diam, interval baca, pola bunyi buzzer, dan debounce tombol.

Untuk Telegram, isi di sketch:

- `WIFI_SSID` dan `WIFI_PASS` — WiFi rumah.
- `BOT_TOKEN` — token bot dari @BotFather di Telegram.
- `CHAT_ID` — id chat keluarga (kirim satu pesan ke bot, lalu buka
  `https://api.telegram.org/bot<BOT_TOKEN>/getUpdates` untuk melihatnya).

Kalau tidak mau pakai Telegram, ubah `USE_TELEGRAM` menjadi `0` — buzzer
tetap berbunyi saat jatuh terdeteksi, dan kode WiFi/Telegram tidak ikut
di-compile.

## Library yang dibutuhkan

- Adafruit MPU6050 2.2.9
- Adafruit Unified Sensor 1.1.15
- Adafruit BusIO 1.17.4
- UniversalTelegramBot 1.3.0 (hanya bila `USE_TELEGRAM` 1)
- ArduinoJson 6.21.5 (hanya bila `USE_TELEGRAM` 1)

Semua library disertakan sebagai ZIP di folder `libraries/` — ekstrak ke
folder `libraries` Arduino IDE.

## Angka compile (terverifikasi)

Di-compile dengan `arduino-cli` 1.6.0, ESP32 core 4.0.0,
`--fqbn esp32:esp32:esp32`, 30 November 2026:

- Sketch: **1.097.449 byte (83%)** dari program storage (maks. 1.310.720 byte)
- RAM: **52.088 byte (15%)** dari dynamic memory (maks. 327.680 byte)
- File sketch: 14.598 byte

Angka datasheet MPU6050 (InvenSense): akselerometer 3 sumbu + giroskop
3 sumbu, rentang default ±2 g / ±250 derajat/detik, resolusi 16-bit.

## Lisensi

MIT — lihat `LICENSE`.
