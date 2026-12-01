# Kontrol-Mixer — Pengendali Kecepatan Motor DC PID Berbasis ESP32

Sistem kendali kecepatan motor DC *closed-loop* yang dibangun di atas **ESP32** dan **FreeRTOS**, dilengkapi dengan pengendali PID 50 Hz, umpan balik encoder Hall kuadratur 4x, pembalikan arah putaran yang aman, layar 7-segmen 4-digit dengan tombol fisik, antarmuka baris perintah (CLI) UART, penyimpanan persisten NVS, serta dasbor telemetri WiFi WebSocket waktu nyata dengan analisis respons undak (*step-response*).

---

## Fitur

- **Kendali PID Waktu Nyata (50 Hz / 20 ms)**
  - Pengukuran RPM terfilter *low-pass* (`RPM_FILTER_ALPHA = 0.3`).
  - *Derivative-on-measurement* (`D = -Kd * d(RPM)/dt`) untuk menghindari lonjakan derivatif (*derivative kick*) saat terjadi perubahan *setpoint*.
  - *Anti-windup* integrasi bersyarat yang dibatasi pada rentang `[0, maxPwmDuty]` (PWM 10-bit pada frekuensi 5 kHz, `0..1023`).
- **Dekoding Encoder Kuadratur 4x**
  - *Interrupt handler* cepat beratribut `IRAM_ATTR` (`encoderIsr`) yang membaca `GPIO_IN_REG` secara langsung menggunakan tabel pencarian 16-status (`QUADRATURE_DECODE_TABLE`).
- **Pembalikan Arah Putaran yang Aman**
  - Dapat dipicu melalui Dasbor Web, perintah CLI `DIR`, atau tombol fisik opsional (`PIN_BUTTON_DIR` pada `GPIO36`).
  - Otomatis memutus PWM ke `0` dan menunggu motor berhenti (`DIR_CHANGE_MIN_STOP_MS = 400 ms`, hingga `DIR_CHANGE_MAX_STOP_MS = 3000 ms` atau `RPM < 3`) sebelum mengubah logika `IN1`/`IN2` pada L298N. Arah putaran selalu diatur ulang ke Maju (*Forward*) saat perangkat melakukan *reboot*.
- **Antarmuka Pada Perangkat (7-Segmen + Tombol Tekan)**
  - Layar 7-segmen 4-digit yang di-*multiplex* langsung melalui GPIO (dapat dikonfigurasi melalui `DISPLAY_COMMON_ANODE` dan `DISPLAY_USE_TRANSISTOR`).
  - Ubah nilai `SP`, `KP`, `KI`, dan `KD` langsung pada perangkat keras, atau pilih profil *tuning* PID bawaan (`PID_PROFILES`).
- **Dasbor Web WiFi & WebSocket Waktu Nyata**
  - Antarmuka web tertanam (`http://<ip>` atau `http://motorpid.local`) yang mengalirkan data telemetri pada frekuensi 5 Hz melalui port WebSocket `81`.
  - Grafik langsung RPM vs. *Setpoint* berdurasi 30 detik, pengalih tema gelap/terang, prasetel *setpoint* cepat, pengaturan parameter gain PID, tombol profil PID, metrik analisis respons undak otomatis (*rise time* ke 90%, persentase *overshoot*, *settling time* ±5%, serta galat keadaan tunak / *steady-state error*), telemetri FreeRTOS, dan ekspor data ke CSV (`motor_pid_telemetry.csv`).
  - Mode *Access Point* cadangan otomatis (`WIFI_AP_SSID = "MotorPID-Setup"` / `WIFI_AP_PASSWORD = "motorpid123"`) yang dilengkapi halaman konfigurasi `/wifi`.
- **Konfigurasi Persisten (NVS)**
  - Menyimpan `SystemConfig` (gain PID, *setpoint*, `maxPwmDuty`, `encoderCpr`, dan kredensial WiFi) ke memori flash ESP32 (`Preferences`) dengan validasi CRC-32 (`calculateCrc32`) serta penyimpanan otomatis tertunda (*debounced*) selama 2 detik (`CONFIG_SAVE_DELAY_MS = 2000`).
- **Arsitektur Multi-Core FreeRTOS**
  - Tugas kendali yang kritis terhadap waktu, pembacaan tombol, *multiplexing* layar, CLI UART, dan penyimpanan NVS disematkan (*pinned*) ke **Core 1**; sedangkan koneksi WiFi, server HTTP, dan WebSocket diisolasi pada **Core 0**.

---

## Struktur Proyek

```text
Kontrol--Mixer/
├── README.md
├── motor_pid_esp32.ino            # Sketsa Arduino IDE
└── src/
    └── platformio/                # Proyek PlatformIO mandiri
        ├── .gitignore
        ├── platformio.ini         # Konfigurasi board, monitor & pustaka ESP32
        └── src/
            └── main.cpp           # Titik masuk utama C++ PlatformIO
```

Baik `motor_pid_esp32.ino` maupun `src/platformio/src/main.cpp` berbagi basis kode C++ terstandarisasi yang sama serta mendukung API PWM LEDC Arduino-ESP32 versi v2.x maupun v3.x.

---

## Perangkat Keras & Pengkabelan

### Daftar Komponen (Bill of Materials)

- **MCU**: ESP32 DevKit V1 (30-pin)
- **Driver Motor**: L298N (lepaskan jumper `ENA` untuk mengaktifkan kendali kecepatan PWM)
- **Motor**: Gearmotor DC 12V JGA25-370 dengan encoder kuadratur efek Hall
- **Layar**: Layar LED 7-segmen 4-digit 12-pin (bawaan: *Common Cathode*, koneksi GPIO langsung tanpa transistor)
- **Tombol**: 3 tombol tekan (`MODE`, `UP`, `DOWN`) + 1 tombol arah opsional (`DIR`) dengan **resistor *pull-up* eksternal 10 kΩ ke 3.3V**

> **Catatan Penting Mengenai Resistor Pull-Up:** Pin `GPIO34`, `GPIO35`, `GPIO36 (VP)`, dan `GPIO39 (VN)` pada ESP32 merupakan pin khusus input (*input-only*) dan **tidak memiliki resistor *pull-up* internal**. Hubungkan resistor *pull-up* eksternal 10 kΩ ke `3V3` pada setiap pin tombol (tombol bekerja secara *active-LOW* ke `GND`).

### Konfigurasi Pin (Pinout)

#### Driver Motor (L298N) & Encoder

| Makro | GPIO ESP32 | Keterangan |
| :--- | :---: | :--- |
| `PIN_MOTOR_ENA` | `2` | PWM `ENA` L298N (5 kHz, 10-bit); lepaskan jumper `ENA` |
| `PIN_MOTOR_IN1` | `26` | `IN1` L298N |
| `PIN_MOTOR_IN2` | `27` | `IN2` L298N |
| `PIN_ENCODER_A` | `18` | Kanal A encoder Hall (`INPUT_PULLUP`, kabel kuning) |
| `PIN_ENCODER_B` | `19` | Kanal B encoder Hall (`INPUT_PULLUP`, kabel hijau) |

#### Tombol Tekan (Active-LOW)

| Makro | GPIO ESP32 | Keterangan |
| :--- | :---: | :--- |
| `PIN_BUTTON_MODE` | `34` | *Pull-up* eksternal 10 kΩ ke `3V3` |
| `PIN_BUTTON_UP` | `35` | *Pull-up* eksternal 10 kΩ ke `3V3` |
| `PIN_BUTTON_DOWN` | `39` (`VN`) | *Pull-up* eksternal 10 kΩ ke `3V3` |
| `PIN_BUTTON_DIR` | `36` (`VP`) | Opsional (`#define ENABLE_DIR_BUTTON 1`); *pull-up* eksternal 10 kΩ ke `3V3` |

#### Layar 7-Segmen 4-Digit

| Konstanta | Segmen / Digit | GPIO ESP32 |
| :--- | :--- | :---: |
| `SEGMENT_PINS[8]` | `A, B, C, D, E, F, G, DP` | `22, 5, 14, 4, 15, 21, 32, 13` |
| `DIGIT_PINS[4]` | `DIG1, DIG2, DIG3, DIG4` | `23, 17, 16, 33` |

Untuk mengubah polaritas layar atau menggunakan transistor penggerak (*driver*) digit, sesuaikan makro berikut di bagian atas kode sumber firmware:

```cpp
#define DISPLAY_COMMON_ANODE    0   // 0 = common cathode, 1 = common anode
#define DISPLAY_USE_TRANSISTOR  0   // 0 = GPIO langsung, 1 = driver transistor
```

---

## Memulai

### Opsi 1: PlatformIO (Direkomendasikan)

Proyek PlatformIO mandiri tersedia di dalam direktori `src/platformio/`.

1. **Menggunakan VS Code + PlatformIO IDE:**
   - Buka folder `src/platformio` di VS Code.
   - Pustaka dependensi (`links2004/WebSockets`) akan diunduh dan dipasang secara otomatis melalui `platformio.ini`.
   - Klik **Build**, **Upload**, lalu buka **Serial Monitor** (115200 baud).

2. **Menggunakan PlatformIO CLI:**
   ```bash
   cd src/platformio
   pio run -t upload
   pio device monitor
   ```

> Jika board Anda memerlukan definisi DOIT DevKit V1 secara eksplisit, ubah `board = esp32dev` menjadi `board = esp32doit-devkit-v1` pada berkas `src/platformio/platformio.ini`.

### Opsi 2: Arduino IDE

1. Buka berkas `motor_pid_esp32.ino` di Arduino IDE.
2. Pasang paket board **ESP32** melalui *Boards Manager*, lalu pilih **ESP32 Dev Module** (atau **DOIT ESP32 DEVKIT V1**).
3. Pasang pustaka **`WebSockets`** karya **Markus Sattler** (`WebSocketsServer.h`) melalui *Library Manager*.
4. Unggah (*upload*) kode ke ESP32 dan buka *Serial Monitor* pada kecepatan **115200 baud** (dengan akhiran baris *newline* / *carriage return* aktif).

---

## Arsitektur Tugas FreeRTOS

| Nama Tugas | Fungsi | Handle Tugas | Core | Prioritas | Stack (byte) | Tanggung Jawab |
| :--- | :--- | :--- | :---: | :---: | :---: | :--- |
| `PID` | `pidControlTask` | `pidTaskHandle` | 1 | 5 | 4096 | Loop PID deterministik 20 ms, pemfilteran RPM, pergantian arah putaran yang aman |
| `BTN` | `buttonInputTask` | `buttonTaskHandle` | 1 | 4 | 3072 | *Debouncing* tombol berbasis interupsi (30 ms), deteksi tekan singkat/lama & *auto-repeat* |
| `DISP` | `displayMultiplexTask` | `displayTaskHandle` | 1 | 3 | 3072 | *Multiplexing* digit 7-segmen setiap 2 ms (pembaruan konten layar setiap 100 ms) |
| `UART` | `uartCliTask` | `uartTaskHandle` | 1 | 2 | 4096 | Pengurai perintah CLI 115200 baud & pemantau status mentah tombol (`BTNMON`) |
| `CFG` | `configPersistenceTask` | `configTaskHandle` | 1 | 1 | 4096 | Penulisan flash NVS tertunda (`CONFIG_SAVE_DELAY_MS = 2000`) & penjadwalan *reboot* |
| `WEB` | `webServerTask` | `webTaskHandle` | 0 | 1 | 8192 | Pengaturan WiFi STA/AP, mDNS, server HTTP (port 80), telemetri WebSocket (port 81) |

---

## Cara Penggunaan

### 1. Tombol Fisik & Layar 7-Segmen

- **Mode RUN (`UI_MODE_RUN`, bawaan):**
  - Layar menampilkan kecepatan motor saat ini dalam satuan **RPM**.
  - **UP / DOWN**: Beralih antar profil *tuning* PID `1..4` (menampilkan sekilas kode `A  1` .. `A  4`).
  - **DIR** (jika `ENABLE_DIR_BUTTON` bernilai `1`): Membalik arah putaran motor secara aman (menampilkan sekilas kode `d  F` untuk *Forward* atau `d  r` untuk *Reverse*).
  - **Tekan singkat MODE**: Masuk ke **Mode EDIT** (`UI_MODE_EDIT`).
- **Mode EDIT (`UI_MODE_EDIT`):**
  - **Tekan singkat MODE**: Beralih parameter `SP` → `P` (`KP`) → `I` (`KI`) → `d` (`KD`).
  - **UP / DOWN**: Menambah/mengurangi nilai parameter yang dipilih (`PARAM_STEPS`: `SP: 1`, `KP: 0.1`, `KI: 0.5`, `KD: 0.01`). Tahan selama lebih dari `500 ms` (`BUTTON_REPEAT_DELAY_MS`) untuk pengulangan otomatis (*auto-repeat*) setiap `80 ms` (`BUTTON_REPEAT_INTERVAL_MS`).
  - **Tekan lama MODE (≥ 1,5 detik, `BUTTON_LONG_PRESS_MS`)**: Keluar dari Mode EDIT dan langsung menyimpan konfigurasi ke memori flash NVS.
  - Otomatis kembali ke Mode RUN apabila tidak ada aktivitas selama `15 detik` (`UI_EDIT_TIMEOUT_MS`).
- **Reset Pabrik WiFi saat Booting:**
  - Tahan tombol **MODE** sambil menyalakan daya atau menekan tombol Reset untuk menghapus kredensial WiFi tersimpan dan masuk ke mode *Access Point*.

### 2. WiFi & Dasbor Web

1. Pada saat pertama kali dinyalakan (atau jika jaringan WiFi tersimpan tidak dapat dijangkau dalam `15 detik`), ESP32 akan mengaktifkan mode *Access Point*:
   - **SSID:** `MotorPID-Setup`
   - **Kata Sandi:** `motorpid123`
   - **URL Dasbor:** `http://192.168.4.1`
2. Buka alamat `http://192.168.4.1/wifi` (atau gunakan perintah UART `SSID` / `PASS`) untuk menghubungkan ESP32 ke jaringan WiFi lokal Anda.
3. Setelah terhubung dalam mode *Station* (STA), buka alamat IP yang tercetak pada Serial Monitor atau akses melalui `http://motorpid.local`.

### 3. Perintah CLI UART & WebSocket

Seluruh perintah bekerja secara identik baik melalui UART (`115200` baud, press Enter) maupun melalui pesan teks WebSocket (`processCommand`).

| Perintah | Deskripsi |
| :--- | :--- |
| `HELP` | Menampilkan daftar seluruh perintah yang tersedia |
| `GET` | Mencetak nilai `SP`, `KP`, `KI`, `KD`, `MAXPWM`, `CPR`, `SSID`, `RPM`, dan `PWM` saat ini |
| `SET <PARAM> <value>` | Mengatur nilai parameter: `SP` (`0..300`), `KP` (`0..100`), `KI` (`0..500`), `KD` (`0..10`), `MAXPWM` (`0..1023`), `CPR` (`1..60000`) |
| `SAVE` | Segera menyimpan konfigurasi saat ini ke memori flash NVS |
| `DEFAULT` | Mengembalikan parameter PID/motor ke pengaturan awal (`SP=0`, `KP=4`, `KI=15`, `KD=0`, `MAXPWM=1023`, `CPR=1980`) tanpa menghapus kredensial WiFi |
| `SSID <name>` | Mengatur nama SSID WiFi (`1..32` karakter); lanjutkan dengan perintah `SAVE` dan `RESTART` |
| `PASS <password>` | Mengatur kata sandi WiFi (`8..64` karakter, atau kosongkan untuk jaringan terbuka) |
| `WIFICLEAR` | Menghapus kredensial WiFi, menyimpan perubahan, dan memulai ulang ke mode AP |
| `RESTART` | Menyimpan perubahan yang tertunda dan melakukan *reboot* pada ESP32 |
| `DIR [FWD\|REV]` | Mengubah arah putaran motor secara bergantian, atau menetapkannya secara eksplisit (`FWD`/`F`, `REV`/`R`) |
| `VAR [1..4]` | Menampilkan daftar profil PID (tanpa argumen) atau menerapkan profil `1..4` (tidak menyimpan otomatis maupun mengubah `SP`) |
| `OPEN <0..1023>\|OFF` | Mengabaikan kendali PID dan menjalankan motor dengan *duty cycle* PWM tetap (*open-loop*), atau `OPEN OFF` untuk kembali ke mode PID |
| `ENC` | Membaca jumlah total hitungan pulsa encoder kuadratur (`encoderTotalTicks`) |
| `ENCZERO` | Mengatur ulang jumlah total hitungan pulsa encoder menjadi `0` |
| `BTNMON` | Mengaktifkan/menonaktifkan pencatatan kondisi mentah tombol pada Serial (`GPIO34`/`35`/`36`/`39`, setiap `300 ms`) |
| `STATS` | Mencetak periode loop PID, *jitter* maksimum (µs), batas atas penggunaan *stack* FreeRTOS, sisa *heap*, waktu aktif (*uptime*), dan alamat IP WiFi |

### 4. Profil PID Bawaan

Dapat disesuaikan pada tabel `PID_PROFILES` di dalam kode sumber:

| Profil | Nama | `Kp` | `Ki` | `Kd` | Karakteristik Respons |
| :---: | :--- | :---: | :---: | :---: | :--- |
| `1` | `P-Only` | `4.0` | `0.0` | `0.00` | Terdapat galat keadaan tunak (*steady-state error*) yang terlihat jelas |
| `2` | `PI-Tuned` | `4.0` | `15.0` | `0.00` | Menghilangkan galat keadaan tunak |
| `3` | `PI-HighGain` | `20.0` | `60.0` | `0.00` | Respons kurang teredam (*underdamped*) dengan *overshoot* / osilasi |
| `4` | `PID-Damped` | `20.0` | `60.0` | `0.05` | Suku derivatif meredam osilasi secara efektif |

### 5. Kalibrasi CPR Encoder

Nilai bawaan `encoderCpr` adalah `1980` (`11 PPR × 4 kuadratur × rasio gir ~45`). Untuk melakukan kalibrasi sesuai dengan spesifikasi *gearmotor* Anda:

1. Pastikan motor dalam keadaan berhenti (`SET SP 0`).
2. Send `ENCZERO`.
3. Putar **poros keluaran (*output shaft*)** secara manual tepat **1 putaran penuh** (360°).
4. Send `ENC` dan catat nilai absolut jumlah pulsa (*tick*) yang terbaca.
5. Simpan hasil kalibrasi tersebut:
   ```text
   SET CPR <jumlah_tick_terukur>
   SAVE
   ```
