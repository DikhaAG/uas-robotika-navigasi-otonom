# Robot Navigasi Otonom — Praktikum Robotika (TC253421)

Dokumentasi pengguna dan panduan praktikum lengkap untuk sistem **Robot Navigasi Otonom** (*Autonomous Mobile Robot Navigation*), Program Studi **D3 Teknik Komputer, Politeknik Negeri Sriwijaya (Polsri)**.

Proyek ini berisi firmware mikrokontroler (*Arduino Uno R3* dan portabilitas *ESP32*), simulator kinematika offline berbasis C++ & Python, plotter lintasan SVG, serta *wizard* kalibrasi otomatis berbasis CLI yang menyimpan parameter kalibrasi langsung ke EEPROM tanpa perlu kompilasi ulang.

---

## Daftar Isi

1. [Gambaran Umum Sistem](#1-gambaran-umum-sistem)
2. [Struktur Repositori](#2-struktur-repositori)
3. [Requirements & Prasyarat](#3-requirements--prasyarat)
   - [A. Kebutuhan Perangkat Lunak (Laptop/PC)](#a-kebutuhan-perangkat-lunak-laptoppc)
   - [B. Kebutuhan Perangkat Keras (Hardware Robot)](#b-kebutuhan-perangkat-keras-hardware-robot)
   - [C. Peralatan Ukur & Arena Praktikum](#c-peralatan-ukur--arena-praktikum)
4. [Tutorial Lengkap Langkah-demi-Langkah](#4-tutorial-lengkap-langkah-demi-langkah)
   - [Langkah 1: Verifikasi Lingkungan Kerja (Offline)](#langkah-1-verifikasi-lingkungan-kerja-offline)
   - [Langkah 2: Menjalankan Simulasi & Plot Lintasan (Tanpa Robot Fisik)](#langkah-2-menjalankan-simulasi--plot-lintasan-tanpa-robot-fisik)
   - [Langkah 3: Perakitan Hardware, Skematik Kabel, Power Rail, & Pinout](#langkah-3-perakitan-hardware-skematik-kabel-power-rail--pinout)
     - [C. Model 3D Rangkaian & Perkabelan (Blender, Opsional)](#c-model-3d-rangkaian--perkabelan-blender-opsional)
   - [Langkah 4: Konfigurasi & Upload Firmware ke Mikrokontroler](#langkah-4-konfigurasi--upload-firmware-ke-mikrokontroler)
   - [Langkah 5: Uji Pre-Flight & Kalibrasi Otomatis (`auto_calibrate.py`)](#langkah-5-uji-pre-flight--kalibrasi-otomatis-auto_calibratepy)
   - [Langkah 6: Menjalankan Robot di Arena Navigasi](#langkah-6-menjalankan-robot-di-arena-navigasi)
5. [Kalibrasi Manual Alternatif (`Uji_Encoder` & `Uji_MPU6050`)](#5-kalibrasi-manual-alternatif-uji_encoder--uji_mpu6050)
6. [Referensi Protokol Serial ASCII](#6-referensi-protokol-serial-ascii)
7. [Pemecahan Masalah (Troubleshooting)](#7-pemecahan-masalah-troubleshooting)
8. [Referensi Dokumentasi Teknis](#8-referensi-dokumentasi-teknis)

---

## 1. Gambaran Umum Sistem

Robot bergerak secara otonom menggunakan sistem penggerak *differential drive* (2 roda penggerak independen + 1 *caster wheel*) dari titik awal **`START (0, 0)`** sepanjang koridor berukuran **`480 × 80 cm`** (`x ∈ [0, 480] cm`, `y ∈ [-40, +40] cm`) menuju salah satu dari **4 Ruangan Tujuan (Goal Room 1–4)**.

### Fitur Utama
- **Estimasi Posisi (*Odometry*):** Menggabungkan jumlah pulsa *optical encoder* roda kiri/kanan (jarak translasi) dengan integrasi laju sudut sumbu-Z *gyroscope* MPU6050 (orientasi $\theta$).
- **Kontrol Gerak (*MotionController*):** Kendali proporsional *Go-to-Goal* dengan penstabil arah (*heading hold*), perlambatan halus saat mendekati target (`JARAK_DECEL_CM = 30 cm`), dan penengah koridor (*wall-centering*) dari dua sensor IR lateral.
- **Penghindaran Rintangan (*Obstacle Avoidance*):** Saat sensor ultrasonik mendeteksi halangan di depan pada jarak $< 25\text{ cm}$ (saat bergerak lurus di koridor dengan $|\theta| < 20^\circ$), robot berhenti, memindai sisi kiri/kanan ($\pm 30^\circ$), menyisipkan jalur *bypass* sementara (*Temporary Waypoint* dengan offset jalur $\pm 20\text{ cm}$), lalu kembali menuju target utama.
- **Finite State Machine (8 State):**
  1. `IDLE` — Menunggu pemilihan ruangan (`1`–`4`) atau perintah kalibrasi serial, serta penekanan tombol `START`.
  2. `KALIBRASI` — Mengambil sampel *zero-bias* gyroscope selama 2 detik dalam keadaan diam sebelum bergerak.
  3. `ORIENTASI` — Berputar di tempat (*in-place*) hingga arah hadap sejajar dengan waypoint aktif ($\text{galat} \le 8^\circ$).
  4. `MAJU` — Bergerak menuju waypoint dengan koreksi arah proporsional dan deteksi rintangan aktif.
  5. `PINDAI` — Memindai celah bebas di sisi kiri dan kanan saat terdeteksi halangan di depan.
  6. `MUNDUR` — Mundur sejauh `15 cm` jika kedua sisi pemindaian terhalang untuk mencari ruang manuver baru.
  7. `TIBA` — Robot mencapai pusat ruangan tujuan (LED menyala solid + bunyi buzzer 3x beep).
  8. `GAGAL` — *Failsafe* aktif jika terjadi kondisi berbahaya (LED berkedip cepat + buzzer kontinu 2 detik).
- **4 Perlindungan *Failsafe* Otomatis:**
  - *Global Timeout:* Waktu navigasi melebihi `90 detik`.
  - *Motor Stall Watchdog:* Motor aktif tetapi tidak ada pulsa encoder selama $\ge 1.0\text{ detik}$ (melindungi IC L293D dari arus *stall*).
  - *Boundary Excursion:* Robot keluar batas koridor (`|y| > 40 cm` sebelum masuk pintu ruangan atau `x < -30 cm`).
  - *Entrapment:* Gagal mencari jalan keluar setelah `> 3` kali percobaan mundur/menghindar.

### Peta Koordinat Ruangan Tujuan (Arena 480 × 80 cm)

| Ruangan | Sisi Koridor | Waypoint Pintu Masuk (`WP1`) | Waypoint Pusat Ruangan (`WP2`) |
| :--- | :---: | :---: | :---: |
| **Room 1** | Kiri (`+Y`) | `(180, 0) cm` | `(180, +70) cm` |
| **Room 2** | Kiri (`+Y`) | `(295, 0) cm` | `(295, +70) cm` |
| **Room 3** | Kanan (`-Y`) | `(235, 0) cm` | `(235, -70) cm` |
| **Room 4** | Kanan (`-Y`) | `(355, 0) cm` | `(355, -70) cm` |

> **Sistem koordinat (sesuai brief):** `START = (0, 0)`, sumbu `+X` ke depan sepanjang koridor, sumbu **`+Y` ke kiri** robot, dan sudut positif = belok kiri (berlawanan jarum jam). Jadi saat robot berdiri di START menghadap ke dalam koridor, **Room 1 & 2 ada di sisi kiri**, **Room 3 & 4 di sisi kanan**.

---

## 2. Struktur Repositori

```text
.
├── Makefile                            # Otomatisasi lint, unit test C++/Python, & simulasi
├── CODING_STANDARDS.md                 # Aturan standar penulisan kode C++ & Python
├── GLOSSARY.md                         # Kamus istilah domain navigasi & kalibrasi
├── Brief_Tugas_Akhir_Robot_Navigasi_Otonom.pdf
├── firmware/
│   ├── RobotNavigasiOtonom/            # Firmware utama robot (Arduino Uno R3 / ESP32)
│   │   ├── RobotNavigasiOtonom.ino     # Entry point setup() & loop() 20 ms deterministik
│   │   ├── Config.h                    # Pinout, parameter fisik sasis, kontrol, & koordinat ruangan
│   │   ├── Hal.h / Hal.cpp             # Hardware Abstraction Layer (Arduino/ESP32 & mock desktop)
│   │   ├── NavigationFSM.h / .cpp      # Mesin status 8-state & 4 failsafe
│   │   ├── MotionController.h / .cpp   # Kontrol arah, perlambatan, dan wall-centering
│   │   ├── Odometry.h / .cpp           # Fusi encoder + gyroscope
│   │   ├── WaypointQueue.h / .cpp      # Antrian waypoint FIFO kapasitas statis
│   │   ├── ObstacleAvoidance.h / .cpp  # Pemindaian rintangan & penyisipan jalur bypass
│   │   ├── Motors.h / .cpp             # Driver PWM L293D + trim & inversi polaritas
│   │   ├── Gyroscope.h / .cpp          # Driver I2C MPU6050
│   │   ├── UltrasonicSonar.h / .cpp    # Driver HC-SR04 non-blocking
│   │   ├── WallDetector.h / .cpp       # Driver sensor IR lateral FC-51
│   │   ├── CalibrationProfile.h / .cpp # Struct EEPROM persisten (magic 0xCA1B + CRC-8)
│   │   ├── CalibrationService.h / .cpp # Layanan diagnostik U0 & kalibrasi U1-U4 di firmware
│   │   ├── AsciiProtocolDecoder.h/.cpp # Parser perintah serial ASCII ('!...') & ruang ('1'-'4')
│   │   ├── TripRecorder.h / .cpp       # Simpan jarak dorong tangan ke EEPROM (kalibrasi diameter tanpa USB)
│   │   ├── FlightRecorder.h / .cpp     # Kotak hitam: jejak run navigasi terakhir di EEPROM (!LOG:READ)
│   │   ├── EncoderGlitchFilter.h       # Filter derau PWM motor pada pulsa encoder (level harus bertahan ≥1 ms)
│   │   └── FloatText.h                 # Format/parse float tanpa "%f" (printf AVR Arduino tak mendukung float)
│   ├── KalibrasiMandiri/               # Runner bersama sketch Kalibrasi_U1–U4 (D12 = mulai, log hasil di EEPROM)
│   ├── Kalibrasi_U1/ … Kalibrasi_U4/   # Sketch kalibrasi tanpa kabel USB, satu per uji (siapkan dengan `make kalibrasi`)
│   ├── Uji_Encoder/                    # Sketch uji mandiri U1 (encoder & diameter roda)
│   └── Uji_MPU6050/                    # Sketch uji mandiri U2 (gyroscope & rotasi 90°)
├── tools/
│   ├── README.md                       # Ringkasan utilitas CLI host
│   ├── auto_calibrate.py               # Wizard interaktif Pre-Flight (U0) & Kalibrasi (U1-U4)
│   ├── serial_console.py               # Konsol serial ramah (USB/Bluetooth): kirim perintah, rekam telemetri ke CSV
│   ├── calibration/                    # Paket modular wizard kalibrasi (engine, formulas, adapters)
│   ├── simulate_navigation.py          # Runner simulasi kinematika arena 480x80 cm
│   ├── sim_navigation.cpp              # Harness simulasi native C++ (menggunakan kode firmware asli)
│   ├── plot_trajectory.py              # Generator grafik lintasan vektor (.svg) dari telemetri CSV
│   ├── check_python_standards.py       # Pemeriksa type-hint & isolasi modul Python
│   ├── check_docs_consistency.py       # Pemeriksa konsistensi README.md & docs/ terhadap kode
│   └── blender/                        # Pembangun model 3D robot + 41 kabel (netlist, layout, rute, Blender)
├── assets/3d/                          # Manifest model 3D (sources.json), koordinat pin (anchors.json), SOURCES.md
├── tests/                              # Unit test C++ (11 suite) & Python (test_auto_calibrate.py, test_blender_*.py)
└── docs/
    ├── hardware/                       # pinout.md, power-budget.md, wiring-schematic.md & renders/ (gambar model 3D)
    ├── calibration/                    # protocols-u1-u4.md
    └── adr/                            # Architecture Decision Records (ADR-0001 s.d. ADR-0008)
```

---

## 3. Requirements & Prasyarat

Pastikan seluruh kebutuhan perangkat lunak dan perangkat keras berikut telah siap sebelum memulai praktikum.

### A. Kebutuhan Perangkat Lunak (Laptop/PC)

| Kebutuhan | Versi / Detail | Kegunaan | Wajib Untuk |
| :--- | :--- | :--- | :--- |
| **Sistem Operasi** | macOS, Linux (Ubuntu/Debian), atau Windows 10/11 | Lingkungan pengembangan utama | Semua pengguna |
| **Arduino IDE** | v1.8.19+ atau v2.x (atau `arduino-cli`) | Kompilasi & upload firmware ke MCU | Pengguna robot fisik |
| **Board Package ESP32** *(Opsional)* | `esp32` by Espressif via Boards Manager | Hanya jika memakai papan **ESP32 DevKit v1** | Pengguna ESP32 |
| **Python** | **Python 3.8+** | Menjalankan simulator, plotter SVG, & wizard kalibrasi | Semua pengguna |
| **Pustaka Python `pyserial`** | Dipasang di *virtual environment* proyek `.venv` (`.venv/bin/pip install pyserial`) | Komunikasi serial USB/Bluetooth dengan robot pada `auto_calibrate.py` dan `serial.tools.miniterm` | Kalibrasi robot fisik |
| **Compiler C++ & Make** | `clang++` (C++11) dan `make` | Kompilasi `sim_navigation` dan menjalankan `make check` / unit test C++ | Simulasi & pengujian |
| **`timeout` / `gtimeout`** *(Opsional)* | GNU coreutils | Batas waktu eksekusi test otomatis di `Makefile` | Menjalankan `make test` |
| **Blender** *(Opsional)* | **5.3** (`/Applications/Blender.app` atau set `BLENDER=...`) | Membangun & merender model 3D rangkaian (`make blender_model`) | Model 3D |
| **Python 3.12** *(Opsional)* | `python3.12` + koneksi internet (sekali) | Konverter STEP → GLB (`cadquery-ocp` dipasang otomatis ke `.venv/`) dan unduhan model (`make blender_fetch`) | Model 3D |

> **Catatan Library Arduino:** Firmware `RobotNavigasiOtonom` hanya menggunakan pustaka standar bawaan Arduino (`Arduino.h`, `Wire.h`, `EEPROM.h`), sehingga **tidak memerlukan instalasi library pihak ketiga** di Arduino IDE.

#### Cara Instalasi Prasyarat Software

- **macOS:**
  ```bash
  # 1. Install Xcode Command Line Tools (menyediakan clang++, make, dan git)
  xcode-select --install

  # 2. Pastikan Python 3 tersedia, lalu buat virtual environment proyek berisi pyserial
  #    (lewati 'python3 -m venv .venv' jika folder .venv sudah ada)
  python3 --version
  python3 -m venv .venv
  .venv/bin/pip install pyserial
  ```
- **Linux (Ubuntu / Debian):**
  ```bash
  sudo apt update
  sudo apt install -y clang make python3 python3-venv
  python3 -m venv .venv
  .venv/bin/pip install pyserial
  # Tambahkan user ke grup dialout agar port /dev/ttyUSB0 atau /dev/ttyACM0 bisa diakses tanpa sudo
  sudo usermod -aG dialout $USER
  ```
  *(Logout dan login kembali setelah menjalankan perintah `usermod`.)*
- **Windows:**
  - Install **Arduino IDE** dari situs resmi Arduino.
  - Install **Python 3** (centang *"Add Python to PATH"* saat instalasi), lalu di folder proyek jalankan `py -m venv .venv` dan `.venv\Scripts\pip install pyserial` di Command Prompt / PowerShell.
  - Untuk menjalankan simulasi C++ dan `Makefile` di Windows, gunakan **WSL (Ubuntu)** atau **MSYS2/Git Bash** dengan paket `clang` dan `make` terpasang.

> **Mengapa *virtual environment*?** Python dari Homebrew (macOS) dan Ubuntu/Debian terbaru ditandai *externally managed* (PEP 668), sehingga `pip install pyserial` global ditolak dengan error `externally-managed-environment`. Pasang pyserial di `.venv` proyek, lalu **aktifkan venv di setiap terminal baru sebelum memakai robot fisik** — setelah itu semua perintah `python3 ...` di README ini otomatis memakai pyserial dari venv:
> ```bash
> source .venv/bin/activate        # Windows: .venv\Scripts\activate — prompt berubah menjadi (.venv)
> python3 tools/auto_calibrate.py --port <port>
> deactivate                       # setelah selesai
> ```
> Tanpa mengaktifkan venv, panggil langsung `.venv/bin/python tools/auto_calibrate.py ...`. Perintah `make check`, simulator, dan plotter tidak membutuhkan pyserial. Jika Anda juga akan membangun model 3D (`make blender_model`), buat venv dengan `python3.12 -m venv .venv` karena konverter CAD (`cadquery-ocp`) membutuhkan Python 3.12; `make` memakai ulang folder `.venv` yang sama.

---

### B. Kebutuhan Perangkat Keras (Hardware Robot)

#### 1. Mikrokontroler (Pilih Salah Satu)
- **Arduino Uno R3 (ATmega328P)** — *Target baseline evaluasi praktikum*.
- **ESP32 DevKit v1** — *Target alternatif* (memerlukan pengubahan `BOARD_TYPE` di `Config.h` serta *voltage divider* 5V ke 3.3V pada pin Echo HC-SR04).

#### 2. Komponen Elektronik, Sensor, & Aktuator
- **1x Driver Motor:** **modul L298N** (dipakai pada panduan kabel & model 3D) **atau** IC L293D Dual H-Bridge
- **2x Motor DC Gearbox TT Kuning (rasio 1:48)** + **2x Roda Karet** ($\varnothing \approx 65\text{ mm}$) + **1x Caster Wheel**
- **2x Sensor Optical Speed Encoder LM393 (FC-03)** + **2x Cakram Encoder 20 Slot**
- **1x Sensor IMU MPU6050** (modul **GY-521**, Gyroscope + Accelerometer I2C, alamat `0x68`)
- **1x Sensor Ultrasonik HC-SR04** (pendeteksi rintangan depan)
- **2x Sensor IR Proximity FC-51** (sensor dinding koridor kiri & kanan, *active-LOW*)
- **1x Push Button Tactile** (tombol `START`) — atau cukup satu kabel jumper dari `D12` yang disentuhkan ke GND
- **1x Buzzer 5V**, aktif atau pasif (indikator suara tiba & failsafe). Buzzer **pasif** (bagian bawah terbuka, PCB terlihat) hanya berbunyi "klik" bila diberi DC, sehingga firmware membunyikannya dengan nada `BUZZER_FREQ_HZ` (2 kHz) lewat `tone()` saat `BUZZER_PASIF 1` di [`Config.h`](firmware/RobotNavigasiOtonom/Config.h) (default); buzzer aktif juga berbunyi dengan nada ini, atau set `BUZZER_PASIF 0` untuk sinyal HIGH/LOW biasa.
- **1x Modul Bluetooth HC-05** *(opsional; berbagi `Serial` UART0 di pin `D0`/`D1` dengan USB, pada `SERIAL_BAUD` = `9600` baud bawaan pabrik HC-05 — lihat catatan HC-05 di Langkah 3)*

##### Panduan Pemilihan & Pemahaman Modul MPU6050 (GY-521)
Agar tidak salah memilih modul saat membeli maupun saat merangkai:
- **Gunakan modul `GY-521` berchip `MPU-6050`:** Pastikan varian yang dibeli benar-benar **MPU6050** (umumnya PCB biru dengan 8 pin: `VCC`, `GND`, `SCL`, `SDA`, `XDA`, `XCL`, `AD0`, `INT`, serta regulator `3.3V` onboard sehingga aman disuplai `5V`). Banyak modul GY-521 murah ternyata berisi chip **MPU6500/MPU9250** atau klon; chip ini **tetap diterima** karena register gyro yang dipakai firmware sama (lihat daftar `WHO_AM_I` di bawah). *(Catatan: beberapa penjual menulis kata "analog" pada judul produk karena mengacu pada fitur 16-bit ADC internal chip—pastikan jalur komunikasinya adalah **I2C / IIC**.)*
- **Pin header wajib tersolder:** Banyak modul GY-521 dijual dengan pin header terpisah. Pin header **harus disolder rapat** ke PCB (jangan hanya diselipkan), karena getaran motor akan membuat jalur I2C putus-putus saat robot berjalan.
- **Arti alamat `0x68` (I2C & `WHO_AM_I`):**
  - **`0x68`** adalah **alamat I2C** standar MPU6050 (dalam heksadesimal) agar Arduino/ESP32 tahu perangkat mana yang dipanggil pada bus `SDA`/`SCL` ([`Config.h`](firmware/RobotNavigasiOtonom/Config.h)).
  - Alamat ini diatur oleh pin **`AD0`**: jika `AD0` **dibiarkan kosong atau disambung ke `GND`**, alamatnya tetap **`0x68`**; jika `AD0` disambung ke `VCC`, alamatnya berubah menjadi `0x69` sehingga tidak terbaca oleh firmware.
  - Selain sebagai alamat bus, chip MPU6050 yang sehat juga mengembalikan nilai **`0x68`** saat firmware membaca register identitas **`WHO_AM_I` (`0x75`)** pada [`Gyroscope.cpp`](firmware/RobotNavigasiOtonom/Gyroscope.cpp). Chip kompatibel juga lulus: `0x70` (MPU6500), `0x71` (MPU9250), `0x73` (MPU9255), serta klon `0x72`/`0x98`. Nilai yang terbaca selalu ditampilkan wizard di U0.1: **`0x00`/`0xFF` berarti tidak ada jawaban I2C** (kabel/daya), nilai lain berarti chip menjawab tetapi tidak dikenal.
- **Pemasangan fisik:** Tempel modul **datar dan sejajar** dengan sasis robot (tidak miring, tidak berdiri) agar gyroscope sumbu-Z mengukur sudut belok (*yaw*) secara akurat. Chip boleh menghadap **atas atau bawah**, dan panah sumbu X boleh mengarah ke mana saja (firmware hanya memakai sumbu Z); pilih orientasinya di wizard (**U0.1** atau menu **[8] Atur Orientasi MPU6050**): chip menghadap **atas** $\rightarrow$ `gyroSign = +1`, menghadap **bawah** (terbalik) $\rightarrow$ `gyroSign = -1`, tersimpan di EEPROM tanpa upload ulang.

#### 3. Catu Daya & Komponen Proteksi Derau
- **Baterai Li-Ion 18650 2S** (nominal `7.4 V`, penuh `8.4 V`) **atau 3S** (nominal `11.1 V`, penuh `12.6 V`), kapasitas $\ge 2200\text{ mAh}$ + **Holder Baterai** + **Switch ON/OFF Utama**
  - Samakan `TEGANGAN_BATERAI_V` di `Config.h` (default `11.1f` = 3S) agar PWM motor dikompensasi otomatis (lihat Langkah 4).
- **Suplai Arduino lewat pin `VIN`:** langsung dari sakelar pada baterai 2S; pada baterai 3S **disarankan buck converter** (LM2596 / mini-360) yang diset `7.5 V` ke `VIN`, karena regulator onboard Arduino akan panas bila harus menurunkan `12.6 V` ke `5 V` untuk seluruh sensor
- **4x Resistor $220\,\Omega$** (jalur sinyal arah `IN1`–`IN4`; **hanya untuk IC L293D**, tidak perlu pada modul L298N)
- **1x Kapasitor Elektrolit $100\,\mu\text{F} - 220\,\mu\text{F}$ (25V)** (pin 8 `VCC2` L293D ke GND; **wajib untuk IC L293D**, sudah tersedia di PCB modul L298N)
- **Kapasitor Keramik $100\text{ nF}$ ($0.1\,\mu\text{F}$, kode `104`)** (1 buah pada pin 16 `VCC1` L293D ke GND khusus IC L293D; 2 buah disolder langsung pada terminal masing-masing motor DC untuk meredam percikan EMI — sangat disarankan, tetapi robot dengan modul L298N tetap bisa berjalan tanpanya)
- **Resistor Voltage Divider ($1\,\text{k}\Omega$ & $2\,\text{k}\Omega$)** (wajib jika menggunakan ESP32 pada pin `Echo` HC-SR04; disarankan juga pada Arduino Uno untuk pin `RXD` Bluetooth HC-05 agar tegangan 5V turun ke 3.3V)
- **Kabel USB Data** (USB-B untuk Arduino Uno atau Micro-USB/USB-C untuk ESP32)

---

### C. Peralatan Ukur & Arena Praktikum

Untuk menjalankan protokol kalibrasi fisik (U1–U4), siapkan:
1. **Meteran pita atau penggaris panjang** (minimal 100–150 cm).
2. **Busur derajat lantai** atau tanda sudut siku $90^\circ$ pada lantai/keramik.
3. **Kotak rintangan kardus** ukuran standar **`20 × 20 cm`**.
4. **Lakban kertas/selotip** untuk menandai garis `START (0 cm)`, garis `100 cm`, dan garis acuan lurus `150 cm`.
5. **Penyangga/ganjal sasis** (kotak kecil untuk mengangkat roda robot saat pengujian awal U0.5 agar robot tidak langsung meluncur di meja).

---

## 4. Tutorial Lengkap Langkah-demi-Langkah

### Langkah 1: Verifikasi Lingkungan Kerja (Offline)

Masuk ke direktori root proyek di terminal, lalu jalankan perintah verifikasi menyeluruh:

```bash
make check
```

Perintah `make check` otomatis menjalankan 3 tahap:
1. **`make lint`**: Memeriksa tidak ada `delay()` yang memblokir di algoritma firmware, validasi sintaks Python, dan pengecekan standar tipe Python.
2. **`make test`**: Mengompilasi dan menjalankan seluruh **11 suite unit test C++** (`tests/test_*`) serta **73 unit test Python** (`tests/test_auto_calibrate.py`), ditambah tes model 3D (`tests/test_blender_*.py`: netlist 41 kabel dicocokkan dengan `Config.h` & `wiring-schematic.md`, tata letak sasis, rute kabel, dan manifest model). Semuanya berjalan **tanpa Blender dan tanpa internet**.
3. **`make run_simulation`**: Mengompilasi simulator native C++ (`tools/sim_navigation`), menjalankan skenario navigasi standar, dan merender `tools/trajectory_plot.svg`.

Jika di akhir terminal muncul pesan:
```text
==========================================
 ALL REPOSITORY CHECKS & VERIFICATION PASSED!
==========================================
```
maka seluruh perangkat lunak di laptop Anda sudah siap digunakan.

---

### Langkah 2: Menjalankan Simulasi & Plot Lintasan (Tanpa Robot Fisik)

Sebelum menguji robot di lantai fisik, Anda dapat memverifikasi perilaku algoritma navigasi dan menghasilkan gambar lintasan untuk laporan praktikum.

#### A. Simulasi Standar (Semua Babak: Room 1–4)
```bash
python3 tools/simulate_navigation.py
```
Simulator akan mengeksekusi 4 skenario standar (Babak 1 tanpa rintangan, Babak 2 dengan 1 rintangan, Babak 3 dengan 2 rintangan, dan Babak 3 Alternatif) menggunakan **kode firmware C++ asli** (`NavigationFSM`, `MotionController`, `ObstacleAvoidance`, `Odometry`, `WaypointQueue`) dan mengekspor telemetri Room 1 ke `tools/sample_telemetry.csv`.

Simulator memodelkan **inersia** robot: kecepatan roda mengikuti PWM dengan jeda orde-satu `--tau` detik (bawaan `0.08`), sehingga robot meluncur setelah motor mati seperti robot asli (luncuran bebas ≈ ω·τ; U2 tanpa kabel meluncur ±35° dari ±300°/detik → τ ≈ 0,12). Sonar diukur dari muka HC-SR04, ±11 cm di depan as roda, dan setelah `TIBA` simulasi berjalan 1 detik lagi agar luncuran ikut dinilai. Saat mengubah parameter gerak, uji ketahanan dengan menjalankan binary langsung, misalnya `./tools/sim_navigation --room 3 --obs 80,0,20,20 --obs 160,0,20,20 --tau 0.12`.

#### B. Simulasi Ruangan & Rintangan Kustom + Plot SVG Otomatis
Format argumen rintangan adalah `'x,y,lebar,tinggi'` dalam satuan cm:
```bash
# Simulasi menuju Room 2 dengan 1 rintangan 20x20 cm di koordinat (110, 0) dan langsung buat grafik SVG:
python3 tools/simulate_navigation.py --room 2 --obs "110,0,20,20" --plot

# Simulasi Room 3 dengan 2 rintangan dan simpan SVG ke nama file khusus:
python3 tools/simulate_navigation.py --room 3 --obs "80,0,20,20" --obs "160,0,20,20" --plot --svg hasil_babak3.svg
```

#### C. Membuat Grafik Lintasan dari File CSV Telemetri Robot Asli
Jika Anda merekam output serial saat robot fisik berjalan (format kolom: `t_ms,state,x,y,theta,jarak,iWp`) ke dalam file CSV (misal `telemetri_robot.csv`), Anda dapat memplotkannya dengan:
```bash
python3 tools/plot_trajectory.py telemetri_robot.csv -o lintasan_robot.svg
```
Buka file `.svg` menggunakan browser (Chrome/Firefox/Safari) untuk melihat garis lintasan biru, posisi `START`, batas koridor `480 × 80 cm`, target lingkaran ruangan hijau, dan titik `TIBA` merah.

#### D. Mencoba Wizard Kalibrasi dalam Mode Simulasi (`--mock`)
Untuk berlatih alur wizard kalibrasi sebelum menghubungkan robot fisik:
```bash
# Mode interaktif simulasi (Anda dapat mencoba menjawab pertanyaan wizard):
python3 tools/auto_calibrate.py --mock

# Mode otomatis tanpa input keyboard (cocok untuk uji cepat):
python3 tools/auto_calibrate.py --mock --headless

# Simulasi kasus sensor MPU6050 rusak atau roda kiri terbalik:
python3 tools/auto_calibrate.py --mock --fail-mpu
python3 tools/auto_calibrate.py --mock --reverse-left
```

---

### Langkah 3: Perakitan Hardware, Skematik Kabel, Power Rail, & Pinout

> **Panduan Visual & Langkah Perakitan Anti-Salah:** Ikuti panduan perakitan 5 tahap beserta diagram skematik visual lengkap pada **[docs/hardware/wiring-schematic.md](docs/hardware/wiring-schematic.md)** (Arduino Uno R3 + Modul L298N).

#### A. Aturan Kelistrikan Wajib (*Dual Power Rail* & *Star Ground*)
Agar Arduino tidak mengalami *brownout* (restart sendiri) dan sensor MPU6050 tidak macet karena derau motor:
1. Pisahkan jalur daya motor (`+12V` L298N / `VCC2` L293D langsung dari baterai melalui sakelar utama) dengan jalur daya logika 5V (dari regulator 5V Arduino/Buck ke `VCC1` L293D, MPU6050, HC-SR04, LM393, FC-51).
2. Satukan seluruh kabel **Ground (GND)** pada **satu titik bersama (*Single-Point Star Ground*)** di dekat kutub negatif baterai. Hindari penyambungan GND secara berantai (*daisy-chain*) dari motor ke sensor.
3. Untuk **IC L293D**: pasang kapasitor elektrolit $220\,\mu\text{F}$ pada pin `VCC2`–GND serta kapasitor keramik $100\text{ nF}$ pada `VCC1`–GND. Untuk **modul L298N** kapasitor elektrolit sudah ada di PCB. Pada keduanya, kapasitor keramik $100\text{ nF}$ di kedua kutub motor DC sangat disarankan.

*(Detail kalkulasi arus dan daya tahan baterai dapat dilihat pada [docs/hardware/power-budget.md](docs/hardware/power-budget.md).)*

#### B. Tabel Pemetaan Pin (*Pinout*)

##### 1. Target Arduino Uno R3 (Default)

| Pin Arduino Uno | Driver L293D (IC) | Modul Driver L298N | Fungsi / Sinyal | Catatan Penting |
| :--- | :--- | :--- | :--- | :--- |
| **D9** | Pin 1 (`1,2EN`) | `ENA` *(lepas jumper)* | PWM Motor Kiri | Timer1 PWM (0–255) |
| **D8** | Pin 2 (`1A` / IN1) | `IN1` | Arah Motor Kiri | Pasang resistor seri $220\,\Omega$ jika memakai IC L293D |
| **D7** | Pin 7 (`2A` / IN2) | `IN2` | Arah Motor Kiri | Pasang resistor seri $220\,\Omega$ jika memakai IC L293D |
| **D6** | Pin 9 (`3,4EN`) | `ENB` *(lepas jumper)* | PWM Motor Kanan | Timer0 PWM (0–255) |
| **D5** | Pin 10 (`3A` / IN3) | `IN3` | Arah Motor Kanan | Pasang resistor seri $220\,\Omega$ jika memakai IC L293D |
| **D4** | Pin 15 (`4A` / IN4) | `IN4` | Arah Motor Kanan | Pasang resistor seri $220\,\Omega$ jika memakai IC L293D |
| **D2 (INT0)** | Encoder LM393 Kiri (`D0`) | — | Pulsa Encoder Kiri | Interupsi eksternal (`CHANGE` + filter glitch) |
| **D3 (INT1)** | Encoder LM393 Kanan (`D0`) | — | Pulsa Encoder Kanan | Interupsi eksternal (`CHANGE` + filter glitch) |
| **A0 (D14)** | HC-SR04 `Trig` | — | Trigger Ultrasonik | Output pulsa $10\,\mu\text{s}$ |
| **A1 (D15)** | HC-SR04 `Echo` | — | Echo Ultrasonik | Input pulsa gema (timeout 25 ms) |
| **A4 (SDA)** | MPU6050 `SDA` | — | I2C Data | Alamat perangkat `0x68` |
| **A5 (SCL)** | MPU6050 `SCL` | — | I2C Clock | Clock I2C |
| **A2 (D16)** | Buzzer (`+`) | — | Indikator Audio | Beep tiba & failsafe (nada 2 kHz `tone()`, cocok untuk buzzer pasif maupun aktif) |
| **D12** | Push Button `START` | — | Tombol Mulai | Hubungkan ke GND (`INPUT_PULLUP`) |
| **D13** | Built-in LED | — | Indikator State | Kedip lambat (`IDLE`), solid (`MAJU`/`TIBA`), kedip cepat (`GAGAL`) |
| **A3 (D17)** | FC-51 Kiri (`OUT`) | — | Sensor Dinding Kiri | *Active-LOW* |
| **D11** | FC-51 Kanan (`OUT`) | — | Sensor Dinding Kanan | *Active-LOW* |
| **D0 (RX)** | HC-05 `TXD` | — | Bluetooth → Arduino | Berbagi `Serial` UART0 dengan USB (`SERIAL_BAUD` = `9600`) |
| **D1 (TX)** | HC-05 `RXD` | — | Arduino → Bluetooth | Lewat pembagi tegangan $1\,\text{k}\Omega$ / $2\,\text{k}\Omega$ (RXD HC-05 = 3.3V) |

> **Catatan Tambahan Jika Menggunakan Modul L298N:**
> - **Lepas jumper `ENA` dan `ENB`** pada modul L298N agar kecepatan motor bisa dikontrol oleh sinyal PWM (`D9` dan `D6`).
> - Hubungkan terminal **`+12V` (VCC)** L298N ke kutub positif baterai (2S `7.4V` / 3S `11.1V`, via sakelar utama), terminal **`GND`** ke *Star Ground* bersama GND Arduino, dan terminal **`OUT1/OUT2`** ke Motor Kiri serta **`OUT3/OUT4`** ke Motor Kanan.
> - **Jumper regulator `5V-EN`** (2 pin + tutup plastik tepat di belakang terminal sekrup `12V | GND | 5V`, dekat regulator `78M05`) **biarkan terpasang** — aman untuk 2S maupun 3S. Dengan jumper terpasang, pin `5V` L298N berfungsi sebagai **output 5V**: **biarkan kosong**, jangan dihubungkan ke pin `5V` Arduino (cukup satukan `GND`-nya). Jika jumper `5V-EN` dilepas, logika L298N harus diberi suplai `5V` dari luar; tanpa itu motor tidak berputar.
> - Pada modul L298N siap pakai (*breakout board*), resistor seri $220\,\Omega$ pada pin `IN1`–`IN4` tidak wajib karena sudah ada komponen pembatas/isolasi di PCB modul.

> **Catatan Modul Bluetooth HC-05 (Opsional):**
> - Sambungan: `VCC` → `+5V`, `GND` → GND bersama, `TXD` → **`D0` (RX)**, `RXD` ← **`D1` (TX)** melalui pembagi tegangan (`D1` —$1\,\text{k}\Omega$— titik —$2\,\text{k}\Omega$— GND; titik → `RXD`). Pin `EN`/`STATE` tidak dipakai.
> - Firmware memakai `SERIAL_BAUD` = **`9600`** ([`Config.h`](firmware/RobotNavigasiOtonom/Config.h)), sama dengan baud bawaan pabrik HC-05, sehingga **tidak perlu setting mode AT**. Jika HC-05 Anda pernah diubah (`AT+UART=...`), samakan `SERIAL_BAUD` dan jalankan wizard dengan `--baud <nilai>`.
> - HC-05 berbagi jalur serial dengan USB: **lepas kabel `TXD` HC-05 dari `D0` setiap kali memakai kabel USB** — saat upload (jika tidak, upload gagal `stk500_recv(): programmer is not responding`), saat Serial Monitor, dan saat wizard lewat kabel. TXD HC-05 menahan `D0` di HIGH sehingga data dari chip USB (yang lewat resistor 1 kΩ di papan Uno) tidak pernah sampai; arah sebaliknya (`D1` ke laptop dan HC-05) tetap jalan, jadi banner tetap tampil walau perintah tidak diterima. HC-05 boleh tetap menyala. Gunakan kabel dupont yang mudah dilepas (atau saklar kecil) di jalur `TXD`→`D0`.
> - Lewat Bluetooth (USB dicabut, robot dari baterai, `TXD` HC-05 **terpasang** di `D0`), pasangkan HC-05 di laptop (PIN bawaan `1234`), lalu gunakan port Bluetooth-nya (macOS: `/dev/cu.<nama-HC-05>`) untuk Serial Monitor, `auto_calibrate.py --port`, atau merekam telemetri.

##### 2. Target Alternatif: ESP32 DevKit v1

| Pin ESP32 | Driver L293D / L298N & Komponen | Fungsi | Catatan Penting |
| :--- | :--- | :--- | :--- |
| **GPIO 25 / 26 / 27** | L293D (`1,2EN`, `1A`, `2A`) / L298N (`ENA`, `IN1`, `IN2`) | Motor Kiri | PWM LEDC Ch 0 (1 kHz, 8-bit); lepas jumper `ENA` pada L298N |
| **GPIO 14 / 12 / 13** | L293D (`3,4EN`, `3A`, `4A`) / L298N (`ENB`, `IN3`, `IN4`) | Motor Kanan | PWM LEDC Ch 1 (1 kHz, 8-bit); lepas jumper `ENB` pada L298N |
| **GPIO 34 / 35** | Encoder LM393 Kiri / Kanan | Pulsa Encoder | Pin *input-only*, interupsi |
| **GPIO 5 / 18** | HC-SR04 `Trig` / `Echo` | Sensor Jarak Depan | **Wajib** pasang *voltage divider* (5V $\rightarrow$ 3.3V) pada `Echo`! |
| **GPIO 21 / 22** | MPU6050 `SDA` / `SCL` | I2C IMU | Hardware I2C default ESP32 |
| **GPIO 4 / 15 / 2** | Buzzer / Tombol START / Built-in LED | Antarmuka & Indikator | Buzzer 5V disarankan via transistor 2N2222 |
| **GPIO 32 / 33** | FC-51 Kiri / Kanan (`OUT`) | Sensor IR Dinding | Input digital (*Active-LOW*) |
| **GPIO 16 / 17** | Bluetooth HC-05 `TXD` / `RXD` | Komunikasi Serial *(cadangan)* | Didefinisikan di `Config.h`; firmware aktif memakai `Serial` UART0 |

#### C. Model 3D Rangkaian & Perkabelan (Blender, Opsional)

Untuk melihat rangkaian fisik sebelum merakit (atau untuk gambar laporan), repositori menyediakan **model 3D robot lengkap** varian **Arduino Uno R3 + L298N**. Model ini berisi sasis akrilik 2WD 210×150 mm, motor TT, roda Ø65 mm, holder 18650, semua sensor, dan **41 kabel yang menancap di pin yang benar** sesuai [docs/hardware/wiring-schematic.md](docs/hardware/wiring-schematic.md).

![Model 3D robot navigasi otonom (isometrik)](docs/hardware/renders/robot_iso.png)

Gambar lainnya: [tampak atas](docs/hardware/renders/robot_top.png) dan [tampak bawah](docs/hardware/renders/robot_bottom.png).

**Cara membangun ulang** (butuh Blender 5.3 dan internet untuk unduhan pertama):
```bash
make blender_fetch   # unduh model komponen ke assets/3d/vendor/ (hash SHA-256 diverifikasi)
make blender_model   # konversi STEP, rakit robot, periksa kabel, simpan build/robot_3d.blend + render PNG
```
Baris terakhir yang menandakan sukses adalah `ROBOT MODEL OK: 41 wires, 25 parts`. Build **gagal** jika ada kabel yang ujungnya meleset lebih dari 0.5 mm dari pinnya, kabel yang menembus komponen atau kabel lain, housing dupont yang masuk ke komponen, atau ukuran model komponen yang meleset lebih dari 1 mm.

**Membuka model:** buka `build/robot_3d.blend` di Blender. Di Outliner, kabel dikelompokkan per tahap perakitan (*Wires → Tahap 1 – Daya … Tahap 5 – START & Buzzer*). Klik ikon mata untuk menampilkan atau menyembunyikan kabel per tahap, mengikuti urutan perakitan 5 tahap. Warna kabel mengikuti skematik: merah tegangan baterai, oranye 5V, hitam GND, biru sinyal motor, cokelat keluaran motor, hijau sensor, ungu I2C, dan biru muda START/buzzer.

> **Catatan saat merakit mengikuti model:**
> - Modul **MPU6050 (GY-521)** dan **HC-SR04** dipasang **terbalik** di model supaya pin header menghadap ke atas. Jika Anda merakit dengan cara yang sama, arah sumbu-Z gyroscope ikut terbalik; pilih **"chip menghadap BAWAH"** pada wizard (U0.1 / menu [8]) agar `gyroSign = -1` tersimpan di EEPROM.
> - Rel breadboard dipakai **berselang-seling**: kabel `+5V` di lubang ganjil, kabel `GND` di lubang genap, agar konektor tidak berdesakan. Secara listrik setiap lubang pada satu rel tetap sama.
> - Model komponen unduhan **tidak disertakan di git** (sebagian tanpa lisensi redistribusi). Sumber, lisensi, dan atribusinya ada di [assets/3d/SOURCES.md](assets/3d/SOURCES.md). Penjelasan modul lengkap ada di [tools/README.md](tools/README.md#4-model-3d-rangkaian-blender-blender).

---

### Langkah 4: Konfigurasi & Upload Firmware ke Mikrokontroler

1. Buka file [`firmware/RobotNavigasiOtonom/RobotNavigasiOtonom.ino`](firmware/RobotNavigasiOtonom/RobotNavigasiOtonom.ino) menggunakan **Arduino IDE**. Semua file `.h` dan `.cpp` di folder tersebut akan otomatis terbuka sebagai tab.
2. Periksa file [`Config.h`](firmware/RobotNavigasiOtonom/Config.h) baris 12–14:
   - Jika memakai **Arduino Uno R3**, biarkan `#define BOARD_TYPE BOARD_ARDUINO_UNO` (nilai default).
   - Jika memakai **ESP32 DevKit v1**, ubah menjadi `#define BOARD_TYPE BOARD_ESP32`.
3. Periksa juga parameter dasar sasis di `Config.h` bila ukuran fisik sasis Anda berbeda jauh dari standar:
   - `DIAMETER_RODA_MM` (default `65.0f` mm)
   - `JUMLAH_SLOT_ENCODER` (default `20` slot)
   - `JARAK_RODA_MM` / *track width* jarak antar roda kiri-kanan (default `135.0f` mm)
   - `TEGANGAN_BATERAI_V` — tegangan nominal baterai yang terpasang (default `11.1f` untuk 3S 18650; ubah ke `7.4f` untuk 2S). Konstanta PWM disetel pada baterai 2S (`TEGANGAN_DESAIN_V`), sehingga `Motors::setMotor()` mengalikan setiap perintah PWM dengan $\frac{7.4 - 1.8}{V_{\text{baterai}} - 1.8}$ (`DROP_DRIVER_V` = `1.8 V` rugi tegangan H-bridge) agar kecepatan roda sama di baterai mana pun. Pada 3S, PWM `170` menjadi `102`.
   *(Catatan: `DIAMETER_RODA_MM`, trim motor, bias gyro, dan inversi motor dapat dikalibrasi otomatis nanti lewat `auto_calibrate.py` tanpa perlu mengedit `Config.h` lagi!)*
4. Di Arduino IDE, pilih **Tools → Board** sesuai papan Anda (`Arduino Uno` atau `ESP32 Dev Module`) dan pilih **Tools → Port** yang sesuai.
5. Klik tombol **Upload** ($\rightarrow$). Pastikan proses kompilasi dan upload selesai tanpa error.
6. *(Verifikasi cepat)* Buka **Serial Monitor** di Arduino IDE pada baud rate **`9600`** (`SERIAL_BAUD` di `Config.h`). Anda akan melihat pesan sambutan:
   ```text
   === ROBOT NAVIGASI OTONOM (POLSRI TC253421) ===
   Pilih Ruangan ('1'-'4'), lalu tekan START (D12).
   ```
   **Penting:** Tutup jendela Serial Monitor Arduino IDE sebelum menjalankan `auto_calibrate.py`, karena satu port serial tidak dapat dibuka oleh dua aplikasi secara bersamaan.

---

### Langkah 5: Uji Pre-Flight & Kalibrasi Otomatis (`auto_calibrate.py`)

Wizard `tools/auto_calibrate.py` menguji seluruh kabel sensor/aktuator (**Stage U0**) lalu mengkalibrasi kinematika robot (**Stage U1–U4**) dan menyimpannya secara permanen ke **EEPROM**.

#### Persiapan Sebelum Menjalankan Wizard
- Aktifkan *virtual environment* berisi pyserial: `source .venv/bin/activate` (lihat [Cara Instalasi Prasyarat Software](#cara-instalasi-prasyarat-software)).
- Pastikan baterai robot terisi penuh (2S: `7.4–8.4 V`; 3S: `11.1–12.6 V`) dan sakelar daya robot dalam posisi **ON**.
- Hubungkan robot ke laptop **lewat kabel USB data** (lepas `TXD` HC-05 dari `D0`) **atau lewat Bluetooth HC-05** tanpa kabel (lihat *Opsi: Kalibrasi Penuh Lewat Bluetooth* di bawah).
- Untuk tahap **U0** awal, **ganjal bagian bawah robot** agar roda bebas berputar di udara saat motor diuji.

#### Menjalankan Wizard
```bash
# Opsi 1: Jalankan alur lengkap otomatis (mendeteksi port serial secara otomatis)
python3 tools/auto_calibrate.py

# Opsi 2: Tentukan port serial secara eksplisit
# Contoh di Linux: /dev/ttyUSB0 atau /dev/ttyACM0
# Contoh di macOS: /dev/cu.usbmodem14101 atau /dev/cu.usbserial-1410
# Contoh di Windows: COM3
python3 tools/auto_calibrate.py --port /dev/ttyUSB0

# Opsi 3: Jalankan dalam mode menu interaktif (bisa pilih U0, U1, U2, U3, U4, atau lihat/reset EEPROM)
python3 tools/auto_calibrate.py --port /dev/ttyUSB0 --mode individual
```

#### Opsi: Kalibrasi Penuh Lewat Bluetooth HC-05 (Tanpa Kabel USB)
Seluruh wizard (U0–U4), Serial Monitor, pemilihan ruangan, dan telemetri dapat berjalan lewat Bluetooth karena HC-05 tersambung ke jalur `Serial` yang sama dengan USB pada `9600` baud. **Hanya upload firmware yang tetap wajib lewat kabel USB.** Cara ini berguna untuk U1/U3 karena robot bebas berjalan tanpa terseret kabel.
1. Upload firmware lewat USB (`TXD` HC-05 dilepas), lalu **cabut kabel USB**, pasang kembali `TXD` HC-05 ke `D0`, dan nyalakan sakelar baterai. LED HC-05 berkedip cepat (belum terhubung).
2. Pasangkan HC-05 di laptop **sekali saja**: macOS *System Settings → Bluetooth* (Windows: *Bluetooth & devices*) — biarkan halaman ini terbuka sampai `HC-05` muncul di *Nearby Devices* (macOS hanya memindai saat halaman terbuka) — klik **Connect**, PIN `1234` (beberapa modul `0000`).
   - Status yang lalu kembali menjadi **"Not Connected" itu normal**: HC-05 (Bluetooth Classic SPP) baru benar-benar tersambung ketika sebuah program **membuka port**-nya. **Jangan** di-*Forget*/di-pair ulang — menghapus perangkat juga menghapus port `/dev/cu.HC-05`.
   - HC-05 hanya menerima **satu** koneksi: matikan Bluetooth HP yang pernah tersambung ke HC-05. Jika `HC-05` tidak muncul dalam 30 detik, matikan-nyalakan Bluetooth laptop atau sakelar robot.
3. Cari nama portnya: macOS `ls /dev/cu.*` (misal `/dev/cu.HC-05`), Windows: *COM* keluar (*outgoing*) di pengaturan Bluetooth, Linux: `rfcomm`.
4. Aktifkan venv (`source .venv/bin/activate`), lalu uji koneksi dengan konsol proyek: `python3 tools/serial_console.py --port /dev/cu.HC-05`. Konsol otomatis mengirim `!PING` berulang (maks. 10 detik) sampai muncul `--- Robot terhubung ---`, karena di macOS port Bluetooth langsung terbuka tetapi tautan ke HC-05 baru siap beberapa detik kemudian; LED HC-05 berubah menjadi kedip ganda pelan saat terhubung. Keluar dengan mengetik `exit` (atau `Ctrl+C`) — port otomatis dilepas.
5. Jalankan wizard dengan port Bluetooth: `python3 tools/auto_calibrate.py --port /dev/cu.HC-05`. Wizard juga mengulang `!PING` hingga 10 detik (`...belum ada jawaban (percobaan n), menunggu tautan siap`) sebelum menyerah. Setelah di-pair, sesi berikutnya cukup: sakelar robot ON lalu langsung jalankan konsol/wizard — tidak perlu membuka pengaturan Bluetooth lagi.

> Membuka port Bluetooth **tidak** me-reset Arduino (tidak ada sinyal DTR), sehingga pilihan ruangan dan status lainnya tetap tersimpan.

> **Satu port, satu program.** Serial Monitor Arduino IDE, `serial_console.py`, dan wizard tidak bisa memakai port yang sama bersamaan; konsol dan wizard mengunci port secara eksklusif dan menampilkan cara membebaskannya bila port sedang dipakai. Hindari `python3 -m serial.tools.miniterm` bawaan pyserial: ketikan tidak ditampilkan, `Ctrl+C` ikut terkirim ke robot, dan tombol keluarnya (`Ctrl+]`) sering tidak berfungsi di keyboard Mac sehingga program tampak *freeze* sambil tetap memegang port.

#### Opsi: Kalibrasi U1–U4 Tanpa Kabel (Sketch `Kalibrasi_U1`/`U2`/`U3`/`U4`)
Kabel USB yang menjuntai menahan robot saat maju (U1), berputar (U2), atau melaju jauh (U3), dan HC-05 tidak selalu bisa diandalkan. Untuk itu tersedia **satu sketch terpisah per uji** (U4 ikut disediakan agar alurnya seragam: robot diam, setiap sentuhan D12 membaca sonar sekali). Firmware lomba `RobotNavigasiOtonom` tidak berubah sama sekali; sketch ini memakai modul yang sama (motor, trim/inversi & diameter dari EEPROM, gyro, perlambatan putar), sehingga hasilnya mewakili robot saat lomba.

| Sketch | Gerakan setiap D12 disentuh | Yang diukur | Panduan |
|---|---|---|---|
| `firmware/Kalibrasi_U1/` | Maju lurus 100 cm (menurut encoder) | Jarak nyata dari selotip awal ke as roda | [D. U1](#d-u1-diameter-roda--keseimbangan-motor-robot-di-lantai-maju-100-cm) |
| `firmware/Kalibrasi_U2/` | Berputar di tempat 90° ke kiri | Sudut nyata terhadap garis siku-siku | [E. U2](#e-u2-putar-di-tempat-90-uji-gyro) |
| `firmware/Kalibrasi_U3/` | Lurus 150 cm berpandu gyro | Simpangan as roda dari garis acuan | [F. U3](#f-u3-jalan-lurus-150-cm-berpandu-gyro) |
| `firmware/Kalibrasi_U4/` | Robot diam, sonar dibaca sekali | Jarak kotak dari muka HC-SR04 (10, 20, 40 cm) | [G. U4](#g-u4-akurasi-sonar) |

1. **Siapkan sekali** (setiap habis `git pull` atau mengubah firmware): jalankan `make kalibrasi` dari folder proyek. Arduino IDE tidak bisa membaca file di luar folder sketch, jadi perintah ini menyalin modul firmware utama ke keempat folder sketch (salinan tidak masuk git). Lupa langkah ini = compile berhenti dengan pesan `Jalankan 'make kalibrasi'`.
2. **Upload** sketch yang diinginkan lewat USB (`TXD` HC-05 dilepas dari `D0`), lalu **cabut USB**.
3. **Sakelar ON** → bip 2×, LED berkedip **cepat** = siap.
4. **Sentuhkan jumper `D12` ke `GND`, lepas, jauhkan tangan.** Urutannya: jeda 1 detik (LED mati) → **LED menyala 2 detik: jangan sentuh robot** (bias gyro diukur) → robot bergerak → **bip panjang** = selesai, LED kembali berkedip cepat. Sentuh D12 lagi untuk mengulang; catat hasil fisik setiap run berurutan.
5. **Baca hasil:** colok USB dan buka Serial Monitor (`9600` baud). Membuka port me-reset Uno dan log langsung tercetak; bisa juga kirim `!SOLO:READ`. Jika HC-05 tersambung ke HP, hasil juga tampil langsung setiap run.
   ```
   === KALIBRASI U2 TANPA KABEL ===
   KODE KONFIGURASI: 6A08
   !SOLO:1:U2:DONE:86.10:88.40:150.2:0
   !SOLO:2:U2:DONE:87.02:89.15:148.7:0
   !SOLO:END:2
   ```
   Format setiap baris sama dengan balasan `!STEP:…` ([§A](#a-membaca-balasan-robot)). Log menyimpan **8 run terakhir** dan dipakai bersama keempat sketch; kirim `!SOLO:CLEAR` untuk mengosongkannya. Perintah `!CALIB:READ`/`!CALIB:WRITE` juga berfungsi di sketch ini, jadi trim/diameter bisa dikoreksi tanpa upload ulang.
6. **Selesai kalibrasi:** upload kembali `firmware/RobotNavigasiOtonom/` untuk lomba (parameter EEPROM tetap tersimpan).
7. **Pastikan kalibrasi sejalan dengan firmware lomba:** baris `KODE KONFIGURASI: …` yang dicetak sketch kalibrasi saat menyala harus **sama** dengan yang dicetak firmware lomba (atau balasan `!VER`), dan `!CALIB:READ` di firmware lomba harus menampilkan nilai hasil U1. Sketch hanya pembungkus: setiap uji dijalankan oleh `CalibrationService::executeCommand("!STEP:…")` milik firmware lomba, dengan berkas modul yang disalin byte demi byte oleh `make kalibrasi`, dan profil kalibrasi dibaca dari EEPROM yang sama (alamat 0; log `!SOLO` di alamat 128 tidak menyentuhnya). Kode berbeda berarti salah satu dibangun dari `Config.h` lain: jalankan `make kalibrasi`, upload ulang keduanya, lalu bandingkan lagi.

> Bias gyro: sketch ini mengukur bias 2 detik sebelum setiap run, sedangkan `!STEP:U2` lewat serial pada firmware utama memakai bias 0 (bias hanya diukur saat navigasi dimulai). Hasil U2/U3 dari sketch karena itu sedikit lebih akurat.

#### Opsi: Uji & Kalibrasi Lewat HP Android (Tanpa Laptop)
Jika Bluetooth laptop bermasalah (di macOS, HC-05 sering hanya bisa dibuka **sekali per pairing** sehingga harus di-*unpair*/di-*pair* ulang sebelum setiap program), gunakan HP Android: Bluetooth Classic SPP didukung langsung, tanpa port `/dev/cu.*` maupun pair ulang. Wizard Python tidak berjalan di HP, jadi perintah protokol (tabel di [§6](#6-referensi-protokol-serial-ascii)) dikirim manual dan koreksinya dihitung dengan rumus di bawah. **iPhone tidak bisa** (iOS tidak mendukung SPP).

1. **Pasang aplikasi** *Serial Bluetooth Terminal* (Kai Morich) dari Play Store.
2. **Nyalakan robot dengan urutan yang benar:** kabel `TXD`/`RXD` HC-05 **dilepas** → sakelar ON → tunggu LED HC-05 berkedip cepat → baru pasang `TXD` → `D0` dan `RXD` ← `D1` (lihat [Pemecahan Masalah](#7-pemecahan-masalah-troubleshooting): HC-05 tidak mau menyala bila jalur sinyal sudah terpasang saat sakelar ON).
3. **Pair sekali** di *Pengaturan → Bluetooth* HP: pilih `HC-05`, PIN `1234` (beberapa modul `0000`). HC-05 hanya menerima satu koneksi, jadi putuskan laptop/HP lain.
4. **Sambungkan di aplikasi:** menu ☰ → *Devices* → tab *Bluetooth Classic* → ketuk `HC-05` hingga muncul `Connected` (LED HC-05 berubah menjadi kedip ganda pelan).
5. **Pengaturan:** *Settings → Send → Newline* biarkan `CR+LF` (firmware menerima `\r` maupun `\n`). Simpan perintah yang sering dipakai di tombol makro **M1, M2, …** (tekan lama untuk mengisi).
6. **Simpan bukti:** menu ⋮ → *Save*/*Share* untuk menyimpan log sesi (untuk laporan atau dianalisis ulang).
7. **Aturan mengetik perintah** (kesalahan yang paling sering terjadi):
   - **Satu perintah per baris.** `!DIAG:ALL !DIAG:BEEP:200` dibalas `!ERR:UNKNOWN`.
   - **Wajib diawali `!`.** Baris tanpa `!` (mis. `CALIB:WRITE:...`) **diabaikan diam-diam**: tidak ada balasan dan tidak ada yang berubah.
   - **Tunggu balasan** sebelum mengirim perintah berikutnya, terutama perintah yang menggerakkan motor.
   - Jika panduan memberi **tabel pilihan** perintah, kirim **satu baris saja** yang sesuai kondisi Anda, bukan semuanya.

##### A. Membaca Balasan Robot

| Balasan | Arti setiap angka |
|---|---|
| `!PULSES:<pL>:<pR>` | `pL`/`pR` = jumlah **pulsa encoder** roda kiri/kanan (berapa kali sensor `FC-03` melihat celah piringan 20 celah) selama motor berputar. |
| `!U1:DONE:<pL>:<pR>:<distCm>` | `pL`/`pR` = pulsa kiri/kanan selama uji; `distCm` = jarak **menurut perhitungan robot** = rata-rata pulsa × cm-per-pulsa. Robot berhenti saat `distCm` mencapai 100. |
| `!U2:DONE:<stop>:<diam>:<puncak>:<jenuh>` | `stop` = sudut putar **menurut gyro** saat motor dihentikan; `diam` = sudut menurut gyro **0,7 detik kemudian**, setelah robot selesai meluncur; `puncak` = laju putar terbesar yang terbaca (°/detik); `jenuh` = jumlah sampel (tiap 20 ms) yang **mentok di batas ukur gyro** (±500°/detik; firmware sebelum Desember 2026: ±250°/detik). Firmware lama hanya mengirim `stop`. |
| `!U3:DONE:<pL>:<pR>:<maxErrDeg>:<stop>:<diam>` | Pulsa kiri/kanan selama 150 cm, **simpangan arah terbesar** (derajat) menurut gyro selama melaju, arah robot saat jarak 150 cm tercapai (`stop`), dan arah setelah robot berhenti (`diam`, 0,7 detik kemudian). Firmware lama hanya mengirim tiga angka pertama. |
| `!U4:DONE:<distCm>` | Jarak terbaru yang dibaca sonar. |

- **cm per pulsa** = π × `diam` (mm) ÷ 20 ÷ 10. Roda 65 mm → **±1,02 cm/pulsa**, jadi 100 cm ≈ 98 pulsa per roda. Contoh membaca `!U1:DONE:105:92:100.40`: roda kiri berputar lebih banyak (105 vs 92) → robot berbelok ke **kanan**.
- **`distCm` wajar 1–2 cm di atas 100**: firmware memeriksa jarak tiap 20 ms dan roda masih berputar sedikit karena momentum setelah motor dimatikan.
- **Pulsa "sisa putaran":** jika `!DIAG:MOTOR` dikirim kurang dari ±1 detik setelah perintah motor sebelumnya, roda sebelumnya masih berputar sehingga pulsanya ikut terhitung (mis. `!PULSES:18:22` saat hanya roda kanan yang diperintah). Itu bukan kerusakan encoder; beri jeda 2 detik antar uji.

##### B. Uji U0 (Angkat Robot agar Roda Menggantung)

| Kirim | Balasan yang diharapkan | Cara membaca |
|---|---|---|
| `!PING` | `!PONG` | Tautan hidup |
| `!DIAG:ALL` | `!DIAG:RES:1:<cm>:<irL>:<irR>:<whoAmI>` | `1` = MPU OK; `whoAmI` = identitas chip (`68` MPU6050, `70` MPU6500, `71`/`73` MPU9250/9255; `00`/`FF` = tidak ada jawaban I2C → kabel/daya); sonar harus 2–400 cm |
| `!DIAG:ALL` ×3 | `irL`/`irR` | Kirim tanpa halangan, lalu dengan tangan di sisi **kiri** (`irL` harus `1`), lalu di sisi **kanan** (`irR` harus `1`) |
| `!DIAG:BEEP:200` | `!OK` | Buzzer berbunyi & LED D13 menyala 0,2 detik **sebelum** `!OK`. Hanya terdengar "klik" (cek dengan `!DIAG:BEEP:2000`) = buzzer pasif dengan firmware lama/`BUZZER_PASIF 0` → upload firmware dengan `BUZZER_PASIF 1` |
| `!DIAG:MOTOR:140:0:400` | `!PULSES:<pL>:0` | Roda **kiri** berputar 0,4 detik; catat **arahnya** (maju/mundur); `pL` normalnya puluhan (minimal ±5) |
| `!DIAG:MOTOR:0:140:400` | `!PULSES:0:<pR>` | Sama untuk roda **kanan** |
| `!DIAG:MOTOR:140:140:400` ×2 | `!PULSES:<pL>:<pR>` | **Cek baterai:** jika kiriman kedua hanya ±setengah pulsa kiriman pertama (mis. `25:20` lalu `12:10`), tegangan baterai turun saat dibebani dua motor → isi ulang sebelum U1 |

##### C. Mengubah Parameter EEPROM (`!CALIB:WRITE` Menimpa Ketujuh Nilai Sekaligus)
1. Kirim `!CALIB:READ` → `!CALIB:DATA:<diam>:<tL>:<tR>:<bias>:<invL>:<invR>:<gyroSign>`.
2. Salin ketujuh nilai itu dan **ubah hanya yang perlu**, lalu kirim `!CALIB:WRITE:<diam>:<tL>:<tR>:<bias>:<invL>:<invR>:<gyroSign>` → `!OK` (nilai langsung dipakai tanpa restart). Kirim `!CALIB:READ` lagi untuk memastikan tersimpan.
   - **Arah motor:** roda berputar **mundur** pada `!DIAG:MOTOR` → balik tanda `invL`/`invR`-nya (`1` ↔ `-1`). Roda yang **tidak berputar** jangan diubah, karena itu masalah daya/driver.
   - **Orientasi MPU:** chip menghadap **atas** → `gyroSign` `1`; menghadap **bawah** → `-1`.
   - **Rentang yang diterima firmware** (di luar ini dibalas `!ERR:INVALID`): `diam` 30–150 mm, `tL`/`tR` 0,70–1,30, `invL`/`invR`/`gyroSign` `1` atau `-1`. Wizard Python membatasi trim lebih ketat (0,75–1,25); ikuti batas wizard.
   - Contoh: robot membalas `!CALIB:DATA:65.00:1.000:1.000:0.000:1:1:1`, kedua roda berputar mundur, dan chip MPU menghadap bawah → kirim `!CALIB:WRITE:65.00:1.000:1.000:0.000:-1:-1:-1`.

##### D. U1: Diameter Roda & Keseimbangan Motor (Robot di Lantai, Maju 100 cm)
1. **Syarat:** U0 lulus, arah kedua roda sudah **maju**, dan baterai penuh (cek baris terakhir tabel U0). Siapkan lantai kosong ±2 m, meteran, dan selotip.
2. **Jika robot berbelok terlalu tajam untuk diukur**, pasang trim awal dari rasio pulsa U0 (satu roda per uji): roda yang pulsanya lebih banyak dikalikan `pulsa_lambat ÷ pulsa_cepat`. Contoh: `!PULSES:27:0` dan `!PULSES:0:22` → kiri lebih cepat → `tL = 22 ÷ 27 ≈ 0,815`.
3. **Tandai titik awal:** tempel selotip di lantai **tepat di bawah as roda** (titik tengah roda), lalu kirim `!STEP:U1`.
4. **Ukur `D_nyata`:** jarak **garis lurus** dari selotip ke as roda yang sama setelah robot berhenti.
5. **Hitung koreksi** (gunakan rata-rata beberapa run; buang pencilan yang jelas aneh, mis. `141:73` saat roda tersangkut):
   - **Diameter baru** = `diam × D_nyata ÷ distCm`.
   - **Trim:** jika `pL > pR` (robot belok ke kanan) → `tL_baru = tL × pR ÷ pL`; jika `pR > pL` (belok ke kiri) → `tR_baru = tR × pL ÷ pR`.
6. Tulis lewat `!CALIB:WRITE`, ulangi `!STEP:U1` dari selotip awal sampai **lulus:** `|D_nyata − 100| ≤ 3 cm` **dan** selisih pulsa `|pL − pR| ÷ max(pL, pR) ≤ 3 %`.

> **Arah koreksi diameter sering terbalik:** robot yang berjalan **terlalu jauh** butuh diameter **lebih besar**, bukan lebih kecil. Diameter kecil membuat robot mengira tiap pulsa menempuh jarak pendek, sehingga ia butuh lebih banyak pulsa dan berjalan makin jauh.
>
> **Diameter hasil kalibrasi boleh jauh dari ukuran fisik roda.** Nilai ini adalah *diameter efektif* yang juga menampung celah encoder yang tidak terhitung. Yang penting jumlah pulsa **konsisten** antar run.

**Contoh nyata (robot 3S + L298N proyek ini, Desember 2026):**

| Langkah | Kirim / balasan | Keterangan |
|---|---|---|
| U0 | `!PULSES:27:0`, `!PULSES:0:22` | Roda kiri ±20 % lebih cepat |
| Trim awal | `!CALIB:WRITE:…:0.815:1.000:…` | `22 ÷ 27 ≈ 0,815` |
| U1 (diam 60 mm, tidak sengaja diperkecil dari 65) | `!U1:DONE:105:108:100.37` | Belok sedikit ke kiri; `D_nyata` ±130 cm |
| Koreksi | `!CALIB:WRITE:77.70:0.815:0.972:0.000:-1:1:-1` | `60 × 130 ÷ 100,37 ≈ 77,7 mm`; rata-rata run `pL` 105,75 / `pR` 108,75 → `tR = 105,75 ÷ 108,75 ≈ 0,972` |
| U1 ulang | `!U1:DONE:84:83:101.91` | Selisih 1,2 % ✅, `D_nyata` ±100 cm ✅ → **U1 lulus** |

##### E. U2: Putar di Tempat 90° (Uji Gyro)
1. **Garis acuan siku-siku:** tempel selotip **A** lurus di depan robot searah hadapnya, dan selotip **B** tegak lurus A ke arah **kiri** robot (pakai sudut buku/kertas A4 sebagai penggaris siku).
2. Biarkan robot **diam 2 detik** (jangan disentuh), lalu kirim `!STEP:U2:90`. Robot harus berputar ke **kiri** (berlawanan jarum jam) dan berhenti sendiri (paling lama 5 detik).
3. **Ukur galat sudut tanpa busur:** ukur seberapa jauh ujung depan robot melenceng dari garis B pada jarak ±30 cm dari pusat putar.

| Melenceng (pada 30 cm) | 1 cm | 1,5 cm | 2 cm | **2,6 cm** | 4 cm | 5 cm | 10 cm | 30 cm |
|---|---|---|---|---|---|---|---|---|
| Galat sudut | 1,9° | 2,9° | 3,8° | **5,0°** | 7,6° | 9,5° | 18,4° | 45° |

4. **Lulus** bila galat ≤ 5°. Yang dinilai adalah **`diam`** (sudut setelah robot benar-benar berhenti), wajar 86–94. `stop` boleh jauh lebih kecil: firmware membaca laju gyro, memperkirakan luncuran (ω·|ω| / (2·`DECEL_BEBAS_DPS2`)), lalu mematikan motor **lebih awal** supaya robot meluncur masuk ±4° (`TOL_ORIENTASI_DEG`); bila luncuran akan melewati target, motor didorong berlawanan arah (`PWM_REM_LAWAN`). Contoh simulasi: `!U2:DONE:80.56:88.96:117.0:0`. **Kalibrasi `DECEL_BEBAS_DPS2`** dari tiga run U2: luncuran nyata = `diam` − `stop`; luncuran perkiraan firmware ≈ (90 − `stop`) − 2; nilai baru = nilai lama × perkiraan ÷ nyata (rata-ratakan ketiga run). Contoh robot proyek ini (nilai lama 1000): `!U2:DONE:57.50:81.04:241.1:0` → nyata 23,5°, perkiraan 30,5° → ±1300; tiga run memberi 1150–1300, dipakai **1170**. Ringkasnya: `diam` di bawah 86 → naikkan, di atas 94 → turunkan (di `Config.h`, lalu `make kalibrasi` dan upload ulang).

**Jika U2 gagal:**
- **Robot berputar terus atau ke kanan** → tanda gyro salah: balik `gyroSign` lewat `!CALIB:WRITE`.
- **Robot kebablasan** (berputar lebih dari 90°) → ada dua penyebab yang mungkin, dan keduanya bisa terjadi bersamaan. Kirim `!STEP:U2:90`, ukur sudut nyata, lalu bandingkan dengan keempat angka balasan `!U2:DONE:<stop>:<diam>:<puncak>:<jenuh>`:

| Pola balasan | Penyebab | Arti |
|---|---|---|
| `jenuh` > 0, `puncak` mendekati batas ukur (±500, firmware lama ±250), dan sudut nyata **jauh di atas** `diam` | **Gyro jenuh:** robot berputar lebih cepat dari batas ukur gyro, sehingga sudut yang dijumlahkan gyro terlalu kecil | Sudut nyata − `diam` = bagian yang "hilang" karena jenuh |
| `diam` **jauh di atas** `stop`, dan sudut nyata ≈ `diam` | **Momentum:** gyro membaca benar, tetapi robot masih meluncur setelah motor dimatikan | `diam` − `stop` = besarnya luncuran |

Contoh: `!U2:DONE:86.35:101.20:250.1:14` dengan sudut nyata 135° → luncuran ±15° (`101,2 − 86,35`), sisanya ±34° hilang karena 14 sampel (±0,3 detik) gyro jenuh.

Dengan firmware lama (balasan hanya satu angka), bedakan kedua penyebab memakai dua target terpisah (posisikan ulang dan diamkan 2 detik sebelum masing-masing): `!STEP:U2:45` lalu `!STEP:U2:135`, ukur sudut nyata keduanya.

| Hasil | Penyebab | Akibat & perbaikan |
|---|---|---|
| Kelebihan **tetap** (mis. selalu ±45°: 45 → ±90, 135 → ±180) | **Momentum:** robot masih berputar setelah motor dimatikan | Firmware lama memutar dengan PWM tetap (`PWM_TURN` 140) tanpa melambat. Firmware sekarang melambat menjelang target lalu mengerem dengan dorongan balik berpandu gyro; jika masih kebablasan, naikkan `PWM_REM_LAWAN` atau turunkan `PWM_TURN` di `Config.h`, lalu upload ulang |
| Kelebihan **sebanding** target (mis. ±56 %: 45 → ±70, 135 → ±210) | **Gyro membaca terlalu kecil**, mis. putaran lebih cepat dari batas ukur gyro (`GYRO_CONFIG_FS`/`GYRO_SCALE_LSB_PER_DPS`, kini ±500°/detik) | Semua sudut navigasi ikut salah. **Butuh upload firmware** (rentang gyro lebih besar atau putaran lebih lambat) |

> Lewat `!CALIB:WRITE` hanya diameter, trim, bias gyro, arah motor, dan `gyroSign` yang dapat diubah. Kecepatan putar, perlambatan menjelang target, dan rentang ukur gyro ada di firmware (`Config.h`/`MotionController.cpp`). *Status robot proyek ini (Desember 2026): balasan 4 angka membuktikan penyebabnya momentum, bukan gyro: `!U2:DONE:85.95:98.44:210.2:0` (tidak jenuh, puncak 210 °/detik) dengan sudut nyata sedikit di atas 90°, cocok dengan `diam` 98,4° — robot meluncur ±12° setelah motor mati. Perbaikannya perlambatan menjelang target di `MotionController::rotateTowards()`. Tanpa kabel USB (sketch `Kalibrasi_U2`) robot berputar jauh lebih cepat: `!U2:DONE:88.43:121.78:250.1:10` — gyro jenuh ±0,2 detik dan luncuran ±35°. Rentang gyro ±500°/detik menghilangkan jenuh (`!U2:DONE:90.31:124.17:298.4:0`, sudut nyata ±120° ≈ `diam`), tetapi menghubung-singkat motor tidak mengerem lewat L298N (transistor bipolar memakan ±1,7 V dari tegangan balik motor): luncuran tetap ±35°. Firmware sekarang memprediksi luncuran dari laju gyro di setiap putaran di tempat (`MotionController::rotateTowards()`, dipakai U2, `ORIENTASI`, dan pemindaian rintangan): motor dimatikan lebih awal agar robot meluncur masuk toleransi, atau didorong berlawanan arah bila luncuran akan melewati target. Navigasi juga tidak lagi berputar balik 180° ke waypoint yang terlewat sedikit, dan waypoint jalur bypass (y = ±20 cm) memakai toleransi 2 cm. Dengan `DECEL_BEBAS_DPS2` 1000 robot berhenti ±8° sebelum target (`!U2:DONE:57.50:81.04:241.1:0`, sudut nyata sedikit di bawah 90°); dikalibrasi menjadi 1170. Odometri kini memberi tanda pulsa encoder saat motor mati menurut arah terakhir yang diperintahkan (roda yang meluncur tetap berputar ke arah itu), sehingga luncuran setelah berputar tidak lagi terbaca sebagai robot maju ±3 cm.**rem lawan berpandu gyro**: begitu sudut tercapai, motor diputar berlawanan arah (`PWM_REM_LAWAN`) sampai laju putar gyro turun di bawah `REM_LAWAN_SELESAI_DPS` (30°/detik) atau berbalik, paling lama `REM_LAWAN_MAX_MS` (300 ms). Rem lawan baru dipakai di U2; navigasi (`STATE_ORIENTASI`) belum, karena simulasi dengan inersia (`tools/sim_navigation --tau 0.08`) menunjukkan navigasi belum selalu tiba di ruangan bila robot meluncur, dengan maupun tanpa rem.*

##### F. U3: Jalan Lurus 150 cm Berpandu Gyro
1. Tempel selotip lurus sepanjang ±170 cm dari as roda searah hadap robot (garis acuan), lalu kirim `!STEP:U3`.
2. Setelah robot berhenti, ukur **jarak tegak lurus** as roda dari garis acuan.
3. **Lulus** bila ≤ 5 cm. Arah akhir robot (`diam`) wajar dalam ±4°. Setelah jarak tercapai, firmware tidak langsung membiarkan robot meluncur: selama 0,7 detik ia menahan arah 0° dengan gyro, karena roda kiri dan kanan tidak meluncur sama jauh (robot proyek ini sempat berbelok ±20° ke kanan setelah motor mati, padahal lintasannya lurus: `!U3:DONE:130:124:13.06`). `maxErrDeg` besar (> 10°) berarti robot sempat melenceng jauh sebelum dikoreksi gyro; jika robot **selalu** melenceng ke sisi yang sama, perhalus trim U1 sebesar 1–2 % dan ulangi. U3 bergantung pada gyro, jadi selesaikan U2 dahulu.

##### G. U4: Akurasi Sonar
1. Letakkan kotak/buku tegak di depan sonar pada jarak **10 cm** (diukur dari muka sensor `HC-SR04`), kirim `!STEP:U4`, catat `distCm`.
2. Ulangi untuk **20 cm** dan **40 cm**.
3. **Lulus** bila tiap selisih ≤ 1,0 cm. Selisih besar atau tidak stabil: pastikan permukaan kotak tegak lurus sensor dan tidak ada kabel di depan sonar.

##### H. Menjalankan Robot
Kirim `1`–`4` untuk memilih ruangan, lalu tempelkan jumper `D12` ke `GND` (START). **Jangan sentuh robot 2 detik pertama** (`STATE_KALIBRASI` mengukur bias gyro). Telemetri yang tampil dapat disimpan lewat ⋮ → *Save* lalu disalin ke laptop untuk `tools/plot_trajectory.py`.


#### Penjelasan Setiap Tahap di Dalam Wizard

1. **Stage U0 — Pre-Flight Hardware Diagnostics (*Hard-Gate*):**
   - **U0.1 MPU6050:** Mengecek respons alamat I2C `0x68` (`WHO_AM_I`), lalu menanyakan **orientasi pemasangan**: chip menghadap **ATAS** / **BAWAH** / **tegak**, dan arah panah sumbu X (depan/belakang/kiri/kanan). Atas $\rightarrow$ `gyroSign = +1`, bawah $\rightarrow$ `gyroSign = -1` (disimpan ke EEPROM); arah panah X hanya dicatat karena firmware hanya memakai gyro sumbu Z. Modul **tegak/miring ditolak** dan mengunci U1–U4. Orientasi juga dapat diubah kapan saja lewat menu **[8] Atur Orientasi MPU6050** (`--mode individual`).
   - **U0.2 Sonar HC-SR04:** Memastikan pantulan jarak valid (`2.0–400.0 cm`) tanpa timeout.
   - **U0.3 Sensor IR FC-51:** Dekatkan tangan ke sensor kiri dan kanan lalu konfirmasi ke wizard apakah LED modul FC-51 menyala saat dihalangi.
   - **U0.4 Buzzer & LED:** Konfirmasi buzzer berbunyi dan LED berkedip singkat.
   - **U0.5 Motor & Encoder:** Angkat robot agar roda menggantung. Robot memutar roda kiri (400 ms), lalu wizard **langsung** bertanya apa yang terlihat: **`1` MAJU**, **`2` MUNDUR**, atau **`3` tidak berputar** (diam/hanya berdengung); lalu hal yang sama untuk roda kanan. Roda yang dijawab **MUNDUR** otomatis dikoreksi lewat flag *Software Polarity Inversion* di EEPROM tanpa membongkar kabel. Roda yang **tidak berputar** tidak diubah polaritasnya dan memberi petunjuk daya/driver (baterai, `OUT1–OUT4`, `ENA`/`ENB`). Roda yang berputar tetapi encoder-nya mencatat kurang dari 5 pulsa dinyatakan gagal dengan petunjuk encoder (`FC-03`, `D2`/`D3`).
   - *Aturan Keamanan:* Jika ada sub-tes U0 yang gagal, wizard akan **mengunci** pengujian gerak (`U1–U4`) dan menampilkan petunjuk pin kabel mana yang perlu diperiksa.

2. **Stage U1 — Kalibrasi Encoder & Diameter Roda (Target: 100 cm):**
   - Turunkan robot ke lantai datar dan posisikan roda tepat di garis `0 cm` pada lakban.
   - Wizard memerintahkan robot maju lurus sepanjang `100 cm` menurut estimasi firmware.
   - Ukur jarak fisik aktual dengan meteran pita, lalu masukkan angkanya ke terminal.
   - Jika galat jarak $> 3.0\text{ cm}$ atau selisih pulsa kiri vs kanan $> 3\%$, wizard otomatis menghitung ulang `DIAMETER_RODA_MM` dan rasio `TRIM_MOTOR_KIRI`/`KANAN`, menyimpannya ke EEPROM, dan meminta Anda mengulang pengujian (maksimal 5 iterasi hingga lulus).

3. **Stage U2 — Zero-Bias Gyroscope & Uji Rotasi $\pm 90^\circ$:**
   - Letakkan robot diam di atas busur derajat lantai pada posisi $0^\circ$.
   - Robot diam selama `2 detik` untuk mengambil rata-rata *zero-rate bias* gyroscope.
   - Robot berputar di tempat menuju $+90^\circ$ (dan/atau $-90^\circ$). Ukur sudut fisik aktual pada busur lantai dan masukkan ke wizard (syarat lulus: galat $\le 5.0^\circ$).

4. **Stage U3 — Uji Lintasan Lurus 150 cm Berpemandu Gyro:**
   - Posisikan robot pada garis acuan lurus sepanjang `150 cm`.
   - Robot melaju lurus sejauh `150 cm` dengan koreksi proporsional gyroscope aktif.
   - Ukur pergeseran menyamping (deviasi sumbu Y dari garis lurus) di titik akhir dan masukkan ke wizard (syarat lulus: $|y_{\text{deviasi}}| \le 5.0\text{ cm}$).

5. **Stage U4 — Uji Akurasi Sensor Ultrasonik HC-SR04:**
   - Letakkan kotak kardus `20 × 20 cm` tegak lurus di depan sensor pada jarak **10 cm**, **20 cm**, dan **40 cm** sesuai instruksi wizard.
   - Wizard membandingkan bacaan sonar terhadap jarak mistar (syarat lulus: galat $\le 1.0\text{ cm}$).

Setelah seluruh tahap selesai:
- Parameter terkalibrasi tersimpan permanen di **EEPROM** (dilindungi signature `0xCA1B` dan *checksum* CRC-8) dan otomatis dimuat setiap kali robot dinyalakan.
- Seluruh riwayat pengujian tercatat otomatis ke file `tools/calibration_log.csv` (dibuat otomatis oleh wizard saat pertama kali dijalankan; tidak disimpan di git) untuk lampiran laporan praktikum Anda.

---

### Langkah 6: Menjalankan Robot di Arena Navigasi

Setelah kalibrasi selesai, cabut kabel USB (robot siap berjalan otonom dengan baterai):

1. **Letakkan Robot di Titik Start:** Posisikan robot pada koordinat `(0, 0)` di tengah koridor menghadap lurus ke arah sumbu `+X` (sejajar garis tengah koridor). Pastikan robot dalam `STATE_IDLE` (**LED status berkedip lambat setiap 1 detik**).
2. **Pilih Ruangan Tujuan (`1`–`4`):**
   - Kirim karakter angka **`1`**, **`2`**, **`3`**, atau **`4`** (tanpa perlu tanda `!`) melalui **Serial Monitor (9600 baud)** atau lewat Bluetooth HC-05 dengan konsol proyek (`python3 tools/serial_console.py --port /dev/cu.HC-05 --csv babak1_room2.csv`, ketik angka lalu Enter) sebelum memulai. Lewat Bluetooth, konsol yang sama sekaligus merekam telemetri (lihat di bawah).
   - *(Jika tidak memilih, target default adalah **Room 1**).*
3. **Mulai Navigasi:** Tekan tombol fisik **START** (`D12` pada Arduino Uno / `GPIO 15` pada ESP32).
4. **Amati Urutan Eksekusi:**
   - **`STATE_KALIBRASI` (2 detik pertama):** LED menyala solid, motor diam. **Jangan sentuh atau goyang robot** selama 2 detik ini karena sistem sedang menghitung *zero-bias* gyroscope sebelum jalan.
   - **Navigasi Aktif (`ORIENTASI` $\leftrightarrow$ `MAJU` $\leftrightarrow$ `PINDAI`/`MUNDUR`):** Robot berputar menghadap waypoint, melaju ke pintu masuk ruangan, menghindar jika ada kotak rintangan `20 × 20 cm` di koridor, lalu masuk ke pusat ruangan tujuan.
   - **Saat Tiba (`STATE_TIBA`):** Motor berhenti, **LED menyala solid**, dan **Buzzer berbunyi 3x beep** singkat.
   - **Jika Terjadi Kendala (`STATE_GAGAL`):** Motor berhenti seketika, **LED berkedip cepat** (100 ms on/off), dan **Buzzer berbunyi kontinu selama 2 detik**.

#### Kotak Hitam: Membaca Jejak Run Tanpa Kabel (`!LOG:READ`)
Firmware lomba merekam setiap run ke EEPROM, sehingga run tanpa kabel maupun HP tetap bisa didiagnosis:
1. Jalankan robot seperti biasa (pilih ruangan, START). Setiap START menghapus rekaman lama dan mulai merekam run baru.
2. Setelah robot **TIBA**/**GAGAL**, atau setelah Anda mematikannya karena perilakunya aneh, colok USB, buka Serial Monitor (9600 baud) dan kirim `!LOG:READ`. Contoh:
   ```
   t_ms,state,x,y,theta,jarak,iWp,irL,irR,failsafe
   0,KALIBRASI,0.0,0.0,0.0,400,0,0,0,0
   2000,ORIENTASI,0.0,0.0,0.0,400,0,0,0,0
   2020,MAJU,0.1,0.0,0.0,400,0,0,0,0
   2520,MAJU,9.8,0.1,0.4,388,0,0,0,0
   ...
   !LOG:END:50:0
   ```
   Kolom: waktu sejak START (ms), state, pose odometri (cm, derajat), jarak sonar (cm, maks 255), indeks waypoint, IR kiri/kanan (1 = melihat dinding), dan kode failsafe pada baris `GAGAL` (`1` waktu habis, `2` macet, `3` keluar koridor, `4` terjebak). Yang tersimpan adalah **50 catatan terakhir** (±25 detik terakhir saat melaju tanpa banyak perpindahan state); angka kedua di `!LOG:END` adalah jumlah catatan yang terbuang karena terlalu rapat.
3. Salin baris CSV (mulai dari `t_ms,...`) ke file, misalnya `run1.csv`, lalu plot: `python3 tools/plot_trajectory.py run1.csv -o run1.svg`.

> Mematikan robot tidak menghapus rekaman. Membuka Serial Monitor (yang me-reset Arduino) juga tidak; hanya START berikutnya atau `!LOG:CLEAR` yang menghapusnya. Penulisan ke EEPROM dicicil 2 byte per siklus 20 ms supaya kendali robot tidak tersendat.

#### Merekam & Memvisualisasikan Telemetri Robot Fisik
Selama robot bergerak di state aktif (`KALIBRASI` s.d. `MUNDUR`), firmware mengirimkan data telemetri ke port Serial setiap `200 ms` dalam format CSV. Saat `IDLE` tidak ada telemetri (Serial Monitor tetap bersih untuk perintah `!...`), dan saat `TIBA`/`GAGAL` dikirim tepat satu baris pose akhir:
```text
t_ms,state,x,y,theta,jarak,iWp
```
Contoh baris log serial:
```text
# STATE -> KALIBRASI
# STATE -> ORIENTASI
# STATE -> MAJU
2200,MAJU,12.45,0.32,0.85,145.20,0
```
Cara termudah merekamnya adalah **lewat Bluetooth HC-05** (robot berjalan tanpa kabel) dengan konsol proyek: opsi `--csv` hanya menyimpan baris telemetri beserta header, sehingga file langsung siap diplot. Jalankan sebelum menekan START, pilih ruangan dengan mengetik angkanya, lalu ketik `exit` setelah robot `TIBA`/`GAGAL`:
```bash
source .venv/bin/activate
python3 tools/serial_console.py --port /dev/cu.HC-05 --csv babak1_room2.csv --log babak1_room2.txt
python3 tools/plot_trajectory.py babak1_room2.csv -o babak1_room2.svg
```
(`--log` menyimpan seluruh baris termasuk `# STATE -> ...` untuk lampiran laporan.) Jika merekam dari Serial Monitor Arduino IDE, salin hanya baris berawalan angka ke file `.csv`, lalu jalankan `python3 tools/plot_trajectory.py log_uji_arena.csv -o grafik_uji_arena.svg`.

---

## 5. Kalibrasi Manual Alternatif (`Uji_Encoder` & `Uji_MPU6050`)

Jika Anda ingin menguji komponen secara terpisah tanpa Python CLI, repositori juga menyediakan dua *sketch* diagnostik mandiri di folder `firmware/`. Sebelum membukanya di Arduino IDE, jalankan **`make kalibrasi`** sekali dari folder proyek (dan setiap habis `git pull`/mengubah `Config.h`): perintah ini menyalin `Config.h` dan `EncoderGlitchFilter.h` ke folder kedua sketch, karena Arduino IDE tidak bisa membaca file di luar folder sketch. Lupa langkah ini = compile berhenti dengan pesan `Jalankan 'make kalibrasi'`.

1. **`firmware/Uji_Encoder/Uji_Encoder.ino` (Protokol U1):**
   - Upload sketch ke Arduino Uno dan buka Serial Monitor (`115200 baud`).
   - Perintah serial yang tersedia:
     - `'f'` : Maju lurus otomatis sejauh `100 cm` (~98 pulsa).
     - `'1'` : Putar hanya roda kiri (PWM 160).
     - `'2'` : Putar hanya roda kanan (PWM 160).
     - `'0'` : Reset counter pulsa ke `0`.
     - `'s'` : Berhenti darurat.
2. **`firmware/Uji_MPU6050/Uji_MPU6050.ino` (Protokol U2):**
   - Upload sketch, diamkan robot 2 detik saat menyala untuk kalibrasi bias, lalu buka Serial Monitor (`115200 baud`).
   - Perintah serial yang tersedia:
     - `'l'` : Putar kiri *in-place* menuju `+90°`.
     - `'r'` : Putar kanan *in-place* menuju `-90°`.
     - `'0'` : Reset sudut ke `0°`.
     - `'c'` : Rekalibrasi bias diam.
     - `'s'` : Berhenti darurat.

> **Catatan:** Jika Anda menyetel parameter secara manual dari `Uji_Encoder` / `Uji_MPU6050`, nilai konstanta harus diperbarui di `firmware/RobotNavigasiOtonom/Config.h` lalu di-upload ulang—atau pastikan EEPROM telah di-reset (`!CALIB:RESET`) agar profil EEPROM lama tidak menimpa nilai `Config.h`. Untuk alur kerja termudah, gunakan `tools/auto_calibrate.py`.
>
> Sketch `Uji_Encoder` / `Uji_MPU6050` **tidak** memakai kompensasi tegangan baterai (`TEGANGAN_BATERAI_V`); pada baterai 3S roda akan berputar lebih cepat daripada firmware utama.

---

## 6. Referensi Protokol Serial ASCII

Saat firmware utama `RobotNavigasiOtonom` berada di `STATE_IDLE`, komunikasi serial (`SERIAL_BAUD` = `9600` baud, diakhiri newline `\n`) mendukung perintah berikut:

| Perintah Dikirim | Respon Firmware | Keterangan |
| :--- | :--- | :--- |
| `1` / `2` / `3` / `4` | *(tanpa balasan frame)* | Memilih target ruangan tujuan (`Room 1`–`Room 4`) |
| `!PING` | `!PONG` | Mengecek koneksi serial aktif |
| `!DIAG:ALL` | `!DIAG:RES:<mpu>:<sonar>:<irL>:<irR>:<whoAmI>` | Membaca status MPU6050 (`1`/`0`), jarak sonar (cm), IR kiri/kanan, & nilai mentah `WHO_AM_I` (hex, mis. `68`; `00` = tidak ada jawaban I2C) |
| `!DIAG:MOTOR:<pwmL>:<pwmR>:<ms>` | `!PULSES:<pL>:<pR>` | Memutar motor selama `<ms>` milidetik & mengembalikan jumlah pulsa |
| `!DIAG:BEEP:<ms>` | `!OK` | Membunyikan buzzer selama `<ms>` milidetik |
| `!STEP:U1` | `!U1:DONE:<pL>:<pR>:<distCm>` | Eksekusi uji translasi lurus 100 cm |
| `!STEP:U2:<angle>` | `!U2:DONE:<stop>:<diam>:<puncak>:<jenuh>` | Eksekusi rotasi *in-place* sebesar `<angle>` derajat; sudut gyro saat motor berhenti, sudut 0,7 detik kemudian (setelah meluncur), laju puncak (°/detik), & jumlah sampel gyro jenuh (±500°/detik) |
| `!STEP:U3` | `!U3:DONE:<pL>:<pR>:<maxErrDeg>:<stop>:<diam>` | Eksekusi uji jalur lurus 150 cm berpandu gyro, lalu menahan arah 0° selama robot meluncur berhenti; arah saat berhenti & setelah diam |
| `!STEP:U4` | `!U4:DONE:<distCm>` | Mengambil pembacaan jarak sonar terbaru |
| `!CALIB:READ` | `!CALIB:DATA:<diam>:<tL>:<tR>:<bias>:<invL>:<invR>:<gyroSign>` | Membaca parameter kalibrasi aktif (`gyroSign` `+1` = chip MPU6050 menghadap atas, `-1` = menghadap bawah) |
| `!CALIB:WRITE:<diam>:<tL>:<tR>:<bias>:<invL>:<invR>:<gyroSign>` | `!OK` / `!ERR:INVALID` | Menyimpan parameter kalibrasi baru ke EEPROM (`gyroSign` harus `1`/`-1`; format lama 6 field tetap diterima dan mempertahankan `gyroSign` tersimpan) |
| `!CALIB:RESET` | `!RESET:OK` | Menghapus EEPROM & kembali ke nilai default `Config.h` |
| `!VER` | `!VER:<kode>` | Kode konfigurasi 4 digit heksa (CRC-16 semua konstanta gerak & sensor di `Config.h`). Firmware lomba dan sketch `Kalibrasi_U*` juga mencetaknya saat menyala (`KODE KONFIGURASI: …`); kode sama = pengaturan gerak sama |
| `!LOG:READ` | Baris CSV `t_ms,state,x,y,theta,jarak,iWp,irL,irR,failsafe`, lalu `!LOG:END:<jumlah>:<terbuang>` | Isi **kotak hitam**: jejak run navigasi terakhir (setiap perpindahan state + sampel tiap 0,5 detik, 50 catatan terakhir) yang tersimpan di EEPROM; dibaca setelah run tanpa kabel |
| `!LOG:CLEAR` | `!OK` | Mengosongkan kotak hitam (START juga selalu memulai rekaman baru) |
| `!TRIP:READ` | `!TRIP:<pL>:<pR>` / `!TRIP:NONE` | Pulsa trip terakhir yang tersimpan di EEPROM (robot didorong tangan tanpa USB, disimpan otomatis setelah roda diam 1 detik bila ≥20 pulsa; trip baru dimulai saat Arduino menyala/reset) |

---

## 7. Pemecahan Masalah (Troubleshooting)

- **Error `Modul 'pyserial' belum terinstall`, `No module named 'serial'`, atau `externally-managed-environment`:**
  pyserial belum terpasang untuk Python yang sedang dipakai. Aktifkan venv proyek (`source .venv/bin/activate`) lalu jalankan ulang perintahnya; jika `.venv` belum ada, buat dulu dengan `python3 -m venv .venv && .venv/bin/pip install pyserial`. Gunakan `--mock` jika hanya ingin simulasi tanpa robot fisik.
- **Port serial tidak ditemukan / `Permission denied` di Linux:**
  1. Pastikan kabel USB adalah **kabel data** (bukan kabel daya saja).
  2. Cek nama port dengan `ls /dev/ttyUSB* /dev/ttyACM*` (Linux) atau `ls /dev/cu.*` (macOS).
  3. Di Linux, pastikan user sudah masuk grup `dialout` (`sudo usermod -aG dialout $USER` lalu login ulang).
  4. Tutup **Serial Monitor Arduino IDE** sebelum menjalankan `auto_calibrate.py`.
- **`Could not exclusively lock port`, `Resource temporarily unavailable`/`Resource busy`, atau wizard `!PING timeout` padahal robot menyala:**
  Port masih dipegang program lain — sering kali `miniterm` atau konsol lama yang tampak *freeze* tetapi masih berjalan di jendela terminal lain. Cari programnya dengan `lsof /dev/cu.HC-05` (ganti dengan port Anda), hentikan dengan `kill <PID>` atau tutup jendela terminalnya, lalu ulangi. Lewat kabel USB, pastikan juga `TXD` HC-05 dilepas dari `D0`.
- **LED HC-05 tidak menyala sama sekali / HC-05 tidak muncul di daftar Bluetooth:**
  1. LED yang mati berarti modul **tidak mendapat daya** (modul sehat langsung berkedip cepat begitu diberi 5V). Baca label pin di **belakang** modul — urutannya berbeda antar varian (ZS-040: `STATE RXD TXD GND VCC EN`; varian lain: `KEY VCC GND TXD RXD STATE`) — dan pastikan `+5V` masuk ke `VCC`, `GND` ke `GND`.
  2. Uji dengan menyambung `VCC`/`GND` HC-05 **langsung ke pin `5V`/`GND` Arduino**: jika LED lalu menyala, masalahnya di breadboard (banyak rel daya breadboard **terputus di tengah**) atau kabel jumper.
  3. **iPhone tidak akan pernah menampilkan HC-05** (Bluetooth Classic SPP tidak didukung iOS). Gunakan Mac/Windows/Linux, atau Android dengan aplikasi *Serial Bluetooth Terminal*. Di macOS, port `/dev/cu.HC-05` baru muncul setelah pairing berhasil.
- **LED HC-05 mati setiap kali robot dinyalakan lewat sakelar, tetapi langsung menyala jika HC-05 dicabut lalu dipasang ulang saat robot sudah ON:**
  - **Penyebab:** HC-05 "nyangkut" karena **mendapat daya bocor lewat kabel sinyal**, bukan dari `VCC`. Saat sakelar ON, pin `D1` (TX) Arduino sudah HIGH lewat jalur ke `RXD` sementara `VCC` HC-05 belum naik penuh; arus masuk lewat dioda pelindung pin sinyal dan menghidupkan chip setengah-setengah, sehingga rangkaian *reset*-nya tidak pernah memulai modul. Dicabut-pasang = modul mendapat daya bersih dari nol, jadi menyala normal. Kontak `VCC`/`GND` yang longgar memberi gejala serupa, jadi bedakan dulu:
  - **Uji 1 (kabel longgar):** robot ON dan LED mati → tekan/goyangkan pelan kabel `VCC`/`GND` HC-05 tanpa mencabutnya. LED menyala = kabel dupont longgar (ganti kabelnya).
  - **Uji 2 (daya bocor lewat sinyal):** robot OFF → cabut **hanya** kabel `TXD` dan `RXD` HC-05 (biarkan `VCC`/`GND`) → nyalakan robot beberapa kali. LED **selalu** menyala = penyebabnya daya bocor lewat sinyal. *(Terkonfirmasi pada robot 3S + L298N proyek ini: Uji 1 tidak berpengaruh, Uji 2 berhasil.)*
  - **Cara kerja sehari-hari:** nyalakan sakelar robot **dengan kabel `TXD`/`RXD` HC-05 terlepas**, tunggu LED HC-05 berkedip cepat, **baru** pasang `TXD` → `D0` dan `RXD` ← `D1`, lalu pair/jalankan wizard. Gunakan kabel dupont yang mudah dilepas di kedua jalur ini (jalur `TXD` memang sudah harus dilepas setiap upload).
  - **Perbaikan permanen:** pastikan pembagi tegangan `D1 — 1 kΩ — RXD — 2 kΩ — GND` benar-benar terpasang (tanpa resistor, `5 V` dari `D1` masuk langsung ke `RXD` 3.3 V sehingga arus bocornya besar dan pin `RXD` lama-lama rusak), dan tambahkan resistor seri `1 kΩ` di jalur `TXD` HC-05 → `D0` untuk membatasi arus bocor dari sisi itu.
- **`make check` gagal di `clang++: command not found` atau `make: command not found`:**
  Install *Xcode Command Line Tools* (macOS) atau paket `clang` + `make` (Linux/WSL) seperti pada bagian [Instalasi Prasyarat Software](#cara-instalasi-prasyarat-software).
- **Stage U0.1 MPU6050 gagal (`WHO_AM_I` error) atau Arduino tiba-tiba restart saat motor berjalan:**
  0. Lihat nilai `WHO_AM_I` yang dicetak wizard. `0x00`/`0xFF` = tidak ada jawaban I2C → lanjut ke langkah 1–3. Nilai lain = chip menjawab tetapi tidak dikenali firmware → laporkan nilainya (bukan masalah kabel).
  1. Periksa kabel I2C (`SDA` ke `A4`, `SCL` ke `A5` pada Arduino Uno; `GPIO 21/22` pada ESP32), pastikan pin header GY-521 tersolder rapat, dan pastikan pin `AD0` **tidak** terhubung ke `VCC` (biarkan kosong atau ke `GND` agar alamat tetap `0x68`).
  2. Pastikan daya motor `VCC2` dipisah dari rail 5V logika dan **Star Ground** terpasang benar.
  3. Pastikan kapasitor decoupling ($220\,\mu\text{F}$ pada `VCC2` dan $100\text{ nF}$ pada `VCC1` & motor) sudah terpasang, dan baterai tidak lemah (2S $< 6.8\text{ V}$, 3S $< 10.2\text{ V}$).
- **Robot berputar di tempat terus-menerus atau melenceng jauh saat belok:**
  - Cek orientasi MPU6050 yang tersimpan (menu **[6]** wizard, baris *Tanda Gyro*): harus sesuai arah pemasangan fisik (chip atas = `+1`, bawah = `-1`); ubah lewat menu **[8]** bila salah. Gejala tanda salah: robot berputar terus tanpa berhenti saat U2 / `ORIENTASI`. Jangan menyentuh robot selama `2 detik` pertama setelah tombol `START` ditekan (`STATE_KALIBRASI`).
- **Robot langsung masuk `STATE_GAGAL` (LED kedip cepat, buzzer 2 detik):**
  Periksa 4 kemungkinan penyebab *failsafe*:
  1. Salah satu roda tidak menghasilkan pulsa encoder saat motor berputar $\ge 1\text{ detik}$ (*Motor Stall* — cek sensor LM393 pin `D2`/`D3` dan cakram encoder).
  2. Estimasi posisi melewati batas koridor `|y| > 40 cm` atau `x < -30 cm` (*Boundary Excursion*).
  3. Terjebak rintangan lebih dari 3 kali percobaan mundur (*Entrapment*).
  4. Waktu tempuh melebihi `90 detik` (*Global Timeout*).

---

## 8. Referensi Dokumentasi Teknis

Untuk pendalaman arsitektur, standar kode, dan lembar kerja praktikum, lihat dokumen berikut di repositori ini:

- [Lembar Kerja & Protokol Kalibrasi U1–U4](docs/calibration/protocols-u1-u4.md)
- [Panduan & Skematik Perkabelan Visual (Uno + L298N)](docs/hardware/wiring-schematic.md)
- [Model 3D Rangkaian & Perkabelan (Blender)](tools/README.md#4-model-3d-rangkaian-blender-blender) dan [Sumber & Lisensi Model 3D](assets/3d/SOURCES.md)
- [Spesifikasi Pinout Hardware (Arduino Uno & ESP32)](docs/hardware/pinout.md)
- [Analisis Catu Daya & Anggaran Arus (Power Budget)](docs/hardware/power-budget.md)
- [Dokumentasi Utilitas & Simulator (`tools/README.md`)](tools/README.md)
- [Kamus Istilah Domain (`GLOSSARY.md`)](GLOSSARY.md)
- [Standar Penulisan Kode (`CODING_STANDARDS.md`)](CODING_STANDARDS.md)
- [Catatan Keputusan Arsitektur (`docs/adr/`)](docs/adr/)
