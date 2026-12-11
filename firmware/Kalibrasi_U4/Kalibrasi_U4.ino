// =================================================================
// Kalibrasi U4 Tanpa Kabel USB: akurasi sonar HC-SR04
// Praktikum Robotika (TC253421) - D3 Teknik Komputer Polsri
//
// Robot DIAM; setiap sentuhan D12 membaca jarak sonar satu kali. Letakkan kotak
// tegak lurus di depan sonar pada 10, 20, lalu 40 cm (diukur dari muka sensor
// HC-SR04) dan bandingkan dengan hasil log (README: U4, bagian G).
//
// Cara pakai:
//   1. Sekali setelah git pull / mengubah firmware: jalankan `make kalibrasi`
//      dari folder proyek (menyalin modul firmware utama ke folder sketch ini).
//   2. Upload sketch ini lewat USB (lepas TXD HC-05 dari D0), lalu cabut USB.
//   3. Sakelar ON -> bip 2x, LED berkedip cepat = siap.
//   4. Letakkan kotak pada 10 cm, sentuhkan jumper D12 ke GND, lepas, jauhkan
//      tangan dari depan sonar. Jeda 1 detik, LED menyala 2 detik, sonar dibaca,
//      bip panjang = selesai. Ulangi untuk 20 cm dan 40 cm.
//   5. Baca hasil: colok USB, buka Serial Monitor 9600 baud (log tercetak
//      otomatis) atau kirim !SOLO:READ. Hapus log: !SOLO:CLEAR.
//   6. Selesai kalibrasi: upload kembali firmware RobotNavigasiOtonom.
// =================================================================

#if __has_include("KalibrasiMandiri.h")
  #include "KalibrasiMandiri.h"
#else
  #error "File pendukung belum disalin ke folder sketch ini. Jalankan 'make kalibrasi' dari folder proyek, lalu buka ulang sketch."
#endif

void setup() {
    KalibrasiMandiri::begin("U4", "!STEP:U4");
}

void loop() {
    KalibrasiMandiri::loop();
}
