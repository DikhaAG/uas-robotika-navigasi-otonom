// =================================================================
// Kalibrasi U2 Tanpa Kabel USB: putar di tempat 90 derajat ke kiri
// Praktikum Robotika (TC253421) - D3 Teknik Komputer Polsri
//
// Robot berputar di tempat 90 derajat ke KIRI. Ukur sudut nyata terhadap
// garis siku-siku B (README: U2, bagian E).
//
// Cara pakai:
//   1. Sekali setelah git pull / mengubah firmware: jalankan `make kalibrasi`
//      dari folder proyek (menyalin modul firmware utama ke folder sketch ini).
//   2. Upload sketch ini lewat USB (lepas TXD HC-05 dari D0), lalu cabut USB.
//   3. Sakelar ON -> bip 2x, LED berkedip cepat = siap.
//   4. Sentuhkan jumper D12 ke GND, lepas, jauhkan tangan. Jeda 1 detik, LED
//      menyala 2 detik (bias gyro: JANGAN sentuh robot), robot berputar, bip
//      panjang = selesai. Sentuh D12 lagi untuk mengulang.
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
    KalibrasiMandiri::begin("U2", "!STEP:U2:90");
}

void loop() {
    KalibrasiMandiri::loop();
}
