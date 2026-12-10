// =================================================================
// Kalibrasi U1 Tanpa Kabel USB: maju lurus 100 cm
// Praktikum Robotika (TC253421) - D3 Teknik Komputer Polsri
//
// Robot maju 100 cm menurut encoder. Ukur jarak nyata dari selotip awal ke
// as roda, lalu hitung diameter & trim (README: U1, bagian D).
//
// Cara pakai:
//   1. Sekali setelah git pull / mengubah firmware: jalankan `make kalibrasi`
//      dari folder proyek (menyalin modul firmware utama ke folder sketch ini).
//   2. Upload sketch ini lewat USB (lepas TXD HC-05 dari D0), lalu cabut USB.
//   3. Sakelar ON -> bip 2x, LED berkedip cepat = siap.
//   4. Sentuhkan jumper D12 ke GND, lepas, jauhkan tangan. Jeda 1 detik, LED
//      menyala 2 detik (JANGAN sentuh robot), robot bergerak, bip panjang =
//      selesai. Sentuh D12 lagi untuk mengulang.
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
    KalibrasiMandiri::begin("U1", "!STEP:U1");
}

void loop() {
    KalibrasiMandiri::loop();
}
