# Diagnosa HP: Status Pengembangan (31 Desember 2026)

## Sudah dibuat di kode

**Aplikasi**
- Perbaikan build: class gauge yang hilang (`_ArcGaugePainter`)
- Gauge berangka (Volt 0–20, Ampere 0–3)
- Tab GAUGE / WAVEFORM (langsung 15 detik, atau rekaman diagnosa penuh dengan sumbu detik dan penanda POWER)
- Tampilan portrait dan landscape dengan isi yang sama
- Tombol KONEK, TUTORIAL, SMART AI, CEK STATUS, PWR ON/OFF, STOP/RESET
- LIMIT: 500, 1500, 2000, 3000 mA (ketuk tulisan LIMIT)
- Suara Bahasa Indonesia: ON/OFF, pilih suara, kecepatan, nada, tes tanpa ESP32
- Peringatan suara saat arus berlebih
- DIAGNOSA: cek short, lalu rekam 90 detik dan baca pola arus
- Saran pengecekan untuk tiap hasil diagnosa (suara dan terminal)

**Firmware** (`firmware/DiagnosaHP_V2.ino`)
- Status diperbarui tiap 200 ms (perlu flash ulang ESP32)
- Arus dicek tiap 5 ms; putus jika di atas limit 50 ms, atau 3,1 A selama 10 ms
- Output OFF otomatis: BLE putus, menyala 10 menit, atau sensor gagal dibaca
- PWR ON ditolak jika sensor tidak terdeteksi

**Tambahan (belum dites, perlu flash firmware baru)**
- Data arus 50 sampel/detik, dikirim per 10 sampel
- UART+PWR: ringkasan log boot digabung dengan diagnosa arus
- LAINNYA: simpan HP normal, pilih pembanding, bagikan laporan (grafik + teks)

## Status uji
- Build awal dengan gauge sudah berjalan di HP (dari screenshot)
- Perubahan setelahnya (layar baru, waveform, suara, DIAGNOSA) **belum di-build atau dites**
- Pembacaan sensor, pemutus arus, dan ambang diagnosa **belum diuji pada HP**

## Belum ada
- Analisa arus cas USB (CEK CAS USB)
- Hitungan mAh
- SMART AI otomatis (sekarang hanya menyalin prompt log UART)
- Pilihan LIMIT tersimpan di aplikasi

## Batasan dan keamanan
- Hasil DIAGNOSA hanya **indikasi**, bukan vonis komponen
- Tegangan jalur VBAT: 3,8–4,2 V, jangan 5 V
- Pengaman software belum teruji dan bukan pengganti pembatas arus di PSU
- 3 A hanya setelah cek short bersih
- Output tetap menyala setelah rekaman: tekan STOP
- INA219 + shunt 0,1 ohm: maksimal sekitar 3,2 A. INA226 + 0,1 ohm: sekitar 0,8 A

## Langkah berikutnya
1. Build APK, perbaiki jika gagal
2. Flash firmware
3. Cocokkan angka volt dan ampere dengan multimeter
4. Uji pemutus arus dengan beban uji
5. Uji DIAGNOSA pada HP normal, lalu HP rusak; sesuaikan ambang
