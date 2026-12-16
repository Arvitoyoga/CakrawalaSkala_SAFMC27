# AGENTS.md — SAFMC 2027 Man-Machine (Tim CAKSA)

## 0. Aturan kerja untuk agent (baca dulu)

1. **Jangan mengarang.** Pin GPIO, nilai timing, tipe OLED, urutan jalur, dan perilaku yang tidak tertulis di dokumen ini
   harus ditulis sebagai `// TODO(confirm): ...` dan ditanyakan ke pemilik proyek. Jangan diisi tebakan secara diam-diam.
2. Tanda yang dipakai di dokumen ini:
   - **[FIX]** = sudah diputuskan tim, ikuti persis.
   - **[ACUAN BOOKLET]** = berasal dari challenge booklet resmi (lihat bagian 1).
   - **[USULAN]** = saran awal agent/penulis dokumen, boleh diubah setelah dikonfirmasi.
   - **[TBD]** = belum diputuskan. Jangan diimplementasi sebagai perilaku final; tulis `TODO(confirm)` dan tanyakan ke pemilik proyek.
   - **[SAAT KODING]** = nilai/pilihan yang memang ditentukan saat pengkodean atau lewat uji coba (trial and error). Agent boleh mengusulkan nilai awal,
     wajib berupa parameter/konstanta bernama, dan mencantumkannya di ringkasan pekerjaan.
3. Untuk PCB final, acuan GPIO adalah Excel `PRS_Pin_Mapping` (sheet per node). Untuk sementara, gunakan pin firmware lama sesuai tabel di bawah.
4. Default aman: semua output (motor, servo, laser, buzzer) **OFF/netral saat boot** dan saat link hilang.
5. Satu hal per library: setiap library di bagian 8 dibuat sebagai komponen ESP-IDF terpisah yang bisa dipakai ulang oleh semua node.

### Acuan GPIO sementara

Ketiga proyek lama di direktori induk memakai target `esp32c3`. Untuk uji sementara, Drone memakai ESP32-C3 sesuai konfirmasi tim. Nomor di tabel adalah GPIO pada PCB lama, dilihat dari sisi ESP32-C3.

| Node dan sumber | Fungsi | GPIO pada PCB lama |
|---|---|---|
| Control · `../SAFMC27_MainControl/main/main.c` | Pedal kiri / kanan (aktif LOW), PPM keluar | 20 / 21, PPM 2. Konsol lama memakai USB Serial/JTAG. |
| Control · sumber yang sama | OLED SDA / SCL, buzzer (aktif HIGH) | 0 / 1, buzzer 8 |
| PRS · `../SAFMC27_PRS_BeanBag/main/main.c` | Enable motor bersama, servo dock Pantry | Enable 1, servo 20 |
| PRS · sumber yang sama | Limit switch dock / tombol manual | 21 / 9 (terpisah pada PCB lama) |
| Drone · `../SAFMC27_Drone/main/main.c` (diagnostik MSP) | UART1 RX / TX | 5 / 6 |
| Drone · `SAFMC27_Drone`, revisi `b573aa1`, `main/main.c` | Servo slot 1 sampai 6 | 0, 21, 20, 10, 3, 1 sesuai urutan slot |

- PRS — `// TODO(confirm):` tentukan RX ELRS, ADC baterai, GPIO motor langsung dan pin bersama limit switch/tombol boot pada PCB baru (§3.5). PRS lama memakai LoRa dan memilih motor dengan bit shift register.
- Drone — `// TODO(confirm):` tentukan GPIO laser dan pemetaan MSP/servo pada ESP32 DevKit V1 (§3.6). GPIO6 pada ESP32 klasik digunakan untuk flash. Pemetaan C3 di atas hanya berlaku untuk board lama.

---

## 1. Konteks misi (ringkasan dari booklet)

Sumber: *SAFMC 2027 Category Man-Machine Challenge Booklet* (versi 2.0, Nov 2026), terutama §3.1–3.3 dan §6.
Layout playfield di booklet "dapat berubah tanpa pemberitahuan" — cek booklet/Q&A terbaru sebelum mengunci desain mekanik.

**Skenario:** menyiapkan hidangan di dapur. Bahan diambil dari pantry, dibawa ke stasiun masak, lalu disusun di serving counter. **[ACUAN BOOKLET]**

| Bahan / hasil | Diambil dari | Di-drop ke |
|---|---|---|
| Beanbag hijau (gula) | Pantry | Ice cream maker |
| Foam ball (ice cream) | Ice cream maker | Serving counter |
| Beanbag merah (tepung) | Pantry | Oven |
| Cube beanbag (brownie) | Oven | Serving counter |

Aturan yang berpengaruh langsung ke firmware **[ACUAN BOOKLET]**:

- Jumlah payload: 6 beanbag hijau, 6 beanbag merah, 6 foam ball, 6 cube beanbag.
- Setiap beanbag hijau yang berhasil didepositkan mengizinkan mengambil 1 foam ball. Jika foam ball yang diambil melebihi
  beanbag hijau yang didepositkan, kelebihannya harus di-drop sebelum meninggalkan area ice cream maker. Aturan sama untuk merah → cube di oven.
- Posisi awal payload:
  - **Pantry:** 12 beanbag tersebar rata di keliling lingkaran diameter 1,5 m, **selang-seling hijau dan merah**, di atas tanda silang.
  - **Ice cream maker:** 6 foam ball tersebar rata di keliling lingkaran diameter 1,5 m.
  - **Oven:** 6 cube beanbag dalam susunan **3×2** di atas tanda silang (bukan melingkar).
- Maksimum 6 *trip* keluar dari pantry per percobaan. Waktu misi 15 menit.
- Pilot tidak punya line of sight ke drone dan tim tidak boleh melewati garis merah; pilot hanya mengandalkan kamera drone
  untuk posisi di ice cream maker dan oven. (Inilah alasan adanya cmd *switch cam*.)
- Payload harus dilepas saat drone **di udara** dan **satu per satu**. Drop saat sudah mendarat tidak dihitung.
- Drone ≤ 2,5 kg (termasuk payload maksimum), ukuran < 1 m ke segala arah, tidak boleh sepenuhnya otonom. Maksimum 3 drone identik, hanya 1 yang terbang pada satu waktu.
- *Ground support equipment* (tempat PRS masuk kategori ini) harus selalu menempel tanah dan berada di dalam pickup zone.
  *Payload carrier* maksimum 20 cm per sisi dan 250 g (tanpa payload). Payload tidak boleh dipreload ke drone.
- Pickup tanpa campur tangan manusia selain lewat perangkat remote. Payload tidak boleh diseret di tanah di luar zona pickup.
- Radio transmitter wajib punya **kill switch** yang mematikan semua motor. Saat link hilang, motor harus **berhenti seketika**
  (tidak hover, tidak RTH). Hanya VTX digital yang diizinkan.

> Catatan: gambar posisi tanda silang di booklet tidak ikut terbaca sebagai teks. Agent **tidak boleh menebak** orientasi absolut
> jalur/payload; minta gambar atau koordinat jika dibutuhkan.

---

## 2. Arsitektur sistem

```
 [Pedal Kiri]──┐
               ├──► [1 CONTROL] ──PPM──► RC TX RadioMaster TX15 Max ))) satu link ELRS )))
 [Pedal Kanan]─┘    (OLED + buzzer)                                       │
                                                                          ├─► RX ELRS ─► [2 PRS Pantry]
                                                                          ├─► RX ELRS ─► [3 PRS Oven]
                                                                          ├─► RX ELRS ─► [4 PRS Ice Maker]
                                                                          └─► RX ELRS ─► Flight Controller ──MSP──► [5 DRONE (ESP32)]
```

Prinsip penting:

- **Komunikasi satu arah.** Control → TX → semua penerima. PRS dan drone **tidak bisa mengirim balik** data ke siapa pun lewat RF. **[FIX]**
- Keempat penerima (3 PRS + drone) menerima **channel yang sama**. Masing-masing memutuskan sendiri apakah cmd berlaku bagi dirinya
  berdasarkan kondisi lokal (limit switch atau status arming). Lihat bagian 7.
- Drone tidak punya RX ELRS yang langsung ke ESP32-nya. RX ELRS drone terhubung ke flight controller (FC), dan ESP32 drone membaca channel dari FC lewat **MSP**. **[FIX]**

---

## 3. Spesifikasi tiap bagian

### 3.1 Control (node 1)  **[FIX]**

Alat untuk mengubah kombinasi ketukan 2 pedal switch menjadi command yang sudah ditetapkan, lalu mengirimkannya sebagai
nilai channel (rentang 1000–2000 µs) dalam bentuk **PPM** ke RC TX **RadioMaster TX15 Max**.

- Input: pedal switch kiri dan kanan.
- Output: sinyal PPM ke TX; OLED untuk monitoring data; buzzer sebagai indikator bahwa cmd dari pedal sudah diterima.
- Channel yang dikeluarkan Control lewat PPM hanya **ch7 dan ch10–ch14**. Ch1–ch6, ch8, dan ch9 berasal langsung dari RC TX (stick dan saklar fisik) **[FIX]**.
- Isi tampilan OLED, pola bunyi buzzer per cmd, tipe/driver OLED, MCU, dan polaritas pedal: **[SAAT KODING]**.
- Library yang dipakai: `pedal_reader`, `ppm_out` (bagian 8).

### 3.2 PRS Pantry (node 2)  **[FIX]**

Alat bantu menaikkan payload ke drone.

- Ada **12 jalur**. Tiap jalur berisi **satu payload**, karena payload di pantry memang diletakkan melingkar selang-seling
  (hijau/merah) **[ACUAN BOOKLET §3.3.4]**. Jalur tersebar rata melingkar → jarak antar jalur = 360° / 12 = **30°**.
- Setiap payload dibawa oleh **kereta mini** yang **ditarik motor lewat tali** menuju landing dock drone.
- Drone hanya bisa membawa **6** payload. Karena itu landing dock **diputar oleh servo** untuk memilih antara
  **6 jalur beanbag hijau** atau **6 jalur beanbag merah**. Jadi dock Pantry punya **2 posisi** (set merah dan set hijau) karena ada 12 jalur untuk 6 slot **[FIX]**.
- Slot pembawa di drone juga **6, melingkar rata** → jarak antar slot = 360° / 6 = **60°**.
  **Slot 1 berada di 0° (tepat di depan drone)** dan slot berikutnya tiap 60°. Ini desain tim, bukan ketentuan booklet **[FIX]**.
  Penomoran slot dan jalur **searah jarum jam** (dilihat dari atas) **[FIX]**.
  Pada set warna yang sedang dipilih, jalur ke-k dari set itu bertemu slot ke-k drone.
- Konsekuensi geometri (turunan dari angka di atas, bukan pernyataan booklet): karena warna selang-seling, jalur sewarna berjarak 60°
  = sama dengan jarak antar slot drone. Berpindah antara set hijau ↔ merah berarti memutar dock sebesar satu pitch jalur (30°).
  Sudut putar servo dikalibrasi **manual**: simpan sebagai konstanta bernama (mis. `DOCK_ANGLE_RED`, `DOCK_ANGLE_GREEN`) **[SAAT KODING]**; jangan menebak sudutnya.
- Jalur nomor 1 berada di **depan** dan berwarna **merah** **[FIX]**. Dengan penomoran searah jarum jam dan warna selang-seling, jalur ganjil (1, 3, …, 11) **hijau**
  dan jalur genap (2, 4, …, 12) **merah** (turunan dari penomoran). Saat dock memilih satu set, keenam slot drone mengarah ke 6 jalur hijau semua atau 6 jalur merah semua.
- Landing dock punya **limit switch** yang menandakan drone sedang mendarat di dock tersebut.

### 3.3 PRS Oven (node 3)  **[FIX]**

Sama seperti PRS Pantry, bedanya:

- Hanya **6 jalur** (membawa cube beanbag).
- **Tanpa servo pemutar dock**: landing dock **tetap** (tidak diputar), karena 6 jalur sudah pas dengan 6 slot drone **[FIX]**.
- Geometri **[FIX]**: posisi awal cube di oven mengikuti booklet (**3×2**, bukan melingkar). Saat kereta mini berjalan ke tengah,
  jalur-jalurnya membentuk **lingkaran** menuju slot pembawa drone yang juga melingkar (60°). Firmware tidak bergantung pada bentuk awal ini;
  pastikan posisi awal tiap cube tetap sesuai tanda silang di booklet.
- Oven dan Ice Maker masing-masing 6 payload yang sejajar dengan 6 slot drone, sedangkan Pantry punya 12 payload selang-seling yang dipilih lewat putaran dock.

### 3.4 PRS Ice Maker (node 4)  **[FIX]**

**Sama persis dengan PRS Oven**: 6 jalur, tanpa servo, membawa foam ball. Booklet menetapkan 6 foam ball tersebar rata di lingkaran 1,5 m
**[ACUAN BOOKLET]** → jarak antar jalur 60°, sama dengan slot drone.

### 3.5 Hardware PRS (berlaku untuk ketiga PRS)

Ketiga PRS memakai **desain PCB yang sama (versi Pantry)** agar hemat waktu desain dan mudah diganti jika ada yang rusak.
Oven dan Ice Maker hanya memakai 6 dari 12 output motor dan tidak memakai servo. **[FIX]**

- ESP32 dengan jumlah pin banyak; **12 motor langsung ke 3× L293D** (tanpa shift register), satu arah, semua pin *enable* digabung menjadi satu kontrol.
- Penerima **ELRS** (satu arah).
- 1 limit switch (landing dock) dan 1 button; keduanya memakai pin yang sama dengan boot button board. Perhatikan pin strapping ESP32:
  jangan sampai ditahan LOW/HIGH yang salah saat reset.
- 1 servo (dipakai hanya pada Pantry).
- 1 pin ADC untuk pemantauan baterai 2S.
- Motor bergerak satu arah. Mengembalikan kereta ke posisi awal dilakukan **manual oleh manusia**.
- Firmware memakai **timeout** untuk mematikan motor. Motor yang dipilih untuk satu cmd pick dijalankan **bersamaan** **[FIX]**.
- Firmware **[USULAN]**: satu basis kode, dengan konfigurasi per node (`NODE_PANTRY`, `NODE_OVEN`, `NODE_ICE_MAKER`) yang menentukan
  jumlah jalur (12 atau 6), ada/tidaknya servo, dan jenis payload.

### 3.6 Drone (node 5)  **[FIX]**

- **Tidak** memiliki RX ELRS sendiri untuk ESP32. Data channel diambil dari FC lewat **MSP** (semua channel + altitude).
  Status arming berasal dari saklar arm di RC (ch5) yang dibaca ESP32 lewat MSP. Firmware FC: **INAV**, kemungkinan diganti **Betaflight** **[FIX]**.
- Aktuator: **6 servo** dan **1 laser** yang dikontrol **GPIO**.
- Ada **3 drone** total (identik). Mekanisme drone hanya aktif jika nilai **ch8** cocok dengan ID drone tersebut **[FIX]**:
  2000 = drone 1, 1500 = drone 2, 1000 = drone 3.
- Board: ESP32 DevKit V1. **LoRa dan hall effect sensor sudah dihapus** **[FIX]**; tidak ada input sensor slot.
- Fase berdasarkan status arming: **armed = di udara** (fase drop), **disarm = di dock** (fase pick) **[FIX]**.
- **Drone tidak mengetahui slot mana yang terisi** (untuk sementara) **[FIX]**. Drop dilakukan **sekuensial**: slot 1 → slot 2 → … → slot 6, lalu **kembali ke slot 1 (loop)**.
  Drone menyimpan penunjuk "slot berikutnya".
- Drone selalu membawa **satu jenis payload** per trip. Maka cmd 1 dan cmd 2 saat armed menjalankan aksi yang sama di drone: jatuhkan slot berikutnya
  (bahan mentah maupun bahan jadi) **[FIX]**.
- Cmd 7/8 saat armed: **lewati n slot kosong** pada urutan drop (n dari ch13) **[FIX]**.
- Tiap servo drone punya tiga posisi **[FIX]**: **CLOSE**, **OPEN**, dan **DROP**. Posisinya **sama untuk semua jenis payload** (beanbag hijau/merah, foam ball, foam cube) **[FIX]**.
  Semua posisi dikalibrasi manual (konstanta bernama, **[SAAT KODING]**).
- Saat disarm dan menerima cmd pick (cmd 1, 2, 3, 4, 7, 8), servo bergerak ke **OPEN**; keenam servo bergerak bersama **[USULAN]**.
- Saat armed servo berada di **CLOSE** untuk menahan payload; drop menggerakkan servo slot target ke **DROP** lalu kembali ke CLOSE **[USULAN]**. Lama di DROP: **[SAAT KODING]**.
- Laser **[FIX]**: menyala saat drone **armed** dan **berkedip pada altitude tertentu** (altitude dari MSP).
  Nilai altitude (satu titik atau rentang) dan laju kedip: **[SAAT KODING]**.

---

## 4. Jalur data

| Segmen | Media | Catatan |
|---|---|---|
| Pedal → Control | GPIO | Dibaca oleh `pedal_reader` |
| Control → TX | PPM | Dibuat oleh `ppm_out`; nilai 1000–2000 µs per channel |
| TX → penerima | ELRS (satu arah) | Pemetaan channel PPM ke channel TX diatur di sisi radio (mixer/trainer). Itu konfigurasi radio, bukan firmware |
| RX ELRS → PRS ESP32 | UART | Dibaca oleh `elrs_rx`. **[USULAN]** protokol CRSF (default output RX ELRS); konfirmasi |
| RX ELRS → FC | UART | Di luar lingkup firmware ESP32 |
| FC → Drone ESP32 | MSP (UART) | Dibaca oleh `msp_reader` |

Catatan integrasi yang harus diverifikasi saat pengujian (jangan diasumsikan benar):

- **Resolusi channel ELRS** untuk channel AUX bergantung pada *Switch Mode* pada TX. Ch8 dan ch10–ch12 memakai 3 level (1000/1500/2000), ch7 dan ch14 memakai 2 level,
  dan ch13 butuh **6 level**. Link ELRS membawa 14 channel; pastikan Switch Mode yang dipilih membawa semuanya dan setiap nilai benar-benar sampai
  ke penerima dengan nilai yang bisa dibedakan. Trainer PPM hanya membawa channel milik Control (ch1–ch6, ch8, dan ch9 langsung dari RC).
- **Race antar channel:** channel AUX tidak selalu tiba bersamaan dalam satu paket. Karena ch12 (cmd 7/8) dan ch13 (jumlah) saling terkait,
  **[FIX]** Control menetapkan ch13 lebih dulu, menahannya stabil, baru mengubah ch12; penerima me-*latch* ch13 beberapa saat setelah tepi ch12.
- **Beberapa RX pada satu TX:** semua RX (3 PRS + RX drone) harus di-bind ke TX yang sama. Matikan telemetri agar RX tidak saling bertabrakan. Verifikasi di lapangan.

---

## 5. Alokasi channel RC  **[FIX]**

Semua nilai dalam µs, rentang 1000–2000.

| Ch | Fungsi | Sumber | Nilai |
|---|---|---|---|
| 1–4 | Stick control | RC TX | Analog |
| 5 | Arm | RC TX (saklar) | — |
| 6 | Flight mode | RC TX | — |
| 7 | Switch cam | Control (cmd 5; TR1) | 1000 / 1500 |
| 8 | Switch drone | RC TX (SC) | 2000 / 1500 / 1000 → drone 1 / 2 / 3 |
| 9 | Failsafe | RC TX | — |
| 10 | Cmd 1 dan 2 | Control | default 1500; cmd 1 = 1000; cmd 2 = 2000 |
| 11 | Cmd 3 dan 4 | Control | default 1500; cmd 3 = 1000; cmd 4 = 2000 |
| 12 | Cmd 7 dan 8 | Control | default 1500; cmd 7 = 1000; cmd 8 = 2000 |
| 13 | Jumlah untuk cmd 7 dan 8 | Control | rentang 1000–2000 **dibagi 6** untuk jumlah 1–6 |
| 14 | Cmd 6 (reset PRS dan drone) | Control | default **1000**; pulsa reset = **1500** |

Ch1–ch6, ch8, dan ch9 berasal dari RC TX; ch7 dan ch10–ch14 dikeluarkan Control lewat PPM **[FIX]**.
Nilai awal ch7 saat Control menyala: 1000 **[USULAN]**.

### 5.1 Mapping trainer TX15 — revisi V1.3

- Urutan enam channel logis PPM tetap sama: TR1 → ch7, TR2 → ch10, TR3 → ch11, TR4 → ch12, TR5 → ch13, TR6 → ch14.
- Ch7 menggunakan TR1 untuk toggle kamera; ch8 menggunakan SC untuk pemilihan drone. Hapus mix lama yang bertentangan.
- **[USULAN]** Pertahankan posisi fisik SC yang sebelumnya memilih drone 1 (-100%) dengan weight -100%, offset 0, multiplex Replace pada ch8. Dengan demikian posisi SC -100% menghasilkan ch8 = 2000; posisi tengah menghasilkan 1500; posisi +100% menghasilkan 1000. Verifikasi di Channel Monitor dan penerima sebelum mengaktifkan aktuator.
- Ch9 tetap menggunakan SD. Revisi ini tidak mengubah fungsi channel lain, jumlah channel PPM, atau timing command.
- **[FIX]** Pemilihan drone oleh ch8 adalah seleksi mekanisme di firmware, bukan binding RF atau jaminan bahwa hanya satu FC dapat di-arm. Verifikasi interlock arming FC secara terpisah; ch7 tidak digunakan sebagai ID drone.
- **Catatan revisi:** ch8 = 2000 untuk drone 1 sesuai keputusan terbaru; nilai 1500 untuk drone 2 dan 1000 untuk drone 3 mengikuti asumsi urutan terbalik V1.3 dan perlu dikonfirmasi tim.


**Pengkodean ch13 [FIX]:** nilai `1000 + (n − 1) × 200` → n=1…6 menjadi 1000, 1200, 1400, 1600, 1800, 2000.
Dekode: `n = round((v − 1000) / 200) + 1`, dibatasi 1..6 (toleransi ±100 µs). Nilai idle 1500 tidak termasuk level valid, sehingga aman dipakai sebagai "tidak ada jumlah".

**Deteksi cmd di sisi penerima [USULAN]:** *edge-triggered*.
- Ch10–ch12 (idle 1500): cmd terjadi saat channel pindah dari sekitar 1500 ke sekitar 1000 atau 2000 (toleransi ±100 µs).
- Ch14 (idle 1000): cmd 6 terjadi saat channel naik dari sekitar 1000 ke sekitar 1500.
- Cmd baru bisa dipicu lagi setelah channel kembali ke nilai idle-nya.
- Lama Control menahan pulsa cmd sebelum kembali ke idle (`CMD_PULSE_MS`, cukup panjang agar pasti diterima lewat ELRS) dan lama ch13 ditahan stabil sebelum ch12 berubah: **[SAAT KODING]**.

---

## 6. Daftar CMD dan kombinasi ketukan  **[FIX]**

| No | Kombinasi pedal | Arti (tergantung posisi, lihat bagian 7) | Channel / nilai |
|---|---|---|---|
| 1 | Kiri 1× | pick 1 beanbag hijau / pick 1 foam ball / drop 1 beanbag hijau / drop 1 foam ball | ch10 = 1000 |
| 2 | Kanan 1× | pick 1 beanbag merah / pick 1 foam cube / drop 1 beanbag merah / drop 1 foam cube | ch10 = 2000 |
| 3 | Kiri 2× | pick 6 beanbag hijau / pick 6 foam ball | ch11 = 1000 |
| 4 | Kanan 2× | pick 6 beanbag merah / pick 6 foam cube | ch11 = 2000 |
| 5 | Klik keduanya 1× | switch cam | ch7 (1000 / 1500) |
| 6 | Klik keduanya 2× | reset PRS dan drone | **ch14** = 1500 (default 1000) |
| 7 | Tahan kiri + klik kanan 1×–6× | pick beanbag hijau / foam ball sejumlah klik kanan | ch12 = 1000, ch13 = jumlah |
| 8 | Tahan kanan + klik kiri 1×–6× | pick beanbag merah / foam cube sejumlah klik kiri | ch12 = 2000, ch13 = jumlah |

Pengelompokan: **kiri = hijau + foam ball**, **kanan = merah + foam cube**.

Catatan:
- Cmd 5: ch7 hanya punya dua nilai (1000, 1500). Apakah tiap cmd 5 menggeser (toggle) nilainya: **[USULAN]** ya, toggle.
- Hold harus dibedakan dari tap biasa. Cmd 7/8 dikenali dari satu pedal yang **ditahan** sambil pedal lain diklik 1–6 kali.
- Cmd 1 dan 2 juga mencakup **drop beanbag** (hijau di ice maker, merah di oven) selain drop foam ball/cube **[FIX]**.
  *Drop all* dari CMD List lama tidak ada di daftar saat ini.
- Cmd 7/8 saat drone armed (di udara): **lewati n slot kosong** pada urutan drop, n dari ch13 **[FIX]**. Saat disarm: pick seperti biasa.

---

## 7. Logika konteks: siapa mengeksekusi apa

Semua PRS dan drone menerima cmd yang **sama**. Syarat eksekusi ditentukan kondisi lokal:

- **PRS:** limit switch landing dock-nya **tertekan** (drone sedang mendarat di dock itu).
- **Drone:** nilai ch8 cocok dengan ID drone-nya; fase ditentukan status arming dari MSP: **armed** = di udara (drop), **disarm** = di dock (servo menyesuaikan jalur).

| Cmd | PRS Pantry (dock terisi) | PRS Ice Maker (dock terisi) | PRS Oven (dock terisi) | Drone armed (udara) | Drone disarm (dock) |
|---|---|---|---|---|---|
| 1 Kiri 1× | putar dock ke set hijau, kirim 1 beanbag hijau | kirim 1 foam ball | abaikan | drop slot berikutnya | servo ke OPEN |
| 2 Kanan 1× | putar dock ke set merah, kirim 1 beanbag merah | abaikan | kirim 1 foam cube | drop slot berikutnya | servo ke OPEN |
| 3 Kiri 2× | set hijau, kirim 6 beanbag hijau | kirim 6 foam ball | abaikan | abaikan | servo ke OPEN |
| 4 Kanan 2× | set merah, kirim 6 beanbag merah | abaikan | kirim 6 foam cube | abaikan | servo ke OPEN |
| 7 Tahan kiri + n klik | set hijau, kirim n beanbag hijau | kirim n foam ball | abaikan | lewati n slot | servo ke OPEN |
| 8 Tahan kanan + n klik | set merah, kirim n beanbag merah | abaikan | kirim n foam cube | lewati n slot | servo ke OPEN |
| 5 Switch cam | ch7 dikonsumsi di luar firmware ini | idem | idem | idem | idem |
| 6 Reset (ch14) | reset semua variabel runtime | idem | idem | reset semua variabel (penunjuk drop → slot 1) | idem |

Aturan tambahan:
- Setiap node hanya memakai kondisi lokalnya; tidak ada pengecekan silang antara limit switch PRS dan status arming drone.
- Karena komunikasi satu arah, **PRS tidak tahu status arming** dan **drone tidak tahu status limit switch PRS**. Jangan menulis kode yang mengasumsikan sebaliknya.
- Cmd 1 dan 2 saat armed menjalankan aksi yang sama di drone (jatuhkan slot berikutnya). Pembeda kiri/kanan hanya bermakna bagi PRS dan servo drone saat disarm **[FIX]**.
- **Cmd 6 (reset) [FIX]:** mengembalikan **semua variabel runtime** ke kondisi awal (penunjuk drop drone ke slot 1, pelacakan jalur dan slot PRS, motor berhenti, dan seterusnya),
  **kecuali** pilihan drone aktif (ch8, saklar fisik SC di RC). Dieksekusi tanpa menunggu limit switch/arming **[USULAN]**. Ch7 (cam) tidak ikut di-reset **[FIX]**.
  Reset **hanya** lewat cmd 6 dari Control dan berlaku untuk semua PRS dan drone; tidak ada reset lokal di PRS **[FIX]**.
  Opsi reset per PRS mungkin ditambahkan nanti: **jangan diimplementasi sekarang**.
- Jika tidak ada frame ELRS valid lebih lama dari batas tertentu, PRS mematikan semua motor. Batas waktu (`LINK_TIMEOUT_MS`) dan timeout motor: **[SAAT KODING]**.
- Motor yang dipilih untuk satu cmd pick berjalan **bersamaan** **[FIX]**.

### 7.1 Pemilihan jalur dan slot di PRS (berurutan)

Pemilihan jalur **tidak mempertimbangkan CoG** **[FIX]**. Alasannya: saat drop, drone harus tahu slot mana yang berisi, sedangkan drone hanya menjatuhkan slot
secara sekuensial. Karena itu pengisian slot oleh PRS juga **berurutan**.

Aturan dasar **[FIX]**: setiap jalur **selalu bertemu slot yang sama** (jalur ke-k ↔ slot ke-k). Jika sebuah jalur sudah kosong, slot itu **tidak bisa diisi lagi**
dari PRS tersebut sampai PRS diisi ulang. Ketersediaan slot sepenuhnya ditentukan oleh `lane_used[]`.

Algoritma **[USULAN]**:
1. Pada set aktif, jalur ke-k bertemu slot ke-k (Pantry: set hijau atau merah sesuai cmd; Ice Maker dan Oven: satu set 6 jalur).
2. Tiap PRS menyimpan `lane_used[]` (payload di jalur itu sudah dikirim). Pantry menyimpannya terpisah per set warna.
3. "Pick n": pilih n jalur yang masih tersedia dengan **nomor terkecil** (urutan slot 1 → 6, searah penomoran). Motor yang terpilih berjalan bersamaan.
4. Jika jalur tersedia kurang dari n, kirim sebanyak yang tersedia.
5. **`lane_used[]` tidak direset otomatis** **[FIX]**. Payload di PRS tidak selalu diisi ulang, jadi pemilihan **melanjutkan** dari kondisi sebelumnya.
   `lane_used[]` hanya direset oleh **cmd 6 dari Control** (berlaku untuk semua PRS) ketika payload diisi ulang secara manual; tidak ada reset lokal di PRS **[FIX]**.

Keselarasan dengan drone: pick dan drop sama-sama berurutan dan sama-sama melanjutkan. Contoh di Pantry: pick 3 hijau mengisi slot 1, 2, 3; drone men-drop slot 1, 2, 3
(penunjuk drone kini di slot 4); pick 3 hijau berikutnya mengisi slot 4, 5, 6, selaras dengan penunjuk drone. Bila tidak selaras (mis. berganti set warna di Pantry
atau ada jalur yang sudah kosong), pilot menggeser penunjuk drone dengan cmd 7/8 (lewati n slot) saat drop.
---

## 8. Library yang harus dibuat

Semua dibuat sebagai komponen ESP-IDF (target v6.0.2) di folder `components/`. Nama dan signature di bawah adalah **[USULAN]**; yang **[FIX]** adalah tujuannya.

Proyek sudah memiliki komponen `easy_gpio` (gaya Arduino: `pinMode`, `digitalWrite`, `digitalRead`, interrupt, analog/PWM)
dan library tombol (deteksi jumlah ketuk dan lama tekan). **Perluas dan gunakan ulang**, jangan menduplikasi.

### 8.1 `msp_reader` — baca MSP  **[FIX]**
Tujuan: membaca **seluruh channel** dan **altitude** dari FC lewat MSP.
```c
esp_err_t msp_init(const msp_config_t *cfg);          // UART, baud, pin
esp_err_t msp_update(void);                           // kirim request + parse respons (non-blocking)
uint16_t  msp_get_channel(uint8_t ch);                // ch 1..16, hasil µs
int32_t   msp_get_altitude_cm(void);
bool      msp_is_armed(void);                         // lihat catatan
bool      msp_is_fresh(uint32_t max_age_ms);
```
- Library harus **netral firmware** karena FC memakai INAV dan mungkin diganti Betaflight: hanya `MSP_RC` (105) dan `MSP_ALTITUDE` (109), nomor pesan yang umum di keduanya
  (verifikasi dengan FC nyata). Jangan bergantung pada pesan khusus salah satu firmware.
- Status arming **[FIX]**: berasal dari saklar arm di RC (ch5) yang dibaca lewat MSP; `msp_is_armed()` = ch5 melewati ambang.
  Nilai ambang harus sesuai rentang mode ARM yang diset di FC: **[SAAT KODING]**.

### 8.2 `ppm_out` — buat PPM  **[FIX]**
Tujuan: mengonversi nilai 1000–2000 µs untuk **semua channel** menjadi sinyal PPM.
```c
esp_err_t ppm_init(const ppm_config_t *cfg);          // gpio, jumlah channel, panjang frame, lebar pulsa sinkron
void      ppm_set_channel(uint8_t ch, uint16_t us);   // di-clamp ke 1000..2000
void      ppm_set_all(const uint16_t *us, uint8_t n);
```
- **[USULAN]** pembangkitan memakai peripheral hardware (mis. RMT) supaya bebas jitter dari task lain.
- Control hanya mengeluarkan channel miliknya: **ch7, ch10, ch11, ch12, ch13, ch14** (6 channel logis). Ch1–ch6, ch8, dan ch9 langsung dari RC,
  jadi trainer **tidak perlu membawa 14 channel** **[FIX]**.
- Urutan channel di frame PPM dan pemetaannya ke channel output TX dibuat di mixer radio; jumlah channel PPM, periode frame, dan polaritas
  mengikuti setting trainer TX15 Max: **[SAAT KODING]**.
- Nilai awal: ch7 = 1000 **[USULAN]**, ch10–ch13 = 1500, ch14 = 1000. `ppm_init` menerima nilai awal per channel.

### 8.3 `elrs_rx` — baca RX ELRS  **[FIX]**
Tujuan: bisa **langsung** meminta channel yang diinginkan.
```c
esp_err_t elrs_init(const elrs_config_t *cfg);        // UART, pin RX, baud
uint16_t  elrs_get_channel(uint8_t ch);               // hasil µs 1000..2000
bool      elrs_link_ok(uint32_t timeout_ms);
```
- **[USULAN]** CRSF pada 420000 baud. Konversi nilai mentah CRSF → µs yang umum dipakai: `us = raw * 5 / 8 + 881`. Verifikasi dengan data nyata.
- Penanganan failsafe/link hilang: lihat bagian 7.

### 8.4 `pedal_reader` — baca ketukan  **[FIX]**
Tujuan: tanpa menginisialisasi pin dan membaca tiap jenis ketukan satu per satu; cukup satu kali `begin`, lalu langsung mendapat **berapa ketukan** dan **pedal mana yang di-hold**.
```c
typedef enum { PEDAL_LEFT, PEDAL_RIGHT, PEDAL_BOTH } pedal_side_t;

typedef struct {
    pedal_side_t side;        // pedal yang di-tap (atau BOTH)
    uint8_t      taps;        // jumlah ketukan
    bool         hold_active; // true jika ada pedal lain yang ditahan
    pedal_side_t hold_side;   // pedal yang ditahan (valid jika hold_active)
} pedal_event_t;

esp_err_t pedal_begin(int gpio_left, int gpio_right);
bool      pedal_poll(pedal_event_t *out);   // true jika ada event baru yang sudah final
```
- Contoh: "Kiri 2×" → `{LEFT, 2, false}`; "Tahan kiri + klik kanan 3×" → `{RIGHT, 3, true, LEFT}`; "Klik keduanya 2×" → `{BOTH, 2, false}`.
- Event baru dianggap **final** setelah jendela waktu antar ketukan habis (agar Kiri 1× tidak salah terbaca sebelum ketukan ke-2).
- Parameter timing **[SAAT KODING]** (jadikan konfigurasi, bukan angka tersembunyi): debounce, jendela antar ketukan, ambang hold, jendela "tekan bersamaan".
  Nilai awal untuk di-tune di perangkat nyata **[USULAN]**: debounce 20 ms, jendela ketukan 300 ms, hold 500 ms, tekan bersamaan 80 ms.
- Polaritas pedal (active-low/active-high) dibuat sebagai konfigurasi: **[SAAT KODING]**.

### 8.5 Library tambahan
Daftar mungkin bertambah. Kandidat yang sudah terlihat dari desain ini (belum diminta, jangan dibuat sebelum dikonfirmasi):
`cmd_codec` (pemetaan event pedal ↔ nilai channel, dipakai Control dan PRS agar tabel di bagian 5–6 hanya ada di satu tempat),
`prs_lane` (kendali jalur/motor/L293D), `dock_servo`, `battery_adc` (baterai 2S).

---

## 9. Struktur dan konvensi

- Framework: **ESP-IDF v6.0.2**. Komponen berada di `components/` (contoh sudah ada: `SAFMC27_MainControl/components/easy_gpio`). **[FIX]**
- **[USULAN]** struktur repo: satu proyek per tipe node (`MainControl`, `PRS`, `Drone`) dan komponen bersama di satu folder
  yang didaftarkan lewat `EXTRA_COMPONENT_DIRS`, supaya tabel channel/cmd tidak terduplikasi.
- **[USULAN]** satu header bersama (mis. `safmc_channels.h`) berisi nomor channel, nilai cmd, dan fungsi enkode/dekode ch13. Jangan menulis angka channel langsung di logika node.
- **[USULAN]** pengujian: logika murni (dekoder ketukan, encode/decode cmd dan ch13, edge detection) ditulis terpisah dari driver agar bisa diuji di host.
- Keselamatan: lepas baling-baling setiap menguji drone di meja. Jangan menjalankan motor/servo di `app_main` sebelum kondisi aman terpenuhi.

---

## 10. Kriteria selesai per library

- Dapat dipakai tanpa membaca isi internalnya (header jelas, contoh pemakaian minimal).
- Tidak ada angka timing/pin yang tersembunyi di kode; semuanya lewat konfigurasi atau konstanta bernama.
- Perilaku saat input tidak valid/terputus terdefinisi (nilai default, flag `fresh`/`link_ok`).
- Semua `TODO(confirm)` yang tersisa dicantumkan di ringkasan pekerjaan agent.
