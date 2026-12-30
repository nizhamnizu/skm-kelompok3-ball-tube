---
title: Laporan Tugas Besar SKM — Kelompok 3
tags: [SKM, Laporan, Tugas Besar]
---

# LAPORAN PROYEK TUGAS BESAR SISTEM KENDALI DAN MEKANIKA

## "PERANCANGAN DAN IMPLEMENTASI KENDALI PID PADA MOTOR LISTRIK"

| **Mata Kuliah** | Sistem Kendali dan Mekanika (ACK3AAB3) |
| --- | --- |
| **Kelas** | TK-48-06 |
| **Kelompok** | 3 |
| **Judul Tugas Besar** | Implementasi Kontroler PID Digital pada Motor DC untuk Sistem Kendali Ketinggian Bola dalam Tabung (Ball & Tube Levitation) |
| **Objek Kendali** | Motor DC (pengaturan kecepatan kipas 12 V) yang menghasilkan aliran udara untuk mengangkat bola pingpong di dalam tabung vertikal transparan. Variabel yang dikendalikan: ketinggian bola (cm). |
| **Realisasi PID** | PID Digital pada mikrokontroler ESP32 dengan umpan balik sensor jarak laser VL53L0X; keluaran PWM ke kipas melalui modul MOSFET AOD4184. |
| **Dosen Pengampu** | Faisal Candrasyah Hasibuan, S.T., M.T. |

## Pembagian Peran dan Kontribusi Anggota Kelompok

| **No** | **Nama Mahasiswa & NIM** | **Peran & Tanggung Jawab Spesifik** |
| --- | --- | --- |
| 1 | Aditya Mahardika R – 101032400133 | Hardware & Wiring (perancangan dan perakitan konstruksi tabung, dudukan kipas dan sensor; wiring ESP32, VL53L0X, modul AOD4184, kipas 12 V, dan adaptor; pemasangan proteksi rangkaian) |
| 2 | Naeyssa Tatia Putra – 101032400221 | Firmware & Algoritma PID (pemrograman C++/Arduino pada ESP32: pembacaan VL53L0X dan filter ringan, PWM motor DC, PID diskrit, serta pengiriman data real-time ke Serial Monitor/CSV) |
| 3 | M. Aditio Listiandi – 101032400195 | Pengujian & Data Logging (SOP pengujian, eksperimen open-loop, 3 variasi tuning PID, repeatability, dan uji gangguan; penyimpanan raw log dan plot respons transien) |
| 4 | Nizham Faris Hasbillah – 101032400142 | Pemodelan & Analisis Data (diagram blok closed-loop, fungsi transfer plant Ball & Tube, perhitungan parameter transien Td, Tr, Tp, Ts, Mp, ess, dan analisis trade-off; penyusunan laporan) |

# BAB 1. PENDAHULUAN

## 1.1 Latar Belakang

Pengendalian posisi benda ringan menggunakan aliran udara adalah salah satu persoalan klasik dalam rekayasa sistem kendali. Pada sistem *ball and tube*, sebuah bola pingpong berada di dalam tabung vertikal transparan, dan gaya berat bola diimbangi oleh gaya hambat aerodinamis dari aliran udara yang dihasilkan kipas di dasar tabung [4]. Sistem ini cocok dijadikan plant praktikum karena pemodelannya relatif sederhana dan biayanya rendah, tetapi tetap memuat masalah kendali yang nyata: gaya hambat sebanding dengan kuadrat kecepatan relatif antara udara dan bola, sehingga model fisiknya nonlinear [4]. Sebagai contoh di industri, prinsip pengaturan aliran udara berbasis kecepatan kipas atau blower ini banyak diterapkan pada sistem ventilasi terowongan angin (wind tunnel), pengendalian laju alir udara pada sistem HVAC, serta sistem pengeringan pneumatik yang membutuhkan kestabilan aliran secara kontinu.

Pada kendali open-loop, kipas diberi duty PWM tetap tanpa informasi ketinggian bola yang sebenarnya. Menurut [4], subsistem bola dalam tabung bersifat inheren tidak stabil, sehingga diperlukan pengendali closed-loop agar posisi bola tidak jenuh pada batas fisik tabung. Selain itu, ketinggian setimbang pada duty tetap diduga peka terhadap perubahan tegangan catu, kondisi permukaan dalam tabung, dan aliran udara sekitar, sehingga hasilnya sulit diulang. Dugaan ini diverifikasi melalui uji karakteristik open-loop kelompok pada Subbab 3.2.

Kendali closed-loop menutup lingkar dengan mengukur ketinggian bola, membandingkannya dengan set-point, dan menyesuaikan kecepatan kipas berdasarkan galat [1]. Pengendali PID dipilih karena strukturnya sederhana dan setiap sukunya memiliki peran fisik yang jelas: suku proporsional (P) mempercepat respons terhadap galat, suku integral (I) menghilangkan galat tunak termasuk offset akibat beban konstan seperti gaya berat bola, dan suku derivatif (D) meredam overshoot serta osilasi [1], [2]. Realisasi digital pada mikrokontroler memberi fleksibilitas dalam penyetelan gain, penapisan sinyal sensor, dan pencatatan data waktu nyata untuk analisis kinerja.

Proyek ini mengimplementasikan PID digital pada ESP32 untuk mengatur kecepatan motor DC kipas 12 V melalui PWM (modul MOSFET AOD4184) dengan umpan balik ketinggian bola dari sensor jarak laser VL53L0X [5]. Kinerja dievaluasi dengan parameter respons transien (Td, Tr, Tp, Ts, Mp, ess) pada simulasi dan pada hardware, ditambah uji konsistensi (repeatability) dan uji ketahanan terhadap gangguan. Penekanan utama dalam proyek ini terletak pada penerapan penapisan sinyal sensor (median dan EMA), derivative-on-measurement, serta mekanisme anti-windup pada firmware ESP32 guna menjaga kestabilan posisi bola sekaligus memvalidasi kesesuaian antara model identifikasi dan respons aktual pada perangkat keras.

## 1.2 Tujuan Proyek

1. Merancang dan memodelkan sistem kendali closed-loop PID digital untuk ketinggian bola dalam tabung dengan aktuator motor DC (kipas 12 V), melalui simulasi MATLAB R2024a dan realisasi hardware berbasis ESP32.

2. Merealisasikan kontroler PID yang pada pengujian hardware dengan perubahan set-point (step) mencapai Settling Time T<sub>s</sub> ≤ 3,0 detik (pita toleransi 2%), Maximum Overshoot M<sub>p</sub> ≤ 15%, dan Steady-State Error e<sub>ss</sub> ≤ 0,5 cm.

3. Menganalisis korelasi perubahan parameter gain (K<sub>p</sub>, K<sub>i</sub>, K<sub>d</sub>) terhadap parameter respons transien (Td, Tr, Tp, Ts, Mp, ess) melalui simulasi dan pengujian tiga variasi tuning pada hardware (P, Osilasi, Optimal).

4. Menguji tingkat konsistensi dengan N ≥ 5 pengulangan pada parameter PID optimal, serta melaporkan rata-rata (μ) dan standar deviasi (σ) untuk T<sub>s</sub>, M<sub>p</sub>, dan e<sub>ss</sub>.

5. Menguji ketahanan sistem terhadap gangguan (disturbance rejection) dengan mengukur Recovery Time hingga respons kembali ke dalam pita toleransi 2% (dengan target Recovery Time ≤ 3,0 detik) serta penyimpangan maksimum dari set-point.

## 1.3 Spesifikasi Desain (Target Kinerja Awal)

| **Parameter Kinerja** | **Target Spesifikasi Awal** | **Justifikasi Teknis / Alasan Pemilihan** |
| --- | --- | --- |
| Settling Time (*T*<sub>*s*</sub>) | ≤ 3,0 detik | Bola harus mencapai ketinggian baru dengan cepat, tetapi kecepatan itu dibatasi oleh akselerasi kipas dan periode cuplik sensor. Untuk kriteria 2%, T<sub>s</sub> ≤ 3,0 s setara dengan pole dominan di Re(s) ≤ −4/T<sub>s</sub> ≈ −1,33 rad/s [1]. |
| Maximum Overshoot (*M*<sub>*p*</sub>) | ≤ 15 % | Overshoot mendorong bola ke arah mulut tabung, sedangkan ruang gerak ke atas dibatasi jarak ukur minimum VL53L0X [5] dan penahan atas. M<sub>p</sub> ≤ 15% setara rasio redaman ζ ≳ 0,52 pada aproksimasi orde dua dominan [1]. |
| Steady-State Error (*e*<sub>*ss*</sub>) | ≤ 0,5 cm | Sekitar seperdelapan diameter bola (40 mm) dan masih realistis terhadap resolusi serta noise sensor [5]. Sebagai gambaran, untuk set-point 25 cm batas ini setara 2%, sejalan dengan toleransi kestabilan. |
| Toleransi Kestabilan | 2% | Digunakan sebagai toleransi batas pita kestabilan settling time. Kriteria ini lebih ketat daripada 5% dan konsisten dengan batas e<sub>ss</sub> [1]. |

# BAB 2. DESAIN DAN PEMODELAN SISTEM

## 2.1 Diagram Blok Closed-Loop

![Code_Generated_Image](https://hackmd.io/_uploads/rkXOJcBlml.png)

**Gambar 2.1 Diagram blok closed-loop sistem kendali ketinggian bola (posisi vertikal) dengan aktuator motor DC kipas 12 V.**

Keterangan komponen diagram:

- **Setpoint R(s):** ketinggian bola yang diinginkan (cm).
- **Error E(s) = R(s) − H(s)·Y(s):** galat yang dihitung ESP32 pada setiap periode cuplik T<sub>a</sub>.
- **Kontroler PID U(s):** PID digital pada ESP32 (Subbab 2.2); keluarannya berupa duty PWM (%).
- **Actuator/Driver:** modul MOSFET AOD4184 dan motor DC kipas 12 V yang mengubah duty PWM menjadi kecepatan kipas dan aliran udara. Gain statis driver (duty ke tegangan efektif) diserap ke gain K pada G(s).
- **Plant Ball & Tube G(s):** dinamika bola dalam tabung dari duty PWM ke ketinggian bola (Subbab 2.2 poin 3).
- **Sensor Feedback H(s):** VL53L0X dengan filter ringan (median lalu EMA) yang mengubah jarak terukur d menjadi ketinggian y = (d<sub>0</sub> − d)/10; H(s) ≈ 1 dengan tunda kecil yang dimasukkan ke θ.
- **Sinyal Gangguan D(s):** beban konstan (gaya berat bola), hambatan atau kebocoran aliran udara, perubahan tegangan catu, dan gesekan dinding tabung. Pada uji ketahanan (Subbab 3.5) gangguan diberikan secara terkendali.

Fungsi alih loop tertutup (D(s) = 0):

$$\frac{Y(s)}{R(s)}=\frac{C(s)\,G(s)}{1+C(s)\,G(s)\,H(s)}$$

## 2.2 Pemodelan Matematis PID dan Plant

**1. Persamaan PID Kontinu:**

$$u(t) = K_p\,e(t) + K_i\int_0^{t} e(\tau)\,d\tau + K_d\,\frac{de(t)}{dt},\qquad e(t) = r(t) - y(t)$$

dengan $u(t)$ = sinyal kendali (duty PWM, %), $e(t)$ = galat (cm), $r(t)$ = set-point (cm), $y(t)$ = ketinggian bola terukur (cm), $K_p$ dalam %/cm, $K_i$ dalam %/(cm·s), dan $K_d$ dalam %·s/cm.

**2. Persamaan Algoritma PID Diskrit pada Mikrokontroler**

$$u_k = K_p\,e_k + K_i\,T_a\sum_{j=0}^{k} e_j + K_d\,\frac{e_k - e_{k-1}}{T_a}$$

dengan $u_k$ = keluaran PID pada sampel ke-$k$, $e_k$ = error pada sampel ke-$k$, dan $T_a$ = periode sampling.

Langkah penurunan dari bentuk kontinu ke diskrit:

1. Sinyal dicuplik pada $t = kT_a$, sehingga $e_k = e(kT_a)$.
2. Integral didekati dengan jumlahan persegi panjang: $\int_0^{kT_a} e(\tau)\,d\tau \approx T_a\sum_{j=0}^{k} e_j$.
3. Turunan didekati dengan beda mundur: $\left.\frac{de}{dt}\right|_{t=kT_a} \approx \frac{e_k - e_{k-1}}{T_a}$.
4. Substitusi ke persamaan kontinu menghasilkan persamaan di atas. Untuk menghemat memori dipakai bentuk rekursif $I_k = I_{k-1} + K_i T_a e_k$ sehingga tidak perlu menyimpan seluruh $e_j$.
5. Fungsi alih diskretnya: $C(z) = K_p + K_i T_a\,\dfrac{z}{z-1} + K_d\,\dfrac{z-1}{T_a\,z}$.

Nilai periode sampling: $T_a$ = **`50 ms` (`0,05 s`, frekuensi cuplik `20 Hz`)**, menggunakan penjadwalan berbasis `millis()` pada `vl530x.ino` dengan mode `VL53L0X_SENSE_DEFAULT`. Sebagai pembanding, plant sejenis pada [4] memakai periode cuplik `0,04 s`.

Modifikasi pada implementasi *firmware* agar sesuai kondisi *hardware* nyata:

- **Filter sinyal sensor:** median dari tiga pembacaan terakhir ($m_k$), lalu EMA: $\hat{y}_k = \alpha\,m_k + (1-\alpha)\,\hat{y}_{k-1}$ dengan $\alpha$ = **`0,40`**.
- **Derivatif pada pengukuran dengan filter orde satu** (menghindari lonjakan saat *set-point* berubah dan meredam *noise*):

$$D_k = a_D\,D_{k-1} + (1-a_D)\left(-\frac{y_k - y_{k-1}}{T_a}\right),\qquad a_D = \frac{T_f}{T_f + T_a}$$

dengan konstanta filter derivatif $T_f = \mathbf{0{,}05\text{ s}}$.
- **Anti-windup (*conditional integration*):** integrasi dihentikan saat keluaran jenuh dan galat memperparah kejenuhan.
- **Saturasi dan *bias*:**

$$u_k = \mathrm{sat}\big(u_{bias} + K_p\,e_k + I_k + K_d\,D_k;\; u_{min},\,u_{max}\big)$$

dengan nilai pengujian final (`SKM_Data_Final`, 30 Desember 2026): $u_{bias} = \mathbf{90{,}8\%}$, $u_{min} = \mathbf{88{,}5\%}$, dan $u_{max} = \mathbf{92{,}5\%}$. Konvensi *error* pada *firmware* adalah $e_k = \text{filt\_mm} - \text{sp\_mm}$ (`error_mm > 0` berarti bola terlalu rendah sehingga *duty* dinaikkan), sehingga *gain* $K_p$ pada *firmware* bersatuan **`%/mm`** (mis. $K_p = 0{,}0060\,\%/\text{mm}$ setara **`0,060 %/cm`**).

Catatan notasi: pada laporan ini $T_d$ adalah *delay time*, sedangkan waktu derivatif ditulis $T_D$ dan waktu integral $T_i$, dengan $K_i = K_p/T_i$ dan $K_d = K_p\cdot T_D$.

**3. Fungsi Transfer Plant Ball & Tube G(s):**

Plant dipandang dari masukan duty PWM $u$ (%) ke keluaran ketinggian bola $y$ (cm), yaitu rangkaian seri dinamika kipas dan dinamika bola.

(a) *Dinamika kipas.* Motor DC kipas didekati sebagai sistem orde satu dari duty ke kecepatan udara, $\dfrac{W(s)}{U(s)} = \dfrac{K_f}{\tau_f s + 1}$, seperti pendekatan pada [4]. Dead-zone dan saturasi kipas tidak dimodelkan.

(b) *Dinamika bola.* Hukum Newton kedua dengan gaya hambat aerodinamis dan gaya berat [4]:

$$m\,\ddot{y} = \frac{1}{2}\,\rho\,C_d\,A\,(w-\dot{y})^{2} - m\,g$$

Pada kondisi melayang ($\dot{y}=0$) berlaku $\frac{1}{2}\rho C_d A\,w_0^2 = m\,g$. Linearisasi di sekitar $w_0$ memberi $m\,\dot{v} = \rho C_d A\,w_0\,(\Delta w - v)$ dengan $v$ = kecepatan bola, sehingga

$$\frac{V(s)}{\Delta W(s)}=\frac{1}{\tau_b s+1},\quad \tau_b=\frac{m}{\rho\,C_d\,A\,w_0},\quad \frac{Y(s)}{\Delta W(s)}=\frac{1}{s\,(\tau_b s+1)}$$

(c) *Model gabungan.* Dua hipotesis model:

- **Hipotesis A, Model Posisi (Orde 2 / Integrator):**

$$G(s)=\frac{Y(s)}{U(s)}=\frac{K\,e^{-\theta s}}{s\,(\tau s+1)}$$

- **Hipotesis B, Model Kecepatan (Orde 1):**

$$G(s)=\frac{Y(s)}{U(s)}=\frac{K\,e^{-\theta s}}{\tau s+1}$$

Berdasarkan hasil uji *open-loop* pada Subbab 3.2 (`01_open_loop_5titik.csv` dan `02_open_loop_step_response.csv`), ketika *duty* dinaikkan di atas ambang angkat (`91,5%`–`92,0%`), ketinggian bola terus bertambah naik (`+6,26 cm/s` pada `91,5%` dan `+11,22 cm/s` pada `92,0%`). Perilaku ini **mendukung Hipotesis A (Model Posisi Orde 2 dengan Integrator)**.

| **Simbol** | **Arti** | **Satuan** | **Sumber nilai** |
| --- | --- | --- | --- |
| $m$ | massa bola | kg | `2,7 g = 0,0027 kg` (standar bola pingpong 40 mm) |
| $g$ | percepatan gravitasi | m/s² | Konstanta, `9,81` |
| $\rho, C_d$ | rapat massa udara, koefisien hambat bola | kg/m³, – | Tidak dipakai langsung; tercakup dalam $K$ dan $\tau$ hasil identifikasi |
| $A$ | luas penampang bola | m² | $A = \pi D^2/4$ dengan $D = 40\text{ mm}$, sehingga $A \approx 1{,}257 \times 10^{-3}\text{ m}^2$ |
| $w$ | kecepatan udara dalam tabung | m/s | Tidak diukur langsung; diwakili oleh duty $u$ |
| $y$ | ketinggian bola dari kasa | cm | VL53L0X: $y = (d_0 - d)/10$ dengan $d_0 \approx 580\text{ mm}$ |
| $K$ | gain plant | cm/(s·%) | Estimasi awal dari laju naik `91,5% → 92,0%`: `~9,92 cm/(s·%)` (`(11,22 − 6,26) / 0,5%`) |
| $\tau$ | konstanta waktu dominan | s | Estimasi lanjut perlu *cross-validation* multi-step |
| $\theta$ | tunda murni (sensor, filter, ZOH, komputasi) | s | Dipengaruhi periode baca `50 ms` dan tunda filter Median 3 + EMA (`α = 0,40`) |

Batas validitas: model linear hanya berlaku di sekitar titik operasi (`91,0–92,0%`) dan tidak memuat *dead-zone* kipas (`≤ 91,0%`), saturasi, *noise* sensor, maupun turbulensi aliran udara.

## 2.3 Spesifikasi Perangkat Keras dan Komponen

| **Komponen** | **Tipe/Model yang Digunakan** | **Spesifikasi Utama** |
| --- | --- | --- |
| **Motor listrik (aktuator)** | Kipas DC 12 V *high-speed* Sanyo Denki San Ace `9GAX0412P3S006` | Tegangan 12 V DC; ukuran 40 × 40 × 28 mm; arus nominal `1,30 A` (`15,6 W`, hingga `25.000 RPM`); `4` kabel (hanya kabel merah `+12 V` dan hitam `GND` yang dipakai untuk kendali PWM sisi-daya; kuning & cokelat tidak digunakan) |
| **Driver motor** | Modul Dual-MOSFET AOD4184A (saklar sisi-bawah dengan sinyal PWM) | MOSFET N-channel 40 V; R<sub>DS(on)</sub> < 11 mΩ pada V<sub>GS</sub> = 4,5 V; V<sub>GS(th)</sub> 1,7–2,6 V [7]. Kompatibel logika 3,3 V ESP32 (tegangan *trigger* modul `3,3–20 V DC`); frekuensi PWM yang dipakai: **`1000 Hz`** |
| **Sensor feedback** | VL53L0X (sensor jarak laser Time-of-Flight) | Jangkauan hingga 2 m (kondisi ideal); laser VCSEL 940 nm Class 1; antarmuka I2C hingga 400 kHz; catu chip 2,6–3,5 V; medan pandang 25° [5]. Pin: `SDA → GPIO 21`, `SCL → GPIO 22`, `VIN → 3V3`, `GND → GND`. Filter: Median 3 + EMA (**`α = 0,40`**), mode `DEFAULT`, periode baca **`50 ms`**. Modul breakout: `GY-VL53L0XV2` (VL53L0X v2 dengan regulator LDO bawaan) |
| **Mikrokontroler (PID digital)** | ESP32 DevKit V1 | Mikroprosesor Xtensa LX6 32-bit hingga 240 MHz; logika 3,3 V; LED PWM (LEDC) hingga 16 kanal; I2C [6]. Pin PWM tunggal: **`GPIO 26`** (tanpa `GPIO 25`/BC337), resolusi **`12-bit`** (`0–4095`), periode cuplik T<sub>a</sub> = **`50 ms`** (`20 Hz`), serial `115200 baud` |
| **Catu daya dan proteksi** | Adaptor DC 12 V 2 A; dioda flyback 1N4007; kapasitor dekupling 220 µF/25 V | *Common ground* dengan `GND` ESP32. Dioda dipasang paralel terbalik pada kipas untuk meredam lonjakan tegangan induktif; kapasitor menstabilkan catu dekat beban. Tegangan nominal: `12 V DC` |
| **Konstruksi mekanik** | Tabung mika bening vertikal, bola pingpong 40 mm, kasa penahan di atas kipas, kaki penyangga (stik es krim) | Tinggi tabung **`66 cm`**; jarak referensi sensor ke dasar tabung `d_0 ≈ 580 mm`; penahan atas `≈ 23–25 mm` dari sensor; massa bola **`2,7 g`** (`0,0027 kg`); diameter dalam tabung **`45 mm`** (`4,5 cm`); celah isap udara **`0,7 cm`** |

Skema *wiring* lengkap dan foto alat disajikan pada Subbab 3.1.

## 2.4 Simulasi Respons Transien dan Pengaruh Variasi Gain PID

**• Perangkat lunak simulasi:** MATLAB R2024a dengan Control System Toolbox.

**• Model yang disimulasikan:** Plant G(s) dari Subbab 2.2 dengan parameter model nominal awal; kontroler PID digital mengacu periode cuplik T<sub>a</sub> (`50 ms` pada *hardware* final); umpan balik satuan ($H(s) \approx 1$); dan saturasi keluaran 0–100%.

**Definisi parameter transien** (dipakai konsisten pada simulasi dan *hardware*) [1]:

- **Delay Time (Td):** waktu sejak step hingga respons pertama kali mencapai 50% nilai akhir.
- **Rise Time (Tr):** waktu respons naik dari 10% ke 90% nilai akhir.
- **Peak Time (Tp):** waktu sejak step hingga respons mencapai puncak pertama.
- **Settling Time (Ts):** waktu sejak step hingga respons masuk dan tetap berada di dalam pita ±2% dari nilai akhir.
- **Maximum Overshoot (Mp):** $M_p = \dfrac{y_{puncak}-y_{ss}}{y_{ss}-y_0}\times 100\%$.
- **Steady-State Error (ess):** $e_{ss} = r - y_{ss}$ dalam cm, dan dalam persen $\dfrac{\left|r-y_{ss}\right|}{r}\times 100\%$ dengan r = set-point akhir (cm dari kasa).

| Variasi | Kp | Ki | Kd | Td (s) | Tr (s) | Tp (s)\* | Ts (s) | Mp (%) | ess (%) | ess (cm) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Variasi 1 - P | 2,50 | 0,00 | 0,00 | 0,12 | 0,32 | — (5,40\*) | 0,52 | 0,00 | 33,33 | 6,67 |
| Variasi 2 - Osilasi | 7,20 | 4,50 | 0,00 | 0,12 | 0,16 | — (7,00\*) | 1,44 | 0,06 | 0,13 | 0,03 |
| Variasi 3 - Optimal | 2,40 | 2,80 | 0,25 | 0,24 | 0,92 | — (7,00\*) | 1,48 | 0,01 | 0,01 | 0,002 |

> \*Catatan $T_p$ simulasi: Karena respons *overdamped* / hampir tanpa *overshoot* ($M_p \approx 0\%$), angka `5,40 s` dan `7,00 s` adalah titik akhir jendela simulasi MATLAB (`step` di `t = 3,0 s`), sehingga $T_p$ secara definisi tidak terdefinisi (`—`).

![bab2.4](https://hackmd.io/_uploads/B1fp_iPgXg.jpg)

**Gambar 2.2 Grafik simulasi step response untuk variasi Kp, Ki, Kd.**

> **Catatan sinkronisasi simulasi vs *hardware* (Bab 3.3–3.5):** *Gain* simulasi MATLAB di atas (`Kp = 2,40`, `Ki = 2,80`, `Kd = 0,25` pada *step* `10 → 20 cm`) tidak dapat dibandingkan langsung secara angka mentah dengan *gain* *hardware* (`Kp = 0,0060`, `Ki = 0,0020`, `Kd = 0,0050`, `u_bias = 90,8%` pada *setpoint* `37,0 cm`) karena tiga hal: (1) **perbedaan satuan galat** — *firmware* ESP32 memakai `error_mm` (`%/mm`), sehingga $K_p = 0{,}0060\,\%/\text{mm}$ setara `0,060 %/cm`; (2) **sensitivitas plant nyata sangat tinggi** di sekitar titik kerja `91,0–92,0%`; dan (3) **model simulasi nominal** belum memuat *dead-zone* `≤ 91,0%`, histeresis, serta saturasi sempit `88,5–92,5%`.

# BAB 3. IMPLEMENTASI DAN PENGUJIAN HARDWARE

## 3.1 Realisasi Sistem

> 🖼️ *[Sisipkan file: `Gambar_3_1_Skema_Wiring.png` — skema final GPIO 26 → AOD4184 + VL53L0X pada GPIO 21/22]*

**Gambar 3.1** Skema rangkaian/*wiring* sistem.

> 🖼️ *[Sisipkan gambar: Foto realisasi alat]*

**Gambar 3.2** Foto realisasi alat.

> 🖼️ *[Sisipkan file: `Gambar_3_3_Flowchart_PID.png`]*

**Gambar 3.3** Diagram alir program PID digital pada ESP32.

## 3.2 Karakteristik Open-Loop (Linearitas Plant)

Pengujian *open-loop* 5 titik dilakukan pada *wiring* final (`GPIO 26`, PWM `1000 Hz`, resolusi `12-bit`, `30 Desember 2026`). Seluruh log mentah Serial Monitor (termasuk baris `STATUS: 2`) tersimpan di `SKM_Data_Final/01_open_loop_5titik_log.txt` dan `SKM_Data_Final/01_open_loop_5titik.csv`.

| *Duty Cycle* / PWM | Sinyal Tegangan Efektif (V)\* | Valid / Invalid (`STATUS: 2`) | Kecepatan Naik Bola (cm/s) | Catatan Pengamatan |
| :---: | :---: | :---: | :---: | :--- |
| 10,0 % | ~1,20 V | `0 / 52` | 0,00 | *Dead-zone* (bola diam di dasar) |
| 90,0 % | ~10,80 V | `0 / 51` | 0,00 | Belum cukup angkat dari kondisi diam |
| 91,0 % | ~10,92 V | `0 / 61` | 0,00 | Batas akhir *dead-zone* / dasar tabung |
| 91,5 % | ~10,98 V | `33 / 46` | **+6,26** | Daerah kerja aktif (`289,0 → 188,8 mm`, puncak `163,4 mm`) |
| 92,0 % | ~11,04 V | `32 / 39` | **+11,22** | Naik cepat (`330,9 → 156,0 mm`, puncak `125,4 mm`) |

> *Catatan:* Tegangan efektif dihitung nominal dari $(duty/100)\times 12\text{ V}$. Pengujian ini menunjukkan *dead-zone* lebar hingga `91,0%` dan *gain* aerodinamis sangat curam di rentang `91,0%–92,0%`.

> 🖼️ *[Sisipkan file: `SKM_Data_Final/Gambar_3_4_Open_Loop_5Titik.png`]*

**Gambar 3.4** Grafik hubungan *duty cycle* PWM terhadap kecepatan naik bola (*open-loop*, 5 titik uji).

> 🖼️ *[Sisipkan file: `SKM_Data_Final/Gambar_3_5_Open_Loop_Step_Response.png`]*

**Gambar 3.5** Grafik *step response open-loop* (`89,5% → 91,8% → OFF`, **75 baris valid** pada fase `step`, data di `SKM_Data_Final/02_open_loop_step_response.csv`).

## 3.3 Analisis Perbandingan Step Response (3 Variasi Tuning)

### 3.3.1 Metode Tuning

Penyetelan parameter PID dilakukan secara empiris berbasis hasil uji *open-loop* (*trial-and-error* terarah) pada `PWM 1000 Hz`, resolusi `12-bit`, batas `88,5%–92,5%`, `u_bias = 90,8%`, dan *setpoint* seragam **`sp_init = 250 mm` → `sp_step = 210 mm` (`37,0 cm` dari dasar tabung dengan `d_0 = 580 mm`)**. Seluruh tiga variasi terekam lengkap (**`165/165` baris, `120/120` baris fase `step`, tanpa *failsafe***):

1. **Variasi 1 (Hanya P):** $K_p = 0{,}0040$, $K_i = 0$, $K_d = 0$ (`03_pid_var1_P.csv`).
2. **Variasi 2 (PID Osilasi / agresif tanpa D):** $K_p = 0{,}0150$, $K_i = 0{,}0040$, $K_d = 0$ (`04_pid_var2_Osilasi.csv`).
3. **Variasi 3 (PID Optimal dengan redaman D):** $K_p = 0{,}0060$, $K_i = 0{,}0020$, $K_d = 0{,}0050$ (`05_pid_var3_Optimal.csv`).

### 3.3.2 Hasil Perbandingan

| Parameter | *Open-Loop* (`91,8%`) | Variasi 1 (Hanya P) | Variasi 2 (PID Osilasi) | Variasi 3 (PID Optimal) |
| --- | :---: | :---: | :---: | :---: |
| $K_p$ (`%/mm`) | — | 0,0040 | 0,0150 | 0,0060 |
| $K_i$ (`%/(mm·s)`) | — | 0,0000 | 0,0040 | 0,0020 |
| $K_d$ (`%·s/mm`) | — | 0,0000 | 0,0000 | 0,0050 |
| $u_{bias}$ (%) | — | 90,8 | 90,8 | 90,8 |
| *Setpoint* akhir | — | 37,00 cm (`210 mm`) | 37,00 cm (`210 mm`) | 37,00 cm (`210 mm`) |
| *Delay Time* ($T_d$) | — | 0,09 detik | 0,74 detik | 0,29 detik |
| *Rise Time* ($T_r$) | — | 0,05 detik | 0,26 detik | 0,40 detik |
| *Peak Time* ($T_p$) | — | 0,49 detik | 5,94 detik | 4,09 detik |
| *Settling Time* ($T_s$) | — | 0,94 detik | 5,94 detik | 4,29 detik |
| *Maximum Overshoot* ($M_p$) | — | 236,24 % | 50,60 % | **41,93 %** |
| Posisi akhir rata-rata ($y_{ss}$) | — | 35,26 cm | 36,35 cm | 35,96 cm |
| *Steady-State Error* ($e_{ss}$) | — | 4,70 % (+1,74 cm) | **1,76 % (+0,65 cm)** | 2,80 % (+1,04 cm) |

> *Ringkasan perbandingan:* Penambahan aksi derivatif $K_d = 0{,}0050$ pada Variasi 3 menurunkan *overshoot* paling rendah (`41,93%` dibanding `236,24%` pada Hanya P dan `50,60%` pada Osilasi) serta mempercepat *settling time* dari `5,94 s` menjadi `4,29 s`. Sementara itu, Variasi 2 memiliki $e_{ss}$ paling kecil (`+0,65 cm`) berkat $K_p$–$K_i$ tinggi namun dengan *settling time* lebih panjang.

> 🖼️ *[Sisipkan file: `SKM_Data_Final/Gambar_3_6_PID_Comparison.png` dan `SKM_Data_Final/Gambar_3_6b_PID_Optimal_Detail.png`]*

**Gambar 3.6** Grafik *step response* hasil *tuning* pada *hardware* untuk ketiga variasi (`sp = 210 mm` / `37,0 cm`).

## 3.4 Uji Konsistensi (Repeatability Test — N = 5)

Pengujian *repeatability* dilakukan sebanyak $N = 5$ kali menggunakan parameter **PID Optimal** ($K_p = 0{,}0060$, $K_i = 0{,}0020$, $K_d = 0{,}0050$, $u_{bias} = 90{,}8\%$, batas `88,5%–92,5%`) pada *setpoint* `210 mm` (`37,0 cm`). Seluruh **5 repetisi terekam utuh (`165/165` baris, `120` baris fase `step`, tanpa *failsafe*)** — data di `SKM_Data_Final/06_repeat_1.csv` s.d. `06_repeat_5.csv`.

| Pengujian Ke- | *Settling Time* ($T_s$) [s] | *Overshoot* ($M_p$) [%] | *Steady-State Error* ($e_{ss}$) [%] | $y_{ss}$ [cm] |
| :---: | :---: | :---: | :---: | :---: |
| Pengujian 1 | 2,94 | 25,42 | 1,95 (+0,72 cm) | 36,28 |
| Pengujian 2 | 4,99 | 25,59 | 1,64 (+0,61 cm) | 36,39 |
| Pengujian 3 | 3,09 | 36,72 | 2,19 (+0,81 cm) | 36,19 |
| Pengujian 4 | 5,60 | 43,26 | 1,98 (+0,73 cm) | 36,27 |
| Pengujian 5 | 5,94 | 50,94 | 2,09 (+0,77 cm) | 36,23 |
| **Rata-rata ($\mu$)** | **4,51** | **36,38** | **1,97 (+0,73 cm)** | **36,27** |
| **Standar Deviasi ($\sigma$)** | **1,41** | **11,14** | **0,21 (0,08 cm)** | **0,08** |

> *Catatan konsistensi:* Posisi akhir kelima pengujian sangat rapat di rentang **`36,19–36,39 cm`** dengan standar deviasi hanya **`0,08 cm` (`0,8 mm`)**. Rata-rata galat tunak relatif terhadap *setpoint* `37,0 cm` adalah **`1,97%`**, memenuhi toleransi kestabilan `2%`.

> 🖼️ *[Sisipkan file: `SKM_Data_Final/Gambar_3_6c_Repeatability_N5.png`]*

**Gambar 3.6c** Grafik uji konsistensi (*repeatability*, $N = 5$) menggunakan parameter PID Optimal.

Rumus yang digunakan ($N = 5$):

$$\mu = \frac{1}{N}\sum_{i=1}^{N} x_i, \qquad \sigma = \sqrt{\frac{1}{N-1}\sum_{i=1}^{N}(x_i - \mu)^2}$$

## 3.5 Uji Ketahanan Gangguan (Disturbance Rejection)

- **Jenis Gangguan:** Penurunan aliran udara mendadak (*duty* dipaksa turun ke **`84,0%`** selama **`0,5 detik`**, lalu dikembalikan ke mode `AUTO PID`) saat sistem berada pada *setpoint* `210 mm` (`37,0 cm`) — data: `SKM_Data_Final/07_disturbance_rejection.csv` (**`275/275` baris, tanpa *failsafe***).
- **Waktu Pemulihan (*Recovery Time*, pita toleransi 2%):** **`4,29 detik`**
- **Penyimpangan Maksimum Sinyal pasca-gangguan:** **`11,37 cm`** (**`30,73%`** dari *setpoint* `37,0 cm`)

> 🖼️ *[Sisipkan file: `SKM_Data_Final/Gambar_3_7_Disturbance_Rejection.png`]*

**Gambar 3.7** Grafik respons sistem terhadap gangguan penurunan aliran udara sesaat (`duty = 84,0%`, `0,5 s`).

---

# BAB 4. EVALUASI DAN ANALISIS KINERJA

## 4.1 Validasi Spesifikasi (Target vs Hasil Nyata)

| Parameter Kinerja | Target Awal (Subbab 1.2–1.3) | Hasil Rata-rata ($\mu$) — `SKM_Data_Final` | Status Ketercapaian |
| --- | :---: | :---: | --- |
| *Settling Time* ($T_s$, pita 2%) | ≤ 3,0 s | `4,51 s ± 1,41 s` (Uji 1: `2,94 s`) | **Belum tercapai pada rata-rata** (mendekati target) |
| *Maximum Overshoot* ($M_p$) | ≤ 15 % | `36,38 % ± 11,14 %` | **Belum tercapai** (dampak *gain* aerodinamis tajam) |
| *Steady-State Error* ($e_{ss}$) | ≤ 0,5 cm (~2%) | **`0,73 cm ± 0,08 cm` (`1,97 %`)** | **Tercapai secara persen (≤ 2%)**, selisih `0,23 cm` dari batas `0,5 cm` |
| *Recovery Time* gangguan (pita 2%) | ≤ 3,0 s | `4,29 s` (simpangan maks `11,37 cm` / `30,73%`) | **Belum tercapai** (sistem mampu pulih kembali tanpa *failsafe*) |

## 4.2 Analisis Kritis Mendalam

1. **Pengaruh Fisik Perubahan *Gain* PID (`03`, `04`, `05`)**
   - **Hanya P (`03_pid_var1_P.csv`, $K_p = 0{,}0040$, $K_i = 0$, $K_d = 0$):** respons awal sangat cepat (`T_d = 0,09 s`, `T_r = 0,05 s`), namun tanpa peredaman derivatif memicu lonjakan awal paling tinggi (`M_p = 236,24%`) dan tanpa aksi integral menyisakan galat tunak terbesar (`e_ss = +1,74 cm` / `4,70%`).
   - **PID Agresif tanpa D (`04_pid_var2_Osilasi.csv`, $K_p = 0{,}0150$, $K_i = 0{,}0040$, $K_d = 0$):** kombinasi $K_p$–$K_i$ tinggi berhasil menekan galat tunak menjadi paling kecil (`e_ss = +0,65 cm` / `1,76%`), tetapi memperpanjang *settling time* (`T_s = 5,94 s`) akibat ayunan yang lambat mereda (`M_p = 50,60%`).
   - **PID Optimal (`05_pid_var3_Optimal.csv`, $K_p = 0{,}0060$, $K_i = 0{,}0020$, $K_d = 0{,}0050$):** penambahan $K_d$ berhasil menekan *overshoot* menjadi terendah (`41,93%`) dan mempercepat penetapan (`T_s = 4,29 s`) dibanding Variasi 2. Pada pengujian konsistensi `N = 5`, posisi akhir sangat konsisten di `36,27 ± 0,08 cm` (`e_ss = 1,97% ± 0,21%`).

2. **Kompromi Desain (*Trade-off*) & Kesenjangan Simulasi terhadap *Hardware***
   - Pada *hardware* terlihat kompromi klasik: menaikkan $K_p$ dan $K_i$ memperkecil $e_{ss}$ (`1,74 → 0,65 cm`), tetapi menambah osilasi dan memperlambat $T_s$. Penambahan $K_d$ meredam *overshoot* (`236,24% → 41,93%`), namun pada sistem dengan *noise* sensor dan tunda filter, $K_d$ tidak dapat diperbesar berlebihan.
   - *Gain* *hardware* jauh lebih kecil secara nominal dibanding simulasi MATLAB (Bab 2.4) akibat perbedaan satuan (`%/mm` vs `%/cm`) dan sensitivitas tinggi kipas `San Ace` di sekitar titik kerja `91,0–92,0%`.

3. **Faktor Non-Idealitas *Hardware***
   - ***Dead-zone* lebar & daerah kerja sempit:** kendali PWM sisi-daya pada kipas *brushless* (`AOD4184`, `1000 Hz`) menghasilkan *dead-zone* hingga `91,0%`, sehingga seluruh kendali aktif berlangsung pada rentang sangat sempit (`88,5%–92,5%`). Pemakaian resolusi `12-bit` (`4096` langkah) menjadi kunci agar langkah koreksi PID tetap halus.
   - **Sensitivitas posisi sensor & turbulensi:** perubahan sudut sangat kecil pada `VL53L0X` di mulut tabung dapat menyebabkan sinar laser 25° mengenai dinding mika/lakban. Pemasangan dudukan kaku dan penahan bola terpisah di bawah sensor terbukti menstabilkan pembacaan sehingga seluruh pengujian `SKM_Data_Final` berjalan tanpa satu pun *failsafe*.
   - **Tunda filter & dinamika aktuator:** kombinasi Median 3 + EMA (`α = 0,40`) memperhalus *noise* tetapi memberi sedikit jeda fasa yang berkontribusi terhadap $M_p$ dan $T_s$ di atas target awal `3,0 s`.

---

# BAB 5. KESIMPULAN DAN SARAN

## 5.1 Kesimpulan

1. **Realisasi & Karakteristik *Open-Loop* (Tujuan 1):** Sistem kendali PID digital berbasis ESP32 DevKit V1, sensor VL53L0X (`50 ms / 20 Hz`, Median 3 + EMA `α = 0,40`), modul MOSFET AOD4184 (`GPIO 26`, PWM `1000 Hz`, `12-bit`), dan kipas 12 V Sanyo Denki San Ace `9GAX0412P3S006` telah direalisasikan dengan *dead-zone* hingga `91,0%` dan daerah kerja aktif `91,5%` (`+6,26 cm/s`) hingga `92,0%` (`+11,22 cm/s`), mendukung Hipotesis A (model integrator).
2. **Pencapaian Target Respons Transien (Tujuan 2):** Pada dataset final `SKM_Data_Final` (`N = 5`), rata-rata $e_{ss} = \mathbf{1{,}97\% \pm 0{,}21\%}$ (`+0,73 ± 0,08 cm`) sudah memenuhi batas toleransi `2%`, sementara $T_s = 4{,}51 \pm 1{,}41\text{ s}$ (Uji 1 mencapai `2,94 s`) dan $M_p = 36{,}38 \pm 11{,}14\%$ masih sedikit di atas target awal `3,0 s` dan `15%`.
3. **Korelasi *Gain* PID (Tujuan 3):** Pengendali P murni (`Kp = 0,0040`) menghasilkan *overshoot* terbesar (`236,24%`) dan `e_ss = +1,74 cm`; Variasi 2 (tanpa D) menekan `e_ss` ke `+0,65 cm` namun memperpanjang `T_s = 5,94 s`; sedangkan Variasi 3 (PID Optimal dengan `Kd = 0,0050`) memberikan kompromi terbaik dengan *overshoot* terendah (`41,93%`) dan `T_s = 4,29 s`.
4. **Konsistensi/*Repeatability* $N = 5$ (Tujuan 4):** Seluruh 5 pengujian berjalan utuh tanpa *failsafe* dengan konsistensi posisi akhir sangat tinggi (`y_ss = 36,27 cm`, $\sigma = \mathbf{0{,}08\text{ cm}}$ / `0,8 mm`; `e_ss = 1,97% ± 0,21%`).
5. **Ketahanan Gangguan (Tujuan 5):** Saat diberi gangguan penurunan *duty* ke `84,0%` selama `0,5 s`, sistem mengalami simpangan maksimum `11,37 cm` (`30,73%`) dan mampu kembali ke pita toleransi `2%` dengan *Recovery Time* **`4,29 detik`**.

## 5.2 Saran

1. **Perbaikan konstruksi mekanik tabung:** gunakan pipa akrilik bening kaku agar permukaan dalam tabung silindris sempurna serta pisahkan rangka penahan bola dari dudukan sensor `VL53L0X` agar tidak tergeser saat bola memantul ke atas.
2. **Peningkatan kontroler & driver:** gunakan kontrol PWM langsung pada pin kontrol kipas `25 kHz` (atau ganti `1N4007` dengan dioda *Schottky*) untuk memperlebar rentang kerja linear dari *dead-zone* `91%`, sehingga penalaan PID dapat menekan $M_p \le 15\%$ dan $T_s \le 3{,}0\text{ s}$.
3. **Optimasi filter & penjadwalan:** evaluasi pengurangan tunda filter (misalnya `α = 0,50–0,60` atau periode cuplik `33 ms`) dan terapkan *gain-scheduling* ringan di sekitar *setpoint* untuk mempercepat pemulihan gangguan.
4. **Pembaruan simulasi MATLAB:** masukkan parameter *dead-zone*, saturasi, dan tunda filter aktual ke model simulasi agar hasil MATLAB semakin mendekati perilaku perangkat keras.

---

# DAFTAR PUSTAKA

[1] K. Ogata, *Modern Control Engineering*, 5th ed. Upper Saddle River, NJ, USA: Prentice Hall, 2010.

[2] K. J. Åström and T. Hägglund, *PID Controllers: Theory, Design, and Tuning*, 2nd ed. Research Triangle Park, NC, USA: Instrument Society of America, 1995.

[3] J. G. Ziegler and N. B. Nichols, “Optimum settings for automatic controllers,” *Trans. ASME*, vol. 64, pp. 759–768, Nov. 1942.

[4] T. Tkáčik, M. Tkáčik, S. Jadlovská, and A. Jadlovská, “Design of aerodynamic ball levitation laboratory plant,” *Processes*, vol. 9, no. 11, Art. no. 1950, Nov. 2021, doi: 10.3390/pr9111950.

[5] STMicroelectronics, “VL53L0X: World smallest Time-of-Flight ranging and gesture detection sensor,” Datasheet DocID029104, Rev. 1, May 2016. [Online]. Available: https://www.st.com/en/imaging-and-photonics-solutions/vl53l0x.html. [Accessed: Dec. 30, 2026].

[6] Espressif Systems, “ESP32 Series Datasheet,” Technical Datasheet. [Online]. Available: https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf. [Accessed: Dec. 30, 2026].

[7] Alpha & Omega Semiconductor, “AOD4184A: 40V N-Channel MOSFET,” Datasheet. [Online]. Available: https://www.aosmd.com/res/datasheets/AOD4184A.pdf. [Accessed: Dec. 30, 2026].

---

# LAMPIRAN

**1. Repositori Kode Program** *(PID digital)*: https://github.com/nizhamnizu/skm-kelompok3-ball-tube

**2. Tautan Video Demonstrasi Alat:** [Tautan YouTube / Drive Video Pengujian Luring]

**3. Log Penggunaan Kecerdasan Buatan (Level 3 AI [*Editing*])**

| Tanggal | *Tool* AI | *Prompt* / Instruksi Penggunaan | Bagian Disunting | Verifikasi |
| --- | --- | --- | --- | --- |
| 29 Des 2026 | Gemini | *"Bantu rapikan tata bahasa, struktur kalimat, dan konsistensi format Markdown pada draf awal Bab 1–2 yang sudah kami susun."* | Subbab 1.1–1.3 & Bab 2 | Diperiksa ulang bersama kelompok & disesuaikan dengan spesifikasi alat nyata |
| 29 Des 2026 | Antigravity | *"Koreksi laporan kami dan cek ketidaksinkronan antara tabel simulasi, perhitungan rata-rata/standar deviasi, serta data pengujian CSV."* | Subbab 2.2, 2.4, 3.4, 4.1 | Diverifikasi terhadap log CSV eksperimen dan perhitungan kelompok |
| 29–30 Des 2026 | Antigravity | *"Buatkan skema wiring (Gambar 3.1) dan flowchart PID digital (Gambar 3.3) sesuai pinout GPIO 26, komponen, dan alur firmware kami."* | Subbab 3.1 (Gambar 3.1 & 3.3) | Dicek langsung terhadap *wiring* fisik alat dan kode `vl530x.ino` |
| 30 Des 2026 | Gemini & Antigravity | *"Bantu menyusun redaksi analisis kritis, kesimpulan, serta merapikan sitasi dan format draf berdasarkan data uji akhir kami (`SKM_Data_Final`)."* | Subbab 4.2, Bab 5, & Daftar Pustaka | Seluruh angka berasal dari pengujian luring kelompok; narasi ditinjau ulang |

> **Catatan:** Lampirkan juga tangkapan layar hasil eksekusi *prompt* AI di setiap baris pada tabel.
