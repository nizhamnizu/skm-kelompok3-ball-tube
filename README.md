# Ball & Tube Levitation — PID Digital ESP32 (Kelompok 3, SKM)

Repositori kode program, data eksperimen, dan grafik hasil pengujian proyek tugas besar **Sistem Kendali dan Mekanika (ACK3AAB3)** — Kelas **TK-48-06**, **Kelompok 3**.

## Perangkat Keras Utama
- **Mikrokontroler:** ESP32 DevKit V1
- **Sensor Feedback:** VL53L0X (Time-of-Flight, I2C `SDA=GPIO21`, `SCL=GPIO22`, periode baca `50 ms`, filter Median 3 + EMA `α=0.40`)
- **Driver MOSFET:** AOD4184A (`TRIG/PWM = GPIO26`, frekuensi `1000 Hz`, resolusi `12-bit / 0–4095`)
- **Aktuator:** Kipas DC 12 V Sanyo Denki San Ace `9GAX0412P3S006` (`40×40×28 mm`, `1.3 A`)
- **Catu Daya & Proteksi:** Adaptor 12 V 2 A, dioda flyback `1N4007`, kapasitor dekupling `220 µF / 25 V`

## Struktur Repositori
- `firmware/vl530x.ino` — Firmware PID digital ESP32 + perintah Serial Monitor (`115200 baud`, `Newline`) + mode logging CSV
- `data/` — Data mentah CSV & log Serial Monitor hasil pengujian final (30 Desember 2026)
  - `01_open_loop_5titik.csv` & `01_open_loop_5titik_log.txt` — Sapuan *open-loop* 5 titik (`10%`, `90%`, `91%`, `91.5%`, `92%`)
  - `02_open_loop_step_response.csv` — *Step response open-loop* (`89.5% → 91.8%`)
  - `03_pid_var1_P.csv`, `04_pid_var2_Osilasi.csv`, `05_pid_var3_Optimal.csv` — 3 variasi *tuning* PID (`sp = 210 mm / 37.0 cm`)
  - `06_repeat_1.csv` s.d. `06_repeat_5.csv` — Uji konsistensi (*repeatability*, `N = 5`)
  - `07_disturbance_rejection.csv` — Uji ketahanan gangguan (`duty 84.0%`, `0.5 s`)
- `plots/` — 6 grafik hasil analisis (`Gambar_3_4` s.d. `Gambar_3_7`)
- `scripts/analyze_all_final.py` — Skrip Python untuk menghitung metrik transien (`Td, Tr, Tp, Ts, Mp, ess, μ, σ, Recovery Time`) dan membuat grafik
- `Laporan_SKM_Kelompok3_FINAL_30Des.md` — Draf laporan yang sudah disinkronkan dengan data final

## Cara Menjalankan Skrip Analisis
```bash
pip install numpy matplotlib
python scripts/analyze_all_final.py
```

## Ringkasan Hasil Pengujian Final (`SKM_Data_Final`, `sp = 37,0 cm`)
- **Variasi 1 (Hanya P):** `Kp=0.004`, `ess = +1.74 cm (4.70%)`, `Mp = 236.24%`
- **Variasi 2 (Osilasi):** `Kp=0.015, Ki=0.004`, `ess = +0.65 cm (1.76%)`, `Ts = 5.94 s`, `Mp = 50.60%`
- **Variasi 3 (PID Optimal):** `Kp=0.006, Ki=0.002, Kd=0.005`, `ess = +1.04 cm (2.80%)`, `Ts = 4.29 s`, `Mp = 41.93%`
- **Repeatability (`N = 5`):** `y_ss = 36.27 ± 0.08 cm`, `ess = 1.97% ± 0.21%` (`+0.73 ± 0.08 cm`)
- **Disturbance Rejection:** simpangan maks `11.37 cm (30.73%)`, *Recovery Time* (pita 2%) = `4.29 s`
