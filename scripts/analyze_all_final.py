import csv
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = r'C:\Users\adity\Desktop\SKM_Data_Final'
D0 = 580.0
SP_TARGET = 210.0
R_SP = (D0 - SP_TARGET) / 10.0  # 37.0 cm


def load_csv(name):
    with open(os.path.join(OUT, name), newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


# 1. Gambar 3.4 — Open-Loop 5 Titik
duties = [10.0, 90.0, 91.0, 91.5, 92.0]
vels   = [0.0,  0.0,  0.0,  6.26, 11.22]  # cm/s naik dari 01_open_loop_5titik.csv

fig, ax = plt.subplots(figsize=(8, 4.5), dpi=150)
ax.plot(duties, vels, 'o-', linewidth=2, markersize=7, color='#1f77b4',
        label='Kecepatan naik bola (cm/s)')
ax.axvspan(0, 91.0, color='#ffcccc', alpha=0.3, label='Dead-zone (STATUS: 2 / diam di dasar)')
ax.axvspan(91.0, 92.3, color='#ccffcc', alpha=0.35, label='Daerah kerja aktif')
ax.set_title('Karakteristik Open-Loop (5 Titik Uji) — Duty PWM vs Kecepatan Naik',
             fontsize=12, fontweight='bold')
ax.set_xlabel('Duty Cycle PWM (%)')
ax.set_ylabel('Kecepatan Naik Bola (cm/s)')
ax.set_xlim(5, 93)
ax.grid(True, linestyle='--', alpha=0.5)
ax.legend(loc='upper left', fontsize=9)
plt.tight_layout()
plt.savefig(os.path.join(OUT, 'Gambar_3_4_Open_Loop_5Titik.png'))
plt.close()


# 2. Gambar 3.5 — Open-Loop Step Response (89.5% -> 91.8%)
ol = load_csv('02_open_loop_step_response.csv')
t_ol = np.array([float(r['t_ms']) / 1000.0 for r in ol])
d_ol = np.array([float(r['filt_mm']) for r in ol])
y_ol = (D0 - d_ol) / 10.0
u_ol = np.array([float(r['duty_pct']) for r in ol])

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.5, 6), sharex=True, dpi=150)
ax1.plot(t_ol, y_ol, linewidth=2, color='#d62728', label='Ketinggian bola y(t)')
ax1.set_ylabel('Ketinggian Bola (cm)')
ax1.set_title('Step Response Open-Loop (89,5% -> 91,8% -> OFF)',
              fontsize=12, fontweight='bold')
ax1.grid(True, linestyle='--', alpha=0.5)
ax1.legend(loc='best')

ax2.step(t_ol, u_ol, where='post', linewidth=2, color='#1f77b4', label='Duty PWM (%)')
ax2.set_xlabel('Waktu (s)')
ax2.set_ylabel('Duty PWM (%)')
ax2.grid(True, linestyle='--', alpha=0.5)
ax2.legend(loc='best')
plt.tight_layout()
plt.savefig(os.path.join(OUT, 'Gambar_3_5_Open_Loop_Step_Response.png'))
plt.close()


def calc_metrics(rows):
    sr = [r for r in rows if r['phase'] == 'step']
    t = np.array([float(r['t_ms']) / 1000.0 for r in sr])
    t = t - t[0]
    y = np.array([(D0 - float(r['filt_mm'])) / 10.0 for r in sr])
    y0 = float(y[0])
    y_ss = float(np.mean(y[-min(25, len(y)):]))
    dy = y_ss - y0
    if abs(dy) < 1e-3:
        dy = 1e-3

    def first_cross(frac):
        target = y0 + frac * dy
        for i in range(len(y)):
            if (dy > 0 and y[i] >= target) or (dy < 0 and y[i] <= target):
                return float(t[i])
        return float(t[-1])

    td = first_cross(0.5)
    tr = abs(first_cross(0.9) - first_cross(0.1))

    if dy >= 0:
        idx_p = int(np.argmax(y))
        y_peak = float(y[idx_p])
        mp = max(0.0, (y_peak - y_ss) / max(0.5, abs(y_ss - y0)) * 100.0)
    else:
        idx_p = int(np.argmin(y))
        y_peak = float(y[idx_p])
        mp = max(0.0, (y_ss - y_peak) / max(0.5, abs(y_ss - y0)) * 100.0)

    tp = float(t[idx_p])
    band = 0.02 * max(1.0, abs(y_ss))
    ts = float(t[-1])
    for i in range(len(y) - 1, -1, -1):
        if abs(y[i] - y_ss) > band:
            ts = float(t[min(i + 1, len(t) - 1)])
            break

    ess_cm = R_SP - y_ss
    ess_pct = abs(ess_cm) / R_SP * 100.0
    return dict(Td=td, Tr=tr, Tp=tp, Ts=ts, Mp=mp, ess_cm=ess_cm, ess_pct=ess_pct, y_ss=y_ss, t=t, y=y)


# 3. Gambar 3.6 — 3 Variasi PID
pid_files = [
    ('03_pid_var1_P.csv',       'Variasi 1 - Hanya P (Kp=0.004, Ki=0, Kd=0)',             '#ff7f0e'),
    ('04_pid_var2_Osilasi.csv', 'Variasi 2 - Osilasi (Kp=0.015, Ki=0.004, Kd=0)',         '#d62728'),
    ('05_pid_var3_Optimal.csv', 'Variasi 3 - PID Optimal (Kp=0.006, Ki=0.002, Kd=0.005)', '#2ca02c'),
]

print('=== BAB 3.3 — 3 VARIASI PID (sp = 210 mm / 37,0 cm) ===')
fig, ax = plt.subplots(figsize=(9, 5), dpi=150)
for fname, label, color in pid_files:
    rows = load_csv(fname)
    t_all = np.array([float(r['t_ms']) / 1000.0 for r in rows])
    y_all = np.array([(D0 - float(r['filt_mm'])) / 10.0 for r in rows])
    ax.plot(t_all, y_all, linewidth=1.8, color=color, label=label)
    m = calc_metrics(rows)
    print(f'{label}')
    print(f"  Td={m['Td']:.2f}s | Tr={m['Tr']:.2f}s | Tp={m['Tp']:.2f}s | Ts={m['Ts']:.2f}s | Mp={m['Mp']:.2f}% | y_ss={m['y_ss']:.2f}cm | ess={m['ess_cm']:+.2f}cm ({m['ess_pct']:.2f}%)")

ax.axhline(R_SP, color='black', linestyle='--', linewidth=1.2, label='Setpoint 210 mm (37,0 cm)')
ax.set_title('Perbandingan Step Response Hardware — 3 Variasi Tuning PID',
             fontsize=12, fontweight='bold')
ax.set_xlabel('Waktu (s)')
ax.set_ylabel('Ketinggian Bola (cm)')
ax.grid(True, linestyle='--', alpha=0.5)
ax.legend(loc='best', fontsize=8.5)
plt.tight_layout()
plt.savefig(os.path.join(OUT, 'Gambar_3_6_PID_Comparison.png'))
plt.close()


# 4. Gambar 3.6b — Detail PID Optimal + Duty PWM
opt = load_csv('05_pid_var3_Optimal.csv')
t_o = np.array([float(r['t_ms']) / 1000.0 for r in opt])
y_o = np.array([(D0 - float(r['filt_mm'])) / 10.0 for r in opt])
sp_o = np.array([(D0 - float(r['sp_mm'])) / 10.0 for r in opt])
u_o = np.array([float(r['duty_pct']) for r in opt])

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.5, 6), sharex=True, dpi=150)
ax1.plot(t_o, y_o, linewidth=2, color='#2ca02c', label='Ketinggian aktual y(t)')
ax1.plot(t_o, sp_o, 'k--', linewidth=1.4, label='Setpoint r(t)')
ax1.set_ylabel('Ketinggian Bola (cm)')
ax1.set_title('Respons PID Optimal (Kp=0,006 | Ki=0,002 | Kd=0,005 | bias=90,8%)',
              fontsize=12, fontweight='bold')
ax1.grid(True, linestyle='--', alpha=0.5)
ax1.legend(loc='best')

ax2.plot(t_o, u_o, linewidth=1.6, color='#1f77b4', label='Duty PWM (%)')
ax2.set_xlabel('Waktu (s)')
ax2.set_ylabel('Duty PWM (%)')
ax2.grid(True, linestyle='--', alpha=0.5)
ax2.legend(loc='best')
plt.tight_layout()
plt.savefig(os.path.join(OUT, 'Gambar_3_6b_PID_Optimal_Detail.png'))
plt.close()


# 5. Gambar 3.6c — Repeatability N=5
ts_l, mp_l, ep_l, ec_l, ys_l = [], [], [], [], []
fig, ax = plt.subplots(figsize=(9, 5), dpi=150)
print('\n=== BAB 3.4 — REPEATABILITY N=5 ===')
for i in range(1, 6):
    rows = load_csv(f'06_repeat_{i}.csv')
    m = calc_metrics(rows)
    ts_l.append(m['Ts']); mp_l.append(m['Mp']); ep_l.append(m['ess_pct']); ec_l.append(m['ess_cm']); ys_l.append(m['y_ss'])
    ax.plot(m['t'], m['y'], linewidth=1.6, label=f"Uji {i} (y_ss={m['y_ss']:.2f} cm)")
    print(f"  Uji {i}: Ts={m['Ts']:.2f}s | Mp={m['Mp']:.2f}% | ess={m['ess_pct']:.2f}% ({m['ess_cm']:+.2f} cm) | y_ss={m['y_ss']:.2f} cm")

print(f"  MEAN : Ts={np.mean(ts_l):.2f}s | Mp={np.mean(mp_l):.2f}% | ess={np.mean(ep_l):.2f}% ({np.mean(ec_l):+.2f} cm) | y_ss={np.mean(ys_l):.2f} cm")
print(f"  STD  : Ts={np.std(ts_l, ddof=1):.2f}s | Mp={np.std(mp_l, ddof=1):.2f}% | ess={np.std(ep_l, ddof=1):.2f}% ({np.std(ec_l, ddof=1):.2f} cm) | y_ss={np.std(ys_l, ddof=1):.2f} cm")

ax.axhline(R_SP, color='black', linestyle='--', linewidth=1.3, label='Setpoint (37,0 cm)')
ax.set_title('Uji Konsistensi (Repeatability N = 5) — PID Optimal', fontsize=12, fontweight='bold')
ax.set_xlabel('Waktu sejak step (s)')
ax.set_ylabel('Ketinggian Bola (cm)')
ax.grid(True, linestyle='--', alpha=0.5)
ax.legend(loc='best', fontsize=8.5)
plt.tight_layout()
plt.savefig(os.path.join(OUT, 'Gambar_3_6c_Repeatability_N5.png'))
plt.close()


# 6. Gambar 3.7 — Disturbance Rejection
dist = load_csv('07_disturbance_rejection.csv')
t_d = np.array([float(r['t_ms']) / 1000.0 for r in dist])
y_d = np.array([(D0 - float(r['filt_mm'])) / 10.0 for r in dist])
sp_d = np.array([(D0 - float(r['sp_mm'])) / 10.0 for r in dist])
u_d = np.array([float(r['duty_pct']) for r in dist])
phases = [r['phase'] for r in dist]

idx_dist = next((i for i, p in enumerate(phases) if p == 'disturb'), 0)
t_dist_start = float(t_d[idx_dist])
d_tail_y = y_d[idx_dist:]
d_tail_t = t_d[idx_dist:] - t_dist_start

dev_cm = np.abs(d_tail_y - R_SP)
max_dev_cm = float(np.max(dev_cm))
max_dev_pct = max_dev_cm / R_SP * 100.0

band_2 = 0.02 * R_SP
rec_time = float(d_tail_t[-1])
for i in range(len(d_tail_y) - 1, -1, -1):
    if abs(d_tail_y[i] - R_SP) > band_2:
        rec_time = float(d_tail_t[min(i + 1, len(d_tail_t) - 1)])
        break

print('\n=== BAB 3.5 — DISTURBANCE REJECTION ===')
print(f'  t_disturb = {t_dist_start:.2f} s')
print(f'  Max deviation = {max_dev_cm:.2f} cm ({max_dev_pct:.2f}% dari setpoint {R_SP:.1f} cm)')
print(f'  Recovery Time (pita 2%) = {rec_time:.2f} s')

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.8, 6), sharex=True, dpi=150)
ax1.plot(t_d, y_d, linewidth=2, color='#2ca02c', label='Ketinggian bola y(t)')
ax1.plot(t_d, sp_d, 'k--', linewidth=1.3, label='Setpoint r(t)')
ax1.axvline(t_dist_start, color='#d62728', linestyle=':', linewidth=1.8, label='Gangguan (duty 84%, 0,5 s)')
ax1.set_ylabel('Ketinggian Bola (cm)')
ax1.set_title('Uji Ketahanan Gangguan (Disturbance Rejection) — PID Optimal', fontsize=12, fontweight='bold')
ax1.grid(True, linestyle='--', alpha=0.5)
ax1.legend(loc='best', fontsize=8.5)

ax2.plot(t_d, u_d, linewidth=1.5, color='#1f77b4', label='Duty PWM (%)')
ax2.axvline(t_dist_start, color='#d62728', linestyle=':', linewidth=1.5)
ax2.set_xlabel('Waktu (s)')
ax2.set_ylabel('Duty PWM (%)')
ax2.grid(True, linestyle='--', alpha=0.5)
ax2.legend(loc='best', fontsize=8.5)
plt.tight_layout()
plt.savefig(os.path.join(OUT, 'Gambar_3_7_Disturbance_Rejection.png'))
plt.close()

print('\nALL 6 PLOTS SAVED IN:', OUT)
