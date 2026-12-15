"""12/15 真實視覺飛測報告圖.
用法: python plot1215.py FLIGHT_CSV CAR_BIN RUNS_CSV OUT_DIR"""
import sys, math, os
import numpy as np
import pandas as pd
sys.path.insert(0, '/home/user/x-wing_vision_flight')
sys.path.insert(0, '/home/user/x-wing_vision_flight/xwing_plot')
from xwing_plot_target_gps import read_bin_gps, car_ned
from vision_guidance import camera_from_ned
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

CSV, BIN, RUNS, OUT = sys.argv[1:5]
plt.rcParams['font.family'] = ['WenQuanYi Zen Hei']
plt.rcParams['axes.unicode_minus'] = False
SURF, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e4e3df'
C1, C2 = '#2a78d6', '#eb6834'
PH = '#e9f0fa'


def style(ax):
    ax.set_facecolor(SURF)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    for sp in ('left', 'bottom'):
        ax.spines[sp].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)


LAT0, LON0 = 23.7276618, 120.379874
d = pd.read_csv(CSV, low_memory=False, usecols=[
    't', 'gps_unix', 'run', 'mode', 'ac_n', 'ac_e', 'agl', 'yaw_deg', 'vis_valid', 'vis_new',
    'vis_tgt_cx', 'vis_tgt_cy', 'vis_cx', 'vis_cy', 'vis_fx', 'vis_fy', 'vis_gimbal_pitch',
    'vis_gimbal_roll', 'vis_img_w', 'vis_img_h'])
g = read_bin_gps(BIN)
cn, ce = car_ned(g, LAT0, LON0)
T = pd.read_csv(RUNS)
runs = [1, 2, 3, 4]


def seg(r):
    s = d[d.run == r].sort_values('t')
    t0 = s[s['mode'] == 'SEARCH'].t.iloc[0]
    tp = s[s['mode'] == 'PRE_DIVE'].t.iloc[0]
    tpo = s[s['mode'] == 'PULLOUT'].t.iloc[0]
    return s, t0, tp, tpo


# ── 圖 1: KPI ──────────────────────────────────────────────
fig, axs = plt.subplots(2, 4, figsize=(16, 8.2), facecolor=SURF,
                        gridspec_kw=dict(hspace=0.42, wspace=0.22))
for j, r in enumerate(runs):
    s, t0, tp, tpo = seg(r)
    U0 = float(np.interp(t0, s.t, s.gps_unix))
    a = axs[0, j]; style(a)
    w = (g['gps_unix'] > U0 - 12) & (g['gps_unix'] < U0 + 30)
    a.axvspan(tp - t0, tpo - t0, color=PH, lw=0)
    a.plot(g['gps_unix'][w] - U0, g['Spd'][w] * 3.6, color=C1, lw=2)
    a.axhline(36, color=INK2, lw=1, ls='--')
    a.set_ylim(-2, 58); a.set_xlim(-12, 30)
    a.set_title(f'第 {r} 趟', loc='left', color=INK, fontsize=11)
    a.text((tp + tpo) / 2 - t0, 53, '推頭→拉平', ha='center', color=INK2, fontsize=9)
    vmin = T[T.run == r].car_vmin_dive.iloc[0] * 3.6
    a.text(-11, 50, f'俯衝中最低\n{vmin:.0f} km/h', ha='left', va='top', color=INK, fontsize=9)
    a.set_xlabel('切 GUIDED 後 (s)', color=INK2)
    if j == 0:
        a.set_ylabel('車速 (km/h)', color=INK2)
        a.text(-11, 38, '計畫 36', ha='left', color=INK2, fontsize=9)
    b = axs[1, j]; style(b)
    q = s[(s.t >= tp) & (s.t < tpo)]
    fx, fy = q.vis_fx.median(), q.vis_fy.median()
    ex = math.degrees(math.atan(q.vis_img_w.median() / 2 / fx))
    ey = math.degrees(math.atan(q.vis_img_h.median() / 2 / fy))
    b.add_patch(Rectangle((-ex, -ey), 2 * ex, 2 * ey, fill=False, ec=INK, lw=1.5))
    # 真車投影 (回報雲台角 + 機頭航向)
    tx, ty = [], []
    for _, row in q.iloc[::3].iterrows():
        n = np.interp(row.gps_unix, g['gps_unix'], cn); e = np.interp(row.gps_unix, g['gps_unix'], ce)
        c = camera_from_ned(row.vis_gimbal_pitch, row.vis_gimbal_roll, row.yaw_deg) @ \
            np.array([n - row.ac_n, e - row.ac_e, row.agl])
        if c[2] > 0:
            tx.append(math.degrees(math.atan(c[0] / c[2]))); ty.append(math.degrees(math.atan(c[1] / c[2])))
    b.scatter(tx, ty, s=10, color=C2, alpha=0.6, lw=0, label='真車 (車子 GPS)')
    k = q[(q.vis_valid == 1)]
    b.scatter(np.degrees(np.arctan((k.vis_tgt_cx - k.vis_cx) / k.vis_fx)),
              np.degrees(np.arctan((k.vis_tgt_cy - k.vis_cy) / k.vis_fy)),
              s=10, color=C1, alpha=0.6, lw=0, label='YOLO 偵測')
    b.set_xlim(-32, 32); b.set_ylim(20, -20)
    b.set_aspect('equal')
    b.set_xlabel('左 ←  畫面位置 (°)  → 右', color=INK2)
    if j == 0:
        b.set_ylabel('上 ←  (°)  → 下', color=INK2)
    rr = T[T.run == r].iloc[0]
    b.set_title(f'俯衝偵測 {rr.det_rate:.0f}%，最長斷 {rr.gap_max:.1f} s', loc='left', color=INK, fontsize=10)
    if j == 3:
        b.legend(frameon=False, fontsize=9, labelcolor=INK, loc='upper left', bbox_to_anchor=(0.0, -0.22), ncol=2, markerscale=2)
fig.suptitle('KPI：上排 = 俯衝時車子有沒有在動 (藍底 = 推頭到拉平)；下排 = 俯衝時車子在雲台畫面哪裡 (黑框 = 畫面邊緣)',
             x=0.04, ha='left', color=INK, fontsize=13)
fig.savefig(os.path.join(OUT, 'kpi_dive.png'), dpi=150, facecolor=SURF, bbox_inches='tight')

# ── 圖 2: 時機 + 落點 ──────────────────────────────────────
fig, (a, b) = plt.subplots(1, 2, figsize=(14, 5.6), facecolor=SURF,
                           gridspec_kw=dict(wspace=0.25, width_ratios=[1.35, 1]))
style(a)
y = np.arange(4)[::-1]
for i, r in enumerate(runs):
    rr = T[T.run == r].iloc[0]
    yy = y[i]
    a.plot([rr.car_wp4_at_guided, rr.car_stop_wp4], [yy, yy], color=GRID, lw=6, solid_capstyle='round')
    a.scatter([rr.car_wp4_at_guided], [yy], s=60, color=INK2, zorder=3)
    a.scatter([rr.car_wp4_at_push], [yy], s=70, color=C1, zorder=3)
    a.scatter([rr.car_wp4_at_po], [yy], s=70, color=C2, zorder=3)
    a.scatter([rr.car_stop_wp4], [yy], s=60, marker='s', color=INK, zorder=3)
    a.text(rr.car_wp4_at_push, yy + 0.22, f'+{rr.t_push:.1f}s', ha='center', color=C1, fontsize=9)
    a.text(rr.car_wp4_at_po, yy + 0.22, f'+{rr.t_po:.1f}s', ha='center', color=C2, fontsize=9)
a.axvline(0, color=INK2, lw=1, ls='--'); a.text(1, 3.6, 'WP4', color=INK2, fontsize=9)
a.axvline(-40, color=INK2, lw=1, ls=':'); a.text(-39, 3.6, '虛擬起點', color=INK2, fontsize=9)
a.set_yticks(y); a.set_yticklabels([f'第 {r} 趟' for r in runs])
a.set_ylim(-0.6, 3.9); a.set_xlim(-100, 165)
a.set_xlabel('車子在 WP4 北方幾 m (負 = 南方)', color=INK2)
a.set_title('車子在哪裡 (上面數字 = 切 GUIDED 後幾秒)', loc='left', color=INK, fontsize=11)
for lab, col in (('切 GUIDED', INK2), ('推頭', C1), ('拉平', C2)):
    a.scatter([], [], s=50, color=col, label=lab)
a.scatter([], [], s=50, color=INK, marker='s', label='停車 (路口)')
a.legend(frameon=False, fontsize=9, labelcolor=INK, loc='lower right', ncol=2)
style(b)
b.axhline(0, color=INK2, lw=0.8); b.axvline(0, color=INK2, lw=0.8)
for i, r in enumerate(runs):
    rr = T[T.run == r].iloc[0]
    b.scatter(rr.miss_true_cross, rr.miss_true_along, s=80, color=C1, zorder=3)
    b.text(rr.miss_true_cross + 3, rr.miss_true_along + 2, f'第{r}趟 {rr.miss_true:.0f} m', color=INK, fontsize=9)
b.scatter([0], [0], s=120, marker='s', color=C2, zorder=3)
b.text(3, -8, '真車', color=C2, fontsize=10)
b.set_xlim(-30, 70); b.set_ylim(-100, 25)
b.set_aspect('equal')
b.set_xlabel('西 ←  落點相對真車 (m)  → 東', color=INK2)
b.set_ylabel('南 (偏短) ←  → 北 (偏長)', color=INK2)
b.set_title('拉平那一刻沿速度直線外插的落點', loc='left', color=INK, fontsize=11)
fig.suptitle('時機與落點 (車子 GPS)', x=0.04, ha='left', color=INK, fontsize=13)
fig.savefig(os.path.join(OUT, 'timing_miss.png'), dpi=150, facecolor=SURF, bbox_inches='tight')

# ── 圖 3: 雲台偵測 − 真車 (角度) ─────────────────────────────
fig, axs = plt.subplots(2, 4, figsize=(16, 6.6), sharex=True, facecolor=SURF,
                        gridspec_kw=dict(hspace=0.25, wspace=0.18))
for j, r in enumerate(runs):
    s, t0, tp, tpo = seg(r)
    q = s[(s.t >= t0) & (s.t < tpo) & (s.vis_valid == 1) & (s.vis_new == 1)]
    tt, dx, dy, tf, dxf = [], [], [], [], []
    y_lock = s[s.t >= tp + 0.3].yaw_deg.iloc[0]
    for _, row in q.iterrows():
        if row.t >= tp + 0.3:
            n = np.interp(row.gps_unix, g['gps_unix'], cn); e = np.interp(row.gps_unix, g['gps_unix'], ce)
            c2 = camera_from_ned(row.vis_gimbal_pitch, row.vis_gimbal_roll, y_lock) @ \
                np.array([n - row.ac_n, e - row.ac_e, row.agl])
            tf.append(row.t - t0)
            dxf.append(math.degrees(math.atan((row.vis_tgt_cx - row.vis_cx) / row.vis_fx)) - math.degrees(math.atan(c2[0] / c2[2])))
        n = np.interp(row.gps_unix, g['gps_unix'], cn); e = np.interp(row.gps_unix, g['gps_unix'], ce)
        c = camera_from_ned(row.vis_gimbal_pitch, row.vis_gimbal_roll, row.yaw_deg) @ \
            np.array([n - row.ac_n, e - row.ac_e, row.agl])
        if c[2] <= 0:
            continue
        tt.append(row.t - t0)
        dx.append(math.degrees(math.atan((row.vis_tgt_cx - row.vis_cx) / row.vis_fx)) - math.degrees(math.atan(c[0] / c[2])))
        dy.append(math.degrees(math.atan((row.vis_tgt_cy - row.vis_cy) / row.vis_fy)) - math.degrees(math.atan(c[1] / c[2])))
    for k, (vals, lab) in enumerate(((dx, '左右 (+ = 偵測在真車右邊)'), (dy, '上下 (+ = 偵測在真車下面)'))):
        ax = axs[k, j]; style(ax)
        ax.axvspan(tp - t0, tpo - t0, color=PH, lw=0)
        ax.axhline(0, color=INK2, lw=0.8)
        ax.scatter(tt, vals, s=6, color=C1 if k == 0 else C2, alpha=0.6, lw=0,
                   label='程式的假設：雲台跟著機頭轉')
        if k == 0:
            ax.scatter(tf, dxf, s=6, color=INK2, alpha=0.6, lw=0, label='假設：推頭後雲台左右不動')
            if j == 3:
                ax.legend(frameon=False, fontsize=9, labelcolor=INK, loc='lower right', markerscale=2)
        ax.set_ylim(-12, 12)
        if j == 0:
            ax.set_ylabel(lab + ' (°)', color=INK2, fontsize=9)
        if k == 0:
            ax.set_title(f'第 {r} 趟', loc='left', color=INK, fontsize=11)
            ax.text((tp + tpo) / 2 - t0, 10, '推頭→拉平', ha='center', color=INK2, fontsize=9)
        else:
            ax.set_xlabel('切 GUIDED 後 (s)', color=INK2)
fig.suptitle('雲台偵測 減 真車：俯衝中左右偏差跟著機頭右轉一路爬升；改成「雲台左右固定」來算 (灰) 就平了 → 鎖定時雲台沒跟機頭轉',
             x=0.04, ha='left', color=INK, fontsize=13)
fig.savefig(os.path.join(OUT, 'gimbal_vs_car.png'), dpi=150, facecolor=SURF, bbox_inches='tight')
print('ok')
