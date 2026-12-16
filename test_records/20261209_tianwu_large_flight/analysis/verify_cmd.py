"""真實視覺控制: 命令大小與方向逐層驗證.

第 1 層 (程式, 合成): 把「已知位置」的車 → 產生雲台封包 → measure() → 控制像素
        → DivePID → 方向舵 (bridge 限幅 + yaw 欄位) / pitch 命令, 對照公式.
第 2 層 (實飛): 我們送的命令 → 飛控收到 → 舵面 / 機體反應方向.
        11/18 (正常模式, 有送舵) 與 12/09 (legacy, 只有 pitch).
用法: python verify_cmd.py REPO CSV_1118 CSV_1209 OUT_PNG
"""
import math
import sys

import numpy as np
import pandas as pd

REPO = sys.argv[1]
sys.path.insert(0, REPO)

from xwing_vision_config import XwingVisionConfig            # noqa: E402
from xwing_vision_common import build_gcfg, control_camera, apply_bridge_cfg  # noqa: E402
from dive_guidance import DivePID, wrap_deg                   # noqa: E402
from vision_guidance import measure, camera_from_ned          # noqa: E402
from gimbal_pid_compensation import reference_matrix          # noqa: E402
import attitude_bridge as AB                                  # noqa: E402

cfg = XwingVisionConfig()
gcfg = build_gcfg(cfg, True, cfg.PREDIVE_DIST_M if hasattr(cfg, 'PREDIVE_DIST_M') else 416.0)
ctrl = control_camera(cfg, gcfg)
FX, FY, CX, CY, TILT = ctrl
U_SP, V_SP = CX, CY + gcfg.DIVE_AIM_V_OFFSET_PX

bcfg = apply_bridge_cfg(AB.AttitudeBridgeConfig(), cfg)
br = object.__new__(AB.ArduPilotAttitudeBridge)
br.cfg = bcfg
br._warned_no_roll = False
br._yaw_sent = None
br._rudder_sent_deg = 0.0


def fc_rudder_from_field(sent):
    """飛控抽到 = OFFSET + SIGN × 送出 (wrap ±180), 夾 ±45 (= 滿舵)."""
    y = bcfg.YAW_FIELD_OFFSET_DEG + bcfg.YAW_FIELD_SIGN * sent
    y = (y + 180.0) % 360.0 - 180.0
    return max(-45.0, min(45.0, y))


def gimbal_packet(ray_ned, g_pitch, ac_yaw, fx=1766.0, cx=960.0, cy=540.0):
    """對地穩定雲台 (pitch=g_pitch, roll 0, 朝機頭) 拍到 ray_ned 方向的目標 → 封包."""
    c = camera_from_ned(g_pitch, 0.0, ac_yaw) @ ray_ned
    assert c[2] > 0
    return {'fx': fx, 'fy': fx, 'cx': cx, 'cy': cy,
            'target_cx': cx + fx * c[0] / c[2], 'target_cy': cy + fx * c[1] / c[2],
            'pitch': g_pitch, 'roll': 0.0, 'yaw': float('nan')}


def run_case(du, dv, ac_pitch=-30.0, ac_yaw=10.0, g_pitch=-34.0, roll=0.0,
             agl=200.0, hold_s=1.0, dt=0.02):
    """目標在控制相機中心 右 du°、下 dv° (角度). 開迴路 (飛機不動) 跑 hold_s 秒."""
    course = ac_yaw
    c = np.array([math.tan(math.radians(du)), math.tan(math.radians(dv)), 1.0])
    ray = reference_matrix(ac_pitch, course, TILT).T @ c
    ray /= np.linalg.norm(ray)
    pkt = gimbal_packet(ray, g_pitch, ac_yaw)
    m = measure(pkt, (roll, ac_pitch, ac_yaw, course), agl, cfg, ctrl)
    pid = DivePID(gcfg)
    pid.reset(ac_pitch, ac_yaw)
    out = []
    for k in range(int(round(hold_s / dt)) + 1):
        pc, hc = pid.update(m['comp_u'], m['comp_v'], U_SP, V_SP, True, ac_pitch, ac_yaw, dt)
        dpsi = pid.info['dpsi']
        rud = br._limit_rudder(bcfg.K_LAT_TO_RUDDER * dpsi, 30.0, roll)
        br._rudder_sent_deg = rud                     # 不經 slew, 看穩態值
        fc_rud = fc_rudder_from_field(br._rudder_to_yaw_field(rud))
        out.append(dict(t=k * dt, e_u=pid.info['u_err_deg'], e_v=pid.info['v_err_deg'],
                        dpsi=dpsi, dtheta=pid.info['dtheta'], pitch_cmd=pc,
                        hdg_cmd=hc, rud=rud, fc_rud=fc_rud))
    return m, out


# ── 第 1 層 ────────────────────────────────────────────────────────
print('=== 第 1 層: 合成目標 → 命令 (開迴路, 第一拍) ===')
print(f'控制相機 FX {FX:.1f} FY {FY:.1f}  setpoint ({U_SP:.1f},{V_SP:.1f})')
print(f'PID_LAT Kp {gcfg.PID_LAT_KP} Ki {gcfg.PID_LAT_KI}   PID_LON Kp {gcfg.PID_LON_KP} '
      f'Ki {gcfg.PID_LON_KI} Kd {gcfg.PID_LON_KD}   K_lat→舵 {bcfg.K_LAT_TO_RUDDER} '
      f'舵限 {bcfg.RUDDER_LIMIT_DEG}  Δθ限 {gcfg.PID_LON_OUT_LIMIT_DEG}')
rows = []
cases = [(3, 0), (-3, 0), (0, 3), (0, -3), (3, 3), (-3, -3), (1, 0), (0, 1),
         (10, 0), (0, 10), (0, 20)]
fails = 0
for du, dv in cases:
    m, o = run_case(du, dv)
    f, l = o[0], o[-1]
    exp_rud = bcfg.K_LAT_TO_RUDDER * gcfg.PID_LAT_KP * du
    exp_dth = -gcfg.PID_LON_KP * dv
    sg = lambda x: 0 if abs(x) < 1e-6 else (1 if x > 0 else -1)
    ok_dir = (sg(f['fc_rud']) == sg(du)) and (sg(f['dtheta']) == -sg(dv))
    ok_mag = abs(f['fc_rud'] - exp_rud) < 0.05 * abs(exp_rud) + 0.05 and \
        abs(f['dtheta'] - max(-gcfg.PID_LON_OUT_LIMIT_DEG, min(gcfg.PID_LON_OUT_LIMIT_DEG, exp_dth))) \
        < 0.05 * abs(exp_dth) + 0.05
    fails += (not ok_dir) + (not ok_mag)
    rows.append(dict(du=du, dv=dv, comp_u=m['comp_u'], comp_v=m['comp_v'],
                     e_u=f['e_u'], e_v=f['e_v'], fc_rud0=f['fc_rud'], exp_rud=exp_rud,
                     dth0=f['dtheta'], exp_dth=exp_dth, fc_rud1s=l['fc_rud'], dth1s=l['dtheta'],
                     dir_ok=ok_dir, mag_ok=ok_mag))
T1 = pd.DataFrame(rows)
with pd.option_context('display.width', 200, 'display.float_format', '{:.2f}'.format):
    print(T1.to_string(index=False))

# 雲台角度 / 機頭航向 / roll 不同 → 控制像素必須一樣 (只看幾何)
print('\n雲台角度、航向跨 0°、roll 改變 → 控制像素應不變 (目標 右3° 下3°)')
inv = []
for gp in (-25.0, -34.0, -45.0):
    for yaw in (10.0, 359.0, 1.0):
        for roll in (0.0, 10.0, -10.0):
            m, o = run_case(3, 3, g_pitch=gp, ac_yaw=yaw, roll=roll, hold_s=0)
            inv.append((gp, yaw, roll, m['comp_u'], m['comp_v'], o[0]['fc_rud'], o[0]['dtheta']))
inv = np.array(inv)
print(f'  comp_u {inv[:,3].min():.2f}~{inv[:,3].max():.2f}  comp_v {inv[:,4].min():.2f}~{inv[:,4].max():.2f}'
      f'  舵 {inv[:,5].min():.3f}~{inv[:,5].max():.3f}  Δθ {inv[:,6].min():.3f}~{inv[:,6].max():.3f}')
if np.ptp(inv[:, 3]) > 0.5 or np.ptp(inv[:, 4]) > 0.5:
    fails += 1

# 掃描 (畫圖用): 第一拍 vs 1 秒後 (含積分)
sweep_u = np.linspace(-25, 25, 51)
sweep_v = np.linspace(-15, 15, 31)
SU = np.array([[run_case(x, 0, hold_s=1.0)[1][i]['fc_rud'] for i in (0, -1)] for x in sweep_u])
SV = np.array([[run_case(0, x, hold_s=1.0)[1][i]['dtheta'] for i in (0, -1)] for x in sweep_v])
print(f'\n第 1 層結果: {"全部通過" if fails == 0 else f"{fails} 項不符"}')

# ── 第 2 層 ────────────────────────────────────────────────────────
print('\n=== 第 2 層: 實飛 — 送出的命令 vs 飛控 / 機體 ===')


def load(p):
    d = pd.read_csv(p, low_memory=False)
    return d[d['mode'] == 'DIVE'].copy()


d18 = load(sys.argv[2])
d09 = load(sys.argv[3])


def lagged_corr(x, y, max_lag=25):
    best = (0, -2)
    for L in range(0, max_lag + 1):
        a, b = x[:len(x) - L], y[L:]
        if len(a) > 20 and np.std(a) > 0 and np.std(b) > 0:
            r = np.corrcoef(a, b)[0, 1]
            if r > best[1]:
                best = (L, r)
    return best


stat = []
for name, d in (('11/18', d18), ('12/09', d09)):
    for r, s in d.groupby('run'):
        s = s.sort_values('t')
        dp = (s.fc_nav_pitch_deg - s.pitch_cmd).abs()
        row = dict(day=name, run=int(r), n=len(s),
                   pitch_cmd_min=s.pitch_cmd.min(), pitch_cmd_max=s.pitch_cmd.max(),
                   fc_minus_cmd_mean=(s.fc_nav_pitch_deg - s.pitch_cmd).mean(),
                   fc_minus_cmd_max=dp.max(),
                   legacy=int(s.lateral_fallback.max()), mask=int(s.brg_mask.median()))
        # 控制律方向 (同一套程式, 虛擬目標輸入): u 誤差 → dpsi, v 誤差 → dtheta
        row['corr_u_dpsi'] = np.corrcoef(s.pid_u_err_deg, s.pid_dpsi_deg)[0, 1]
        row['corr_v_dth'] = np.corrcoef(s.pid_v_err_deg, s.pid_dtheta_deg)[0, 1]
        if row['legacy'] == 0:
            rud = s.rudder_sent_deg.to_numpy()
            surf = ((s.rcout3 - s.rcout2) / 2.0).to_numpy()     # V 尾差動 (μs)
            rate = s.r_dps.to_numpy()
            row['corr_rud_surf'] = np.corrcoef(rud, surf)[0, 1]
            row['slope_us_per_deg'] = np.polyfit(rud, surf, 1)[0]
            L, rr = lagged_corr(rud, rate)
            row['corr_rud_yawrate'] = rr
            row['lag_s'] = L * float(np.median(np.diff(s.t)))
            # 閉迴路: 打右舵 → 機頭右轉 → 目標往畫面左 → u 誤差變小 (du/dt < 0)
            du = np.gradient(s.pid_u_err_deg.to_numpy(), s.t.to_numpy())
            Lb, rb = lagged_corr(rud, -du)
            row['corr_rud_minus_du'] = rb
        stat.append(row)
T2 = pd.DataFrame(stat)
with pd.option_context('display.width', 250, 'display.float_format', '{:.2f}'.format):
    print(T2.to_string(index=False))

T1.to_csv(sys.argv[4].replace('.png', '_layer1.csv'), index=False)
T2.to_csv(sys.argv[4].replace('.png', '_layer2.csv'), index=False)

# ── 圖 ────────────────────────────────────────────────────────────
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams['font.family'] = ['WenQuanYi Zen Hei']
plt.rcParams['axes.unicode_minus'] = False
SURF, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e4e3df'
C1, C2 = '#2a78d6', '#eb6834'


def style(ax):
    ax.set_facecolor(SURF)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    for sp in ('left', 'bottom'):
        ax.spines[sp].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.axhline(0, color=INK2, lw=0.8)
    ax.axvline(0, color=INK2, lw=0.8)


fig, axs = plt.subplots(2, 2, figsize=(13, 9.4), facecolor=SURF,
                        gridspec_kw=dict(hspace=0.42, wspace=0.22))
# A: 左右
a = axs[0, 0]; style(a)
a.plot(sweep_u, SU[:, 0], color=C1, lw=2, label='第一拍 (比例項)')
a.plot(sweep_u, SU[:, 1], color=C2, lw=2, label='目標停著不動 1 秒後 (加積分)')
a.set_xlabel('目標偏離畫面中心 (°)   左 ←  → 右', color=INK2)
a.set_ylabel('飛控收到的方向舵 (°)   左 ←  → 右', color=INK2)
a.set_title('A  左右: 目標在右 → 打右舵, 每 1° 打 1°', loc='left', color=INK, fontsize=11)
a.text(14, -13, '畫面邊緣 ±27.6°\n舵限 ±30° 用不到', color=INK2, fontsize=9)
a.legend(frameon=False, fontsize=9, labelcolor=INK, loc='upper left')
# B: 上下
b = axs[0, 1]; style(b)
b.plot(sweep_v, SV[:, 0], color=C1, lw=2, label='第一拍 (比例項)')
b.plot(sweep_v, SV[:, 1], color=C2, lw=2, label='目標停著不動 1 秒後 (加積分)')
b.set_xlabel('目標偏離畫面中心 (°)   上 ←  → 下', color=INK2)
b.set_ylabel('pitch 命令減目前 pitch (°)   壓頭 ←  → 抬頭', color=INK2)
b.set_title('B  上下: 目標在下 → 壓頭, 每 1° 壓 0.8°', loc='left', color=INK, fontsize=11)
b.legend(frameon=False, fontsize=9, labelcolor=INK, loc='upper right')
# C: 實飛 pitch 命令 vs 飛控收到
c = axs[1, 0]; style(c)
for (name, d), col in zip((('11/18', d18), ('12/09', d09)), (C1, C2)):
    xs, ys = [], []
    for _, g in d.groupby('run'):
        g = g.sort_values('t')
        k = 5                                   # 飛控回傳延遲 ~0.1 s (5 拍)
        xs.append(g.pitch_cmd.values[:len(g) - k]); ys.append(g.fc_nav_pitch_deg.values[k:])
    xs, ys = np.concatenate(xs), np.concatenate(ys)
    print(f'{name} pitch 扣 0.1 s 延遲後: 平均 |差| {np.mean(np.abs(ys-xs)):.3f}°, 95% {np.percentile(np.abs(ys-xs),95):.3f}°, 最大 {np.max(np.abs(ys-xs)):.2f}°')
    c.scatter(xs, ys, s=8, color=col, alpha=0.5, lw=0, label=f'{name} 俯衝段')
lo, hi = -32, -26
c.plot([lo, hi], [lo, hi], color=INK2, lw=1, ls='--')
c.set_xlim(lo, hi); c.set_ylim(lo, hi)
c.axhline(lo, color=GRID); c.axvline(lo, color=GRID)
c.set_xlabel('程式送出的 pitch 命令 (°)', color=INK2)
c.set_ylabel('飛控收到的 pitch 目標 (°)', color=INK2)
c.set_title('C  實飛: pitch 命令飛控照單全收 (扣掉 0.1 s 回傳延遲)', loc='left', color=INK, fontsize=11)
c.legend(frameon=False, fontsize=9, labelcolor=INK, loc='upper left', markerscale=2)
# D: 11/18 方向舵 vs 偏航率 (含延遲)
dd = axs[1, 1]; style(dd)
for (r, s), col in zip(d18.groupby('run'), (C1, C2, INK2)):
    s = s.sort_values('t')
    L = int(T2[(T2.day == '11/18') & (T2.run == r)].lag_s.iloc[0] /
            max(1e-3, float(np.median(np.diff(s.t)))))
    x = s.rudder_sent_deg.to_numpy()[:len(s) - L]
    y = s.r_dps.to_numpy()[L:]
    dd.scatter(x, y, s=8, color=col, alpha=0.5, lw=0, label=f'11/18 第 {int(r)} 趟')
xx = d18.rudder_sent_deg.to_numpy()
dd.set_xlabel('送出的方向舵 (°)   左 ←  → 右', color=INK2)
dd.set_ylabel('機頭偏航率 (°/s)   左轉 ←  → 右轉', color=INK2)
dd.set_title('D  實飛: 打右舵 → 機頭往右轉 (11/18, 有送舵)', loc='left', color=INK, fontsize=11)
dd.legend(frameon=False, fontsize=9, labelcolor=INK, loc='upper left', markerscale=2)
fig.suptitle('真實視覺控制: 命令方向與大小驗證  (A、B 程式整條鏈; C、D 實飛飛控/機體反應)',
             x=0.04, ha='left', color=INK, fontsize=13)
fig.savefig(sys.argv[4], dpi=150, facecolor=SURF, bbox_inches='tight')
print('saved', sys.argv[4])
