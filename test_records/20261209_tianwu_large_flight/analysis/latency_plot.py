"""影像延遲造成的命令差 vs 雲台角度偏差造成的命令差 (12/09 DIVE)."""
import sys, types, json
sys.path.insert(0, '/home/user/x-wing_vision_flight/xwing_plot'); sys.path.insert(0, '/home/user/x-wing_vision_flight')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import xwing_plot_report as XR
import xwing_plot_target_gps as TG
plt.rcParams['font.family'] = ['WenQuanYi Zen Hei']; plt.rcParams['axes.unicode_minus'] = False
SURF, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e4e3df'; C1, C2 = '#2a78d6', '#eb6834'
def style(ax):
    ax.set_facecolor(SURF)
    for s in ('top', 'right'): ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'): ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9); ax.grid(color=GRID, lw=0.8); ax.set_axisbelow(True)
L = XR.Log.load(sys.argv[1]); bins = TG.load_bins(TG.find_bins(None, [sys.argv[2]]), quiet=True)
args = types.SimpleNamespace(gimbal_pitch_sign=1.0, gimbal_pitch_offset=0.0, gimbal_roll_sign=1.0, full=False)
K = XR.C('K_LAT_TO_RUDDER')
runs = XR.runs_of(L)
fig, axs = plt.subplots(2, len(runs), figsize=(4.5 * len(runs), 7.6), sharex='col', facecolor=SURF,
                        gridspec_kw=dict(hspace=0.14, wspace=0.2))
for j, run in enumerate(runs):
    R = XR.Run(L, run); d = R.m('DIVE'); t = R.t; x = t[d] - t[d][0]
    gu, gv, gok, age = XR.gimbal_to_virtual(R, args)
    a_ms = np.nanmedian(np.where(gok & d, age, np.nan)); sh = a_ms / 1000
    ok = gok & np.isfinite(gu)
    gu0 = np.interp(t + sh, t[ok], gu[ok]); gv0 = np.interp(t + sh, t[ok], gv[ok])
    ok0 = np.interp(t + sh, t, ok.astype(float)) > 0.5
    (cu, cv), _ = XR.car_in_virtual(R, bins); cok = np.isfinite(cu) & np.isfinite(cv)
    r1 = XR.replay_pid(R, gu, gv, gok); r0 = XR.replay_pid(R, gu0, gv0, ok0); rc = XR.replay_pid(R, cu, cv, cok)
    rows = ((axs[0, j], (r1[0] - r0[0])[d], (r1[0] - rc[0])[d], 'pitch'),
            (axs[1, j], ((r1[1] - r0[1]) * K)[d], ((r1[1] - rc[1]) * K)[d], 'rud'))
    for a, dl, bi, key in rows:
        style(a)
        a.plot(x, bi, color=C2, lw=1.8, label='雲台角度偏差造成 (純視覺 - 真值)')
        a.plot(x, dl, color=C1, lw=1.8, label=f'影像延遲造成 (有延遲 - 沒延遲)')
        a.axhline(0, color=INK2, lw=0.8)
        a.set_ylim(-7, 3) if key == 'pitch' else a.set_ylim(-4, 3)
        a.text(0.03, 0.04, f"延遲: 平均 {np.nanmean(np.abs(dl)):.2f}°  最大 {np.nanmax(np.abs(dl)):.1f}°\n"
               f"偏差: 平均 {np.nanmean(np.abs(bi)):.1f}°  最大 {np.nanmax(np.abs(bi)):.1f}°",
               transform=a.transAxes, fontsize=9, color=INK, bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
    axs[0, j].set_title(f'第 {run} 趟  (延遲 {a_ms:.0f} ms)', loc='left', color=INK, fontsize=12)
    axs[1, j].set_xlabel('進 DIVE 後 (s)', color=INK2)
    if j == 0:
        axs[0, j].set_ylabel('pitch 命令差 (°)', color=INK2); axs[1, j].set_ylabel('方向舵命令差 (°)', color=INK2)
h, l = axs[0, 0].get_legend_handles_labels()
fig.legend(h, l, loc='upper right', ncol=2, frameon=False, fontsize=10, labelcolor=INK, bbox_to_anchor=(0.995, 1.0))
fig.text(0.04, 0.945, '同一套 DIVE 控制器離線重放；真值 = 車子 GPS 投影到控制相機；'
         '延遲 = 雲台取像到收到的時間', color=INK2, fontsize=10)
fig.suptitle('影像延遲 vs 雲台角度偏差：各自造成多少控制命令差 (12/09 田屋大, DIVE)',
             x=0.04, y=1.0, ha='left', color=INK, fontsize=15)
fig.savefig(sys.argv[3], dpi=140, facecolor=SURF, bbox_inches='tight')
