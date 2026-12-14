"""12/09: 同一套 DivePID, 輸入換成 (a) 虛擬目標 (b) 雲台偵測 (IBVS), 比較 DIVE 的控制命令.
pitch 命令 (°) 與方向舵命令 (= K_LAT_TO_RUDDER × Δψ, °). 開環重放: 飛機狀態用實際飛行."""
import sys, types, json
sys.path.insert(0, '/home/user/x-wing_vision_flight/xwing_plot')
sys.path.insert(0, '/home/user/x-wing_vision_flight')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import xwing_plot_report as XR

plt.rcParams['font.family'] = ['WenQuanYi Zen Hei']
plt.rcParams['axes.unicode_minus'] = False
SURF, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e4e3df'
C1, C2 = '#2a78d6', '#eb6834'


def style(ax):
    ax.set_facecolor(SURF)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def main(csv, out_png, out_json):
    L = XR.Log.load(csv)
    args = types.SimpleNamespace(gimbal_pitch_sign=1.0, gimbal_pitch_offset=0.0,
                                 gimbal_roll_sign=1.0, full=False)
    K = XR.C('K_LAT_TO_RUDDER')
    runs = XR.runs_of(L)
    fig, axs = plt.subplots(3, len(runs), figsize=(4.4 * len(runs), 10.5), sharex='col',
                            facecolor=SURF, gridspec_kw=dict(hspace=0.15, wspace=0.2))
    res = {}
    for j, run in enumerate(runs):
        R = XR.Run(L, run)
        t = R.t
        d = R.m('DIVE')
        gu, gv, gok, _ = XR.gimbal_to_virtual(R, args)
        vu, vv = R.L.num('virt_bbox_u'), R.L.num('virt_bbox_v')
        rv = XR.replay_pid(R, vu, vv, R.L.num('virt_detected') > 0)
        rg = XR.replay_pid(R, gu, gv, gok)
        pv, dv_ = rv[0], rv[1] * K
        pg, dg = rg[0], rg[1] * K
        x = t[d] - t[d][0]
        dp = (pg - pv)[d]; dr = (dg - dv_)[d]
        ok = np.isfinite(dp) & np.isfinite(dr)
        res[run] = dict(pitch_mean=float(np.nanmean(dp)), pitch_rms=float(np.sqrt(np.nanmean(dp ** 2))),
                        pitch_max=float(np.nanmax(np.abs(dp))),
                        rud_mean=float(np.nanmean(dr)), rud_rms=float(np.sqrt(np.nanmean(dr ** 2))),
                        rud_max=float(np.nanmax(np.abs(dr))), det=float(np.mean(gok[d]) * 100))
        a0, a1, a2 = axs[:, j]
        for a in (a0, a1, a2):
            style(a)
        a0.plot(x, pv[d], color=C2, lw=2, label='虛擬目標')
        a0.plot(x, pg[d], color=C1, lw=1.6, label='IBVS (雲台偵測)')
        a0.set_title(f'第 {run} 趟', loc='left', color=INK, fontsize=12)
        a1.plot(x, dv_[d], color=C2, lw=2)
        a1.plot(x, dg[d], color=C1, lw=1.6)
        a1.axhline(0, color=INK2, lw=0.8)
        a2.plot(x, dp, color=INK, lw=1.8, label='差: pitch 命令')
        a2.plot(x, dr, color=INK2, lw=1.6, ls='--', label='差: 方向舵命令')
        a2.axhline(0, color=INK2, lw=0.8)
        r_ = res[run]
        a2.text(0.03, 0.04, f"pitch 差 平均 {r_['pitch_mean']:+.1f}°  RMS {r_['pitch_rms']:.1f}°\n"
                f"方向舵差 平均 {r_['rud_mean']:+.1f}°  RMS {r_['rud_rms']:.1f}°",
                transform=a2.transAxes, fontsize=9, color=INK, va='bottom',
                bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a0.set_ylim(-45, -10); a1.set_ylim(-6, 6); a2.set_ylim(-8, 8)
        a2.set_xlabel('進 DIVE 後 (s)', color=INK2)
        if j == 0:
            a0.set_ylabel('pitch 命令 (°)', color=INK2)
            a1.set_ylabel('方向舵命令 (°, + = 右)', color=INK2)
            a2.set_ylabel('IBVS - 虛擬 (°)', color=INK2)
    h1, l1 = axs[0, 0].get_legend_handles_labels()
    h2, l2 = axs[2, 0].get_legend_handles_labels()
    fig.legend(h1 + h2, l1 + l2, loc='upper right', ncol=4, frameon=False, fontsize=10,
               labelcolor=INK, bbox_to_anchor=(0.995, 1.0))
    fig.text(0.04, 0.955, '同一套 DIVE 控制器 (DivePID) 離線重放；飛機狀態用 12/09 實際飛行 (開環)；'
             '方向舵 = K_LAT_TO_RUDDER × 航向修正', color=INK2, fontsize=10)
    fig.suptitle('IBVS (雲台偵測) vs 虛擬目標：俯衝 (DIVE) 控制命令差多少 — 12/09 田屋大',
                 x=0.04, y=1.0, ha='left', color=INK, fontsize=15)
    fig.savefig(out_png, dpi=140, facecolor=SURF, bbox_inches='tight')
    json.dump(res, open(out_json, 'w'), indent=1)
    for k, v in res.items():
        print(k, {a: round(b, 2) for a, b in v.items()})


if __name__ == '__main__':
    main(*sys.argv[1:4])
