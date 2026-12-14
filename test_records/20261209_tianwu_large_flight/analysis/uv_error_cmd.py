"""12/09: 目標偏離畫面中心的 u / v 誤差 (虛擬目標 vs 純視覺), 以及兩者丟進同一套 DivePID 的命令差.
誤差在「控制用的虛擬相機」(機身固定, DivePID 吃的那個) 的像素座標; 右 / 下為正."""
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


def stat(x):
    x = x[np.isfinite(x)]
    return dict(mean=float(np.mean(x)), rms=float(np.sqrt(np.mean(x ** 2))), max=float(np.max(np.abs(x))))


def main(csv, out_png, out_json):
    L = XR.Log.load(csv)
    args = types.SimpleNamespace(gimbal_pitch_sign=1.0, gimbal_pitch_offset=0.0,
                                 gimbal_roll_sign=1.0, full=False)
    K = XR.C('K_LAT_TO_RUDDER')
    FX, FY, CX, CY = XR._virt_intrinsics()
    runs = XR.runs_of(L)
    fig, axs = plt.subplots(4, len(runs), figsize=(4.5 * len(runs), 13.5), sharex='col',
                            facecolor=SURF, gridspec_kw=dict(hspace=0.16, wspace=0.22))
    res = {}
    for j, run in enumerate(runs):
        R = XR.Run(L, run)
        d = R.m('DIVE')
        x = R.t[d] - R.t[d][0]
        gu, gv, gok, _ = XR.gimbal_to_virtual(R, args)
        vu, vv = R.L.num('virt_bbox_u'), R.L.num('virt_bbox_v')
        vdet = R.L.num('virt_detected') > 0
        eu_v, ev_v = (vu - CX)[d], (vv - CY)[d]
        eu_g = np.where(gok, gu - CX, np.nan)[d]
        ev_g = np.where(gok, gv - CY, np.nan)[d]
        rv = XR.replay_pid(R, vu, vv, vdet)
        rg = XR.replay_pid(R, gu, gv, gok)
        dp = (rg[0] - rv[0])[d]
        dr = ((rg[1] - rv[1]) * K)[d]
        res[run] = dict(du=stat(eu_g - eu_v), dv=stat(ev_g - ev_v), dpitch=stat(dp), drud=stat(dr),
                        u_virt=stat(eu_v), v_virt=stat(ev_v), u_vis=stat(eu_g), v_vis=stat(ev_g))
        a0, a1, a2, a3 = axs[:, j]
        for a in (a0, a1, a2, a3):
            style(a)
        for a, ev, eg, lab in ((a0, eu_v, eu_g, 'u'), (a1, ev_v, ev_g, 'v')):
            a.plot(x, ev, color=C2, lw=2, label='虛擬目標')
            a.plot(x, eg, '.', ms=3, color=C1, label='純視覺 (雲台偵測)')
            a.axhline(0, color=INK2, lw=0.8)
            a.set_ylim(-150, 150)
            s = res[run]['du' if lab == 'u' else 'dv']
            a.text(0.03, 0.04, f"差 平均 {s['mean']:+.0f} px  RMS {s['rms']:.0f} px"
                   f"  (≈ {np.degrees(np.arctan(s['mean'] / (FX if lab == 'u' else FY))):+.1f}°)",
                   transform=a.transAxes, fontsize=9, color=INK,
                   bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a0.set_title(f'第 {run} 趟', loc='left', color=INK, fontsize=12)
        a2.plot(x, dp, color=INK, lw=1.8)
        a2.axhline(0, color=INK2, lw=0.8); a2.set_ylim(-7, 3)
        sp = res[run]['dpitch']
        a2.text(0.03, 0.04, f"平均 {sp['mean']:+.1f}°  RMS {sp['rms']:.1f}°  最大 {sp['max']:.1f}°",
                transform=a2.transAxes, fontsize=9, color=INK, bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a3.plot(x, dr, color=INK, lw=1.8)
        a3.axhline(0, color=INK2, lw=0.8); a3.set_ylim(-5, 5)
        sr = res[run]['drud']
        a3.text(0.03, 0.04, f"平均 {sr['mean']:+.1f}°  RMS {sr['rms']:.1f}°  最大 {sr['max']:.1f}°",
                transform=a3.transAxes, fontsize=9, color=INK, bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a3.set_xlabel('進 DIVE 後 (s)', color=INK2)
        if j == 0:
            a0.set_ylabel('u 誤差 (px, + = 目標偏右)', color=INK2)
            a1.set_ylabel('v 誤差 (px, + = 目標偏下)', color=INK2)
            a2.set_ylabel('pitch 命令差 (°)\n純視覺 - 虛擬', color=INK2)
            a3.set_ylabel('方向舵命令差 (°)\n純視覺 - 虛擬', color=INK2)
    h, l = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc='upper right', ncol=2, frameon=False, fontsize=10, labelcolor=INK,
               markerscale=4, bbox_to_anchor=(0.995, 1.0))
    fig.text(0.04, 0.957, f'u / v = 目標在「控制用虛擬相機」偏離畫面中心的像素 (fx {FX:.0f}, 畫面 1920×1080)；'
             '命令 = 把 u / v 丟進同一套 DIVE 控制器 (開環重放)', color=INK2, fontsize=10)
    fig.suptitle('目標偏離中心的 u / v 誤差與控制命令：虛擬目標 vs 純視覺 (12/09 田屋大, DIVE)',
                 x=0.04, y=1.0, ha='left', color=INK, fontsize=15)
    fig.savefig(out_png, dpi=140, facecolor=SURF, bbox_inches='tight')
    json.dump(res, open(out_json, 'w'), indent=1)
    for k, v in res.items():
        print(k, {a: {kk: round(vv, 1) for kk, vv in b.items()} for a, b in v.items() if a in ('du', 'dv', 'dpitch', 'drud')})


if __name__ == '__main__':
    main(*sys.argv[1:4])
