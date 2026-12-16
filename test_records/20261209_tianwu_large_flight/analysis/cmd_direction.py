"""純視覺的命令方向對不對? 以車子 GPS 投影到控制用虛擬相機當「標準答案」(完美的雲台).
比: (1) u / v 誤差的方向 (純視覺 vs 真值), (2) 同一套 DivePID 的命令 (純視覺 vs 真值 vs 虛擬)."""
import sys, types, json
sys.path.insert(0, '/home/user/x-wing_vision_flight/xwing_plot')
sys.path.insert(0, '/home/user/x-wing_vision_flight')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import xwing_plot_report as XR
import xwing_plot_target_gps as TG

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


def agree(a, b, dead=0.0):
    ok = np.isfinite(a) & np.isfinite(b) & (np.abs(b) > dead)
    return float(np.mean(np.sign(a[ok]) == np.sign(b[ok])) * 100) if ok.any() else float('nan')


def corr(a, b):
    ok = np.isfinite(a) & np.isfinite(b)
    return float(np.corrcoef(a[ok], b[ok])[0, 1]) if ok.sum() > 5 else float('nan')


def main(csv, car_bin, out_png, out_json):
    L = XR.Log.load(csv)
    bins = TG.load_bins(TG.find_bins(None, [car_bin]), quiet=True)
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
        (cu, cv), why = XR.car_in_virtual(R, bins)
        cok = np.isfinite(cu) & np.isfinite(cv)
        vu, vv = R.L.num('virt_bbox_u'), R.L.num('virt_bbox_v')
        rv = XR.replay_pid(R, vu, vv, R.L.num('virt_detected') > 0)
        rg = XR.replay_pid(R, gu, gv, gok)
        rc = XR.replay_pid(R, cu, cv, cok)
        eu_g, ev_g = np.where(gok, gu - CX, np.nan)[d], np.where(gok, gv - CY, np.nan)[d]
        eu_c, ev_c = (cu - CX)[d], (cv - CY)[d]
        rud_g, rud_c, rud_v = (rg[1] * K)[d], (rc[1] * K)[d], (rv[1] * K)[d]
        p_g, p_c, p_v = rg[0][d], rc[0][d], rv[0][d]
        # 命令「修正量」= 相對進 DIVE 那一刻的基準 (看往哪個方向修)
        p0 = p_c[np.isfinite(p_c)][0]
        res[run] = dict(
            u_sign=agree(eu_g, eu_c, 10), v_sign=agree(ev_g, ev_c, 10),
            u_corr=corr(eu_g, eu_c), v_corr=corr(ev_g, ev_c),
            rud_sign=agree(rud_g, rud_c, 0.3), rud_corr=corr(rud_g, rud_c),
            pitch_corr=corr(p_g, p_c),
            pitch_bias=float(np.nanmean(p_g - p_c)), rud_bias=float(np.nanmean(rud_g - rud_c)),
            law_u=corr(eu_g, rud_g), law_v=corr(ev_g, np.gradient(p_g)))
        a0, a1, a2, a3 = axs[:, j]
        for a in (a0, a1, a2, a3):
            style(a)
        for a, ec, eg, key in ((a0, eu_c, eu_g, 'u'), (a1, ev_c, ev_g, 'v')):
            a.plot(x, ec, color=INK, lw=2, label='真值 (車子 GPS)')
            a.plot(x, eg, '.', ms=3, color=C1, label='純視覺 (雲台偵測)')
            a.axhline(0, color=INK2, lw=0.8)
            a.set_ylim(-150, 200)
            r_ = res[run]
            a.text(0.03, 0.96, f"方向一致 {r_[key + '_sign']:.0f}%  相關 {r_[key + '_corr']:.2f}",
                   transform=a.transAxes, va='top', fontsize=9, color=INK,
                   bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a0.set_title(f'第 {run} 趟', loc='left', color=INK, fontsize=12)
        a2.plot(x, p_c, color=INK, lw=2)
        a2.plot(x, p_g, color=C1, lw=1.6)
        a2.plot(x, p_v, color=C2, lw=1.4, ls='--', label='虛擬目標')
        a2.text(0.03, 0.04, f"純視覺 - 真值 平均 {res[run]['pitch_bias']:+.1f}°  相關 {res[run]['pitch_corr']:.2f}",
                transform=a2.transAxes, fontsize=9, color=INK, bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a2.set_ylim(-42, -20)
        a3.plot(x, rud_c, color=INK, lw=2)
        a3.plot(x, rud_g, color=C1, lw=1.6)
        a3.plot(x, rud_v, color=C2, lw=1.4, ls='--')
        a3.axhline(0, color=INK2, lw=0.8)
        a3.text(0.03, 0.04, f"方向一致 {res[run]['rud_sign']:.0f}%  相關 {res[run]['rud_corr']:.2f}  "
                f"偏 {res[run]['rud_bias']:+.1f}°",
                transform=a3.transAxes, fontsize=9, color=INK, bbox=dict(facecolor=SURF, edgecolor=GRID, pad=3))
        a3.set_ylim(-7, 5)
        a3.set_xlabel('進 DIVE 後 (s)', color=INK2)
        if j == 0:
            a0.set_ylabel('u 誤差 (px, + = 目標偏右)', color=INK2)
            a1.set_ylabel('v 誤差 (px, + = 目標偏下)', color=INK2)
            a2.set_ylabel('pitch 命令 (°)', color=INK2)
            a3.set_ylabel('方向舵命令 (°, + = 右)', color=INK2)
    hs, ls_ = [], []
    for a in (axs[0, 0], axs[2, 0]):
        h, l = a.get_legend_handles_labels()
        for hh, ll in zip(h, l):
            if ll not in ls_:
                hs.append(hh); ls_.append(ll)
    fig.legend(hs, ls_, loc='upper right', ncol=3, frameon=False, fontsize=10, labelcolor=INK,
               markerscale=4, bbox_to_anchor=(0.995, 1.0))
    fig.text(0.04, 0.957, '真值 = 車子 GPS 投影到控制用虛擬相機 (= 完美的雲台)；命令 = 同一套 DIVE 控制器 (開環重放)；'
             '第 3、4 列黑線 = 真值命令、藍線 = 純視覺命令、橘虛線 = 虛擬目標命令', color=INK2, fontsize=10)
    fig.suptitle('純視覺的偏差與命令方向對不對？用車子 GPS 當標準答案 (12/09 田屋大, DIVE)',
                 x=0.04, y=1.0, ha='left', color=INK, fontsize=15)
    fig.savefig(out_png, dpi=140, facecolor=SURF, bbox_inches='tight')
    json.dump(res, open(out_json, 'w'), indent=1)
    for k, v in res.items():
        print(k, {a: round(b, 2) for a, b in v.items()})


if __name__ == '__main__':
    main(*sys.argv[1:5])
