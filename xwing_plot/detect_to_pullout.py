"""detect_to_pullout.py — 轉彎朝向目標後「最早偵測到車」→ 拉平結束 的航跡圖
═══════════════════════════════════════════════════════════════════
每一趟 GUIDED 一欄: 上 = 側視 (高度 vs 往北距離), 下 = 俯視 (東西偏移, 放大)
標出 ① 最早偵測 ② 切 GUIDED ③ 推頭 ④ 俯衝 ⑤ 開始拉平 ⑥ 拉平結束 (停止下降).
飛機航跡用飛控 BIN (POS), 偵測 / 模式用飛行程式 CSV, 用 GPS 時間對齊.

用法 (在 xwing_plot 資料夾, 需要 pymavlink / pandas / matplotlib):
  python3 detect_to_pullout.py <xwing_vision_*.csv> <飛控 .BIN> <輸出.png>
原點 = WP4 (虛擬起點); 航線換了要改下面的 LAT0 / LON0 / WP3.
"""
import sys, math, json
import numpy as np
import pandas as pd
from pymavlink import mavutil
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams['font.family'] = ['WenQuanYi Zen Hei', 'Microsoft JhengHei', 'Noto Sans CJK TC', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False
SURF, INK, INK2, GRID = '#fcfcfb', '#0b0b0b', '#52514e', '#e4e3df'
C1, C2 = '#2a78d6', '#eb6834'
LAT0, LON0 = 23.728023, 120.379874          # WP4 = 虛擬起點 = 座標原點
WP3 = (23.7228910, 120.3798960)
WP2 = (23.7192913, 120.3799115)
R_E = 6378137.0


def ne(lat, lon):
    n = np.radians(np.asarray(lat) - LAT0) * R_E
    e = np.radians(np.asarray(lon) - LON0) * R_E * math.cos(math.radians(LAT0))
    return n, e


def style(ax):
    ax.set_facecolor(SURF)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def load_bin(path):
    m = mavutil.mavlink_connection(path)
    pos, gps0 = [], None
    while True:
        x = m.recv_match(type=['POS', 'GPS'])
        if x is None:
            break
        if x.get_type() == 'GPS':
            if gps0 is None and x.GWk > 0:
                gps0 = (x.TimeUS / 1e6, 315964800 + x.GWk * 604800 + x.GMS / 1000 - 18)
        else:
            pos.append((x.TimeUS / 1e6, x.Lat, x.Lng, x.RelHomeAlt))
    p = pd.DataFrame(pos, columns=['tb', 'lat', 'lon', 'alt'])
    p['unix'] = gps0[1] + (p.tb - gps0[0])
    p['n'], p['e'] = ne(p.lat, p.lon)
    return p


def load_csv(path):
    cols = ['vis_off_y', 't', 'gps_unix', 'run', 'mode', 'fc_mode', 'chi_deg', 'agl', 'vis_valid',
            'vis_gimbal_pitch', 'vis_gimbal_mode', 'vg_valid', 'vg_depress_deg', 'vg_tgt_n',
            'vg_tgt_e', 'vis_laser_m', 'tgt_n', 'tgt_e']
    d = pd.read_csv(path, low_memory=False, usecols=cols)
    ok = d.gps_unix > 1e9
    k = np.polyfit(d.t[ok], d.gps_unix[ok], 1)          # 程式時間 → GPS 時間
    d['unix'] = np.polyval(k, d.t)
    return d


def analyse(d, p):
    out = []
    guided_t = d[d.fc_mode == 'GUIDED'].groupby('run').t.min()
    for r, tg in guided_t.items():
        s = d[(d.t > tg - 60) & (d.t < tg + 30)]
        pre = s[s.t < tg]
        north = ((pre.chi_deg + 180) % 360 - 180).abs() < 15
        bad = np.where(~north.values)[0]
        t_turn = pre.t.iloc[bad[-1] + 1] if len(bad) else pre.t.iloc[0]
        det = s[(s.t >= t_turn) & (s.vis_valid == 1)]
        t_det = det.t.iloc[0]
        po = s[s['mode'] == 'PULLOUT'].t.min()
        ev = {'turn': t_turn, 'det': t_det, 'guided': tg,
              'pre_dive': s[s['mode'] == 'PRE_DIVE'].t.min(),
              'dive': s[s['mode'] == 'DIVE'].t.min(), 'pullout': po}
        u = {k: float(np.interp(v, d.t, d.unix)) for k, v in ev.items()}
        # 拉平結束 = 進 PULLOUT 後, 飛控高度第一次停止下降 (0.5 s 平滑的爬升率 ≥ 0)
        w = p[(p.unix >= u['pullout']) & (p.unix <= u['pullout'] + 10)].copy()
        w['vz'] = np.gradient(w.alt.rolling(5, center=True, min_periods=1).mean(), w.unix)
        up = w[(w.unix > u['pullout'] + 0.5) & (w.vz >= 0)]
        u['end'] = float(up.unix.iloc[0]) if len(up) else float(w.unix.iloc[int(np.argmin(w.alt.values))])
        tr = p[(p.unix >= u['det'] - 3) & (p.unix <= u['end'] + 1.5)].copy()
        at = lambda key: tr.iloc[int(np.argmin(np.abs(tr.unix.values - u[key])))]
        pts = {k: at(k) for k in ('det', 'guided', 'pre_dive', 'dive', 'pullout', 'end')}
        # 車子位置: 雲台追蹤模式、已穩定 (第一次偵測 1 s 後 ~ 推頭) 的偵測點
        cars = d[(d.unix >= u['guided'] - 1.0) & (d.unix < u['pre_dive']) & (d.vg_valid == 1)
                 & (d.vis_gimbal_mode == 1)]
        # 第一次偵測時離車多遠: 俯角只有 12~14°, 1° 誤差 ≈ 80 m, 遠距離的位置不準.
        #   改用切 GUIDED 前後 1 s (較近, 俯角 ~20°) 的偵測位置; 車子只會往北開,
        #   所以第一次偵測時車子不會比這更北 → 這是「最多這麼遠」(實際約再近 0~100 m).
        agl = float(pts['det'].alt)
        w1 = d[(d.unix >= u['guided'] - 1) & (d.unix <= u['guided'] + 1) & (d.vg_valid == 1)]
        car_n = float(w1.vg_tgt_n.median())
        src = '切 GUIDED 時的車子位置'
        horiz = car_n - float(pts['det'].n)
        slant = math.hypot(horiz, agl)
        dep = math.degrees(math.atan2(agl, horiz))
        out.append(dict(run=int(r), u=u, pts=pts, tr=tr, cars=cars,
                        det_before_guided=tg - t_det, turn_to_det=t_det - t_turn,
                        det_n=float(pts['det'].n), det_alt=agl, horiz=horiz, slant=slant,
                        dep=dep, src=src, car_n=car_n,
                        det_to_end=u['end'] - u['det'], end_alt=float(pts['end'].alt),
                        end_n=float(pts['end'].n)))
    return out


PH = [('AUTO (還沒切 GUIDED)', 'det', 'guided', INK2),
      ('SEARCH', 'guided', 'pre_dive', C1),
      ('PRE_DIVE + DIVE (俯衝)', 'pre_dive', 'pullout', C2),
      ('拉平', 'pullout', 'end', INK)]
MK = [('det', '①', '最早偵測到車'), ('guided', '②', '切 GUIDED (WP3)'),
      ('pre_dive', '③', '推頭'), ('dive', '④', '俯衝'),
      ('pullout', '⑤', '開始拉平'), ('end', '⑥', '拉平結束 (停止下降)')]


def plot(res, out_png):
    n = len(res)
    fig, axs = plt.subplots(2, n, figsize=(4.4 * n, 9.2), facecolor=SURF, sharex='col',
                            gridspec_kw=dict(height_ratios=[1.4, 1], hspace=0.12, wspace=0.22))
    wp3n, _ = ne(*WP3)
    for j, R in enumerate(res):
        a, b = axs[0, j], axs[1, j]
        style(a); style(b)
        tr, u = R['tr'], R['u']
        for lab, k0, k1, c in PH:
            seg = tr[(tr.unix >= u[k0]) & (tr.unix <= u[k1])]
            a.plot(seg.n, seg.alt, color=c, lw=2.4, label=lab, solid_capstyle='round')
            b.plot(seg.n, seg.e, color=c, lw=2.4, solid_capstyle='round')
        # 視線: 第一次偵測時 飛機 → 車
        pd_ = R['pts']['det']
        cn = pd_.n + R['horiz']
        a.plot([pd_.n, cn], [pd_.alt, 0], color=C1, lw=1, ls='--')
        a.text((pd_.n + cn) / 2, pd_.alt / 2 + 12, f"視線 ≤ {R['slant']:.0f} m\n俯角 ≥ {R['dep']:.0f}°",
               color=INK, fontsize=8.5, ha='center')
        # 車子 (雲台算出的位置)
        c = R['cars']
        a.plot(c.vg_tgt_n, np.zeros(len(c)), '.', ms=3, color=C1, alpha=0.5)
        b.plot(c.vg_tgt_n, c.vg_tgt_e, '.', ms=3, color=C1, alpha=0.5, label='雲台算出的車子位置')
        for key, sym, _ in MK:
            q = R['pts'][key]
            for ax, y in ((a, q.alt), (b, q.e)):
                ax.plot(q.n, y, 'o', ms=6, color=SURF, mec=INK, mew=1.4, zorder=5)
            a.annotate(sym, (q.n, q.alt), textcoords='offset points',
                       xytext=(-4, 9) if key != 'end' else (4, -14), color=INK, fontsize=11)
        for ax in (a, b):
            ax.axvline(wp3n, color=GRID, lw=1.2)
            ax.axvline(0, color=GRID, lw=1.2)
        a.text(wp3n, 268, 'WP3', ha='center', color=INK2, fontsize=8.5)
        a.text(0, 268, 'WP4\n(虛擬起點)', ha='center', color=INK2, fontsize=8.5, va='bottom')
        a.set_ylim(-10, 300)
        b.set_ylim(-120, 120)
        a.set_xlim(R['pts']['det'].n - 40, max(c.vg_tgt_n.max() if len(c) else 0, 0) + 60)
        a.set_title(f"第 {R['run']} 趟", loc='left', color=INK, fontsize=12)
        a.text(0.02, 0.03,
               f"轉正後 {R['turn_to_det']:.1f} s 偵測到\n切 GUIDED 前 {R['det_before_guided']:.1f} s\n"
               f"離車 ≤ {R['horiz']:.0f} m (水平)\n偵測 → 拉平結束 {R['det_to_end']:.1f} s",
               transform=a.transAxes, color=INK, fontsize=9, va='bottom',
               bbox=dict(facecolor=SURF, edgecolor=GRID, pad=4))
        b.set_xlabel('往北距離 (m, 0 = WP4 虛擬起點)', color=INK2)
        if j == 0:
            a.set_ylabel('高度 (m, 相對起飛點)', color=INK2)
            b.set_ylabel('東西偏移 (m, + = 東)', color=INK2)
    h1, l1 = axs[0, 0].get_legend_handles_labels()
    h2, l2 = axs[1, 0].get_legend_handles_labels()
    fig.legend(h1 + h2, l1 + l2, loc='upper right', ncol=5, frameon=False, fontsize=10,
               labelcolor=INK, markerscale=3, bbox_to_anchor=(0.995, 0.985))
    fig.text(0.04, 0.935, '  '.join(f'{s} {t}' for _, s, t in MK)
             + '    (上: 側視 高度; 下: 俯視 東西偏移, 東西方向放大)', color=INK2, fontsize=10)
    fig.suptitle('轉彎朝北後最早偵測到車 → 拉平結束 的航跡 (飛控 BIN)',
                 x=0.04, y=0.995, ha='left', color=INK, fontsize=15)
    fig.savefig(out_png, dpi=140, facecolor=SURF, bbox_inches='tight')


if __name__ == '__main__':
    d = load_csv(sys.argv[1])
    p = load_bin(sys.argv[2])
    res = analyse(d, p)
    plot(res, sys.argv[3])
    for R in res:
        print(json.dumps({k: (round(v, 1) if isinstance(v, float) else v) for k, v in R.items()
                          if k not in ('u', 'pts', 'tr', 'cars')}, ensure_ascii=False),
              {k: round(float(v.n), 0) for k, v in R['pts'].items()})
