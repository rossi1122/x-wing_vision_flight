"""detect_map.py — 2D Flight Path: 只畫「最早偵測到車 → 拉平結束」的航跡, 依飛控模式上色
═══════════════════════════════════════════════════════════════════
座標 = 相對飛控 Home (ORGN) 的 North / East (m), 跟 MATLAB 的 Fig.1 一樣.
同時輸出 CSV (run, unix, lat, lon, alt, N, E, mode), 可以拿去 MATLAB 疊衛星圖.

用法 (在 xwing_plot 資料夾):
  python3 detect_map.py <xwing_vision_*.csv> <飛控 .BIN> <輸出.png> <輸出.csv>
"""
import sys, math
import numpy as np
import pandas as pd
from pymavlink import mavutil
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import detect_to_pullout as D

plt.rcParams['font.family'] = ['WenQuanYi Zen Hei', 'Microsoft JhengHei', 'Noto Sans CJK TC', 'sans-serif']
plt.rcParams['axes.unicode_minus'] = False
MODE_NAME = {0: 'MANUAL', 5: 'FBWA', 10: 'AUTO', 15: 'GUIDED', 1: 'CIRCLE', 11: 'RTL'}
MODE_COL = {'MANUAL': '#808080', 'FBWA': '#1e90ff', 'AUTO': '#e0185f', 'GUIDED': '#9b1fc9',
            'CIRCLE': '#19c3d6', 'RTL': '#ff9a00'}
R_E = 6378137.0
WPS = [(23.7192814, 120.3744827), (23.7192913, 120.3799115), (23.7228910, 120.3798960),
       (23.7280230, 120.3798740), (23.7279444, 120.3744506), (23.7257245, 120.3744588)]


def home_and_modes(path):
    m = mavutil.mavlink_connection(path)
    home, modes, gps0 = None, [], None
    while True:
        x = m.recv_match(type=['ORGN', 'MODE', 'GPS'])
        if x is None:
            break
        t = x.get_type()
        if t == 'ORGN' and x.Type == 1 and home is None:
            home = (x.Lat, x.Lng)
        elif t == 'MODE':
            modes.append((x.TimeUS / 1e6, x.Mode))
        elif t == 'GPS' and gps0 is None and x.GWk > 0:
            gps0 = (x.TimeUS / 1e6, 315964800 + x.GWk * 604800 + x.GMS / 1000 - 18)
    mu = [(gps0[1] + a - gps0[0], MODE_NAME.get(b, str(b))) for a, b in modes]
    return home, mu


def to_ne(lat, lon, home):
    n = np.radians(np.asarray(lat) - home[0]) * R_E
    e = np.radians(np.asarray(lon) - home[1]) * R_E * math.cos(math.radians(home[0]))
    return n, e


def mode_at(unix, mu):
    ts = [a for a, _ in mu]
    i = np.searchsorted(ts, unix, side='right') - 1
    return np.array([mu[max(k, 0)][1] for k in i])


def main(csv, binf, out_png, out_csv):
    d = D.load_csv(csv)
    p = D.load_bin(binf)
    res = D.analyse(d, p)
    home, mu = home_and_modes(binf)

    fig, ax = plt.subplots(figsize=(8.6, 9.6), facecolor='white')
    ax.set_facecolor('white')
    # 任務航線 (參考, 淡虛線)
    wn, we = to_ne([w[0] for w in WPS] + [WPS[0][0]], [w[1] for w in WPS] + [WPS[0][1]], home)
    ax.plot(we, wn, color='#c8c8c8', lw=1, ls='--', zorder=1, label='任務航線 (參考)')
    for k, (a, b) in enumerate(zip(we[:-1], wn[:-1])):
        ax.text(a + 18, b, f'WP{k + 1}', color='#9a9a9a', fontsize=8, va='center')
    rows, used = [], set()
    for R in res:
        u = R['u']
        tr = p[(p.unix >= u['det']) & (p.unix <= u['end'])].copy()
        tr['N'], tr['E'] = to_ne(tr.lat, tr.lon, home)
        tr['mode'] = mode_at(tr.unix.values, mu)
        # 依模式分段畫 (相鄰段接起來, 不留縫)
        seg_id = (tr['mode'] != tr['mode'].shift()).cumsum()
        for _, g in tr.groupby(seg_id):
            md = g['mode'].iloc[0]
            nxt = tr.loc[g.index[-1]:].iloc[:2]
            g2 = pd.concat([g, nxt.iloc[1:]])
            ax.plot(g2.E, g2.N, color=MODE_COL.get(md, 'k'), lw=2.4, zorder=3,
                    label=md if md not in used else None, solid_capstyle='round')
            used.add(md)
        f, l = tr.iloc[0], tr.iloc[-1]
        ax.plot(f.E, f.N, '*', ms=15, color='#ffd400', mec='k', mew=0.8, zorder=6,
                label='最早偵測到車' if R['run'] == 1 else None)
        ax.plot(l.E, l.N, 's', ms=8, color='white', mec='k', mew=1.4, zorder=6,
                label='拉平結束' if R['run'] == 1 else None)
        ax.annotate(f"第{R['run']}趟", (f.E, f.N), textcoords='offset points',
                    xytext=(-46 if R['run'] % 2 else 12, -4 - 10 * (R['run'] > 2)),
                    fontsize=9, color='k')
        c = R['cars']
        cn, ce = c.vg_tgt_n + 0, c.vg_tgt_e + 0        # 相對 WP4 → 換成相對 Home
        w4n, w4e = to_ne(D.LAT0, D.LON0, home)
        ax.plot(ce + w4e, cn + w4n, '.', ms=3, color='#2a2a2a', alpha=0.35, zorder=2,
                label='雲台算出的車子位置' if R['run'] == 1 else None)
        tr['run'] = R['run']
        rows.append(tr[['run', 'unix', 'lat', 'lon', 'alt', 'N', 'E', 'mode']])
    ax.plot(0, 0, '^', ms=11, color='#00e000', mec='#00a000', zorder=7, label='Home')
    ax.set_aspect('equal')
    ax.set_xlim(-300, 1000)
    ax.set_ylim(-1000, 500)
    ax.grid(color='#e6e6e6', lw=0.8)
    ax.set_xlabel('East (m)', fontsize=12)
    ax.set_ylabel('North (m)', fontsize=12)
    ax.set_title(f'2D Flight Path — 最早偵測到車 → 拉平結束 ({len(res)} 趟)', fontsize=13,
                 fontweight='bold')
    order = ['AUTO', 'GUIDED', 'FBWA', '最早偵測到車', '拉平結束', '雲台算出的車子位置', 'Home', '任務航線 (參考)']
    h, l = ax.get_legend_handles_labels()
    hl = sorted(zip(h, l), key=lambda x: order.index(x[1]) if x[1] in order else 99)
    ax.legend([a for a, _ in hl], [b for _, b in hl], loc='upper left', bbox_to_anchor=(1.01, 1.0), fontsize=9,
              framealpha=0.95, edgecolor='#999999', markerscale=1)
    fig.savefig(out_png, dpi=160, bbox_inches='tight')
    pd.concat(rows).to_csv(out_csv, index=False, float_format='%.7f')


if __name__ == '__main__':
    main(*sys.argv[1:5])
