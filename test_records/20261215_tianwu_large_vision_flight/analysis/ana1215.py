"""12/15 真實視覺飛測: 每趟 車子時機 / KPI (車在動、在畫面) / 對真車 miss / 拉平.
用法: python ana1215.py FLIGHT_CSV CAR_BIN OUT_PREFIX"""
import sys, math
import numpy as np
import pandas as pd
sys.path.insert(0, '/home/user/x-wing_vision_flight')
sys.path.insert(0, '/home/user/x-wing_vision_flight/xwing_plot')
from xwing_plot_target_gps import read_bin_gps, car_ned
from vision_guidance import camera_from_ned

CSV, BIN, OUT = sys.argv[1:4]
LAT0, LON0 = 23.7276618, 120.379874          # 虛擬起點 = log 原點
WP4_N = 40.2
WP3_N = -531.1

cols = ['t', 'gps_unix', 'run', 'mode', 'guided', 'ac_n', 'ac_e', 'agl', 'V', 'vn', 've', 'vd',
        'theta_deg', 'roll_deg', 'yaw_deg', 'chi_deg', 'gamma_deg', 'pitch_cmd', 'rudder_sent_deg',
        'brg_mask', 'lateral_fallback', 'rcout2', 'rcout3', 'fc_mode',
        'vis_valid', 'vis_tgt_cx', 'vis_tgt_cy', 'vis_fx', 'vis_fy', 'vis_cx', 'vis_cy',
        'vis_img_w', 'vis_img_h', 'vis_gimbal_pitch', 'vis_gimbal_roll', 'vg_valid', 'pid_u_err_deg',
        'pid_v_err_deg']
d = pd.read_csv(CSV, low_memory=False, usecols=lambda c: c in cols)
g = read_bin_gps(BIN)
cn, ce = car_ned(g, LAT0, LON0)
gt, gs = g['gps_unix'], g['Spd']


def car_at(tu):
    return (np.interp(tu, gt, cn), np.interp(tu, gt, ce), np.interp(tu, gt, gs))


rows = []
for r in sorted(x for x in d.run.dropna().unique() if x > 0):
    s = d[d.run == r].sort_values('t')
    m = s[s['mode'].isin(['SEARCH', 'PRE_DIVE', 'DIVE', 'PULLOUT', 'DONE'])]
    t0 = m.t.iloc[0]
    def tmode(name):
        x = s[s['mode'] == name]
        return x.t.iloc[0] if len(x) else np.nan
    tp, tdv, tpo = tmode('PRE_DIVE'), tmode('DIVE'), tmode('PULLOUT')
    u_of = lambda t: float(np.interp(t, s.t, s.gps_unix))
    U0, Up, Udv, Upo = u_of(t0), u_of(tp), u_of(tdv), u_of(tpo)
    # ── 車子: 出發 / 停車 ──
    w = (gt > U0 - 120) & (gt < U0 + 60)
    tw, nw, sw = gt[w], cn[w], gs[w]
    moving = sw > 1.0
    # 出發 = GUIDED 前最後一次從靜止開始動
    idx = np.where(moving & (tw < U0 + 5))[0]
    dep = None
    if len(idx):
        k = idx[-1]
        while k > 0 and moving[k - 1]:
            k -= 1
        dep = tw[k]
    park_n = float(np.median(nw[(tw < (dep or U0) - 1) & (tw > (dep or U0) - 20)])) if dep else np.nan
    # 停車 = 拉平後第一次 < 0.5 m/s
    after = np.where((tw > Upo - 15) & (sw < 0.5) & (tw > (dep or U0)))[0]
    stop_t = tw[after[0]] if len(after) else np.nan
    stop_n = nw[after[0]] if len(after) else np.nan
    brake_i = np.where((tw > (dep or U0)) & (tw < (stop_t if not np.isnan(stop_t) else 1e18)))[0]
    vmax = sw[brake_i].max() if len(brake_i) else np.nan
    t_vmax = tw[brake_i][np.argmax(sw[brake_i])] if len(brake_i) else np.nan
    # 開始煞車: 最高速之後速度降到 0.8×最高速
    tb = np.nan
    if len(brake_i):
        k = np.where((tw > t_vmax) & (sw < 0.8 * vmax))[0]
        tb = tw[k[0]] if len(k) else np.nan
    # 叫車點: 出發時飛機離 WP3 多遠 (沿北)
    _f = d[d.gps_unix.notna() & d.ac_n.notna()].sort_values('gps_unix')
    ac_n_dep = float(np.interp(dep, _f.gps_unix, _f.ac_n)) if dep else np.nan
    # KPI 1: 推頭 → 拉平 車速
    tt = np.arange(Up, Upo, 0.05)
    vmin_dive = float(np.min(np.interp(tt, gt, gs)))
    # KPI 2: 偵測像素 + 真車投影
    seg = s[(s.t >= tp) & (s.t < tpo)]
    det = seg[seg.vis_valid == 1]
    ox = np.degrees(np.arctan((det.vis_tgt_cx - det.vis_cx) / det.vis_fx))
    oy = np.degrees(np.arctan((det.vis_tgt_cy - det.vis_cy) / det.vis_fy))
    fx = seg.vis_fx.median(); fy = seg.vis_fy.median()
    W, H = seg.vis_img_w.median(), seg.vis_img_h.median()
    ex, ey = math.degrees(math.atan(W / 2 / fx)), math.degrees(math.atan(H / 2 / fy))
    # 最長掉幀
    vv = seg.vis_valid.fillna(0).to_numpy(); ts = seg.t.to_numpy()
    gap, cur, st = 0.0, None, None
    for ti, v in zip(ts, vv):
        if v == 0 and st is None:
            st = ti
        if v == 1 and st is not None:
            gap = max(gap, ti - st); st = None
    if st is not None:
        gap = max(gap, ts[-1] - st)
    # 真車投影到雲台畫面 (用回報的雲台角 + 機頭航向)
    tx, ty, inside = [], [], []
    for _, q in seg.iloc[::5].iterrows():
        c_n, c_e, _ = car_at(q.gps_unix)
        rel = np.array([c_n - q.ac_n, c_e - q.ac_e, q.agl])
        R = camera_from_ned(q.vis_gimbal_pitch, q.vis_gimbal_roll, q.yaw_deg)
        c = R @ rel
        if c[2] <= 0:
            continue
        a, b = math.degrees(math.atan(c[0] / c[2])), math.degrees(math.atan(c[1] / c[2]))
        tx.append(a); ty.append(b); inside.append(abs(a) < ex and abs(b) < ey)
    # 對真車 miss: 拉平觸發時沿速度直線外插到地面, 車子照實際 GPS
    p = s[s.t >= tpo].iloc[0]
    tgo = p.agl / max(p.vd, 1e-3)
    imp_n, imp_e = p.ac_n + p.vn * tgo, p.ac_e + p.ve * tgo
    c_n, c_e, _ = car_at(p.gps_unix + tgo)
    # 拉平: 最低高度 / 航向變化 / 舵面
    po = s[(s.t >= tpo) & (s.t <= tpo + 4) & (s.guided == 1)]
    hdg0 = s[s.t <= tpo].yaw_deg.iloc[-1]
    dh = ((po.yaw_deg - hdg0 + 180) % 360 - 180)
    dive = s[(s.t >= tdv) & (s.t < tpo)]
    rows.append(dict(
        run=int(r), guided_dist=float(math.hypot(s[s.t >= t0].ac_n.iloc[0], s[s.t >= t0].ac_e.iloc[0])),
        t_push=tp - t0, t_dive=tdv - t0, t_po=tpo - t0, dive_s=tpo - tdv,
        car_park_wp4=park_n - WP4_N, car_dep_rel=(dep - U0) if dep else np.nan,
        ac_to_wp3_at_dep=(WP3_N - ac_n_dep), car_wp4_at_guided=car_at(U0)[0] - WP4_N,
        car_v_guided=car_at(U0)[2], car_wp4_at_push=car_at(Up)[0] - WP4_N, car_v_push=car_at(Up)[2],
        car_wp4_at_po=car_at(Upo)[0] - WP4_N, car_v_po=car_at(Upo)[2], car_vmin_dive=vmin_dive,
        car_vmax=vmax, car_brake_rel=tb - U0, car_stop_rel=stop_t - U0, car_stop_wp4=stop_n - WP4_N,
        det_rate=100 * seg.vis_valid.mean(), gap_max=gap, det_x_max=float(np.max(np.abs(ox))),
        det_y_max=float(np.max(np.abs(oy))), det_y_mean=float(np.mean(oy)), edge_x=ex, edge_y=ey,
        truth_in_frame=100 * np.mean(inside), truth_x_max=max(np.abs(tx)), truth_y_max=max(np.abs(ty)),
        miss_true_along=imp_n - c_n, miss_true_cross=imp_e - c_e,
        miss_true=math.hypot(imp_n - c_n, imp_e - c_e), tgo=tgo,
        gamma_dive=dive.gamma_deg.mean(), pitch_cmd_min=dive.pitch_cmd.min(),
        rud_max=dive.rudder_sent_deg.abs().max(), legacy=int(s.lateral_fallback.max()),
        mask_dive=int(dive.brg_mask.median()), Vmax=dive.V.max(),
        min_agl_po=po.agl.min(), hdg_change_po=float(dh.abs().max()),
        rc_diff_po=float(((po.rcout3 - po.rcout2) / 2).abs().max()),
    ))
T = pd.DataFrame(rows)
T.to_csv(OUT + '_runs.csv', index=False)
with pd.option_context('display.width', 250, 'display.max_columns', 80, 'display.float_format', '{:.1f}'.format):
    print(T.T)
