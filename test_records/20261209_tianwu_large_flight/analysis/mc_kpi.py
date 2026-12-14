"""下次真實視覺飛測 KPI 成功率 (Monte Carlo 閉迴路模擬).

KPI 1: 俯衝全程 (PRE_DIVE 推頭 → PULLOUT 開始) 車子都在移動 (≥ 3 m/s)
KPI 2: 俯衝全程車子都在畫面內 (真實位置, 不管 YOLO 有沒有抓到)
另記: ABORT (掉幀 > 1.5 s / 太低)、沒推頭、最低高度、miss.

隨機條件 (每趟獨立):
  · 叫車 → 出發: 切 GUIDED 前 U(7, 11) s  (計畫 ~9 s)
  · 車速 U(8, 12) m/s (計畫 10), 路口 (起點北 190 m) 前 3 m/s² 煞停
  · 切 GUIDED 時機: 早 1 s ~ 晚 1.5 s  → 離起點 531 + U(-45, +30) m
  · 雲台左右偏 U(1, 4)°, 推頭後上下多報 U(3, 7)° (12/09 實測形狀)
  · 每幀隨機掉 U(4, 12) % (12/09 DIVE 偵測率 88~96 %)
沒有模擬: 風、雲台當機/自己切模式、YOLO 誤偵測、人為操作失誤 → 另外評估.
用法: python mc_kpi.py N OUT_JSON
"""
import sys, os, math, contextlib, io, json, bisect, random
sys.path.insert(0, '/home/user/x-wing_vision_flight')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import xwing_vision_sim as XS
from xwing_vision_config import XwingVisionConfig
from vision_sim_camera import SimCar
import vision_whatif as VW
_BP0 = VW.bias_profile

P = np.load('/tmp/claude-0/s/802788482640/scratchpad/car1209/accel_profile.npy')
S_END = 190.0          # 路口 = WP4 北 150 m = 虛擬起點北 190 m
DECEL = 3.0


class MCcar(SimCar):
    def __init__(self, t_dep, vc, s_park=-57.0):
        super().__init__(0.0, 0.0, 0.0, t_start=-99, accel=None, vmax=vc)
        self.t_dep, self.s_park = t_dep, s_park
        ts = np.arange(0, 60, 0.02)
        v = np.minimum(vc, np.interp(ts, np.arange(0, 12.01, 0.5), P * vc / 10.0))
        s = s_park + np.cumsum(v) * 0.02
        # 路口前煞停: v² = 2 a (S_END − s)
        vb = np.sqrt(np.maximum(0.0, 2 * DECEL * (S_END - s)))
        v2 = np.minimum(v, vb)
        s2 = s_park + np.cumsum(v2) * 0.02
        s2 = np.minimum(s2, S_END)
        self._ts, self._s, self._v = ts, s2, v2

    def dist_speed(self, t):
        tau = t - self.t_dep
        if tau <= 0:
            return self.s_park, 0.0
        return float(np.interp(tau, self._ts, self._s)), float(np.interp(tau, self._ts, self._v))


LOG = []


class MCcam(VW.BiasCam):
    YAW_BIAS = 2.0
    PB_AMP = 5.0

    def __init__(self, **kw):
        kw['yaw_bias_deg'] = self.YAW_BIAS
        super().__init__(**kw)

    def step(self, t, dt, ac, car):
        cap = t >= self._next_cap
        super().step(t, dt, ac, car)
        if cap:
            cn, ce, _, _ = car.now(t)
            pix = self._project(ac, cn, ce, self.pitch)
            if pix is None:
                LOG.append((t, False, 99.0, 99.0))
            else:
                u, v, _ = pix
                LOG.append((t, 0 <= u < self.w and 0 <= v < self.h,
                            math.degrees(math.atan((u - self.cx) / self.fx)),
                            math.degrees(math.atan((v - self.cy) / self.fy))))


def one(rng):
    p = dict(t_dep=-rng.uniform(float(os.environ.get('TD_LO', 7)), float(os.environ.get('TD_HI', 11))), vc=rng.uniform(8, 12), gd=531 + rng.uniform(-45, 30),
             yb=rng.uniform(1, 4), pb=rng.uniform(3, 7), drop=rng.uniform(0.04, 0.12),
             seed=rng.randrange(10 ** 6))
    LOG.clear()
    XS.SimCar = lambda n0, e0, h, **kw: MCcar(p['t_dep'], p['vc'])
    VW.BiasCam.BIAS_ON = True
    MCcam.YAW_BIAS, MCcam.PB_AMP = p['yb'], p['pb']
    VW.bias_profile = lambda d, k=p['pb'] / 5.0: _BP0(d) * k
    XS.SimGimbalCamera = MCcam
    with contextlib.redirect_stdout(io.StringIO()):
        res = XS.simulate(cfg=XwingVisionConfig(), vision=os.environ.get('VISION', '1') == '1', car_case='virtual',
                          guided_dist=p['gd'] + 90.0, dropout=p['drop'], seed=p['seed'])
    tr = res['traj']
    t_push = next((x['t'] for x in tr if x['mode'] == 'PRE_DIVE'), None)
    t_po = next((x['t'] for x in tr if x['mode'] in ('PULLOUT', 'ABORT')), None)
    out = dict(p, abort=res['abort'] or '', pushed=t_push is not None, min_agl=res['min_agl'],
               miss=(res['miss_car'] or {}).get('miss_total'))
    if t_push is None or t_po is None:
        out.update(kpi_move=False, kpi_frame=False)
        return out
    car = MCcar(p['t_dep'], p['vc'])
    vs = [car.dist_speed(t)[1] for t in np.arange(t_push, t_po, 0.05)]
    seg = [r for r in LOG if t_push <= r[0] <= t_po]
    out.update(t_push=t_push, t_po=t_po, car_v_min=min(vs),
               car_s_push=car.dist_speed(t_push)[0], car_s_po=car.dist_speed(t_po)[0],
               frame_x=max(abs(r[2]) for r in seg), frame_y=max(abs(r[3]) for r in seg),
               in_frame_pct=100 * np.mean([r[1] for r in seg]))
    # 車子 − 虛擬目標 (虛擬目標 t=0 從起點以 10 m/s 出發); 正 = 車在前面
    out['car_minus_virt_push'] = out['car_s_push'] - 10.0 * max(0.0, t_push)
    out['car_minus_virt_po'] = out['car_s_po'] - 10.0 * max(0.0, t_po)
    out['kpi_move'] = out['car_v_min'] >= 3.0
    out['kpi_frame'] = out['in_frame_pct'] == 100.0 and not res['abort']
    return out


if __name__ == '__main__':
    N = int(sys.argv[1])
    rng = random.Random(20261215)
    rows = []
    for i in range(N):
        r = one(rng)
        rows.append(r)
        if i % 20 == 0:
            print(i, {k: (round(v, 1) if isinstance(v, float) else v) for k, v in r.items()}, flush=True)
    json.dump(rows, open(sys.argv[2], 'w'))
    km = np.mean([r['kpi_move'] for r in rows]); kf = np.mean([r['kpi_frame'] for r in rows])
    both = np.mean([r['kpi_move'] and r['kpi_frame'] for r in rows])
    print(f'N={N}  車在動 {100*km:.0f}%  在畫面 {100*kf:.0f}%  兩個都達成 {100*both:.0f}%  '
          f'abort {sum(1 for r in rows if r["abort"])}  沒推頭 {sum(1 for r in rows if not r["pushed"])}')
