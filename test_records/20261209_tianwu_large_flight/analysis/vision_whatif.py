"""如果 12/09 用真實視覺控制: 用 xwing_vision_sim 的閉迴路模擬 (同一套狀態機 / VisionSource),
放進今天量到的條件, 跟實際飛的 (虛擬控制) 比.

每趟條件 (從今天的 log 估):
  · 切 GUIDED 時離 WP4 的距離 (536 / 570 / 582 / 572 m)
  · 車子: 切 GUIDED 時在 WP4 北方 s0 m, 車速 v, 開到路口 (WP4 北方 135 m) 停住
  · 雲台: 田屋大 fx 1837; 推頭 (切鎖定) 後回報角度多報往下 ~5°, 3~4 s 慢慢回來
    (12/09 實測: 鎖定後 0.8 s 開始, 1.6~2 s 最大 +5°, 之後慢慢變小)
  · 沒有風 (模擬器沒有風; 今天有 3~5 m/s 西北風)
"""
import sys, os, math, json
REPO = '/home/user/x-wing_vision_flight'
sys.path.insert(0, REPO)
import contextlib, io
import numpy as np
import xwing_vision_sim as XS
from vision_sim_camera import SimCar, SimGimbalCamera

STOP_S = 135.0
RUNS = {  # run: (guided_dist, car s0 at GUIDED, car speed)
    1: (536.0, 94.0, 10.0),
    2: (570.0, 83.0, 4.0),
    3: (582.0, 65.0, 6.4),
    4: (572.0, 51.0, 6.5),
}


class StopCar(SimCar):
    """已經在開的車 (t=-3 s 起就在跑), 開到路口停住."""
    def __init__(self, n0, e0, heading_deg, s0=0.0, v=8.0, s_stop=STOP_S, **kw):
        super().__init__(n0, e0, heading_deg, t_start=-99, accel=None, vmax=v)
        self.s0, self.v, self.s_stop = s0, v, s_stop
        self.n0 = self.e0 = 0.0

    def dist_speed(self, t):
        s = self.s0 + self.v * t
        if s >= self.s_stop:
            return self.s_stop, 0.0
        return s, self.v


def bias_profile(dt_lock):
    """切鎖定後幾秒 → 雲台回報多往下幾度 (12/09 實測形狀)."""
    if dt_lock is None or dt_lock < 0.8:
        return 0.0
    if dt_lock < 2.0:
        return 5.0 * (dt_lock - 0.8) / 1.2
    return 5.0 * math.exp(-(dt_lock - 2.0) / 3.0)


class BiasCam(SimGimbalCamera):
    BIAS_ON = True

    def __init__(self, **kw):
        kw.update(fx=1837.0, fy=1837.0, detect_range_m=1300.0)
        super().__init__(**kw)
        self._t_lock = None

    def step(self, t, dt, ac, car):
        if self.mode == 2 and self._t_lock is None:
            self._t_lock = t
        if self.mode != 2:
            self._t_lock = None
        self.pitch_bias = bias_profile(t - self._t_lock if self._t_lock is not None else None) \
            if self.BIAS_ON else 0.0
        super().step(t, dt, ac, car)


def run_case(r, vision, bias):
    gd, s0, v = RUNS[r]
    XS.CAR_CASES['today'] = dict(s0=0.0, t_start=0.0, accel=None, vmax=v, present=True)

    def car_factory(n0, e0, heading, **kw):
        return StopCar(n0, e0, heading, s0=s0, v=v)
    XS.SimCar = car_factory
    BiasCam.BIAS_ON = bias
    XS.SimGimbalCamera = BiasCam
    with contextlib.redirect_stdout(io.StringIO()):
        # 模擬器從切 GUIDED 前 3 s 開始飛 → 起點再往後 3 s × 30 m/s, 切 GUIDED 時才是實際距離
        res = XS.simulate(vision=vision, car_case='today', guided_dist=gd + 90.0)
    return res


def summarize(res):
    p = res['predive'] or {}
    m = res['miss_car'] or {}
    tr = res['traj']
    po = res['pullout'] or {}
    car_at_push = next((x['car_n'] for x in tr if x['mode'] == 'PRE_DIVE'), None)
    car_at_po = next((x['car_n'] for x in tr if x['mode'] == 'PULLOUT'), None)
    return dict(push_t=p.get('t'), push_true=p.get('true'), push_los=p.get('los'),
                gamma=res['dive_gamma'], vmax=res['max_V'], min_agl=res['min_agl'],
                miss=m.get('miss_total'), miss_lon=m.get('miss_lon'), miss_lat=m.get('miss_lat'),
                pullout_t=po.get('t'), car_push=car_at_push, car_pullout=car_at_po,
                abort=res['abort'])


if __name__ == '__main__':
    out = {}
    for r in RUNS:
        out[r] = {}
        for key, vision, bias in (('sim_virtual', False, False), ('vision_ideal', True, False),
                                  ('vision_bias', True, True)):
            res = run_case(r, vision, bias)
            out[r][key] = dict(summary=summarize(res),
                               traj=[{k: x[k] for k in ('t', 'mode', 'n', 'e', 'agl', 'car_n',
                                                        'car_e', 'detected')} for x in res['traj']])
            s = out[r][key]['summary']
            print(r, key, {k: (round(v, 1) if isinstance(v, float) else v) for k, v in s.items()})
    json.dump(out, open(sys.argv[1], 'w'))
