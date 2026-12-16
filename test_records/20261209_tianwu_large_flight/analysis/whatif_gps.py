"""what-if 視覺控制 (12/09), 車子用真正的 GPS 軌跡; 起點 = 當天的 WP4."""
import sys, os, json, math, contextlib, io
sys.path.insert(0, '/home/user/x-wing_vision_flight'); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, pandas as pd, datetime as dt
import xwing_vision_sim as XS
from xwing_vision_config import XwingVisionConfig
from vision_sim_camera import SimCar
import vision_whatif as VW

car = pd.read_csv('/tmp/claude-0/s/802788482640/scratchpad/car1209/car_track.csv')
tz = dt.timezone(dt.timedelta(hours=8))
G = {1: dt.datetime(2026,12,9,11,39,38,570000,tzinfo=tz), 2: dt.datetime(2026,12,9,11,43,27,570000,tzinfo=tz),
     3: dt.datetime(2026,12,9,11,47,17,70000,tzinfo=tz), 4: dt.datetime(2026,12,9,11,50,25,670000,tzinfo=tz)}
GD = {1: 536.0, 2: 570.0, 3: 582.0, 4: 572.0}

class GPSCar(SimCar):
    def __init__(self, gu):
        super().__init__(0.0, 0.0, 0.0, t_start=-99, accel=None, vmax=10.0)
        self.gu = gu
    def dist_speed(self, t):
        return (float(np.interp(self.gu + t, car.u, car.n)), float(np.interp(self.gu + t, car.u, car.spd)))

cfg12 = dict(MOVING_START_GPS=(23.728023, 120.379874), MOVING_HEADING_GPS=(23.7291369, 120.379874))
out = {}
for r in G:
    out[r] = {}
    for key, vision, bias in (('sim_virtual', False, False), ('vision_ideal', True, False), ('vision_bias', True, True)):
        XS.SimCar = lambda n0, e0, h, _gu=G[r].timestamp(), **kw: GPSCar(_gu)
        VW.BiasCam.BIAS_ON = bias
        XS.SimGimbalCamera = VW.BiasCam
        with contextlib.redirect_stdout(io.StringIO()):
            res = XS.simulate(cfg=XwingVisionConfig(**cfg12), vision=vision, car_case='virtual', guided_dist=GD[r] + 90.0)
        s = VW.summarize(res)
        tr = res['traj']
        vpush = next((float(np.interp(G[r].timestamp() + x['t'], car.u, car.spd)) for x in tr if x['mode'] == 'PRE_DIVE'), None)
        s['car_v_push'] = vpush
        po_t = s['pullout_t']
        s['car_v_po'] = float(np.interp(G[r].timestamp() + po_t, car.u, car.spd)) if po_t else None
        out[r][key] = dict(summary=s, traj=[{k: x[k] for k in ('t','mode','n','e','agl','car_n','car_e','detected')} for x in tr])
        print(r, key, {k: (round(v, 1) if isinstance(v, float) else v) for k, v in s.items()})
json.dump(out, open(sys.argv[1], 'w'))
