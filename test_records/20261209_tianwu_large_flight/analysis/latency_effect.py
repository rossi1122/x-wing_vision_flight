"""影像延遲對 DIVE 命令的影響: 有延遲 (實際收到的時間) vs 沒延遲 (把量測往前移到取像時刻)."""
import sys, types, json
sys.path.insert(0, '/home/user/x-wing_vision_flight/xwing_plot'); sys.path.insert(0, '/home/user/x-wing_vision_flight')
import numpy as np
import xwing_plot_report as XR
L = XR.Log.load(sys.argv[1])
args = types.SimpleNamespace(gimbal_pitch_sign=1.0, gimbal_pitch_offset=0.0, gimbal_roll_sign=1.0, full=False)
K = XR.C('K_LAT_TO_RUDDER'); FX, FY, CX, CY = XR._virt_intrinsics()
out = {}
for run in XR.runs_of(L):
    R = XR.Run(L, run); d = R.m('DIVE'); t = R.t
    gu, gv, gok, age = XR.gimbal_to_virtual(R, args)
    a_ms = np.nanmedian(np.where(gok & d, age, np.nan))
    # 沒延遲: 在時間 t 用 t+age 收到的量測 (= 在 t 拍到的)
    ok = gok & np.isfinite(gu)
    shift = a_ms / 1000.0
    gu0 = np.interp(t + shift, t[ok], gu[ok]); gv0 = np.interp(t + shift, t[ok], gv[ok])
    ok0 = np.interp(t + shift, t, ok.astype(float)) > 0.5
    r1 = XR.replay_pid(R, gu, gv, gok); r0 = XR.replay_pid(R, gu0, gv0, ok0)
    dp = (r1[0] - r0[0])[d]; dr = ((r1[1] - r0[1]) * K)[d]
    vdeg = np.degrees(np.arctan((gv0 - CY) / FY))[d]; udeg = np.degrees(np.arctan((gu0 - CX) / FX))[d]
    dt = np.gradient(t[d])
    vrate = np.nanmedian(np.abs(np.gradient(vdeg) / dt)); urate = np.nanmedian(np.abs(np.gradient(udeg) / dt))
    st = lambda x: (float(np.nanmean(np.abs(x))), float(np.nanmax(np.abs(x))))
    out[run] = dict(delay_ms=float(a_ms), pitch_meanabs_max=st(dp), rud_meanabs_max=st(dr),
                    v_rate_dps=float(vrate), u_rate_dps=float(urate),
                    v_err_from_delay=float(vrate * shift), u_err_from_delay=float(urate * shift))
    print(run, {k: (tuple(round(x, 2) for x in v) if isinstance(v, tuple) else round(v, 2)) for k, v in out[run].items()})
json.dump(out, open(sys.argv[2], 'w'), indent=1)
