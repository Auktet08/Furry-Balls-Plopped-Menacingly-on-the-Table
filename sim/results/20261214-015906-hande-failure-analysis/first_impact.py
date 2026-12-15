import json, math, sys
import numpy as np
from sim.config import RunConfig
from sim import sweep
if __name__ == "__main__":
    cfgs = sweep.drop_set(RunConfig(), 200, 0)
    out = []
    for c, (s, log) in zip(cfgs, sweep.run_many(cfgs, logs=True)):
        b = log["bounces"]
        c0 = log["commits"][0] if log["commits"] else None
        out.append(dict(pass_=s["pass"], failure=s["failure"], survival=s["survival_s"],
                        first_err=s["first_timing_err_ms"],
                        tilt0=c0 and c0.get("tilt_deg"), nfr0=c0 and c0["n_frames"],
                        bias=math.hypot(*c.drop.tilt_bias_deg),
                        vout0=float(np.hypot(*b[0]["v_out"][:2])) if b else None,
                        vin0=float(np.hypot(*b[0]["v_in"][:2])) if b else None,
                        off0=float(1000 * np.hypot(*b[0]["offset"])) if b else None))
    json.dump(out, open(sys.argv[1], "w"))
