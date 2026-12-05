"""Single frozen final comparison for GSE Steps 15-16."""
import argparse
from datetime import datetime, timezone
from hashlib import sha256
from pathlib import Path
from time import perf_counter
from types import FunctionType
import platform
import numpy as np
import scipy, casadi
from geometric_estimation.experiments.attitude_disturbance_extension import runner,summary
from geometric_estimation.experiments.attitude_closed_loop import streams
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.persistent_load_diagnosis import read,write,trace_metrics
from geometric_estimation.filters.attitude_disturbance import DisturbanceEKF

SEEDS=tuple(range(945101,945109))
CONDS=("iid","constant","constant-outage")
ARMS=("baseline","candidate")
GATES=dict(iid_hold_max_delta=.10,constant_hold_max_delta=-.25,
           max_fallback_delta=.02,filter_p95_ratio=1.15,solver_p95_ratio=1.15)

def decisions(rows, condition, results):
    n=len(SEEDS)
    ok=results["ok"]==n
    r=results
    tol=GATES["iid_hold_max_delta"] if condition=="iid" else GATES["constant_hold_max_delta"]
    return dict(complete=ok, hold=None if condition.endswith("outage") else ok and r["delta_deg"]<=tol,
      settling=ok and r["settled"][1]>=r["settled"][0], torque=ok and r["violations"][1]==0,
      fallback=ok and r["fallback"][1]-r["fallback"][0]<=GATES["max_fallback_delta"],
      filter_latency=ok and r["filter_p95"][1]<=GATES["filter_p95_ratio"]*r["filter_p95"][0],
      solver_latency=ok and r["solver_p95"][1]<=GATES["solver_p95_ratio"]*r["solver_p95"][0])

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--profile",type=Path,default=Path("results/attitude-disturbance-profile-after.json"))
    p.add_argument("--repeat-of", help="Use once only for a documented infrastructure interruption.")
    a=p.parse_args()
    prof=read(a.profile)
    candidate=DisturbanceEKF
    if prof["accepted"]:
        from geometric_estimation.filters.attitude_disturbance_fast import FastDisturbanceEKF
        candidate=FastDisturbanceEKF
    run=FunctionType(runner.__code__,dict(runner.__globals__,DisturbanceEKF=candidate))
    old=Path("results/attitude-disturbance-extension")
    frozen=read(old/"protocol.json")
    assert not set(SEEDS)&(set(frozen["heldout"])|set(frozen["dev"]))
    cfg=frozen["config"]
    walk=read(old/"freeze.json")["walk_nm_sqrt_s"]
    plant,sensors,base,mpc,protocol,e=(cfg[k] for k in ("attitude_truth","attitude_sensors",
        "attitude_pointing_baseline","attitude_mpc","attitude_closed_loop","attitude_ekf"))
    e=dict(e,load_prior_half_width_nm=frozen["half_width"])
    ref=slew_hold_truth(plant,sensors["slew_hold"])[0]
    stride=round(sensors["gyro_hz"]*plant["control_period_s"])
    count=plant["control_intervals"]
    ctr=NominalMPC(plant,ref,base,mpc)
    jobs=[(seed,cond,arm) for i,seed in enumerate(SEEDS) for j,cond in enumerate(CONDS)
          for arm in (ARMS if (i+j)%2==0 else ARMS[::-1])]
    out=a.output
    out.mkdir(parents=True,exist_ok=False)
    src=Path("src/geometric_estimation")
    files=[f for f in sorted(src.rglob("*.py"))]
    manifest=dict(seeds=SEEDS,conditions=CONDS,arm_order=jobs,gates=GATES,config=cfg,half_width=frozen["half_width"],
                  candidate=candidate.__name__,walk_nm_sqrt_s=walk,deadline_ms=mpc["deadline_ms"],
                  profile_file=str(a.profile),profile_sha256=sha256(a.profile.read_bytes()).hexdigest(),
                  effect="candidate minus baseline; trial-level paired descriptive bootstrap (10000 draws; seed 94449)",
                  timing="median of trial-level p95; serial prediction+update and solver solve as Step 13",
                  repeat_policy="One new-directory full repeat on identical seeds/order only for external infrastructure interruption; preserve original; no repeats for timing, fallback or numerical estimator/solver failure.",
                  repeat_of=a.repeat_of,
                  environment=dict(platform=platform.platform(),processor=platform.processor(),python=platform.python_version(),
                    numpy=np.__version__,scipy=scipy.__version__,casadi=casadi.__version__),
                  source_sha256={f.as_posix():sha256(f.read_bytes()).hexdigest() for f in files})
    write(out/"protocol.json",manifest)
    (out/"frozen-source").mkdir()
    for f in files:
        dst=out/"frozen-source"/f.relative_to(src)
        dst.parent.mkdir(exist_ok=True,parents=True)
        dst.write_bytes(f.read_bytes())
    rows=[]
    start=perf_counter()
    utc=datetime.now(timezone.utc).isoformat()
    def progress(status,job=None):
        write(out/"progress.json",dict(status=status,current=job,completed=len(rows),total=len(jobs),
                                     elapsed_s=perf_counter()-start,started_utc=utc,
                                     updated_utc=datetime.now(timezone.utc).isoformat()))
    try:
        for seed,c,arm in jobs:
            key=f"{seed}-{c}-{arm}"
            progress("running",key)
            t0=perf_counter()
            case=dict(protocol["scenarios"]["slew_outage" if c.endswith("outage") else "nominal_sensor"],
                      disturbance_half_width_nm=frozen["half_width"],disturbance_temporal_model=c.split("-")[0])
            b,gn,on,d=streams(seed,count*stride+1,count,sensors,case)
            h=sha256(b"".join(x.tobytes() for x in (b,gn,on,d))).hexdigest()
            ctr.last,ctr.records=None,[]
            ctr(0,ref.rotation_b_to_i[0],ref.rate_body_rad_s[0])
            ctr.last,ctr.records=None,[]
            times,loads=[],[]
            x,tr=run(arm,walk,None,stride,times,loads)(
                plant,ref,sensors,e,base,dict(protocol,seed=seed),case,"multiplicative",ctr)
            if tr is not None:
                ll=np.asarray(loads)
                er=ll-d[np.minimum(np.arange(len(ll))//stride,count-1)]
                rms=lambda v:float(np.sqrt(np.mean(np.sum(v*v,axis=-1))))
                rec=ctr.records
                x.update(**trace_metrics(tr,rec,cfg),
                    fallback_fraction=sum(bool(y["fallback"]) for y in rec)/count,
                    filter_p95_ms=float(np.percentile(times,95)),
                    torque_rmse_nm=rms(er),torque_hold_rmse_nm=rms(er[6*sensors["gyro_hz"]:]),
                    iterative_fallbacks=sum(bool(y["fallback"]) and y["solver_status"]=="Maximum_Iterations_Exceeded" for y in rec),
                    deadline_fallbacks=sum(y["fallback"]=="late_solution" for y in rec))
                np.savez_compressed(out/(key+".npz"),**tr,estimate_load_nm=ll,filter_predict_update_ms=times,
                                    gyro_noise=gn,orientation_noise=on)
            write(out/(key+"-solver.json"),ctr.records)
            rows.append(dict(seed=seed,condition=c,arm=arm,key=key,**x,matching_sha256=h,wall_s=perf_counter()-t0))
            write(out/"trials.json",rows)
            print(f"{len(rows)}/{len(jobs)} {key} {rows[-1]['wall_s']:.1f}s",flush=True)
        cells={}
        for c in CONDS:
            r=summary(rows,"candidate",c)
            group={(x["seed"],x["arm"]):x for x in rows if x["condition"]==c}
            r["paired_settling_losses"]=[s for s in SEEDS if group[s,"baseline"].get("meets_settling_gate")
                                      and not group[s,"candidate"].get("meets_settling_gate")]
            for k in ("iterative_fallbacks","deadline_fallbacks","iteration_limits","late_decisions"):
                r[k]=[sum(group[s,arm].get(k,0) for s in SEEDS) for arm in ARMS]
            cells[c]=r
        gates={c:decisions(rows,c,cells[c]) for c in CONDS}
        write(out/"summary.json",dict(results=cells,gates=gates,passes=all(v is not False for g in gates.values() for v in g.values())))
        progress("complete")
    except BaseException:
        progress("error")
        raise
if __name__=="__main__":
    main()
