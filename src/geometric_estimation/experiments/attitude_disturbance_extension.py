"""GSE Steps 12–13 paired development and frozen held-out evaluation."""
import argparse
from datetime import datetime, timezone
from hashlib import sha256
from pathlib import Path
from time import perf_counter
from types import FunctionType
import numpy as np
from geometric_estimation.experiments.attitude_closed_loop import run_case,streams,angle_deg
from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.experiments.attitude_ukf import recovery
from geometric_estimation.experiments.persistent_load_diagnosis import read,write,trace_metrics
from geometric_estimation.filters.attitude import AttitudeEKF
from geometric_estimation.filters.attitude_disturbance import DisturbanceEKF
from geometric_estimation.geometry.so3 import exp_so3

DEV=(944001,944002)
HELD=tuple(range(944101,944109))
CONDS=("iid","constant","constant-outage")
ARMS=("baseline","candidate","known_load")
WALKS={"constant_candidate":0.0,"slow_candidate":0.0002}
GATES=dict(constant_hold_max_delta=-.25,iid_hold_max_delta=.10,max_settling_losses=0,
           max_added_violations=0,max_fallback_fraction_delta=.02,filter_p95_ratio=1.15,solver_p95_ratio=1.15)

def runner(arm,walk,oracle,stride,timing,estimates):
    cls=DisturbanceEKF if arm in (*WALKS,"candidate") else AttitudeEKF
    class Metered(cls):
        def __init__(self,method,cfg):
            super().__init__(cfg,walk) if cls is DisturbanceEKF else super().__init__(method,cfg)
            self.k=0
        def predict(self,applied,h,*,bias_tick):
            t=perf_counter()
            if arm=="known_load":
                applied=applied+oracle[self.k//stride]
            super().predict(applied,h,bias_tick=bias_tick)
            self.k+=1
            self.ms=1000*(perf_counter()-t)
        def update(self,gyro,orientation):
            t=perf_counter()
            super().update(gyro,orientation)
            if self.k:
                timing.append(self.ms+1000*(perf_counter()-t))
            estimates.append(self.load.copy() if cls is DisturbanceEKF else
                             oracle[min(self.k//stride,len(oracle)-1)].copy() if arm=="known_load" else np.zeros(3))
    return FunctionType(run_case.__code__,dict(run_case.__globals__,AttitudeEKF=Metered))

def summary(rows,arm,condition):
    first={x["seed"]:x for x in rows if x["condition"]==condition and x["arm"]=="baseline"}
    second={x["seed"]:x for x in rows if x["condition"]==condition and x["arm"]==arm}
    ss=sorted(first.keys()&second.keys())
    good=[s for s in ss if first[s]["failure"] is None and second[s]["failure"] is None]
    if not good:
        return dict(pairs=len(ss),ok=0)
    a,b=([i[s] for s in good] for i in (first,second))
    def mean(key): return [float(np.mean([r[key] for r in group])) for group in (a,b)]
    def med(key): return [float(np.median([r[key] for r in group])) for group in (a,b)]
    diff=np.array([b0["hold_rmse_deg"]-a0["hold_rmse_deg"] for a0,b0 in zip(a,b)])
    boot=np.random.default_rng(94449).choice(diff,size=(10000,len(diff)),replace=True).mean(axis=1)
    def counts(key): return [int(sum(r[key] for r in group)) for group in (a,b)]
    rating=dict(pairs=len(ss),ok=len(good),failed=[sum(v[s]["failure"] is not None for s in ss) for v in (first,second)],
        hold_rmse_deg=mean("hold_rmse_deg"),delta_deg=float(diff.mean()),bootstrap_95=np.percentile(boot,[2.5,97.5]).tolist(),
        settled=counts("meets_settling_gate"),violations=counts("applied_limit_violations"),
        fallback=mean("fallback_fraction"),filter_p95=med("filter_p95_ms"),solver_p95=med("solve_p95_ms"),
        torque_rmse=mean("torque_rmse_nm"),bias_rmse=mean("bias_rmse_rad_s"),attitude_rmse=mean("estimation_rmse_deg"))
    if condition.endswith("outage"):
        rating["pointing_recovered_after_outage"]=[sum(r["pointing_recovery_after_outage_s"] is not None for r in group)
                                                    for group in (a,b)]
    return rating

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    ident=read(Path("results/attitude-load-observability.json"))["cases"]
    assert ident["slew_6s"]["rank"]==12 and min(ident["slew_6s"]["profiled_load_singular_values"])>=1
    include_outage=(ident["slew_gap"]["rank"]<12 or
                    ident["slew_gap"]["singular_values"][-1]<.1*ident["slew_2s"]["singular_values"][-1])
    conds=CONDS if include_outage else CONDS[:2]
    step9=read(Path("results/attitude-load-sensitivity/config.json"))["archive"]
    cfg=step9["configs"]
    plant,sensors,base,mpc,protocol,e0=(cfg[k] for k in ("attitude_truth","attitude_sensors",
        "attitude_pointing_baseline","attitude_mpc","attitude_closed_loop","attitude_ekf"))
    e0=dict(e0,load_prior_half_width_nm=step9["half_width"])
    reference,_=slew_hold_truth(plant,sensors["slew_hold"])
    ctrl=NominalMPC(plant,reference,base,mpc)
    stride=round(sensors["gyro_hz"]*plant["control_period_s"])
    count=plant["control_intervals"]
    out=a.output
    out.mkdir(parents=True,exist_ok=False)
    total=len(DEV)*2*(2+len(WALKS))+len(HELD)*len(conds)*len(ARMS)
    files=[Path(__file__),Path(__file__).with_name("attitude_load_observability.py"),
           Path(__file__).parent.parent/"filters"/"attitude_disturbance.py"]
    manifest=dict(dev=DEV,heldout=HELD,conditions=conds,config=cfg,half_width=step9["half_width"],
                  walks=WALKS,gates=GATES,source_sha256={f.name:sha256(f.read_bytes()).hexdigest() for f in files},
                  deadline_ms=mpc["deadline_ms"],timing="median of trial-level p95; serial filter predict+update and solver solve",
                  selection="successful dev seeds then constant-load hold RMSE, lexical tiebreak; iid is a held-out gate",
                  scoring="matched seeds; true load is received only by diagnostic oracle")
    write(out/"protocol.json",manifest)
    rows=[]
    start=perf_counter()
    utc=datetime.now(timezone.utc).isoformat()
    def progress(status,job=None):
        write(out/"progress.json",dict(status=status,current=job,completed=len(rows),total=total,
                                     elapsed_s=perf_counter()-start,started_utc=utc,
                                     updated_utc=datetime.now(timezone.utc).isoformat()))
    def job(split,seed,cond,arm,walk=None):
        key=f"{split}-{seed}-{cond}-{arm}"
        progress("running",key)
        start_job=perf_counter()
        law=cond.split("-")[0]
        scenario=protocol["scenarios"]["slew_outage" if cond.endswith("outage") else "nominal_sensor"]
        case=dict(scenario,disturbance_half_width_nm=step9["half_width"],disturbance_temporal_model=law)
        bias,gn,on,d=streams(seed,count*stride+1,count,sensors,case)
        fingerprints=sha256(b"".join(x.tobytes() for x in (bias,gn,on,d))).hexdigest()
        ctrl.last,ctrl.records=None,[]
        ctrl(0,reference.rotation_b_to_i[0],reference.rate_body_rad_s[0])
        ctrl.last,ctrl.records=None,[]
        t,loads=[],[]
        metrics,arrays=runner(arm,walk,d if arm=="known_load" else None,stride,t,loads)(
            plant,reference,sensors,e0,base,dict(protocol,seed=seed),case,"multiplicative",ctrl)
        if arrays is not None:
            estimated_load=np.asarray(loads)
            expected_mask=(np.arange(count*stride+1)%(sensors["gyro_hz"]//sensors["orientation_hz"])==0)
            if case["outage_s"]:
                aa,bb=(round(x*sensors["gyro_hz"]) for x in case["outage_s"])
                expected_mask[aa:bb]=False
            np.testing.assert_array_equal(arrays["orientation_available"],expected_mask)
            np.testing.assert_array_equal(arrays["truth_bias"],bias)
            np.testing.assert_array_equal(arrays["external_disturbance_nm"],d)
            np.testing.assert_allclose(arrays["gyro_rad_s"],arrays["truth_rate"]+bias+gn,atol=1e-14,rtol=0)
            rots=arrays["truth_rotation"][expected_mask]@np.stack([exp_so3(v) for v in on[expected_mask]])
            np.testing.assert_allclose(arrays["orientation_b_to_i"][expected_mask],rots,atol=1e-14,rtol=0)
            target=d[np.minimum(np.arange(len(loads))//stride,count-1)]
            tor_err=estimated_load-target
            rm=lambda e:float(np.sqrt(np.mean(np.sum(e*e,axis=-1))))
            assert np.isfinite(estimated_load).all() and len(t)==len(loads)-1 and len(ctrl.records)==count
            metrics.update(**trace_metrics(arrays,ctrl.records,cfg), filter_p95_ms=float(np.percentile(t,95)),
                fallback_fraction=sum(bool(x["fallback"]) for x in ctrl.records)/count,
                torque_rmse_nm=rm(tor_err),torque_hold_rmse_nm=rm(tor_err[6*sensors["gyro_hz"]:]))
            if arm=="known_load":
                assert metrics["torque_rmse_nm"]==0
            np.savez_compressed(out/(key+".npz"),**arrays,estimate_load_nm=estimated_load,
                                filter_predict_update_ms=t,gyro_noise=gn,orientation_noise=on)
        write(out/(key+"-solver.json"),ctrl.records)
        rows.append(dict(seed=seed,split=split,condition=cond,arm=arm,key=key,**metrics,
                         matching_sha256=fingerprints,wall_s=perf_counter()-start_job))
        write(out/"trials.json",rows)
        print(f"{len(rows)}/{total} {key} {rows[-1]['wall_s']:.1f}s",flush=True)
    try:
        for i,seed in enumerate(DEV):
            batch=[(cond,arm) for cond in conds[:2] for arm in ("baseline",*WALKS,"known_load")]
            for cond,arm in (batch if i%2==0 else reversed(batch)):
                job("dev",seed,cond,arm,WALKS.get(arm))
        dev={arm:{c:summary(rows,arm,c) for c in conds[:2]} for arm in WALKS}
        pick=min(WALKS,key=lambda arm:(-sum(x["ok"] for x in dev[arm].values()),
                                     dev[arm]["constant"].get("hold_rmse_deg",[None,1e6])[1],arm))
        write(out/"freeze.json",dict(candidate=pick,walk_nm_sqrt_s=WALKS[pick],dev=dev,
                                     heldout=HELD,conditions=conds,gates=GATES))
        for i,seed in enumerate(HELD):
            batch=[(c,arm) for c in conds for arm in ARMS]
            for cond,arm in (batch if i%2==0 else reversed(batch)):
                job("heldout",seed,cond,arm,WALKS[pick] if arm=="candidate" else None)
        final=[r for r in rows if r["split"]=="heldout"]
        results={arm:{c:summary(final,arm,c) for c in conds} for arm in ARMS[1:]}
        gate={}
        for c,r in results["candidate"].items():
            complete=r["ok"]==len(HELD)
            gate[c]=dict(complete=complete, tracking=complete and r["delta_deg"]<=GATES[
                  "iid_hold_max_delta" if c=="iid" else "constant_hold_max_delta"],
                  robust=complete and r["settled"][1]>=r["settled"][0] and r["violations"][1]<=r["violations"][0]
                    and r["fallback"][1]-r["fallback"][0]<=.02,
                  timing=complete and r["filter_p95"][1]<=1.15*r["filter_p95"][0]
                    and r["solver_p95"][1]<=1.15*r["solver_p95"][0])
        for split in ("dev","heldout"):
            split_rows=[r for r in rows if r["split"]==split]
            for seed,cond in set((r["seed"],r["condition"]) for r in split_rows):
                assert len({r["matching_sha256"] for r in split_rows if (r["seed"],r["condition"])==(seed,cond)})==1
        write(out/"summary.json",dict(results=results,gates=gate,candidate_passes=all(all(g.values()) for g in gate.values())))
        progress("complete")
    except BaseException:
        progress("error")
        raise

if __name__=="__main__":
    main()
