"""Profile Step 14 on frozen Step 13 logs (no final-evaluation seeds)."""
import argparse
import cProfile
from collections import Counter
import json
from pathlib import Path
import pstats
from time import perf_counter_ns
import numpy as np
from geometric_estimation.filters.attitude import AttitudeEKF
from geometric_estimation.filters.attitude_disturbance import DisturbanceEKF
from geometric_estimation.experiments.persistent_load_diagnosis import read,write
from geometric_estimation.models.rigid_body import simulate_rigid_body

ROOT=Path("results/attitude-disturbance-extension")
LIMITS=dict(rotation_entry=2e-11,rate=2e-11,bias=2e-11,load=2e-11,covariance=2e-11)
ARCHIVE=("heldout-944101-iid-baseline","heldout-944104-constant-outage-baseline")
REPEATS=5
WARM=150
MIN_SPEEDUP=.05

def replay(f, trace,h,stride,capture=False):
    gy,ori,mask,inputs=trace
    data=([],[],[],[],[]) if capture else None
    def keep():
        for out,v in zip(data,(f.mean.rotation(),f.mean.rate,f.mean.bias,f.load,f.p)):
            out.append(v.copy())
    f.update(gy[0],ori[0] if mask[0] else None)
    if capture: keep()
    times=[]
    for k in range(1,len(mask)):
        t=perf_counter_ns()
        f.predict(inputs[(k-1)//stride],h,bias_tick=True)
        f.update(gy[k],ori[k] if mask[k] else None)
        times.append((perf_counter_ns()-t)/1e6)
        if capture: keep()
    if capture: return [np.asarray(x) for x in data]
    return float(np.percentile(times[WARM:],95))

def breakdown():
    rows=read(ROOT/"trials.json")
    out={}
    for arm in ("baseline","candidate"):
        picks=[r for r in rows if r["split"]=="heldout" and r["condition"]=="iid" and r["arm"]==arm]
        c=Counter()
        for r in picks:
            cells=read(ROOT/(r["key"]+"-solver.json"))
            for s in cells:
                lim=s["solver_status"]=="Maximum_Iterations_Exceeded"
                late=s["decision_ms"]>50
                back=s["fallback"]
                c["ticks"]+=1
                c["fallbacks"]+=back is not None
                c["iteration_events"]+=lim
                c["deadline_events"]+=late
                c["overlap_events"]+=lim and late
                if back is not None:
                    c[f"reason:{back}"]+=1
                    c[f"status:{s['solver_status']}"]+=1
        out[arm]=dict(c)
    return out

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--optimized",action="store_true")
    a=p.parse_args()
    cfg=read(ROOT/"protocol.json")
    ek=dict(cfg["config"]["attitude_ekf"],load_prior_half_width_nm=cfg["half_width"])
    walk=read(ROOT/"freeze.json")["walk_nm_sqrt_s"]
    h=1/cfg["config"]["attitude_sensors"]["gyro_hz"]
    stride=round(cfg["config"]["attitude_truth"]["control_period_s"]/h)
    data={}
    for key in ARCHIVE:
        with np.load(ROOT/(key+".npz"),allow_pickle=False) as x:
            data[key]=tuple(x[n] for n in ("gyro_rad_s","orientation_b_to_i","orientation_available","applied_nm"))
    factories={"baseline":lambda:AttitudeEKF("multiplicative",ek),
               "original":lambda:DisturbanceEKF(ek,walk)}
    equivalence={}
    if a.optimized:
        from geometric_estimation.filters.attitude_disturbance_fast import FastDisturbanceEKF
        factories["optimized"]=lambda:FastDisturbanceEKF(ek,walk)
        n=600
        u=np.zeros((n,3))
        u[100:200,0]=.04
        u[200:300,1]=-.035
        d=np.broadcast_to([.002,-.0025,.0018],u.shape)
        tr=simulate_rigid_body(ek["inertia_kg_m2"],np.eye(3),np.zeros(3),u,d,[1,1,1],h,1)
        mask=np.arange(n+1)%20==0
        mask[180:400]=False
        noiseless=(tr.rate_body_rad_s+[.006,-.008,.003],tr.rotation_b_to_i,mask,u)
        for key,t in {**data,"deterministic-outage":noiseless}.items():
            s=1 if key=="deterministic-outage" else stride
            x=replay(factories["original"](),t,h,s,True)
            y=replay(factories["optimized"](),t,h,s,True)
            summary={k:float(np.max(abs(v-w))) for k,v,w in zip(LIMITS,x,y)}
            summary["pass"]=all(summary[k]<=lim for k,lim in LIMITS.items())
            summary["min_cov_eigenvalue"]=float(np.min(np.linalg.eigvalsh(y[-1])))
            summary["pass"] &= summary["min_cov_eigenvalue"]>0
            equivalence[key]=summary
    prof={}
    times={}
    for key,t in data.items():
        order=list(factories)
        times[key]={k:[] for k in order}
        for k in order:
            f=factories[k]()
            c=cProfile.Profile()
            c.runcall(replay,f,t,h,stride)
            stats=pstats.Stats(c).stats
            entries=sorted(stats.items(),key=lambda kv:kv[1][3],reverse=True)
            prof[key+"/"+k]=[dict(file=Path(f).name,line=i,name=n,self_s=v[2],cum_s=v[3],calls=v[1])
                              for (f,i,n),v in entries[:35]]
        for ii in range(REPEATS):
            for k in (order if ii%2==0 else reversed(order)):
                times[key][k].append(replay(factories[k](),t,h,stride))
    speed={key:1-float(np.median(s["optimized"]))/float(np.median(s["original"]))
           for key,s in times.items()} if a.optimized else {}
    repeatable=all(x>=MIN_SPEEDUP for x in speed.values()) and all(
        sum(x<y for x,y in zip(c["optimized"],c["original"]))>=4 for c in times.values()) if speed else False
    write(a.output,dict(timing=times,profile=prof,fallback=breakdown(),tolerances=LIMITS,
        warmup_ticks=WARM,equivalence=equivalence,minimum_median_speedup=MIN_SPEEDUP,
        speedup=speed,repeatable=repeatable,accepted=repeatable and all(x["pass"] for x in equivalence.values())))
    print(json.dumps(dict(timing=times,fallback=breakdown(),speed=speed,equivalence=equivalence)))
if __name__=="__main__":
    main()
