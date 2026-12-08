"""Offline parity and binding-inclusive timing on archived synthetic logs."""
import argparse
import gc
import json
from pathlib import Path
import platform
import subprocess
from time import perf_counter_ns
import numpy as np
from scipy.spatial.transform import Rotation
import gse_native as native
from geometric_estimation.filters.attitude import AttitudeEKF, right_jacobian
from geometric_estimation.geometry.so3 import exp_so3, log_so3
from geometric_estimation.models.attitude_sensors import SensorReplay

def ary(x):
    return None if x is None else np.ascontiguousarray(x, dtype=np.float64)

def native_filter(cfg):
    return native.Mekf({k: ary(v) if isinstance(v,list) else v for k,v in cfg.items()})

def archived(path):
    log=SensorReplay.load(path)
    data=[]
    prev=0
    torque=None
    for evt in log.events():
        h=(evt.tick-prev)/log.tick_hz
        gyro=ary(evt.gyro_rad_s)
        data.append((h,torque,gyro,ary(evt.orientation_b_to_i),gyro is not None))
        if evt.next_applied_body_nm is not None:
            torque=ary(evt.next_applied_body_nm)
        prev=evt.tick
    return data

def py_step(f,h,u,g,o,tick):
    if h:
        f.predict(u,h,bias_tick=tick)
    f.update(g,o)

def check_pair(cfg,data):
    ref=AttitudeEKF("multiplicative",cfg)
    core=native_filter(cfg)
    errors=np.zeros(4)
    for args in data:
        py_step(ref,*args)
        core.step(*args)
        r,w,b,p=core.snapshot()
        ds=Rotation.from_matrix(ref.mean.rotation().T@r).as_rotvec()
        errors=np.maximum(errors,[np.linalg.norm(ds),np.max(abs(w-ref.mean.rate)),
            np.max(abs(b-ref.mean.bias)),np.max(abs(p-ref.p))])
        np.testing.assert_allclose(r.T@r,np.eye(3),rtol=0,atol=1e-12)
        np.testing.assert_allclose(p,p.T,rtol=0,atol=1e-13)
        assert np.linalg.det(r)>0 and np.linalg.cholesky(p).shape==(9,9)
    if np.any(errors>np.array([2e-10,2e-10,2e-10,2e-11])):
        raise AssertionError(errors)
    return dict(events=len(data),
        Max_abs=dict(zip(("attitude_rad","rate_rad_s","bias_rad_s","covariance_entry"),errors.tolist())))

def guards(cfg):
    axis=np.array([1.,2.,3.])/np.sqrt(14.)
    for ang in (0.,1e-10,9.99e-4,1.001e-3,.7,np.pi-1e-9,np.pi,4.):
        u=ang*axis
        np.testing.assert_allclose(native.exp_so3(u),exp_so3(u),atol=2e-15,rtol=0)
        r=exp_so3(u)
        np.testing.assert_allclose(native.log_so3(r),log_so3(r),atol=3e-14,rtol=0)
        np.testing.assert_allclose(native.right_jacobian(u),right_jacobian(u),atol=3e-15,rtol=0)
    core=native_filter(cfg)
    R,w,b,p=core.snapshot()
    for args in ((float("nan"),None,None,None,False),
                 (0,None,np.zeros(3,dtype=np.float32),None,False),
                 (0,None,np.zeros(6)[::2],None,False),
                 (0,None,None,np.eye(3)*1.01,False),
                 (0,None,None,ary(R@exp_so3(np.array([np.pi,0.,0.]))),False)):
        try:
            core.step(*args)
        except (ValueError,RuntimeError):
            pass
        else:
            raise AssertionError("invalid input accepted")
        for new,old in zip(core.snapshot(),(R,w,b,p)):
            np.testing.assert_array_equal(new,old)
    u=np.array([.08,-.04,.06])
    full=dict(cfg,inertia_kg_m2=[[1.8,.12,.05],[.12,2.3,-.07],[.05,-.07,3.1]])
    check_pair(full,[(.007,u,None,None,False),(.011,u,None,ary(R@exp_so3(axis*.1)),False),
                     (.009,u,np.zeros(3),None,True),(.012,u,np.zeros(3),ary(R),True)])

def stats(samples):
    a=np.asarray(samples)/1000
    return dict(zip(("p50_us","p95_us","p99_us","max_us","calls_above_10us","calls"),
             [*np.percentile(a,[50,95,99]).tolist(),float(a.max()),int(np.sum(a>10)),len(a)]))

def timed(cfg,data,repeats):
    names=("python","native")
    records={name:{"all":[],"gyro":[],"joint":[]} for name in names}
    def entry(name):
        if name=="python":
            f=AttitudeEKF("multiplicative",cfg)
            return lambda *a:py_step(f,*a)
        return native_filter(cfg).step
    for name in names:
        step=entry(name)
        for args in data[:200]:step(*args)
    was=gc.isenabled()
    gc.disable()
    try:
        for rep in range(repeats):
            for name in (names if rep%2==0 else names[::-1]):
                step=entry(name)
                for args in data:
                    start=perf_counter_ns()
                    step(*args)
                    elapsed=perf_counter_ns()-start
                    records[name]["all"].append(elapsed)
                    records[name]["joint" if args[3] is not None else "gyro"].append(elapsed)
    finally:
        if was:gc.enable()
    return {name:{k:stats(v) for k,v in r.items()} for name,r in records.items()}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--out",type=Path,default=Path("benchmark.json"))
    p.add_argument("--repeats",type=int,default=5)
    a=p.parse_args()
    assert a.repeats>=1
    cfg=json.loads((a.root/"configs/attitude_ekf.json").read_bytes())
    guards(cfg)
    cases={}
    for folder in ("sensors-slew-hold","sensors-saved"):
        for variant in ("nominal","early","late"):
            d=archived(a.root/f"results/{folder}/measurements-{variant}.npz")
            cases[folder+"/"+variant]=check_pair(cfg,d)
            if folder=="sensors-slew-hold" and variant=="nominal":
                standard=d
    other=dict(cfg,prior_rotation_vector_rad=[0.,0.,np.pi/3])
    cases["slew-hold/60-degree-initial"]=check_pair(other,standard)
    r=dict(platform=platform.platform(),python=platform.python_version(),numpy=np.__version__,
           cpu=Path("/proc/cpuinfo").read_text().split("model name",1)[-1].splitlines()[0].split(":",1)[-1].strip()
               if Path("/proc/cpuinfo").exists() else platform.processor(),
           baseline=subprocess.check_output(["git","rev-parse","HEAD"],cwd=a.root,text=True).strip(),
           cases=cases, guards="SO(3), invalid input, log cut, full inertia and measurement modes",
           timed_case="sensors-slew-hold/nominal",timed_repeats=a.repeats,
           latency=timed(cfg,standard,a.repeats))
    a.out.write_bytes((json.dumps(r,indent=2,allow_nan=False)+"\n").encode())
    print(json.dumps(r["latency"],indent=2))

if __name__=="__main__":
    main()
