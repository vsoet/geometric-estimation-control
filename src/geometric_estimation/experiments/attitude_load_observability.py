"""Step 11: sampled deterministic constant body-load sensitivity."""
import argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from geometric_estimation.filters.attitude import Mean, right_jacobian, transition
from geometric_estimation.geometry.so3 import exp_so3, hat
from geometric_estimation.models.rigid_body import simulate_rigid_body
from geometric_estimation.experiments.persistent_load_diagnosis import read, write


def augmented_transition(mean, J, Jinv, applied, load, h):
    total = applied+load
    next_mean, A, _ = transition(mean, J, total, h)
    w = mean.rate
    mid = w + .5*h*(Jinv@(total-np.cross(w,J@w)))
    D = Jinv@(hat(J@mid)-hat(mid)@J)
    f = np.eye(12)
    f[:9,:9] = A
    f[:3,9:] = right_jacobian(h*mid) @ (.5*h*h*Jinv)
    f[3:6,9:] = h*(Jinv+D@(.5*h*Jinv))
    return next_mean, f


def sensitivity(trace, cfg, a, b, schedule):
    plant, sn, ek = (cfg[k] for k in ("attitude_truth","attitude_sensors","attitude_ekf"))
    hz, thz, ohz = (sn[k] for k in ("gyro_hz","truth_hz","orientation_hz"))
    dt = plant["control_period_s"]
    stride, micro = round(dt*hz), thz//hz
    J = np.asarray(plant["inertia_kg_m2"])
    Ji = np.linalg.inv(J)
    x = Mean(trace["truth_rotation"][a], trace["truth_rate"][a], trace["truth_bias"][a])
    load = np.array(trace["external_disturbance_nm"][a//stride])
    impulse = trace["applied_nm"][a//stride:b//stride]
    limits = plant["axis_limits_nm"]
    if schedule in ("outage", "one_fix"):
        mask = np.zeros(b-a+1,dtype=bool)
        if schedule=="one_fix":
            idx = (b-a)//2
            assert (idx+a)%(hz//ohz)==0
            mask[idx]=True
    else:
        mask = trace["orientation_available"][a:b+1]
    scale = np.r_[np.repeat(.1,3),np.repeat(.12,3),np.repeat(.012,3),np.array([.003,.003,.002])]
    gyro_sd, orient_sd = map(np.asarray, (sn["gyro_std_rad_s"],sn["orientation_std_rad"]))
    G=np.eye(12)
    mean=x
    blocks=[]
    for k in range(b-a+1):
        blocks.append((G[3:6]+G[6:9])/gyro_sd[:,None])
        if mask[k]:
            blocks.append(G[:3]/orient_sd[:,None])
        if k < b-a:
            applied=impulse[k//stride]
            for _ in range(micro):
                mean,F=augmented_transition(mean,J,Ji,applied,load,1/thz)
                G=F@G
    analytic=np.vstack(blocks)*scale[None,:]

    def replay(delta):
        r=x.rotation()@exp_so3(delta[:3])
        traj=simulate_rigid_body(J,r,x.rate+delta[3:6],impulse,
            np.broadcast_to(load+delta[9:12],impulse.shape),limits,dt,plant["truth_substeps_per_interval"])
        R,W=traj.rotation_b_to_i[::micro],traj.rate_body_rad_s[::micro]
        return R,W+x.bias+delta[6:9]
    base_R,base_g=replay(np.zeros(12))
    def measure(delta):
        Rs,gs=replay(delta)
        rot=Rotation.from_matrix(np.swapaxes(base_R,-1,-2)@Rs).as_rotvec()/orient_sd
        g=(gs-base_g)/gyro_sd
        return np.concatenate([np.r_[g[k],rot[k]] if mask[k] else g[k] for k in range(len(mask))])
    e=1e-5
    fd=np.stack([(measure(e*v)-measure(-e*v))/(2*e) for v in np.diag(scale)],axis=1)
    discrepancy=float(np.max(abs(analytic-fd)))
    assert discrepancy < 5e-6, discrepancy
    _,sing,vt=np.linalg.svd(analytic,full_matrices=False)
    _,snuis,_=np.linalg.svd(analytic[:,:9],full_matrices=False)
    un,_,_=np.linalg.svd(analytic[:,:9],full_matrices=False)
    basis=un[:,snuis>1e-8*snuis[0]]
    residual=analytic[:,9:] - basis@(basis.T@analytic[:,9:])
    effective=np.linalg.svd(residual,compute_uv=False)
    return dict(window_s=[a/hz,b/hz],schedule=schedule,gyro_samples=len(mask),
                orientation_fixes=int(mask.sum()),rank=int(np.sum(sing>1e-8*sing[0])),
                singular_values=sing.tolist(), weak_vector=vt[-1].tolist(),
                profiled_load_singular_values=effective.tolist(),
                scaled_coords=scale.tolist(),max_abs_finite_difference_error=discrepancy)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    step9=Path("results/attitude-load-sensitivity")
    cfg=read(step9/"config.json")["archive"]["configs"]
    trace_name=step9/"heldout-943101-constant-deadline-baseline.npz"
    with np.load(trace_name,allow_pickle=False) as trace:
        cases={"slew_2s":(200,400,"nominal"),"slew_6s":(0,600,"nominal"),
               "hold_2s":(1200,1400,"nominal"),"hold_6s":(1200,1800,"nominal"),
               "slew_gap":(200,400,"outage"),"slew_one_fix":(200,400,"one_fix"),
               "hold_gap":(1200,1400,"outage"),"hold_one_fix":(1200,1400,"one_fix")}
        rows={name:sensitivity(trace,cfg,*spec) for name,spec in cases.items()}
    assert rows["slew_6s"]["rank"]==12
    write(a.output,dict(frozen_trace=str(trace_name),cases=rows))
    for k,x in rows.items():
        print(k,x["rank"],x["singular_values"][-1],x["profiled_load_singular_values"],x["max_abs_finite_difference_error"])

if __name__=="__main__":
    main()
