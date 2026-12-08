"""Offline EuRoC attitude-only benchmark; no controller, camera frontend, or truth feedback."""
from pathlib import Path
import argparse, csv, hashlib, json
import math
import numpy as np
import scipy
from scipy.spatial.transform import Rotation
import yaml

I=np.eye(3)
WINDOWS=((15.,18.),(35.,40.))
SEGMENT=60.
DECIMATE=5
NAMES=("mekf","ukf","gyro_only")
MODES=("nominal","dropouts")
SIGMA_ORIENTATION=np.deg2rad(.5)
SIGMA_BIAS=2e-4
PRIOR_BIAS=.02

def exp(v):return Rotation.from_rotvec(v).as_matrix()
def log(r):return Rotation.from_matrix(r).as_rotvec()
def hat(v):
    x,y,z=v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
def jr(v):
    a=np.linalg.norm(v)
    k=hat(v)
    if a<.001:
        c=.5-a*a/24
        d=1/6-a*a/120
    else:
        c=2*(np.sin(a/2)/a)**2
        d=(a-np.sin(a))/a**3
    return I-c*k+d*k@k

def proper(r):
    if not np.allclose(r.T@r,I,rtol=0,atol=2e-9) or abs(np.linalg.det(r)-1)>2e-9:
        raise ValueError("calibrated transform is not a proper rotation")
    return r

def cov(p):
    p=(p+p.T)/2
    if not np.isfinite(p).all():raise ValueError("nonfinite covariance")
    np.linalg.cholesky(p)
    return p

def q_matrix(dt,sg,sb):
    return np.block([[(sg*sg*dt+sb*sb*dt**3/3)*I,-sb*sb*dt**2/2*I],
                     [-sb*sb*dt**2/2*I,sb*sb*dt*I]])

def reset(p,da):
    if np.linalg.norm(da)>=np.pi-1e-8:
        raise ValueError("correction outside local chart")
    r=np.eye(6)
    r[:3,:3]=jr(da)
    return cov(r@p@r.T)

class Filter:
    def __init__(self,r,sigmag,sigmar,sigmab):
        self.r=r.copy()
        self.b=np.zeros(3)
        self.p=np.diag(np.repeat([sigmar**2,PRIOR_BIAS**2],3))
        self.sg,self.sb,self.ro=sigmag,sigmab,sigmar**2*I
    def correction(self,d,p):
        self.p=reset(p,d[:3])
        self.r=self.r@exp(d[:3])
        self.b=self.b+d[3:]

class Mekf(Filter):
    def propagate(self,w,dt):
        a=(w-self.b)*dt
        e=exp(a)
        f=np.eye(6)
        f[:3,:3]=e.T
        f[:3,3:]=-dt*jr(a)
        self.r=self.r@e
        self.p=cov(f@self.p@f.T+q_matrix(dt,self.sg,self.sb))
    def observe(self,r):
        v=log(self.r.T@r)
        if np.linalg.norm(v)>=np.pi-1e-8:
            raise ValueError("innovation outside local chart")
        s=self.p[:3,:3]+self.ro
        k=np.linalg.solve(s,self.p[:3,:]).T
        a=np.eye(6)
        a[:,:3]-=k
        self.correction(k@v,a@self.p@a.T+k@self.ro@k.T)

# Scaled UT, 13 sigma points: n=6, alpha=.6, beta=2, kappa=0.
SCALE=6*.6**2
WM=np.r_[1-6/SCALE,np.repeat(1/(2*SCALE),12)]
WC=WM.copy()
WC[0]+=1-.6**2+2

def points(r,b,p):
    a=np.linalg.cholesky(p*SCALE).T
    x=np.vstack((np.zeros(6),a,-a))
    return r@exp(x[:,:3]),b+x[:,3:]

def mean_rotation(points,initial):
    mean=initial
    for _ in range(20):
        x=log(mean.T@points)
        d=WM@x
        if np.linalg.norm(d)<2e-13:
            return mean,x
        mean=mean@exp(d)
    raise ArithmeticError("sigma-point mean did not converge")

class Ukf(Filter):
    def propagate(self,w,dt):
        rr,bb=points(self.r,self.b,self.p)
        rr=rr@exp((w-bb)*dt)
        r,xc=mean_rotation(rr,self.r@exp((w-self.b)*dt))
        b=WM@bb
        x=np.column_stack((xc,bb-b))
        self.r,self.b=r,b
        self.p=cov((x.T*WC)@x+q_matrix(dt,self.sg,self.sb))
    def observe(self,r):
        rr,bb=points(self.r,self.b,self.p)
        z,x=mean_rotation(rr,self.r)
        v=log(z.T@r)
        if np.linalg.norm(v)>=np.pi-1e-8:
            raise ValueError("innovation outside local chart")
        eps=np.column_stack((log(self.r.T@rr),bb-self.b))
        h=(eps.T*WC)@x
        s=(x.T*WC)@x+self.ro
        k=np.linalg.solve(s,h.T).T
        self.correction(k@v,self.p-k@s@k.T)

def read_rows(path,n):
    ts=[];x=[]
    with path.open(newline="") as f:
        reader=csv.reader(f)
        for row in reader:
            if not row or row[0].lstrip().startswith("#"):continue
            if len(row)<n+1:raise ValueError("bad sensor row: "+str(path))
            ts.append(int(row[0]));x.append([float(v) for v in row[1:n+1]])
    ts=np.asarray(ts,dtype=np.int64);x=np.array(x)
    if len(ts)<2 or np.any(np.diff(ts)<=0) or not np.isfinite(x).all():
        raise ValueError("nonmonotone clock or missing/nonfinite data")
    return ts,x

def sensor_yaml(path):
    # Some ASL files use the OpenCV YAML directive.
    s=path.read_text(encoding="utf8")
    if s.startswith("%YAML:1.0"):
        s=s.partition("\n")[2]
    return yaml.safe_load(s.replace("!!opencv-matrix",""))

def t_bs(config):
    a=np.array(config["T_BS"]["data"],dtype=float).reshape(4,4)
    if not np.allclose(a[3],[0,0,0,1],rtol=0,atol=1e-12):
        raise ValueError("invalid SE(3) calibration")
    rounded=a[:3,:3]
    # Vicon calibration is published to five decimals. Project only this fixed
    # extrinsic, never filter states or expected attitude curves.
    defect=np.linalg.norm(rounded.T@rounded-I)
    if defect>5e-4 or np.linalg.det(rounded)<=0:
        raise ValueError("invalid or excessively rounded sensor calibration")
    left,_,right=np.linalg.svd(rounded)
    return proper(left@right),float(defect)

def quant(x):return dict(rmse_deg=float(np.sqrt(np.mean(x*x))),
    p95_deg=float(np.percentile(x,95)),max_deg=float(np.max(x)),n=int(len(x)))

def prepare(data,offset_s=10.):
    base=data/"mav0"
    ti,imu=read_rows(base/"imu0/data.csv",6)
    tv,vi=read_rows(base/"vicon0/data.csv",7)
    iy=sensor_yaml(base/"imu0/sensor.yaml");vy=sensor_yaml(base/"vicon0/sensor.yaml")
    ib,idefect=t_bs(iy);vb,vdefect=t_bs(vy)
    gyro=imu[:,:3]@ib.T
    quats=vi[:,[4,5,6,3]] # CSV position then qw,qx,qy,qz; Rotation expects xyzw.
    err=np.abs(np.linalg.norm(quats,axis=1)-1)
    if max(err)>.01:raise ValueError("raw quaternion norm error")
    rb=Rotation.from_quat(quats).as_matrix()@vb.T # R_RB = R_RS R_BS^T.
    if not math.isfinite(offset_s) or offset_s<0:raise ValueError('invalid window offset')
    candidate=max(ti[0],tv[0])+round(offset_s*1e9)
    iv=int(np.searchsorted(tv,candidate))
    a=tv[iv];b=a+int(SEGMENT*1e9)
    if b>min(ti[-1],tv[-1]):raise ValueError("insufficient shared duration")
    im=np.flatnonzero((a<ti)&(ti<=b))
    vc=np.flatnonzero((a<=tv)&(tv<=b))
    input_ix=vc[::DECIMATE]
    score_ix=vc[np.arange(len(vc))%DECIMATE!=0]
    update=dict(zip(tv[input_ix].tolist(),rb[input_ix]))
    score={int(tv[j]):rb[j] for j in score_ix}
    assert set(update).isdisjoint(score)
    events=np.union1d(ti[im],tv[vc])
    ti_lookup={int(ti[j]):gyro[j] for j in im}
    s=float(iy["gyroscope_noise_density"])
    meta=dict(imu_samples_in_window=len(im),vicon_samples_in_window=len(vc),
              gyro_median_hz=1e9/float(np.median(np.diff(ti[im]))),
              vicon_median_hz=1e9/float(np.median(np.diff(tv[vc]))),
              orientation_input_median_hz=1e9/float(np.median(np.diff(tv[input_ix]))),
              eligible_orientation_times_including_initialization=len(input_ix),
              reference_samples=len(score_ix),window_start_ns=int(a),window_end_ns=int(b),
              imu_gyro_noise_density=s,imu_calibration_ib=ib.tolist(),vicon_calibration_vb=vb.tolist(),
              calibration_orthogonality_defect_before_projection={"imu":idefect,"vicon":vdefect},
              imu_calibration_bias_walk=float(iy["gyroscope_random_walk"]),
              orientation_assumed_std_deg=float(np.rad2deg(SIGMA_ORIENTATION)),
              assumed_bias_walk_rad_s_sqrt_hz=SIGMA_BIAS,prior_bias_std_rad_s=PRIOR_BIAS,
              gyro_peak_norm_rad_s=float(np.max(np.linalg.norm(gyro[im],axis=1))),
              raw_quat_max_norm_defect=float(max(err)))
    return events,ti_lookup,gyro[np.searchsorted(ti,a,side="right")-1],update,score,meta

def runs(data,offset_s=10.):
    events,imu,g0,updates,ref,meta=prepare(data,offset_s)
    a=meta["window_start_ns"];sigmag=meta["imu_gyro_noise_density"]
    reports={};traces={}
    for name in NAMES:
        for mode in (("nominal",) if name=="gyro_only" else MODES):
            f=(Ukf if name=="ukf" else Mekf)(updates[a],sigmag,SIGMA_ORIENTATION,SIGMA_BIAS)
            t0=a;g=g0
            rows=[];used=1
            for ts in events[1:].tolist():
                dt=(ts-t0)*1e-9
                t=(ts-a)*1e-9
                inside=[lo<=t<hi for lo,hi in WINDOWS]
                if name=="gyro_only":
                    f.r=f.r@exp(g*dt)
                else:
                    f.propagate(g,dt)
                    if ts in updates and (mode=="nominal" or not any(inside)):
                        f.observe(updates[ts]);used+=1
                if ts in ref:
                    r=log(ref[ts].T@f.r)
                    if not np.isfinite(r).all():
                        raise ArithmeticError("nonfinite orientation error")
                    rows.append((ts,t,np.rad2deg(np.linalg.norm(r)),*f.b))
                if ts in imu:g=imu[ts]
                t0=ts
            key=name+"_"+mode
            tr=np.array([r[1:] for r in rows])
            assert len(tr)==meta["reference_samples"]
            traces[key]=rows
            summary=dict(overall=quant(tr[:,1]),orientation_updates_after_init=used-1,dropouts=[])
            for lo,hi in WINDOWS:
                inside=(tr[:,0]>=lo)&(tr[:,0]<hi)
                last=tr[inside][-1]
                post=(tr[:,0]>=hi)&(tr[:,0]<hi+1)
                first_update=next(((ts-a)*1e-9 for ts in sorted(updates) if (ts-a)*1e-9>=hi),None)
                summary["dropouts"].append(dict(window_s=[lo,hi],during=quant(tr[inside,1]),
                    last_score_time_s=float(last[0]),last_error_deg=float(last[1]),
                    first_available_update_s=first_update,first_second_after=quant(tr[post,1])))
            summary["final_bias_rad_s"]=f.b.tolist()
            reports[key]=summary
            print(key,summary["overall"],flush=True)
    return meta,reports,traces

def verify_inputs(data):
    prov_path=data/"provenance.json"
    prov=json.loads(prov_path.read_text(encoding="utf-8"))
    expected=json.loads(Path(__file__).with_name("input-sha256.json").read_text(encoding="utf-8"))
    if set(prov["members"])!=set(expected):
        raise ValueError("unexpected EuRoC input manifest")
    for n,digest in expected.items():
        if prov["members"][n]["sha256"]!=digest or hashlib.sha256((data/n).read_bytes()).hexdigest()!=digest:
            raise ValueError("dataset hash mismatch: "+n)
    return prov


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data",type=Path,default=Path("data"))
    ap.add_argument("--out",type=Path,default=Path("results"))
    ap.add_argument("--offset-s",type=float,default=10.)
    a=ap.parse_args()
    prov=verify_inputs(a.data)
    a.out.mkdir(parents=True,exist_ok=True)
    meta,r,ts=runs(a.data,a.offset_s)
    o=dict(provenance=prov,metadata=meta,artificial_dropouts_s=WINDOWS,results=r,offset_s=a.offset_s,
           numpy_version=np.__version__,scipy_version=scipy.__version__)
    (a.out/"summary.json").write_text(json.dumps(o,indent=2,allow_nan=False)+"\n",encoding="utf8")
    with (a.out/"errors.csv").open("w",newline="",encoding="utf8") as f:
        w=csv.writer(f,lineterminator="\n");w.writerow(["arm","timestamp_ns","time_s","geodesic_error_deg","bias_x_rad_s","bias_y_rad_s","bias_z_rad_s"])
        for k,v in ts.items():w.writerows((k,*row) for row in v)
if __name__=="__main__":main()
