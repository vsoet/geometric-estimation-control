"""Render paired geodesic-error traces from the two offline EuRoC windows."""
import csv, json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

fig,axes=plt.subplots(2,1,figsize=(9,6.1),sharex=True,constrained_layout=True)
for folder,ax in zip(("results","window75"),axes):
    root=Path(folder)
    meta=json.loads((root/"summary.json").read_bytes())
    trace={name:[] for name in ("mekf_nominal","mekf_dropouts","ukf_dropouts")}
    with (root/"errors.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            if row["arm"] in trace:
                trace[row["arm"]].append([float(row["time_s"]),float(row["geodesic_error_deg"])])
    for j,(lo,hi) in enumerate(meta["artificial_dropouts_s"]):
        ax.axvspan(lo,hi,color="#d69d50",alpha=.21,zorder=0,label="Removed Vicon updates" if j==0 else None)
    for name,label,color,ls in [
        ("mekf_nominal","MEKF, nominal","#8b9daf","-"),
        ("mekf_dropouts","MEKF, dropouts","#1b4b83","-"),
        ("ukf_dropouts","UKF, dropouts","#b45422","--")]:
        t=np.array(trace[name]);ax.plot(t[:,0],t[:,1],color=color,ls=ls,lw=.8,label=label)
    ax.set(ylabel="Attitude error (°)",title=f"Window beginning {meta['offset_s']:.0f} s after IMU/Vicon overlap",xlim=(0,60),ylim=(0,None))
    ax.grid(alpha=.2)
axes[0].legend(ncol=2,loc="upper right",fontsize=8)
axes[1].set_xlabel("Seconds within the window")
fig.suptitle("EuRoC V1_01_easy · 200 Hz recorded gyro, sparse Vicon attitude\nScored against withheld Vicon samples; UKF and MEKF nearly overlap")
fig.savefig("euroc-attitude.png",dpi=155)
