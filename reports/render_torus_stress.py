"""Render tables, figures and a portable trial CSV from one saved stress run."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(run):
    m = json.loads((run/"metrics.json").read_text())
    dims = m["config"]["dimensions"]
    fig, axes = plt.subplots(1,len(dims),figsize=(11,4.8),sharex=True,sharey=True,layout="constrained",squeeze=False)
    names = list(m["conditions"])
    for ax,d in zip(axes[0],dims):
        for row,name in enumerate(names):
            stats = m["conditions"][name]["dimensions"][str(d)]["wrapped_diagonal_minus_full"]
            ax.plot(1000*np.array(stats["bootstrap95"]),[row,row],color="#177266",lw=2)
            ax.scatter(1000*stats["mean"],row,color="#144e66",s=22)
        ax.axvline(0,color="0.5",lw=.8)
        ax.set_title(f"{d} angles")
        ax.set_yticks(range(len(names)),[v.replace("_"," ") for v in names])
        ax.grid(axis="x",alpha=.18)
    axes[0,0].invert_yaxis()
    fig.supxlabel("Wrapped diagonal minus full RMSE (milliradians)  |  approximate paired 95% intervals",fontsize=10)
    fig.savefig(run/"covariance_effect.png",dpi=160)
    plt.close(fig)
    rows = ["# Full covariance under torus stress", "", "Positive gain favors full covariance. Each cell uses 1,000 paired trial IDs in the declared evaluation. CI denotes a marginal paired percentile bootstrap interval. Dimensions share the same trial prefixes.", "",
            "| Condition | Angles | Wrapped full | Wrapped diagonal | Ordinary full | Ordinary diagonal | Gain (rad), 95% CI | Relative gain | Divergence counts in method order |",
            "|---|---:|---:|---:|---:|---:|---|---:|---|"]
    with np.load(run/"trials.npz") as raw, (run/"trials.csv").open("w",newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["scenario","dimension","method","trial","score_rad","numerical_failure_tick","divergence"])
        for name,condition in m["conditions"].items():
            score,fail,event = [raw[name+"_"+key] for key in ("scores","failures","divergence")]
            for di,d in enumerate(dims):
                cell = condition["dimensions"][str(d)]
                gain = cell["wrapped_diagonal_minus_full"]
                lo,hi = gain["bootstrap95"]
                means = " | ".join(f"{x:.6f}" for x in cell["means_rad"])
                rows.append(f"| {name} | {d} | {means} | {gain['mean']:.6f} [{lo:.6f}, {hi:.6f}] | {cell['relative_reduction_percent']:.3f}% | {cell['divergences']} |")
                for ai,method in enumerate(m["algorithm_order"]):
                    writer.writerows((name,d,method,i,s,ft,ev) for i,(s,ft,ev) in enumerate(zip(score[di,ai],fail[di,ai],event[di,ai])))
    rows += ["", "![Paired covariance effects](covariance_effect.png)", "",
             "The metrics JSON includes the simultaneous Hoeffding intervals, practical-threshold margins, paired between-scenario differences and numerical failure counts. See docs/torus_stress_protocol.md for derivations and definitions."]
    (run/"report.md").write_text("\n".join(rows)+"\n",encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    render(parser.parse_args().run)
