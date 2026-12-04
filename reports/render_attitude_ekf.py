"""Render absolute and paired attitude RMSE from a completed comparison."""

import argparse
import json
from pathlib import Path

import numpy as np
from matplotlib.figure import Figure


def render(bundle):
    metrics = json.loads((bundle/"metrics.json").read_text())
    keys = list(metrics)
    methods = ("coordinate", "multiplicative")
    angles = np.array([[np.rad2deg(metrics[k][m]["scores"]["attitude_rmse_rad"])
                        if metrics[k][m]["failure"] is None else np.nan for k in keys] for m in methods])
    y = np.arange(len(keys))
    fig = Figure(figsize=(8.4, 3.8), layout="constrained")
    level, paired = fig.subplots(1, 2, sharey=True)
    for index, (method, color) in enumerate(zip(methods, ("#234e75", "#b25628"))):
        level.scatter(angles[index], y + (index-.5)*.16, s=23, color=color, label=method.capitalize())
    level.legend(loc="lower right", fontsize=8)
    level.set_xlabel("Attitude RMSE (degrees)")
    level.set_yticks(y, labels=[k.replace("saved-", "Three-axis / ").replace("slew-hold-", "Slew–hold / ") for k in keys])
    level.invert_yaxis()
    paired.barh(y, 1000*(angles[0]-angles[1]), height=.4, color="#466857")
    paired.axvline(0, linewidth=.7, color="black")
    paired.set_xlabel("Coordinate minus multiplicative\n(millidegrees of RMSE)")
    for axis in (level, paired):
        axis.grid(axis="x", alpha=.2)
    fig.savefig(bundle/"comparison.png", dpi=160)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    render(parser.parse_args().bundle)
