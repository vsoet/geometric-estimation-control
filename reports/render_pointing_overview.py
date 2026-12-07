"""Plot the first held-out outage trial from the final archived comparison."""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "results/attitude-disturbance-final"
OUTPUT = ROOT / "docs/figures/pointing-overview.png"


def main():
    with plt.rc_context({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False}):
        fig, ax = plt.subplots(figsize=(9.0, 3.65), layout="constrained")
        for arm, label, color in (
            ("baseline", "Released estimator", "#1d4e89"),
            ("candidate", "Disturbance-estimating candidate", "#b04729"),
        ):
            with np.load(ARCHIVE / f"945101-constant-outage-{arm}.npz", allow_pickle=False) as trace:
                ax.plot(trace["time_s"], trace["pointing_error_deg"], color=color, lw=2, label=label)
        ax.axvspan(2, 4, color="#7a8496", alpha=.18, label="Orientation readings unavailable")
        ax.axvline(6, color="#5a6473", lw=1, ls="--")
        ax.text(6.35, .93, "Hold begins", transform=ax.get_xaxis_transform(), color="#414c59")
        fig.suptitle("Pointing under a constant load and a sensor outage", fontsize=14, fontweight="bold")
        ax.set(xlabel="Time (s)", ylabel="Pointing error (degrees)", xlim=(0, 30), ylim=(0, None))
        ax.grid(axis="y", alpha=.22)
        ax.legend(loc="lower center", bbox_to_anchor=(.5, 1.01), ncols=3, frameon=False, fontsize=9)
        OUTPUT.parent.mkdir(exist_ok=True)
        fig.savefig(OUTPUT, dpi=150)
        plt.close(fig)


if __name__ == "__main__":
    main()
