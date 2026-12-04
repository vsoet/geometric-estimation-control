"""Render the slew and its two observation gaps from a completed replay bundle."""

import argparse
import json
from pathlib import Path

from matplotlib.figure import Figure
import numpy as np
from scipy.spatial.transform import Rotation

from geometric_estimation.models.attitude_sensors import SensorReplay


def render(bundle):
    config = json.loads((bundle / "config.json").read_text())
    with np.load(bundle / "scoring-truth.npz", allow_pickle=False) as scoring:
        time = scoring["time_s"]
        rotations = scoring["rotation_b_to_i"]
        omega = scoring["rate_body_rad_s"]
    fig = Figure(figsize=(8, 6.3), layout="constrained")
    rate, early, late = fig.subplots(3, sharex=True)
    nominal = SensorReplay.load(bundle / "measurements-nominal.npz")
    rate.plot(nominal.gyro_tick / nominal.tick_hz, nominal.gyro_rad_s[:, 0],
              color="#888888", linewidth=.6, label="Gyro reading")
    rate.plot(time, omega[:, 0], color="#154e75", linewidth=1.5, label="True body rate")
    rate.set_ylabel("Body x rate (rad/s)")
    rate.legend(loc="upper right")
    truth_angle = Rotation.from_matrix(rotations[0].T @ rotations).magnitude()
    for name, ax, title in [("early", early, "Orientation outage during slew"),
                            ("late", late, "Orientation outage during hold")]:
        log = SensorReplay.load(bundle / f"measurements-{name}.npz")
        measured = Rotation.from_matrix(rotations[0].T @ log.orientation_b_to_i).magnitude()
        for start, stop in config["orientation_outages_ticks"][name]:
            ax.axvspan(start/log.tick_hz, stop/log.tick_hz, color="#f2ce9b", alpha=.65)
        ax.plot(time, np.rad2deg(truth_angle), color="#154e75", label="Truth")
        ax.scatter(log.orientation_tick/log.tick_hz, np.rad2deg(measured), s=7,
                   color="#8b3d18", label="Available reading")
        ax.set(title=title, ylabel="Rotation from start (°)")
    early.legend(loc="lower right", ncols=2)
    late.set(xlim=(0, 16), xlabel="Time since start (s)")
    fig.savefig(bundle / "sensor_replay.png", dpi=150)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    render(parser.parse_args().bundle)
