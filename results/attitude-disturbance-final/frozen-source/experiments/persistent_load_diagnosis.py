"""Step 8: diagnose persistent loads on the frozen constant-load trials."""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from geometric_estimation.experiments.attitude_closed_loop import run_case
from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.attitude_pointing import pd_command
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth


ARCHIVE = Path("results/attitude-stochastic-mpc")
MODES = ("pd", "mpc_deadline", "mpc_iterations")
FEEDBACK = ("exact", "multiplicative")


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, value):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def digest(arrays):
    h = hashlib.sha256()
    for k in ("external_disturbance_nm", "truth_bias", "orientation_available"):
        h.update(arrays[k].tobytes())
    return h.hexdigest()


def first_time(mask, dt):
    indices = np.flatnonzero(mask)
    return float(indices[0]*dt) if len(indices) else None


def trace_metrics(arrays, records, cfg):
    dt = cfg["attitude_truth"]["control_period_s"]
    ticks = cfg["attitude_sensors"]["gyro_hz"]
    limits = np.asarray(cfg["attitude_truth"]["axis_limits_nm"])
    baseline = cfg["attitude_pointing_baseline"]
    slew = round(baseline["slew_s"]*ticks)
    deadline = cfg["attitude_mpc"]["deadline_ms"]
    torque_margin = np.min(limits - abs(arrays["applied_nm"]), axis=1)
    saturation = torque_margin <= 1e-9
    records = list(records)
    end = max(1, round(5*ticks))
    out = dict(
        min_torque_margin_nm=float(torque_margin.min()),
        saturated_ticks=int(saturation.sum()),
        first_saturation_s=first_time(saturation, dt),
        terminal_position_error_deg=float(arrays["pointing_error_deg"][-1]),
        last5_rmse_deg=float(np.sqrt(np.mean(arrays["pointing_error_deg"][-end:]**2))),
        fraction_hold_outside_band=float(np.mean(
            arrays["pointing_error_deg"][slew:] > baseline["settle_band_deg"])),
        iteration_limits=sum(r["solver_status"] == "Maximum_Iterations_Exceeded" for r in records),
        late_decisions=sum(r["decision_ms"] > deadline for r in records),
        fallback_count=sum(r["fallback"] is not None for r in records),
        late_fallbacks=sum(r["fallback"] == "late_solution" for r in records),
        first_iteration_limit_s=first_time(
            [r["solver_status"] == "Maximum_Iterations_Exceeded" for r in records], dt),
        first_late_s=first_time([r["decision_ms"] > deadline for r in records], dt),
        first_fallback_s=first_time([bool(r["fallback"]) for r in records], dt),
        solve_p95_ms=float(np.percentile([r["solve_ms"] for r in records], 95)) if records else None,
    )
    if "estimate_rotation" in arrays:
        from geometric_estimation.experiments.attitude_closed_loop import angle_deg
        out["hold_estimator_rmse_deg"] = float(np.sqrt(np.mean(
            angle_deg(arrays["truth_rotation"][slew:], arrays["estimate_rotation"][slew:])**2)))
    return out


def paired(a, b):
    return dict(mean_hold_delta_deg=float(np.mean([y["hold_rmse_deg"]-x["hold_rmse_deg"]
                                                  for x, y in zip(a, b, strict=True)])),
                settled_a=sum(x["meets_settling_gate"] for x in a),
                settled_b=sum(x["meets_settling_gate"] for x in b),
                n=len(a))


def summarize(rows):
    ok = {(r["seed"], r["feedback"], r["mode"]): r for r in rows if r["failure"] is None}
    cells = {}
    for feedback in FEEDBACK:
        for mode in MODES:
            group = [r for k, r in ok.items() if k[1:] == (feedback, mode)]
            if not group:
                continue
            keys = ("hold_rmse_deg", "last5_rmse_deg", "fraction_hold_outside_band",
                    "iteration_limits", "late_decisions", "fallback_count")
            cells[feedback+"/"+mode] = dict(
                n=len(group), settled=sum(r["meets_settling_gate"] for r in group),
                applied_limit_violations=sum(r["applied_limit_violations"] for r in group),
                feasible_at_reference=sum(r["equilibrium_margin_nm"] >= 0 for r in group),
                **{key: float(np.mean([r[key] for r in group])) for key in keys})
    comparisons = {}
    pairs = [((f, "mpc_deadline"), (f, "mpc_iterations")) for f in FEEDBACK]
    pairs += [(("exact", mode), ("multiplicative", mode)) for mode in MODES]
    pairs += [((f, "pd"), (f, "mpc_iterations")) for f in FEEDBACK]
    for a, b in pairs:
        ss = sorted(set(k[0] for k in ok if k[1:] == a) & set(k[0] for k in ok if k[1:] == b))
        if ss:
            comparisons["/".join(a)+" -> "+"/".join(b)] = paired(
                [ok[s,*a] for s in ss], [ok[s,*b] for s in ss])
    return dict(cells=cells, paired=comparisons, failures=len(rows)-len(ok))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--pilot", action="store_true")
    args = p.parse_args()
    original = read(ARCHIVE/"config.json")
    cfg = original["configs"]
    for name, h in original["hashes"].items():
        if hashlib.sha256(Path("configs", name+".json").read_bytes()).hexdigest() != h:
            raise ValueError("Frozen config mismatch: " + name)
    for name, h in original["source_hashes"].items():
        if hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest() != h:
            raise ValueError("Frozen source mismatch: " + name)
    plant, sensors, ekf, baseline, mpc, protocol = (
        cfg[n] for n in ("attitude_truth", "attitude_sensors", "attitude_ekf",
                         "attitude_pointing_baseline", "attitude_mpc", "attitude_closed_loop"))
    reference, _ = slew_hold_truth(plant, sensors["slew_hold"])
    archive = {x["seed"]: x for x in read(ARCHIVE/"trials.json")
               if x["law"] == "constant" and x["arm"] == "nominal"}
    seeds = sorted(archive)
    good = min(s for s,r in archive.items() if r["meets_settling_gate"])
    bad = min(s for s,r in archive.items() if not r["meets_settling_gate"])
    cases = [dict(archive[s]) for s in (good,bad)]
    series = []
    for s in (good,bad):
        key = f"constant-{s}-nominal"
        with np.load(ARCHIVE/(key+".npz"), allow_pickle=False) as tr:
            if digest(tr) != archive[s]["input_hash"]:
                raise ValueError("Bad original input digest")
            series.append(tr["pointing_error_deg"].copy())
            cases[(good,bad).index(s)].update(trace_metrics(tr, read(ARCHIVE/(key+"-timing.json")), cfg))
    divergence = dict(successful_seed=good, unsuccessful_seed=bad, threshold_deg=0.1,
                      first_gap_s=first_time(np.abs(series[0]-series[1])>=0.1,1/sensors["gyro_hz"]),
                      cases=cases)
    if args.pilot:
        seeds = sorted((good,bad))
    root = args.output
    root.mkdir(parents=True, exist_ok=False)
    write(root/"archived_divergence.json", divergence)
    write(root/"config.json", dict(seeds=seeds, modes=MODES, feedback=FEEDBACK, archive=original,
                                   diagnostic_ignores_wall_deadline=True))
    steps = plant["truth_substeps_per_interval"]
    limits = np.asarray(plant["axis_limits_nm"])
    kp, kd = (np.asarray(baseline[k]) for k in ("kp_nm_per_rad", "kd_nm_s_per_rad"))
    def pd(k, r, w):
        j = k*steps
        return pd_command(r,w,reference.rotation_b_to_i[j],reference.rate_body_rad_s[j],
                          reference.applied_body_nm[k],kp,kd)
    controllers = dict(mpc_deadline=NominalMPC(plant, reference, baseline, mpc),
                       mpc_iterations=NominalMPC(plant, reference, baseline,
                                                 dict(mpc, deadline_ms=float("inf"))))
    case = dict(protocol["scenarios"]["nominal_sensor"], disturbance_half_width_nm=original["half_width"],
                disturbance_temporal_model="constant")
    rows = []
    start = perf_counter()
    started = datetime.now(timezone.utc).isoformat()
    def progress(finished=False):
        write(root/"progress.json",dict(started_utc=started,elapsed_s=perf_counter()-start,
                                        completed=len(rows),total=len(seeds)*6,finished=finished))
    progress()
    for index, s in enumerate(seeds):
        jobs = [(f,m) for f in FEEDBACK for m in MODES]
        if index % 2:
            jobs.reverse()
        for feedback, mode in jobs:
            begin = perf_counter()
            controller = controllers.get(mode,pd)
            if mode != "pd":
                controller.last, controller.records = None, []
                controller(0, reference.rotation_b_to_i[0], reference.rate_body_rad_s[0])
                controller.last, controller.records = None, []
            metrics, arrays = run_case(plant, reference, sensors, ekf, baseline, dict(protocol,seed=s),
                                       case, feedback,controller)
            key=f"{s}-{feedback}-{mode}"
            records = controller.records if mode != "pd" else []
            row = dict(seed=s, feedback=feedback, mode=mode, **metrics)
            if arrays is not None:
                h = digest(arrays)
                if h != archive[s]["input_hash"]:
                    raise ValueError("Unmatched inputs for "+key)
                # Rest/hold equilibrium requires commanded torque exactly opposite the constant body load.
                d = arrays["external_disturbance_nm"][0]
                row.update(input_hash=h, equilibrium_margin_nm=float(np.min(limits-np.abs(d))),
                           **trace_metrics(arrays, records, cfg))
                np.savez_compressed(root/(key+".npz"), **arrays)
            write(root/(key+"-solver.json"), records)
            rows.append(dict(row,wall_s=perf_counter()-begin))
            write(root/"trials.json",rows)
            progress()
            print(f"{len(rows)}/{len(seeds)*6} {key}: {rows[-1]['wall_s']:.1f}s",flush=True)
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with (root/"trials.csv").open("w",encoding="utf-8",newline="") as handle:
        table = csv.DictWriter(handle,fieldnames=fields)
        table.writeheader()
        table.writerows(rows)
    write(root/"summary.json",summarize(rows))
    progress(finished=True)


if __name__ == "__main__":
    main()

