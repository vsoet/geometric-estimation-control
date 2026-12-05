"""Matched Step 9 EKF sensitivity and Step 10 decision. Simulation only."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
from time import perf_counter
from types import FunctionType

import numpy as np

from geometric_estimation.experiments.attitude_closed_loop import run_case, streams
from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.experiments.persistent_load_diagnosis import ARCHIVE, digest, read, trace_metrics, write
from geometric_estimation.filters.attitude import AttitudeEKF

LAWS = ("iid", "constant")
ARMS = ("baseline", "known_load", "bias_rw_x10")
SPLITS = {"dev": list(range(943001, 943003)), "heldout": list(range(943101, 943109))}
MODES = {"dev": {"iterations": ARMS}, "heldout": {"iterations": ARMS, "deadline": ("baseline", "bias_rw_x10")}}
GATES = dict(constant_hold_improvement_deg=0.25, iid_hold_regression_deg=0.10,
             max_added_failures=0, max_added_violations=0, max_settling_losses=0,
             max_added_fallback_fraction=0.02, filter_p95_ratio=1.15,
             operational_solver_p95_ratio=1.15)


def estimator_runner(arm, disturbance, stride, filter_ms):
    # Replace only the filter factory in a private copy of the runner namespace.
    # This preserves the archived runner source and prevents mutation of module globals.
    class DiagnosticEKF(AttitudeEKF):
        def __init__(self, method, cfg):
            if arm == "bias_rw_x10":
                cfg = dict(cfg, bias_increment_std_rad_s=(10*np.asarray(cfg["bias_increment_std_rad_s"])).tolist())
            super().__init__(method, cfg)
            self.predictions = 0

        def predict(self, torque, h, *, bias_tick):
            start = perf_counter()
            if arm == "known_load":
                torque = torque + disturbance[self.predictions // stride]
            self.predictions += 1
            result = super().predict(torque, h, bias_tick=bias_tick)
            self._predict_ms = (perf_counter() - start) * 1000
            return result

        def update(self, *args):
            start = perf_counter()
            result = super().update(*args)
            if self.predictions:
                filter_ms.append(self._predict_ms + (perf_counter() - start) * 1000)
            return result

    return FunctionType(run_case.__code__, dict(run_case.__globals__, AttitudeEKF=DiagnosticEKF))


def paired_summary(rows):
    cells = {}
    for split, modes in MODES.items():
        for mode, arms in modes.items():
            for law in LAWS:
                for arm in arms[1:]:
                    first = {r["seed"]: r for r in rows if (r["split"],r["mode"],r["law"],r["arm"]) == (split,mode,law,"baseline")}
                    second = {r["seed"]: r for r in rows if (r["split"],r["mode"],r["law"],r["arm"]) == (split,mode,law,arm)}
                    pairs = [(first[s],second[s]) for s in sorted(first.keys() & second)]
                    ok = [(a,b) for a,b in pairs if a["failure"] is None and b["failure"] is None]
                    if not pairs:
                        continue
                    x = dict(n=len(pairs), n_success_pairs=len(ok),
                             failures=[sum(r[k]["failure"] is not None for r in pairs) for k in (0,1)])
                    if ok:
                        delta = np.array([b["hold_rmse_deg"]-a["hold_rmse_deg"] for a,b in ok])
                        rng = np.random.default_rng(1049)
                        boot = rng.choice(delta, size=(10000,len(delta)), replace=True).mean(axis=1)
                        x.update(hold_delta_deg=float(delta.mean()),
                                 descriptive_bootstrap_95_deg=np.percentile(boot,[2.5,97.5]).tolist(),
                                 hold_rmse_deg=[float(np.mean([r[k]["hold_rmse_deg"] for r in ok])) for k in (0,1)],
                                 settled=[sum(r[k]["meets_settling_gate"] for r in ok) for k in (0,1)],
                                 fallback_fraction=[float(np.mean([r[k]["fallback_fraction"] for r in ok])) for k in (0,1)],
                                 filter_p95_ms=[float(np.median([r[k]["filter_p95_ms"] for r in ok])) for k in (0,1)],
                                 solve_p95_ms=[float(np.median([r[k]["solve_p95_ms"] for r in ok])) for k in (0,1)],
                                 violations=[sum(r[k]["applied_limit_violations"] for r in ok) for k in (0,1)],
                                 rate_rmse_rad_s=[float(np.mean([r[k]["rate_rmse_rad_s"] for r in ok])) for k in (0,1)],
                                 bias_rmse_rad_s=[float(np.mean([r[k]["bias_rmse_rad_s"] for r in ok])) for k in (0,1)])
                    cells["/".join((split,mode,law,arm))] = x
    decision = {}
    for mode in MODES["heldout"]:
        for law in LAWS:
            key = "/".join(("heldout", mode, law, "bias_rw_x10"))
            x = cells[key]
            complete = x["n_success_pairs"] == len(SPLITS["heldout"])
            allowed_delta = (-GATES["constant_hold_improvement_deg"] if law == "constant"
                             else GATES["iid_hold_regression_deg"])
            decision[key] = dict(complete=complete, hold_pass=complete and x["hold_delta_deg"] <= allowed_delta,
                                 robustness_pass=complete and x["settled"][1] >= x["settled"][0]
                                 and x["violations"][1] <= x["violations"][0]
                                 and x["fallback_fraction"][1]-x["fallback_fraction"][0] <= GATES["max_added_fallback_fraction"],
                                 timing_pass=complete and x["filter_p95_ms"][1] <= GATES["filter_p95_ratio"]*x["filter_p95_ms"][0]
                                 and (mode != "deadline" or x["solve_p95_ms"][1] <= GATES["operational_solver_p95_ratio"]*x["solve_p95_ms"][0]))
    return dict(cells=cells, decision=decision, candidate_passes=all(all(v.values()) for v in decision.values()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    original = read(ARCHIVE/"config.json")
    for name, expected in original["hashes"].items():
        if hashlib.sha256(Path("configs", name+".json").read_bytes()).hexdigest() != expected:
            raise ValueError("Frozen config mismatch: " + name)
    for name, expected in original["source_hashes"].items():
        if hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest() != expected:
            raise ValueError("Frozen source mismatch: " + name)
    cfg = original["configs"]
    plant, sensors, ekf, baseline, mpc, protocol = (cfg[k] for k in
        ("attitude_truth","attitude_sensors","attitude_ekf","attitude_pointing_baseline","attitude_mpc","attitude_closed_loop"))
    reference, _ = slew_hold_truth(plant, sensors["slew_hold"])
    stride = round(sensors["gyro_hz"] * plant["control_period_s"])
    count = plant["control_intervals"]
    root = args.output
    root.mkdir(parents=True, exist_ok=False)
    jobs = []
    for split,seeds in SPLITS.items():
        for i,seed in enumerate(seeds):
            batch = [(split,seed,law,mode,arm) for law in LAWS
                     for mode,arms in MODES[split].items() for arm in arms]
            jobs.extend(reversed(batch) if i%2 else batch)
    import scipy, casadi
    write(root/"config.json", dict(protocol_version=1, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                                  archive=original, splits=SPLITS, modes=MODES, jobs=jobs, gates=GATES,
                                  environment=dict(platform=platform.platform(), processor=platform.processor(),
                                                   python=platform.python_version(), numpy=np.__version__,
                                                   scipy=scipy.__version__, casadi=casadi.__version__)))
    rows, hashes = [], {}
    start = perf_counter()
    started = datetime.now(timezone.utc).isoformat()

    def progress(status, current=None):
        write(root/"progress.json",dict(started_utc=started, updated_utc=datetime.now(timezone.utc).isoformat(),
                                        elapsed_s=perf_counter()-start, completed=len(rows),total=len(jobs),
                                        status=status,current=current,finished=status=="complete"))

    progress("running")
    try:
        ctrls = {mode: NominalMPC(plant, reference, baseline, mpc if mode=="deadline"
                                 else dict(mpc,deadline_ms=float("inf"))) for mode in ("deadline","iterations")}
        for split,seed,law,mode,arm in jobs:
            key = f"{split}-{seed}-{law}-{mode}-{arm}"
            progress("running", key)
            begin = perf_counter()
            case = dict(protocol["scenarios"]["nominal_sensor"], disturbance_half_width_nm=original["half_width"],
                        disturbance_temporal_model=law)
            known = streams(seed,count*stride+1,count,sensors,case)[-1] if arm == "known_load" else None
            filter_ms = []
            controller = ctrls[mode]
            controller.last, controller.records = None, []
            controller(0,reference.rotation_b_to_i[0],reference.rate_body_rad_s[0])
            controller.last, controller.records = None, []
            metrics, arrays = estimator_runner(arm, known, stride, filter_ms)(
                plant,reference,sensors,ekf,baseline,dict(protocol,seed=seed),case,"multiplicative",controller)
            row = dict(split=split,seed=seed,law=law,mode=mode,arm=arm,**metrics)
            if arrays is not None:
                h = digest(arrays)
                if hashes.setdefault((seed,law),h) != h:
                    raise ValueError("Unmatched trace " + key)
                row.update(input_hash=h, filter_p95_ms=float(np.percentile(filter_ms,95)),
                           fallback_fraction=sum(r["fallback"] is not None for r in controller.records)/count,
                           **trace_metrics(arrays,controller.records,cfg))
                np.savez_compressed(root/(key+".npz"),**arrays,filter_predict_update_ms=filter_ms)
            write(root/(key+"-solver.json"),controller.records)
            rows.append(dict(row,wall_s=perf_counter()-begin))
            write(root/"trials.json",rows)
            progress("running")
            print(f"{len(rows)}/{len(jobs)} {key}: {rows[-1]['wall_s']:.1f}s",flush=True)
        write(root/"summary.json",paired_summary(rows))
        progress("complete")
    except Exception:
        progress("error")
        raise


if __name__ == "__main__":
    main()
