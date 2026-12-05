"""Fixed paired stress experiment on independent blocks of two angles."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from geometric_estimation.experiments.torus_benchmark import ALGORITHMS
from geometric_estimation.experiments.torus_demo import _protocol_root, _provenance
from geometric_estimation.filters.torus import covariance_schedule, replay_batch
from geometric_estimation.geometry.angles import wrap
from geometric_estimation.noise.circular import sample_von_mises_pair
from geometric_estimation.noise.moments import pair_covariance


def trial_data(seed, trial, blocks, steps, dt, condition):
    """Independent stream per trial and role. Sample the maximum block count once."""
    prior_rng, process_rng, sensor_rng = [
        np.random.Generator(np.random.PCG64(np.random.SeedSequence([role, trial, seed])))
        for role in range(3)
    ]
    width = np.array(condition["half_width"])
    initial = prior_rng.uniform(-width, width, size=(blocks, 2)) + condition["center"]
    process = sample_von_mises_pair(process_rng, blocks*steps, condition["process_kappas"],
                                    condition["process_lambda"])[0].reshape(blocks, steps, 2)
    sensor = sample_von_mises_pair(sensor_rng, blocks*(steps+1), condition["measurement_kappas"],
                                   condition["measurement_lambda"])[0].reshape(blocks, steps+1, 2)
    # Closed-form lift of the additive discrete dynamics. No time discretization approximation.
    increments = process + dt*np.asarray(condition["rate"])
    truth = np.concatenate((initial[:, None], initial[:, None]+np.cumsum(increments, axis=1)), axis=1)
    return wrap(truth), wrap(truth+sensor)


def summarize_blocks(truth, estimates, failures, dimension):
    blocks = dimension//2
    failed = failures[:, :blocks]
    first = np.where(failed < 0, truth.shape[2], failed).min(axis=1)
    complete = first == truth.shape[2]
    score = np.full(len(truth), np.pi)
    diverged = np.full(len(truth), -1, dtype=int)
    if complete.any():
        error = wrap(truth[complete, :blocks]-estimates[complete, :blocks])
        score[complete] = np.sqrt(np.mean(error**2, axis=(1, 2, 3)))
        exceeds = np.max(abs(error), axis=(1, 3)) > np.pi/2
        windows = np.lib.stride_tricks.sliding_window_view(exceeds, 5, axis=1)
        diverged[complete] = windows.all(axis=-1).any(axis=-1)
    return score, np.where(complete, -1, first), diverged


def paired_stats(values, indices):
    boot = [values[chunk].mean(axis=1) for chunk in np.array_split(indices, 32)]
    return {"mean": float(values.mean()), "bootstrap95": np.quantile(np.concatenate(boot), [.025,.975]).tolist()}


def run(config, output):
    output = Path(output)
    dims = config["dimensions"]
    n, steps = config["trials"], config["steps"]
    if not dims or any(type(d) is not int or d < 2 or d%2 for d in dims) or n < 2 or steps < 4:
        raise ValueError("positive even dimensions, two trials and five observation ticks required")
    blocks, ticks = max(dims)//2, steps+1
    output.mkdir(parents=True, exist_ok=False)
    (output/"config.json").write_text(json.dumps(config, indent=2)+"\n", encoding="utf8")
    root = Path(__file__).resolve().parents[3]
    metrics = {"config":config, "algorithm_order":ALGORITHMS, "provenance":_provenance(root),
               "protocol_sha256":hashlib.sha256((_protocol_root("torus_stress_protocol.md")/"docs/torus_stress_protocol.md").read_bytes()).hexdigest(),
               "rng":"PCG64 SeedSequence([role,trial,root_seed]); roles 0 prior, 1 process, 2 sensor; bootstrap [3,seed]",
               "conditions":{}}
    indices = np.random.default_rng(np.random.SeedSequence([3,config["seed"]])).integers(
        n, size=(config["bootstrap_resamples"],n))
    family = 2*len(dims)*len(config["scenarios"])
    radius = 2*np.pi*np.sqrt(np.log(2*family/.05)/(2*n))
    examples, raw, effects = {}, {}, {}
    for name, changes in config["scenarios"].items():
        c = config["base"] | changes
        p0 = np.diag(np.array(c["half_width"])**2/3)
        q, qa = pair_covariance(c["process_kappas"], c["process_lambda"])
        r, ra = pair_covariance(c["measurement_kappas"], c["measurement_lambda"])
        schedules, errors = {}, {}
        for mode in ("full","diagonal"):
            project = (lambda a:a) if mode == "full" else (lambda a:np.diag(np.diag(a)))
            try:
                schedules[mode] = covariance_schedule(p0,project(q),project(r),ticks)
            except (FloatingPointError,np.linalg.LinAlgError) as exc:
                errors[mode] = str(exc)
        rates = np.tile(c["rate"],(steps,1))
        shape = (len(dims),len(ALGORITHMS),n)
        scores = np.empty(shape)
        failures = np.empty(shape,dtype=int)
        events = np.empty(shape,dtype=int)
        for start in range(0,n,50):
            stop = min(start+50,n)
            data = [trial_data(config["seed"],i,blocks,steps,config["dt"],c) for i in range(start,stop)]
            truth, y = map(np.stack,zip(*data))
            if start == 0:
                examples[name+"_truth"], examples[name+"_measurements"] = truth[0],y[0]
            for ai, method in enumerate(ALGORITHMS):
                innovation, mode = method.split("_")
                if mode in errors:
                    estimate = np.full_like(y,np.nan)
                    failed = np.zeros((len(y),blocks),dtype=int)
                else:
                    estimate, _, failed = replay_batch(y.reshape(-1,ticks,2),c["center"],rates,
                                                        config["dt"],schedules[mode],innovation)
                    estimate = estimate.reshape(y.shape)
                    failed = failed.reshape(len(y),blocks)
                if start == 0:
                    examples[name+"_"+method] = estimate[0].copy()
                for di,d in enumerate(dims):
                    idx = di,ai,slice(start,stop)
                    scores[idx],failures[idx],events[idx] = summarize_blocks(truth,estimate,failed,d)
        raw[name+"_scores"],raw[name+"_failures"],raw[name+"_divergence"] = scores,failures,events
        result = {"Q":q.tolist(),"R":r.tolist(),"Q_audit":qa,"R_audit":ra,"schedule_errors":errors,
                  "max_symmetrization_rad2":{k:v.max_symmetrization_rad2 for k,v in schedules.items()},
                  "dimensions":{}}
        for di,d in enumerate(dims):
            full, diagonal, ordinary_full, ordinary_diagonal = scores[di]
            effect = diagonal-full
            effects[name,d] = effect
            margin = (1-config["material_fraction"])*diagonal-full
            primary, practical = [paired_stats(x,indices) for x in (effect,margin)]
            for summary in (primary,practical):
                summary["simultaneous95"] = [max(-np.pi,summary["mean"]-radius),min(np.pi,summary["mean"]+radius)]
            result["dimensions"][str(d)] = {
                "wrapped_diagonal_minus_full":primary,"practical_margin":practical,
                "relative_reduction_percent":float(100*effect.mean()/diagonal.mean()),
                "means_rad":scores[di].mean(axis=1).tolist(),"p95_rad":np.quantile(scores[di],.95,axis=1).tolist(),
                "numerical_failures":np.sum(failures[di]>=0,axis=1).tolist(),
                "divergences":np.sum(events[di]==1,axis=1).tolist(),
                "ordinary_covariance_gain_rad":float(np.mean(ordinary_diagonal-ordinary_full)),
                "ordinary_minus_wrapped_full_rad":float(np.mean(ordinary_full-full)),
                "ordinary_minus_wrapped_diagonal_rad":float(np.mean(ordinary_diagonal-diagonal))}
        metrics["conditions"][name] = result
    metrics["scenario_effect_contrasts"] = {}
    for name in config["scenarios"]:
        control = "equal_marginal_scales" if name in ("aligned","opposed") else "reference"
        if name != control:
            metrics["scenario_effect_contrasts"][name+" minus "+control] = {
                str(d):paired_stats(effects[name,d]-effects[control,d],indices) for d in dims}
    np.savez_compressed(output/"trials.npz",**raw)
    np.savez_compressed(output/"trial0.npz",**examples)
    (output/"metrics.json").write_text(json.dumps(metrics,indent=2,allow_nan=False)+"\n",encoding="utf8")
    return metrics


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args = parser.parse_args()
    result = run(json.loads(args.config.read_text()),args.output)
    failures = sum(sum(d["numerical_failures"]) for c in result["conditions"].values() for d in c["dimensions"].values())
    print(f"{len(result['conditions'])} conditions completed; {failures} numerical failures")
    raise SystemExit(int(failures > 0))
