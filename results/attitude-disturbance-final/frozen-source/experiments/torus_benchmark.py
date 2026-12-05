"""Paired ordinary/wrapped x full/diagonal local torus filter benchmark."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from geometric_estimation.experiments.torus_demo import _protocol_root, _provenance
from geometric_estimation.filters.torus import covariance_schedule, replay_batch
from geometric_estimation.geometry.angles import wrap
from geometric_estimation.models.torus import simulate
from geometric_estimation.noise.circular import inverse_cdf, sample_von_mises_pair
from geometric_estimation.noise.moments import pair_covariance

ALGORITHMS = ("wrapped_full", "wrapped_diagonal", "ordinary_full", "ordinary_diagonal")
CONTRASTS = (("ordinary_full", "wrapped_full"), ("ordinary_diagonal", "wrapped_diagonal"),
             ("wrapped_diagonal", "wrapped_full"), ("ordinary_diagonal", "ordinary_full"))


def rng_for(seed, split_id, trial, stream, condition=0):
    return np.random.Generator(np.random.PCG64(np.random.SeedSequence(
        [stream, condition, trial, split_id, seed])))


def validate_config(c, split):
    required = {"seed", "splits", "steps", "dt_seconds", "initial_center_rad", "prior_half_width_rad",
                "rates_rad_per_second", "process_kappas", "process_dependence", "measurement_kappas",
                "measurement_dependences", "inverse_cdf_tolerance", "divergence_threshold_rad",
                "divergence_consecutive_ticks", "bootstrap_resamples", "interval_alpha"}
    if set(c) != required or split not in c["splits"]:
        raise ValueError("unknown/missing configuration fields or split")
    for key in ("seed", "steps", "divergence_consecutive_ticks", "bootstrap_resamples"):
        if type(c[key]) is not int or c[key] < (0 if key == "seed" else 1):
            raise ValueError(f"invalid {key}")
    ids = []
    for item in c["splits"].values():
        if set(item) != {"stream_id", "trials"} or type(item["trials"]) is not int or item["trials"] < 2:
            raise ValueError("each split needs at least two trials")
        if type(item["stream_id"]) is not int or item["stream_id"] < 0:
            raise ValueError("invalid split stream ID")
        ids.append(item["stream_id"])
    if len(set(ids)) != len(ids):
        raise ValueError("split stream IDs must be distinct")
    for key in ("initial_center_rad", "prior_half_width_rad", "rates_rad_per_second",
                "process_kappas", "measurement_kappas"):
        if np.shape(c[key]) != (2,) or not np.all(np.isfinite(c[key])):
            raise ValueError(f"invalid pair {key}")
    width = np.asarray(c["prior_half_width_rad"])
    if np.any((width <= 0) | (width >= np.pi)):
        raise ValueError("prior half widths must be in (0, pi)")
    if not np.isfinite(c["dt_seconds"]) or c["dt_seconds"] <= 0:
        raise ValueError("dt must be positive and finite")
    if not 0 < c["interval_alpha"] < 1 or not 0 < c["divergence_threshold_rad"] < np.pi:
        raise ValueError("invalid interval alpha or divergence threshold")
    if c["divergence_consecutive_ticks"] > c["steps"]+1:
        raise ValueError("divergence duration exceeds the experiment")
    if len(c["measurement_dependences"]) < 1 or len(set(c["measurement_dependences"])) != len(c["measurement_dependences"]):
        raise ValueError("measurement conditions must be nonempty and distinct")
    for lam in [c["process_dependence"]] + c["measurement_dependences"]:
        if not np.isfinite(lam) or abs(lam) >= 1:
            raise ValueError("dependence must have magnitude < 1")
    for k in c["process_kappas"] + c["measurement_kappas"]:
        inverse_cdf(float(k), c["inverse_cdf_tolerance"])


def score_trials(truth, estimates, posterior_covariances, failure_ticks, seam_counts, config):
    """Time summaries first; trial is the independent resampling unit."""
    n, ticks, d = truth.shape
    complete = (failure_ticks < 0) & np.all(np.isfinite(estimates), axis=(1, 2))
    error = np.full_like(truth, np.nan)
    error[complete] = wrap(truth[complete]-estimates[complete])
    rmse = np.full(n, np.nan)
    nees = np.full(n, np.nan)
    coverage = np.full(n, np.nan)
    divergence = np.zeros(n, dtype=bool)
    if np.any(complete):
        e = error[complete]
        rmse[complete] = np.sqrt(np.mean(e*e, axis=(1, 2)))
        solved = np.linalg.solve(posterior_covariances[None, :, :, :], e[..., None])[..., 0]
        q = np.sum(e*solved, axis=-1)
        nees[complete] = q.mean(axis=1)
        # For d=2 only; the Gaussian reference threshold is derived in protocol.
        if d != 2:
            raise ValueError("coverage diagnostic currently requires dimension 2")
        coverage[complete] = np.mean(q <= -2*np.log(.05), axis=1)
        exceeds = np.max(abs(e), axis=2) > config["divergence_threshold_rad"]
        consecutive = np.zeros(len(e), dtype=int)
        diverged = np.zeros(len(e), dtype=bool)
        for k in range(ticks):
            consecutive = np.where(exceeds[:, k], consecutive+1, 0)
            diverged |= consecutive >= config["divergence_consecutive_ticks"]
        divergence[complete] = diverged
    # Bounded all-trial score keeps numerical failures in primary comparisons.
    score = np.where(complete, rmse, np.pi)
    raw = {"rmse_rad": rmse, "score_rad": score, "numerical_failure": ~complete,
           "diverged_completed": divergence, "mean_nees": nees, "coverage_95_reference": coverage,
           "seam_fraction": seam_counts/ticks}
    good = int(complete.sum())
    summary = {
        "trials": n, "completed_trials": good, "numerical_failures": int(n-good),
        "diverged_completed_trials": int(divergence.sum()),
        "mean_all_trial_score_rad": float(score.mean()),
        "score_p50_rad": float(np.quantile(score, .5)), "score_p95_rad": float(np.quantile(score, .95)),
        "mean_completed_trial_rmse_rad": float(rmse[complete].mean()) if good else None,
        "mean_completed_trial_nees": float(nees[complete].mean()) if good else None,
        "mean_completed_trial_reference_coverage": float(coverage[complete].mean()) if good else None,
        "mean_completed_trial_seam_fraction": float(raw["seam_fraction"][complete].mean()) if good else None,
    }
    return raw, summary


def paired_intervals(scores, rng, resamples, alpha, family_size):
    """Approximate percentile bootstrap and simultaneous distribution-free bound."""
    n = scores.shape[1]
    differences = np.column_stack([scores[ALGORITHMS.index(a)]-scores[ALGORITHMS.index(b)]
                                   for a, b in CONTRASTS])
    boots = []
    for start in range(0, resamples, 128):
        ids = rng.integers(0, n, size=(min(128, resamples-start), n))
        boots.append(differences[ids].mean(axis=1))
    boot = np.concatenate(boots)
    width = 2*np.pi*np.sqrt(np.log(2*family_size/alpha)/(2*n))
    results = []
    for j, (a, b) in enumerate(CONTRASTS):
        mean = float(differences[:, j].mean())
        results.append({"contrast": f"{a} minus {b}", "mean_difference_rad": mean,
                        "paired_percentile_bootstrap_interval_rad": np.quantile(boot[:, j], [alpha/2, 1-alpha/2]).tolist(),
                        "simultaneous_hoeffding_interval_rad": [max(-np.pi, mean-width), min(np.pi, mean+width)],
                        "bootstrap_resamples": resamples, "resampling_unit": "paired independent trial",
                        "bootstrap_interval_is_approximate": True, "family_size": family_size, "alpha": alpha})
    return results


def run(config, output, split="smoke"):
    validate_config(config, split)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.json").write_text(json.dumps(config, indent=2)+"\n", encoding="utf-8")
    n = config["splits"][split]["trials"]
    split_id = config["splits"][split]["stream_id"]
    steps, dt, seed = config["steps"], config["dt_seconds"], config["seed"]
    ticks, conditions = steps+1, config["measurement_dependences"]
    center, half_width = np.array(config["initial_center_rad"]), np.array(config["prior_half_width_rad"])
    p0 = np.diag(half_width**2/3)
    q, q_audit = pair_covariance(config["process_kappas"], config["process_dependence"])
    rates = np.tile(config["rates_rad_per_second"], (steps, 1))
    arrays = {"rates": rates, "time_seconds": dt*np.arange(ticks), "prior_covariance": p0,
              "truth": np.empty((n, ticks, 2)), "process_noise": np.empty((n, steps, 2)),
              "initial_error": np.empty((n, 2)),
              "measurements": np.empty((len(conditions), n, ticks, 2)),
              "measurement_noise": np.empty((len(conditions), n, ticks, 2))}
    for trial in range(n):
        initial_error = rng_for(seed, split_id, trial, 0).uniform(-half_width, half_width)
        w, _, _ = sample_von_mises_pair(rng_for(seed, split_id, trial, 1), steps,
            config["process_kappas"], config["process_dependence"], config["inverse_cdf_tolerance"])
        truth, _ = simulate(wrap(center+initial_error), rates, w, np.zeros((ticks, 2)), dt)
        arrays["initial_error"][trial], arrays["process_noise"][trial], arrays["truth"][trial] = initial_error, w, truth
        for ci, lam in enumerate(conditions):
            e, _, _ = sample_von_mises_pair(rng_for(seed, split_id, trial, 2, ci), ticks,
                config["measurement_kappas"], lam, config["inverse_cdf_tolerance"])
            arrays["measurement_noise"][ci, trial] = e
            arrays["measurements"][ci, trial] = wrap(truth+e)
    root = Path(__file__).resolve().parents[3]
    metrics = {"schema_version": 1, "config": config, "split": split,
               "scope": "fixed two-angle scenario, paired estimator comparison; not full roadmap benchmark",
               "algorithms": list(ALGORITHMS), "conditions": [], "process_covariance_rad2": q.tolist(),
               "process_covariance_audit": q_audit, "prior_covariance_rad2": p0.tolist(),
               "provenance": _provenance(root),
               "rng": {"algorithm": "PCG64", "seed_sequence_fields": ["stream", "condition_index", "trial", "split_id", "root_seed"],
                       "streams": {"prior": 0, "process": 1, "measurement": 2, "bootstrap": 3},
                       "root_seed": seed, "split_id": split_id, "trial_ids": list(range(n))},
               "numerical_failures": [], "tuning": "none; specified moments without inflation; equal zero tuning budget"}
    protocol_names = ("filtering_derivations.md", "paired_torus_protocol.md")
    protocol = _protocol_root(*protocol_names) / "docs"
    protocol_files = [protocol / name for name in protocol_names]
    metrics["protocol_sha256"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in protocol_files}
    estimates_all, covariances_all, scores_all, failures_all = [], [], [], []
    csv_rows = []
    for ci, lam in enumerate(conditions):
        r, r_audit = pair_covariance(config["measurement_kappas"], lam)
        condition = {"lambda": lam, "measurement_covariance_rad2": r.tolist(), "covariance_audit": r_audit,
                     "algorithms": {}}
        estimates_c, covariances_c, scores_c, failures_c = [], [], [], []
        for algorithm in ALGORITHMS:
            innovation, covariance_mode = algorithm.split("_")
            q_used = q if covariance_mode == "full" else np.diag(np.diag(q))
            r_used = r if covariance_mode == "full" else np.diag(np.diag(r))
            try:
                schedule = covariance_schedule(p0, q_used, r_used, ticks)
                estimates, seams, failures = replay_batch(arrays["measurements"][ci], center, rates, dt, schedule, innovation)
                covariances = schedule.covariances
                symmetrization = schedule.max_symmetrization_rad2
            except (np.linalg.LinAlgError, FloatingPointError) as error:
                # Invalid mathematical inputs are rejected earlier; numerical failure is retained.
                estimates = np.full((n, ticks, 2), np.nan)
                covariances = np.full((ticks, 2, 2), np.nan)
                seams, failures, symmetrization = np.zeros(n, dtype=int), np.zeros(n, dtype=int), None
                metrics["numerical_failures"].append({"condition": ci, "algorithm": algorithm,
                    "stage": "covariance_schedule_or_replay", "exception": str(error), "affected_trials": n})
            raw, summary = score_trials(arrays["truth"], estimates, covariances, failures, seams, config)
            summary.update({"Q_supplied_rad2": q_used.tolist(), "R_supplied_rad2": r_used.tolist(),
                            "max_covariance_symmetrization_rad2": symmetrization, "regularizations": 0})
            condition["algorithms"][algorithm] = summary
            estimates_c.append(estimates)
            covariances_c.append(covariances)
            scores_c.append(raw["score_rad"])
            failures_c.append(failures)
            for trial in range(n):
                row = {"condition_index": ci, "lambda": lam, "algorithm": algorithm, "trial": trial,
                       "split": split, "failure_tick": int(failures[trial])}
                for key, values in raw.items():
                    value = values[trial].item()
                    row[key] = None if isinstance(value, float) and not np.isfinite(value) else value
                csv_rows.append(row)
        scores_c = np.array(scores_c)
        condition["paired_contrasts"] = paired_intervals(scores_c, rng_for(seed, split_id, 0, 3, ci),
            config["bootstrap_resamples"], config["interval_alpha"], len(conditions)*len(CONTRASTS))
        metrics["conditions"].append(condition)
        estimates_all.append(estimates_c)
        covariances_all.append(covariances_c)
        scores_all.append(scores_c)
        failures_all.append(failures_c)
    arrays.update(estimates=np.array(estimates_all), posterior_covariances=np.array(covariances_all),
                  scores=np.array(scores_all), failure_ticks=np.array(failures_all))
    metrics["inverse_cdf_audits"] = [inverse_cdf(float(k), config["inverse_cdf_tolerance"]).audit()
        for k in sorted(set(config["process_kappas"]+config["measurement_kappas"]))]
    metrics["sampler_audits_passed"] = all(a["max_audited_cdf_residual"] <= config["inverse_cdf_tolerance"]
                                            for a in metrics["inverse_cdf_audits"])
    metrics["total_numerical_failures"] = sum(a["numerical_failures"] for c in metrics["conditions"] for a in c["algorithms"].values())
    np.savez_compressed(output / "raw.npz", **arrays)
    with (output / "trials.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(csv_rows[0]))
        writer.writeheader()
        writer.writerows(csv_rows)
    metrics["raw_sha256"] = hashlib.sha256((output / "raw.npz").read_bytes()).hexdigest()
    metrics["trials_csv_sha256"] = hashlib.sha256((output / "trials.csv").read_bytes()).hexdigest()
    (output / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    render(output)
    return metrics


def render(output):
    """Regenerate both the figure and report from saved results only."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output = Path(output)
    m = json.loads((output / "metrics.json").read_text(encoding="utf-8"))
    confidence_label = f"{100*(1-m['config']['interval_alpha']):g}%"
    with np.load(output / "raw.npz", allow_pickle=False) as saved:
        raw = dict(saved)
    colors = ["#15803d", "#65a30d", "#dc2626", "#d97706"]
    fig, ax = plt.subplots(1, 3, figsize=(16, 5), constrained_layout=True)
    labels = [f"lambda={c['lambda']:g}" for c in m["conditions"]]
    for ai, algorithm in enumerate(ALGORITHMS):
        ax[0].bar(np.arange(len(labels))+(ai-1.5)*.18, raw["scores"][:, ai].mean(axis=1),
                  width=.17, label=algorithm.replace("_", " / "), color=colors[ai])
    ax[0].set(xticks=np.arange(len(labels)), xticklabels=labels, ylabel="Mean trial error score [rad]",
              title=f"{m['split'].capitalize()}: {raw['truth'].shape[0]} paired trials / condition")
    ax[0].legend(fontsize=8)
    for ci, c in enumerate(m["conditions"]):
        contrast = c["paired_contrasts"][2]
        mean = contrast["mean_difference_rad"]
        lo, hi = contrast["paired_percentile_bootstrap_interval_rad"]
        # Use lines instead of errorbar: a percentile interval need not contain its sample mean.
        ax[1].plot([ci, ci], [lo, hi], color="#15803d", linewidth=2)
        ax[1].scatter([ci], [mean], color="#15803d")
    ax[1].axhline(0, color="0.4", linewidth=1)
    ax[1].set(xticks=np.arange(len(labels)), xticklabels=labels,
              ylabel="Diagonal minus full: trial score [rad]",
              title=f"Wrapped filter: covariance effect\nApproximate paired {confidence_label} bootstrap intervals")
    ci = len(m["conditions"])-1
    for ai, algorithm in enumerate(ALGORITHMS):
        estimate = raw["estimates"][ci, ai, 0]
        if np.all(np.isfinite(estimate)):
            error = wrap(raw["truth"][0]-estimate)
            ax[2].plot(raw["time_seconds"], np.sqrt(np.mean(error*error, axis=1)),
                       color=colors[ai], label=algorithm.replace("_", " / "), alpha=.85)
    ax[2].set(xlabel="Time [s]", ylabel="Coordinate RMS error [rad]",
              title=f"Declared example: trial 0, {labels[-1]}")
    ax[2].legend(fontsize=8)
    fig.savefig(output / "benchmark.png", dpi=150, bbox_inches="tight")
    plt.close(fig)
    lines = ["# Paired torus benchmark", "", f"Split: {m['split']}. Trials per condition: {raw['truth'].shape[0]}. "
             "All four algorithms replay identical inputs, truth, and observations within each trial.", "",
             "Mean error below is the mean trial coordinate RMSE, with pi penalty for numerical failure. "
             "Diverged but numerically complete trials are included. NEES and coverage are local Gaussian-reference diagnostics.", "",
             "| Lambda | Algorithm | Mean score [rad] | p95 score | Numerical failures | Diverged completed | Mean NEES | Reference coverage |",
             "|---|---|---:|---:|---:|---:|---:|---:|"]
    for c in m["conditions"]:
        for name, a in c["algorithms"].items():
            nees, coverage = a["mean_completed_trial_nees"], a["mean_completed_trial_reference_coverage"]
            lines.append(f"| {c['lambda']} | {name} | {a['mean_all_trial_score_rad']:.6f} | {a['score_p95_rad']:.6f} | "
                f"{a['numerical_failures']} | {a['diverged_completed_trials']} | {nees if nees is not None else 'NA'} | "
                f"{coverage if coverage is not None else 'NA'} |")
    lines += ["", "Positive contrasts favor the subtracted (second) algorithm. Bootstrap intervals are approximate and marginal; "
              "Hoeffding intervals control the stated family under the iid trial model.", "",
              f"| Lambda | Paired contrast | Mean difference [rad] | Approximate {confidence_label} bootstrap | Simultaneous {confidence_label} Hoeffding |",
              "|---|---|---:|---|---|"]
    for c in m["conditions"]:
        for p in c["paired_contrasts"]:
            interval = lambda key: "["+", ".join(f"{x:.6f}" for x in p[key])+"]"
            lines.append(f"| {c['lambda']} | {p['contrast']} | {p['mean_difference_rad']:.6f} | "
                         f"{interval('paired_percentile_bootstrap_interval_rad')} | {interval('simultaneous_hoeffding_interval_rad')} |")
    lines += ["", "![Benchmark figure](benchmark.png)", "", "Scope: fixed two-angle scenario; no invariant-filter, "
              "global Bayesian optimality, calibrated-posterior, controller, or serial-latency claim. "
              "Proofs and qualifications: docs/filtering_derivations.md and docs/paired_torus_protocol.md in the source checkout."]
    (output / "report.md").write_text("\n".join(lines)+"\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--split", choices=("smoke", "pilot", "evaluation"), default="smoke")
    parser.add_argument("--replot", type=Path)
    args = parser.parse_args()
    if args.replot:
        if args.config or args.output:
            parser.error("--replot cannot be combined with --config/--output")
        render(args.replot)
        return
    if not args.config or not args.output:
        parser.error("provide --config and a new --output directory")
    metrics = run(json.loads(args.config.read_text(encoding="utf-8")), args.output, args.split)
    print(json.dumps({"output": str(args.output.resolve()), "split": args.split,
                      "total_numerical_failures": metrics["total_numerical_failures"],
                      "sampler_audits_passed": metrics["sampler_audits_passed"]}))
    if metrics["total_numerical_failures"] or not metrics["sampler_audits_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
