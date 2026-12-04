"""Run a development diagnostic, or redraw its plot from saved artifacts."""

import argparse
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import subprocess
import sys

import numpy as np
from scipy.integrate import quad

from geometric_estimation.geometry.angles import wrap, wrapping_example
from geometric_estimation.models.torus import simulate
from geometric_estimation.noise.circular import density, inverse_cdf, sample_von_mises_pair


def _rms(a):
    return float(np.sqrt(np.mean(np.square(a))))


def _protocol_root(*files):
    """Find checked-out protocol documents without assuming a wheel lives in src."""
    cwd = Path.cwd().resolve()
    source = Path(__file__).resolve().parents[3]
    for candidate in (source, cwd, *cwd.parents):
        if ((candidate / "pyproject.toml").is_file()
                and (candidate / "src/geometric_estimation").is_dir()
                and all((candidate / "docs" / name).is_file() for name in files)):
            return candidate
    raise FileNotFoundError("Run the benchmark from the project checkout containing its protocol docs.")

def _provenance(root):
    def git(*args):
        try:
            result = subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True, check=True)
            return result.stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            return None
    source_tree = (root / "pyproject.toml").is_file() and (root / "src/geometric_estimation").is_dir()
    if not source_tree:
        root = Path(__file__).resolve().parents[1]
    files = sorted((root / "src" if source_tree else root).rglob("*.py"))
    files += [p for p in (root / "pyproject.toml", root / "requirements-lock.txt") if p.is_file()]
    lock = root / "requirements-lock.txt"
    packages = ([line.split("==")[0] for line in lock.read_text().splitlines()
                 if "==" in line and not line.startswith("#")] if lock.is_file()
                else ["numpy", "scipy", "matplotlib"])
    return {
        "python": sys.version, "executable": sys.executable,
        "platform": platform.platform(), "machine": platform.machine(),
        "processor": platform.processor(), "logical_cpu_count": os.cpu_count(),
        "precision": "float64", "bit_generator": "PCG64", "git_commit": git("rev-parse", "HEAD"),
        "source_checkout_detected": source_tree,
        "git_status": git("status", "--porcelain"),
        "package_versions": {p: importlib.metadata.version(p) for p in packages + ["geometric-estimation-control"]},
        "thread_environment": {p: os.environ.get(p) for p in
                               ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")},
        "source_sha256": {str(p.relative_to(root)).replace("\\", "/"): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in files},
    }


def _diagnostics(angles, uv, kappas, lam, sampling, tolerance):
    n = len(angles)
    # 2 conditions * (4 marginal moments + 2 copula moments + 18 CDF checks).
    # A union bound is valid even though statistics share samples.
    family_size, alpha = 48, 1e-6
    moment_tol = float(np.sqrt(2 * np.log(2*family_size/alpha) / n))
    cdf_tol = float(np.sqrt(np.log(2*family_size/alpha) / (2*n)))
    marginals = []
    all_pass = True
    for j, k in enumerate(kappas):
        table = inverse_cdf(float(k), tolerance)
        expected_cos = quad(lambda x: np.cos(x)*density(x, k), -np.pi, np.pi,
                            epsabs=1e-12, epsrel=1e-12)[0]
        observed_cos, observed_sin = float(np.cos(angles[:, j]).mean()), float(np.sin(angles[:, j]).mean())
        # Fixed angular thresholds: no plug-in parameter estimation or KS p-values.
        thresholds = np.linspace(-np.pi, np.pi, 11)[1:-1]
        exact_cdf = np.array([quad(lambda x: density(x, k), -np.pi, t,
                                   epsabs=1e-12, epsrel=1e-12)[0] for t in thresholds])
        ecdf = np.mean(angles[:, j, None] <= thresholds, axis=0)
        discrepancy = float(np.max(abs(ecdf-exact_cdf)))
        b = table.discretization_bound
        # For cos and sin, variation on [-pi, pi] is 4; see proof in noise_models.md.
        passed = (abs(observed_cos-expected_cos) <= moment_tol+4*b and
                  abs(observed_sin) <= moment_tol+4*b and discrepancy <= cdf_tol+b)
        all_pass &= passed
        marginals.append({"kappa": k, "mean_cos": observed_cos, "expected_cos": expected_cos,
                          "mean_sin": observed_sin, "expected_sin": 0.0,
                          "max_fixed_threshold_cdf_error": discrepancy,
                          "cdf_thresholds_rad": thresholds.tolist(), "empirical_cdf": ecdf.tolist(),
                          "reference_cdf": exact_cdf.tolist(), "passed": bool(passed)})
    delta = 2*np.pi*(uv[:, 0]-uv[:, 1])
    c, s = float(np.cos(delta).mean()), float(np.sin(delta).mean())
    all_pass &= abs(c-lam/2) <= moment_tol and abs(s) <= moment_tol
    return {"n_iid_pairs": n, "lambda": lam, "marginals": marginals,
            "copula_cos_difference": c, "expected_copula_cos_difference": lam/2,
            "copula_sin_difference": s, "expected_copula_sin_difference": 0.0,
            "copula_cos_standard_error_theoretical": float(np.sqrt((0.5-lam*lam/4)/n)),
            "sampling": sampling, "passed": bool(all_pass),
            "hoeffding_family_alpha": alpha, "family_size": family_size,
            "moment_tolerance_before_inversion_allowance": moment_tol,
            "cdf_tolerance_before_inversion_allowance": cdf_tol}


def _validate(config):
    expected = {"seed", "steps", "dt_seconds", "initial_angles_rad", "rates_rad_per_second",
                "process_kappas", "process_dependence", "measurement_kappas", "dependent_lambda",
                "diagnostic_samples", "inverse_cdf_tolerance", "wrapping_epsilon_rad"}
    if set(config) != expected:
        raise ValueError(f"configuration fields differ: {set(config) ^ expected}")
    for key in ("seed", "steps", "diagnostic_samples"):
        if type(config[key]) is not int or config[key] < (0 if key == "seed" else 1):
            raise ValueError(f"invalid {key}")
    for key in ("initial_angles_rad", "rates_rad_per_second", "process_kappas", "measurement_kappas"):
        if np.shape(config[key]) != (2,) or not np.all(np.isfinite(config[key])):
            raise ValueError(f"invalid two-coordinate parameter: {key}")
    if not np.isfinite(config["dt_seconds"]) or config["dt_seconds"] <= 0:
        raise ValueError("dt_seconds must be positive and finite")
    for key in ("process_dependence", "dependent_lambda"):
        if not np.isfinite(config[key]) or abs(config[key]) >= 1:
            raise ValueError(f"invalid {key}")
    wrapping_example(config["wrapping_epsilon_rad"])
    for k in config["process_kappas"] + config["measurement_kappas"]:
        inverse_cdf(float(k), config["inverse_cdf_tolerance"])


def run(config, output):
    _validate(config)
    output = Path(output)
    # Preserve prior experiment artifacts: each run gets its own destination.
    output.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parents[3]
    names = ["process", "measurement_independent", "measurement_dependent",
             "diagnostic_independent", "diagnostic_dependent"]
    children = np.random.SeedSequence(config["seed"]).spawn(len(names))
    streams = {name: np.random.Generator(np.random.PCG64(child)) for name, child in zip(names, children)}
    before = {name: rng.bit_generator.state for name, rng in streams.items()}
    n, dt = config["steps"], config["dt_seconds"]
    tol = config["inverse_cdf_tolerance"]
    w, _, process_sampling = sample_von_mises_pair(streams["process"], n, config["process_kappas"],
                                                  config["process_dependence"], tol)
    rates = np.tile(config["rates_rad_per_second"], (n, 1))
    arrays = {"time_seconds": np.arange(n+1)*dt, "rates": rates, "process_noise": w}
    metrics = {"schema_version": 1, "workload": "development smoke diagnostic; no filters",
               "config": config, "wrapping_example": wrapping_example(config["wrapping_epsilon_rad"]),
               "process_sampling": process_sampling, "conditions": {}, "provenance": _provenance(root)}
    for name, lam in (("independent", 0.0), ("dependent", config["dependent_lambda"])):
        e, _, _ = sample_von_mises_pair(streams[f"measurement_{name}"], n+1,
                                       config["measurement_kappas"], lam, tol)
        theta, y = simulate(config["initial_angles_rad"], rates, w, e, dt)
        if "truth" in arrays and not np.array_equal(theta, arrays["truth"]):
            raise AssertionError("conditions must share truth")
        arrays["truth"] = theta
        a, uv, stats = sample_von_mises_pair(streams[f"diagnostic_{name}"], config["diagnostic_samples"],
                                            config["measurement_kappas"], lam, tol)
        arrays.update({f"measurement_{name}": y, f"measurement_noise_{name}": e,
                       f"samples_{name}": a, f"uniforms_{name}": uv})
        diagnostics = _diagnostics(a, uv, config["measurement_kappas"], lam, stats, tol)
        residual = wrap(y-theta)
        diagnostics["trajectory"] = {
            "time_samples": n+1, "independent_trials": 1,
            "ordinary_coordinate_residual_rms_rad": _rms(y-theta),
            "wrapped_coordinate_residual_rms_rad": _rms(residual),
            "max_noise_recovery_error_rad": float(np.max(abs(wrap(residual-e)))),
            "rms_definition": "sqrt(mean over all ticks and both coordinates of squared residual)",
            "interpretation": "sensor residual diagnostic, not estimator error or independent-trial evidence",
        }
        metrics["conditions"][name] = diagnostics
    metrics["inverse_cdf_audits"] = [inverse_cdf(float(k), tol).audit()
                                    for k in sorted(set(config["process_kappas"] + config["measurement_kappas"]))]
    metrics["rng"] = {"root_seed": config["seed"], "spawn_keys":
                      {name: list(child.spawn_key) for name, child in zip(names, children)},
                      "initial_states": before,
                      "final_states": {name: rng.bit_generator.state for name, rng in streams.items()}}
    metrics["checks_passed"] = bool(all(c["passed"] for c in metrics["conditions"].values()) and
                                    all(a["max_audited_cdf_residual"] <= tol
                                        for a in metrics["inverse_cdf_audits"]) and
                                    all(c["trajectory"]["max_noise_recovery_error_rad"] < 1e-12
                                        for c in metrics["conditions"].values()))
    np.savez_compressed(output / "raw.npz", **arrays)
    metrics["raw_sha256"] = hashlib.sha256((output / "raw.npz").read_bytes()).hexdigest()
    (output / "config.json").write_text(json.dumps(config, indent=2)+"\n", encoding="utf-8")
    (output / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    plot(output)
    return metrics


def plot(output):
    """Plot only persisted data, permitting independent regeneration."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    output = Path(output)
    metrics = json.loads((output / "metrics.json").read_text(encoding="utf-8"))
    with np.load(output / "raw.npz", allow_pickle=False) as saved:
        data = dict(saved)
    fig, axes = plt.subplots(2, 3, figsize=(15, 8), constrained_layout=True)
    ax = axes[0, 0]
    t = np.linspace(-np.pi, np.pi, 300)
    ax.plot(np.cos(t), np.sin(t), color="0.8")
    example = metrics["wrapping_example"]
    for angle in example["angles_rad"]:
        ax.plot([0, np.cos(angle)], [0, np.sin(angle)], color="#2563eb", linewidth=2)
    ax.scatter([-1, 1], [0, 0], c=["#16a34a", "#dc2626"], s=60)
    ax.annotate("Circular mean", (-1, 0), xytext=(-1, -.45))
    ax.annotate("Arithmetic mean", (1, 0), xytext=(.15, .45))
    ax.set(xlim=(-1.3, 1.3), ylim=(-1.2, 1.2), title="Averaging across the branch cut", xlabel="cos(angle)", ylabel="sin(angle)")
    ax.set_aspect("equal")
    for j in range(2):
        ax = axes[0, j+1]
        ax.scatter(data["time_seconds"], data["measurement_dependent"][:, j], s=6, alpha=.35,
                   color="#d97706", label="Dependent-noise measurement")
        # Points avoid drawing spurious lines across the branch cut.
        ax.scatter(data["time_seconds"], data["truth"][:, j], s=5, color="#2563eb", label="Shared truth")
        ax.set(title=f"Torus coordinate {j+1}", xlabel="Time [s]", ylabel="Principal angle [rad]", ylim=(-np.pi, np.pi))
        if j == 0:
            ax.legend(fontsize=8, loc="lower left")
    ax = axes[1, 0]
    for name, color in (("independent", "#2563eb"), ("dependent", "#d97706")):
        ax.hist(data[f"samples_{name}"][:, 0], bins=65, range=(-np.pi, np.pi), density=True,
                histtype="step", color=color, label=name)
    ax.plot(t, density(t, metrics["config"]["measurement_kappas"][0]), "k--", label="Specified marginal")
    ax.set(title="Matched first-coordinate marginals", xlabel="Noise [rad]", ylabel="Density [1/rad]")
    ax.legend(fontsize=8)
    for ax, name in zip(axes[1, 1:], ("independent", "dependent")):
        uv = data[f"uniforms_{name}"]
        histogram = ax.hist2d(uv[:, 0], uv[:, 1], bins=35, range=[[0, 1], [0, 1]], density=True,
                             cmap="Blues", vmin=0, vmax=2)
        c = metrics["conditions"][name]
        ax.set(title=f"{name.capitalize()}: lambda={c['lambda']:g}\nE cos(2pi(U-V)): {c['copula_cos_difference']:.4f} (target {c['expected_copula_cos_difference']:.1f})",
               xlabel="U (cut-relative CDF)", ylabel="V (cut-relative CDF)")
        ax.set_aspect("equal")
    fig.colorbar(histogram[3], ax=list(axes[1, 1:]), label="Empirical copula density", shrink=.8)
    fig.suptitle("Torus development diagnostic | float64 | 50,000 pairs per condition" if
                 metrics["config"]["diagnostic_samples"] == 50000 else "Torus development diagnostic | float64")
    fig.savefig(output / "diagnostic.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--replot", type=Path, help="regenerate diagnostic.png from saved metrics/raw data")
    args = parser.parse_args()
    if args.replot:
        if args.config or args.output:
            parser.error("--replot cannot be combined with --config/--output")
        plot(args.replot)
        return
    if not args.config or not args.output:
        parser.error("provide --config and a new --output directory")
    metrics = run(json.loads(args.config.read_text(encoding="utf-8")), args.output)
    print(json.dumps({"output": str(args.output.resolve()), "checks_passed": metrics["checks_passed"]}))
    if not metrics["checks_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
