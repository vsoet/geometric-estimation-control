"""Render the verified Steps 9–10 result without changing any default model."""
import argparse
import json
from pathlib import Path

from geometric_estimation.experiments.audit_attitude_load_sensitivity import audit


def render(root):
    checked,total = audit(root)
    summary = json.loads((root/"summary.json").read_text(encoding="utf-8"))
    progress = json.loads((root/"progress.json").read_text(encoding="utf-8"))
    prior = json.loads(Path("results/attitude-stochastic-mpc/summary.json").read_text(encoding="utf-8"))
    lines = [
        "# Verified persistent-load follow-up",
        "",
        f"The trace audit reconstructed {checked} completed trajectory packets across {total} scheduled runs. "
        f"The simulation batch took {progress['elapsed_s']/60:.1f} minutes on the project laptop.",
        "",
        "| Held-out load | Policy | Candidate | Mean hold RMSE, baseline / candidate (deg) | Paired change (95% descriptive interval) | Settled | Fallback % | EKF p95 ms | Solver p95 ms |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    def show(values,digits=2,scale=1):
        return " / ".join(f"{x*scale:.{digits}f}" for x in values)
    for key,x in summary["cells"].items():
        split, mode, law, arm = key.split("/")
        if split != "heldout":
            continue
        if not x["n_success_pairs"]:
            lines.append(f"| {law} | {mode} | {arm} | No successful pairs | | | | | |")
            continue
        lower,upper = x["descriptive_bootstrap_95_deg"]
        lines.append(f"| {law} | {mode} | {arm} | {show(x['hold_rmse_deg'],3)} "
                     f"| {x['hold_delta_deg']:+.3f} [{lower:+.3f}, {upper:+.3f}] "
                     f"| {x['settled'][0]}/{x['n_success_pairs']} / {x['settled'][1]}/{x['n_success_pairs']} "
                     f"| {show(x['fallback_fraction'],2,100)} | {show(x['filter_p95_ms'],3)} | {show(x['solve_p95_ms'])} |")
    x = summary["cells"]["heldout/iterations/constant/known_load"]
    y = summary["cells"]["heldout/iterations/constant/bias_rw_x10"]
    lines += ["", "## What this distinguishes", ""]
    if x.get("n_success_pairs"):
        lines += [f"Supplying the exact persistent body torque to the estimator only changed the mean hold RMSE "
                  f"by {x['hold_delta_deg']:+.3f}° and the settling count from {x['settled'][0]} to {x['settled'][1]} "
                  f"out of {x['n_success_pairs']} matched diagnostic pairs. "
                  f"Rate RMSE was {show(x['rate_rmse_rad_s'],4)} rad/s and bias RMSE was "
                  f"{show(x['bias_rmse_rad_s'],4)} rad/s (baseline / oracle). "
                  "The probe tests omitted torque in the estimator, not the efficacy or identifiability of an estimated disturbance state.", ""]
    if y.get("n_success_pairs"):
        lines += [f"Changing just the assumed bias random walk changed constant-load hold RMSE by "
                  f"{y['hold_delta_deg']:+.3f}° under the same untimed-deadline diagnostic. "
                  "This tests one large perturbation, not all bias models or jointly estimated load/bias.", ""]
    lines += ["## Decision and original reference", ""]
    if summary["candidate_passes"]:
        lines += ["The fixed bias-RW candidate passes the predeclared screening gates. The installed default remains unchanged in this evidence packet; this warrants a separately reviewed default change and broader replication.", ""]
    else:
        lines += ["The fixed bias-RW candidate does not pass all predeclared screening gates. Keep the frozen multiplicative EKF and nominal MPC defaults, and do not treat the oracle as a deployment candidate.", ""]
    for key,checks in summary["decision"].items():
        missed = [k for k,v in checks.items() if not v]
        lines.append(f"- {key}: " + (", ".join(missed) if missed else "passes all gates"))
    lines += ["", "Original nominal MPC baseline, with deadline policy (12 seeds per load):", "",
              "| Original load | Hold RMSE (deg) | Settled | Fallback % | Solver p95 (ms, pooled) |",
              "|---|---:|---:|---:|---:|"]
    for law in ("iid","constant"):
        old = prior[law]["nominal"]
        fallback_pct = 100*sum(old["fallbacks"].values())/old["decisions"]
        lines.append(f"| {law} | {old['hold_deg']:.3f} | {old['settled']}/12 "
                     f"| {fallback_pct:.2f} | {old['solve_ms']['p95']:.2f} |")
    lines += ["", "The original run had no applied violations. See its [report](../attitude-stochastic-mpc/report.md). "
              "Use the same-seed baseline columns above for actual effect estimates; new solver p95 is a median of per-trial p95s, not a pooled p95. "
              "The new held-out groups have eight seeds per law and draw different loads, so do not subtract the archived and fresh estimates as if paired. "
              "Original and current timing can differ with machine load; a missed wall deadline may change the applied command.", "",
              "Machine-readable evidence: [paired summary](summary.json), [all trial metrics](trials.json), [frozen protocol](config.json), "
              "[trace audit](audit.json), [regression tests](regression.xml)."]
    return "\n".join(lines)+"\n", dict(checked_successful_trajectories=checked,total=total,verified=True,candidate_passes=summary["candidate_passes"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    args = p.parse_args()
    report, audit_record = render(args.output)
    (args.output/"audit.json").write_text(json.dumps(audit_record,indent=2)+"\n",encoding="utf-8")
    (args.output/"report.md").write_text(report,encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()

