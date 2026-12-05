"""Simulation-only nominal attitude MPC, with bounded PD fallback."""
import argparse
from collections import Counter
import json
from pathlib import Path
import platform
from time import perf_counter

import numpy as np

from geometric_estimation.experiments.attitude_pointing import pd_command, run_case
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth


def predictor(inertia, dt):
    import casadi as ca
    r, w, u = ca.SX.sym("r", 3, 3), ca.SX.sym("w", 3), ca.SX.sym("u", 3)
    j = ca.DM(inertia)
    def acc(v):
        return ca.solve(j, u - ca.cross(v, j @ v))

    mid = w + dt/2 * acc(w)
    x, y, z = ca.vertsplit(dt/2 * mid)
    a = ca.vertcat(ca.horzcat(0, -z, y), ca.horzcat(z, 0, -x), ca.horzcat(-y, x, 0))
    eye = ca.SX.eye(3)
    cycle = ca.solve(eye-a, eye+a)
    return ca.Function("predict", [r, w, u], [r @ cycle, w + dt * acc(mid)])


class NominalMPC:
    def __init__(self, plant, reference, baseline, config, *, inject_failure=False, disturbance_paths=None):
        import casadi as ca
        self.reference = reference
        self.baseline = baseline
        self.config = config
        self.inject_failure = inject_failure
        self.n = config["horizon_steps"]
        self.steps = plant["truth_substeps_per_interval"]
        self.dt = plant["control_period_s"]
        self.limits = np.asarray(plant["axis_limits_nm"], dtype=float)
        self.bound = np.tile(self.limits, self.n)
        self.last = None
        self.records = []
        u = ca.SX.sym("u", 3, self.n)
        p = ca.SX.sym("p", 12+15*self.n)
        paths = (np.zeros((1, self.n, 3)) if disturbance_paths is None
                 else np.asarray(disturbance_paths, dtype=float))
        if (paths.ndim != 3 or paths.shape[1:] != (self.n, 3) or not len(paths)
                or not np.isfinite(paths).all()):
            raise ValueError("disturbance_paths must have shape (scenarios, horizon, 3)")
        step = predictor(plant["inertia_kg_m2"], self.dt)
        loss = 0
        for path in paths:
            r, w = ca.reshape(p[:9], 3, 3), p[9:12]
            for k in range(self.n):
                q = 12 + 15*k
                rd, wd, ud = ca.reshape(p[q:q+9], 3, 3), p[q+9:q+12], p[q+12:q+15]
                r, w = step(r, w, u[:, k] + ca.DM(path[k]))
                e = r.T @ rd
                stage = (config["attitude_weight"]/2 * ca.sumsqr(r-rd)
                         + config["rate_weight"] * ca.sumsqr(w-e @ wd))
                loss += stage * (config["terminal_multiplier"] if k == self.n-1 else 1)
                loss += config["effort_weight"] * ca.sumsqr(u[:, k]-ud)
        loss /= len(paths)
        nlp = dict(x=ca.vec(u), p=p, f=loss)
        options = dict(qpsol="qrqp", hessian_approximation="limited-memory",
                       max_iter=config["max_iterations"], tol_pr=config["tolerance"],
                       tol_du=config["tolerance"], print_header=False,
                       print_iteration=False, print_status=False, print_time=False, error_on_fail=False,
                       qpsol_options=dict(print_header=False, print_iter=False, error_on_fail=False))
        self.solve = ca.nlpsol("attitude_mpc", "sqpmethod", nlp, options)
        self.fail_solver = (ca.nlpsol("attitude_mpc_no_iterations", "sqpmethod", nlp,
                                      dict(options, max_iter=0)) if inject_failure else None)

    def __call__(self, k, rotation, rate):
        start = perf_counter()
        ref = self.reference
        last = len(ref.applied_body_nm)
        params = [rotation.ravel(order="F"), rate]
        ff = []
        for tick in range(k, k+self.n):
            score = min(tick+1, last) * self.steps
            u = ref.applied_body_nm[tick] if tick < last else np.zeros(3)
            ff.append(u)
            params.extend((ref.rotation_b_to_i[score].ravel(order="F"),
                           ref.rate_body_rad_s[score], u))
        guess = (np.asarray(ff) if self.last is None
                 else np.vstack((self.last[1:], ff[-1])))
        forced = self.inject_failure and k == self.config["forced_failure_tick"]
        if forced:
            guess = np.broadcast_to(self.limits, guess.shape)
        solver = self.fail_solver if forced else self.solve
        solve_start = perf_counter()
        try:
            solve = solver(x0=guess.ravel(), p=np.concatenate(params), lbx=-self.bound, ubx=self.bound)
            state = solver.stats()
            status = str(state.get("return_status", "unknown"))
            iterations = state.get("iter_count")
            candidate = np.asarray(solve["x"], dtype=float).reshape(self.n, 3)
        except RuntimeError as exc:
            state, status, iterations = {}, f"solver exception: {type(exc).__name__}", None
            candidate = np.full_like(guess, np.nan)
        solve_ms = 1000*(perf_counter()-solve_start)
        decision_ms = 1000*(perf_counter()-start)
        valid = (np.isfinite(candidate).all() and
                 np.all(np.abs(candidate) <= self.limits + self.config["tolerance"]))
        reason = (status if not state.get("success", False) else
                  "invalid_solution" if not valid else
                  "late_solution" if decision_ms > self.config["deadline_ms"] else None)
        if reason is None:
            self.last = np.clip(candidate, -self.limits, self.limits)
            command = self.last[0].copy()
        else:
            self.last = None
            j = k*self.steps
            command = pd_command(rotation, rate, ref.rotation_b_to_i[j],
                                 ref.rate_body_rad_s[j], ref.applied_body_nm[k],
                                 np.asarray(self.baseline["kp_nm_per_rad"]),
                                 np.asarray(self.baseline["kd_nm_s_per_rad"]))
        self.records.append(dict(tick=k, forced=forced, solver_status=status, iterations=iterations,
                                 fallback=reason, solve_ms=solve_ms, decision_ms=decision_ms))
        return command


def main():
    import casadi
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    def read(name):
        return json.loads((args.root / "configs" / f"{name}.json").read_text(encoding="utf-8"))
    plant, sensors, baseline, config = map(read, ("attitude_truth", "attitude_sensors",
                                                "attitude_pointing_baseline", "attitude_mpc"))
    ref, audit = slew_hold_truth(plant, sensors["slew_hold"])
    args.output.mkdir(parents=True, exist_ok=False)
    summary = dict(casadi=casadi.__version__, platform=platform.platform(), reference_audit=audit,
                   solver_config=config, cases={})
    for name, scenario in baseline["scenarios"].items():
        pd, _ = run_case(plant, ref, scenario, baseline, "feedback")
        for force in ((False, True) if name == "perturbed" else (False,)):
            key = name + ("-injected" if force else "")
            mpc = NominalMPC(plant, ref, baseline, config, inject_failure=force)
            # Initialize the ordinary solver on this machine; discard the first decision.
            mpc(0, ref.rotation_b_to_i[0], ref.rate_body_rad_s[0])
            mpc.last, mpc.records = None, []
            metrics, arrays = run_case(plant, ref, scenario, baseline, "feedback", controller=mpc)
            records = mpc.records
            def timing(field):
                v = [x[field] for x in records]
                return dict(median=float(np.median(v)), p95=float(np.percentile(v, 95)),
                            p99=float(np.percentile(v, 99)), max=max(v))
            summary["cases"][key] = dict(pd=pd, mpc=metrics, solve_ms=timing("solve_ms"),
                                         decision_ms=timing("decision_ms"),
                                         solver_status=dict(Counter(x["solver_status"] for x in records)),
                                         over_deadline=sum(x["decision_ms"] > config["deadline_ms"] for x in records),
                                         fallback=dict(Counter(x["fallback"] for x in records if x["fallback"])),
                                         forced=[x for x in records if x["forced"]])
            np.savez_compressed(args.output / f"{key}.npz", **arrays)
            (args.output / f"{key}-solver.json").write_text(json.dumps(records, indent=2)+"\n", encoding="utf-8")
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
