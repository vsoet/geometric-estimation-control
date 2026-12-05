"""Independently audit saved disturbance-extension traces and write the closeout."""
import argparse
import csv
from hashlib import sha256
from pathlib import Path
import subprocess
import sys
from time import sleep, monotonic
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from geometric_estimation.experiments.attitude_closed_loop import streams
from geometric_estimation.experiments.attitude_ukf import recovery
from geometric_estimation.experiments.persistent_load_diagnosis import read, write
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.geometry.so3 import exp_so3

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--wait-seconds",type=float,default=0.)
    a=p.parse_args()
    root=a.root
    deadline=monotonic()+a.wait_seconds
    while monotonic()<deadline:
        if (root/"progress.json").exists() and read(root/"progress.json")["status"] in ("complete","error"):
            break
        sleep(8)
    manifest=read(root/"protocol.json")
    plan=read(root/"progress.json")
    pick=read(root/"freeze.json")
    result=read(root/"summary.json")
    rows=read(root/"trials.json")
    cfg=manifest["config"]
    plant,sensors,base,protocol=(cfg[k] for k in ("attitude_truth","attitude_sensors",
        "attitude_pointing_baseline","attitude_closed_loop"))
    dt=plant["control_period_s"]
    hz=sensors["gyro_hz"]
    count=plant["control_intervals"]
    stride=round(hz*dt)
    samples=count*stride+1
    slew=round(base["slew_s"]*hz)
    ref=slew_hold_truth(plant,sensors["slew_hold"])[0].rotation_b_to_i[::plant["truth_substeps_per_interval"]//stride]
    assert plan["status"]=="complete" and plan["total"]==plan["completed"]==len(rows)
    expected={(s,c,v) for s in manifest["dev"] for c in manifest["conditions"][:2]
              for v in ("baseline","known_load",*manifest["walks"])}
    expected|={(s,c,v) for s in manifest["heldout"] for c in manifest["conditions"]
               for v in ("baseline","candidate","known_load")}
    assert len(expected)==len(rows) and expected=={(r["seed"],r["condition"],r["arm"]) for r in rows}
    rm=lambda v:float(np.sqrt(np.mean(v*v)))
    checked=0
    for r in rows:
        c=r["condition"]
        case=dict(protocol["scenarios"]["slew_outage" if c.endswith("-outage") else "nominal_sensor"],
            disturbance_half_width_nm=manifest["half_width"],disturbance_temporal_model=c.split("-")[0])
        b,g,o,d=streams(r["seed"],samples,count,sensors,case)
        assert sha256(b"".join(x.tobytes() for x in (b,g,o,d))).hexdigest()==r["matching_sha256"]
        if r["failure"] is not None:
            assert not (root/(r["key"]+".npz")).exists()
            continue
        solver=read(root/(r["key"]+"-solver.json"))
        with np.load(root/(r["key"]+".npz"),allow_pickle=False) as x:
            for k,v in zip(("truth_bias","gyro_noise","orientation_noise","external_disturbance_nm"),(b,g,o,d)):
                np.testing.assert_array_equal(x[k],v)
            mask=np.arange(samples)%(hz//sensors["orientation_hz"])==0
            if case["outage_s"]:
                aa,bb=(round(t*hz) for t in case["outage_s"]); mask[aa:bb]=False
            np.testing.assert_array_equal(x["orientation_available"],mask)
            assert np.isnan(x["orientation_b_to_i"][~mask]).all()
            np.testing.assert_allclose(x["gyro_rad_s"],x["truth_rate"]+b+g,atol=1e-14,rtol=0)
            np.testing.assert_allclose(x["orientation_b_to_i"][mask],x["truth_rotation"][mask]@
                np.stack([exp_so3(v) for v in o[mask]]),atol=1e-14,rtol=0)
            limits=np.asarray(plant["axis_limits_nm"])
            np.testing.assert_array_equal(x["applied_nm"],np.clip(x["command_nm"],-limits,limits))
            angle=lambda u,v:np.rad2deg(Rotation.from_matrix(np.swapaxes(u,-1,-2)@v).magnitude())
            err=angle(x["truth_rotation"],ref)
            load=d[np.minimum(np.arange(samples)//stride,count-1)]
            settling=recovery(np.arange(samples),err,slew,hz,base["settle_band_deg"],base["settle_dwell_s"])
            vals=dict(hold_rmse_deg=rm(err[slew:]),estimation_rmse_deg=rm(angle(x["truth_rotation"],x["estimate_rotation"])),
                bias_rmse_rad_s=rm(np.linalg.norm(x["estimate_bias"]-b,axis=1)),
                torque_rmse_nm=rm(np.linalg.norm(x["estimate_load_nm"]-load,axis=1)),
                torque_hold_rmse_nm=rm(np.linalg.norm(x["estimate_load_nm"][slew:]-load[slew:],axis=1)),
                applied_limit_violations=int(np.any(abs(x["applied_nm"])>limits,axis=1).sum()),
                filter_p95_ms=float(np.percentile(x["filter_predict_update_ms"],95)),
                solve_p95_ms=float(np.percentile([e["solve_ms"] for e in solver],95)),
                fallback_fraction=sum(bool(e["fallback"]) for e in solver)/count)
            np.testing.assert_allclose(list(vals.values()),[r[k] for k in vals],rtol=1e-10,atol=1e-12)
            assert (settling is not None and settling<=base["settle_deadline_s"])==r["meets_settling_gate"]
            assert len(solver)==count
        checked+=1
    # Independently reconstruct adoption gates from raw trial rows.
    gates=manifest["gates"]
    for c in manifest["conditions"]:
        group={(r["seed"],r["arm"]):r for r in rows if r["split"]=="heldout" and r["condition"]==c}
        aa,bb=([group[s,k] for s in manifest["heldout"]] for k in ("baseline","candidate"))
        complete=all(x["failure"] is None for x in aa+bb)
        mean=lambda group,k:float(np.mean([r[k] for r in group]))
        med=lambda group,k:float(np.median([r[k] for r in group]))
        sumfield=lambda group,k:sum(r[k] for r in group)
        tr=complete and mean(bb,"hold_rmse_deg")-mean(aa,"hold_rmse_deg")<=gates[
            "iid_hold_max_delta" if c=="iid" else "constant_hold_max_delta"]
        rob=complete and sumfield(aa,"meets_settling_gate")<=sumfield(bb,"meets_settling_gate") and (
            sumfield(bb,"applied_limit_violations")-sumfield(aa,"applied_limit_violations")<=gates["max_added_violations"]) and (
            mean(bb,"fallback_fraction")-mean(aa,"fallback_fraction")<=gates["max_fallback_fraction_delta"])
        tim=complete and med(bb,"filter_p95_ms")<=gates["filter_p95_ratio"]*med(aa,"filter_p95_ms") and (
            med(bb,"solve_p95_ms")<=gates["solver_p95_ratio"]*med(aa,"solve_p95_ms"))
        assert dict(complete=complete,tracking=tr,robust=rob,timing=tim)==result["gates"][c]
    assert all(all(v.values()) for v in result["gates"].values())==result["candidate_passes"]
    write(root/"audit.json",dict(verified=True,traces=checked,scheduled=len(rows),failures=len(rows)-checked))
    with (root/"regression.log").open("w",encoding="utf-8") as out:
        subprocess.run([sys.executable,"-m","pytest","-q","--basetemp=.tmp/step13-regression",
            "--junitxml="+str(root/"regression.xml")],stdout=out,stderr=subprocess.STDOUT,check=True)
    tests=ET.parse(root/"regression.xml").getroot().find("testsuite").attrib
    decision=("Passed the gates in the declared simulation cases; available as a separately evaluated candidate. "
              "The frozen demo was not silently changed." if result["candidate_passes"] else
              "Failed one or more gates. Retain the released EKF and nominal MPC defaults.")
    lines=["# Verified sensor-only disturbance EKF evaluation","",decision,"",
            f"Audited {checked}/{len(rows)} successful traces; pytest: {tests['tests']} passing tests.",
            f"Selected {pick['candidate']} on disjoint development seeds, load walk SD {pick['walk_nm_sqrt_s']} N m/sqrt(s).",
            f"Simulations took {plan['elapsed_s']/60:.1f} min. All arms used the original MPC deadline.","",
           "| Condition | Arm vs baseline | Hold RMSE (deg) | Paired change (95% descriptive bootstrap) | Settled | Torque violations | Fallback (%) | Filter p95 ms | Solver p95 ms |",
           "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    pair=lambda v:" / ".join(f"{x:.3g}" for x in v)
    for arm,cells in result["results"].items():
        for c,r in cells.items():
            if not r["ok"]:
                lines.append(f"| {c} | {arm} | — | — | 0/{r['pairs']} successful pairs | — | — | — | — |")
                continue
            ci=", ".join(f"{x:+.2f}" for x in r["bootstrap_95"])
            lines.append(f"| {c} | {arm} ({r['ok']}/{r['pairs']} pairs) | {pair(r['hold_rmse_deg'])} | "+
                         f"{r['delta_deg']:+.2f} [{ci}] | {pair(r['settled'])} | {pair(r['violations'])} | "+
                         f"{pair([100*x for x in r['fallback']])} | {pair(r['filter_p95'])} | {pair(r['solver_p95'])} |")
    lines+=["","Filter and solver p95 entries are medians of per-trial p95; bootstrap intervals are descriptive (eight paired seeds). Oracle uses privileged inputs and is not a release candidate.","",
            "| Condition | Arm | Torque RMSE (Nm) | Bias RMSE (rad/s) | Estimator attitude RMSE (deg) | Paired recovery count after outage |",
            "|---|---|---:|---:|---:|---:|"]
    for arm,cells in result["results"].items():
        for c,r in cells.items():
            if r["ok"]:
                lines.append(f"| {c} | {arm} | {pair(r['torque_rmse'])} | {pair(r['bias_rmse'])} | "+
                             f"{pair(r['attitude_rmse'])} | {pair(r.get('pointing_recovered_after_outage',[])) or 'n/a'} |")
    lines+=["","Failed gates by condition:"]+[f"- {c}: {', '.join(k for k,v in g.items() if not v) or 'none'}" for c,g in result["gates"].items()]
    lines+=["","See protocol.json, freeze.json, trials.json, summary.json, audit.json and regression.xml for the frozen protocol, raw metrics and verification.",
            "These results are specific to the simulated body and schedules. They do not establish recovery under arbitrary disturbance or bias paths."]
    (root/"report.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    roadmap=Path("docs/attitude_roadmap.md")
    marker="## Closeout of Steps 11-13"
    s=roadmap.read_text(encoding="utf-8")
    if marker not in s:
        # Retain the user's acceptance table as a record rather than replacing it.
        s=s.replace("The active plan starts with disturbance identifiability.","The disturbance-identifiability and sensor-only extension has also been evaluated.")
        s=s.replace("## Active working plan","## Steps 11-13: frozen working plan",1)
        s=s.replace("Start with **Step 11**.","The work started with **Step 11**.",1)
        s+=f"\n\n{marker}\n\n- [Observability and estimator note](attitude_disturbance_extension.md).\n"
        s+=f"- [Verified held-out results](../{root.as_posix()}/report.md). {decision}\n"
        temp=roadmap.with_suffix(".closeout.tmp")
        temp.write_text(s,encoding="utf-8")
        temp.replace(roadmap)
    write(root/"closeout.json",dict(verified=True,tests=int(tests["tests"]),candidate_passes=result["candidate_passes"],
                                   successful_traces=checked,scheduled=len(rows)))

if __name__=="__main__":
    main()
