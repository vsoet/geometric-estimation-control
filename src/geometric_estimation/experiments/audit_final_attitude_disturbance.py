"""Independently audit the frozen final 48-run comparison and close steps 14-16."""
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
    pick=manifest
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
    assert len(rows)==48 and len(manifest["seeds"])==8
    assert [list((r["seed"],r["condition"],r["arm"])) for r in rows]==manifest["arm_order"]
    for name,h in manifest["source_sha256"].items():
        archive=root/"frozen-source"/Path(name).relative_to("src/geometric_estimation")
        assert sha256(archive.read_bytes()).hexdigest()==h, name
    assert sha256(Path(manifest["profile_file"]).read_bytes()).hexdigest()==manifest["profile_sha256"]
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
                fallback_fraction=sum(bool(e["fallback"]) for e in solver)/count,
                iterative_fallbacks=sum(bool(e["fallback"]) and e["solver_status"]=="Maximum_Iterations_Exceeded" for e in solver),
                deadline_fallbacks=sum(e["fallback"]=="late_solution" for e in solver),
                iteration_limits=sum(e["solver_status"]=="Maximum_Iterations_Exceeded" for e in solver),
                late_decisions=sum(e["decision_ms"]>manifest["deadline_ms"] for e in solver))
            np.testing.assert_allclose(list(vals.values()),[r[k] for k in vals],rtol=1e-10,atol=1e-12)
            assert (settling is not None and settling<=base["settle_deadline_s"])==r["meets_settling_gate"]
            assert len(solver)==count
        checked+=1
    # Independently reconstruct adoption gates from raw trial rows.
    gates=manifest["gates"]
    for c in manifest["conditions"]:
        group={(r["seed"],r["arm"]):r for r in rows if r["condition"]==c}
        aa,bb=([group[s,k] for s in manifest["seeds"]] for k in ("baseline","candidate"))
        complete=all(x["failure"] is None for x in aa+bb)
        mean=lambda group,k:float(np.mean([r[k] for r in group]))
        med=lambda group,k:float(np.median([r[k] for r in group]))
        sumfield=lambda group,k:sum(r[k] for r in group)
        tr=None if c.endswith("outage") else complete and mean(bb,"hold_rmse_deg")-mean(aa,"hold_rmse_deg")<=gates[
            "iid_hold_max_delta" if c=="iid" else "constant_hold_max_delta"]
        assert dict(complete=complete,hold=tr,
            settling=complete and sumfield(bb,"meets_settling_gate")>=sumfield(aa,"meets_settling_gate"),
            torque=complete and sumfield(bb,"applied_limit_violations")==0,
            fallback=complete and mean(bb,"fallback_fraction")-mean(aa,"fallback_fraction")<=gates["max_fallback_delta"],
            filter_latency=complete and med(bb,"filter_p95_ms")<=gates["filter_p95_ratio"]*med(aa,"filter_p95_ms"),
            solver_latency=complete and med(bb,"solve_p95_ms")<=gates["solver_p95_ratio"]*med(aa,"solve_p95_ms"))==result["gates"][c]
    assert all(v is not False for g in result["gates"].values() for v in g.values())==result["passes"]
    write(root/"audit.json",dict(verified=True,traces=checked,scheduled=len(rows),failures=len(rows)-checked))
    with (root/"regression.log").open("w",encoding="utf-8") as out:
        subprocess.run([sys.executable,"-m","pytest","-q","--basetemp=.tmp/step16-regression",
            "--junitxml="+str(root/"regression.xml")],stdout=out,stderr=subprocess.STDOUT,check=True)
    tests=ET.parse(root/"regression.xml").getroot().find("testsuite").attrib
    decision=("Passed the declared simulation gates. "
              "Promotion requires applying and verifying the release configuration." if result["passes"] else
              "Failed one or more gates. Retain the released EKF and nominal MPC defaults.")
    lines=["# GSE final verified evaluation and closeout","",decision,"",
            f"Audited {checked}/{len(rows)} successful traces; pytest: {tests['tests']} passing tests.",
            f"Frozen candidate {pick['candidate']}, load walk SD {pick['walk_nm_sqrt_s']} N m/sqrt(s).",
            f"Simulations took {plan['elapsed_s']/60:.1f} min. All arms used the original MPC deadline.","",
           "| Condition | Arm vs baseline | Hold RMSE (deg) | Paired change (95% descriptive bootstrap) | Settled | Torque violations | Fallback (%) | Filter p95 ms | Solver p95 ms |",
           "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    pair=lambda v:" / ".join(f"{x:.3g}" for x in v)
    for arm,cells in {"candidate":result["results"]}.items():
        for c,r in cells.items():
            if not r["ok"]:
                lines.append(f"| {c} | {arm} | - | - | 0/{r['pairs']} successful pairs | - | - | - | - |")
                continue
            ci=", ".join(f"{x:+.2f}" for x in r["bootstrap_95"])
            lines.append(f"| {c} | {arm} ({r['ok']}/{r['pairs']} pairs) | {pair(r['hold_rmse_deg'])} | "+
                         f"{r['delta_deg']:+.2f} [{ci}] | {pair(r['settled'])} | {pair(r['violations'])} | "+
                         f"{pair([100*x for x in r['fallback']])} | {pair(r['filter_p95'])} | {pair(r['solver_p95'])} |")
    lines+=["","Filter and solver p95 entries are medians of per-trial p95; bootstrap intervals are descriptive (eight paired seeds). The outage hold error is descriptive, not a release gate.","",
            "| Condition | Arm | Torque RMSE (Nm) | Bias RMSE (rad/s) | Estimator attitude RMSE (deg) | Paired recovery count after outage |",
            "|---|---|---:|---:|---:|---:|"]
    for arm,cells in {"candidate":result["results"]}.items():
        for c,r in cells.items():
            if r["ok"]:
                lines.append(f"| {c} | {arm} | {pair(r['torque_rmse'])} | {pair(r['bias_rmse'])} | "+
                             f"{pair(r['attitude_rmse'])} | {pair(r.get('pointing_recovered_after_outage',[])) or 'n/a'} |")
    lines+=["","Failed gates by condition:"]+[f"- {c}: {', '.join(k for k,v in g.items() if v is False) or 'none'}" for c,g in result["gates"].items()]
    lines+=["","See protocol.json, frozen-source, trials.json, summary.json, audit.json and regression.xml for the frozen protocol, raw metrics and verification.",
            "These results are specific to the simulated body and schedules. They do not establish recovery under arbitrary disturbance or bias paths."]
    lines+=["","## Fallback classification and settling losses","",
        "| Scenario | Iteration-limit fallbacks | Wall-clock fallbacks | Deadline events including overlap | Paired settling losses |",
        "|---|---:|---:|---:|---|"]
    for c,r in result["results"].items():
        lines.append(f"| {c} | {pair(r['iterative_fallbacks'])} | {pair(r['deadline_fallbacks'])} | "+
                     f"{pair(r['late_decisions'])} | {', '.join(map(str,r['paired_settling_losses'])) or 'none'} |")
    lines+=["","Full gate matrix (not applicable is shown as null):","",
            "```json",__import__("json").dumps(result["gates"],indent=2),"```"]
    (root/"report.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
    if not result["passes"]:
        roadmap=Path("docs/attitude_roadmap.md")
        text=roadmap.read_text(encoding="utf-8")
        title="## Final closeout of Steps 14-16"
        if title not in text:
            active="## Active working plan"
            start=text.find(active)
            if start>=0:
                tail=text[start:]
                if all(f"### Step {i}." in tail for i in (14,15,16)) and not "\n### Step 17." in tail:
                    text=text[:start]+tail.replace(active,"## Frozen final working plan",1)
            text+=("\n\n"+title+"\n\nSimulation research is closed at the frozen evaluation. "+
                  "No further tuning cycle is included. "+decision+"\n\n"+
                  "- [Profile and reproduction](attitude_disturbance_final.md).\n"+
                  f"- [Final gate-by-gate report](../{root.as_posix()}/report.md).\n")
            roadmap.write_text(text,encoding="utf-8")
        for filename in ("README.md","reports/project_report.md"):
            f=Path(filename)
            doc=f.read_text(encoding="utf-8")
            label="## Final disturbance-estimation decision"
            if label not in doc:
                link=("../" if f.parent.name=="reports" else "")+root.as_posix()+"/report.md"
                doc+=(f"\n\n{label}\n\nThe simulation workstream is complete. {decision} "+
                     f"[Verified closeout and failed gates]({link}).\n")
                f.write_text(doc,encoding="utf-8")
    write(root/"closeout.json",dict(verified=True,tests=int(tests["tests"]),candidate_passes=result["passes"],
                                   successful_traces=checked,scheduled=len(rows),
                                   closure="promotion_pending" if result["passes"] else "closed_defaults_unchanged"))

if __name__=="__main__":
    main()
