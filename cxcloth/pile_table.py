"""Cross-check exported pickup numbers against full journals' independent CPU readbacks."""
import argparse
import csv
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
FOLDER = HERE/"results"
DESIGNS = {
    "nodes":("nodes",1.,0.), "stagger":("stagger12",1.,0.),
    "aim":("stagger12",5.5,0.), "deep":("stagger12",1.,.25), "both":("stagger12",5.5,.25),
    "coarse":("legacy",5.5,.25), "aligned":("aligned12",5.5,.25), "dense":("stagger24",5.5,.25)
}


def validate(condition, label):
    if not condition:
        raise ValueError(label)


def digest(data):
    return sha256(data).hexdigest()


def design(cell):
    """Reconstruct the registered radial aim offset without importing the simulator."""
    which = cell[:-1]
    if (which not in DESIGNS or cell[-1] not in "28" or
            (cell[-1]=="8" and which in ("coarse","aligned","dense"))):
        raise ValueError("Unknown pickup configuration")
    rule,aim,depth = DESIGNS[which]
    if which in ("aim","both"):
        aim = int(cell[-1])+3.5
    return rule,aim,depth


def check(cell, batch, grip_bytes, full_bytes, audit, jobs):
    """No dependence on a mutable local journal, video, CUDA or household data."""
    grip,full = json.loads(grip_bytes),json.loads(full_bytes)
    rule,aim,depth = design(cell)
    z,p,m = full["cell"],full["progress"],full["metrics"]
    validate(batch==audit["batch"]==full["source"]["batch"] and z["cell"]==cell==audit["cell"]
             and z["inputs"]==dict(end=int(cell[-1]),rule=rule,aim_mm=aim,deeper_mm=depth)
             and grip["source"]==full["source"] and grip["cell"]==z and not z["reference_faults"],
             "different cell or implementation")
    validate(grip["phase"]=="grip" and grip["clock"]==580920 and grip["grip"]==full["grip"]
             and full["phase"]==audit["stage"]=="full" and full["clock"]==2052060
             and p["blocks"]==audit["blocks"]==172 and audit["exchanges"]==34201
             and audit["hold_samples"]==70 and audit["hold_mesh_checks"]==7
             and audit["carry"]["exchanges"]==6120 and audit["hold"]["exchanges"]==1400
             and p["margin_mm"]==audit["margin_mm"]>0., "coverage or prefix discrepancy")
    validate(digest(full_bytes)==audit["full_sha256"] and digest(grip_bytes)==audit["grip_sha256"]
             and audit["chain_sha256"]==p["chain_sha256"]
             and audit["reader_sha256"]==digest((HERE/"carry.py").read_bytes()), "changed evidence")
    validate(full["events"]==audit["events"] and full["outcome"]==audit["outcome"]
             and ((not full["events"])==(full["outcome"]=="pass"))
             and full["archive_control_ok"] and (rule!="nodes" or audit["archive_exact"]),
             "outcome or control disagreement")
    count = 9682
    for row in jobs:
        validate(count==int(row["restored_exchanges"]) and float(row["gpu_peak_C"])<85.
                 and float(row["min_free_MiB"])>=1332., "restart or GPU discrepancy")
        count += int(row["new_saved_exchanges"])
    validate(count==34201 and jobs[-1]["run"]==full["run"] and int(jobs[-1]["worker_exit"])==0,
             "unfinished continuation")
    return dict(batch=batch,cell=cell,rule=rule,aim_mm=aim,extra_mm=depth,sites=z["sites"],
                dropouts=full["grip"]["preimpact"]["dropouts"][0],
                acquisition_samples_24=round(24*m["bite"]),carry_paired_6120=audit["carry"]["paired"],
                hold_paired_1400=audit["hold"]["paired"],outcome=audit["outcome"],
                failures=" ".join(audit["events"]),contact=" ".join(m["interference"] or []),
                **{k:m[k] for k in ("hold_mm","raised","slip_mm","peak_contact_N","lower_lift_mm",
                                    "lower_drag_mm","retreat_mm","settle_m_s","peak_strain")},
                maximum_lower_N=audit["all_lower_peak_N"],margin_mm=audit["margin_mm"],
                continuations=len(jobs),wall_s=round(sum(float(r["elapsed_s"]) for r in jobs),3),
                rest_s=round(sum(float(r["rest_s"]) for r in jobs),3),
                cpu_peak_C=max(float(r["cpu_peak_C"]) for r in jobs),
                gpu_peak_C=max(float(r["gpu_peak_C"]) for r in jobs),
                gpu_activity_pct=max(float(r["activity_peak_pct"]) for r in jobs),
                peak_worker_MiB=max(float(r["worker_peak_MiB"]) for r in jobs),
                min_free_MiB=min(float(r["min_free_MiB"]) for r in jobs),
                full_sha256=audit["full_sha256"])


def read(cell):
    design(cell)
    batch = "cxcloth14" if cell[:-1] in ("coarse","aligned","dense") else "cxcloth09"
    def path(suffix):
        return FOLDER/f"{batch}_{cell}_{suffix}"
    raw = path("full.json").read_bytes()
    audit = json.loads(path("audit.json" if cell=="both2" else "full_audit.json").read_bytes())
    with path("full_jobs.csv").open(newline="") as f:
        row = check(cell,batch,path("grip.json").read_bytes(),raw,audit,list(csv.DictReader(f)))
    return row,json.loads(raw)["cell"]


def table(cells):
    if len(set(cells))!=len(cells) or not cells:
        raise ValueError("Repeated or missing cell")
    data,records = zip(*(read(cell) for cell in cells))
    for key in ("mesh_sha256","assets_sha256","room_sha256","shard_sha256"):
        validate(len({z[key] for z in records})==1,"unmatched "+key)
    for a in records:
        for b in records:
            x,y = a["inputs"],b["inputs"]
            rule_shared = x["rule"]==y["rule"] or {x["rule"],y["rule"]}=={"nodes","legacy"}
            path_shared = all(x[k]==y[k] for k in ("aim_mm","deeper_mm"))
            validate(rule_shared==(a["sites_sha256"]==b["sites_sha256"]), "changed pressure sites")
            validate(path_shared==(a["xyzt_sha256"]==b["xyzt_sha256"]), "changed path")
    result = StringIO()
    writer = csv.DictWriter(result,fieldnames=list(data[0]),lineterminator="\n")
    writer.writeheader()
    writer.writerows(data)
    return result.getvalue()


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("cells",nargs="+",choices=[tag+r for tag in DESIGNS for r in ("2","8")
                                              if r=="2" or tag not in ("coarse","aligned","dense")])
    print(table(p.parse_args().cells),end="")
