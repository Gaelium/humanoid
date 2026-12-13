"""Audit published records and links without requiring local media."""
import argparse
import csv
import json
import re
from pathlib import Path
import subprocess
from collections import Counter
import xml.etree.ElementTree as ET

from robot.ledger import ROOT, hash_file, records, replay_command
from robot.run import expand,check_initial,replace_interrupted


def verify(media=False, tracked=False):
    staged = set(subprocess.check_output(["git","ls-files","-z"],text=True).split("\0")) if tracked else None
    def included(path):
        return (not tracked) or str(path.relative_to(ROOT)) in staged
    root = ROOT/"evidence"
    fit=ROOT/"hardware/cad/fit.json"
    if fit.exists() and included(fit):
        from hardware.cad.audit import check as check_cold_fit
        for name in check_cold_fit()["sha256"]:
            assert included(ROOT/name)
    surface=ROOT/"hardware/cad/surface.json"
    if surface.exists() and included(surface):
        from hardware.cad import surface_check
        for name in surface_check.check(local=media)["sha256"]:
            assert included(ROOT/name)
        assert surface_check.source()==(ROOT/"robot/surface_data.py").read_text()
        if media:
            from scripts.surface_kit import verify as verify_surface
            verify_surface()
    end=ROOT/"hardware/cad/pad64.json"
    if end.exists() and included(end):
        from hardware.cad.pad_check import check as check_end
        from hardware.cad.pad_source import source as end_source
        for name in check_end(local=media)["sha256"]:
            assert included(ROOT/name)
        assert (ROOT/"robot/pad_data.py").read_text()==end_source()
        from scripts.end_report import report as measured_ends
        assert included(root/"end64.md") and (root/"end64.md").read_text()==measured_ends()
        if media:
            from scripts.end_kit import verify as verify_end
            verify_end()
    early=ROOT/"hardware/cad/early.json"
    if early.exists() and included(early):
        from hardware.cad.early_audit import check as check_early
        from scripts.early_fit_report import report as measured_early
        for name in check_early(local=media)["sha256"]:
            assert included(ROOT/name)
        assert included(root/"early_fit.md") and (root/"early_fit.md").read_text()==measured_early()
        if media:
            from scripts.early_kit import verify as verify_early
            verify_early()
    boards=ROOT/"hardware/cad/boards.json"
    if boards.exists() and included(boards):
        from hardware.cad.optical_audit import check as check_boards
        for name in check_boards(local=media)["sha256"]:
            assert included(ROOT/name)
        from scripts.optical_cost import tables as readout_prices
        assert included(ROOT/"hardware/readout.md") and readout_prices() in (ROOT/"hardware/readout.md").read_text()
    shield=ROOT/"hardware/cad/relief.json"
    if shield.exists() and included(shield):
        from hardware.cad import relief_check
        for name in relief_check.check(local=media)["sha256"]:
            assert included(ROOT/name)
        assert (ROOT/"robot/relief_data.py").read_text()==relief_check.source()
    backed=ROOT/"hardware/cad/backed.json"
    if backed.exists() and included(backed):
        from hardware.cad import backed_check
        for name in backed_check.check(local=media)["sha256"]:
            assert included(ROOT/name)
        assert (ROOT/"robot/backed_data.py").read_text()==backed_check.source()
        if media:
            from scripts.backed_kit import verify as verify_tab
            verify_tab()
    seated=ROOT/"hardware/cad/seated.json"
    if seated.exists() and included(seated):
        from hardware.cad import seated_check
        for name in seated_check.check(local=media)["code"]:
            assert included(ROOT/name)
        if media:
            from scripts.seat_kit import verify as verify_seat
            verify_seat()
    strip=ROOT/"hardware/cad/strip.json"
    if strip.exists() and included(strip):
        from hardware.cad.strip_audit import check as check_strip
        for name in check_strip(local=media)["inputs"]:
            assert included(ROOT/name)
        if media:
            from scripts.strip_kit import verify as verify_kit
            verify_kit()
    all_rows = {}
    total = 0
    paused_path=root/"paused.json"
    paused=json.loads(paused_path.read_text()) if included(paused_path) and paused_path.exists() else {}
    open_batches=set()
    retired={}
    for p in (root/"configs").glob("*.json"):
        if included(p):
            settings=json.loads(p.read_text())["settings"]
            if "replaces" in settings:
                old=settings["replaces"]
                assert old not in retired and included(root/"configs"/(old+".json"))
                parents=replace_interrupted(root,json.loads((ROOT/"scenes"/p.name).read_text()))
                retired[old]=settings.get("retain",[])
                first={}
                for r in records(root,p.stem):
                    first.setdefault(r["case"],r["parent"])
                assert all(first[i]==ident for i,ident in parents.items())
    for path in sorted((root/"configs").glob("*.json")):
        if not included(path):
            print("Unpublished configuration outside tracked audit",path.name)
            continue
        obj = json.loads(path.read_text())
        # Schema 1 sorted JSON keys. The tracked scene preserves grid nesting order.
        assert included(ROOT/"scenes"/path.name)
        inputs = json.loads((ROOT/"scenes"/path.name).read_text())
        assert inputs == obj["settings"], path
        if obj["schema"] >= 2:
            assert obj["grid_order"] == list(inputs.get("grid", {})), path
        cases = expand(inputs)
        sha = hash_file(path)
        rows = list(records(root, obj["batch"]))
        finished = Counter()
        for r in rows:
            assert r["id"] not in all_rows, r["id"]
            all_rows[r["id"]] = r
            assert r["config_sha256"] == sha
            assert r["code_sha256"] == obj["code_sha256"]
            assert r["revision"] == obj["revision"]
            check_initial(r,cases[r["case"]],obj["schema"])
            assert r["seed"]==cases[r["case"]]["seed"]
            assert r["replay"] == replay_command(r["id"], inputs.get("runtime")=="accelerated")
            assert r["outcome"] in {"fail","pass","aborted","interrupted","excluded"}
            if r["outcome"] != "interrupted":
                finished[r["case"]] += 1
            if r["outcome"] in {"pass","fail"}:
                assert len(r["assets_sha256"]) == 64
                assert r["metrics"]
                assert (r["outcome"]=="pass") == (len(r["events"])==0), r["id"]
        if path.stem in retired:
            assert finished==Counter(retired[path.stem])
        elif path.stem in paused:
            from scripts.paused import require
            require(paused[path.stem],sha,inputs,rows)
            open_batches.add(path.stem)
            print("Explicitly unscored requests",path.stem,len(paused[path.stem]["remaining"]))
        else:
            assert finished+Counter(obj["settings"].get("retain",[]))==Counter(range(len(cases))), path
            if "retain" in obj["settings"]:
                assert obj["settings"]["replaces"] in retired
        total += len(rows)
        print(path.stem, len(rows), dict(Counter(r["outcome"] for r in rows)))
    assert open_batches==set(paused), "Pause record missing a configuration or pointing to a retired batch"
    logged_ids = []
    for shard in sorted((root/"runs").glob("*.jsonl")):
        if included(shard):
            logged_ids.extend(json.loads(line)["id"] for line in shard.read_text().splitlines())
    assert len(logged_ids)==len(all_rows) and set(logged_ids)==set(all_rows)
    revisions={r["revision"] for r in all_rows.values()}
    revisions.update(r["graphics"]["revision"] for r in all_rows.values() if "graphics" in r)
    # A local loose commit could pass cat-file yet disappear in a fresh full-history checkout.
    reachable=set(subprocess.check_output(["git","rev-list","HEAD"],text=True).splitlines())
    assert revisions<=reachable,sorted(revisions-reachable)
    if (root/"floor.csv").exists():
        with (root/"floor.csv").open() as f:
            cells = list(csv.DictReader(f))
        assert {r["id"] for r in cells} == {k for k,r in all_rows.items() if r["batch"] in ("vacuum","linked")}
        assert len(cells) == 84
        for cell in cells:
            r = all_rows[cell["id"]]
            assert cell["outcome"] == r["outcome"]
            assert float(cell["slip_mm"]) == r["metrics"]["slip_mm"]
    for fig in (root/"figures").glob("*.svg"):
        ET.parse(fig)
    if (root/"clips.json").exists():
        manifests = json.loads((root/"clips.json").read_text())
        for item in manifests["clips"]:
            r = all_rows[item["id"]]
            assert item["outcome"] == r["outcome"]
            if "matched" in item:
                paired = all_rows[item["matched"]]
                from scripts.audit_precision import original_metrics
                assert original_metrics(r,paired)
                assert paired["outcome"]==r["outcome"] and paired["events"]==r["events"]
            if media:
                assert hash_file(ROOT/item["trace"]) == item["trace_sha256"]
        if media:
            for item in [*manifests["clips"],manifests["reel"]]:
                assert hash_file(ROOT/item["file"]) == item["sha256"]
    if (root/"slotfilm.json").exists() and included(root/"slotfilm.json"):
        import numpy as np
        selected=json.loads((root/"slotfilm.json").read_text())
        assert len(selected)==4
        for item in selected:
            a,b=(all_rows[item[k]] for k in ("id","repeat_of"))
            assert item["outcome"]==a["outcome"]
            assert item["renderer"]==a["performance"]["renderer"]
            assert a["initial"]["repeat_of"]==b["id"]
            assert a["assets_sha256"]==b["assets_sha256"]
            assert item["exact"]==(a["metrics"]==b["metrics"])
            assert item["same_flags"]==(a["events"]==b["events"])
            change=max(np.abs(np.subtract(a["metrics"][k],b["metrics"][k])).max()
                       for k in ("leading_mm","edge_mm","support_mm"))
            assert change==item["max_delta_mm"]
            assert item["strain_delta_pp"]==100*abs(a["metrics"]["strain"]-b["metrics"]["strain"])
            assert item["within"]==(item["same_flags"] and change<=.1 and item["strain_delta_pp"]<=.1)
            if media:
                assert hash_file(ROOT/item["file"])==item["sha256"]
                assert hash_file(ROOT/item["trace"])==item["trace_sha256"]
    if (root/"kitchen-views.json").exists() and included(root/"kitchen-views.json"):
        from scripts.kitchen_views import changes
        from robot.run import exact_case
        views=json.loads((root/"kitchen-views.json").read_text())
        veto=views["veto"]
        stopped=all_rows[veto["id"]]
        assert stopped["event_s"]["unregistered"]==0. and veto["replay"]
        assert stopped["metrics"]["start_faults"]==veto["faults"]==["additional obstacle"]*2
        if media:
            assert hash_file(ROOT/veto["file"])==veto["sha256"]
        assert len(views["basin"])==2
        for i,item in enumerate(views["basin"]):
            a,b,c,d=[all_rows[item[k]] for k in ("id","source","corrected_film","corrected_control")]
            assert item["outcome"]==a["outcome"] and not item["replay"]
            assert exact_case(a)==dict(exact_case(b),source_id=b["id"])
            assert exact_case(c)==exact_case(d)==dict(exact_case(b),initial_source=b["id"])
            assert a["events"]==b["events"]==c["events"]==d["events"]
            assert c["metrics"]==d["metrics"]
            assert item["changed"]==changes(a["metrics"],b["metrics"])==(["end.frame_sha256"] if i else [])
            assert all(row["assets_sha256"]==a["assets_sha256"] for row in (b,c,d))
            if media:
                assert hash_file(ROOT/item["file"])==item["sha256"]
                assert hash_file(ROOT/item["trace"])==item["trace_sha256"]
    path=root/"packfilm.json"
    if path.exists() and included(path):
        from scripts.package_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media)
    path=root/"wristfilm.json"
    if path.exists() and included(path):
        from scripts.wrist_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media)
    path=root/"loadedfilm.json"
    if path.exists() and included(path):
        from scripts.loaded_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media)
    path=root/"targetfilm.json"
    if path.exists() and included(path):
        from scripts.loaded_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media,batch="targetfilm")
    path=root/"driftfilm.json"
    if path.exists() and included(path):
        from scripts.loaded_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media,batch="driftfilm")
    path=root/"facefilm.json"
    if path.exists() and included(path):
        from scripts.face_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media)
    path=root/"tapfilm.json"
    if path.exists() and included(path):
        from scripts.valve_views import validate
        validate(json.loads(path.read_text()),all_rows,media=media)
    for name,count in [("pinchfilm",4),("edgefilm",6),("rackfilm",5),("barefilm",5),("placefilm",3),
                       ("spreadfilm",4),("stackfilm",5)]:
        path=root/(name+".json")
        if not (path.exists() and included(path)):
            continue
        from robot.run import exact_case
        from scripts.inspect_grips import difference
        views=json.loads(path.read_text())
        assert len(views)==count
        for i,item in enumerate(views):
            a,b=(all_rows[item[k]] for k in ("id","repeat_of"))
            assert a["batch"]==name and a["case"]==i
            assert a["assets_sha256"]==b["assets_sha256"]
            assert exact_case(a)==dict(exact_case(b),repeat_of=b["id"])
            assert item["outcome"]==a["outcome"] and not item["replay"]
            assert item["renderer"]==a["performance"]["renderer"]
            assert item["fps"]==20 and item["slow"]==1
            if name in ("barefilm","placefilm","spreadfilm","stackfilm"):
                from scripts.fold_views import compare
                assert 0<=item["frames"]/20-a["metrics"]["duration_s"]<.0500001
                assert all(item[k]==v for k,v in compare(a,b).items())
            else:
                assert item["frames"]==112
                assert all(item[k]==v for k,v in difference(a,b).items())
            if media:
                for k,tag in [("trace","trace_sha256"),("file","sha256")]:
                    assert hash_file(ROOT/item[k])==item[tag]
    for name,batches in [("kitchen","padeval padcheck loadcheck unloadcheck washcheck washview"),
                         ("grip","pinchgrid pinchedge pinchfilm catchgrid catchcpu catchtight catchrepeat singulate"),
                         ("layer","layerretry layergrid layerdrag"),
                         ("placement","bareplace barerate barestep placefilm"),
                         ("spread","wrinkle wrinklecpu benddrop spreadgrip spreadstep spreadfilm"),
                         ("contact","washrelease contactcheck poseclassic posenewer contactstep contactlib brushcheck railclassic raillib contactnew"),
                         ("wash","endclassic endlib libstep"),
                         ("loaded","loadedhand"),
                         ("repeat","sumrepeat"),
                         ("shaft","rackcpu rackcuda"),
                         ("stem","stempilot"),
                         ("wet","wetclassic wetlib wetray wetsingle wetlocal wetfine"),
                         ("bite","rackpick rackdelay"),
                         ("unified","unifiedstick unifiedlevel unifiedbevel unifiedpad unifiedload unifiedunload unifiedsink"),
                         ("series","seriesprobe seriesrate seriesstep seriesarm seriesopen openstep seriesface"),
                         ("rack","packten packfourteen jawfree jawcurrent jawtime jawplan jawtouch jawrefine jawclock jawslow jawwork rimrate rimlight rimstep rimbound"),
                         ("pendulum","motordrop motorfit motortrack"),
                         ("package","packfirst packraise packremote tipreach packfull jawcheck"),
                         ("float","endload springarm springstep springfault shortarm steparm"),
                         ("bridge","commonhand oldpalm downpalm highpalm clearfirst platefirst clearpalm"),
                         ("centering","touchwait stillcycle stillfault stillseat guideloss floatseat floatcycle floatfault"),
                         ("basin","washmass rimretry rimgate"),
                         ("patch","nosedrive meshdrive pairdrive nosewidth"),
                         ("free","barehalf barecpu barefeed barefilm")]:
        path=root/(name+".csv")
        if path.exists() and included(path):
            with path.open() as f:
                rows=list(csv.DictReader(f))
            ids={r["id"] for r in rows}
            assert len(rows)==len(ids)
            assert ids=={k for k,r in all_rows.items() if r["batch"] in batches.split() and r["outcome"] in {"pass","fail"}}
            for cell in rows:
                r=all_rows[cell["id"]]
                for key,value in cell.items():
                    if key in r["metrics"] and isinstance(r["metrics"][key],(float,int)) and not isinstance(r["metrics"][key],bool):
                        assert float(value)==float(r["metrics"][key]),(r["id"],key)
    def completed(names):
        return {k:sorted((r for r in all_rows.values() if r["batch"]==k and r["outcome"] in ("pass","fail")),
                         key=lambda r:r["case"]) for k in names.split()}
    def check_table(name,expected):
        path=root/(name+".csv")
        assert included(path)
        with path.open() as f:
            assert list(csv.DictReader(f))==[{k:str(v) if v is not None else "" for k,v in r.items()}
                                            for r in expected],name
    if (root/"unseen.csv").exists() and included(root/"unseen.csv"):
        from scripts import compare_homes,held_report,home_film
        panels=completed(held_report.INPUTS+" unseenfilm")
        tables=held_report.results(panels)
        for name,rows in tables.items():
            check_table(name,rows)
        assert included(root/"unseenfilm.json") and included(root/"unseen.md")
        home_film.inspect("unseenfilm",panels,media)
        assert (root/"unseen.md").read_text()==held_report.report(panels,tables)
        portable=compare_homes.index(compare_homes.rows(root),baseline=True)
        compare_homes.audit(portable,root/"unseen.csv")
    if (root/"coupled.csv").exists() and included(root/"coupled.csv"):
        from scripts import coupled_report,coupled_views
        names=coupled_report.INPUTS+" "+coupled_report.EXTRA+" pileview"
        panels=completed(names)
        rows,pairs=coupled_report.results(panels)
        check_table("coupled",rows)
        check_table("coupled_pairs",pairs)
        assert included(root/"contactfilm.json") and included(root/"coupled.md")
        clips=coupled_views.inspect(media=media,stack=True)
        assert (root/"coupled.md").read_text()==coupled_report.report(panels,rows,pairs,clips)
    if (root/"readback.csv").exists() and included(root/"readback.csv"):
        from scripts import readback_report
        panels=completed(readback_report.INPUTS)
        rows=readback_report.results(panels)
        flags=readback_report.counts(rows)
        check_table("readback",rows)
        check_table("readback_alerts",flags)
        assert (root/"readback.md").read_text()==readback_report.report(panels,rows,flags)
    if (root/"earlier.csv").exists() and included(root/"earlier.csv"):
        from scripts import earlier_report
        legacy=completed(earlier_report.INPUTS)
        rows=earlier_report.results(legacy)
        check_table("earlier",rows)
        check_table("end_clocks",earlier_report.frequency(legacy))
        assert (root/"earlier.md").read_text()==earlier_report.report(legacy,rows)
    if (root/"park_watch.csv").exists() and included(root/"park_watch.csv"):
        from scripts import park_watch_report,home_film
        panels=completed(park_watch_report.INPUTS+" parkview")
        rows=park_watch_report.results(panels)
        check_table("park_watch",rows)
        assert included(root/"parkview.json")
        clips=home_film.inspect("parkview",panels,media)
        assert (root/"park_watch.md").read_text()==park_watch_report.report(panels,rows,clips)
    if (root/"recovery.csv").exists() and included(root/"recovery.csv"):
        from scripts import home_film,recovery_report,retry_cut
        panels=completed(recovery_report.INPUTS+" retryfilm")
        rows,grasps=recovery_report.results(panels)
        check_table("recovery",rows)
        check_table("recovery_openings",grasps)
        assert included(root/"retryfilm.json") and included(root/"retry_cut.json")
        clips=home_film.inspect("retryfilm",panels,media)
        assert (root/"recovery.md").read_text()==recovery_report.report(panels,rows,grasps,clips)
        retry_cut.verify(json.loads((root/"retry_cut.json").read_text()),media)
    if (root/"sides.csv").exists() and included(root/"sides.csv"):
        from scripts import side_report,home_film
        panels=completed(side_report.INPUTS+" sidefilm")
        rows=side_report.results(panels)
        check_table("sides",rows)
        assert included(root/"sidefilm.json")
        clips=home_film.inspect("sidefilm",panels,media)
        assert (root/"sides.md").read_text()==side_report.report(panels,rows,clips)
    if (root/"sight.csv").exists() and included(root/"sight.csv"):
        from scripts import sight_report
        panels=completed(sight_report.INPUTS)
        tables=sight_report.results(panels)
        for name,rows in zip(sight_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"sight.md").read_text()==sight_report.report(panels,*tables)
        assert included(root/"sightfilm.json") and included(root/"sight_cut.json")
        from scripts import sight_cut
        sight_cut.verify(json.loads((root/"sight_cut.json").read_text()),media)
    if (root/"onboard.csv").exists() and included(root/"onboard.csv"):
        from scripts import view_report,view_cost
        panels=completed(view_report.INPUTS)
        rows=view_report.results(panels)
        check_table("onboard",rows)
        assert (root/"onboard.md").read_text()==view_report.report(panels,rows)
        assert view_cost.text() in (ROOT/"hardware"/"view.md").read_text()
    if (root/"wipe.csv").exists() and included(root/"wipe.csv"):
        from scripts import wipe_report
        panels=completed(wipe_report.INPUTS)
        rows=wipe_report.results(panels)
        check_table("wipe",rows)
        assert (root/"wipe.md").read_text()==wipe_report.report(panels,rows)
    if (root/"twin.csv").exists() and included(root/"twin.csv"):
        from scripts import twin_report,twin_cut
        panels=completed(twin_report.INPUTS)
        tables=twin_report.results(panels)
        for name,rows in zip(twin_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"twin.md").read_text()==twin_report.report(panels,*tables)
        assert included(root/"twinfilm.json") and included(root/"twin_cut.json")
        twin_cut.verify(json.loads((root/"twin_cut.json").read_text()),media)
    if (root/"micro.csv").exists() and included(root/"micro.csv"):
        from scripts import micro_report
        panels=completed(micro_report.INPUTS)
        rows=micro_report.results(panels)
        check_table("micro",rows)
        assert (root/"micro.md").read_text()==micro_report.report(panels,rows)
    if (root/"entry.csv").exists() and included(root/"entry.csv"):
        from scripts import entry_report
        panels=completed(entry_report.INPUTS)
        rows=entry_report.results(panels)
        check_table("entry",rows)
        assert (root/"entry.md").read_text()==entry_report.report(panels,rows)
        assert included(root/"endfilm.json")
    if (root/"routes.csv").exists() and included(root/"routes.csv"):
        from scripts import route_report
        panels=completed(route_report.INPUTS)
        rows=route_report.results(panels)
        check_table("routes",rows)
        assert (root/"routes.md").read_text()==route_report.report(panels,rows)
        assert included(root/"routefilm.json")
    if (root/"deployment.csv").exists() and included(root/"deployment.csv"):
        from scripts import deploy_report
        panels=completed(deploy_report.INPUTS)
        tables=deploy_report.results(panels)
        for name,rows in zip(deploy_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"deployment.md").read_text()==deploy_report.report(panels,tables)
    if (root/"homescope.csv").exists() and included(root/"homescope.csv"):
        from scripts import home_scope_report
        inputs=completed("homescope")["homescope"]
        table=home_scope_report.results(inputs)
        check_table("homescope",table)
        assert (root/"homescope.md").read_text()==home_scope_report.report(table,inputs)
    if (root/"home_cut.json").exists() and included(root/"home_cut.json"):
        from scripts import home_cut
        assert included(root/"homefilm.json") and included(root/"trayfilm.json")
        home_cut.verify(json.loads((root/"home_cut.json").read_text()),media)
    if (root/"home.csv").exists() and included(root/"home.csv"):
        from scripts import home_report,home_film
        panels=completed(home_report.INPUTS)
        tables=home_report.results(panels)
        for name,rows in zip(home_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"home.md").read_text()==home_report.report(panels,tables)
        for name,names in home_film.INPUTS.items():
            if (root/(name+".json")).exists() and included(root/(name+".json")):
                home_film.inspect(name,completed(names+" "+name),media)
    if (root/"houseguard.csv").exists() and included(root/"houseguard.csv"):
        from scripts import house_report
        panels=completed(house_report.INPUTS)
        tables=house_report.results(panels)
        for name,rows in zip(house_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"houseguard.md").read_text()==house_report.report(panels,tables)
    if (root/"seated.csv").exists() and included(root/"seated.csv"):
        from scripts import seated_report
        tables=seated_report.results()
        for name,rows in zip(seated_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"seated.md").read_text()==seated_report.report(tables)
    for first in ("covercheck","outbound"):
        if (root/(first+".csv")).exists() and included(root/(first+".csv")):
            from scripts import cover_report,roll_report
            module=cover_report if first=="covercheck" else roll_report
            inputs=completed(module.INPUTS)
            tables=module.results(inputs)
            for name,rows in zip(module.TABLES,tables,strict=True):
                check_table(name,rows)
            assert (root/(first+".md")).read_text()==module.report(inputs,tables)
    if (root/"cutlift.csv").exists() and included(root/"cutlift.csv"):
        from scripts import cut_report
        inputs=completed(cut_report.INPUTS)
        tables=cut_report.results(inputs)
        for name,rows in zip(cut_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"cutlift.md").read_text()==cut_report.report(inputs,tables)
    if (root/"elastic.csv").exists() and included(root/"elastic.csv"):
        from scripts import elastic_report
        tables=elastic_report.results(local=media)
        for name,rows in zip(elastic_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"elastic.md").read_text()==elastic_report.report(tables)
    if (root/"seat_static.csv").exists() and included(root/"seat_static.csv"):
        from scripts import decay_report
        release=completed(decay_report.INPUTS)
        tables=decay_report.results(release,local=media)
        for name,rows in zip(decay_report.TABLES,tables,strict=True):
            check_table(name,rows)
        assert (root/"decay.md").read_text()==decay_report.report(release,tables)
    if (root/"wash.csv").exists() and included(root/"wash.csv"):
        from scripts.wash_report import collect,INPUTS
        observations,_,pairs=collect(completed(INPUTS))
        assert len(pairs)==86
        check_table("wash",observations)
        check_table("wash_pairs",pairs)
    if (root/"loaded.csv").exists() and included(root/"loaded.csv"):
        from scripts.loaded_report import observations,paired
        rows=observations(completed("loadedhand"))
        comparisons=list(paired(rows,None))
        assert len(comparisons)==400
        check_table("loaded",rows)
        check_table("loaded_pairs",comparisons)
    if (root/"repeat.csv").exists() and included(root/"repeat.csv"):
        from scripts.repeat_report import results,INPUTS
        rows,triples=results(completed(INPUTS))
        check_table("repeat",rows)
        check_table("repeat_sets",triples)
    if (root/"creep.csv").exists() and included(root/"creep.csv"):
        from scripts.creep_report import results,INPUTS
        check_table("creep",results(completed(INPUTS)))
    if (root/"middle.csv").exists() and included(root/"middle.csv"):
        from scripts import clock_report,trigger_report,middle_report
        data=completed(middle_report.INPUTS)
        check_table("middle",middle_report.results(data))
        middle_report.replay(data,media)
        for report,name in ((clock_report,"clock"),(trigger_report,"trigger")):
            data=completed(report.INPUTS)
            if name=="clock":
                rows,pairs=report.results(data)
                check_table("clock_pairs",pairs)
            else:
                rows=report.results(data)
            check_table(name,rows)
            assert (root/(name+".md")).read_text()==report.report(data)
    if (root/"flatrule.csv").exists() and included(root/"flatrule.csv"):
        from scripts import flat_report
        static_data=completed(flat_report.INPUTS)
        offsets,rules=flat_report.results(static_data)
        check_table("flatrule",offsets)
        check_table("flatrule_summary",rules)
        assert (root/"flatrule.md").read_text()==flat_report.report(static_data)
    if (root/"heelspan.csv").exists() and included(root/"heelspan.csv"):
        from scripts import heel_report
        pads=completed(heel_report.INPUTS)
        check_table("heelspan",heel_report.results(pads))
        assert (root/"heelspan.md").read_text()==heel_report.report(pads)
    if (root/"early.csv").exists() and included(root/"early.csv"):
        from scripts import early_report
        transfer=completed(early_report.INPUTS)
        motions,rims=early_report.results(transfer)
        check_table("early",motions)
        check_table("early_rim",rims)
        assert (root/"early.md").read_text()==early_report.report(transfer)
    if (root/"seats.csv").exists() and included(root/"seats.csv"):
        from scripts import seat_slack_report
        observed=completed(seat_slack_report.INPUTS)
        check_table("seats",seat_slack_report.results(observed))
        assert (root/"seats.md").read_text()==seat_slack_report.report(observed)
    if (root/"follower.csv").exists() and included(root/"follower.csv"):
        from scripts import follower_report
        fit_data=completed(follower_report.INPUTS)
        check_table("follower",follower_report.results(fit_data))
        assert (root/"follower.md").read_text()==follower_report.report(fit_data)
    if (root/"midcloth.csv").exists() and included(root/"midcloth.csv"):
        from scripts import midcloth_report
        cloth=completed(midcloth_report.INPUTS)
        for name,rows in zip(("midcloth","midcloth_pairs","midcloth_sites"),midcloth_report.results(cloth),strict=True):
            check_table(name,rows)
        assert (root/"midcloth.md").read_text()==midcloth_report.report(cloth)
    if (root/"residual.csv").exists() and included(root/"residual.csv"):
        from scripts import residual_report
        motion=completed(residual_report.INPUTS)
        for name,rows in zip(("residual","residualshift","residualchord"),residual_report.results(motion),strict=True):
            check_table(name,rows)
        assert (root/"residual.md").read_text()==residual_report.report(motion)
    if (root/"densepick.csv").exists() and included(root/"densepick.csv"):
        from scripts import dense_report
        picks=completed(dense_report.INPUTS)
        for name,rows in zip(("densepick","densepairs","densesites"),dense_report.results(picks),strict=True):
            check_table(name,rows)
        assert (root/"densepick.md").read_text()==dense_report.report(picks)
    if (root/"earlycloth.csv").exists() and included(root/"earlycloth.csv"):
        from scripts import early_pick
        observed=completed(early_pick.INPUTS)
        check_table("earlycuda",early_pick.shaft(observed))
        for name,rows in zip(("earlycloth","earlypairs","earlysites"),early_pick.results(observed),strict=True):
            check_table(name,rows)
        assert (root/"earlycloth.md").read_text()==early_pick.report(observed)
    if (root/"inertstop.csv").exists() and included(root/"inertstop.csv"):
        from scripts import shaft_energy
        stops=completed(shaft_energy.INPUTS)
        impacts,limits=shaft_energy.results(stops)
        check_table("inertstop",impacts)
        check_table("triplimit",limits)
        assert (root/"shaft_energy.md").read_text()==shaft_energy.report(stops)
    if (root/"twohands.csv").exists() and included(root/"twohands.csv"):
        from scripts import hands_report
        tasks=completed(hands_report.INPUTS)
        hands,crossings=hands_report.results(tasks)
        check_table("twohands",hands)
        check_table("twohands_faces",crossings)
        assert (root/"twohands.md").read_text()==hands_report.report(tasks)
    if (root/"footprint.csv").exists() and included(root/"footprint.csv"):
        from scripts import footprint_report
        observed=completed(footprint_report.INPUTS)
        check_table("footprint",footprint_report.fits(observed))
        check_table("footmotion",footprint_report.motions(observed))
        assert (root/"footprint.md").read_text()==footprint_report.report(observed)
    if (root/"marker_load.csv").exists() and included(root/"marker_load.csv"):
        from scripts import marker_load_report
        observed=completed(marker_load_report.INPUTS)
        check_table("marker_load",marker_load_report.results(observed))
        assert (root/"marker_load.md").read_text()==marker_load_report.report(observed)
    if (root/"filletload.csv").exists() and included(root/"filletload.csv"):
        from scripts import fillet_report
        rounded=completed(fillet_report.INPUTS)
        samples,certificates=fillet_report.results(rounded)
        check_table("filletload",samples)
        check_table("fillet_tips",certificates)
        assert (root/"filletload.md").read_text()==fillet_report.report(rounded)
    if (root/"spreadwait.csv").exists() and included(root/"spreadwait.csv"):
        from scripts import settle_report
        waits=completed(settle_report.INPUTS)
        w,faces=settle_report.results(waits)
        check_table("spreadwait",w)
        check_table("waitfaces",faces)
        assert (root/"spreadwait.md").read_text()==settle_report.report(waits)
    if (root/"pingap.csv").exists() and included(root/"pingap.csv"):
        from scripts import gap_report
        observed=completed(gap_report.INPUTS)
        for name,data in zip(("pingap","pininside"),gap_report.results(observed),strict=True):
            check_table(name,data)
        assert (root/"pingap.md").read_text()==gap_report.report(observed)
    if (root/"ratewindow.csv").exists() and included(root/"ratewindow.csv"):
        from scripts import rate_report
        observed=completed(rate_report.INPUTS)
        for name,data in zip(("ratewindow","ratecheck"),rate_report.results(observed),strict=True):
            check_table(name,data)
        assert (root/"ratewindow.md").read_text()==rate_report.report(observed)
    if (root/"loadprofile.csv").exists() and included(root/"loadprofile.csv"):
        from scripts import profile_report
        plated=completed(profile_report.INPUTS)
        profile_values=profile_report.results(plated)
        check_table("loadprofile",profile_values)
        assert (root/"loadprofile.md").read_text()==profile_report.report(plated)
    if (root/"threadloads.csv").exists() and included(root/"threadloads.csv"):
        from scripts import stitch_report
        cuts=completed(stitch_report.INPUTS)
        summaries=stitch_report.results(cuts)
        for name,rows in zip(stitch_report.TABLES,summaries,strict=True):
            check_table(name,rows)
        assert (root/"stitch.md").read_text()==stitch_report.report(cuts,summaries)
    if (root/"plateguard.csv").exists() and included(root/"plateguard.csv"):
        from scripts import clear_report
        observed=completed(clear_report.INPUTS)
        details=clear_report.results(observed,profile_values)
        for name,rows in zip(clear_report.TABLES,details,strict=True):
            check_table(name,rows)
        assert (root/"plateguard.md").read_text()==clear_report.report(observed,details)
    if boards.exists() and included(boards):
        from scripts import opposed_report
        for name,rows in zip(opposed_report.TABLES,opposed_report.results(),strict=True):
            check_table(name,rows)
    if (root/"widecloth.csv").exists() and included(root/"widecloth.csv"):
        from scripts import wide_report
        observed=completed(wide_report.INPUTS)
        for key,rows in zip(wide_report.TABLES,wide_report.results(observed),strict=True):
            check_table(key,rows)
        assert (root/"widecloth.md").read_text()==wide_report.report(observed)
    if (root/"reader_cards.json").exists() and included(root/"reader_cards.json"):
        from scripts import print_cards,print_report
        kit=json.loads(print_cards.DATA.read_text())
        print_cards.verify(kit,local=media)
        assert all(included(ROOT/name) for name in kit["source"])
        tables=print_report.track.results()
        print_report.verify(tables)
        for key,rows in zip(print_report.TABLES,tables,strict=True):
            check_table(key,rows)
        assert included(print_report.RASTER)
        view=json.loads(print_report.RASTER.read_text())
        assert view["pdf_sha256"]==kit["files"][0]["sha256"]
        assert view["pixels"]==1200**2 and 0<view["changed_class"]<=view["changed"]<=view["pixels"]
        assert 0<view["max_change"]<=255 and view["renderer"]=="pdftoppm version 22.02.0"
    if (root/"widepair.csv").exists() and included(root/"widepair.csv"):
        from scripts import paired_end
        observed=completed(paired_end.INPUTS)
        for key,rows in zip(paired_end.TABLES,paired_end.results(observed),strict=True):
            check_table(key,rows)
        assert included(root/"widepair.md") and (root/"widepair.md").read_text()==paired_end.report(observed)
    if (root/"stitchcuda.csv").exists() and included(root/"stitchcuda.csv"):
        from scripts import stitch_pair
        observed=completed(stitch_pair.INPUTS)
        check_table("stitchcuda",stitch_pair.compare(observed))
        assert included(root/"stitchcuda.md") and (root/"stitchcuda.md").read_text()==stitch_pair.report(observed)
    if (root/"waitfilm.json").exists() and included(root/"waitfilm.json"):
        from scripts import drum_report,drop_cut
        observed=completed(drum_report.INPUTS)
        cut=json.loads(drop_cut.END.read_text())
        drop_cut.check(cut,observed,media)
        check_table("drumload",drum_report.results(observed))
        assert included(root/"drumload.md") and (root/"drumload.md").read_text()==drum_report.report(observed,cut)
    if (root/"stackmotor.json").exists() and included(root/"stackmotor.json"):
        from scripts import stack_records
        shots=completed(stack_records.INPUTS)
        cut=json.loads((root/"stackmotor.json").read_text())
        if media:
            stack_records.check(cut,shots,True)
        assert included(root/"stackmotor.md") and (root/"stackmotor.md").read_text()==stack_records.report(shots,cut)
    if (root/"gatheredge.csv").exists() and included(root/"gatheredge.csv"):
        from scripts import gather_report
        edges=completed(gather_report.INPUTS)
        for name,rows in zip(gather_report.TABLES,gather_report.results(edges),strict=True):
            check_table(name,rows)
        assert included(root/"gatheredge.md") and (root/"gatheredge.md").read_text()==gather_report.report(edges)
    if (root/"midfold.csv").exists() and included(root/"midfold.csv"):
        from scripts import crease_report
        folded=completed(crease_report.INPUTS)
        for name,rows in zip(("midfold","midfaces","midhems"),crease_report.results(folded),strict=True):
            check_table(name,rows)
        assert (root/"midfold.md").read_text()==crease_report.report(folded)
    if (root/"common.csv").exists() and included(root/"common.csv"):
        from scripts import common_report
        observed=completed(common_report.INPUTS)
        check_table("common",common_report.results(observed))
        check_table("wideswitch",common_report.switches(observed))
        assert (root/"common.md").read_text()==common_report.report(observed)
    if (root/"tilt.csv").exists() and included(root/"tilt.csv"):
        from scripts import tilt_report
        observed=completed(tilt_report.INPUTS)
        check_table("tilt",tilt_report.results(observed))
        assert (root/"tilt.md").read_text()==tilt_report.report(observed)
    if (root/"pinport.csv").exists() and included(root/"pinport.csv"):
        from scripts import port_report
        observed=completed(port_report.INPUTS)
        check_table("pinport",port_report.ports(observed))
        check_table("dryaxis",port_report.dry(observed))
        assert (root/"pinport.md").read_text()==port_report.report(observed)
    if (root/"pinpair.csv").exists() and included(root/"pinpair.csv"):
        from scripts import pair_report
        pairs=completed(pair_report.INPUTS)
        check_table("pinpair",pair_report.results(pairs))
        assert (root/"pinpair.md").read_text()==pair_report.report(pairs)
    if (root/"switches.csv").exists() and included(root/"switches.csv"):
        from scripts import switch_report
        marks=completed(switch_report.INPUTS)
        check_table("switches",switch_report.results(marks))
        assert (root/"switches.md").read_text()==switch_report.report(marks)
    if (root/"pinphase.csv").exists() and included(root/"pinphase.csv"):
        from scripts import stop_phase_report
        phases=completed(stop_phase_report.INPUTS)
        check_table("pinphase",stop_phase_report.results(phases))
        assert (root/"pinphase.md").read_text()==stop_phase_report.report(phases)
    if (root/"pinwindow.csv").exists() and included(root/"pinwindow.csv"):
        from scripts import window_report
        window=completed(window_report.INPUTS)
        check_table("pinwindow",window_report.results(window))
        assert (root/"pinwindow.md").read_text()==window_report.report(window)
    if (root/"nosearea.csv").exists() and included(root/"nosearea.csv"):
        from scripts import area_report
        plate_area=completed(area_report.INPUTS)
        check_table("nosearea",area_report.results(plate_area))
        check_table("nosemass",area_report.masses())
        assert (root/"nosearea.md").read_text()==area_report.report(plate_area)
    if (root/"pinmatch.csv").exists() and included(root/"pinmatch.csv"):
        from scripts import match_report
        matched=completed(match_report.INPUTS)
        rows,repeats=match_report.results(matched)
        check_table("pinmatch",rows)
        check_table("pin_controls",repeats)
        assert (root/"pinmatch.md").read_text()==match_report.report(matched)
    if (root/"pinbins.csv").exists() and included(root/"pinbins.csv"):
        from scripts import bin_report
        limits=completed(bin_report.INPUTS)
        check_table("pinbins",bin_report.results(limits))
        assert (root/"pinbins.md").read_text()==bin_report.report(limits)
    if (root/"pinbench.csv").exists() and included(root/"pinbench.csv"):
        from scripts import pin_report
        moving=completed(pin_report.INPUTS)
        check_table("pinbench",pin_report.results(moving))
        assert (root/"pinbench.md").read_text()==pin_report.report(moving)
    if (root/"parkload.csv").exists() and included(root/"parkload.csv"):
        from scripts import park_report,switch_views,switch_cut
        parked=completed(park_report.INPUTS)
        parked_trials,parked_runs=park_report.results(parked)
        check_table("parkload",parked_trials)
        check_table("parkall",parked_runs)
        assert (root/"parkload.md").read_text()==park_report.report(parked)
        assert included(root/"switchfilm.json") and included(root/"switch_cut.json")
        switch_views.inspect(parked,media=media)
        switch_cut.verify(json.loads((root/"switch_cut.json").read_text()),media)
    if (root/"release_grid.csv").exists() and included(root/"release_grid.csv"):
        from scripts import release_grid
        grid=completed(release_grid.INPUTS)
        broad,edge=release_grid.results(grid)
        check_table("release_grid",broad)
        check_table("release_edge",edge)
        assert (root/"release_grid.md").read_text()==release_grid.report(grid)
    if (root/"earlyfit.csv").exists() and included(root/"earlyfit.csv"):
        from scripts.cell_report import results,report,INPUTS
        data=completed(INPUTS)
        geometry,knots=results(data)
        check_table("earlyfit",geometry)
        check_table("cellscale",knots)
        assert (root/"cell.md").read_text()==report(data)
    if (root/"padsense.csv").exists() and included(root/"padsense.csv"):
        from scripts.pad_report import results,report,INPUTS
        data=completed(INPUTS)
        sensors,stops=results(data)
        check_table("padsense",sensors)
        check_table("loadstop",stops)
        assert (root/"padsense.md").read_text()==report(data)
    if (root/"seat.csv").exists() and included(root/"seat.csv"):
        from scripts.seat_report import results,report,INPUTS
        data=completed(INPUTS)
        rows,pairs=results(data)
        check_table("seat",rows)
        check_table("seat_pairs",pairs)
        assert (root/"seat.md").read_text()==report(data)
    if (root/"shoulder.csv").exists() and included(root/"shoulder.csv"):
        from scripts.shoulder_report import results,report,INPUTS
        data=completed(INPUTS)
        rows,tips=results(data)
        check_table("shoulder",rows)
        check_table("shoulder_tips",tips)
        assert (root/"shoulder.md").read_text()==report(data)
    if (root/"region.csv").exists() and included(root/"region.csv"):
        from scripts.region_report import results,INPUTS
        energy,intervals,hits=results(completed(INPUTS))
        check_table("region",energy)
        check_table("region_work",intervals)
        check_table("region_hits",hits)
    if (root/"serial.csv").exists() and included(root/"serial.csv"):
        from scripts.serial_report import results,INPUTS
        check_table("serial",results(completed(INPUTS)))
    if (root/"edge.csv").exists() and included(root/"edge.csv"):
        from scripts.edge_report import results,INPUTS
        events,intervals=results(completed(INPUTS))
        check_table("edge",events)
        check_table("edge_bins",intervals)
    if (root/"jawguide.csv").exists() and included(root/"jawguide.csv"):
        from scripts.gear_report import results,INPUTS
        slides,teeth=results(completed(INPUTS))
        check_table("jawguide",slides)
        check_table("toothfit",teeth)
    if (root/"hub.csv").exists() and included(root/"hub.csv"):
        from scripts.hub_report import results,INPUTS
        designs,calibration=results(completed(INPUTS))
        check_table("hub",designs)
        check_table("hub_calibration",calibration)
    if (root/"knee.csv").exists() and included(root/"knee.csv"):
        from scripts.knee_report import results,INPUTS
        clocks,loads=results(completed(INPUTS))
        check_table("knee_slots",clocks)
        check_table("knee",loads)
    if (root/"shaft.csv").exists() and included(root/"shaft.csv"):
        from scripts.shaft_report import results,INPUTS
        rows,checks=results(completed(INPUTS))
        assert len(checks)==36
        check_table("shaft",rows)
        check_table("shaft_checks",checks)
    if (root/"stem.csv").exists() and included(root/"stem.csv"):
        from scripts.stem_report import observations,INPUTS
        check_table("stem",observations(completed(INPUTS)))
    if (root/"wet.csv").exists() and included(root/"wet.csv"):
        from scripts.wet_report import results,INPUTS
        rows,pairs=results(completed(INPUTS))
        check_table("wet",rows)
        check_table("wet_pairs",pairs)
    if (root/"bite.csv").exists() and included(root/"bite.csv"):
        from scripts.bite_report import results,INPUTS
        check_table("bite",results(completed(INPUTS)))
    if (root/"inset.csv").exists() and included(root/"inset.csv"):
        from scripts.inset_report import observations,INPUTS
        check_table("inset",observations(completed(INPUTS)))
    if (root/"startup.csv").exists() and included(root/"startup.csv"):
        from scripts.startup_report import results,report,INPUTS
        data=completed(INPUTS)
        check_table("startup",results(data))
        assert (root/"startup.md").read_text()==report(data)
    if (root/"band.csv").exists() and included(root/"band.csv"):
        from scripts.band_report import results,report,INPUTS
        data=completed(INPUTS)
        rows,choices=results(data)
        check_table("band",rows)
        check_table("band_neighbors",choices)
        assert (root/"band.md").read_text()==report(data)
    if (root/"reach.csv").exists() and included(root/"reach.csv"):
        from scripts.reach_report import results,INPUTS
        check_table("reach",results(completed(INPUTS)))
    if (root/"withdraw.csv").exists() and included(root/"withdraw.csv"):
        from scripts.withdraw_report import results,INPUTS
        rows,pairs=results(completed(INPUTS))
        check_table("withdraw",rows)
        check_table("withdraw_pairs",pairs)
    if (root/"sites.csv").exists() and included(root/"sites.csv"):
        from scripts.sites_report import results,INPUTS
        for name,items in zip(("sites_load","sites","sites_pairs"),results(completed(INPUTS)),strict=True):
            check_table(name,items)
    if (root/"mesh.csv").exists() and included(root/"mesh.csv"):
        from scripts.mesh_report import results,INPUTS
        rows,pairs=results(completed(INPUTS))
        check_table("mesh",rows)
        check_table("mesh_pairs",pairs)
    if (root/"plant.csv").exists() and included(root/"plant.csv"):
        from scripts.plant_report import results,INPUTS
        check_table("plant",results(completed(INPUTS)))
    if (root/"pwm.csv").exists() and included(root/"pwm.csv"):
        from scripts.pwm_report import results,INPUTS
        check_table("pwm",results(completed(INPUTS)))
    if (root/"valve.csv").exists() and included(root/"valve.csv"):
        from scripts.valve_report import results,INPUTS
        check_table("valve",results(completed(INPUTS)))
    if (root/"transfer.csv").exists() and included(root/"transfer.csv"):
        from scripts.transfer_report import results,INPUTS
        check_table("transfer",results(completed(INPUTS)))
    if (root/"wire.csv").exists() and included(root/"wire.csv"):
        from scripts.wire_report import results,INPUTS
        check_table("wire",results(completed(INPUTS)))
    if (root/"intrusion.csv").exists() and included(root/"intrusion.csv"):
        from scripts.intrusion_report import results,INPUTS
        rows,hits=results(completed(INPUTS))
        check_table("intrusion",rows)
        check_table("intrusion_tips",hits)
    if (root/"cotton.csv").exists() and included(root/"cotton.csv"):
        from scripts.cotton_report import results,paired,INPUTS
        data=completed(INPUTS)
        pulls,rows=results(data)
        check_table("biaspull",pulls)
        check_table("cotton",rows)
        check_table("cotton_pairs",paired(data))
    if (root/"rim.csv").exists() and included(root/"rim.csv"):
        from scripts.rim_report import results,INPUTS
        rows,pairs=results(completed(INPUTS))
        check_table("rim",rows)
        check_table("rim_pairs",pairs)
    if (root/"wrist.csv").exists() and included(root/"wrist.csv"):
        from scripts.wrist_report import observations,screening,INPUTS
        data=completed(INPUTS)
        check_table("wrist",observations(data))
        check_table("wrist_bounds",screening(data))
    if (root/"cloth_cut.json").exists() and included(root/"cloth_cut.json"):
        from scripts.cloth_cut import verify as verify_cloth_cut
        verify_cloth_cut(json.loads((root/"cloth_cut.json").read_text()),media)
    if (root/"contact_cut.json").exists() and included(root/"contact_cut.json"):
        from scripts.cloth_contact_cut import verify as verify_contact
        verify_contact(json.loads((root/"contact_cut.json").read_text()),media)
    if (root/"paired.json").exists() and included(root/"paired.json"):
        from scripts.paired_cut import verify as verify_paired
        verify_paired(json.loads((root/"paired.json").read_text()),media)
    if (root/"brief.json").exists() and included(root/"brief.json"):
        cut=json.loads((root/"brief.json").read_text())
        assert cut["frames"]==round(cut["seconds"]*cut["fps"])
        sources={c["id"]:c for c in manifests["clips"]}
        previous=4*cut["fps"]
        for fragment in cut["items"]:
            source=sources[fragment["id"]]
            assert fragment["sha256"]==source["sha256"]
            assert fragment["source_in"]==source["source_in"] and fragment["source_out"]==source["source_out"]
            assert round(cut["fps"]*fragment["start"])==previous+3*cut["fps"]
            previous=round(cut["fps"]*fragment["end"])
            assert previous-round(cut["fps"]*fragment["start"])==round(
                   cut["fps"]*(fragment["source_out"]-fragment["source_in"]))
        assert previous+4*cut["fps"]==cut["frames"]
        if media:
            assert hash_file(ROOT/cut["file"])==cut["sha256"]
    if (root/"alternates.json").exists() and included(root/"alternates.json"):
        for item in json.loads((root/"alternates.json").read_text()):
            assert all_rows[item["id"]]["outcome"]==item["outcome"]
            assert all_rows[item["replacement"]]["assets_sha256"]==all_rows[item["intended"]]["assets_sha256"]
            if media:
                assert hash_file(ROOT/item["file"])==item["sha256"]
                assert hash_file(ROOT/item["trace"])==item["trace_sha256"]
    docs = [*ROOT.glob("*.md")]
    for folder in ("paper","design","video","evidence","hardware"):
        docs += list((ROOT/folder).rglob("*.md"))
    docs=[path for path in docs if included(path)]
    for path in docs:
        for link in re.findall(r'\]\(([^\s)]+)\)', path.read_text()):
            local = link.split("#")[0]
            if "://" not in local and local:
                resolved=(path.parent/local).resolve()
                assert resolved.exists(), (path.name, local)
                if not resolved.is_dir():
                    assert included(resolved),(path.name,local)
    print(f"Verified {total} records and {len(docs)} documents")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--media",action="store_true")
    parser.add_argument("--tracked",action="store_true",help="Verify all indexed evidence while other batches are running")
    args=parser.parse_args()
    verify(args.media,args.tracked)
