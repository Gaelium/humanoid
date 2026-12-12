"""Check selected original files, create a small public EDL and local rough cut."""
import csv
import json
import math
from pathlib import Path

import imageio_ffmpeg as ff
import numpy as np
from PIL import Image, ImageDraw

from robot.film import font, WHITE, TEAL, GREY, NAVY, AMBER
from robot.ledger import ROOT, hash_file, records, atomic
from robot.storage import Budget
from robot.run import exact_case
from scripts.audit_precision import same_assets,original_metrics

CLIPS = ROOT / ".local/clips"
FPS = 20
SIZE = 1280, 720

# Batch, zero-based case, chapter title, narration card.
EDIT = [
    ("featured", 0, "Lateral grip loss", "At 2 N the independent fingers drift sideways during the turn."),
    ("featured", 1, "Same stroke, linked jaws", "Opposed racks center the handle. Both pads still rely on friction."),
    ("featured", 2, "Typical nominal pass", "5 N is the median path-error case among three coordinated passes."),
    ("featured", 3, "The wrist duty limit", "15 N exceeds the assumed roll rating even though the head returns."),
    ("featured", 4, "A fragile base margin", "At 40 N the wheels slip and the load shifts toward a support edge."),
    ("floorfilm", 0, "Wide grip at 15 N", "420 mm spacing and a slower stroke reduce wrist demand."),
    ("floorfilm", 1, "The pad catches", "A 4 mm square lip stalls this synthetic Swiffer head."),
    ("floorfilm", 2, "Free swivel on level floor", "The higher hand swaps sides. A wider shaft swing steers the pad."),
    ("floorfilm", 3, "An assisted crossing", "This 10 N case uses a spring and a 40 mm floor bevel."),
    ("dishfilm", 0, "Numerical grip loss", "Default flat contacts let this 600 g cylinder escape."),
    ("dishfilm", 1, "Multiple contacts", "Same plate and trajectory, with distributed contact in the solver."),
    ("dishfilm", 2, "Lower rack placement", "Median drift example with one stop size. Watch the release."),
    ("dishfilm", 3, "Unload and retreat", "The same size goes back to the tray in a separate trial."),
    ("dishfilm", 4, "Too little wet grip", "At 900 g and friction 0.12 the fully closed gripper slips."),
    ("padfilm", 0, "Underloaded corners", "At fixed height, the cleaning pad often falls below 7 N."),
    ("padfilm", 1, "Wrist pressure trim", "A 100 Hz force estimate corrects the lift height during the stroke."),
    ("padfilm", 2, "Forearm collision", "The pad avoids the cup, but the forearm catches it on the way past."),
    ("padfilm", 3, "More clearance", "A taller handle raises the forearm. The wrist takes more torque."),
    ("foldfilm", 0, "A raised hem", "The median error was 4 mm. Part of the towel still stood upright."),
    ("foldfilm", 1, "Sweep after release", "Both hands open before sweeping. This passed at 9 × 7, failed at 11 × 9."),
    ("cyclefilm", 0, "A basket handle in the way", "The plate landed. The next rotation struck the bar at 68.89 s."),
    ("cyclefilm", 1, "Lift clear before turning", "The new vertical leg clears the bar. The sleeve was fitted by hand."),
    ("cyclefilm", 2, "Return to the tray", "One 250 g disc, from closed door through unload and final closure."),
    ("sinkfilm",0,"Direct valve approach", "The first camera records the failed route. The basin hides the button."),
    ("sinkfilm",1,"Rinsing a light disc", "Rinse dwell uses the fan volume and the actual plate position."),
    ("sinkfilm",2,"A 600 g wet disc", "The two rails press on a free plate. This is a brush path proxy."),
    ("valvefilm",0,"The finger hits the basin", "The button works but the finger touches the wall on approach."),
    ("valvefilm",1,"Move sideways first", "The second hand opens the spring valve and releases it after rinsing."),
    ("standfilm",0,"Pickup and trigger", "A cordless stick starts on its own forward stop. The upper jaw presses the trigger."),
    ("standfilm",1,"A crooked park", "The first mop return missed heading and had insufficient floor contact."),
    ("standfilm",2,"Slower steering", "The same free head parks within the heading tolerance on level floor."),
    ("standfilm",3,"A hard step", "The free mop jams on the 4 mm square edge at 5 N."),
    ("standfilm",4,"A 40 mm bevel", "The same drag and motion clear the gradual transition. The floor was modified."),
    ("panelfilm",0,"The entire towel slides", "The panel reaches its angle but pushes the folded towel off the receiving side."),
    ("panelfilm",1,"Limited slide, lost grip", "The right hand held the cloth. The other gripper loses the panel at 48.46 s."),
    ("jawtruth",0,"A late press", "With 25 ms delay, the released trigger reaches 2.51 mm again. The gate is 2 mm."),
    ("jawtruth",1,"Local aperture control", "Same pose, switch and delay. The late peak is below 0.001 mm."),
    ("jawtruth",2,"Depth-guided pickup", "The controller fits the shaft and head, then probes the button at 1.6 N."),
    ("jawtruth",3,"The trigger is out of reach", "The opening changes only 0.2 mm. The controller inhibits departure."),
    ("parkfilm",0,"The head stays, the pole falls", "At 35.89 s the shaft passes 12 degrees. Grip drift stayed within its limit."),
    ("parkfilm",1,"Hold the shaft after release", "Same pose, 9.36 N drag and motion. A fixed rail limits forward tilt."),
    ("parkfilm",2,"A typical observed stroke", "Median head error selection, one of 100 camera-guided stick starts."),
    ("parkfilm",3,"A missing shaft", "The final image does not verify parking. Five of 100 level mop attempts failed."),
    ("seatfilm",0,"A typical return", "99 of 100 observed level starts passed. This one has median peak path error."),
    ("seatfilm",1,"The head keeps moving", "Seed 14057. The camera rejected the shaft twice as the head moved 20.75 mm."),
    ("seatfilm",2,"Seat the head as well", "A rear stop and 17 mm departure reduced the final shift to 5.12 mm."),
    ("thirdfilm",0,"A raised edge", "The first crease holds, but the towel finishes 62.7 mm high at p95. Limit 55 mm."),
    ("thirdfilm",1,"The crease moves with the mesh", "P95 falls to 49.6 mm. A thinner sheet fails on this path. No real towel tested."),
    ("contactfilm",0,"A premature press", "Seed 18047. Before the planned press the 2 mm switch travels 2.020 mm."),
    ("contactfilm",1,"Reduce force and wait", "Same tool. A longer contact check at 1.25 N keeps travel below 1.8 mm."),
    ("contactfilm",2,"A typical stick return", "The shaft and head park against two stops. Setup requires a surveyed dock."),
    ("contactfilm",3,"Level return", "The pad has a free swivel. This 100-start series uses both station stops."),
    ("contactfilm",4,"Return across a bevel", "A 4 mm rise over 40 mm. Square steps remain outside the envelope."),
    ("contactfilm",5,"A borderline pose", "Seed 27020. With reference feedback both pads report touch in all 20 readings."),
    ("contactfilm",6,"Departure inhibited", "With delay and sensor error only 17 of 20 readings confirm contact."),
    ("tickfilm",0,"Hold still and check once", "The same trial now gets 18 of 20 in a second window. The cycle finishes."),
    ("tickfilm",1,"Persistent signal loss", "Removing three samples twice keeps the robot parked. An incomplete task."),
    ("kitchenfilm",0,"Too fast on approach","The pad cycle clears coverage, but the first downward move exceeds 120 mm/s."),
    ("kitchenfilm",1,"A slower reach","Same start. A 1.7 second descent keeps the lift within its speed target."),
    ("kitchenfilm",2,"Pressure and clearance","Camera registration. Coverage tracks loaded pad travel. The cup stays clear."),
    ("kitchenfilm",3,"Place in the rack","One disc, sleeved handles and a dedicated slot. Watch the fingers open."),
    ("kitchenfilm",4,"Lift from the rack","The rack and door are operated in the complete continuous recording."),
    ("basinredo",0,"Valve unavailable","The gripper misses the valve. The controller stops and leaves the task unfinished."),
    ("basinredo",1,"Rinse region","The overlay shows geometric coverage. No liquid or cleaning chemistry is modeled."),
    ("patchfilm",0,"Full face, unstable grip","The convex mesh loses its shaft contact span. Drift crosses the limit at 15.45 s."),
    ("patchfilm",1,"Same face, two solids","Two analytical surfaces model the same nose. Test the contact patch on a real handle."),
    ("patchfilm",2,"A narrower jaw slips","At 72 mm the simulated disc falls from the grip near the end of the scrub."),
    ("patchfilm",3,"Full-width support","At 104 mm the disc stays in the hand on this route. Real wet friction is unknown."),
    ("patchfilm",4,"One jaw misses the handle","Only four readings out of twenty show the second contact. The robot stays parked."),
    ("patchfilm",5,"Let the jaw pair shift","A 680 N/m centering spring and a 1.07 N probe clear this stop. Older wrist geometry."),
    ("rimfilm",0,"Near the basin wall","At 33.23 s the 240 mm disc enters the safety margin. The support check also fails."),
    ("rimfilm",1,"Move the sink stations","The same disc clears the wall after shifting the rinse position and the brush rails."),
    ("armfilm",0,"Hidden wrist interference","The original guide strikes the forearm at 25.345 s. This mop route fails."),
    ("armfilm",1,"Raise the forearm","A 120 mm step and a shorter backplate clear the same turn. The motors still need room."),
    ("armfilm",2,"A second obstruction","The wrist hits the new drop at 8.235 s. The handle starts slipping at 9.84 s."),
    ("armfilm",3,"More room to tilt","Moving the rear face from 29 to 40 mm and lowering its upper edge clears the stick."),
    ("armfilm",4,"Gravity loads the slide","With the opening axis vertical the guide reaches a modeled 25.44 N at 30 ms."),
    ("armfilm",5,"Check the kitchen again","The same relieved wrist clears this moved rinse station. Water and soil removal remain untested."),
]

# Seconds of true-speed motion to include in the cut. Preserve full sources.
CUTS = {
    ("dishfilm",0):(.8,5.8), ("dishfilm",1):(.8,5.8),
    ("dishfilm",2):(12.5,17.9), ("dishfilm",3):(12.5,17.9),
    ("dishfilm",4):(1.,6.),
    ("padfilm",0):(4.,8.), ("padfilm",1):(4.,8.),
    ("padfilm",2):(15.,21.), ("padfilm",3):(15.,21.),
    ("foldfilm",0):(9.,14.), ("foldfilm",1):(9.,17.5),
    ("cyclefilm",0):(66.7,72.1), ("cyclefilm",1):(66.7,73.8),
    ("cyclefilm",2):(54.0,59.6),
    ("sinkfilm",0):(24.,28.),("sinkfilm",1):(29.8,34.8),("sinkfilm",2):(10.,17.),
    ("valvefilm",0):(24.5,30.),("valvefilm",1):(24.5,37.6),
    ("standfilm",0):(0.,7.9), ("standfilm",1):(31.,36.6), ("standfilm",2):(32.4,38.),
    ("standfilm",3):(9.,13.5), ("standfilm",4):(9.,13.5),
    ("panelfilm",0):(38.,45.), ("panelfilm",1):(46.,51.),
    ("jawtruth",0):(28.5,32.), ("jawtruth",1):(28.5,32.),
    ("jawtruth",2):(0.,5.1), ("jawtruth",3):(0.,3.5),
    ("parkfilm",0):(33.,39.), ("parkfilm",1):(33.,39.),
    ("parkfilm",2):(11.,17.), ("parkfilm",3):(32.8,38.65),
    ("seatfilm",0):(23.,29.), ("seatfilm",1):(33.,41.7), ("seatfilm",2):(33.,41.7),
    ("thirdfilm",0):(42.,51.1), ("thirdfilm",1):(42.,51.1),
    ("contactfilm",0):(.8,4.6), ("contactfilm",1):(.8,6.2),
    ("contactfilm",2):(32.5,38.5), ("contactfilm",3):(35.5,41.65), ("contactfilm",4):(23.,29.),
    ("contactfilm",5):(1.,6.3), ("contactfilm",6):(1.,4.65),
    ("tickfilm",0):(1.,7.3), ("tickfilm",1):(1.,4.85),
    ("kitchenfilm",0):(0.,3.5), ("kitchenfilm",1):(0.,4.2), ("kitchenfilm",2):(12.,20.),
    ("kitchenfilm",3):(64.,73.), ("kitchenfilm",4):(42.,50.),
    ("basinredo",0):(27.,32.), ("basinredo",1):(29.,38.),
    ("patchfilm",0):(13.,20.), ("patchfilm",1):(13.,20.),
    ("patchfilm",2):(25.,33.), ("patchfilm",3):(25.,33.),
    ("patchfilm",4):(1.,4.85), ("patchfilm",5):(1.,8.),
    ("rimfilm",0):(32.,39.), ("rimfilm",1):(32.,39.),
    ("armfilm",0):(23.,29.), ("armfilm",1):(23.,29.),
    ("armfilm",2):(6.5,13.), ("armfilm",3):(6.5,13.),
    ("armfilm",4):(0.,6.), ("armfilm",5):(32.,39.)
}


def card(title, detail, footer):
    img = Image.new("RGB", SIZE, NAVY)
    draw = ImageDraw.Draw(img)
    draw.text((72, 104), "HOUSEHOLD ROBOT    /    SIMULATION    /    DEVELOPMENT", fill=TEAL, font=font(23,"Bold"))
    draw.text((72, 259), title, fill=WHITE, font=font(52,"Bold"))
    caption_font=font(26)
    lines=[""]
    for word in detail.split():
        current=(lines[-1]+" "+word).strip()
        if draw.textlength(current,font=caption_font)>1120:
            lines.append(word)
        else:
            lines[-1]=current
    assert len(lines)<=3
    draw.multiline_text((73, 355),"\n".join(lines),fill=GREY,font=caption_font,spacing=8)
    if len(footer)>80:
        footer = footer[:77].rsplit(",",1)[0]+" …"
    draw.text((73, 564), footer, fill=AMBER, font=font(23,"Bold"))
    return np.asarray(img)


def build():
    rows = {r["id"]:r for r in records()}
    manifest = []
    out = ROOT/".local/reel.mp4"
    tmp = out.with_suffix(".partial.mp4")
    writer = ff.write_frames(str(tmp), SIZE, codec="libx264", quality=None, fps=FPS,
                             output_params=["-crf","18","-threads","3","-movflags","+faststart"])
    writer.send(None)
    total = 0
    lines = ["# Edit decision list", "", "Local rough cut in `.local/reel.mp4`. All times in seconds.",
             "Each hard cut follows a 3 s title card. Original simulation footage at 1× throughout.",
             "No narration audio. Use the card text as draft narration.", "",
             "| Reel in–out | Original ID | Source in–out | Result | Card |","|---|---|---|---|---|"]
    for batch, idx, title, detail in EDIT:
        meta = json.loads((CLIPS/f"{batch}-{idx:04d}.json").read_text())
        r = rows[meta["id"]]
        assert r["case"] == idx and r["batch"] == batch and not meta["replay"]
        assert hash_file(ROOT/meta["file"]) == meta["sha256"]
        assert hash_file(ROOT/meta["trace"]) == meta["trace_sha256"]
        with (ROOT/meta["trace"]).open() as f:
            trace = list(csv.DictReader(f))
        assert len(trace) == meta["frames"]
        if batch == "featured":
            same = "linked" if r["initial"].get("linked") else "vacuum"
            match = next(q for q in records(batch=same) if q["initial"] == r["initial"])
            assert r["metrics"] == match["metrics"] and r["outcome"] == match["outcome"]
            assert max(float(p["slip_mm"]) for p in trace) <= r["metrics"]["slip_mm"] + .001
            assert math.isclose(float(trace[-1]["error_mm"]),r["metrics"]["end_mm"],abs_tol=1)
            meta["matched"] = match["id"]
        if "source_id" in r["initial"]:
            original = rows[r["initial"]["source_id"]]
            def physics(config):
                return {k:v for k,v in config.items() if k not in ("source_id","start_label")}
            assert physics(exact_case(original)) == physics(exact_case(r))
            meta["asset_comparison"]=same_assets(r,original)
            assert original_metrics(r,original)
            assert r["outcome"] == original["outcome"] and r["events"]==original["events"]
            meta["matched"] = original["id"]
        if batch=="basinredo":
            original=next(q for q in records(batch="basinplain") if q["case"]==idx)
            assert exact_case(r)==exact_case(original)
            assert original["metrics"]==r["metrics"] and original["events"]==r["events"]
            assert original["assets_sha256"]==r["assets_sha256"]
            meta.update(matched=original["id"],asset_comparison="identical")
        flags = ", ".join(r["events"]) or "all registered gates cleared"
        caption = card(title, detail, f"{r['outcome'].upper()}    /    {flags}")
        for _ in range(3*FPS):
            writer.send(caption)
        total += 3*FPS
        start = total/FPS
        reader = ff.read_frames(str(ROOT/meta["file"]))
        video = next(reader)
        assert video["size"] == SIZE and video["fps"] == FPS
        begin,end = CUTS.get((batch,idx),(0.,meta["seconds"]))
        first,last = round(begin*FPS),round(end*FPS)
        assert 0<=first<last<=meta["frames"]
        for index,frame in enumerate(reader):
            if first<=index<last:
                writer.send(frame)
                total += 1
        assert total-round(start*FPS)==last-first and index+1==meta["frames"]
        meta.update(source_in=first/FPS,source_out=last/FPS)
        meta.update(outcome=r["outcome"], reel_in=start, reel_out=total/FPS, title=title)
        manifest.append(meta)
        lines.append(f"| {start:.2f}–{total/FPS:.2f} | {r['id']} | {first/FPS:.2f}–{last/FPS:.2f} | {r['outcome']} | {detail} |")
    writer.close()
    check = ff.read_frames(str(tmp))
    next(check)
    assert sum(1 for _ in check) == total
    tmp.replace(out)
    path = ROOT/"evidence/clips.json"
    atomic(path, json.dumps(dict(clips=manifest, reel=dict(file=".local/reel.mp4", fps=FPS,
           frames=total, seconds=total/FPS, sha256=hash_file(out))),indent=2)+"\n")
    lines.extend(["","See [local paths and digests](../evidence/clips.json). Regenerate individual clips",
                  "with `python -m robot.run replay ID --capture` from the project root. Replays carry",
                  "a different overlay and checksum. Original and replay footage stay local.",""])
    atomic(ROOT/"video/edit.md", "\n".join(lines))
    print(len(manifest), "verified clips,", total/FPS, "s,", out.stat().st_size, "bytes")


if __name__ == "__main__":
    with Budget().reserve(100_000_000, "optional"):
        build()
