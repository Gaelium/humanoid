"""The owner's page and the three sheets it needs, generated.

    python -m arm.checklist [FOLDER]        default .local/arm/owner (not tracked)

checklist.html      one page, in the order of the brief: sizes, grip and slip, camera depth, arm
sheets.html         K3, K5 and K1 as this step needs them. cxreal/sheets.py keeps its own versions: its K3 has no
                    object sizes, its K5 asks for past observations of fabric only, its K1 lists 14 targets.
measurements.json   the same blanks for arm/fit.py; private/ is where filled copies belong
"""
import html
import json
from pathlib import Path
import sys

from .predict import TRIES
from .kin import HERE
from .setup import ASK

OUT = HERE.parent / ".local" / "arm" / "owner"
K3 = (
    ("mug_height", "Mug: height"), ("mug_width", "Mug: outside width at mid height"),
    ("mug_wall", "Mug: wall thickness at the rim"), ("mug_handle_gap", "Mug: free gap between handle and body"),
    ("spoon_length", "Spoon: length"), ("spoon_width", "Spoon: handle width at its middle"), ("spoon_thick", "Spoon: handle thickness at its middle"),
    ("plate_diameter", "Plate: diameter"), ("plate_height", "Plate: height, lying flat"), ("plate_base", "Plate: diameter of the foot ring"),
    ("plate_rim", "Plate: thickness 10 mm in from the edge"),
    ("shelf_height", "Tightest shelf opening: height"), ("shelf_width", "Tightest shelf opening: width"), ("shelf_depth", "Tightest shelf opening: depth"),
)
K5 = ("block", "spoon", "plate")
K1 = ("Plate, glazed", "Spoon, bare steel", "Drinking glass", "Wooden block or cardboard", "Dark cloth")
RANGES_M = (.30, .50, .80)

STEPS = (
    ("Sizes", "Sheet K3. Ruler or calipers, millimetres, twice each.", (
        "Mug, spoon and plate that you use every day; also a plate small enough to stand in a rack within the arm's reach (about 16 cm)",
        "Tightest shelf opening the robot should reach into: height, width, depth")),
    ("Grip and slip, taped finger", "Sheet K5. Kitchen scale and luggage scale. By hand, the arm stays off.", (
        "Put the object on the kitchen scale and hold it still. Press the taped finger on it with about 1 kg",
        "Pull the finger sideways with the luggage scale until it slides. Write down both scales at that moment",
        "Three times each on block, spoon handle and plate rim")),
    ("Camera depth against a ruler", "Sheet K1. Your camera session, on a tripod.", (
        "Five materials at 0.3, 0.5 and 0.8 m from the left lens: ruler distance, camera distance, share of pixels with depth",)),
    ("Arm calibration, then 20 tries each", "The arm moves only when you start it. One hand stays at its power switch.", (
        "Have ready: grid sheet printed at 100% (bimanual-fold hardware/calibration), wooden block 43 x 34 x 52 mm, spoon, small plate, rack",
        "Answer the questions below in private/arm.json. Run Simulo's zero wizard and save the servo profile next to it",
        "Terminal 1: python -m arm.run bridge --owner-at-the-switch",
        "Terminal 2: python -m arm.calibrate touch private/cal1 --owner-at-the-switch     (18 touches, torque off)",
        "python -m arm.fit private/cal1 --profile private/profile.json. Enter the new private/cal1/profile.json in private/arm.json",
        "python -m arm.calibrate excite private/cal1 --owner-at-the-switch     (about 3 minutes of slow motion in free air), then arm.fit again",
        "Tell the agent it is done. It makes the prediction from private/cal1/fit.json and commits it",
        f"Block, {TRIES} tries: python -m arm.run try --prediction arm/predictions/ID.json --object block --owner-at-the-switch",
        f"Spoon, {TRIES} tries: the same with --object spoon. Plate rim, {TRIES} tries: --object plate, the plate upright in a rack")),
)
STOP = ("Any key stops the arm at once. If the screen says TORQUE MAY STILL BE ON, switch the arm's power off: "
        "no program can do it for you then. Without torque the arm drops, so keep hands and glass from under it.")
CSS = """@page{size:letter;margin:13mm}
body{font:9.8pt/1.34 Helvetica,Arial,sans-serif;color:#172d3f;margin:0;max-width:190mm}
h1{font-size:17pt;margin:0 0 1mm}h2{font-size:12pt;margin:3.2mm 0 .6mm}p{margin:.4mm 0 1mm}ul{list-style:none;margin:0;padding:0}
li{padding:.55mm 0 .55mm 6.5mm;position:relative}li:before{content:"";position:absolute;left:0;top:1.3mm;width:3.2mm;height:3.2mm;border:.3mm solid #172d3f}
.stop{border:.6mm solid #a03020;padding:1.6mm 2.5mm;margin:2.5mm 0}table{border-collapse:collapse;width:100%;margin:2mm 0}
td,th{border:.2mm solid #a8b9bf;padding:1.35mm 1.8mm;text-align:left}th{background:#e8f3ef}section{break-after:page}small{color:#52656f}"""


def page(title, body):
    return f'<!doctype html><html lang="en"><meta charset="utf-8"><title>{title}</title><style>{CSS}</style><body>{body}</body></html>\n'


def table(head, rows):
    cell = lambda t, x: f"<{t}>{html.escape(str(x))}</{t}>"
    return "<table><tr>" + "".join(cell("th", h) for h in head) + "</tr>" + "".join(
        "<tr>" + "".join(cell("td", x) for x in r) + "</tr>" for r in rows) + "</table>"


def checklist():
    e = html.escape
    out = "<h1>Real arm: what only you can do</h1><p>In this order. Leave a box empty if you do not know; the robot then counts it as unknown.</p>"
    for n, (title, lead, items) in enumerate(STEPS, 1):
        out += f"<h2>{n}. {e(title)}</h2><p>{e(lead)}</p><ul>" + "".join(f"<li>{e(i)}</li>" for i in items) + "</ul>"
    out += f'<p class="stop"><b>Stop.</b> {e(STOP)}</p><h2>Questions for private/arm.json</h2><ul>'
    out += "".join(f"<li><b>{k}</b>: {e(v)}</li>" for k, v in ASK.items()) + "</ul>"
    out += "<p><small>Written by arm/checklist.py. A try counts as success when the object was lifted 2 cm, rests within 2 cm of its goal and stands or lies as before, jaws off.</small></p>"
    return page("Real arm checklist", out)


def sheets():
    k3 = "<section><h1>K3 Sizes</h1><p>Millimetres. Measure twice. One mug, one spoon, one plate.</p>" + table(
        ("Measure", "First", "Again"), [(t, "", "") for _, t in K3]) + "</section>"
    k5 = ("<section><h1>K5 Grip and slip, taped finger</h1><p>Object on the kitchen scale, held still. Press the taped finger down, pull it sideways with the "
          "luggage scale. Both readings at the moment it slides, in grams.</p>") + table(
        ("Object", "Try", "Press, g", "Pull, g", "Tape and surface, notes"), [(o, n, "", "", "") for o in K5 for n in (1, 2, 3)]) + "</section>"
    k1 = "<section><h1>K1 Camera depth</h1><p>Ruler from the left lens to the nearest point of the material, millimetres. Median depth over the material.</p>" + table(
        ("Material", "Distance", "Ruler, mm", "Camera, mm", "Pixels with depth, %"), [(m, f"{d:.1f} m", "", "", "") for m in K1 for d in RANGES_M]) + "</section>"
    return page("Sheets K3, K5, K1", k3 + k5 + k1)


def blanks():
    return dict(sizes_mm={k: None for k, _ in K3}, slip=[dict(object=o, press_g=None, pull_g=None) for o in K5 for _ in range(3)],
                depth=[dict(material=m, range_m=d, ruler_mm=None, camera_mm=None, valid_percent=None) for m in K1 for d in RANGES_M])


def build(folder=OUT):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    files = {"checklist.html": checklist(), "sheets.html": sheets(), "measurements.json": json.dumps(blanks(), indent=1) + "\n"}
    for name, text in files.items():
        (folder / name).write_text(text)
    return [folder / n for n in files]


if __name__ == "__main__":
    print(*build(*sys.argv[1:2]), sep="\n")
