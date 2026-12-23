"""The owner's page and the three sheets it needs, generated.

    python -m arm.checklist [FOLDER]        default .local/arm/owner (not tracked)

checklist.html      one page for the first day back, shortest way to a calibrated pick first (owner, 22 December 2026). The
                    brief's own order was sizes, grip and slip, camera depth, arm.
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
    ("Fix the base", "Arm unplugged. Have ready: two clamps, scrap wood, ruler, the grid sheet printed at 100% (bimanual-fold hardware/calibration), a wooden block 43 x 34 x 52 mm.", (
        "Stand the base flat on the table the objects will lie on, nothing under it. The arm reaches over the edge with the 40 mm wide notch; the tall cover is at the back",
        "Two clamps, one on each side wing, only on its rear part: 24 to 47 mm behind the turning axis, 30 to 69 mm out from the middle. Wood under the pads, clamps no taller than 60 mm. "
        "Further forward the turning link hits them: it passes 2.1 mm above the plate",
        "No corner lets a sheet of paper under it and the base does not rock. Turning axis at least 70 mm from the table's rear edge",
        "Clear table: 650 mm in front of the turning axis and to both sides. The power switch is within your reach")),
    ("Wake it up, torque off", "The arm must not move by itself in this step.", (
        "Run Simulo's zero wizard and save its servo profile as private/profile.json",
        "Write private/arm.json: {\"base_fixed\": true, \"port\": \"the arm's serial port\", \"profile\": \"profile.json\"}",
        "Terminal 1, stays open: python -m arm.run bridge --owner-at-the-switch",
        "Terminal 2: python -m arm.calibrate joints private/cal1 --owner-at-the-switch. You turn each joint by hand and set the fingertips 50 mm apart; "
        "21 mm behind the tips the ruler should show 45.3 mm. Then add \"joints\": \"cal1/joints.json\" to private/arm.json")),
    ("Film every motion from here on, stopped and failed ones too", "Before the first one:", (
        "Phone on a stand, landscape, 1080p, 30 pictures a second, its clock right to the second. Whole arm, object, goal and table edge in view, a ruler on the table; no people, screens or private things",
        "Each time: write the trial's id, which the program prints, on a card. Start the film, show the card, step back, hand at the stop key, then start the arm. Never hold the phone while the arm "
        "can move. Stop the film after the arm has stopped and the result is entered. Wait twice the film's length before the next trial",
        "In the evening: copy the original files, not through a messenger, to work/films/real, each named by its id. python -m film match. A missing film does not void a trial; never hurry or repeat one for it")),
    ("Calibrate", "The first two lines with torque off. Tape the grid sheet down, its lower edge towards the arm, the middle cross 300 mm in front of the turning axis.", (
        "python -m arm.calibrate touch private/cal1 --owner-at-the-switch     (18 touches by hand)",
        "python -m arm.fit private/cal1 --profile private/profile.json. Enter \"cal1/profile.json\" as the profile in private/arm.json",
        "python -m arm.calibrate excite private/cal1 --owner-at-the-switch     (the arm moves slowly in free air for 3 minutes), then arm.fit again")),
    ("First pick", "Tell the agent. It makes the prediction from private/cal1/fit.json and commits it; the runner refuses to start without it.", (
        f"Block, {TRIES} tries: python -m arm.run try --prediction arm/predictions/ID.json --object block --owner-at-the-switch     (once per try)",)),
    ("Then the other two objects", "First sheets K5 and K3: grip and slip with the taped finger, then sizes. They go into private/cal1/measurements.json and a new prediction.", (
        "K5: object on the kitchen scale, taped finger pressed on it with about 1 kg, pulled sideways with the luggage scale until it slides; three times each",
        "K3: mug, spoon and plate that you use, a plate of about 16 cm that can stand in a rack, and the tightest shelf opening",
        f"Spoon, {TRIES} tries: --object spoon. Plate rim, {TRIES} tries: --object plate, the small plate upright in the rack")),
    ("Camera depth against a ruler", "Sheet K1, any time. Your camera session, on a tripod.", (
        "Five materials at 0.3, 0.5 and 0.8 m from the left lens: ruler distance, camera distance, share of pixels with depth",)),
)
STOP = ("Any key stops the arm at once. If the screen says TORQUE MAY STILL BE ON, switch the arm's power off: "
        "no program can do it for you then. Without torque the arm drops, so keep hands and glass from under it.")
CSS = """@page{size:letter;margin:10mm}
body{font:8.8pt/1.26 Helvetica,Arial,sans-serif;color:#172d3f;margin:0;max-width:195mm}
h1{font-size:16pt;margin:0 0 1mm}h2{font-size:10.8pt;margin:2.1mm 0 .3mm}p{margin:.4mm 0 1mm}ul{list-style:none;margin:0;padding:0}
li{padding:.45mm 0 .45mm 6.5mm;position:relative}li:before{content:"";position:absolute;left:0;top:1.3mm;width:3.2mm;height:3.2mm;border:.3mm solid #172d3f}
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
    out = "<h1>Real arm: what only you can do</h1><p>In this order: the shortest way to a first calibrated pick. Leave a reading empty if you do not know it; it then counts as unknown.</p>"
    for n, (title, lead, items) in enumerate(STEPS, 1):
        out += f"<h2>{n}. {e(title)}</h2><p>{e(lead)}</p><ul>" + "".join(f"<li>{e(i)}</li>" for i in items) + "</ul>"
    out += f'<p class="stop"><b>Stop.</b> {e(STOP)}</p>'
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
