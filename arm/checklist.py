"""The owner's page, the three sheets it needs and the sheet of crosses, generated.

    python -m arm.checklist [FOLDER]        default .local/arm/owner (not tracked)

checklist.html          the first day back, shortest way to a calibrated pick first (owner, 22 December 2026). The brief's own order was
                        sizes, grip and slip, camera depth, arm.
crosses-letter.pdf      bimanual-fold's grid sheet for one arm: the same nine crosses, arrows and tilts, and besides them the last centimetre of
crosses-a4.pdf          each touch and where the block goes. Theirs explains two arms on a template that is not here.
sheets.html             K3, K5 and K1 as this step needs them. cxreal/sheets.py keeps its own versions: its K3 has no object sizes, its K5 asks
                        for past observations of fabric only, its K1 lists 14 targets.
measurements.json       the same blanks for arm/fit.py. arm.calibrate puts a copy into its folder; the agent fills it in from the paper sheets
"""
import html
import json
from pathlib import Path
import re
import sys

import numpy as np

from .bf.grid import GRID_LABELS, TILT_BY_ROW_DEG, grid_points_S, recommended_placement
from .kin import HERE
from .player import SIZES
from .predict import SEED, TRIES

OUT = HERE.parent / ".local" / "arm" / "owner"
HOME = "/home/cap/Desktop/robotics/claude/work/integration"
K3 = (
    ("block_long", "Block: longer side of its base"), ("block_short", "Block: shorter side of its base"), ("block_height", "Block: height"),
    ("spoon_length", "Spoon for the arm: whole length"), ("spoon_width", "Spoon for the arm: handle width at its middle"), ("spoon_thick", "Spoon for the arm: handle thickness at its middle"),
    ("plate_diameter", "Small plate for the arm: diameter"), ("plate_height", "Small plate for the arm: height over everything, lying flat"),
    ("plate_base", "Small plate for the arm: diameter of the flat part it stands on"), ("plate_rim", "Small plate for the arm: thickness 10 mm in from the edge"),
    ("home_plate_diameter", "Plate you eat from: diameter"), ("home_plate_height", "Plate you eat from: height over everything, lying flat"),
    ("home_plate_rim", "Plate you eat from: thickness 10 mm in from the edge"),
    ("mug_height", "Mug you use: height"), ("mug_width", "Mug you use: outside width at mid height"),
    ("mug_wall", "Mug you use: wall thickness at the rim"), ("mug_handle_gap", "Mug you use: free gap between handle and body"),
    ("shelf_height", "Tightest shelf opening: height"), ("shelf_width", "Tightest shelf opening: width"), ("shelf_depth", "Tightest shelf opening: depth"),
)
K5 = ("block", "spoon", "plate")
K1 = ("Plate, glazed", "Spoon, bare steel", "Drinking glass", "Wooden block or cardboard", "Dark cloth")
RANGES_M = (.30, .50, .80)

READY = (
    "A flat table, 720 mm deep and 1.3 m wide, free of other things. Two clamps that reach 60 mm in and stand no taller than 60 mm above the table, and four bits of scrap wood",
    "The arm with its own power supply, the switch within your reach, and its USB cable. This laptop with its charger",
    "crosses-letter.pdf (or crosses-a4.pdf) printed at 100%, \"Actual size\", and sheets.html. The black bar must measure 100 mm, give or take 1 mm; if it does not, print again. Tape, ruler, pencil",
    f"A bare wooden block of about {1e3 * SIZES['block'][0]:.0f} x {1e3 * SIZES['block'][1]:.0f} x {1e3 * SIZES['block'][2]:.0f} mm: no side of its base longer than 45 mm, 40 to 55 mm high",
    "A spoon with a thick handle, a plate 140 to 180 mm across, a kitchen and a luggage scale, a phone on a stand, cards, a thick pen",
    "For step 10 only: two strips of wood as the plate's rack. For step 11 only: the camera on a tripod, a drinking glass, a dark cloth",
)
STOP = (
    "The arm can move while it only holds its pose. A part that fails can make it run off, in simulation by up to RUNS before the program stops it. So everybody, you too, stays out of its reach, 650 mm all round, "
    "whenever it has torque, except in the moments when steps 7, 8 and 10 ask for your hand",
    "Whenever you are not beside it, even for a minute: arm power off AND its USB cable out",
    "Any key stops the arm at once, as long as the window with the run is in front. EVERY stop cuts the torque, and then the arm FALLS. Never have a hand, your face or glass under it. The program now and then stops a healthy arm for nothing too, in simulation NEEDLESS",
    "If the screen says TORQUE MAY STILL BE ON, or the arm does anything you do not expect: switch off its power. Then it falls too, but no program can fail to do it",
    "Never close the bridge's window, close the laptop's lid or pull the USB cable while the arm has power",
    "Nothing heavier than 0.5 kg in the jaw. Move the arm only with the commands on this page, never with Simulo's own bridge from robot-sim: it has none of these guards",
)
STEPS = (
    ("Fix the base", "Arm unplugged.", (
        "Stand the base flat on the table that the objects will lie on, nothing under it. Its front is the edge with the 40 mm wide notch, its back has the tall cover. The arm reaches forward, over the notch",
        "One clamp on each side wing, only on its rear part: 24 to 47 mm behind the turning axis, 30 to 69 mm out from the middle. Wood under the pads. Further forward the turning link hits them: it passes 2.1 mm above the plate",
        "A sheet of paper goes under no corner, and the base does not rock. Turning axis at least 70 mm from the table's rear edge; 650 mm free in front of it and to both sides")),
    ("Grip and sizes, arm still unplugged", "In simulation the block often slips at half the grip that we expect of the bare fingers. So this comes before the prediction.", (
        "Sheet K5: the finger as it is, without tape, pads or glue, because that is what grips. Object on the kitchen scale, finger pressed on it with about 1 kg, pulled sideways with the luggage scale until it slides. "
        "Three times each; the block and one other object at least",
        "Sheet K3: the block's three sizes, and those of the spoon and the plate if you will use them")),
    ("Get the laptop ready, and practise without the arm", "Charger in, lid open, automatic suspend off. Open two terminals of your own, not one inside Claude Code or an editor, and type into both:", (
        f"`cd {HOME} && source scripts/env.sh`",
        "`python -m arm.calibrate joints private/practice --mock` and `python -m arm.run rehearse --object block`. Both ask what the real ones ask, about an arm that exists only in the computer. "
        "Press a key in the middle of the second one, to see a stop")),
    ("Wake the arm up, torque off", "Hold the arm or let it rest on the table: it falls where you let go. Nothing in this step can move it.", (
        "USB cable in, then the power. `python -m arm.run setup` finds the port and asks whether the base is fixed",
        "Terminal 1: `python -m arm.run bridge --owner-at-the-switch`. It shows a pairing code and stays open while you are there",
        "Terminal 2: `python -m arm.calibrate joints private/cal1 --owner-at-the-switch`. Stand behind the base and look along the arm; left and right are yours. You turn each joint by hand, "
        "set the fingertips against a ruler (50 mm at the tips should give 45.3 mm, 21 mm behind them), stand them on the bare table in four poses, and hold the arm straight out",
        "A horn that sits some teeth off does not matter: the program gives that joint a narrower range. If it says NOT PASSED, do this step once more with private/cal2. If it says so again: power off, USB out, and show the agent both "
        "joints.json. Never change a number in a servo")),
    ("Touch the crosses, torque off", "This measures the zeros and the play of all joints and where the sheet lies. Nothing else on the arm can be right before it.", (
        "Tape the sheet of crosses flat on all sides, its lower edge towards the arm, P5 300 mm in front of the turning axis. 3 cm and 10 degrees off do no harm, but afterwards it must not move",
        "`python -m arm.calibrate touch private/cal1 --owner-at-the-switch`: 18 touches. The touching point is the tip edge of the finger that stays still when the jaw opens, on the side where the other finger "
        "meets it, at mid width. The hand points along the blue arrow, tilted as printed. L and R are about the last centimetre only: L comes from the right, R from the left. Stop on the cross, never go back. "
        "q breaks off; the same command goes on where you were",
        "`python -m arm.fit private/cal1`. It says NOT done if touches are missing. Give the agent the numbers on sheets K5 and K3")),
    ("Film every motion from here on, stopped and failed ones too", "Before the first one:", (
        "Phone on its stand, landscape, 1080p, 30 pictures a second, its clock right to the second. Whole arm, object, goal and table edge in view, a ruler on the table; no people, screens or private things",
        "Each time: write the trial's id, which the program prints, on a card. Start the film, show the card, step back, then start the arm. Never hold the phone while the arm "
        "can move. Stop the film after the arm has stopped and the result is entered. Wait twice the film's length before the next trial",
        "In the evening: copy the original files, not through a messenger, to /home/cap/Desktop/robotics/claude/work/films/real, each named by its id. Then `python -m film match`. "
        "A missing film does not void a trial; never hurry or repeat one for it")),
    ("Slow motion in free air, 3 minutes", "The first time the arm moves by itself, with nothing near it. In simulation all three objects depend on how noisy the load readings are, and only this shows it. It also shows how late the joints follow and how stiff they are.", (
        "`python -m arm.calibrate excite private/cal1 --owner-at-the-switch`. Torque is still off. Bring the arm by hand to the start pose: the screen says for each joint which way and how far, until it says THERE. The hand is then about START",
        "Go on holding it with one hand and press Enter with the other. Torque comes on and the arm holds itself, trembling by less than a degree: that shows it that its joints still report their "
        "places. Let go now, because it drops when it is held fast. Both hands away, one at the power switch. The next Enter starts the motion: slowly to its exact start, one nod to prove that its load readings work, and then the rest",
        "When it is done it holds still and says so. Take hold of it, then press any key",
        "`python -m arm.fit private/cal1` again. It says whether the load readings are steady enough and whether block and spoon are worth trying. Then tell the agent \"cal1 is done\". It computes the three predictions and commits them. "
        "Without these files no try starts")),
    ("First pick: the block", "Pencil a mark at the middle of each lower edge of the block. These four go on the two lines through the cross.", (
        "`python -m arm.run try --prediction arm/predictions/ID.json --object block --owner-at-the-switch`, with the file name that the agent gives you. It says which cross and which way round. Start pose, film and key as in step 7",
        "Afterwards answer the three questions; a failed try is a result too",
        f"{TRIES} tries. Each Enter gives the next one; you may stop after any of them (power off, USB out) and go on another day with the same command")),
    ("Read the result", "", (
        "`python -m arm.run score --prediction arm/predictions/ID.json` compares the count with the prediction (aim: within 15 points)",)),
    ("The other two objects", "Each has a prediction with a name of its own; the agent gives you all three after step 7.", (
        f"Spoon, {TRIES} tries, `--object spoon`: handle up the page, bowl away from the arm, the middle of the handle on the cross. The arm feels for the table before it grips. The handle must be 5 mm thick or more: "
        "at 3 mm, like many steel spoons, the program refuses every place. A wooden spoon with a handle about 12 mm wide and 10 mm thick fits best",
        f"Plate, {TRIES} tries, `--object plate`: upright in a rack, the side one eats from towards the arm. The rack is two flat strips of wood, 100 mm long, 70 mm high and 8 mm thick, taped upright to the table across the page, "
        "their middle at the cross. The far one's inner face is 3 mm beyond the line through the cross, the near one stands as far in front of it as the plate is deep, plus 1.5 mm")),
    ("Camera depth against a ruler", "Sheet K1, on any day; the arm is not needed.", (
        "Five materials at 0.3, 0.5 and 0.8 m from the left lens: ruler distance, camera distance, share of pixels with depth",)),
)
CSS = """@page{size:letter;margin:10mm}
body{font:8.8pt/1.27 Helvetica,Arial,sans-serif;color:#172d3f;margin:0;max-width:195mm}
h1{font-size:16pt;margin:0 0 1mm}h2{font-size:10.8pt;margin:2.1mm 0 .3mm;break-after:avoid}p{margin:.4mm 0 1mm}ul{list-style:none;margin:0;padding:0}
li{padding:.45mm 0 .45mm 6.5mm;position:relative;break-inside:avoid}li:before{content:"";position:absolute;left:0;top:1.3mm;width:3.2mm;height:3.2mm;border:.3mm solid #172d3f}
.together{break-inside:avoid}
.stop{border:.6mm solid #a03020;padding:1.2mm 2.5mm;margin:2mm 0;break-inside:avoid}.stop li{padding-left:4mm}.stop li:before{border:0;background:#a03020;width:1.6mm;height:1.6mm;top:1.9mm}
code{font:8.2pt Menlo,Consolas,monospace;background:#eef3f2}table{border-collapse:collapse;width:100%;margin:2mm 0}
td,th{border:.2mm solid #a8b9bf;padding:1.35mm 1.8mm;text-align:left}th{background:#e8f3ef}section{break-after:page}small{color:#52656f}"""


def page(title, body):
    return f'<!doctype html><html lang="en"><meta charset="utf-8"><title>{title}</title><style>{CSS}</style><body>{body}</body></html>\n'


def table(head, rows):
    cell = lambda t, x: f"<{t}>{html.escape(str(x))}</{t}>"
    return "<table><tr>" + "".join(cell("th", h) for h in head) + "</tr>" + "".join(
        "<tr>" + "".join(cell("td", x) for x in r) + "</tr>" for r in rows) + "</table>"


def words(text):
    """Escaped, with `commands` set as such."""
    return re.sub("`(.+?)`", r"<code>\1</code>", html.escape(text))


def start_pose():
    """Where the hand is at the start pose, for somebody with a ruler."""
    from . import player, trial
    kin = trial.kinematics("stock")
    (_, y, _), tilt = player.HOME
    low = 1e3 * player.Hand(kin).low(player.home(kin), .04)
    return f"{-1e3 * y:.0f} mm in front of the turning axis and straight ahead, its fingertips {low:.0f} mm above the table, pointing forward and {tilt:.0f} degrees down, the fingers side by side"


def runs_away():
    """How far the fingertip got from its goal, at most, in the simulated tries in which an encoder stood still (arm/watch.py), rounded up to 50 mm."""
    z = json.loads((HERE / "results" / "watch.json").read_text())["quiet"]
    return f"{50 * int(np.ceil(max(x['tip_mm'][1] for k, m in z.items() if k.startswith('encoder') for x in m.values()) / 50))} mm"


def needless():
    """How often a healthy simulated arm was stopped: on made-up time (arm/watch.py, ordinary arms), and on the wall clock behind the bridge before any fault was put in (arm/faults.py)."""
    good = json.loads((HERE / "results" / "watch.json").read_text())["good"]["ordinary"].values()
    clock = json.loads((HERE / "results" / "faults.json").read_text())["rows"]
    return (f"in {sum(x['needless'] for x in good)} of {sum(x['tries'] for x in good)} tries, and in {sum(r['injected_in'] is None for r in clock)} of {len(clock)} "
            "tries at real speed. Say so to the agent if it happens more often")


def forecast():
    """One sentence for the foot of the page: what the simulator expects now, and how it was made."""
    p = json.loads((HERE / "results" / "forecast.json").read_text())
    if p["seed"] != SEED:
        return "The forecast for an arm that nobody has calibrated is being made anew, with places and arms that were not used for tuning."
    each = [f"{k} {o['worked']} of {o['of']}" + (f" ({o['different_places']} different places, repeated)" if o["different_places"] < TRIES else "") for k, o in p["objects"].items()]
    return ("In simulation, over 20 imagined arms with errors that are guesses until step 5: " + ", ".join(each) +
            ". Places and arms were drawn anew after the last tuning, so none of these tries was used for it.")


def checklist():
    items = lambda rows: "<ul>" + "".join(f"<li>{words(i)}</li>" for i in rows) + "</ul>"
    out = "<h1>Real arm: what only you can do</h1><p>In this order: the shortest way to a first calibrated pick. Leave a reading empty if you do not know it; it then counts as unknown.</p>"
    out += f'<div class="stop"><b>Stop, and what falls</b>{items(s.replace("RUNS", runs_away()).replace("NEEDLESS", needless()) for s in STOP)}</div><h2>Have ready</h2>{items(READY)}'
    for n, (title, lead, rows) in enumerate(STEPS, 1):
        rows = [r.replace("START", start_pose()) for r in rows]
        out += f'<div class="together"><h2>{n}. {html.escape(title)}</h2><p>{words(lead)}</p>{items(rows[:1])}</div>{items(rows[1:])}'
    out += "<p><small>Written by arm/checklist.py. A try counts as success when the object was lifted 2 cm, rests within 2 cm of its goal and stands or lies as before, jaws off. " + forecast() + "</small></p>"
    return page("Real arm checklist", out)


def sheets():
    k3 = "<section><h1>K3 Sizes</h1><p>Millimetres. Measure twice. The first three rows before the first pick, those of the arm's spoon and plate if you will use them, the rest on any day. "
    k3 += "The small plate stands upright in the rack. The plate you eat from is another one, for the home robot. One mug, one of each.</p>" + table(
        ("Measure", "First", "Again"), [(t, "", "") for _, t in K3]) + "</section>"
    k5 = ("<section><h1>K5 Grip and slip, bare finger</h1><p>The arm's power is off. Object on the kitchen scale, held still. Press the finger that stays still when the jaw opens down on it, with its inner face as it is: "
          "no tape, pads or glue. Pull it sideways with the luggage scale. Both readings at the moment it slides, in grams.</p>") + table(
        ("Object", "Try", "Press, g", "Pull, g", "Surface, notes"), [(o, n, "", "", "") for o in K5 for n in (1, 2, 3)]) + "</section>"
    k1 = "<section><h1>K1 Camera depth</h1><p>Ruler from the left lens to the nearest point of the material, millimetres. Median depth over the material.</p>" + table(
        ("Material", "Distance", "Ruler, mm", "Camera, mm", "Pixels with depth, %"), [(m, f"{d:.1f} m", "", "", "") for m in K1 for d in RANGES_M]) + "</section>"
    return page("Sheets K3, K5, K1", k3 + k5 + k1)


PAPER = dict(letter=(215.9, 279.4), a4=(210., 297.))        # mm
BLUE, INK, PALE = "#1d5fc4", "#172d3f", "#b9c6cc"


def crosses(path, paper="letter"):
    """The nine crosses of bimanual-fold's grid sheet at true size, as a PDF, with words for one arm."""
    from matplotlib.backends.backend_pdf import FigureCanvasPdf
    from matplotlib.figure import Figure
    from matplotlib.patches import Rectangle
    w, h = PAPER[paper]
    fig = Figure(figsize=(w / 25.4, h / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set(xlim=(0, w), ylim=(0, h))
    ax.axis("off")
    x0, y0 = w / 2, h / 2 + 2.
    at, way = 1e3 * grid_points_S()[:, :2] + [x0, y0], recommended_placement("left")["headings_S"]
    text = lambda x, y, s, size=7.5, **k: ax.text(x, y, s, **dict(dict(fontsize=size, color=INK, va="center", ha="left", family="DejaVu Sans"), **k))
    arrow = lambda a, b, color, lw=.9: ax.annotate("", b, a, arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, shrinkA=0, shrinkB=0, mutation_scale=7))
    for x in sorted(set(at[:, 0])):
        ax.plot([x, x], [at[:, 1].min() - 26, at[:, 1].max() + 23], color=PALE, lw=.5)
    for y in sorted(set(at[:, 1])):
        ax.plot([x0 - 100, x0 + 100], [y, y], color=PALE, lw=.5)
    a, b = (1e3 * v for v in SIZES["block"][:2])
    for k, ((x, y), name) in enumerate(zip(at, GRID_LABELS)):
        for u, v, dash in ((a, b, (0, (4, 2))), (b, a, (0, (1, 2)))):
            ax.add_patch(Rectangle((x - u / 2, y - v / 2), u, v, fill=False, ls=dash, lw=.6, ec="#7d8f98"))
        ax.plot([x - 6, x + 6], [y, y], color="k", lw=.7)
        ax.plot([x, x], [y - 6, y + 6], color="k", lw=.7)
        text(x - 20, y + 25.5, name, 12, weight="bold")
        d = np.array([np.cos(way[k]), np.sin(way[k])])
        arrow((x, y) - 24 * d, (x, y) - 8 * d, BLUE)
        text(*((x, y) - 28 * d), f"tilt {TILT_BY_ROW_DEG[k // 3]:.0f}°", 6, color=BLUE, ha="center")
        for s, label in ((1, "L"), (-1, "R")):
            arrow((x + s * 16, y + 3), (x + s * 8, y + 3), "#a03020", .7)
            text(x + s * 18.5, y + 3, label, 7, color="#a03020", ha="center", weight="bold")
    top = h - 8
    text(12, top, "Nine crosses for the arm. Print at 100% (Actual size).", 11, weight="bold")
    for i, line in enumerate((
            "Blue arrow: the hand points this way, tilted down by about the printed angle; 20 to 70 degrees all work.",
            "Red L: the last centimetre goes from right to left. Red R: from left to right. Stop on the cross and never go back.",
            "Touch with the tip edge of the finger that stays still when the jaw opens, on the side where the other finger meets it, at mid width.")):
        text(12, top - 5.5 - 3.6 * i, line, 7)
    low = 18.
    ax.add_patch(Rectangle((12, low), 100, 2.2, color="k"))
    for i in range(0, 101, 10):
        ax.plot([12 + i, 12 + i], [low - 1.5, low], color="k", lw=.6)
    text(12, low - 4, "This bar must measure 100 mm, give or take 1 mm. If not, print again.", 7)
    text(118, low + 1, f"Block, about {a:.0f} x {b:.0f} mm: long side ACROSS the page = dashes;\nlong side UP the page = dots.", 7)
    text(x0, 7, "▼  THIS EDGE TOWARDS THE ARM. Its turning axis is 300 mm from P5.  ▼", 9, ha="center", weight="bold")
    FigureCanvasPdf(fig).print_pdf(str(path), metadata=dict(CreationDate=None))


def blanks():
    return dict(sizes_mm={k: None for k, _ in K3}, slip=[dict(object=o, press_g=None, pull_g=None) for o in K5 for _ in range(3)],
                depth=[dict(material=m, range_m=d, ruler_mm=None, camera_mm=None, valid_percent=None) for m in K1 for d in RANGES_M])


def build(folder=OUT):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    files = {"checklist.html": checklist(), "sheets.html": sheets(), "measurements.json": json.dumps(blanks(), indent=1) + "\n"}
    for name, text in files.items():
        (folder / name).write_text(text)
    for paper in PAPER:
        crosses(folder / f"crosses-{paper}.pdf", paper)
    return [folder / n for n in files] + [folder / f"crosses-{p}.pdf" for p in PAPER]


if __name__ == "__main__":
    print(*build(*sys.argv[1:2]), sep="\n")
