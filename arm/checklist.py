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
import argparse
import html
import json
import os
from pathlib import Path
import pwd
import re

import numpy as np

from .bf.grid import GRID_LABELS, TILT_BY_ROW_DEG, grid_points_S, recommended_placement
from .kin import HERE
from .player import SIZES
from .predict import SEED, TRIES
from .setup import FREE_MM, FREE_PLATE_MM, FREE_UP_MM

OUT = HERE.parent / ".local" / "arm" / "owner"
WORK = Path(pwd.getpwuid(os.getuid()).pw_dir, "Desktop/robotics/claude/work")        # in the home folder of whoever makes the page, whatever $HOME says
HOME = f"{WORK}/integration"            # the checkout that the owner works in, whichever one makes the page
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
FORECAST_MIN = "20 minutes to an hour"      # one job for each object, all three side by side. The writer's took 14 to 18 minutes with one other job beside them, the separate checker's 12 to more than 50 on a busy queue
EDGE_MM = 80            # from the turning axis to the table's rear edge, arm/room.py: the foot of the base ends 75 mm behind the axis, and a clamp has to reach the wings
K1 = ("Plate, glazed", "Spoon, bare steel", "Drinking glass", "Wooden block or cardboard", "Dark cloth")
RANGES_M = (.30, .50, .80)

READY = (
    "A flat table, 720 mm deep and 1.3 m wide, 820 mm of free floor behind it. Two clamps that reach 60 mm in and stand at most 60 mm high, four bits of wood",
    "The arm, its power supply with a switch, its USB cable: both cables reach YOUR PLACE in the drawing. There a small table for them and the laptop. Tape, a ruler",
    "crosses-letter.pdf (or crosses-a4.pdf) printed at 100%, \"Actual size\", and sheets.html. The black bar must be 99 to 101 mm long",
    f"A bare wooden block of about {1e3 * SIZES['block'][0]:.0f} x {1e3 * SIZES['block'][1]:.0f} x {1e3 * SIZES['block'][2]:.0f} mm: no side of its base longer than 45 mm, 40 to 55 mm high",
    "A spoon with a thick handle, a plate 140 to 180 mm across, two strips of wood for its rack, a kitchen and a luggage scale, a phone on a stand, cards, a pencil",
)
STOP = (
    f"With torque on, everybody, you too, stays {FREE_MM} mm away from the turning axis, except when steps 8 to 11 ask for your hand, and NOBODY IS EVER BEHIND THE BASE. The arm can move while it only holds "
    f"its pose: a part that fails can swing the fingertip by up to RUNS in simulation, but not past those {FREE_MM} mm. When you leave it, even for a minute: arm power off AND its USB cable out",
    "Every motion begins with about 20 seconds in which the arm folds back over its own base, to weigh itself. A stop in that time drops it BACKWARDS over the rear edge of the table, in simulation up to DROPS mm behind the turning axis",
    "Any key stops the arm at once, as long as the window with the run is in front. A stop cuts the torque, and then the arm FALLS. Never have a hand, your face or glass under it. The program may stop a healthy arm "
    "too, in simulation NEEDLESS",
    "After any stop but your own key, do what the last line on the screen says. If that is \"Do not run it again\": power off, USB out, and only then show the agent the sentence. Then, power still off, feel the joint that it names: it must "
    "resist turning like its neighbours, its horn screw tight. Then step 5 must pass again. No start before that, not even if `python -m arm.run why` answers YES",
    "One stop is different: the program doubts a reading, beeps, and the arm holds still. STAY AWAY means that it is folded back over its base, or that nobody knows for certain where it is. "
    "Do not go to it. From YOUR PLACE press any key: it falls, perhaps BACKWARDS",
    "Only if the screen says THE ARM HOLDS STILL AND WAITS FOR YOU may a hand come. Look first, from YOUR PLACE: go to it only if the hand is in front of the base. If the arm is folded back or jumped, stay away and press any key. "
    "Else, within half a minute take hold of it, from its RIGHT side only, carry it, press any key: it falls into your hand. Both times, after LETSGO seconds or sooner, it lets go by itself",
    "If the screen says TORQUE MAY STILL BE ON, or the arm does something unexpected: switch off its power. It falls then too",
    "While the arm has power, never close the bridge's window or the laptop's lid, and never pull the USB cable. Nothing heavier than 0.5 kg in the jaw. Use only the commands on this page, never "
    "Simulo's own bridge from robot-sim: it has no guards",
)
STEPS = (
    ("Read the labels, then fix the base", "Arm unplugged. The drawing shows the base from above.", (
        "Before its power supply is switched on for the first time, read the labels of all seven servos and of the supply. Servos 1 to 3, the large ones: 3095, and 12 V or C002. Servos 4 to 7, the small ones: 3215, and 12 V, C018 or C047. The supply, "
        "beside OUTPUT: 12 V DC, 4 A or more. The same servos exist for 7.4 V (C001, C044, C046), look alike, and 12 V may destroy them. If a label says something else or cannot be read, the supply stays off: show an agent a photo",
        f"Stand the base flat on the table that the objects will lie on, nothing under it, its turning axis {EDGE_MM} mm (75 to 85) from the table's rear edge and in the middle of its width. The arm reaches forward, over the side with the 40 mm notch",
        "One clamp on each side wing, from the rear edge, only on its rear part: 24 to 47 mm behind the turning axis, 30 to 69 mm out from the middle. Wood under the pads. Further forward the turning link hits them. "
        "No paper goes under a corner, and the base does not rock",
        f"Nothing but the sheet and the object is nearer to the turning axis than {FREE_MM} mm on any side, BEHIND it too, and {FREE_UP_MM} mm up: no wall, screen, lamp, laptop, power supply, switch or loose cable. "
        "The arm's two cables leave to the right, taped flat")),
    ("Grip and sizes, arm still unplugged", "", (
        "Sheet K5 says how. Press with about 1 kg, three times each; the block and one other object at least",
        "Sheet K3: the block's three sizes, and those of the spoon and the plate if you will use them. Give the agent both sheets in step 9")),
    ("Get the laptop ready, and practise without the arm", "Charger in, lid open, automatic suspend off. Open two terminals of your own, not one inside Claude Code or an editor, and type into both:", (
        f"`cd {HOME} && source scripts/env.sh`",
        "`python -m arm.calibrate joints private/practice --mock` and `python -m arm.run rehearse --object block`. Their arm exists only in the computer. "
        "Press a key in the middle of the second one, to see a stop")),
    ("Before the USB cable goes in, every time", "Any other program on this laptop could move a plugged-in arm, past every guard here.", (
        "`python -m simq pause` stops the simulations. Wait until it says that the queue is at rest: running ones finish first, up to 2 hours",
        "Close every agent session, also those in editors and in other windows (in Claude Code type /exit). Then restart the laptop: what an agent started goes on without it",
        "Open two terminals, nothing else, and type the first line of step 3 into both. `python -m arm.run alone` must say that the cable may go in. Queue and agents stay off while it is in. "
        "Afterwards: arm power off, USB cable out, only then `python -m simq resume` and an agent")),
    ("Wake the arm up, torque off", "Only in steps 5 and 6 you stand BEHIND the base: left and right are yours, and nothing can move the arm. It falls where you let go.", (
        "USB cable in, power supply still off. `python -m arm.run setup` asks about the labels of step 1, finds the port, and asks whether the base is fixed and the space round it free. Only then switch the power on",
        "Terminal 1: `python -m arm.run bridge --owner-at-the-switch`. It shows a pairing code and stays open while you are there",
        "Terminal 2: `python -m arm.calibrate joints private/cal1 --owner-at-the-switch`. You turn each joint by hand, "
        "set the fingertips against a ruler, stand them on the bare table in four poses, and hold the arm straight out. It also says how long one reading takes: outside "
        "CYCLE ms per round the arm gets no torque",
        "If it says NOT PASSED, do this step once more with private/cal2, and from then on read cal2 wherever this page says cal1: each program ends with the next command. "
        "If it fails again: power off, USB out, and show the agent both joints.json. Change nothing in a servo")),
    ("Touch the crosses, torque off", "", (
        "Tape the sheet of crosses flat on all sides, its lower edge towards the arm, P5 300 mm in front of the turning axis. 3 cm and 10 degrees off do no harm, but afterwards it must not move",
        "`python -m arm.calibrate touch private/cal1 --owner-at-the-switch`: 18 touches. Touch with the tip edge of the finger that stays still when the jaw opens, on the side where the other finger "
        "meets it, at mid width. The hand points along the blue arrow. In the last centimetre only, L comes from the right, R from the left. Stop on the cross, never go back. "
        "q breaks off; the same command goes on there",
        "`python -m arm.fit private/cal1`. It says NOT done if touches are missing")),
    ("Film every motion from here on, stopped and failed ones too", "", (
        "Phone on its stand outside the red circle, landscape, 1080p, 30 pictures a second, its clock right to the second. Whole arm, object, goal and table edge in view, a ruler on the table; no people, screens or private things",
        "Each time: write the trial's id, which the program prints, on a card. Start the film, show the card, step back, then start the arm. Never hold the phone while the arm "
        "can move. Stop the film after the arm has stopped and the result is entered. Then wait twice the film's length",
        f"In the evening: copy the original files, not through a messenger, to {WORK}/films/real, each named by its id. Then `python -m film match`. "
        "Never hurry or repeat a trial for its film")),
    ("Slow motion in free air, 4 minutes", "The first time the arm moves by itself, with nothing near it. Only after steps 1 to 7, with the joint check of step 5 passed.", (
        "Close the browser and all other programs: a hitch of half a second cuts the torque, and the arm falls. If a command says that another program controls the arm, wait ten seconds and type it again. "
        "Laptop and you go back to YOUR PLACE",
        "`python -m arm.calibrate excite private/cal1 --owner-at-the-switch`. Torque is still off. Before you take the arm, look from YOUR PLACE: is anybody or anything behind the base? Never lean over the arm or walk round it to look. Then, from its right side, take it by the forearm, fingers out of the joints and the jaw, and bring it to the start pose, every joint a little to and fro, the jaw's cable not wound round the wrist. The screen says how, until THERE",
        "Hold it, press Enter: torque comes on, the arm holds itself, trembling by up to 3 degrees. Let go at once, step back: pushed, it may drop, and "
        "for LETGO seconds a part that fails can swing the hand by up to RUNS. To YOUR PLACE, one hand at the power switch",
        "Only from there: Enter starts the motion, once the screen says so. If a joint does not follow within LETGO seconds, the arm drops. Did nobody hold it? No second start until the lead engineer has read the log: power off, show it to the agent. "
        "First the arm weighs itself, as before every try: it folds back, hand to the left. An arm with twice the usual friction may not get through this, and can drop backwards",
        "If the hand goes on turning about its own length, press any key: its cable could wind up",
        "At the end it holds still. Take hold of it only if the screen asks for your hand, from its RIGHT side only, by the forearm as before. Then press any key. When it says STAY AWAY, stay away. `python -m arm.fit private/cal1` again: are block and spoon worth trying?")),
    ("The forecast that every try needs, FORECAST without the arm", "", (
        "Arm power off, USB cable out, `python -m simq resume`. Open an agent, give it sheets K5 and K3 and tell it \"cal1 is done, see private/cal1/fit.json\". It commits the forecast "
        "and tells you the file's name. Then step 4 again, USB in, power on, and the bridge as in step 5",)),
    ("First pick: the block", "Pencil a mark at the middle of each lower edge of the block. These four go on the two lines through the cross.", (
        "`python -m arm.run try --prediction arm/predictions/ID.json --object block --owner-at-the-switch`, with the file name that the agent gave you. It says which cross and which way round. Film as in step 7, look, start pose and key as in step 8",
        f"Afterwards answer the three questions; a failed try is a result too. {TRIES} tries. Each Enter gives the next one; you may stop after any of them (power off, USB out) and go on another day with the same command",
        "Read the result: `python -m arm.run score --prediction arm/predictions/ID.json` compares count and forecast")),
    ("The other two objects, with the same file", "", (
        "The plate first, but only if the block landed within 15 points of its forecast. If not, show the agent the score",
        f"Plate, {TRIES} tries, `--object plate`: in its rack (K3), eating side to the arm. Now keep {FREE_PLATE_MM} mm free all round and up, YOUR PLACE too",
        f"Spoon, {TRIES} tries, whatever the others did, `--object spoon`: handle up the page, bowl away from the arm, the middle of the handle on the cross. The arm feels for the table before it grips. The handle must be 5 mm thick or more")),
)
RACK = ("The rack for the arm's plate: two flat strips of wood, 100 mm long, 70 mm high and 8 mm thick, taped upright to the table across the page, their middle at the cross. The far one's inner face is 3 mm beyond the line through the cross, "
        "the near one stands as far in front of it as the plate is deep, plus 1.5 mm.")
def spoon():
    """What the sheet says of the arm's spoon. The other one is only a proposal: it is played without feeling for the table and then presses on it harder (arm/results/stand_in.json, and stand_in_12mm.json for a thinner handle), so somebody has to decide it"""
    p = json.loads((HERE / "results" / "stand_in.json").read_text())
    o, now = p["objects"]["spoon"], json.loads((HERE / "results" / "forecast.json").read_text())["objects"]["spoon"]
    a, b, h = (1e3 * x for x in o["size_m"])
    return (f"The arm's spoon: its handle must be 5 mm thick or more; at 3 mm the program refuses every place. In simulation such a spoon works in {now['worked']} of {now['of']} tries. Lay a wooden one beside it, "
            f"{a:.0f} mm long or more, its handle about {b:.0f} mm wide and {h:.0f} mm thick: there it works in {o['worked']} of {o['of']}, but only with another setting. Use it only if the lead engineer says so.")
CSS = """@page{size:letter;margin:9mm 10mm}
body{font:8.8pt/1.22 Helvetica,Arial,sans-serif;color:#172d3f;margin:0;max-width:195mm}
h1{font-size:16pt;margin:0 0 1mm}h2{font-size:10.6pt;margin:1mm 0 .1mm;break-after:avoid}p{margin:.1mm 0 .5mm}ul{list-style:none;margin:0;padding:0}
li{padding:.32mm 0 .32mm 6.5mm;position:relative;break-inside:avoid}li:before{content:"";position:absolute;left:0;top:1.3mm;width:3.2mm;height:3.2mm;border:.3mm solid #172d3f}
.together{break-inside:avoid}
.stop{border:.6mm solid #a03020;padding:1.2mm 2.5mm;margin:2mm 0;break-inside:avoid}.stop li{padding-left:4mm}.stop li:before{border:0;background:#a03020;width:1.6mm;height:1.6mm;top:1.9mm}
.plan{float:right;width:75mm;margin:0 0 .5mm 3mm;line-height:1.1}.plan svg{display:block;width:100%}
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


CHECK_MM = dict(RUNS=706, DROPS=472)        # what was seen at most on other simulated arms. RUNS: the separate check of 27 December 2026, arm 88010, all readings frozen .09 s after the torque. DROPS: pkg4-words01 and 02, whose place arm/results/words.json has taken since, and the separate check of 25 December 2026, chk5b-second


def runs_away():
    """How far the fingertip got from its goal, at most, in the simulated tries in which an encoder stood still (arm/watch.py, arm/room.py words, arm/shake.py, the separate checks), rounded up to 50 mm."""
    z, shaken = json.loads((HERE / "results" / "watch.json").read_text())["quiet"], json.loads((HERE / "results" / "shake.json").read_text())
    seen = [x["tip_mm"][1] for k, m in z.items() if k.startswith("encoder") for x in m.values()] + [x for k, x in said()["ran_mm"].items() if k.endswith("freezes")]
    seen += [x["fingertip_off_mm"][-1] for P in ("P 32", "P 16") for x in (*shaken[P]["now"].values(), *shaken[P]["stages"]["now"].values()) if isinstance(x, dict) and "fingertip_off_mm" in x]
    return f"{50 * int(np.ceil(max(*seen, CHECK_MM['RUNS']) / 50))} mm"


def needless():
    """How often a rule stopped a healthy simulated arm (arm/watch.py, "now"): ordinary arms, their servos as others have measured them. Also where a servo really pushed harder than the limit: the weakest large servos that are
    plausible do that when the arm reaches out, with nothing in its way"""
    own = json.loads((HERE / "results" / "good.json").read_text())["good"]["ordinary"]
    n = lambda k: sum(x[k] for x in own.values())
    return f"in {n('needless') + n('hit')} of {n('tries')} tries"


def filled(text):
    """The words in capitals that stand for a number"""
    from . import run
    from .robot import Limits
    for word, get in (("RUNS", runs_away), ("NEEDLESS", needless), ("DROPS", lambda: f"{drops()}"), ("LETSGO", lambda: f"{run.WAITS_S:.0f}"), ("LETGO", lambda: f"{run.LET_GO_S:.0f}"),
                      ("CYCLE", lambda: "{:.0f} to {:.0f}".format(*(1e3 * x for x in Limits.cycle_s))), ("FORECAST", lambda: FORECAST_MIN)):
        text = re.sub(rf"\b{word}\b", lambda _: get(), text) if re.search(rf"\b{word}\b", text) else text
    return text


def room():
    return json.loads((HERE / "results" / "room.json").read_text())


def said():
    """What the screen said to an arm that held still in doubt, and where the arm was (arm/room.py, words)"""
    return json.loads((HERE / "results" / "words.json").read_text())


def drops():
    """mm behind the turning axis to which a simulated arm fell at most, in all sweeps"""
    return 10 * int(np.ceil(max(falls_back()[0], CHECK_MM["DROPS"], *(x["falls_mm"] or 0 for x in said()["orders"].values())) / 10))


def falls_back():
    """(behind the turning axis, to a side, in a straight line) mm to which any part of a simulated arm came at most, when it was stopped or one of its encoders froze while it was folded back. Its jaw was empty, as it is on the page."""
    z = room()
    worst = [x["worst"] for k, x in z["falls"].items() if "in the jaw" not in k] + [x[k] for x in z["away"].values() for k in ("with_torque", "falling")]
    return tuple(max(w[k] for w in worst) for k in ("behind", "aside", "straight"))


def plan():
    """The table from above, the front up, in mm from the turning axis: what must be free, where the arm can fall, where the owner stands"""
    f, e, (_, side, far), red, ink = FREE_MM, EDGE_MM, falls_back(), "#a03020", "#172d3f"
    far = max(far, drops())
    low = round((far ** 2 - side ** 2) ** .5)
    text = lambda x, y, *lines, color=ink, size=54, more="": "".join(f'<text x="{x}" y="{y + 1.08 * size * i:.0f}" font-size="{size}" fill="{color}" text-anchor="middle" {more}>{html.escape(s)}</text>' for i, s in enumerate(lines))
    rect = lambda x, y, w, h, fill, line=ink: f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill}" stroke="{line}" stroke-width="5"/>'
    line = lambda a, b, c, d, color: f'<path d="M{a} {b}L{c} {d}" stroke="{color}" stroke-width="6"/>' + "".join(f'<circle cx="{x}" cy="{y}" r="11" fill="{color}"/>' for x, y in ((a, b), (c, d)))
    bold = 'font-weight="bold"'
    return (f'<div class="plan"><svg xmlns="http://www.w3.org/2000/svg" viewBox="-660 -660 1690 1320" font-family="Helvetica,Arial,sans-serif">'
            + rect(-650, e - 720, 1300, 720, "#eef3f2") + f'<circle r="{f}" fill="#f3cfc6" fill-opacity=".5" stroke="{red}" stroke-width="8"/>'
            + f'<path d="M{-side} {e}V{low}A{far} {far} 0 0 0 {side} {low}V{e}Z" fill="{red}" fill-opacity=".3"/>'
            + rect(-108, -440, 216, 279, "#fff") + text(0, -375, "crosses", size=50)
            + f'<path d="M-20 -45H-69V56H-49L-36 62V75H-28V81H28V75H36V62L49 56H69V-45H20V-25H-20Z" fill="#7d8f98" stroke="{ink}" stroke-width="4"/>' + rect(-66, 28, 32, 72, ink) + rect(34, 28, 32, 72, ink)
            + f'<path d="M0 0V-246" stroke="{ink}" stroke-width="30" stroke-linecap="round" opacity=".6"/><circle r="15" fill="#fff" stroke="{ink}" stroke-width="7"/>'
            + line(0, 0, -.9 * f, -round(f * (1 - .81) ** .5), red) + text(-400, -205, str(f), color=red, size=64, more=bold + ' transform="rotate(26 -400 -205)"')
            + line(-270, 0, -270, e, ink) + text(-325, 60, str(e)) + text(225, -60, "clamps") + text(440, 60, "table's rear edge", size=46)
            + text(0, 215, "stopped too early,", "the arm falls", "back to here", size=50) + text(0, 510, "NOBODY AND", "NOTHING HERE", color=red, size=52, more=bold)
            + rect(690, -560, 325, 330, "#e8f3ef") + text(852, -490, "YOUR PLACE", size=48, more=bold) + text(852, -425, "laptop", "switch", "power supply", size=48)
            + '</svg><small>From above, in millimetres. The dot is the turning axis: the whole arm turns round it on its base. Inside the red circle: only sheet and object.</small></div>')


def forecast():
    """One sentence for the foot of the page: what the simulator expects now, and how it was made."""
    p = json.loads((HERE / "results" / "forecast.json").read_text())
    if p["seed"] != SEED:
        return "The forecast for an arm that nobody has calibrated is being made anew, with places and arms that were not used for tuning."
    each = [f"{k} {o['worked']} of {o['of']}" + (f" ({o['different_places']} different places, repeated)" if o["different_places"] < TRIES else "") for k, o in sorted(p["objects"].items(), key=lambda x: -x[1]["worked"])]
    return ("In simulation, over 20 imagined arms with errors that are guesses until step 6: " + ", ".join(each) +
            ". The program was not tuned on these tries.")


def checklist():
    items = lambda rows: "<ul>" + "".join(f"<li>{words(i)}</li>" for i in rows) + "</ul>"
    out = "<h1>Real arm: what only you can do</h1><p>In this order. Leave a reading empty if you do not know it.</p>"
    out += f'<div class="stop"><b>Stop, and what falls</b>{items(map(filled, STOP))}</div>{plan()}<h2>Have ready</h2>{items(READY)}'
    for n, (title, lead, rows) in enumerate(STEPS, 1):
        rows, title = [filled(r) for r in rows], filled(title)
        out += f'<div class="together"><h2>{n}. {html.escape(title)}</h2>{f"<p>{words(lead)}</p>" if lead else ""}{items(rows[:1])}</div>{items(rows[1:])}'
    out += "<p><small>A try counts as success when the object was lifted 2 cm, rests within 2 cm of its goal and stands or lies as before, jaws off. " + forecast() + " On any day, without the arm: sheet K1, camera depth against a ruler.</small></p>"
    return page("Real arm checklist", out)


def sheets():
    k3 = "<section><h1>K3 Sizes</h1><p>Millimetres. Measure twice. The first three rows before the first pick, those of the arm's spoon and plate if you will use them, the rest on any day. "
    k3 += "The small plate stands upright in the rack. The plate you eat from is another one, for the home robot. One mug, one of each.</p>" + table(
        ("Measure", "First", "Again"), [(t, "", "") for _, t in K3]) + f"<p>{RACK}</p><p>{spoon()}</p></section>"
    k5 = ("<section><h1>K5 Grip and slip, bare finger</h1><p>The arm's power is off. Object on the kitchen scale, held still. Press the finger that stays still when the jaw opens down on it, with its inner face as it is: "
          "no tape, pads or glue. Pull it sideways with the luggage scale. Both readings at the moment it slides, in grams.</p>") + table(
        ("Object", "Try", "Press, g", "Pull, g", "Surface, notes"), [(o, n, "", "", "") for o in K5 for n in (1, 2, 3)]) + "</section>"
    k1 = "<section><h1>K1 Camera depth</h1><p>On any day; the arm is not needed. Camera on a tripod. Ruler from the left lens to the nearest point of the material, millimetres. Median depth over the material.</p>" + table(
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
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?", type=Path, default=OUT)
    print(*build(ap.parse_args().folder), sep="\n")
