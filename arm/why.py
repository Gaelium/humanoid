"""What a log says about why the arm stopped. For the agent who is shown the sentence after a stop.

    python -m arm.run why [LOG]     a log, a folder of logs or a trial's id. Without one: the newest log under private

Reads files only: no port, no bridge, no torque. It lists the likely causes from the most to the least harmless and says of each whether the log fits it. A log holds what the servos said and what they were
told, no more, so two causes that look alike there are named together. A horn that slips and gears that are stripped can end in any stop that speaks of a push or of a joint that lags or stands still, and hide in it. So
after such a stop the answer to "another start?" is always no: first the check by hand, then the joint check with the torque off. The same rules were tried on simulated arms with a known cause (arm/firm.py known, arm/results/firm.json); no real arm has ever stopped yet.
"""
from functools import lru_cache
import json
from pathlib import Path
import re

import numpy as np

from rig import api, record
from . import kin as K, robot, run, trial
from .bf.servo_log import ticks_to_rad

PRIVATE = K.HERE.parent / "private"
LAST_S = 2.
FOLLOWS = robot.SWUNG * 651.9           # ticks to and fro within a second, from which on a joint has followed its goal
STILL = 2                               # ticks between which the last digit of a joint at rest may flicker
SPEED = trial.link.BRIDGE["speed"] / 651.9        # rad/s that the bridge allows a servo
JUMP = .04                              # rad that a reading may move beyond that from one reading to the next
CALM = 72                               # ticks that a goal at rest goes to and fro by the trembling at its widest. A log that also holds the command shows whether that rested
REST = .010                             # rad within which a command at rest stays for 0.4 s
ODD = (.62, 1.6)                        # loads over lags, both against the arm's weight, by the model. The program itself goes on between 0.6 and 1.7
UNSURE = "the arm was hardly ever at rest under a load, so the log does not say"
APART = .08                             # share of full scale by which a load reading may miss what its lag or the arm's weight asks for
BY_HAND = "Power off, one hand under the arm. Turn the joint that is named slowly from end to end, then its neighbours: it must resist turning as they do, evenly all the way, and its horn screw must be tight. A joint that turns more easily than its neighbours, or that clicks, slips or catches, is broken"
FIRST = "first the check by hand with the power off (the joint that is named resists turning like its neighbours, and its horn screw is tight), then the joint check of step 5 of the page, torque off"
HIDES = ("follow", "lying", "limits", "stuck", "frozen", "load")        # rules behind whose stop a slipped horn or stripped gears can hide
LIMP = .3                               # a joint that is well behind its goal and pushes with less than this share of what its lag asks for
CAUSES = {                              # from the most to the least harmless: what it is, what the owner can check with the power off
    "held": ("somebody held, pushed or lifted the arm, or it stood against something (the table, an object, its own cable). Nothing is broken",
             "Was a hand on it, or still on it? Is there anything within its reach, or a cable that pulls? " + BY_HAND),
    "scale": ("the load readings do not fit: another scale than the program believes, or readings that are dead or stand still. The arm itself is well, but no load stop can be trusted",
              "Nothing to check by hand: it is a matter of numbers. Say whether something hung on the arm or lay in its jaw while it weighed itself, and whether a servo was changed"),
    "cable": ("a plug or a cable between the servos, or their supply", "Each plug at the servos and at the adapter: seated to the end, no bare or squeezed wire, none pulled tight when a joint is at its end. The supply's plug, and its 12 V label"),
    "encoder": ("the encoder of one servo stands still", BY_HAND + ". The encoder itself cannot be seen, only read: step 5 of the page, torque off, shows whether its number moves"),
    "horn": ("a horn, or the magnet of an encoder, slipped on its shaft: the joint is no longer where its number says", "The screw of that joint's horn: tight? Hold the servo and turn the joint: no click, no play, no fresh mark where the horn meets the shaft"),
    "slide": ("a horn slides slowly on its shaft: no number jumps, but the joint comes to stand somewhere else than its number says", "Draw a thin line across horn and shaft of the joint that is named and pull at the joint by hand, power off: the line must not break. The screw must be tight"),
    "gears": ("the gears of a servo are stripped, or slip under load: its joint goes limp while its number still reads right", BY_HAND),
    "servo": ("a whole servo is dead or was reset", "Does that servo smell, or is it hotter than the others? Its plug and the plug of the one before it"),
}
OTHERS = {                              # rule or reason: what it is, what to check, may the arm be started again
    "thermometer": ("the thermometer of a servo is dead. The servo may work well, but nobody would see it grow hot", "Is that servo warmer than the others? Its plug", "no: the next start ends the same way until that servo is changed"),
    "temperature": ("a servo grew hot", "Let it cool for half an hour. Does its joint rub, or does a cable pull at it?", "no: let it cool, and " + FIRST + ". A servo that turns against its own broken gears grows hot too"),
    "volts": ("the supply sagged", "The supply's plug, its label (12 V, 4 A or more, as the maker of the arm lists it), and that nothing else hangs on it", "no: first the plug and the label of the supply. A servo that is jammed or broken pulls a supply down too, so " + FIRST),
    "late": ("the program, the laptop or the connection was late. The arm is well", "Other programs open on the laptop? Charger in, lid open, suspend off?", "yes, after a restart of the laptop with nothing else open"),
    "program": ("the program itself broke off, or refused to go on. The arm is well as far as the log goes", "Nothing", "no: an agent reads the sentence first and finds out why"),
    "command": ("the program asked for something impossible. The arm is well", "Nothing", "no: this is a fault of the program, and the next start may repeat it"),
}
SAME = dict(overtemp="temperature", low_voltage="volts", deadman="late", disconnect="late", internal="program", overload="load", bus_hang="cable", bus_error="cable", servo_restart="settings", lost_messages="silent", joint_limit="limits")
SAID = (("did not follow the trembling", "frozen"), ("nothing could tremble", "frozen"), ("reads the same place while its goal goes to and fro", "frozen"), ("has read the same place for", "frozen"), ("not gone along with its goal", "frozen"), ("runs away from its goal", "frozen"), ("reads the same place while its goal (moved|goes away)", "stuck"), ("read the same place from the start on", "unread"),
        ("is as far behind its goal", "lying"), ("rad behind its goal", "follow"), ("has weighed itself", "weighed"), ("no load reading has changed", "same"), ("the load reading of servo", "same"), ("colder than", "thermometer"), (r"servos \[.*\] silent", "silent"),
        ("it restarted, or another program", "settings"), (r"^servo \d at load ", "load"), ("^supply at ", "volts"), ("^no command for ", "late"), ("computer slept for ", "late"), ("^command: ", "command"), ("^reading: ", "limits"), ("^at power-on: ", "limits"), ("^stop key", "key"))
#   patterns for what stands behind the reason ("joint_limit: ..."). "unread" is no rule of arm/robot.py: arm.run.guide says it, before there is any torque


@lru_cache(maxsize=2)
def model(jaw):
    kin = trial.kinematics(jaw)
    m, full = kin.model, K.servos()
    return kin, np.array([m.actuator_gainprm[m.actuator(n).id, 0] / full[n] for n in K.JOINTS]), np.array([full[n] for n in K.JOINTS])


def judge(rows):
    """The rows of a robot-run/1 log -> what stopped it, numbers for each joint, which causes fit"""
    head, end = rows[0], rows[-1] if rows[-1]["kind"] == "end" else {}
    maps, tag = head["robot"]["mapping"], robot.TAG
    ids = [m["servoId"] for m in maps]
    stop = next((r for r in reversed(rows) if r["kind"] == "event" and r["name"] == "stop"), {})
    first = next((r for r in rows if r["kind"] == "event" and r["name"] == "holding still"), {})
    sentence = end.get("sentence") or (": ".join((stop["reason"], stop["detail"])) if stop else None)
    rule = end.get("rule") or named_by(sentence, end.get("stop") or stop.get("reason"))
    if rule == "key" and first:
        rule = named_by(first.get("detail"), first.get("reason"))
    reads = [r for r in rows if r["kind"] == "read"]
    seen, late = samples(rows), next((r["rows"] for r in rows if r["kind"] == "event" and r["name"] == run.AFTER), [])
    out = dict(source=head["source"], trial=head.get("trial"), started_at=head.get("started_at"), commit=head.get("commit"), sentence=sentence, rule=rule, finished=bool(end), again=end.get("again"), P={}, shaken=[],
               stage=end.get("stage") or (seen[-1]["phase"] if seen else None), servos=named_servos(sentence, ids), joints=[], fits=[], possible=[], because={}, on_s=None, silent=sum(not r["fresh"] for r in reads), readings=len(reads),
               weighed=next((r["scales"] for r in reversed(rows) if r["kind"] == "event" and r["name"] == "weighed"), {}))
    if out["stage"] in ("go", "holding still") and seen:
        out["stage"] = "after the motion" if late or end.get("stop") == "done" else "the motion, " + next((s["phase"] for s in reversed(seen) if s["phase"] != "holding still"), "phase unknown")
    if seen:
        # The rule that spoke decides where to look. After one that only holds the arm still, the last seconds show the wait.
        until = first["t"] + .3 if first and named_by(first.get("detail"), None) == rule and not late else seen[-1]["t"]
        out["on_s"] = round(until - seen[0]["t"], 1)
        measure(out, head, [s for s in seen if s["t"] <= until], ids)
    think(out)
    return out


def samples(rows):
    """Every whole reading with torque on, beside the goals it was to follow: in ticks, servo by servo"""
    out, goal, tag = [], None, robot.TAG
    for r in rows:
        if r["kind"] == "cmd" and r.get("raw"):
            goal = r
        elif r["kind"] == "read" and goal and r["fresh"] and r.get("raw"):
            out.append(dict(t=r["t"], goal=goal["raw"], ask=goal["q"][tag], phase=goal["phase"], raw=r["raw"], load=[*r["load"][robot.TAG], r["jaw_load"][robot.TAG]], temp_c=r["temp_c"][robot.TAG]))
        elif r["kind"] == "event" and r["name"] == run.AFTER:
            out += [dict(x, ask=goal["q"][tag] if goal else [0.] * 6, phase="hold") for x in r["rows"]]
    return out


def named_by(sentence, reason):
    """The rule behind a sentence of the program: what it says itself, without the reason in front and without what came on top (that the torque-off failed, or why the arm held still before)"""
    text = re.sub(r"^[a-z_]+: ", "", sentence or "", count=1) if (sentence or "").split(":")[0] in (*api.STOPS, "bad_reading") else sentence or ""
    text = re.split(r";? ?torque off: |, while the arm held still because ", text)[0]
    return next((rule for words, rule in SAID if re.search(words, text)), SAME.get(reason, {"owner_key": "key", "done": "key"}.get(reason)))


def named_servos(sentence, ids):
    """Servos that the sentence names"""
    text = re.sub(r"torque off:.*", "", sentence or "")
    found = [int(x) for x in re.findall(r"servo (\d)", text)] + [int(x) for group in re.findall(r"servos \[([\d, ]+)\]", text) for x in group.split(",")]
    found += [int(x) for x in re.findall(r"\band (\d)\b", text) if "servo" in text]
    return [i for i in ids if i in found]


def measure(out, head, seen, ids):
    maps, (kin, stiff, full) = head["robot"]["mapping"], model(head["robot"]["name"].split("-")[2])
    loop = head.get("loop")                         # since 25 December 2026: the P value of every servo, and with it how hard it pushes for its lag
    if loop:
        out["P"] = {int(i): x[0] for i, x in loop.items()}
        stiff = trial.link.DUTY * np.array([out["P"][i] for i in ids[:6]])
    turn = lambda k: np.array([[float(ticks_to_rad(x, m)) for x, m in zip(s[k], maps)] for s in seen])
    t, ticks, asked, load, ask = (np.array([s[k] for s in seen]) for k in ("t", "raw", "goal", "load", "ask"))
    at, goal = turn("raw"), turn("goal")
    behind = goal - at
    lag = np.c_[stiff * behind[:, :6], np.full(len(t), np.nan)]
    last = t >= t[-1] - LAST_S
    some = np.unique(np.r_[np.linspace(0, len(t) - 1, 60).astype(int), np.flatnonzero(last)[::6], len(t) - 1])          # the weight changes slowly
    weights = np.array([kin.gravity(at[n, :6]) / full for n in some])
    weight = np.c_[np.array([np.interp(np.arange(len(t)), some, w) for w in weights.T]).T, np.full(len(t), np.nan)]
    # Where no goal has moved for 0.4 s but for the trembling, the lag comes from the load alone. Both against the arm's weight, over the log without its last seconds
    slow = np.array([np.ptp(asked[n, :6], axis=0).max() < CALM and np.ptp(ask[n], axis=0).max() < REST for x in t for n in [(t <= x) & (t > x - .4)]])
    calm = slow & (t > t[0] + .4) & (t < t[-1] - LAST_S)
    if calm.sum() >= 50:
        slope = lambda x: float((x[calm, :6] * weight[calm, :6]).sum() / (weight[calm, :6] ** 2).sum())
        out["load_per_weight"], out["lag_per_weight"] = slope(load), slope(lag)
    # What a servo pushes with is its gain times its lag, whoever pushes against it: means of half a second, so that the trembling drops out
    parts = [np.flatnonzero(slow & (t >= a) & (t < a + .5)) for a in np.arange(t[0], t[-1], .5)]
    parts = [(load[n, :6].mean(0), lag[n, :6].mean(0)) for n in parts if len(n) >= 6]
    if parts and sum((g ** 2).sum() for _, g in parts) > .1 ** 2:
        out["load_per_lag"] = float(sum((f * g).sum() for f, g in parts) / sum((g ** 2).sum() for _, g in parts))
    # The trembling, joint by joint: what was asked of it and what came of it, in the last second and at the most in any second of the hold
    began = [n for n, s in enumerate(seen) if s["phase"] == "hold" and s["t"] < seen[0]["t"] + 60.]
    if len(began) > 8 and t[began[-1]] - t[began[0]] > 1.5:
        b = np.array(began)
        ends = [x for x in np.arange(t[b[-1]], t[b[0]] + 1., -.25)] or [t[b[-1]]]
        parts = [b[(t[b] <= x) & (t[b] > x - 1.)] for x in ends]
        parts = [n for n in parts if len(n) >= 6]
        if parts:
            wide = lambda x, k: [int(np.ptp(x[n, k])) for n in parts]
            out["shaken"] = [dict(servo=ids[k], first=wide(asked, k)[-1], asked=wide(asked, k)[0], went=wide(ticks, k)[0], most=max(wide(ticks, k)), load=float(np.ptp(load[parts[0], k])), push=float(load[parts[0], k].mean())) for k in range(6)]
    for k, i in enumerate(ids):
        away = np.flatnonzero(np.abs(ticks[:, k] - ticks[-1, k]) > STILL)
        n0 = away[-1] + 1 if len(away) else 0
        far = np.abs(np.diff(ticks[:, k])) / 651.9 - SPEED * np.diff(t) - JUMP if len(t) > 1 else np.zeros(1)
        n = int(np.argmax(far))
        cold = np.flatnonzero(np.array([s["temp_c"][k] for s in seen]) < robot.Limits.min_temp_c)
        w = np.flatnonzero(last)
        out["joints"].append(dict(
            servo=i, joint=[*K.JOINTS, "jaw"][k].removesuffix("_joint").replace("_", " "), goal_deg=float(np.degrees(np.ptp(goal[last, k]))), went_deg=float(np.degrees(np.ptp(at[last, k]))),
            behind_deg=float(np.degrees(behind[w[np.argmax(np.abs(behind[last, k]))], k])), ticks=int(np.ptp(ticks[t >= t[-1] - 1., k])), asked=int(np.ptp(asked[t >= t[-1] - 1., k])), lately=int(np.ptp(ticks[t >= t[-1] - .7, k])), jumps=jumps(t[t >= t[-1] - 1.6], ticks[t >= t[-1] - 1.6, k]), still_s=float(t[-1] - t[n0]), goal_since=int(np.ptp(asked[n0:, k])), friction=float((robot.Limits.grows[1] + robot.Limits.grows[2] * abs(weight[-1, k])) / stiff[k] * 651.9) if k < 6 and loop else 6.,
            dead=bool(len(cold) > 2 and np.ptp(ticks[cold, k]) == 0 and t[cold[-1]] - t[cold[0]] > .2), load=float(load[last, k].mean()), peak=float(load[w[np.argmax(np.abs(load[last, k]))], k]),
            lag_peak=float(lag[-12:, k][np.argmax(np.abs(lag[-12:, k]))]) if k < 6 else None, lag_asks=float(lag[last, k].mean()) if k < 6 and np.ptp(asked[last, k]) < CALM and np.ptp(ask[last, k]) < REST else None, weight_asks=float(weight[last, k].mean()) if k < 6 else None, same_load=bool(np.ptp(load[-12:, k]) == 0. and len(t) >= 12), temp_c=float(seen[-1]["temp_c"][k]),
            jumped_deg=float(np.degrees(np.ptp(ticks[n:n + 2, k]) / 651.9)) if far[n] > 0. else 0., jumped_s=float(t[-1] - t[n + 1]) if far[n] > 0. else None))


def jumps(t, ticks):
    """Ticks by which the last digits jump from one reading to the next, as those of an encoder that froze may, or 0. A joint that moves, however little, goes on from where it was. As in robot.ArmRobot._alike"""
    if len(t) < 8 or np.ptp(ticks) < 2:
        return 0
    y = ticks - np.polyval(np.polyfit(t, ticks, 1), t)
    return int(np.ptp(ticks)) if (np.diff(y) ** 2).sum() > robot.Limits.alike[4] * (y ** 2).sum() else 0


def limp_(x):
    """Far behind its goal and hardly any load: nothing pushes there, so gears or horn may turn empty. Only where the goal rests: a joint on its way lags without a load"""
    return x["lag_asks"] is not None and abs(x["lag_asks"]) > .25 and x["load"] * np.sign(x["lag_asks"]) < LIMP * abs(x["lag_asks"])


def of_(ids):
    return ("servo " if len(ids) == 1 else "servos ") + run.in_a_row(ids)


def think(out):
    """Which causes fit, which the log neither supports nor excludes, and what speaks for or against each"""
    rule, js, named = out["rule"], out["joints"], out["servos"]
    fits, possible, why = out["fits"], out["possible"], out["because"]
    hand = out["stage"] in ("hold", "after the motion") or out["stage"] == "to start" and (out["on_s"] or 0.) < 20.         # the owner's hand is, or was a moment ago, at the arm
    say = lambda k, where, text: (where.append(k) if where is not None and k not in fits + possible else None, why.setdefault(k, []).append(text))
    j = {x["servo"]: x for x in js}
    six = js[:6]
    if rule in OTHERS:
        fits.append(rule)
    jumped = [x for x in six if x["jumped_deg"] and x["jumped_s"] < 6.]
    stands = [x for x in six if x["still_s"] >= .25 and x["goal_since"] > max(6, x["friction"])]
    limp = [x["servo"] for x in six if limp_(x)]
    out["limp"], out["jumped"], out["stood"] = limp, [x["servo"] for x in jumped], [x["servo"] for x in stands if x["still_s"] > 1.2]
    rests = [x for x in six if x["lag_asks"] is not None]
    pushed = [x for x in rests if abs(x["load"] - x["weight_asks"]) > APART and abs(x["load"] - x["lag_asks"]) < max(APART, .35 * abs(x["load"]))]
    of, by = out.get("load_per_weight"), out.get("lag_per_weight")
    ratio = of / by if of is not None and abs(by) > .1 else None              # a push, or a hand that carries the arm, shows in both alike
    odd = ratio is not None and not ODD[0] < ratio < ODD[1]
    if of is None:                                  # a short log. The lag of a joint that moves or trembles is no load and hides one, so only loads that are too large can be told
        ratio = out.get("load_per_lag")
        odd = ratio is not None and ratio > ODD[1]
    odd = odd and (ratio > 1. or rule not in ("load", "frozen", "stuck"))      # loads that read too small stop nobody for a push
    earlier = f"earlier in this log the loads were {of:.1f} times what the arm's weight asks for, and the lags {by:.1f} times" if of is not None else f"the loads are {ratio:.1f} times what the lags ask for" if odd else UNSURE
    if of is not None and not odd and not .7 < of < 1.4:
        why["held"] = [f"earlier in this log the loads and the lags were both {of:.1f} times what the arm's weight asks for: something carried the arm or hung on it"]
    # cable
    if rule == "silent":
        chain = named and named == list(range(named[0], 8))
        say("cable", fits, f"{of_(named)} did not answer" + (f": all from servo {named[0]} to the end of the chain, so look first at the cable " + (f"between servos {named[0] - 1} and {named[0]}" if named[0] > 1 else "from the adapter to servo 1, and at the supply") if chain and len(named) > 1 else ""))
        say("servo", possible, "a servo that died says nothing either")
    elif rule == "settings":
        say("cable", fits, f"{of_(named)} forgot its settings, as after a moment without supply: a loose plug or a sagging supply does that")
        say("servo", possible, "a servo that resets itself for another reason looks the same")
    elif rule == "cable":
        say("cable", fits, "the driver could not read or write the bus")
    else:
        say("cable", None, f"{out['silent']} of {out['readings']} readings were not whole" if out["silent"] else "every servo answered every time")
    # whole servo
    dead = [x["servo"] for x in js if x["dead"] or x["temp_c"] < robot.Limits.min_temp_c and x["servo"] in named and rule in ("frozen", "stuck", "follow", "lying")]
    if dead:
        say("servo", fits, f"{of_(dead)}: 0 C and a place that never changes, both at once")
    # jump: a horn, a magnet or an encoder that skips
    if jumped:
        x = max(jumped, key=lambda x: x["jumped_deg"])
        say("horn", fits, f"the reading of servo {x['servo']} jumped by {x['jumped_deg']:.0f} degrees from one reading to the next, {x['jumped_s']:.1f} s before the stop. No servo and hardly a hand turns that fast")
        say("encoder", possible, "an encoder that skips would jump too")
    # still
    if "nothing could tremble" in (out["sentence"] or ""):
        say("scale", fits if odd else possible, earlier + (": the readings are too large, and the program took the arm's own weight for a push" if odd else ""))
        rigid = [i for i in named if j[i]["still_s"] > 1.5]
        say("encoder", fits if rigid else None, f"{of_(rigid)} read the same place to the last digits all the while: its encoder may have stopped, and then its servo pushes the joint off its place" if rigid else "nothing trembled, so the log does not say")
        say("held", possible if odd else fits, f"{of_(named)} pushed all the time, so something leaned on the arm or held it")
    elif "runs away from its goal" in (out["sentence"] or ""):
        say("encoder", fits, f"the number of {of_(named)} went one way while its motor pushed the other way: an encoder whose number creeps by itself looks like that, and its servo turns the joint away meanwhile")
        say("held", fits if hand else possible, "a hand or a weight that pushes the joint off its place looks the same" + (", and a hand is expected at the arm at this stage" if hand else ""))
        why.setdefault("encoder", []).append("the joint had not followed the trembling even once since the torque came on")
    elif rule in ("frozen", "stuck") and not dead and not jumped:
        who = named or [x["servo"] for x in stands]
        # A joint that never followed far enough, but whose number still changes at the end, and not by jumps. Only at the start: later on it may have moved until the moment in which its encoder froze
        shaken = "did not follow" in (out["sentence"] or "") or out["stage"] == "hold" and "goes to and fro" in (out["sentence"] or "")
        moves = lambda x: shaken and x["lately"] >= 2 and not x["jumps"]
        # The sentence names one joint, the one that stood still the longest. Did the others really follow, and how far? Of healthy ones at least one goes further than 0.4 of the way, also at twice the bench's friction and P 16
        others = [x for x in six if x["servo"] not in who and x["asked"] > max(6, x["friction"])]
        stiff = [x["servo"] for x in others if x["ticks"] <= FOLLOWS]
        most, share = len(stiff) > .5 * len(others), max((x["ticks"] / x["asked"] for x in others), default=1.)
        poor = f". None of the others went further than {share:.0%} of the way that they were asked: an arm that is stiff all over looks like that" if share < .4 else ""
        if who and all(i in j and moves(j[i]) for i in who):
            say("held", fits, "; ".join(f"servo {i} did move a little in the last second, by {j[i]['ticks'] / 11.4:.1f} degrees" for i in who) + ": its encoder is alive, and a hand, friction or a weak servo kept it back" + poor)
            say("encoder", possible, "an encoder that stands still may flicker in its last digit")
        elif len(who) == 1:
            text = (f"the last digits of servo {who[0]} went on jumping, but not as its goal went: an encoder that froze does that" if "not gone along" in (out["sentence"] or "") or js and j[who[0]]["jumps"] >= 4 else
                    f"servo {who[0]} read the same place for longer than a healthy joint does" if "has read the same place" in (out["sentence"] or "") else f"servo {who[0]} stood still for the last {j[who[0]]['still_s']:.1f} s while its goal moved" if js else f"servo {who[0]} stood still while its goal moved")
            along = [x["servo"] for x in others if x["servo"] not in stiff]
            text += (f". {of_(along).capitalize()} followed" + (", but not far" if poor else "") if along else "") + (f"{',' if along else '. But'} {of_(stiff)} hardly moved either, by {max(j[i]['ticks'] for i in stiff) / 11.4:.1f} degrees at most" if stiff else "") if others else ". The goals of the others rested, so the log does not say whether they follow" if js else ". The log holds no readings, so it does not say whether the others followed"
            say("encoder", possible if most else fits, text + (". One encoder that fails does not hold the others back" if most else ""))
            say("held", fits if hand or pushed or most or poor else possible, "a joint that is held fast or jammed reads the same" + (", and a hand is expected at the arm at this stage" if hand else "") +
                (f". {of_(sorted(who + stiff)).capitalize()} stood still or nearly so, all at once: an arm that is held, or stiff all over, looks like that" if most else poor))
        else:
            say("held", fits, f"{of_(who)} stood still together: a hand or an obstacle does that, two encoders hardly fail at once")
            say("encoder", possible, "one of them may have an encoder that stands still while a hand held the others")
        if "did not follow" in (out["sentence"] or "") or out["stage"] == "hold" and "nothing could" not in (out["sentence"] or ""):
            why["held"].append(f"If nobody held it: no series of further starts. Look at the table ASKED AND MOVED. Before it gave up the program had made the trembling as wide as it may, up to {np.degrees(robot.Limits.widest):.0f} degrees to "
                               "either side, and in simulation, with the friction and play that others have measured on such servos, that was enough for every joint (arm/results/shake.json). Several joints that moved a little, and more as they were asked for more, mean an arm stiffer than any of those. One that stood still while the "
                               "others went along means that joint: encoder, horn or gears. A wider trembling (Limits.grows and widest in arm/robot.py) is the lead's decision and makes the forecast out of date")
            why.setdefault("encoder", []).append("each joint had shown its reading by hand just before the torque came on, so an encoder must have failed within seconds")
    if rule in ("weighed", "same", "lying"):
        scale(out, say, fits, possible, hand)
    if rule in ("load", "follow", "limits", "stuck") and not jumped and not dead:
        x = j.get(named[0]) if named else None
        if odd:
            say("scale", fits, earlier + ": the readings have another scale than the program believes, so the push was not as hard as it says")
            say("held", possible, "a push may have come on top")
        elif x and x in stands:
            say("encoder", fits, f"servo {x['servo']} stood still for {x['still_s']:.1f} s while its goal moved, and pushed ever harder")
            say("held", fits if hand or pushed else possible, "a joint that is held fast or jammed reads the same" + (", and a hand is or was at the arm at this stage" if hand else ""))
        else:
            say("held", fits, ((f"servo {x['servo']} reported {x['peak']:+.2f} and was as far behind its goal as at load {abs(x['lag_peak']):.2f}, " + ("so the push was real" if abs(x["lag_peak"]) >= .6 * abs(x["peak"]) else "less than it reported")
                                if x and x["lag_peak"] is not None else "nothing in the loads contradicts a real push")) + (f"; {of_([y['servo'] for y in pushed])} carried more than the arm's weight asks for" if pushed else "") +
                (". The owner's hand is at the arm at this stage" if hand else ". Nobody is at the arm at this stage: look for what it stood against"))
            say("horn", possible, "after a small slip the arm leans on something without a jump in its numbers")
            say("encoder", possible, "an encoder that failed in the last moment is not seen yet") if not hand else None
    if rule == "limits" and not fits:
        say("horn", fits, "a joint reads a place that no plan goes to")
    if rule == "unread":
        say("encoder", fits, f"{of_(named)} read the same place while the owner moved the joints by hand, before any torque")
        say("held", possible, "or nobody had moved that joint yet")
    # gears and a horn that slides: no number shows them for certain, so they stay on the list after every stop behind which they can hide
    if limp:
        say("gears", fits, f"{of_(limp)} was far behind its goal and hardly pushed: a motor or a horn that turns empty does that")
        say("slide", possible, "a horn that slides would let the joint go in the same way")
    if rule in HIDES or jumped:
        say("gears", possible, "a tooth that breaks lets a joint jump too" if jumped else "a motor that turns empty leaves its joint standing while the goal goes to and fro" if rule in ("frozen", "stuck") else
            "a joint whose gears slip falls behind and swings into something, and its load can read high or low: on these servos it says what the motor is given, not what reaches the joint")
        say("slide", possible, "no number shows it: the arm only comes to stand a little beside its plan, and leans on something there")
    if not fits and rule not in (None, "key", *OTHERS):
        possible[:0] = [k for k in ("held", "encoder", "horn") if k not in possible]
    if rule and rule != "key" and js:
        if "servo" not in why:
            say("servo", None, "every servo told its heat and answered")
        if "horn" not in why:
            say("horn", None, "no reading jumped")
        for k in ("slide", "gears"):
            if k not in why:
                say(k, None, "no joint was far behind its goal without a load")
        if "encoder" not in why:
            say("encoder", None, "the reading of every joint went on changing" if not stands else f"{of_([x['servo'] for x in stands])} stood still for {max(x['still_s'] for x in stands):.1f} s at most, which happens where a goal turns back or a hand holds on")
        if "scale" not in why:
            say("scale", possible if odd else None, earlier)
        if "held" not in why:
            say("held", None, "nothing in the loads speaks of a push" if not pushed else f"{of_([y['servo'] for y in pushed])} carried more than the arm's weight asks for")
    order = [*CAUSES, *OTHERS]
    fits.sort(key=order.index), possible.sort(key=order.index)
    out["start"] = start(out, hand)


def scale(out, say, fits, possible, hand):
    rule, text = out["rule"], out["sentence"] or ""
    if rule == "same":
        dead = [x["servo"] for x in out["joints"] if x["same_load"]]
        say("scale", fits, f"the load readings of {of_(dead)} did not change in their last digit for half a second" if dead else "a load reading stood still while its joint moved")
        return
    if rule == "weighed":
        got, named = out["weighed"], out["servos"]
        stiff = {i: trial.link.DUTY * p for i, p in out["P"].items()} if out["P"] else dict(zip(range(1, 7), model("stock")[1]))
        lags = {i: 1e-3 * x["lag_mrad"] * stiff[int(i)] / x["weight"] for i, x in got.items()}
        loads, middle = [x["scale"] for x in got.values()], float(np.median(list(lags.values()))) if lags else None
        one = len(named) == 1 and len(got) > 1
        real = middle is not None and not ODD[0] < np.median(loads) / max(middle, .1) < ODD[1]
        text = "at the weighing the loads were " + ", ".join(f"{x['scale']:.2f} (servo {i})" for i, x in sorted(got.items())) + f" times what the arm's weight asks for, the lags about {middle:.1f} times" if got else "the weighing failed"
        say("scale", fits, text + (f". Only servo {named[0]} is off: that servo, no common scale" if one else ". All are off alike: one common scale, nothing broken" if real else ""))
        say("held", None if real and not one else possible, "the lags carry the arm's own weight and no more, so nothing else hung on it" if real and not one else
            "a hand, a cable or something in the jaw that carried or loaded the arm during the 20 seconds of weighing would do that too")
        if one:
            say("horn", possible, f"servo {named[0]} alone is off, and a joint that is not where its number says carries another weight")
        return
    named = out["servos"]
    say("scale", fits, f"{of_(named)} was much further behind its goal than its load reading admits")
    say("held", fits if hand else possible, "a push against the servo's own friction and play looks the same for a moment" + (", and a hand is expected at the arm at this stage" if hand else ""))
    say("encoder", possible, "an encoder that creeps would do it too") if not hand else None


def start(out, hand):
    """Is another start sensible? -> (yes or no, why). Yes only after a stop that the log proves harmless: the owner's key, or a laptop that was late. Behind any other a slipped horn or stripped gears can hide"""
    rule, fits = out["rule"], out["fits"]
    if rule in (None, "key", "late"):
        odd = [f"{of_(x)} {what}" for x, what in ((out["limp"], "was far behind its goal with hardly any load"), (out["jumped"], "jumped from one reading to the next"), (out["stood"], "stood still while its goal moved")) if x]
        if odd:
            return "no", "whatever ended it, " + " and ".join(odd) + ": " + FIRST
    if rule in (None, "key") and out["again"]:
        return "yes", "no rule spoke, the owner ended it, and the screen allows it too"
    if rule in (None, "key"):
        return ("unknown", "the log names no fault. If the owner pressed a key, another start is fine") if out["finished"] else ("unknown", "the log breaks off, so nobody knows")
    if rule in OTHERS:
        verdict, _, text = OTHERS[rule][2].partition(": " if OTHERS[rule][2].startswith("no") else ", ")
        return verdict, text
    if rule == "unread":
        return "no", FIRST + ". It must show the number of that joint moving"
    if "servo" in fits:
        return "no", "that servo has to be read with the torque off (step 5 of the page) and probably changed"
    if "cable" in fits:
        return "no", "not before the plugs are seated and the joint check (step 5, torque off) has read all seven servos without a gap"
    if rule == "same":
        return "no", "without load readings there is no load stop, and the next start would end the same way. First an agent looks whether the loads in this log ever changed, and in which servos"
    if rule == "weighed":
        return "no", "it would end the same way. First an agent looks at the scales of this and earlier logs; widening arm.run.SCALE or FIRST is the lead's decision, never a way past the stop" + (". And " + FIRST if len(out["servos"]) == 1 else "")
    if "horn" in fits:
        return "no", FIRST + ". The zeros may no longer hold: once the horn is tight, the joint check, the touches and the fit again in a NEW folder (steps 5 and 6), and only then a motion"
    more = " It would also end the same way: an agent looks at the load scales first." if "scale" in fits else ""
    more += (" If both are well, the lead decides about the next start, with both hands off the arm as soon as it holds itself" if hand else " If both are well and what it stood against is found and gone, the lead decides about the next start") if "held" in fits else " If both are well, the lead decides"
    return "no", FIRST + "." + more


# --- for reading ---------------------------------------------------------------------------
def report(where=None):
    path, more = find(where)
    told = []
    rows = record.read_stream(path, told.append)
    x = judge(rows)
    real = x["source"] == "real"
    lines = [f"LOG     {path}" + (f"\n        {more}" if more else ""), *(f"        {t}" for t in told),
             f"ARM     {'the REAL arm' if real else 'a MOCK arm, simulated. Nothing here is about the real one'}. Trial {x['trial']}, started {x['started_at']}, commit {str(x['commit'])[:9]}"]
    lines.append("STOPPED " + (f"by {x['sentence']}" if x["sentence"] else "nobody knows how: the log has no end. The program, the laptop or its power went first"))
    if x["rule"] in robot.RULES:
        what, reason, text = robot.RULES[x["rule"]]
        text = text.removesuffix(". The same").replace("the same, seen", robot.RULES["stuck"][2] + ", seen")
        lines.append(f"RULE    {x['rule']} ({'cuts the torque at once' if what == 'cut' else 'the arm holds still and waits'}), because {text}")
    lines.append(f"WHEN    {'?' if x['on_s'] is None else x['on_s']} s after the torque came on, stage: {x['stage']}" + (" (the arm holds itself, the owner lets go and steps back)" if x["stage"] == "hold" else ""))
    if x["joints"]:
        lines += ["", f"THE LAST {LAST_S:.0f} SECONDS. Angles in degrees, loads as shares of full scale (stop at {robot.Limits.max_load}), + and - as the joint turns",
                  "  servo             goal   reading  furthest  stood    load:    its lag   the arm's   hardest   heat",
                  "                    moved  moved    behind    still s  it says  asks for  weight asks  moment    C"]
        n = lambda v, f: "-" if v is None else format(v, f)
        lines += [f"  {j['servo']} {j['joint']:<14}{j['goal_deg']:7.1f}{j['went_deg']:8.1f}{j['behind_deg']:+10.1f}{j['still_s']:9.2f}{j['load']:+10.2f}{n(j['lag_asks'], '+.2f'):>10}{n(j['weight_asks'], '+.2f'):>11}{j['peak']:+11.2f}{j['temp_c']:7.0f}"
                  + ("   <- named" if j["servo"] in x["servos"] else "") for j in x["joints"]]
        lines.append("  A lag speaks of the load only while the goal rests or trembles. What lag and weight ask for is the model's word. A built arm may be off by some tens of percent, a pushed or slipped one by more.")
    if x["shaken"]:
        deg = 360. / 4096.
        lines += ["", "ASKED AND MOVED: the trembling while the arm held itself, from end to end, in degrees (one step of an encoder is 0.09)",
                  "  servo             asked at    asked in the   moved    most it moved    its load went   P value",
                  "                    first       last second    then     in any second    to and fro by   of the servo"]
        lines += [f"  {s['servo']} {j['joint']:<14}{deg * s['first']:8.2f}{deg * s['asked']:14.2f}{deg * s['went']:11.2f}{deg * s['most']:13.2f}{s['load']:17.2f}{round(x['P'][s['servo']], 1) if x['P'] else '-':>13}" + ("   <- named" if s["servo"] in x["servos"] else "")
                  for s, j in zip(x["shaken"], x["joints"])]
        lines.append(f"  A joint has followed when its reading goes further than {robot.SWUNG * 57.2958:.2f} degrees, to and fro. Stiff: it moves a little, and more when it is asked for more. Broken: its number stands still, or flickers by a step or "
                     "two, while the others follow." + (" The factory sets P to 32, the software of the arm's kit to 16; at 16 a servo pushes half as hard, and friction takes twice as much of the trembling." if x["P"] else ""))
    if x["rule"] not in (None, "key"):
        lines += ["", "LIKELY CAUSES, the harmless ones first"]
        listed = [k for k in x["fits"] if k in OTHERS] + list(CAUSES) if set(x["fits"]) & set(OTHERS) else list(CAUSES)
        for k in listed:
            word = "FITS    " if k in x["fits"] else "possible" if k in x["possible"] else "unknown " if any(t.endswith("does not say") for t in x["because"].get(k, ())) else "unlikely"
            lines.append(f"  {word}  {(CAUSES.get(k) or OTHERS[k])[0]}")
            lines += [f"            {t[0].upper() + t[1:]}." for t in dict.fromkeys(x["because"].get(k, ()))]
        alike = [k for k in x["fits"] if k in CAUSES]
        if len(alike) > 1:
            lines += ["", f"THE LOG CANNOT TELL these apart: {' and '.join(NAMES[k] for k in alike)}. Say so to the owner."]
        elif x["possible"]:
            lines += ["", f"THE LOG DOES NOT EXCLUDE: {', '.join(NAMES[k] for k in x['possible'])}. It holds only what the servos said."]
        lines += ["", "WHAT THE OWNER CAN CHECK, arm power off and USB out"]
        lines += [f"  - {t}" for t in dict.fromkeys((CAUSES.get(k) or OTHERS[k])[1].replace(BY_HAND, "").strip(" .") for k in [*x["fits"], *x["possible"]]) if t]
        if x["rule"] in HIDES or any(BY_HAND in (CAUSES.get(k) or OTHERS[k])[1] for k in [*x["fits"], *x["possible"]]):
            lines.append(f"  - {BY_HAND}")
    lines += ["", f"ANOTHER START? {x['start'][0].upper()}: {x['start'][1]}."]
    if x["again"] and x["start"][0] == "no":
        lines.append("The screen allowed the next trial, because the motion had ended before this stop. The check by hand still comes first.")
    if real and x["again"] is False:
        lines.append("The owner's screen said not to run it again. If this answer is yes, say it to them in words, with what they do differently. No agent starts the arm.")
    return "\n".join(lines)


NAMES = dict(held="an arm that was held or pushed", scale="wrong load readings", cable="a plug or cable", encoder="an encoder that stands still", horn="a horn that slipped", slide="a horn that slides", gears="stripped gears", servo="a dead servo")


def find(where=None):
    """-> the log, and what to know about the choice"""
    if where:
        path = Path(where)
        if path.is_file():
            return path, ""
        found = logs(path) if path.is_dir() else [x for x in logs(PRIVATE) if x[2].stem == str(where) or x[2].stem.startswith(f"{where}-")]
        if not found:
            raise SystemExit(f"No log of a motion at {where}")
        return found[-1][2], f"the newest of {len(found)} logs there" if len(found) > 1 else ""
    found = logs(PRIVATE)
    if not found:
        raise SystemExit(f"No log of a motion under {PRIVATE}. Name one: python -m arm.run why LOG")
    at, source, path = found[-1]
    real = [x for x in found if x[1] == "real"]
    return path, f"the newest of {len(found)} logs under private" + ("" if source == "real" else f". It is of a mock arm; the newest of the real arm is {real[-1][2]}" if real else ". None of them is of the real arm")


def logs(folder):
    """(when it began, real or mock, path) of every log of a motion in a folder and the two levels below it, the newest last"""
    out = []
    for path in {*folder.glob("*.jsonl"), *folder.glob("*/*.jsonl"), *folder.glob("*/*/*.jsonl")}:
        with open(path, errors="replace") as f:
            try:
                head = json.loads(f.readline())
            except json.JSONDecodeError:
                continue
        if isinstance(head, dict) and head.get("format") == record.STREAM:
            out.append((str(head.get("started_at") or ""), head["source"], path))
    return sorted(out, key=lambda x: (x[0], str(x[2])))
