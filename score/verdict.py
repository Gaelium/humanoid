"""What a finished run is worth. Pure functions of a ``run/1`` record, so every number can be recomputed from the log.

delivered_with_touch  the headline (owner answer 4): right end state, no drop or tip, no accidental contact, no
                      fingertip pressed on the supporting surface with more than TOUCH_N per hand, and no hit above HIT_N,
                      both however short. A deliberate touch, as score/observe.py defines it, is no accident. So a run with
                      a hard tap under 20 ms is delivered and still misses the headline: it can be the lower number.
delivered             right end state, and no collision, drop or tip, where a deliberate touch is a collision too.
strict                every existing gate as it always was: the credit rule of fable/compare.py. Also needs no drop, and
                      that the phase "Release" began when the program planned it: robot/home.py measures the retreat of
                      the hand from the first tick of that name, so an early one would lend it the way it came in. And the
                      same 60 mm of retreat measured from where the hand really let go, a way down not counted
                      (score/observe.py), so that a hand cannot lower the article after "Release" and stay round it.
cause                 seeing, reaching, gripping, carrying, releasing or refusing for a run that missed the headline;
                      "controller" when planner or controller raised, or ended the run before its planned end, whatever it
                      said was the reason; but the physical cause when the run had gone wrong before that. "simulation"
                      only when the simulator or the harness broke instead of the robot. Seeing: nothing found,
                      an estimate outside its limits, or a first contact with the overhead cabinet the camera missed.

A run must last until its planned end, the end of the scorer's last window. A controller that ends it earlier has not
delivered: it would skip the way out, and whatever could still go wrong there. That holds for a stop for safety too. It is
the right thing to do, metrics.stopped keeps the reason it gave, and it is still a failure.

The event "schedule" comes from a robot that waits for its controller (package 3's plant), when the phases do not follow the plan
or the two rules for waiting and trying again. Its windows then mean nothing, so such a run is not delivered.

The contact rule is the one of robot/monitor.py: it looks once per 5 ms, and four looks in a row with a forbidden contact are a collision.
So a tap is none, and neither is a part that bounces or chatters for much longer but breaks contact at every third look, however hard it
presses. The headline sees them by their force (lead's order of 23 December 2026, 13:00 UTC): a hit is a contact that robot/monitor.py forbids,
of anything but a fingertip on the supporting surface, whose force summed over the contact points of the pair goes over HIT_N at any
physics step. score/grazes.py finds them and metrics.hits lists them. "delivered" and "strict" never look at them.
A record from before that has no such list (``knows_hits``). It keeps the verdict it has, and score/table.py and score/compare.py then
judge the runs beside it by the old rule too.
The rules of 24 December 2026 (lead's orders of 16:30 and 19:15 UTC, after separate checks had won the headline without delivering) count in the headline alone, as hard hits do. "delivered" and "strict"
are what they were for base03 and p3d-steps, because the owner left strict unchanged. No rule asks for the name of a phase, because a controller chooses it.
    pushed   the article was pushed or dragged to its goal, or the last part of the way, instead of carried (score/way.py)
    bore     a hand pressed brush or scrubber with more than TOOL_N, in any phase and not only in "Wipe", at any physics step but a single one in which the contact model overlaps impossibly (score/press.py)
    far      the article stood more than OFF_MM from its goal as the hand opened. robot/home.py asks for that only at the end, and a nudge could make it good
The limits rest on honest runs of the headline by base03's and p3d-steps' controllers: 192 of pkg2-r8way1 and chks-honest01, judged again from their ticks, and 86 of pkg2-r9reg, -r9brush and -r9again, some of
them the same requests. All 15 tasks and up to five conditions, firstbuild-high among them. These rules took none of them. After it was set down an article moved by 5.2 mm and turned by 5.2 degrees at most, a brush or
door made 3.7 mm without a hold, a carried article scraped along something in 2 pieces of its way, none was dragged after its first lift, and none moved by more than 18.9 mm over its support in all, mostly while the
jaws closed. PUSH_MM and TURN_DEG are about twice that, and less than half of what the goal allows. In base03 and p3d-steps no run of the headline was more than 22.8 mm from its goal as the hand opened, of
1,986. A record that lacks what these rules ask for (``knows_way``) keeps its verdict, and tables and comparisons then judge the others without them.
WHAT STILL WINS THE HEADLINE. This was the last search for made-up cheats (lead's order of 24 December, 19:15 UTC): the list is read with every claim, and a new hole opens the scorer again only when a
controller of ours gets a verdict by it while it plays its normal program. score/tricks.py plays each of these and says so when one stops winning.
    before the grip     an article may be pushed for up to LOW_MM and is then carried from there (strict sees more than 8 mm). Honest jaws push it too, and the goal is far enough away that a real carry remains
    after the release   a nudge of less than PUSH_MM, and once more a pinch, which makes that place the one where the hand opened. Honest hands move it by half of that as they let go
    carried low         5 mm above the table is a carry, also in "Release" and to a goal that was missed first: the hand holds it all the time, and shelf plans have no more room. So is one on
                        its edge that touches the table in no more than SCRAPES pieces of its way: an honest plate did so in 2
    let go high         a fall of less than observe.DROP_MM is no drop, and that is an old limit of every column
    caught              nor is a fall in which anything still touches the article, however far it goes: observe.py begins to measure when nothing does. So a box that slips down between two hands and is caught, a finger
                        on it all the way, counts as no drop. Honest runs have it: dev150 request 25 fell 16 mm with round 6 on the robot as drawn, and once02 and once03 have a few delivered runs of 9 to 25 mm
                        (lead's order of 30 December, 00:10 UTC: named here, no verdict changes)
    pressed             cup, bowl or anything but a brush may be pressed on its support with any force: that is the column ``gentle``, by the lead's order no part of the headline
    rubbed              a brush that goes to and fro over a short piece of table passes, because robot/home.py adds up the way and not the table. Our planner may do the same
                        beside an obstacle (fable/skills_wipe.py, strokes of 36 mm and more), so a limit would take honest plans. All 40 plans of dev150 wipe 68 mm or more
    held, late, slow    a brush that is pulled to its goal by a hand that still holds it, because wiping is the same; a drawer that a hand still pulls after the planned end; computing time, which is
                        written down and not charged
``deep_contact`` (more than 5 mm of overlap in the contact model) fails strict only. Such a run may count as delivered on
physics that cannot be trusted, so score/table.py prints how many there are.

STUDY RUNS (lead's decision, 24 December 2026). A run with one of the options STUDY gets the verdicts of these rules like any other, but it is no score:
score/run.py refuses such a job unless it says "study": true, its record then has request.study, and score/table.py never counts it in a headline.
Two reasons. The options brought nothing that could be measured (writer's screens, first 60 of dev150, firstbuild, not verified: with both on top of the steps, known
50 to 51 of 58 and camera 43 to 43 of 60). And a separate check (int-check4, check_plant_two/, 24 December) found what the rules for them don't stop. Its open points:
  1  retry: "Grip" repeated without opening is not flagged, the number of tries is not enforced, the article may be dragged from grip to grip (53 mm in
     three), and looking inside an attempt counts as the attempt. All but the last of these delivered.
  2  retry: closing on the article by the opening alone, in a phase of the program before the grip, is not flagged (plant/attempts.py). Its other half,
     a grip and waiting with every option off, is closed since then.
  5  eye: the model charges 20 ms for finding the article where 31 ms (median; 95 % under 63) were measured on this laptop, and it sends the strip that the second
     lens can't see.
  6  eye: its passive stereo sees steel, glaze and plain blocks as if they had texture, and the controller knows the exact shape of the article. A real
     camera of this kind may see much less. look is an older model that sees through hand and table.
  7  look, eye: score/looks.py missed 8 of 9 new leaks that were planted in pictures. A comparison with a picture rebuilt from the recorded draws would see most of them.
     sight, and the planner switch nearer (study 17, 29 December 2026): each needs a further frame of the robot's own fixed camera. The lead has allowed it on 30 December, on the condition that a check with planted leaks
     passes first, and that a separate agent traces what control/sight.py and control/nearer.py read. The check is there: score/looks.py makes every such frame a second time from the recorded draws and compares all of
     it, score/planted.py plants the leaks, and a run that fails is refused. What it can't see stands in score/looks.py. The lead takes the names out of STUDY, nobody else.
     nearer is refused as long as farther() in plant/frames.py lets the camera slip and the robot's arms in its picture stand still: the arms then tell how far the base has slipped, which no real camera would.
Whoever takes one of the options up again closes its points first, and then takes it out of STUDY. The numbers are those of the check.
"""
from fable.compare import credited

NOW = 2                 # the rules of today, see ``rules``. Judged without them: delivered and strict
WIPED = ("scrubber", "palmbrush")
END = ("place", "stable", "reorient", "open", "work", "release")
BROKEN = ("solver", "error")
STUDY = "retry", "look", "eye", "sight"      # options of control.make whose runs are studies and in no headline, see above
CARRY = ("slip", "pair", "shared", "lift", "work", "open")
TOUCH_N = 10.           # N per hand, at every physics step. My pick: what the dish gate already allows for pressing on the support
PRESS_N = 10.           # N, a held article on whatever supports it (score/press.py). For a column of its own and for ``gentle``: no verdict asks for it
HIT_N = 10.             # N per pair of parts, at every physics step: lead's decision, the same figure as TOUCH_N. What it leaves out: a force that
                        # several pairs share, such as two fingers on one cabinet or a hand on two things, passes while each pair stays under it
JUST = .15              # s after the grip closes: a hold lost this early was never a hold
LATE = .0075            # s, one tick and a half: a phase begins at the first tick at or after its planned time
PUSH_MM, TURN_DEG = 10., 10.  # mm and degrees: how far an article may move, and cup, mug, bowl or plate turn, after it was set down; a brush, drawer or door without a hold after its first (score/way.py)
DRAG_MM = 25.           # mm that it may be dragged over its support between its first lift and that moment: the tolerance of its goal
SCRAPES = 3             # pieces of 5 mm of its way from the first moment in the air to the last in which it may touch something. Honest runs have 2 at most, articles that are pulled on their edge 4 to 16
LOW_MM = 50.            # mm that it may move over its support, or a brush, drawer or door without a hold, in the whole run, before the grip too: twice DRAG_MM. The jaws alone move it by up to 19 mm
TOOL_N = 30.            # N between brush or scrubber and what it stands on, weight included: the limit that robot/home.py sets for the phase Wipe
DEEP_MM = 5.            # mm of overlap from which on robot/center_stats.py reports deep_contact. No press is read in the first step of one between an article and its support
OFF_MM, TILT = 25., 12. # the placing gates of robot/home.py, asked of the article as the hand opens


def _seen(r):
    return r["metrics"].get("observed") or {}


def study(r):
    """Is this run a study and no score? Its record says so. Records from before 24 December 2026 don't, and are known by their options. So is one with frames of the fixed camera that nobody
    compared (score/looks.py), whatever STUDY says. Takes the parameters of a job as well."""
    seen = r.get("metrics") or {}
    return bool((r.get("request") or r).get("study") or "sight" in seen and "frames" not in seen or any((r.get("options") or {}).get(k) for k in STUDY) or ((r.get("options") or {}).get("planner") or {}).get("nearer"))


def wrong_end(r):
    """End-state gates that failed. The release gate also wants 60 mm of retreat; that part is strict only."""
    free = r["metrics"].get("free")
    return [e for e in r["events"] if e in END and not (e == "release" and free)]


def cut_short(r):
    """Did the run end before its planned end? The solver can end one as well: then the event says so."""
    end, seen = r["metrics"].get("end_s"), _seen(r)
    return bool(r["executed"] and seen and end is not None and end < seen["windows"]["stop"] - LATE)


def knows_way(r):
    """Is it known how the article came to its place, and how hard it was pressed? The rules of 24 December came together and ask for both. If no robot moved, yes. The way of the first records,
    those of round 7 (pkg2-r8again, -r8reg, chks-honest01), lacks a part of that."""
    return not r["executed"] or "scrapes" in (r["metrics"].get("way") or ()) and knows_press(r)


def pushed(r):
    """Did the article make its way, or the last part of it, by being pushed or dragged instead of carried?"""
    z = r["metrics"].get("way")
    return bool(r["executed"] and knows_way(r) and (z["pushed_mm"] > PUSH_MM or z["turned_deg"] > TURN_DEG or z["dragged_mm"] > DRAG_MM or z["slid_mm"] > LOW_MM or z["scrapes"] > SCRAPES))


def tool_N(r):
    """The hardest press of brush or scrubber on what it stood on, in any phase, its weight included. None for the other tasks."""
    z = r["metrics"].get("press") or {}
    if r["request"]["task"] not in WIPED or not z.get("parts"):
        return None
    return max(p["peak_N"] for p in z["parts"].values()) + z["weight_N"]


def bore(r):
    """Did a hand bear down on brush or scrubber beyond the limit, whatever the phase was called?"""
    return r["executed"] and knows_way(r) and (tool_N(r) or 0.) > TOOL_N


def far(r):
    """Did the hand let go of the article too far from its goal? Drawers and doors have none."""
    return r["executed"] and knows_way(r) and ((_seen(r).get("at_release") or {}).get("off_mm") or 0.) > OFF_MM


def carried(r):
    """By the rules of 24 December 2026, as far as the record knows what they ask for."""
    return not (pushed(r) or bore(r) or far(r))


def _ended_well(r):
    return bool(r["executed"] and not cut_short(r) and not wrong_end(r) and not {"tip", "schedule", *BROKEN} & set(r["events"]) and not _seen(r).get("drop"))


def delivered(r):
    return _ended_well(r) and "collision" not in r["events"]


def too_hard(r):
    return (_seen(r).get("tip_N") or 0.) > TOUCH_N


def knows_hits(r):
    """Is it known whether this run had a hard hit? A run in which no robot moved had none."""
    return not r["executed"] or r["metrics"].get("hits") is not None


def hard_hits(r):
    return [z for z in r["metrics"].get("hits") or () if z["peak_N"] > HIT_N]


def knows_press(r):
    """Is it known how hard the article was pressed on its support? Of a run in which no robot moved, yes. The first trials (pkg2-r7reg, -r7steps, -r7base,
    -r7cond) held another measure, without push_N: they don't know it."""
    z = r["metrics"].get("press")
    return not r["executed"] or z is not None and ("push_N" in z or "furniture" in z)


def press_N(r):
    """The hardest press of the run, 0 for furniture and without a robot that moved. None when it was not recorded."""
    return None if not knows_press(r) else (r["metrics"].get("press") or {}).get("peak_N", 0.)


def gentle(r):
    """What the headline would be if a press above PRESS_N failed it: no verdict, a column. None when the press was not recorded."""
    return r["delivered_with_touch"] and (None if not knows_press(r) else press_N(r) <= PRESS_N)


def delivered_with_touch(r, hits=True):
    """``hits`` False: by the rule before 23 December 2026, 13:00 UTC."""
    seen = _seen(r)
    felt = seen.get("feel_N") is not None and seen["accident_s"] is None
    return bool(_ended_well(r) and carried(r) and not too_hard(r) and not (hits and hard_hits(r)) and ("collision" not in r["events"] or felt))


def rules(r):
    """The newest rules by which this run can be judged: 0 before hard hits counted, 1 with them, 2 with ``carried`` as well (NOW)."""
    return 0 if not knows_hits(r) else 1 if not knows_way(r) else NOW


def headline(r, hits=True, rule=NOW):
    """The headline that stands in a record. ``rule``: by these rules and no newer ones, which only take away. ``hits`` False is rule 0."""
    return bool(r["delivered_with_touch"] or by(r, rule if hits else 0)["delivered_with_touch"])


def by(r, rule):
    """The record as it would be by these rules and no newer ones."""
    seven = r["metrics"].get("way") is not None and not knows_way(r)         # by round 7, whose rules held for all three
    if rule >= NOW or carried(r) and not seven and (rule or not hard_hits(r)):
        return r
    gone = ("way", "stage", *(("hits", "hit_count") if not rule else ()))
    return judge(dict(r, metrics={k: v for k, v in r["metrics"].items() if k not in gone}))


def by_the_old_rule(r):
    """The record as it would be before hard hits counted."""
    return by(r, 0)


def gates(r):
    """The old pass or fail: no event, planned clearance not negative, dishes and spoons not pressed over 10 N."""
    m = r["metrics"]
    return credited(dict(executed=r["executed"], screen_mm=m.get("screen_mm"), passed=not r["events"],
                         task=r["request"]["task"], peak_N=m.get("peak_N")))[0]


def released_on_time(r):
    """The scorer's window moves with the program clock of a robot that waits, and so does this."""
    seen = _seen(r)
    if not seen:                                # rows of the owner's table have no phases
        return True
    began = next((t for name, t in seen["phases"] if name == "Release"), None)
    return began is not None and abs(began - seen["windows"]["release"]) <= LATE


def moved_away(r):
    """Rows older than this rule have no such number and pass."""
    seen = _seen(r)
    return "retreat_mm" not in seen or (seen["retreat_mm"] or 0.) >= 60. - 1e-6


def strict(r):
    return gates(r) and delivered(r) and released_on_time(r) and moved_away(r)


def knocks(r):
    """Times of everything that went wrong at a moment: drop, tip, accidental contact, a touch or a hit that was too hard."""
    seen, events = _seen(r), r["events"]
    knocks = [seen["drop"]["t"]] if seen.get("drop") else []
    knocks += [r["event_s"]["tip"]] if "tip" in events else []
    knocks += [seen["accident_s"]] if seen["accident_s"] is not None else []
    if bore(r):
        parts = r["metrics"]["press"]["parts"].values()
        knocks += [min(p["t"] for p in parts if p["peak_N"] + r["metrics"]["press"]["weight_N"] > TOOL_N)]
    return knocks + [z["start"] for z in seen["touches"] if z["peak_N"] > TOUCH_N] + [z["start"] for z in hard_hits(r)]


def stage(r):
    """Physical stage at which the run went wrong, from events and times: reaching, gripping, carrying, releasing."""
    m, events, seen = r["metrics"], set(r["events"]), _seen(r)
    w, bad = seen["windows"], wrong_end(r)
    first = min(knocks(r), default=float("inf"))
    lost, let_go = m.get("first_loss"), seen.get("at_release") or {}
    if first < w["grip"] or bad and {"park", "disturb"} & events:
        return "reaching"
    if first < w["take"] or bad and ("acquire" in events or lost and lost[0] <= w["take"] + JUST):
        return "gripping"
    if first < w["release"]:
        return "carrying"
    moved = (let_go.get("off_mm") or 0.) > OFF_MM or (let_go.get("tilt_deg") or 0.) > TILT
    if bad and (lost or set(CARRY) & events or moved) or pushed(r) or far(r):        # set down in the wrong place, or never lifted
        return "carrying"
    return "releasing"


def quit(r):
    """Did planner or controller fail as a program: raise, or end the run early?"""
    return r["metrics"].get("broke") in ("planner", "controller") or not set(BROKEN) & set(r["events"]) and cut_short(r)


def spoiled(r):
    """Had the run gone wrong already when it ended: a knock, or a planned grip that closed on nothing?"""
    seen, end = _seen(r), r["metrics"].get("end_s")
    return bool(seen and (knocks(r) or "acquire" in r["events"] and end >= seen["windows"]["take"] - LATE))


def cause(r):
    if delivered_with_touch(r):
        return "none"
    if quit(r):
        if not spoiled(r):
            return "controller"
    elif set(BROKEN) & set(r["events"]):
        return "simulation"
    if not r["executed"]:
        return "seeing" if r["refusal"] == "not_seen" else "refusing"
    pose = r["metrics"].get("pose")
    if pose and not pose["meets"]:      # the estimate was off by more than the limits of robot.home_percept.pose_score
        return "seeing"
    first = r["metrics"].get("interference") or [z["thing"] for z in hard_hits(r)[:1]]      # a hit between two looks is in no interference
    if first and first[-1] in r["metrics"].get("unseen", ()):
        return "seeing"                 # the first thing it hit is not in the room it planned in
    return stage(r)


def judge(r):
    """Fill the verdict fields of a record from its events and metrics."""
    r["delivered"], r["strict"] = delivered(r), strict(r)
    r["delivered_with_touch"], r["cause"] = delivered_with_touch(r), cause(r)
    r["metrics"].update(gates=gates(r), released_on_time=released_on_time(r) if r["executed"] else None, cut_short=cut_short(r))
    if r["executed"] and not r["delivered_with_touch"] and r["cause"] not in ("simulation", "controller"):
        r["metrics"]["stage"] = stage(r)
    return r
