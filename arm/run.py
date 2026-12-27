"""The trial runner: 20 tries per object, in the frozen order, only with a committed prediction.

    python -m arm.run alone                                                     before the USB cable goes in: does the queue rest, does any agent run?
    python -m arm.run setup                                                     asks for the labels, the arm's serial port and the base, before the supply is on; opens nothing
    python -m arm.run bridge --owner-at-the-switch                              the arm's bridge, in its own terminal
    python -m arm.run rehearse --object block                                   a whole try on a mock arm: same questions, keys and bridge code
    python -m arm.run try --prediction arm/predictions/ID.json --object block --owner-at-the-switch
    python -m arm.run try --prediction ... --object block --hidden-arm 7        the tries on a mock arm, no owner needed
    python -m arm.run score --prediction arm/predictions/ID.json
    python -m arm.run why [LOG]                                                 for the agent, after a stop: what the newest log, or the one named, says about the cause. Reads files, opens nothing

Each try is logged as robot-run/1 and appended to private/tries/tries.jsonl as run/1, with the hash of the prediction it was made for.
The next try is always the first one without a line there: a bad try cannot be left out or repeated, and a real try goes nowhere else.
Any key stops the arm while it has torque, and a stop lets it fall. After a stop the program ends; nothing reconnects by itself.

Every motion of the real arm has an id, PREDICTION-OBJECT-NN, which is also its log's file name and stands in both records with
the time it started, so that ``python -m film match`` can tie the owner's film to it. A motion that broke off before it had a
result keeps its log; the next one is NNb. ``score`` lists these. A run that stopped before the motion began is no try: its log goes to
the folder not-started and its id stays free.
"""
import argparse
from collections import deque
from contextlib import contextmanager
import datetime
import getpass
import glob
import hashlib
import itertools
import json
import os
from pathlib import Path
import sys
import time
import traceback

import numpy as np

from rig import api, play, record
from . import link, player, predict, robot, setup, trial
from .kin import HERE, WAYS
from .robot import TAG
from .stopkey import StopKey

QUESTIONS = ("Did it lift the object clear of its support by 2 cm?", "Does the object rest within 2 cm of its goal mark?",
             "Does it stand or lie as it did at the start, with the jaws off it?")
SLOT = " For the plate: upright between its rails, on whichever of them it leans."
OUT = HERE.parent / "private" / "tries"
ROUGHLY, ABOVE = .25, .02               # rad per joint and m above the table: from there the powered arm goes the rest of the way, slowly
MOVED, READS_S = .012, 1.               # rad by which the reading of every joint must have changed while the owner moves the limp arm, or there is no torque: 8 ticks, where a resting encoder flickers by 1 or 2.
#   And s for which the arm must be in the start pose before the screen asks for a joint that has not: most owners are still moving it when they get there
INSIDE = .03                            # rad inside its limits that every joint must be too, or enable() refuses torque after all: a hand moves a little until then
LEAN = np.array([0., .5, 1.25, -.3, -1.2, 0.])      # rad from the start pose. There servo 2 carries 0.20 of its full scale and servo 5 0.06, near the most it ever does. The arm
#   folds up over its own base and the hand swings aside: no part of it comes further forward or lower on the way than at the start, so it meets nothing that stands on the crosses
SLOWLY, FOLDING = .12, .4               # rad/s to the exact start pose, and to that weighing and back
SETTLE_S, SWINGS = .9, 10               # s at rest until the trembling is even, and whole swings of it that count, about 4 s: with noise of 0.05 the smallest weight is then known to 8%
READINGS = 100                          # and so many readings at least: what a mean is worth depends on their number, and a slow loop has fewer in the same time
SLOW_MS = 100.                          # a round in every hundred that takes longer than this is told to the owner: the forecast was made with rounds of 40 to 66 ms
CARRIES = .04                           # share of full scale that a joint must carry to be weighed
SCALE, FIRST = (.67, 1.45), (.3, 3.)      # how far a load reading may be from that of the calibration, and before there is one from the model's


LET_GO_S = 6.                           # s with torque, and again after every Enter that came too early, in which Enter starts nothing: a key pressed twice must not start an arm that somebody still holds
WAITS_S, AGAIN_S = 45., 10.             # s that an arm in doubt holds still and waits for a hand before it lets go by itself, and between two beeps. With no thermometer in one servo nobody knows its heat: one
#   that warms by 1 degree per second (an imposed rate, the real one is not known) goes from 30 C to 60 in 30 s, to 74 in 45 (tests/test_arm.py). Before there was a limit: 131 after 120 s
LATER = " Wait ten seconds and type the same command again."
SHOW = "Do not run it again. Switch the arm's power off, pull its USB cable, and show the agent the sentence above."          # what the red box of the page says after a stop. The last line after every stop but one, see again
STIFF = "did not follow the trembling"   # what ``Held.follows`` says of a joint that stood still. arm/robot.py may say it first, in other words. If nobody held the arm, one more start shows nothing new, and each lets the arm fall
NOBODY = ("  Did somebody still hold or touch the arm when it let go? Tell the agent yes or no. If nobody did, do not start it again to see whether it happens again: either its joints are stiffer than this program expects, or one of "
          "them is broken. Its log says which, for every joint how far it was asked to move and how far it moved. The lead engineer reads that before any second start.")
HOLDS = "\a*** THE ARM HOLDS STILL AND WAITS FOR YOU: "          # with this arm/robot.py begins when it doubts a reading. What it says after the reason sends a hand to the arm, whatever its pose, see in_words
CHECKS = "\a*** THE ARM HOLDS STILL AND CHECKS ITSELF: "
AFTER = "after the motion"              # the event that holds the last seconds of the hold after a motion
WARN_S = 4.                             # s with torque after which the screen names a joint that has not followed the trembling yet. After LET_GO_S the torque goes: an encoder that froze after its joint was moved
#   by hand would show only once the motion has begun, and then the arm runs off first. In simulation, with servos as others have measured them, every joint of 200 healthy arms had
#   followed after 1.2 to 4.1 s; with the smaller trembling and the 5 s of before, 126 of 200 starts ended here (arm/results/shake.json). How these servos do is not known: if they do not follow, every start
#   ends here, with torque off and the joints named
LEANS_S = 3.                            # s in the hold before the motion in which nothing can tremble, because a joint pushes too hard for it, before the torque goes. Nobody would see an encoder that froze meanwhile: in 1 of 120 runs
#   on made-up arms (pkg4-shake01) its servo had pushed its joint so far off, before it counted as stuck, that the trembling ended, and the arm stood 137 mm beside its place until the key came
CHECK_S = 3.                            # s that it trembles on before the screen asks for a hand. A whole servo that dies says 0 C after 0.1 s and betrays its lost place only after 0.5; and one fault may bring the next.
#   By then an encoder that froze before the doubt, or up to 1.5 s after it, has cut the torque: arm/robot.py waits for a sign of life for at most Limits.frozen[2], once the arm has rested for 0.5 s, and even if nothing trembles for
#   at most Limits.numb[1]
AWAY = "\a*** STAY AWAY. THE ARM HOLDS STILL, FOLDED BACK OR IN A POSE THAT IS NOT CERTAIN: "
# An arm that holds still in doubt gets a hand only if the program can show that it knows where the arm is (Held.hand_may_come). Staying away is the default: these are the doubts and the stages
# that allow a hand, and whatever is not named here keeps everybody away, a rule too that somebody adds to arm/robot.py one day.
HAND = {                                # rule of arm/robot.py: why the places of the joints are still certain
    "thermometer": "a servo that does not know its heat still tells its place",
    "same": "the rule speaks only of a joint whose place goes on changing while its load reading stands still"}
#   not "lying": a servo far behind its goal may have lost its encoder and folded the arm back over its base while its reading stood still (separate check of 25 December 2026)
#   not "weighed": the load does not fit the pose, and it may be the pose that is wrong (arm/results/words.json)
STAGES = ("hold", "to start", "weigh", "go")            # "go" lasts to the end of the motion, the last hold included. Not on the way back over the base, there, or on the way from there
FRONT_M = .060                          # m that every part of the hand must be in front of the turning axis. The base ends 45 mm in front of it; in the roughest start pose that ``guide`` accepts the wrist is at 65


def later(text):
    """The bridge takes about a second to notice that the program before has gone"""
    return LATER if "another program controls" in text else ""


def again(arm, why):
    """May the owner start this arm again before an agent has read what the screen says? Only if their own key ended it, with no reading in doubt and the torque surely off. After a motion that came to its end
    (why: "done") the arm may also have let go because a hand held it firmly: if an encoder is stuck after all, the next start finds that before there is torque (guide). The rule load is not left out of that, although
    a horn that slips trips it too: 39 of 120 healthy simulated arms that a made-up hand took hold of there let go by that very rule (arm/results/firm.json), and would have lost their next step."""
    return arm.why[2] is True and not arm.doubt and arm.why[0] in (("owner_key", "overload") if why == "done" else ("owner_key",))


def never(told):
    """What to call a stop before the motion itself. The arm may have folded back over its base by then, and have fallen from there."""
    return "The motion never began" if told.get("stage") in (None, "hold") else "The arm was stopped while it weighed itself, before the motion itself"


def sentence(arm):
    """What ended it. A key in the very moment of a doubt does not hide the doubt."""
    reason, detail = arm.doubt if arm.doubt and arm.why[0] == "owner_key" else arm.why[:2]
    return f"{reason}: {detail}" if detail else reason


@contextmanager
def plain_end():
    """A mistake in the program or a full disk ends a run too, and what Python prints then tells the owner nothing"""
    try:
        yield
    except api.Stopped:
        raise
    except Exception:
        traceback.print_exc()
        sys.stderr.flush()
        raise setup.Refused(SHOW) from None


def in_front(arm, q):
    """Is all of the hand, from the wrist on, in front of the base at these joint angles? Without angles nobody can say so."""
    if q is None:
        return False
    kin = arm.kin[TAG]
    p, R = kin.fk(q)
    y = [p[1], p[1] + kin.finger[1] * R[1, 0], *(kin.solver.data.xpos[kin.model.body(n).id][1] for n in ("Wrist_Pitch_Roll", "wrist_yaw", "Fixed_Jaw", "Moving_Jaw"))]
    return bool(max(y) <= -FRONT_M)


def in_words(text, held):
    """What the screen says when the arm holds still in doubt. arm/robot.py belongs to the code hash and sends the owner to the arm "from the side", whatever its pose and whatever is in doubt. But folded back
    over its base it falls mostly backwards, and with an encoder that froze it may be anywhere. So nobody goes to it, unless ``held`` can show where it is; then they come from the right, where they already are,
    but not in the first moment (CHECK_S). Every other text stays as it is."""
    if not text.startswith(HOLDS):
        return text
    why = text.removeprefix(HOLDS).partition(".\n")[0]
    if not held.hand_may_come():
        return (f"{AWAY}{why}.\n    It keeps its torque. Do not go to it and do not take hold of it, wherever it seems to be. If you are near it, hands off and step back. From YOUR PLACE press any key: the torque goes "
                "off and it falls, perhaps BACKWARDS over the rear edge of the table. If anything looks wrong, switch the power off instead: it falls the same way. ***")
    if held.checking():
        return (f"{CHECKS}{why}.\n    It keeps its torque. Do not go to it yet: in three seconds the screen says whether a hand may come. If you are near it, hands off and step back. Any key cuts the torque, and it falls. ***")
    return (f"{HOLDS}{why}.\n    It keeps its torque. Look first, from YOUR PLACE: if its hand is not in front of the base, or it jumped, stay away and press any key. Else come to it from its RIGHT side only, never "
            "from behind and never leaning over it. Take hold of it by the forearm, carry its weight, then press any key: the torque goes off and it falls into your hand. What the jaw held may slip out. If anything looks wrong, stay "
            "away and switch the power off instead. ***")


def hold(arm):
    """After the motion's last command: keep the arm up until the owner has a hand on it."""
    arm.tell("The motion is over and the arm holds its pose, trembling a little on purpose. Take hold of the arm, from its RIGHT side only, by the forearm, fingers out of the joints and the jaw. Then press any key: its torque goes off and it falls into your "
             "hand. It may let go by itself if you lift or push it." if in_front(arm, arm.reading.q[TAG]) else
             "The motion is over and the arm holds its pose, but its hand is not in front of the base. STAY AWAY. From YOUR PLACE press any key: its torque goes off and it falls, perhaps BACKWARDS.")
    open_m = float(np.clip(arm.reading.jaw[TAG], 0., arm.spec.jaws[TAG].max_open))
    c, seen = api.Command(t=0., q={TAG: arm.asked}, jaw={TAG: api.Grip(open_m)}, phase="hold"), deque(maxlen=80)
    try:
        while True:
            r = arm.step(c)
            if r.fresh:
                seen.append(dict(t=r.t, goal=arm.sent, raw=arm.raw, load=[*r.load[TAG], r.jaw_load[TAG]], temp_c=r.temp_c[TAG]))
    except api.Stopped:
        pass
    if arm.listener and seen:                       # the loop that writes the log is over. For arm/why.py: how the arm stood when it let go
        arm.listener.event(seen[-1]["t"], AFTER, rows=[x for x in seen if x["t"] > seen[-1]["t"] - 2.5])


CODE = []                       # the pairing code, once typed, for the next try of the same program. It is never written down


@contextmanager
def owner_arm(url, flag):
    """The real arm, guarded. Its bridge must be running already."""
    config = setup.owner_config()
    setup.guard(config, flag)
    if not CODE:
        CODE.append(getpass.getpass("Pairing code from the bridge's terminal: ").strip())
    try:
        wire = link.Link(url, CODE[0])
    except (link.BridgeError, link.LinkError, OSError) as e:
        CODE.clear()
        raise setup.Refused(f"No connection to the arm's bridge: {e}.{later(str(e))}") from None
    arm = robot.ArmRobot(config, wire, trial.kin_for(robot.spec_for(config)), owner=flag, hold=hold)
    arm.comes = WAITS_S
    try:
        yield arm
    finally:
        arm.close()


@contextmanager
def mock_arm(world, q0, folder):
    """A mock arm behind the bridge's own code in its own process. Somebody brings it to the start pose and holds it up whenever it is limp, as the owner should."""
    from .mockbridge import MockBridge
    config = setup.mock_config()
    with MockBridge(folder, dict(trial.bus_spec(config, world, q0), hand=True, lies=True)) as b:
        arm = robot.ArmRobot(config, link.Link(b.url, b.token), trial.kin_for(robot.spec_for(config)), hold=hold)
        arm.comes = WAITS_S
        try:
            yield arm
        finally:
            arm.close()


def named(ids):
    """Servos with the names of their joints"""
    return in_a_row([f"servo {i} ({robot.K.JOINTS[i - 1].removesuffix('_joint').replace('_', ' ')})" for i in ids])


def in_a_row(ids):
    return " and ".join(map(str, ids)) if len(ids) < 3 else ", ".join(map(str, ids[:-1])) + f" and {ids[-1]}"


def guide(arm, q0, keys, tell=print):
    """Torque off. The owner brings the arm to the start pose by hand; the screen says which way each joint still has to go. Enter, once
    it is there, brings torque on. But first the reading of every joint must have changed by MOVED since this start began: an encoder that is stuck already
    shows nothing while the arm holds itself, and its servo runs away with it as soon as the arm moves. (The jaw's is not asked for: its servo moves only the jaw.)"""
    hand, said = player.Hand(arm.kin[TAG]), None
    low = high = arm.look().q[TAG]
    here = None                                     # since when only such a joint is missing
    least, most = np.minimum(arm.span[0] + INSIDE, q0), np.maximum(arm.span[1] - INSIDE, q0)         # the start pose itself always counts
    keys.wait()
    while True:
        q = arm.look().q[TAG]
        off, ends = q0 - q, (q < least) | (q > most)
        low, high = np.minimum(low, q), np.maximum(high, q)
        far, dumb = ends | (np.abs(off) > ROUGHLY), high - low < MOVED
        todo = [f"{WAYS[j.name][int(x < 0)]} by {5 * max(1, round(np.degrees(abs(x)) / 5)):.0f} degrees" + " (that joint is at the end of its range, and there it gets no torque)" * bool(end)
                for j, x, end, go in zip(arm.spec.arms[TAG], off, ends, far) if go]
        if not todo and min(hand.low(q + s * off, .04) for s in np.linspace(0., 1., 6)) < ABOVE:
            todo = ["lift the hand a little higher above the table"]
        here = (arm.clock() if here is None else here) if not todo and dumb.any() else None
        if here is not None:
            todo = [f"{WAYS[j.name][int(x < 0)]} a little and back" for j, x, d in zip(arm.spec.arms[TAG], off, dumb) if d] if not dumb.all() else ["move every joint of the arm a little and back"]
        stuck = [i for i, d in zip(arm.ids, dumb) if d] if not dumb.all() and not (far & ~dumb).any() else []       # all that is left to do. None has changed: nobody has moved the arm yet
        text = "; ".join(todo) or "THERE. Go on holding it by the forearm, fingers out of the joints and the jaw, and press Enter with the other hand: torque comes on"
        if stuck:
            text += f" (servo {in_a_row(stuck)} has not shown yet that its place is read. If you did move that joint and this line stays, press any key)"
        if text != said and (here is None or arm.clock() - here >= READS_S):
            tell("  " + text)
            said = text
        if arm.key_at is not None:
            if stuck and text == said:              # the screen has asked for exactly this
                arm.fail("bad_reading", f"servo {in_a_row(stuck)} read the same place from the start on until a key was pressed. If that joint was moved by hand, its encoder is stuck")
            arm.fail("owner_key", "stop key")
        if keys.enter.is_set():
            if not todo:
                return
            keys.wait()                             # too early
        arm.sleep(.2)


class Held:
    """Around a controller of the real arm. Torque comes on while the owner still holds the arm up, and the arm keeps that pose until
    they have let go and press Enter, which counts only once the screen has said so, LET_GO_S later. Then it moves slowly to the exact start pose and weighs itself against its model, there and once more folded back with the
    hand swung to one side: servos 3 and 4 carry the most in the first pose, servos 2 and 5 in the second; 1 and 6 carry nothing in any. Every load stop and every feeling for
    the table rests on these readings, and one that is wrong is wrong from the start. The trembling goes on meanwhile, so the mean of whole swings holds hardly any friction.
    It also tells how much load goes with how much lag, which arm.robot compares from then on."""

    def __init__(self, inner, arm, keys, q0):
        self.inner, self.arm, self.keys, self.q0 = inner, arm, keys, np.array(q0)
        self.went = False                           # has the controller itself begun?
        self.stage, self.q, self.rows, self.rest, self.proved, self.speed = "hold", None, [], None, None, 0.
        self.since, self.early, self.counts = None, False, False        # since when nobody has pressed Enter; has it come too early once? does it count by now?
        self.todo = [("to start", self.q0, False), ("weigh", self.q0, True), ("lean back", self.q0 + LEAN, False), ("weigh again", self.q0 + LEAN, True), ("back", self.q0, False)]
        self.on, self.named = None, False           # since when there is torque; has the screen named a joint that does not follow yet?
        self.quiet, self.warned = 0., False         # s for which not every joint trembled once Enter counted, less those in which they did; has the screen said so?
        self.trim = None                            # what the goals lead the command by at the start pose. Folded back the sag is another one, and with that the hand came down up to 10 mm beside the plate
        self.scales = {}                            # servo: what it says, what its share of the arm's weight asks for, both in shares of full scale
        self.known = arm.config.profile.get("loadScale", {})
        self.trusted, self.doubts, self.away, trip = None, {}, False, arm.trip          # the last pose before any doubt; every rule that spoke, with what it said: the arm itself keeps only the first
        self.sure = None                            # had every encoder followed the trembling when the first rule spoke? About 1.5 s after the torque all of them have
        self.shaken = None                          # did every joint tremble when the arm had checked itself (CHECK_S)?

        def heard(rule, detail):
            self.look_back()
            self.doubts.setdefault(rule, detail)
            if self.keys is not None:
                self.keys.waiting = False           # no Enter means "go on" any more: the screen is about to ask for any key, and Enter is the one that the owner has just used
            trip(rule, detail)
        arm.trip = heard

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def step(self, r):
        if not self.doubts:
            self.trusted = r.q[TAG].copy()
        if self.stage == "go":
            return self.inner.step(r)
        if self.q is None:
            self.q, self.t = r.q[TAG].copy(), r.t
            self.goal = self.q
            self.jaw = api.Grip(float(np.clip(r.jaw[TAG], 0., self.arm.spec.jaws[TAG].max_open)))
            self.since = self.on = r.t
            self.keys.wait()
            self.arm.tell("  Torque is on and the arm holds itself, trembling on purpose: a little at first, and more in a joint that does not move yet. Let go gently, but at once, take both hands away and go back to YOUR PLACE, one hand at the power switch.\n"
                          "  If you go on holding it, and above all if you push or lift it, it may let go by itself.\n"
                          f"  Enter does nothing for the first {LET_GO_S:.0f} seconds. It counts only once every joint has followed the trembling, and the screen says when; if one has not by then, the torque goes and the arm falls.\n"
                          "  ANY other key cuts the torque: the arm falls.")
            return api.Command(t=r.t, q={TAG: self.q}, jaw={TAG: self.jaw}, phase="hold")
        dt, self.t = min(r.t - self.t, .1), r.t
        if self.stage == "hold":
            self.follows(r.t - self.on)
            self.leans(dt)
            if self.keys.enter.is_set():
                if self.counts and self.quiet:
                    self.arm.tell("  Not now: the arm does not tremble. Hands off the arm, and wait until it does.")
                    self.keys.wait()
                elif self.counts:
                    self.turn(r)
                else:
                    if not self.early or r.t - self.since > .5:       # said once while the key is held down
                        self.arm.tell(f"  Too early: let go first, go back to YOUR PLACE, then press Enter. It counts again in {LET_GO_S:.0f} seconds; the screen says when.")
                    self.since, self.early = r.t, True
                    self.keys.wait()
            elif not self.counts and r.t - self.since >= LET_GO_S and not self.dumb():
                self.counts = True
                self.arm.tell("  Enter starts the motion now. Press it only at YOUR PLACE, both hands off the arm. After it any key at all cuts the torque: the arm falls.")
        elif np.abs(self.q - self.goal).max() < 1e-9:
            if not self.resting:
                self.turn(r)
            else:
                self.rest = r.t if self.rest is None else self.rest
                if r.fresh:
                    self.rows.append((r.t, r.load[TAG], self.arm.put - r.q[TAG]))
                if r.t - self.rest >= SETTLE_S + self.swings() * self.arm.swing_s():
                    self.weigh(r)
                    self.turn(r)
        if self.stage == "go":
            return self.inner.step(r)
        if self.stage == "back":
            self.arm.trim = self.arm.trim + np.clip(self.trim - self.arm.trim, -.04 * dt, .04 * dt)
        self.q = self.q + np.clip(self.goal - self.q, -self.speed * dt, self.speed * dt)
        return api.Command(t=r.t, q={TAG: self.q}, jaw={TAG: self.jaw}, phase=self.stage)

    def dumb(self):
        """Servos whose reading has not followed the trembling for long enough yet, or does not go along with it now, by arm/robot.py's own measures"""
        return [i for i, s, u in zip(self.arm.ids, self.arm.proved, self.arm.unlike) if s < self.arm.limits.proven[1] or u]

    def follows(self, on):
        """Torque is on for ``on`` seconds and nobody has started the motion. Has every joint shown by then that its place is read? If not, the screen names it, and after LET_GO_S, before any Enter counts, the torque goes."""
        dumb = self.dumb() if on >= WARN_S and not self.counts else []
        if not dumb:
            return
        a, load = self.arm, np.mean([x[2] for x in self.arm.lately], axis=0) if self.arm.lately else np.zeros(6)
        k = int(np.argmax(np.abs(load) / a.touch))
        still = not a.gate[np.isin(a.ids[:6], dumb)].any() and abs(load[k]) >= a.touch[k]       # arm/robot.py lets no joint tremble that has not followed yet while one pushes so hard: then it had no chance, and none may be blamed
        if on >= LET_GO_S:
            a.trip("frozen", f"in the first {LET_GO_S:.0f} seconds with torque nothing could tremble, because {named([a.ids[k]])} pushed with load {load[k]:+.2f} all the time: something leans on the arm, or its load readings are too large"
                   if still else f"{named(dumb)} {STIFF} in the first {LET_GO_S:.0f} seconds with torque: held fast, too stiff, or its encoder, horn or gears are broken")
        if not self.named:
            self.named = True
            a.tell(f"  Not yet: {'the arm cannot tremble, because something leans on it' if still else named(dumb) + f' {STIFF} so far'}. If you still hold the arm, hands off now and step back. If that does not change within {LET_GO_S - on:.0f} seconds, the torque goes and the arm falls.")

    def leans(self, dt):
        """Enter counts already and the owner has not pressed it yet. Does the arm go on trembling? If a joint pushes too hard for that, no encoder shows any more that it lives"""
        a = self.arm
        self.quiet = max(0., self.quiet + (-dt if (a.gate >= 1.).all() else dt)) if self.counts else 0.
        if self.quiet < 1.:
            self.warned = self.warned and self.quiet > 0.
            return
        load = np.mean([x[2] for x in a.lately], axis=0) if a.lately else np.zeros(6)
        k = int(np.argmax(np.abs(load) / a.touch))
        if self.quiet >= LEANS_S:
            a.trip("frozen", f"for {LEANS_S:.0f} seconds nothing could tremble, because {named([a.ids[k]])} pushed with load {load[k]:+.2f}: something leans on the arm, or an encoder stands still")
        if not self.warned:
            self.warned = True
            a.tell(f"  The arm cannot tremble any more, because {named([a.ids[k]])} pushes against something. If your hand is on it, take it away and step back. If that does not change within {LEANS_S - self.quiet:.0f} seconds, the torque goes and the arm falls.")

    def look_back(self):
        """Has every encoder of the arm proved itself? Judged once, at the first doubt: the arm trembles on while it waits, and an encoder that proves itself only then must not turn a no into a yes."""
        if self.sure is None:
            self.sure = not self.dumb()
        return self.sure

    def checking(self):
        """Is it too early to ask for a hand, because an encoder that froze before the doubt may not have shown yet?"""
        return self.arm.held_at is not None and self.arm.clock() - self.arm.held_at < CHECK_S

    def hand_may_come(self):
        """The arm holds still in doubt. May the screen ask for a hand? Only if every doubt so far and the stage are among those that allow it (HAND, STAGES), every encoder had proved itself before the first
        doubt (look_back), every joint trembles once the arm has checked itself (else nobody sees an encoder that freezes while somebody walks there), and the hand was in front of the base before the doubt and still
        is. Asked again in every cycle, for another doubt may join the first; once the answer was no it stays no. The trembling is judged once: it stops when the hand takes hold."""
        a = self.arm
        if self.shaken is None and a.held_at is not None and not self.checking():
            self.shaken = bool((a.gate >= 1.).all())
        known = self.look_back() and self.shaken is not False and {a.rule, *self.doubts} <= HAND.keys() and self.stage in STAGES and in_front(a, self.trusted) and in_front(a, a.reading.q[TAG])
        self.away = self.away or not known
        return not self.away

    def turn(self, r):
        """On to the next stage."""
        self.rest, self.rows = None, []
        if self.todo:
            self.stage, self.goal, self.resting = self.todo.pop(0)
            self.speed = SLOWLY if self.stage == "to start" else FOLDING
        else:
            self.judge(r)
            self.stage, self.went = "go", True

    def swings(self):
        """Whole swings that hold enough readings"""
        return max(SWINGS, int(np.ceil(READINGS * self.arm.apart / self.arm.swing_s())))

    def weigh(self, r):
        t, load, lag = (np.array(x) for x in zip(*(x for x in self.rows if r.t - x[0] < self.swings() * self.arm.swing_s() - .25 * self.arm.apart)))
        each = np.gradient(t) / np.gradient(t).sum()    # so that a long cycle counts for as long as it was
        load, lag = each @ load, each @ lag
        asks = self.arm.kin[TAG].gravity(self.goal) / [j.effort for j in self.arm.spec.arms[TAG]]
        for k in np.flatnonzero(np.abs(asks) >= CARRIES):
            i = self.arm.ids[k]
            if i not in self.scales or abs(self.scales[i]["weight"]) < abs(asks[k]):
                self.scales[i] = dict(says=round(float(load[k]), 4), weight=round(float(asks[k]), 4), scale=round(float(load[k] / asks[k]), 3), lag_mrad=round(1e3 * float(lag[k]), 2))
        if self.stage == "weigh":
            self.trim = self.arm.trim.copy()
        self.heaviest = int(np.argmax(np.abs(asks)))

    def judge(self, r):
        """Back at the start pose: there the hand is low, and where the owner held it before."""
        wrong = []
        for i, x in sorted(self.scales.items()):
            was = self.known.get(str(i))
            least, most = SCALE if was else FIRST
            if not least <= x["scale"] / (was or 1.) <= most:
                wrong.append(f"servo {i} reports {x['says']:+.2f} where " + (f"it reported {was * x['weight']:+.2f} at the calibration" if was else f"the arm's weight asks for {x['weight']:+.2f}"))
        self.proved = dict(scales={str(i): x for i, x in sorted(self.scales.items())}, compared_with=self.known or "the model")
        x = self.scales[self.arm.ids[self.heaviest]]
        lag = 1e-3 * x["lag_mrad"]
        if abs(lag) > 2. / 651.9 and x["says"] / lag > 0. and not wrong:        # below two ticks of lag the model's number stays. For all servos alike: they run the same firmware with the same gains, an assumption
            ratio = float(x["says"] / lag / self.arm.stiff[self.heaviest])
            self.arm.stiff = self.arm.stiff * ratio
            self.proved["load_per_lag"] = round(ratio, 3)
            if not .6 < ratio < 1.7:
                self.arm.tell(f"  The load readings are {ratio:.1f} times what the model expects for this lag. The arm goes on; tell the agent before the next try.")
        if self.arm.listener:
            self.arm.listener.event(r.t, "weighed", **self.proved)
        if wrong:
            self.arm.wait_for_hand("weighed", "the arm has weighed itself, and " + "; ".join(wrong) + ": no load stop would work with that")


def fingerprint(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def tries(out, prediction, kind):
    path = Path(out) / "tries.jsonl"
    done = record.lines(path) if path.exists() else []
    key = (Path(prediction).stem, kind)
    return path, [r for r in done if (r["request"]["set"], r["request"]["task"]) == key]


def same_prediction(out, prediction):
    """Refuses a prediction file that is not the one the earlier tries of any object were made for."""
    path, name = Path(out) / "tries.jsonl", Path(prediction).stem
    done = record.lines(path, lambda s: None) if path.exists() else []
    old = {r["hashes"].get("prediction") for r in done if r["request"]["set"] == name} - {fingerprint(prediction)}
    if old:
        raise setup.Refused(f"{prediction} is not the file that the earlier tries in {path} were made for. A new prediction needs a new name.")


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds")


def free_id(folder, name):
    """An id is used once: after 03 broke off comes 03b, then 03c, after 03z comes 03aa, and so on without an end."""
    letters = "abcdefghijklmnopqrstuvwxyz"
    ends = itertools.chain(["", *letters[1:]], ("".join(x) for n in itertools.count(2) for x in itertools.product(letters, repeat=n)))
    there = {p.name for p in Path(folder).glob(f"{glob.escape(name)}*.jsonl")}
    return next(name + s for s in ends if f"{name}{s}.jsonl" not in there)


def set_aside(path):
    """The log of a run whose motion never began goes to the folder not-started, so that its id stays free. Unlike a rename a link never takes the place of a file that is there -> where it is now"""
    folder = path.parent / "not-started"
    folder.mkdir(exist_ok=True)
    for _ in range(100):
        new = folder / f"{path.stem}-{datetime.datetime.now():%Y%m%d%H%M%S%f}.jsonl"
        try:
            os.link(path, new)
        except FileExistsError:
            time.sleep(.001)
            continue
        path.unlink()
        return new
    return path                                     # it stays where it is, and the next run gets another id


def filmed(trial, ask):
    """-> the film's name for the record, or why there is none"""
    print(f"  This trial's id. Write it on the card and give the film this name:\n{trial}", flush=True)
    why = ask("  Phone on its stand, card in view, film running, one take? Enter for yes, or type why there is no film ").strip()
    return f"skipped: {why}" if why else f"{trial}.mp4"


def watched(arm, c, q0, folder, trial, ask=input, **head):
    """Every motion of the real arm. The film runs before anybody touches the arm; then the owner brings the limp arm to the start pose,
    torque comes on while they hold it, they let go, Enter starts, and any key stops it. The stop key works from the first to the last
    moment with torque, whatever else goes wrong. -> (reason, what the record says of the trial, did the motion itself begin)"""
    film = filmed(trial, ask)
    told = dict(trial=trial, film=film, started_at=now())
    if arm.state == "disconnected":
        arm.connect_only()
    path = Path(folder) / f"{trial}.jsonl"
    log, held, broke, say = trial_log(arm, path, **head, **told), Held(c, arm, None, q0), None, arm.tell
    log.held, arm.tell = held, lambda text: say(in_words(text, held))
    free = setup.FREE_PLATE_MM if (head.get("test") or {}).get("object") == "plate" else setup.FREE_MM
    print(f"  Before you take the arm, look from YOUR PLACE: is anybody or anything BEHIND the base, within {free} mm of the turning axis? In its first 20 seconds every motion folds the arm back over its own base, hand to "
          "the left, to weigh itself, and a stop then drops it BACKWARDS. Once it has torque, never lean over it or walk round it to look.\n"
          "  Then stand at its right side, not behind it. Take it by the forearm with one hand, fingers out of the joints and the jaw, and bring it to the start pose. On the way swing the whole arm a little to and fro, "
          "and with the other hand swing, tip and turn its hand: there is no torque before every joint has moved. It has none yet and falls if you let go.", flush=True)
    with StopKey(sys.stdin.fileno(), arm.key) as held.keys:
        try:
            guide(arm, q0, held.keys, arm.tell)
            why = play.run(arm, held, log)
        except api.Stopped as stop:
            why = stop.reason
        except BaseException as e:                  # a mistake in the code, a full disk. play.run has stopped the arm already
            broke = e
            arm.stop("internal", f"the program broke off: {type(e).__name__}: {e}")
            why = arm.why[0]
        cut = arm.why[2] is True or arm.keep_cutting(20.)       # with the key still alive
    arm.tell(f"Stopped: {why}{', ' + arm.why[1] if arm.why[1] else ''}. " + ("Torque off is confirmed." if cut else robot.CUT_POWER) +
             (f" No key came for {arm.comes:.0f} seconds, so it let go by itself." if None not in (arm.held_at, arm.stopped_at, arm.comes) and arm.stopped_at - arm.held_at > arm.comes else ""))
    if late := slow(arm.beat_ms()):
        arm.tell(late)
    try:
        log.end(arm.reading.t if arm.reading else 0., outcome=c.outcome, stop=why, began=held.went, again=again(arm, why), sentence=sentence(arm), rule=arm.rule, stage=held.stage, doubts=held.doubts, proved=arm.proved)
    except (OSError, ValueError) as e:
        arm.tell(f"The log could not be finished: {e}")
    if not held.went:
        try:
            path = set_aside(path)
        except OSError as e:                        # it stays where it is, and the next run gets another id
            arm.tell(f"The log stays at {near(path)}: {e}")
    if arm.rule == "frozen" and held.stage == "hold" and "nothing could tremble" not in arm.why[1]:         # that sentence says itself that something leans on the arm
        arm.tell(NOBODY)
    if not again(arm, why):
        print(f"  For the agent, later: python -m arm.run why {near(path)}", flush=True)
    if broke:
        raise broke
    if not cut:                                     # what comes next sends the owner to the table, to look at the object or to place the next one
        ask("  Do not go near the arm yet. Switch its power off, from YOUR PLACE: it falls. Enter once it is off ")
    return why, dict(told, ended_at=now(), proof=held.proved, **({} if held.went else dict(stage=held.stage))), held.went


def near(path):
    """A path as somebody in this checkout would type it"""
    path = Path(path).resolve()
    return path.relative_to(HERE.parent) if path.is_relative_to(HERE.parent) else path


def slow(beat):
    """beat: median, 99th percentile and longest round of the program, ms. The arm goes on when the laptop gets slow in the middle of a motion, because every rule counts seconds and
    a stop would let it fall for nothing; but it tracks worse then, and the forecast knows nothing of that. So it is told afterwards."""
    return "" if not beat or beat[1] <= SLOW_MS else (f"The laptop was too slow for a while: a round of the program took {beat[0]:.0f} ms in the middle and up to {beat[2]:.0f}, where 40 is right. The try counts. Before the next one, close "
                                                      "other programs, plug in the charger, and let the laptop cool.")


class Log(trial.ArmStream):
    """While the arm holds still in doubt it also says, with a beep every AGAIN_S, for how long the arm will still wait. (arm/robot.py beeps once and waits for ``comes`` seconds.)
    held: the Held around the controller, which knows whether a hand may come. Without it none may"""
    said = held = None
    asked = checked = False                         # has the screen asked for a hand? has it said that the arm checks itself first?

    def command(self, c, raw=None):
        super().command(c, raw)
        if self.arm.held_at is None or self.arm.comes is None:
            return
        left = self.arm.comes - (self.arm.clock() - self.arm.held_at)
        n, come = int(np.ceil(left / AGAIN_S)), self.held is not None and self.held.hand_may_come()
        if come and self.held.checking():
            self.checked = True
            return
        if self.checked:                            # that is over, or something else is in doubt too. Now the order itself, see in_words
            self.arm.tell(f"{HOLDS}{self.arm.doubt[1] if come else list(self.held.doubts.values())[-1]}.\n")
            self.checked = False
        if self.asked and not come:                 # since then something else is in doubt
            self.arm.tell(f"\a*** STAY AWAY NOW, ITS POSE IS NOT CERTAIN ANY MORE: {list(self.held.doubts.values())[-1]}.\n    Do not go to it and do not take hold of it. If you are near it, hands off and step back. From YOUR PLACE "
                          f"press any key: it falls, perhaps BACKWARDS. {left:.0f} seconds left. ***")
            self.said, self.asked = n, False
        elif n != self.said and n > 0 and not come:
            self.arm.tell(f"    It waits for {left:.0f} seconds. Press a key now, from YOUR PLACE." if self.said is None else
                          f"\a    STAY AWAY and press any key. {n * AGAIN_S:.0f} seconds left" + ("." if n > 1 else ", then it lets go by itself and falls, perhaps BACKWARDS."))
            self.said = n
        elif n != self.said and n > 0:
            self.asked = True
            self.arm.tell(f"    It waits for {left:.0f} seconds. Go to it now, within half a minute: a servo that grows hot may not be noticed." if self.said is None else
                          f"\a    Still waiting for your hand: {n * AGAIN_S:.0f} seconds left" + ("." if n > 1 else ". If you do not have hold of it now, stay away: it lets go by itself, and it falls."))
            self.said = n


def trial_log(arm, path, controller, **head):
    return Log(path, trial.header(arm, controller, **head), arm)


def real_try(arm, test, sheet, at, folder, name, ask=input, options=None):
    c = player.make(at, arm.spec, arm.kin, **(options or {}))
    arm.trims = not c.level                         # as arm.trial does it: with that option, off by default, both would make up for the same sag
    why, told, went = watched(arm, c, c.segs[0].path[0], folder, name, ask, controller="arm.player", test=test, sheet=sheet)
    return why, c, told, went


def owner_try(open_arm, stem, kind, n, test, sheet, options, folder, name, ask=input):
    """One try the way the owner does it, on the real arm or in a rehearsal -> its run/1 record. Raises Refused if the motion never began."""
    ask("  Place the object, clear the table, nobody and nothing behind the base, no hand under the arm, one hand at the power switch. Enter ")
    with open_arm() as arm:
        why, c, told, went = real_try(arm, test, sheet, trial.place(test, sheet), folder, name, ask, options)
    if not went:
        raise setup.Refused(f"{never(told)} ({sentence(arm)}), so this is no try and {name} stays free." + ("" if again(arm, why) else "\n" + SHOW))
    said = [ask(f"  {q}{SLOT * (kind == 'plate' and q is QUESTIONS[2])} y/n ").strip().lower() == "y" for q in QUESTIONS]
    worked = why == "done" and c.outcome == "finished" and all(said)
    phase = c.segs[min(c.k, len(c.segs) - 1)].phase
    r = dict(format=record.RUN, source=arm.config.source, request=dict(set=stem, index=n, task=kind, cell="sheet", familiar=True, test=test),
             controller="arm.player", options=options, body=arm.spec.name, hand=arm.config.jaw, stepper="none", executed=True, delivered=worked, strict=worked,
             condition=dict.fromkeys(record.CONDITION), cause=trial.cause_of(why, c.outcome, phase, worked), refusal=None,
             events=[] if worked else [why if why != "done" else c.outcome], event_s={}, plan_s=0., sim_s=0., duration_s=arm.reading.t,
             metrics=dict(owner_said=said, stop=why, detail=arm.why[1], torque_cut=arm.why[2], held_still=arm.held_at is not None, cycle_ms=arm.beat_ms(), outcome=c.outcome, phase=phase, again=again(arm, why), sentence=sentence(arm)),
             hashes=dict(code=trial.plays_hash()), **told)
    return record.check(record.clean(r))


def next_try(a, config, p, ask=input):
    """One try -> its run/1 record, or None when all are done."""
    todo, options = p["objects"][a.object]["tests"], p["objects"][a.object]["options"]
    same_prediction(a.out, a.prediction)
    path, done = tries(a.out, a.prediction, a.object)
    n = len(done)
    if n >= len(todo):
        return None
    test, sheet = todo[n], trial.nominal_sheet() if p["sheet"] is None else np.array(p["sheet"])
    path.parent.mkdir(parents=True, exist_ok=True)
    name = free_id(path.parent, f"{Path(a.prediction).stem}-{a.object}-{n:02d}")
    if n == 0:
        print(expects(a.object, p["objects"][a.object]))
    print(f"Try {n + 1} of {len(todo)}: {placing(test)}", flush=True)
    if config.source == "mock":
        condition, told = predict.draw(p["ranges"], a.hidden_arm), dict(trial=name, film="skipped: mock arm", started_at=now())
        r = trial.run(test, config, dict(condition, name="hidden"), 1000 * a.hidden_arm + n, sheet, a.hidden_arm, Path(a.prediction).stem, n,
                      path.parent / f"{name}.jsonl", None if a.fast else path.parent / name, options=options, head=dict(trial=name, started_at=told["started_at"]))
        r.update(told, ended_at=now())
    else:
        r = owner_try(lambda: owner_arm(a.url, a.owner_at_the_switch), Path(a.prediction).stem, a.object, n, test, sheet, options, path.parent, name, ask)
    r["hashes"]["prediction"] = fingerprint(a.prediction)
    record.append(path, r)
    return r


def placing(test):
    """Where the object goes, in words that need no knowledge of the code."""
    how = {"block": "standing up, its long side " + ("up" if test["turn"] else "across") + " the page",
           "spoon": "lying, its handle's middle on the cross and the handle " + ("up" if test["turn"] else "across") + " the page, the bowl " + ("away from the arm" if test["turn"] else "to the right"),
           "plate": "upright in the rack, the side one eats from towards the arm"}[test["object"]]
    return f"{test['object']} on {test['pick']}, {how}; goal {test['goal']}"


def rehearse(kind, ask=input, out=None):
    """The owner's whole try without the arm: the same questions, keys and records, on a mock arm behind the same bridge code. Kept apart, in private/rehearsal, or in ``out``: tests use no name of the owner's."""
    import tempfile
    test = {"block": dict(object="block", pick="P4", goal="P6", turn=90), "spoon": dict(object="spoon", pick="P5", goal="P8", turn=90),
            "plate": dict(object="plate", pick="P4", goal="P4", turn=0)}[kind]
    folder, options = Path(out or HERE.parent / "private" / "rehearsal"), predict.OPTIONS.get(kind, {})
    folder.mkdir(parents=True, exist_ok=True)
    config, sheet = setup.mock_config(), trial.nominal_sheet()
    world, _ = trial.scene(test, {}, 1, sheet)
    print(f"REHEARSAL on a mock arm. Nothing real moves.\n{placing(test)}", flush=True)
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        r = owner_try(lambda: mock_arm(world, player.home(trial.kinematics(config.jaw)), tmp), "rehearsal", kind, 0, test, sheet, options, folder, free_id(folder, f"rehearsal-{kind}-00"), ask)
    print(json.dumps(r["metrics"]))
    if not r["metrics"]["again"]:
        print(f"Stopped by {r['metrics']['sentence']}.\n{SHOW}")
    return r


def ports():
    """Names of the serial ports that Linux shows now. Nothing is opened."""
    found = [p for pattern in ("ttyACM*", "ttyUSB*") for p in sorted(Path("/dev").glob(pattern))]
    for p in found:
        same = [q for q in Path("/dev/serial/by-id").glob("*") if q.resolve() == p] if Path("/dev/serial/by-id").exists() else []
        print(p, "  may be opened" if os.access(p, os.R_OK | os.W_OK) else "  no permission", *(q.name for q in same))
    if not found:
        print("No USB serial port. Plug the arm's USB cable in and run this again.\nIf it stays like this with the cable in: Ubuntu's brltty, a service for Braille displays, takes "
              "adapters with a CH340 chip for itself. sudo apt remove brltty frees them, if you do not need it.")
    return found


def alone():
    """Before the arm's USB cable goes in. -> whether nothing that could write to its port is known to run"""
    busy, agents = setup.queue_at_work(), setup.agents_running()
    if busy:
        print(f"NOT YET: the simulation queue is not at rest ({' and '.join(busy)}). Type python -m simq pause and wait until it says so.")
    if agents:
        print("NOT YET: programs of an agent run: " + setup.few(agents) + ". Close them, also in editors, and restart the laptop: what an agent started goes on without it.")
    if not busy and not agents:
        print("The queue is at rest and no agent runs. The arm's USB cable may go in.")
    return not busy and not agents


def first_words(ask=input):
    """The things that only the owner can say, into private/arm.json. The rest of that file is written by arm.calibrate and arm.fit. The labels come first, while the power supply is still off: a servo for 7.4 V may not
    survive the first second on 12 V. They are asked for once: as long as the file says so, not again."""
    agent = setup.agent_near(os.environ)
    if agent:
        raise setup.Refused(f"This is for the owner, in a terminal of their own ({agent}).")
    old = json.loads(setup.OWNER.read_text()) if setup.OWNER.exists() else dict(profile="new")
    if old.get("labels_read") is not True:
        print("Is the arm's power supply still off? It stays off until every label is read. They must say:\n" + "\n".join(f"  - {x}" for x in setup.LABELS))
        if ask("Did you read all eight, seven servos and the supply, and does each say that? Type yes: ").strip().lower() != "yes":
            raise setup.Refused("Nothing was written. The power supply stays off, and pull its plug out of the arm. Show an agent a photo of each label that says something else (C001, C044, C046, 5 V, 6 V, 7.4 V, 6-9 V) or that cannot be read.")
        old["labels_read"] = True
    found = ports()
    if not found:
        return
    names = [str(next((q for q in Path("/dev/serial/by-id").glob("*") if q.resolve() == p), p)) for p in found]
    port = names[0]
    if len(names) > 1:
        print("More than one. Pull the arm's USB cable, run this again, and see which one is missing.")
        port = names[int(ask("Number of the arm's port, counted from 1: ")) - 1]
    if ask(f"The arm is on {port}. Is all of this true? The base {setup.ASK['base_fixed'].removeprefix('true once the base ')}. Type yes: ").strip().lower() != "yes":
        raise setup.Refused("Nothing was written. Fix the base first.")
    setup.OWNER.parent.mkdir(exist_ok=True)
    setup.OWNER.write_text(json.dumps(dict(old, base_fixed=True, port=port), indent=1) + "\n")
    print(f"Written to {setup.OWNER}. The arm's power supply may be switched on now.")


def score(prediction, out, p):
    """Tries against the frozen numbers. Says "real" only for real tries."""
    rows = []
    for kind, o in p["objects"].items():
        path, done = tries(out, prediction, kind)
        with_result = {r.get("trial") for r in done}
        broken = sorted(x.stem for x in path.parent.glob(f"{Path(prediction).stem}-{kind}-*.jsonl") if x.stem not in with_result)
        if done or broken:
            k, n = sum(r["delivered"] for r in done), len(done)
            rows.append(dict(object=kind, source=sorted({r["source"] for r in done}), worked=k, tries=n, of=len(o["tests"]), broke_off_without_result=broken, expected_rate=o["expected_rate"],
                             within_15_points=abs(k / n - o["expected_rate"]) <= predict.MARGIN if n == len(o["tests"]) else None,
                             inside_twenty_tries_90=o["twenty_tries_90"][0] <= k <= o["twenty_tries_90"][1] if n == len(o["tests"]) else None,
                             prediction=p["status"], predictions_used=len({r["hashes"].get("prediction") for r in done}), of_this_file=all(r["hashes"].get("prediction") == fingerprint(prediction) for r in done)))
    return rows


def forecast(path):
    """-> the file of --prediction

    :raises Refused: in plain words, if it is not there or something else"""
    where = "Type --prediction arm/predictions/ID.json, with the file name that the agent gave you in step 9 of the page. "
    there = sorted(p.name for p in predict.FOLDER.glob("*.json"))
    where += f"There are now: {', '.join(there)}." if there else "No forecast has been made yet."
    if not path or not Path(path).is_file():
        raise setup.Refused((f"There is no file {path}. " if path else "Which forecast? ") + where)
    try:
        p = json.loads(Path(path).read_text())
    except ValueError:
        p = None
    if not isinstance(p, dict) or not {"objects", "status"} <= p.keys():
        raise setup.Refused(f"{path} is no forecast. " + where)
    return p


def plate_waits(prediction, out, p):
    """The arm pushes against the plate's rack. So on the real arm the plate waits until the block had all its tries and landed within predict.MARGIN of its forecast: before that the simulator has not shown that it
    knows this arm. Until 27 December 2026 it waited for the spoon too. The most likely object now comes first, and the spoon, which will often be missed, says little about the arm.

    :raises Refused: with what is missing"""
    x = next((r for r in score(prediction, out, p) if r["object"] == "block"), None)
    if not (x and x["within_15_points"]):
        raise setup.Refused("The plate comes after the block, once that has landed within 15 points of its forecast: the block " +
                            ("has not had all its tries" if x is None or x["within_15_points"] is None else f"worked in {x['worked']} of {x['tries']} tries and {100 * x['expected_rate']:.0f}% was expected") +
                            ". Show the agent the output of arm.run score.")


def job(p):
    """simq entry: a rehearsal. A hidden mock arm does all tries of one object through the same runner, on made-up time."""
    import tempfile
    config = setup.mock_config()
    path = Path(p["prediction"])
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        a = argparse.Namespace(prediction=str(path), object=p["object"], out=tmp, hidden_arm=p["hidden_arm"], fast=True)
        pred = json.loads(path.read_text())
        if pred["code"] != trial.plays_hash():
            raise ValueError("prediction made with other code")
        runs = []
        while (r := next_try(a, config, pred)) is not None:
            runs.append(r)
        return dict(runs=runs, score=score(a.prediction, tmp, pred), hidden=runs[0]["condition"])


def milestone(p):
    """simq entry: the owner's step 5 played out on a hidden mock arm. p: object, seed, condition, arms.
    Calibrate it by the touches, correct its zeros, predict from the fit, then let it do the 20 tries and compare. The log of the first try is kept for film clip 6."""
    import tempfile
    from . import calibrate, fit
    from .bf.grid import recommended_placement
    place = np.random.default_rng([p["seed"], 9]).uniform(-1., 1., 3) * [.01, .01, .05]
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        why, zero = calibrate.hidden_arm(tmp, p["condition"], p["seed"], place_error=place, moves=False)
        f = fit.fit(tmp)
    if why != ("done", "finished"):
        return dict(p, stopped=why)
    jobs = [j for j in predict.jobs(f, None, arms=p["arms"]) if j["object"] == p["object"]]
    told = predict.job(jobs[0])
    if not told["tests"]:
        return dict(p, ranges=jobs[0]["ranges"], refused=told["places_refused"])
    left = [z - f["measured"]["touch"]["zero"].get(n, dict(value=0.))["value"] * (f"zero_mrad.{n}" not in f["unknown"]) for n, z in zip(robot.K.JOINTS, zero)]
    true, sheet = calibrate.frames.planar(*place, 0.) @ recommended_placement("left")["T_base_S"], np.array(f["sheet"])
    condition, runs, kept = dict(p["condition"], name="hidden", zero=left), [], None
    for i, t in enumerate(told["tests"]):
        log = Path(os.environ["SIMQ_OUT"]) / f"{p['object']}-{p['seed']}-00.jsonl" if i == 0 and "SIMQ_OUT" in os.environ else None
        if log:
            log.unlink(missing_ok=True)             # half a log from an attempt the queue stopped
        runs.append(trial.run(t, setup.mock_config(), condition, 1000 * p["seed"] + i, sheet, name="arm-milestone", index=i, true_sheet=true, options=told["options"], stream=log))
        if log:
            kept = dict(log=str(log), sha256=fingerprint(log), scene=record.clean(trial.scene(t, condition, 1000 * p["seed"] + i, true)[0]), final=runs[0]["hashes"]["final"])
    k, per = sum(r["delivered"] for r in runs), [a["worked"] for a in told["arms"]]
    rate = float(np.mean(per)) / len(runs)
    return dict(p, runs=runs, first_try=kept, ranges=jobs[0]["ranges"], assumed=jobs[0]["assumed"], zero_left_mrad=(1e3 * np.array(left)).round(2).tolist(), expected_rate=round(rate, 3),
                per_arm=per, worked=k, tries=len(runs), within_15_points=abs(k / len(runs) - rate) <= predict.MARGIN)


HARDER = {                  # than anything the forecast believes in
    "ordinary": dict(), "slippery fingers": dict(mu_scale=.5), "stiff joints": dict(friction_scale=3.5), "zeros far off": dict(deg=15.),
    "all three": dict(mu_scale=.5, friction_scale=3.5, deg=15.)}


def paper(condition, seed):
    """Sheets K3 and K5 as the owner might fill them in for this arm: about 1 kg of press, both readings to 10 g, and 6% of scatter (a guess)."""
    from . import checklist, player
    from .simbus import OBJECTS
    r, out = np.random.default_rng([seed, 5]), checklist.blanks()
    b = [1e3 * x for x in player.SIZES["block"]]
    out["sizes_mm"].update(block_long=b[0], block_short=b[1], block_height=b[2])
    for row in out["slip"]:
        if row["object"] in ("block", "spoon"):         # the page asks for the block and one other at least
            press = 10. * round(100. + 10. * r.uniform(-1., 1.))
            row.update(press_g=press, pull_g=10. * round(.1 * press * condition["mu_scale"] * OBJECTS[row["object"]]["mu"] * (1. + .06 * r.normal())))
    return out


def day(p):
    """simq entry: the owner's first day as the page has it, on a hidden arm. p: seed, how (name in HARDER), arms (possible arms per forecast), objects.
    Joint check, sheet K5, touches, fit, the slow motion, fit again, and then forecast and 20 tries of each object. (Until pkg4-day40 the block came before the slow motion.)
    "warned": what was said before the first try of an object, by the joint check, arm.fit or the forecast (arm.run try prints that); fewer than 16 of 20 expected is a warning."""
    import tempfile
    from . import calibrate, fit
    more, r = dict(HARDER[p["how"]]), np.random.default_rng([p["seed"], 11])
    zero, condition = r.normal(0., np.radians(more.pop("deg", 5.)), 6), dict(predict.draw(predict.ASSUMED, p["seed"]), **more)
    condition.update(name="hidden", zero=zero.tolist(), pos_mm=0., low_mm=0.)          # the page's place is what the touches measure; it is off by itself
    out, hand = dict(p, condition=condition, objects={}, code=trial.plays_hash()), paper(condition, p["seed"])
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        found, said, f, config, page = calibrate.set_up(tmp, condition, p["seed"], hand)
        out.update(joint_check=found["ok"], said=said)
        if not f:
            return record.clean(out)
        out["zero_left_mrad"] = (1e3 * (calibrate.shifts(config.profile)[:6] - zero)).round(1).tolist()
        for n, kind in enumerate(p.get("objects", trial.OBJECTS)):
            if n == 0:                                  # step 7, before the first try
                world, _ = trial.scene(dict(object="block", pick="P1", goal="P2", turn=90), condition, p["seed"], page)
                arm, _ = trial.direct(config, dict(world, servos=setup.mock_profile()), player.home(trial.kin_for(robot.spec_for(config))))
                try:
                    out["slow_motion"] = calibrate.excite(arm, player.home(arm.kin[TAG]), Path(tmp) / "x-excite-00.jsonl")
                    out["slow_motion_said"] = arm.why[1]
                finally:
                    arm.close()
                f = fit.joint_check(tmp, fit.fit(tmp))
                out["weighed"] = f["measured"].get("weighed")
            job, = (j for j in predict.jobs(f, config.profile, hand, p["arms"]) if j["object"] == kind)
            told, seen = predict.job(job), f["measured"]
            k, tests = [a["worked"] for a in told["arms"]], told["tests"]
            words = ([fit.steady(seen["servo"])] if "servo" in seen else []) + ([fit.grip(seen["mu_scale"])] if kind == "block" and "mu_scale" in seen else [])
            words += [fit.spoon(seen["servo"], f.get("like"))] if kind == "spoon" and "servo" in seen else []
            words += [expects(kind, dict(expected_rate=np.mean(k) / TRIES, twenty_tries_90=[min(k), max(k)]))] if tests else []
            runs = [trial.run(t, config, condition, 1000 * p["seed"] + i, np.array(f["sheet"]), name="arm-day", index=i, true_sheet=page, options=told["options"], servos=setup.mock_profile()) for i, t in enumerate(tests)]
            out["objects"][kind] = dict(predict.counts(runs), expected_rate=round(float(np.mean(k)) / TRIES, 3) if tests else None, per_arm=k, places_refused=told["places_refused"], ranges=job["ranges"], assumed=job["assumed"],
                                        said=words, warned=not tests or any("NOT worth" in w or "WARNING" in w for w in words), details=sorted({r["metrics"].get("detail", "") for r in runs if not r["delivered"]}))
    return record.clean(out)


TRIES = predict.TRIES


def expects(kind, o):
    """What the owner reads before the first try of an object."""
    n = o["expected_rate"] * TRIES
    return (f"The simulator expects about {n:.0f} of {TRIES} tries with the {kind} to work, {o['twenty_tries_90'][0]} to {o['twenty_tries_90'][1]} are likely." +
            (" WARNING: that is few. A miss here is no surprise; ask the agent whether it is worth the time." if n < 16. else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("alone", "setup", "bridge", "rehearse", "try", "score", "why"))
    ap.add_argument("log", nargs="?", help="for why: a log, a folder of logs or a trial's id; without one the newest log under private")
    ap.add_argument("--prediction")
    ap.add_argument("--object", choices=trial.OBJECTS)
    ap.add_argument("--out", help="for rehearsals and tries on a mock arm only; the real ones go to private/tries")
    ap.add_argument("--url", default="ws://127.0.0.1:8765")
    ap.add_argument("--owner-at-the-switch", action="store_true")
    ap.add_argument("--hidden-arm", type=int, help="use a mock arm with errors drawn by this seed")
    ap.add_argument("--fast", action="store_true", help="mock arm only: made-up time, no bridge process")
    a = ap.parse_args()
    if a.log and a.do != "why":
        ap.error(f"{a.do} takes no {a.log}")
    if a.do == "why":
        from . import why
        print(why.report(a.log))
        return None
    if a.do == "alone":
        sys.exit(0 if alone() else 1)
    if a.do == "setup":
        first_words()
        return None
    if a.do == "bridge":
        setup.owner_present = a.owner_at_the_switch
        setup.guard(setup.owner_config(), setup.owner_present)
        from .bridge.__main__ import main as bridge
        b = link.BRIDGE
        sys.argv = ["arm.bridge", "--ws-port", a.url.rsplit(":", 1)[1], "--watchdog-ms", str(b["watchdogMs"]), "--max-load", str(b["maxLoad"]), "--torque-limit", str(b["limit"]),
                    "--speed", str(b["speed"]), "--accel", str(b["acceleration"]), "--min-voltage", str(b["minVoltage"])]
        print("Keep this terminal open while the arm has power. Closing it or Ctrl-C cuts the torque, and the arm falls.", flush=True)
        return bridge()
    if a.do == "rehearse":
        if a.out and Path(a.out).resolve().is_relative_to(OUT.resolve()):
            raise setup.Refused("Rehearsals never go where the real tries are: leave out --out, or name another folder.")
        rehearse(a.object or "block", out=a.out)
        return None
    if a.out and a.hidden_arm is None:
        raise setup.Refused(f"Real tries go to {OUT} and nowhere else, so that none can be left out.")
    a.out = a.out or OUT
    if a.do == "score":
        for r in score(a.prediction, a.out, forecast(a.prediction)):
            print(json.dumps(r))
        return None
    if a.hidden_arm is not None:
        config = setup.mock_config()
        if Path(a.out).resolve() == OUT.resolve():
            raise setup.Refused("Tries of a mock arm need a folder of their own: --out FOLDER")
    else:
        config = setup.owner_config()
        setup.guard(config, a.owner_at_the_switch)
    forecast(a.prediction)
    p = predict.check(a.prediction, config, a.object)
    if a.object == "plate" and config.source == "real":
        plate_waits(a.prediction, a.out, p)
    while True:
        try:
            with plain_end():
                r = next_try(a, config, p)
        except api.Stopped as stop:                     # no connection, or not the right bridge: nothing had torque
            raise setup.Refused(f"Stopped before the arm had torque: {stop}. Torque off confirmed: {stop.torque_cut}.{later(str(stop)) or chr(10) + SHOW}") from None
        print(f"All tries are done. Now: python -m arm.run score --prediction {a.prediction}" if r is None else f"  {'worked' if r['delivered'] else 'did not work: ' + r['cause']} {r['metrics']}")
        if r is not None and not r["metrics"].get("again", True):      # also after a motion that came to its end: something was in doubt while the arm waited for the hand
            print(f"  Stopped by {r['metrics']['sentence']}.\n{SHOW}")
            return None
        if r is None or r["metrics"]["stop"] != "done" or config.source == "mock":
            return None
        if input("  Stop the film. Enter for the next try, anything else ends the program ").strip():
            return None


if __name__ == "__main__":
    main()
