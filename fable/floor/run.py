"""Execute one floor-tool cycle in the dynamics of the integrated robot and score it.

Scoring uses the true simulation state in both modes. Control uses the true chassis pose in
mode M and dead-reckoned wheel encoders, delayed lossy commands and quantised joint encoders
in mode E (``fable.floor.drive``). The inherited ``robot.monitor.Monitor`` supplies the
collision, tipping, wheel-slip, duty, speed and stop audits; ``robot.wrist_load`` supplies the
geared-wrist voltage audit; the series jaw audit comes from ``Monitor.center_recorder``.
"""
import math
import time

import mujoco as mj
import numpy as np

from robot import instruments
from robot.ledger import digest
from robot.monitor import Monitor
from robot.wrist_load import on_path

from . import cycle, drive, model

STAGES = ("refused", "started", "approached", "grasped", "at_work", "operated", "returned", "complete")
GATES = dict(coverage=.95, ground=.98, slip_mm=25., loss_ms=50., slip_ratio=.03, rest_mm=80., rest_deg=20.,
             still_mm=1., retreat_mm=70., tip_mm=30., contact_ms=20., guide_mm=25., traction_mm=30., time_s=150.)
NEAR = .0015              # the head counts as on the floor when its sole is within this of the surface
CELL = .01
SIGN = -1.                # sign of the tared vertical cut force that makes a floor reaction positive


def wilson(k, n, z=1.959964):
    if n == 0:
        return (0., 1.)
    p = k / n
    d = 1. + z * z / n
    mid, half = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0., mid - half), min(1., mid + half))


class Press:
    """Keep the head resting on the floor with a set load by trimming both lifts together.

    Two stiff position-controlled arms holding a tube by friction turn every millimetre of
    height error into tens of newtons at the head. The signal is the tared vertical force at the
    two forearm cuts with the sensor model of ``robot.counter.Pressure`` and ``fable.skills_wipe``
    (100 Hz, 0.15 N noise, 0.1 N steps, first-order filter), read ``delay`` control ticks late in
    mode E. The tare is taken once with the tool held clear of the floor (segment ``weigh``).
    Integral action with a dead band, a rate limit and a travel limit. Positive trim raises."""
    TARGET = {"stick": 10., "swiffer": 5.}

    def __init__(self, q, v, servo, gain=2.e-4, band=1.5, rate=.02, limit=.012):
        self.rng = np.random.default_rng([q["seed"], 4471])
        self.sites = [v.site(t + "cut") for t in "ab"]
        self.data = [v.sensor(t + "force").data for t in "ab"]
        self.delay = getattr(servo, "delay", 0)
        self.target = q.get("press", self.TARGET[q["tool"]])
        self.gain, self.band, self.rate, self.limit = q.get("press_gain", gain), band, rate, limit
        self.z = self.force = self.next = 0.
        self.queue, self.tare, self.zero = [], [], None

    def vertical(self):
        return float(sum((s.xmat.reshape(3, 3) @ f)[2] for s, f in zip(self.sites, self.data)))

    def __call__(self, t, phase, goals):
        self.queue.append(self.vertical())
        if len(self.queue) > self.delay + 1:
            self.queue.pop(0)
        if t + 1e-7 >= self.next:
            self.next += .01
            reading = self.queue[0]
            if phase == "weigh":
                self.tare.append(reading)
            elif self.tare and phase in cycle.PRESSED:
                if self.zero is None:
                    self.zero = float(np.mean(self.tare[len(self.tare) // 2:]))
                obs = round((SIGN * (reading - self.zero) + .15 * self.rng.standard_normal()) * 10.) / 10.
                self.force += .28 * (obs - self.force)
                error = self.force - self.target
                error = 0. if abs(error) <= self.band else error - math.copysign(self.band, error)
                speed = min(self.rate, max(-self.rate, self.gain * error))
                self.z = min(self.limit, max(-self.limit, self.z + .01 * speed))
        if self.z:
            goals = goals.copy()
            goals[0] += self.z
            goals[6] += self.z
        return goals


class Seat:
    """Where the hands really sit on the tube, from the firm hand's wrist pitch encoder.

    During a re-seat (head on the floor, both hands light) the tube pivots to the tilt at which
    floor and hands agree. That tilt, read as the deflection of the upper wrist pitch from its
    command, gives the distance ``e`` by which the hands sit beyond the stations the reference
    assumes: station * (cos(reference tilt) / cos(measured tilt) - 1). From then on both lifts
    are raised by e * cos(tilt), which is the vertical part of moving the hands to the true
    stations. Encoder only (quantised and offset in mode E); no tool state is read."""
    WINDOW, RATE_LIMIT, LIMIT = (.45, .60), .03, .03

    def __init__(self, q, ref, servo):
        self.ref, self.servo = ref, servo
        self.station = model.HANDS[q["tool"]][0]
        ks = np.flatnonzero(np.array(ref.names) == "tilt_back")
        first, last = ref.tool[ks[0]][3], ref.tool[ks[-1]][3]
        self.sign = float(np.sign((ref.goals[ks[-1]][10] - ref.goals[ks[0]][10]) / (last - first)))
        self.spans = [(a, b) for n, a, b in ref.spans if n == "reseat"]
        self.theta = last
        self.e = self.shown = self.sum = 0.
        self.n = 0
        self.log = []

    def pitch(self):
        s = self.servo
        if hasattr(s, "sensor"):
            return float(s.sensor.position()[0][10])
        return float(s.v.qpos[s.q][10])

    def __call__(self, t, k, goals):
        tool = self.ref.tool[k]
        if tool is not None:
            self.theta = float(tool[3])
        for a, _ in self.spans:
            if a + self.WINDOW[0] <= t < a + self.WINDOW[1]:
                self.sum += self.sign * (self.pitch() - goals[10])
                self.n += 1
            elif a + self.WINDOW[1] <= t < a + self.WINDOW[1] + .05 and self.n:
                seen = self.theta + self.sum / self.n
                step = self.station * (math.cos(self.theta) / math.cos(seen) - 1.)
                self.e = min(self.LIMIT, max(-self.LIMIT, self.e + step))
                self.log.append(dict(t=round(t, 3), deflection_rad=self.sum / self.n, step_mm=1000. * step, total_mm=1000. * self.e))
                self.sum, self.n = 0., 0
        target = self.e * math.cos(self.theta)
        limit = self.RATE_LIMIT / cycle.RATE
        self.shown += min(limit, max(-limit, target - self.shown))
        if self.shown:
            goals = goals.copy()
            goals[0] += self.shown
            goals[6] += self.shown
        return goals


class Coverage:
    """Cells of the declared patch swept by the head footprint while the head is on the floor."""

    def __init__(self, q):
        x0, x1, y0, y1 = model.patch(q)
        xs = np.arange(x0 + .5 * CELL, x1, CELL)
        ys = np.arange(y0 + .5 * CELL, y1, CELL)
        self.x, self.y = np.meshgrid(xs, ys, indexing="ij")
        self.done = np.zeros(self.x.shape, dtype=bool)
        self.half = model.shape(q)["half"]
        if q["leg"]:
            lx, ly = model.leg_xy(q)
            self.valid = np.hypot(self.x - lx, self.y - ly) > model.LEG_R + .03
        else:
            self.valid = np.ones(self.x.shape, dtype=bool)

    def add(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        u = c * (self.x - x) + s * (self.y - y)
        w = -s * (self.x - x) + c * (self.y - y)
        self.done |= (np.abs(u) <= self.half[0]) & (np.abs(w) <= self.half[1])

    @property
    def fraction(self):
        return float((self.done & self.valid).sum() / max(1, self.valid.sum()))


def execute(q, capture=None, film=None, need=.008, trace=None, until=None):
    """Plan and run one request. Returns a flat record with stage, gates, events and metrics."""
    t_wall = time.perf_counter()
    row = dict(tool=q["tool"], mode=q["mode"], seed=q["seed"], stage="refused", complete=0, executed=0, events=[])
    rest = model.passive(q, 4.)
    row["rest"] = dict(lean_deg=math.degrees(rest["lean"]), heading_deg=math.degrees(rest["heading"]),
                       settle_travel_mm=1000. * rest["tail_travel"], on_wall=rest["on_wall"])
    if rest["fallen"] or not rest["on_wall"] or rest["tail_travel"] > .002:
        row.update(events=["tool_not_at_rest"], refusal="the tool does not rest against the wall in this scene")
        return row
    c, b, m, v, xml = model.build(q, rest)
    row["assets_sha256"] = digest(xml.encode())
    try:
        ref = cycle.plan(q, rest, b, m)
        cycle.Screen(b, m, rest).run(ref, float(v.qpos[2]), need=need)
    except cycle.Refusal as e:
        row.update(events=["refused"], refusal=str(e))
        return row
    row.update(executed=1, stage="started", program=dict(ref.check), duration_s=ref.duration,
               spans=[(n, round(a, 3), round(z, 3)) for n, a, z in ref.spans])
    servo = drive.loop(b, m, v, c)
    servo.reach = min(1., ref.reach)
    mon = Monitor(b, m, v, servo)
    metrics = {}
    guides = mon.center_recorder(metrics)
    dt = b.dt
    every = round(.005 / dt)
    steps = round((ref.duration if until is None else ref.span(until)[1]) / dt)
    wrist = on_path(servo, c, steps, ref.phase)
    name = lambda g: m.geom(g).name
    gid = lambda n: mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, n)
    tube, shell, wall, leg, rug, floor = (gid(n) for n in ("tube", "shell", "wall", "leg", "rug", "floor"))
    skids = {gid(f"skid{i}") for i in range(4)}
    toolset = skids | {tube, shell}
    ground = {floor, rug} - {-1}
    allowed = {(p, tube) for p in mon.pad}
    head, pole = v.body("head"), v.body("pole")
    index = m.joint("floating").dofadr[0]
    drag = v.xfrc_applied[head.id]
    tcp = [v.site(t + "tcp").xpos for t in (cycle.UPPER, cycle.LOWER)]
    hold = [v.site(f"hold{i}").xpos for i in range(2)]
    wvel = servo.wvel
    span = ref.span
    t_pinch, t_tilt = span("pinch")[1], span("tilt_back")[0]
    t_push, t_pull = span("push")[0], span("shift")[1]
    t_up, t_rel, t_out, t_watch = span("tilt_up"), span("release")[0], span("withdraw")[1], span("watch")[0]
    t_adv = span("advance")[1]
    held0, held1 = t_tilt + 1., t_up[1] - 1.                # the tube may touch the wall outside this window
    cover = Coverage(q)
    zero = None
    slip = lost = loss = travel = 0.
    grounded = counted = near_n = over_n = 0
    hx, rise, seam_x = model.shape(q)["hx"], q["rise"], q["seam_x"]
    bad = {}
    bad_time = {}
    stage = 1
    checks = {}
    still = 0.
    last_head = None
    path_err = 0.
    peak_head_speed = 0.
    frames = 0
    opened = cycle.aperture(q)
    tilt = v.joint("tilt").qpos
    press = Press(q, v, servo) if q.get("press_gain") else None
    seat = Seat(q, ref, servo) if ref.span("reseat") and q.get("seat", True) else None
    reseats = [(a, b) for n, a, b in ref.spans if n == "reseat"]
    guide = q.get("guide", cycle.GUIDE[q["tool"]])
    assert (cycle.UPPER, cycle.LOWER) == ("b", "a")
    slide = 0.
    wrench = np.zeros(6)
    normal_sum = normal_n = 0.
    normal_peak = 0.
    for i in range(steps):
        t = i * dt
        if t + 1e-7 >= servo.next:
            k = ref.index(t)
            servo.base_ref, servo.base_ff = ref.base[k], ref.ff[k]
            a_closed, b_closed = ref.jaw[k]
            level = ref.firmed[k]                           # False guide, True both firm, "loose" both light
            lower = cycle.EFFORT if level is True else guide
            upper = guide if level == "loose" else cycle.EFFORT
            forces = (*(2 * [-lower if a_closed else None]), *(2 * [-upper if b_closed else None]))
            goals = ref.goals[k] if press is None else press(t, ref.names[k], ref.goals[k])
            if seat is not None:
                goals = seat(t, k, goals)
            servo.drive(goals, close=instruments.Jaws(opened, force=forces))
        model.apply_drag(q, v, head, index, drag)
        if guides:
            guides.before()
        if wrist:
            wrist.drive.update(i)
        mj.mj_step(m, v)
        if wrist:
            wrist.sample()
        if guides:
            guides.observe(t)
        if i % every:
            continue
        if v.time < t or not np.isfinite(v.qpos).all():
            row.update(events=["solver"], stage=STAGES[stage], instability_s=t)
            return row
        pairs = mon.sample(t, every * dt, allowed)
        touching = set()
        skid_hits = 0
        now_bad = set()
        normal = 0.
        for j, (a, g) in enumerate(pairs):
            if a in toolset or g in toolset:
                tool_g, other = (a, g) if a in toolset else (g, a)
                if other in mon.pad and tool_g == tube:
                    touching.add(other)
                elif other in ground and tool_g in skids:
                    skid_hits += 1
                    mj.mj_contactForce(m, v, j, wrench)
                    normal += wrench[0]
                elif other in ground and tool_g == shell:
                    pass
                elif other == wall and tool_g == tube and not held0 <= t < held1:
                    pass
                elif other in mon.robot:
                    pass                                    # robot side is judged by the inherited monitor
                else:
                    now_bad.add((name(tool_g), name(other)))
        for key in list(bad_time):
            if key not in now_bad:
                bad_time.pop(key)
        for key in now_bad:
            bad_time[key] = bad_time.get(key, 0.) + every * dt
            if bad_time[key] + 1e-9 >= GATES["contact_ms"] * .001:
                bad.setdefault(key, round(t, 3))
        travel += .5 * float(np.abs(v.qvel[wvel]).sum()) * servo.d.wheel_radius * every * dt
        x, y, z = head.xpos
        yaw = math.atan2(head.xmat[3], head.xmat[0])
        local = np.array([pole.xmat.reshape(3, 3).T @ (p - h) for p, h in zip(tcp, hold)])
        if t < t_pinch:
            zero = local
        if t_pinch <= t < t_rel:
            moved = np.linalg.norm(local - zero, axis=1)
            slip = max(slip, float(moved[0]))               # firm upper hand: retention
            slide = max(slide, float(moved[1]))             # guiding lower hand: travel between the pads
            relaxed = any(a <= t < b + .2 for a, b in reseats)      # a deliberate re-seat is not a loss of grip
            loss = loss + every * dt if len(touching) != 4 and not relaxed else 0.
            lost = max(lost, loss)
        if t_push <= t < t_pull:
            k = ref.index(t)
            normal_peak = max(normal_peak, normal)
            if ref.firmed[k] is True:
                over_n += 1                                 # declared carry over the seam: nothing is counted
            else:
                counted += 1
                normal_sum += normal
                grounded += int(skid_hits > 0)
                surface = rise if rise and x + hx > seam_x else 0.
                if z - model.NECK - surface <= NEAR:
                    near_n += 1
                    cover.add(x, y, yaw)
            hx, hy = ref.head_world(ref.base[k], ref.tool[k])
            path_err = max(path_err, math.hypot(x - hx, y - hy))
            peak_head_speed = max(peak_head_speed, float(np.linalg.norm(v.qvel[index:index + 2])))
        # stage bookkeeping at the end of each part of the cycle
        if stage == 1 and t >= t_adv:
            err = drive.axle_pose(v) - ref.base[ref.index(t)]
            checks["approach_mm"], checks["approach_deg"] = 1000. * math.hypot(*err[:2]), math.degrees(abs(drive.wrap(err[2])))
            if checks["approach_mm"] < 30. and checks["approach_deg"] < 3.:
                stage = 2
        if stage == 2 and t >= t_pinch:
            checks["pads_at_grasp"] = len(touching)
            checks["initial_mm"] = 1000. * float(np.linalg.norm(zero, axis=1).max())
            if len(touching) == 4 and checks["initial_mm"] < 10.:
                stage = 3
        if stage == 3 and t >= t_push:
            k = ref.index(t)
            hx, hy = ref.head_world(ref.base[k], ref.tool[k])
            checks["work_start_mm"] = 1000. * math.hypot(x - hx, y - hy)
            checks["slip_to_work_mm"] = 1000. * slip
            if len(touching) == 4 and 1000. * slip <= GATES["slip_mm"] and checks["work_start_mm"] < 60. and tilt[0] < -.2:
                stage = 4
        if stage == 4 and t >= t_pull:
            checks["coverage"] = cover.fraction
            checks["pads_after_work"] = len(touching)
            if cover.fraction >= GATES["coverage"] and len(touching) == 4:
                stage = 5
        if t >= t_out and "release_mm" not in checks:
            checks["release_mm"] = 1000. * math.hypot(x - ref.marks["pivot"][0], y - ref.marks["pivot"][1])
            checks["pads_after_release"] = len(touching)
            if stage == 5 and not touching and checks["release_mm"] <= GATES["rest_mm"] and pole.xmat[8] > .9:
                stage = 6
        if t >= t_watch:
            tip = pole.xpos + model.POLE * pole.xmat.reshape(3, 3)[:, 2]
            now = np.concatenate([head.xpos, tip])
            if last_head is None:
                last_head = now.copy()
            still = max(still, float(np.linalg.norm(now[:3] - last_head[:3])), float(np.linalg.norm(now[3:] - last_head[3:])))
        if trace is not None and i % (every * 10) == 0:
            trace.append(dict(t=round(t, 3), phase=ref.phase(t), base=drive.axle_pose(v).round(4).tolist(),
                              ref=np.round(ref.base[ref.index(t)], 4).tolist(), head=[round(x, 4), round(y, 4), round(z, 4)],
                              yaw=round(yaw, 3), tilt=round(float(tilt[0]), 3), pads=len(touching), skids=skid_hits,
                              slip_mm=round(1000. * slip, 2), tip_mm=round(1000. * mon.margin, 1),
                              N=round(normal, 2), slide_mm=round(1000. * slide, 2),
                              swivel=round(float(v.joint("swivel").qpos[0]), 3)))
        if capture is not None and t + 1e-7 >= frames / capture.fps:
            film(capture, m, v, t, ref.phase(t), dict(slip_mm=1000. * slip, coverage=cover.fraction, tip_mm=1000. * mon.margin,
                                                      wrist_Nm=mon.max_moment, pads=len(touching)))
            frames += 1
    # --- final state --------------------------------------------------------------------
    on_wall = any({a, g} == {tube, wall} for a, g in pairs)
    tip = pole.xpos + model.POLE * pole.xmat.reshape(3, 3)[:, 2]
    yaw = math.atan2(head.xmat[3], head.xmat[0])
    rest_mm = 1000. * math.hypot(head.xpos[0] - ref.marks["pivot"][0], head.xpos[1] - ref.marks["pivot"][1])
    rest_deg = math.degrees(abs(drive.wrap(yaw - rest["yaw"])))
    retreat = 1000. * float(np.linalg.norm(local, axis=1).min())
    lean = math.degrees(math.acos(min(1., pole.xmat[8])))
    final = dict(on_wall=bool(on_wall), rest_mm=rest_mm, rest_deg=rest_deg, still_mm=1000. * still, lean_deg=lean,
                 retreat_mm=retreat, top_z=float(tip[2]))
    stable = (on_wall and tip[2] > .9 and rest_mm <= GATES["rest_mm"] and rest_deg <= GATES["rest_deg"]
              and still * 1000. <= GATES["still_mm"] and retreat >= GATES["retreat_mm"])
    if stage == 6 and stable:
        stage = 7
    if wrist:
        wrist.finish(metrics, mon)
    inherited_traction = mon.events.pop("traction", None)
    out = {}
    mon.finish(out, metrics)
    values = out["metrics"]
    events = dict(out["event_s"])
    ratio = values["wheel_slip_mm"] * .001 / max(travel, 1e-6)
    ground_fraction = near_n / max(1, counted)
    gates = dict(coverage=cover.fraction >= GATES["coverage"], ground=ground_fraction >= GATES["ground"],
                 retention=(1000. * slip <= GATES["slip_mm"] and 1000. * lost < GATES["loss_ms"]
                            and 1000. * slide <= GATES["guide_mm"]),
                 no_tool_contact=not bad, no_robot_collision="collision" not in events,
                 tip=values["tip_mm"] >= GATES["tip_mm"], duty=values["duty_ratio"] <= 1.,
                 wheel_slip=ratio <= GATES["slip_ratio"] and values["wheel_slip_mm"] <= GATES["traction_mm"],
                 rest=bool(stable), time=ref.duration <= GATES["time_s"],
                 audits=not (set(events) - {"collision", "tip", "duty"}))
    if getattr(servo, "stale", False):
        events["timeout"] = ref.duration
        gates["audits"] = False
    row.update(stage=STAGES[stage], complete=int(stage == 7 and all(gates.values())), gates=gates,
               events=sorted(set(events) | ({"tool_contact"} if bad else set())), event_s=events,
               tool_contacts=[[*k, t] for k, t in bad.items()], checks=checks, final=final,
               inherited_traction_30mm=inherited_traction, seat=seat.log if seat else None, strict_slip_10mm=bool(1000. * slip <= 10.),
               metrics=dict(coverage=cover.fraction, ground=ground_fraction, skid_contact=grounded / max(1, counted),
                            seam_carry=over_n / max(1, over_n + counted), slip_mm=1000. * slip, loss_ms=1000. * lost,
                            path_mm=1000. * path_err, head_N_mean=normal_sum / max(1, counted), head_N_peak=normal_peak,
                            guide_slide_mm=1000. * slide, head_speed=peak_head_speed, wheel_travel_m=travel,
                            wheel_slip_mm=values["wheel_slip_mm"], slip_ratio=ratio, tip_mm=values["tip_mm"],
                            static_mm=values["static_mm"], wrist_Nm=values["wrist_Nm"], wrist_N=values["wrist_N"],
                            duty_ratio=values["duty_ratio"], duty_axes=values["duty_axes"], effort_peak=values["effort_peak"],
                            saturated_fraction=values["saturated_fraction"], track_mm=1000. * servo.track_error,
                            reach_min_mm=values["reach_min_mm"], reference_speed_ratio=values["reference_speed_ratio"],
                            interference=values.get("interference"), delay_ms=values.get("delay_ms"),
                            frames_lost=values.get("frames_lost"), time_s=ref.duration),
               wall_s=round(time.perf_counter() - t_wall, 1))
    audit = metrics.get("wrist_audit")
    if audit:
        row["wrist_axes"] = {k: {n: z[n] for n in z if isinstance(z[n], (int, float))} for k, z in audit["axes"].items()}
    return row
