"""Ground-supported, unrestrained two-body tool in contact with parallel jaws."""
import math

import mujoco as mj
import numpy as np

from .ledger import digest
from .machine import Build, Servo, DESIGNS, chassis_metrics, DARK, METAL, ORANGE
from .path import Path

START = .82
SEAM = .942
NECK = .063
ANGLE = -.55
# t, actual head center request (x,y), heading
STROKE = Path([(0, START, 0, 0), (.60, START, 0, 0),
               (2.20, 1.065, 0, 0), (3.22, .975, 0, 0),
               (4.62, .975, .135, .33), (6.25, START, .046, .33),
               (6.70, START, .046, .33)])
TOOLS = {
    # head mass, effective shaft mass, grip diameter, swivel stiffness, damping, blade half length
    "stick": (1.55, 1.65, .032, 2.6, .24, .068),
    "upright": (4.4, 2.6, .043, 6., .45, .080),
    "hose": (1.25, .80, .030, 2.6, .22, .068),
    "swiffer": (.32, .38, .023, .095, .027, .049),
}


def prepare(c, station=None):
    if isinstance(c.get("relief"),bool):
        raise ValueError("Surface relief is a displacement in meters")
    tool = c["tool"]
    hm, sm, diameter, stiffness, damping, hx = TOOLS[tool]
    head, shaft = c.get("head_kg", hm), c.get("pole_kg", sm)
    diameter = c.get("diameter", diameter)
    angle = c.get("angle", ANGLE)
    grip = c.get("grip", .97)
    hands = [grip] if c["strategy"] == "one" else [grip, grip-c.get("spacing", .235)]
    rise = c.get("rise", .004)
    b = Build(DESIGNS[c["design"]], c.get("dt", .001), c.get("contact", .005))
    if c.get("variation"):
        b.sample = c["seed"]
    if rise > 0:
        b.bodies.append(f'<geom type="box" pos="{SEAM+.60} 0 {rise/2}" '
                        f'name="rug" size=".60 1 {rise/2}" rgba=".32 .49 .54 1" friction=".05 .001 .0001"/>')

    ramp = c.get("ramp", 0)
    if ramp and rise:
        slope = math.atan2(rise, ramp)
        length = math.hypot(ramp, rise)/2
        midx, midz = SEAM-ramp/2+.003*math.sin(slope), rise/2-.003*math.cos(slope)
        b.bodies.append(f'<geom type="box" pos="{midx} 0 {midz}" euler="0 {-slope} 0" '
                        f'name="bevel" size="{length} 1 .003" rgba=".64 .61 .48 1" friction=".05 .001 .0001"/>')
    def target(t):
        t = t/c.get("tempo", 1.)
        (x, y, yaw), (vx, _, _) = STROKE.at(t)
        ratio = c.get("base_share", .78) if c["strategy"] == "drive" else 0
        # Approximate the finite head footprint straddling the seam.
        surface = getattr(station,"observed_height",rise)
        z = NECK + surface*min(1, max(0, .5+(x-SEAM)/(2*hx)))
        z -= c.get("down", 0)*min(1, max(0, (t-.12)/.3))
        if "relief" in c:
            for edge in (SEAM-hx, SEAM+hx):
                z += c["relief"]*math.exp(-((x-edge+.005)/.030)**2)
        pole_yaw = yaw
        extra_x = extra_v = 0.
        if 3.22 < t < 6.25 and "lead" in c:
            frequency = math.pi/(6.25-3.22)
            phase = frequency*(t-3.22)
            shape = math.sin(phase)**2
            pole_yaw += c["lead"]*shape
            extra_x = c.get("advance", 0)*shape
            extra_v = c.get("advance", 0)*frequency*math.sin(2*phase)
        poses = [(x + s*math.sin(angle)*math.cos(pole_yaw), y+s*math.sin(angle)*math.sin(pole_yaw),
                  z + s*math.cos(angle), pole_yaw, angle, 0) for s in hands]
        return poses, ratio*(x-START)+extra_x, (ratio*vx+extra_v)/c.get("tempo", 1.), (x, y, yaw)

    poses = target(0)[0]
    gap = diameter+.0006
    if station:
        poses,gap=station.reset(hands,diameter)
    b.configure_pad(c)
    b.base(list(zip([-1, 1] if c.get("swap") else [1, -1], poses)), gap, tire=c.get("tire", .68))
    if c.get("linked", False):
        for _, tag in b.arms:
            b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" '
                                'polycoef="0 1 0 0 0" solref=".003 1" solimp=".94 .99 .001"/>')
    skid = .019 if tool != "swiffer" else .009
    feet = "".join(f'<geom name="skid{i}" type="sphere" size="{skid}" '
                   f'pos="{sx*hx} {sy*.097} {skid-NECK}" mass=".001" '
                   f'priority="2" friction=".016 .0001 .0001" rgba="{DARK}"/>'
                   for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (1, -1), (-1, -1)]))
    stations = "".join(f'<site name="hold{i}" pos="0 0 {s}" size=".002"/>' for i, s in enumerate(hands))
    if station:
        stations += station.trigger_geometry(hands,diameter)
    height = .014 if tool == "swiffer" else .022
    placement = f'pos="{START} 0 {NECK}"'
    if "park_shift" in c:
        dx,dy,yaw = c["park_shift"]
        placement = f'pos="{START+dx} {dy} {NECK}" euler="0 0 {yaw}"'
    b.bodies.append(f"""
      <body name="head" {placement}>
        <freejoint name="floating"/>
        <geom name="shell" type="box" pos="0 0 {height+.007-NECK}" size="{hx+.011} .12 {height}"
          mass="{head-.004}" rgba="{ORANGE}"/>
        {feet}
        <body name="pole">
          <joint name="swivel" type="hinge" axis="0 0 1" range="-1.2 1.2"
            stiffness="{c.get('swivel', stiffness)}" damping="{damping}" frictionloss=".015"/>
          <joint name="tilt" axis="0 1 0" range="-1.35 {c.get('forward_limit', '.13')}" damping=".09" frictionloss=".04"/>
          <geom name="tube" type="capsule" size="{diameter/2}" fromto="0 0 0 0 0 1.095"
            mass="{shaft}" rgba="{METAL}" priority="3" condim="4"
            friction="{c.get('mu', .78)} .004 .0001"/>
          {stations}
        </body>
      </body>""")
    b.start["tilt"] = angle
    if station:
        station.fit(b,hands,diameter)
    m, v, xml = b.create()
    if station:
        v.qpos[0]=station.base
        mj.mj_forward(m,v)
    return b, m, v, xml, target


def solve(c, row, capture=None):
    b, m, v, xml, target = prepare(c)
    row["assets_sha256"] = digest(xml.encode())
    servo = Servo(b, m, v)
    ref = target(0)
    t0 = .55
    head = v.body("head")
    pole = v.body("pole")
    index = m.joint("floating").dofadr[0]
    skid = {m.geom(f"skid{i}").id for i in range(4)}
    floors = {m.geom("floor").id}
    if c.get("rise", .004) > 0:
        floors.add(m.geom("rug").id)
        if c.get("ramp"):
            floors.add(m.geom("bevel").id)
    tcp = [v.site(tag+"tcp").xpos for _, tag in b.arms]
    station = [v.site(f"hold{i}").xpos for i in range(len(b.arms))]
    drift = [np.zeros(3) for _ in b.arms]
    measured = [v.sensor(tag+"torque").data for _, tag in b.arms]
    wrist_f = [v.sensor(tag+"force").data for _, tag in b.arms]
    friction = c["resistance"]
    wheel_slip = worst = slipped = wrist = force = swivel = 0.
    head_far = reverse = turn = grounded = counted = settled = lost = 0
    loss_window = longest_loss = 0
    margin, static = 1., 1.
    seam_peak = realized = 0.
    component = np.zeros(3)
    jaw_offset = pad_slip = 0.
    pad_bias = [np.zeros(3) for _ in b.arms]
    frames_rot = [v.site(tag+"tcp").xmat.reshape(3, 3) for _, tag in b.arms]
    gauges = [v.joint(tag+k).qpos for _, tag in b.arms for k in "lr"]
    frames = 0
    alert = {}
    # Collision counters include arm-to-arm or non-pad pole contact.
    tube = m.geom("tube").id
    from .pad_shape import aliases
    pad_alias=aliases(m)
    pads = {m.geom(tag+k+"pad").id for _, tag in b.arms for k in "lr"}
    loaded = [v.body(n).cfrc_ext for n in ("left", "right", "base")]
    loads = np.zeros(3)
    roll = 0
    extra = c.get("hose_pull", 4. if c["tool"] == "hose" else 0.)
    swivel_pos = v.joint("swivel").qpos
    drag = v.xfrc_applied[head.id]
    trailing = v.xfrc_applied[pole.id]
    rate = round(.005/b.dt)
    hazard = False
    tempo = c.get("tempo", 1.)
    duration = STROKE.duration*tempo
    total_normal = peak_normal = 0.
    head_wrench = head.cfrc_ext
    for i in range(round(duration/b.dt)):
        t = i*b.dt
        if t+1e-8 >= servo.next:
            ref = target(t)
            close = -b.d.squeeze*min(1., .22+t/.105)
            servo.drive(*ref[:3], close=close)
        # Resistance is a smooth passive load in addition to skid, step and gravity.
        vx, vy = v.qvel[index:index+2]
        x, y, z = head.xpos
        coef = .72+.28*min(1., max(0., .5+(x-SEAM)/.08))
        load = friction*coef/math.sqrt(vx*vx+vy*vy+.017**2)
        floor_contact = z < NECK+c.get("rise", .004)+.012
        drag[0], drag[1] = (-load*vx, -load*vy) if floor_contact else (0., 0.)
        drag[5] = -c.get("steering", .12)*math.tanh(v.qvel[index+5]*12) if floor_contact else 0.
        trailing[0] = -extra
        mj.mj_step(m, v)
        if v.time < t or not np.isfinite(v.qpos[0]):
            row.update(outcome="fail", events=["solver"], cause="simulation", metrics={"s": t})
            return
        if i % rate:
            continue
        # Conservative clearance proxy for the trailing segment from pole COM to rear anchor.
        if extra:
            anchor = np.array([-.55, -.48, .04])
            segment = pole.xipos-anchor
            p = np.clip(np.dot(v.xpos[1]-anchor, segment)/np.dot(segment, segment), 0, 1)
            nearest = anchor+p*segment - v.body("base").xpos
            hazard |= bool(abs(nearest[0]) < .30 and abs(nearest[1]) < .29 and nearest[2] < .32)
        heading = math.atan2(head.xmat[3], head.xmat[0])
        err = math.hypot(x-ref[3][0], y-ref[3][1])
        offset = 0.
        for j, (a, h) in enumerate(zip(tcp, station)):
            shift = (gauges[2*j][0]-gauges[2*j+1][0])/2
            frame = pole.xmat.reshape(3, 3).T
            local = frame @ (a-h)
            pad_local = local + frame @ (frames_rot[j][:, 1]*shift)
            if t < t0:
                drift[j], pad_bias[j] = local, pad_local
                settled = max(settled, np.linalg.norm(local))
            else:
                displacement = local-drift[j]
                component = np.maximum(component, np.abs(displacement))
                jaw_offset = max(jaw_offset, abs(shift))
                pad_slip = max(pad_slip, np.linalg.norm(pad_local-pad_bias[j]))
                offset = max(offset, np.linalg.norm(displacement))
        moment = max(np.linalg.norm(tau) for tau in measured)
        contact = False
        touching = set()
        for g1, g2 in v.contact.geom:
            g1, g2 = int(g1), int(g2)
            if (g1 in skid and g2 in floors) or (g2 in skid and g1 in floors):
                contact = True
            if tube == g1 or tube == g2:
                other = g2 if tube == g1 else g1
                other=pad_alias.get(other,other)
                if other in pads:
                    touching.add(other)
                elif t >= t0:
                    alert.setdefault("interference", round(t, 3))
        loads += ([f[5] for f in loaded]-loads)*.10
        cur_static, cur_slip = chassis_metrics(v, servo)
        cop = .37*loads[2]/max(1, sum(loads))
        side = .37*b.d.track/math.hypot(.37, b.d.track/2)
        cop = min(cop, side*min(loads[0], loads[1])/max(sum(loads), 1))
        if t >= t0:
            servo.sense()
            counted += 1
            total_normal += head_wrench[5]
            peak_normal = max(peak_normal, head_wrench[5])
            grounded += int(contact)
            if len(touching) < len(pads):
                lost += 1
                loss_window += 1
                longest_loss = max(longest_loss, loss_window)
            else:
                loss_window = 0
            if t <= 2.6*tempo:
                head_far = max(head_far, x)
            elif t < 4.0*tempo:
                reverse = max(reverse, head_far-x)
            if t > 3.22*tempo:
                turn = max(turn, heading)
            swivel = max(swivel, abs(swivel_pos[0]))
            wrist = max(wrist, moment)
            force = max(force, *(np.linalg.norm(f) for f in wrist_f))
            worst = max(worst, err)
            slipped = max(slipped, offset)
            margin, static = min(margin, cop), min(static, cur_static)
            wheel_slip += cur_slip*b.dt*rate
            roll = max(roll, abs(v.qpos[4]), abs(v.qpos[5]))
            realized = max(realized, math.hypot(*drag[:2]))
            if abs(x-SEAM) < .085:
                seam_peak = max(seam_peak, moment)
            for flag, condition in (("slip", offset > .010), ("path", err > .060),
                                    ("traction", wheel_slip > .03), ("tip", cop < .030)):
                if condition:
                    alert.setdefault(flag, round(t, 3))
        if capture is not None and t+1e-7 >= frames/capture.fps:
            capture.frame(m, v, t, dict(slip_mm=offset*1000, wrist_Nm=moment,
                          tip_mm=cop*1000, error_mm=err*1000, x=x, y=y,
                          yaw_deg=math.degrees(heading), target_x=ref[3][0], target_y=ref[3][1]))
            frames += 1
    metrics = servo.metrics()
    metrics.update(normal_N=total_normal/counted, normal_peak_N=peak_normal, offset_xyz_mm=component*1000, jaw_shift_mm=jaw_offset*1000,
                   pad_slip_mm=pad_slip*1000, path_mm=worst*1000, end_mm=err*1000, slip_mm=slipped*1000,
                   initial_drift_mm=settled*1000, wheel_slip_mm=wheel_slip*1000,
                   wrist_Nm=wrist, wrist_N=force, seam_Nm=seam_peak,
                   tip_mm=margin*1000, static_mm=static*1000, rotation_deg=math.degrees(roll)*2,
                   drag_N=realized, contact=grounded/counted, partial_grip=lost/counted, loss_ms=longest_loss*rate*b.dt*1000,
                   far_x=head_far, reverse_mm=reverse*1000, turn_deg=math.degrees(turn),
                   swivel_deg=math.degrees(swivel), cable="risk" if hazard else "clear-proxy" if extra else "absent",
                   steps=round(duration/b.dt))
    tests = {"reach": metrics["reach_min_mm"] < 0 or metrics["limit_excess"] > .0001,
             "joint_stop": metrics["hard_stop_excess"] > .002,
             "duty": metrics["duty_ratio"] > 1., "ground": metrics["contact"] < .98,
             "return": err > .04 or x >= SEAM, "stroke": head_far < SEAM+.06 or reverse < .05,
             "turn": turn < math.radians(10), "cable": hazard, "grasp": settled > .01 or metrics["loss_ms"] >= 50}
    if any(k in c for k in ("lead", "strict", "qualify", "tempo", "down")):
        metrics["heading_error_deg"] = abs(math.degrees(heading-ref[3][2]))
    if "lead" in c or c.get("strict", False):
        tests["heading"] = metrics["heading_error_deg"] > 10
        tests["speed"] = metrics["reference_speed_ratio"] > 1
    if c.get("qualify", False):
        tests["swivel_stop"] = swivel >= 1.2-math.radians(3)
        tests["speed"] = tests.get("speed", False) or bool(np.any(
            np.array(metrics["speed_peak"]) > np.array(b.d.velocity)))
    for event, condition in tests.items():
        if condition:
            alert.setdefault(event, duration)
    if "reach" in alert:
        cause = "reference"
    elif any(e in alert for e in ("grasp", "slip", "duty", "tip", "joint_stop", "traction")):
        cause = "mechanical-suspect"
    elif alert:
        cause = "unresolved"
    else:
        cause = "none"
    row.update(metrics=metrics, events=list(alert), event_s=alert, cause=cause,
               outcome="fail" if alert else "pass")
