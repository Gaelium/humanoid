"""What only the owner knows about the built arm, and the guard in front of the real driver.

    private/arm.json   {"labels_read": true, "base_fixed": true, "port": ..., "profile": ..., "joints": ...}

There is no default for any of these. A missing key stops with the question to answer. Known since 22 December 2026: the
arm carries its stock hinge jaw, and it exists in one version only; left and right are names in files.
"""
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import sys

from .bf.safety import looks_like_serial_port
from .kin import HERE, MODELS

FREE_MM, FREE_UP_MM = 650, 750     # nothing but the table and the object is so near the turning axis, on all sides, or so little above the table; people neither. In simulation (arm/results/room.json) the arm
#   reaches 594 mm and falls up to 424 mm behind its axis (472 in the separate check of 25 December 2026), and up to 554 if a plate was left in its jaw
FREE_PLATE_MM = 900                 # the same for the tries with a plate, all round and up: stretched out, with a plate of 180 mm in its jaw, the model reaches 762 mm from the axis and 852 mm above the table (a spoon: 619 and 709). Geometry
#   over all joint angles, not seen in a run (separate reading of the page, 27 December 2026)
LABELS = ("servos 1 to 3, the large ones: 3095, and 12 V or C002", "servos 4 to 7, the small ones: 3215, and 12 V, C018 or C047", "the power supply, beside OUTPUT: 12 V DC, 4 A or more")      # what they must say. Where
#   that comes from: arm/sources.json, "labels". The same servos exist for 7.4 V (3095-C001; 3215-C001, C044 and C046) and look alike, and the board between supply and servos passes on whatever comes in
ASK = {
    "labels_read": "true once, with the supply still off, the labels of all seven servos and of the power supply were read, and each says what it must: " + "; ".join(LABELS) + ". If one says something else (C001, C044, C046, 5 V, "
                   "6 V, 7.4 V, 6-9 V) or cannot be read, the supply stays off: show an agent a photo of it",
    "base_fixed": "true once the base stands flat on the table the objects lie on, nothing under it, clamped as step 1 says, and whenever it has torque nobody and nothing "
                  f"is within {FREE_MM} mm of its turning axis on any side, BEHIND it too",
    "port": "the arm's serial port on the machine that runs the bridge",
    "profile": "\"new\" until arm.calibrate joints has written one; arm.calibrate and arm.fit then put their file's name here",
}
JOINTS = "path of the joints.json that ``python -m arm.calibrate joints`` wrote; without it torque stays off"
OWNER = Path(os.environ.get("ARM_CONFIG") or HERE.parent / "private" / "arm.json")


owner_present = False           # set by arm/run.py from --owner-at-the-switch
AGENTS = ("CLAUDE", "CODEX", "CURSOR", "AI_AGENT", "AIDER", "GEMINI_CLI", "OPENCODE")      # how the names begin that agents' shells carry
SAME_HOME = 2                   # ticks between two readings of a servo's own zero, which is a stored number


class Refused(SystemExit):
    pass


@dataclass(frozen=True)
class ArmConfig:
    labels_read: bool
    base_fixed: bool
    port: str
    profile: dict
    joints: dict | None = None      # what ``arm.calibrate joints`` found
    jaw: str = "stock"

    @property
    def source(self):
        return "mock" if self.port == "mock" else "real"

    @property
    def side(self):
        """The name the profile's joints carry; it says nothing about the arm."""
        return self.profile["joints"][0]["jointName"].split("_", 1)[0]


def check(c):
    c = dict(c, labels_read=True) if c.get("port") == "mock" else c         # a mock arm has none
    missing = [k for k in ASK if k not in c]
    if missing:
        raise Refused("The owner has to answer first:\n" + "\n".join(f"  {k}: {ASK[k]}" for k in missing))
    if c["labels_read"] is not True:
        raise Refused(f"The arm's power supply stays off until all labels are read. labels_read: {ASK['labels_read']}")
    if c["base_fixed"] is not True:
        raise Refused(f"The arm stays off until its base is fixed. base_fixed: {ASK['base_fixed']}")
    if c["profile"] == "new":           # the drawing's zeros, one turn direction per joint, and torque stays off
        c = dict(c, profile=mock_profile())
    return ArmConfig(**{k: c[k] for k in ASK}, joints=c.get("joints"), jaw=c.get("jaw", "stock"))


def owner_config(path=OWNER):
    if not Path(path).exists():
        raise Refused(f"{path} does not exist. The owner has to answer first, with python -m arm.run setup:\n" + "\n".join(f"  {k}: {v}" for k, v in ASK.items()))
    c = json.loads(Path(path).read_text())
    for k in ("profile", "joints"):
        if isinstance(c.get(k), str) and c[k] != "new":
            c[k] = json.loads((Path(path).parent / c[k]).read_text())
    return check(c)


def remember(**files):
    """Puts the calibration's own files into the owner's config, so that nobody has to edit it. port, labels_read and base_fixed stay the owner's word."""
    c = json.loads(OWNER.read_text())
    c.update({k: os.path.relpath(Path(f).resolve(), OWNER.parent.resolve()) for k, f in files.items()})
    OWNER.write_text(json.dumps(c, indent=1) + "\n")
    print(f"{OWNER} now names " + " and ".join(map(str, files.values())))


def mock_profile(jaw="stock"):
    """bimanual-fold's prior profile. The 48 mm jaw needs another zero of servo 7: at the placeholder of 2048 its ticks
    run out 8.7 mm open (their decision 046)."""
    p = json.loads((MODELS / "profiles" / f"am-arm200-left{'-cloth' if jaw == 'parallel48' else ''}.profile.json").read_text())
    if jaw == "parallel48":
        p["joints"][6]["zeroOffsetTicks"] = 1300
    return p


def mock_config(jaw="stock", zeros=None):
    """zeros: {servo: ticks} of a built arm, for a mock arm whose servos end their scale where that arm's do."""
    p = mock_profile(jaw)
    for j in p["joints"]:
        j["zeroOffsetTicks"] = (zeros or {}).get(str(j["servoId"]), j["zeroOffsetTicks"])
    return check(dict(base_fixed=True, port="mock", profile=p, jaw=jaw))


def profile_hash(profile):
    """Of what turns ticks into angles."""
    from .bf.servo_log import mapping_from_profile
    return hashlib.sha256(json.dumps(mapping_from_profile(profile), sort_keys=True).encode()).hexdigest()


def programs_above():
    """[(name, names in its environment)] of the programs that started this one, as far as Linux tells."""
    out, pid = [], os.getppid()
    while pid > 1 and len(out) < 40:
        try:
            folder = Path(f"/proc/{pid}")
            name = " ".join(Path(x).name for x in (folder / "cmdline").read_bytes().decode(errors="replace").split("\0")[:2])
            up = int((folder / "stat").read_text().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
        try:
            held = {x.split("=", 1)[0] for x in (folder / "environ").read_bytes().decode(errors="replace").split("\0") if "=" in x}
        except OSError:
            held = set()
        out.append((name, held))
        pid = up
    return out


def marked(names):
    """Those names of environment variables that only an agent's shell carries"""
    return sorted(n for n in names if n.upper().startswith(AGENTS))


def agent_near(env):
    """What shows that an agent started this program, or None. It stops a mistake, not a program that means to deceive: against
    that only the arm's own power switch helps."""
    if marked(env):
        return marked(env)[0]
    for name, held in programs_above():
        if marked(held) or any(a.lower() in name.lower().split("/")[-1] for a in AGENTS[:3]):
            return f"{name.strip()} above it"
    return None


def _program(folder):
    """(words of its command, number of the program that started it) of a program that runs; no words if it has ended or is the kernel's own"""
    try:
        return [w for w in (folder / "cmdline").read_bytes().decode(errors="replace").split("\0") if w], int((folder / "stat").read_text().rsplit(")", 1)[1].split()[1])
    except (OSError, ValueError, IndexError):
        return [], 0


def queue_programs():
    """Numbers of the queue's own programs that stay when it rests: the one that hands the jobs out and the empty hosts of its workers. An agent started them, so they carry an agent's marks. Whether the
    queue rests is queue_at_work's question. A job, and whatever a job left behind, is not among them."""
    from simq import store
    from simq.gpu import held
    try:
        first = int((store.HOME / "run.pid").read_text())
    except (OSError, ValueError):
        return set()
    if not held([store.HOME / "run.lock"]) or not {"simq", "run"} <= set(_program(Path(f"/proc/{first}"))[0]):
        return set()                    # it has ended, and another program may have its number by now
    host = lambda words, above: above == first and any(Path(w).parts[-2:] == ("simq", "child.py") for w in words)
    return {first} | {int(p.name) for p in Path("/proc").glob("[0-9]*") if host(*_program(p))}


def agents_running():
    """["claude (4711)", "python3 (4712), started by an agent", ...]: every program on this computer that is an agent by its name, or that carries the marks of an agent's session in its environment: what
    a session started goes on when the session is closed. Linux shows the environment of the owner's own programs only."""
    out, queue = [], queue_programs()
    for folder in Path("/proc").glob("[0-9]*"):
        words, _ = _program(folder)
        name = next((Path(w).name for w in words[:2] if Path(w).name.lower().replace("-", "_").startswith(tuple(a.lower() for a in AGENTS))), None)
        if name:
            out.append(f"{name} ({folder.name})")
        elif words and int(folder.name) not in queue:
            try:
                held = {x.split("=", 1)[0] for x in (folder / "environ").read_bytes().decode(errors="replace").split("\0")}
            except OSError:
                continue
            if marked(held):
                out.append(f"{Path(words[0]).name} ({folder.name}), started by an agent")
    return sorted(out)


def few(names, most=8):
    """For the screen"""
    return "; ".join(names[:most]) + (f" and {len(names) - most} more" if len(names) > most else "")


def queue_at_work():
    """Why the simulation queue is not at rest. Its jobs run programs of many commits, and any of them could write to a port that is there."""
    from simq import store
    return store.at_work()


warned = []                     # what was said about running agents, once per program


def guard(config, owner_flag, env=None, stdin=None):
    """Before anything that can reach a servo. Mock arms pass; the real arm needs the owner at a terminal."""
    env, stdin = os.environ if env is None else env, stdin or sys.stdin
    if config.source == "mock":
        return
    why = []
    if env.keys() & {"SIMQ_HOME", "SIMQ_OUT", "SIMQ_SMOKE"}:
        why.append("this is a simulation queue job")
    agent = agent_near(env)
    if agent:
        why.append(f"this shell belongs to an agent ({agent}): open a plain terminal of your own")
    if not stdin.isatty():
        why.append("no terminal: the stop key needs one")
    if not owner_flag:
        why.append("--owner-at-the-switch was not given")
    if not looks_like_serial_port(config.port):
        why.append(f"port {config.port!r} is not a serial port on this machine")
    busy = queue_at_work()
    if busy:
        why.append(f"the simulation queue is not at rest ({' and '.join(busy)}). Type python -m simq pause and wait until it says so")
    if why:
        raise Refused("The real arm stays off: " + "; ".join(why) + ".")
    agents = agents_running()
    if agents and not warned:
        warned.append(agents)
        print("*** WARNING: programs of an agent run on this computer: " + few(agents) + ". Switch the arm's power off, pull its USB cable, and do step 4 of the page again: close them all, also in editors, and "
              "restart the laptop. Nothing here can keep another program away from the arm's port. ***", flush=True)


def guard_bus(protocol, port=None, torque=False):
    """In front of the bridge's own drivers: what the config allows decides, not what the client asks for. port None: the port
    is open already, or not asked for yet."""
    try:
        config = owner_config()
        if config.source == "mock":
            raise Refused("The real arm stays off: the config says port 'mock'.")
        if protocol != config.profile.get("busProtocol"):
            raise Refused(f"The real arm stays off: driver {protocol!r} is not the profile's {config.profile.get('busProtocol')!r}.")
        if port is not None and port != config.port:
            raise Refused(f"The real arm stays off: port {port!r} is not the {config.port!r} of the config.")
        guard(config, owner_present)
        if torque:
            guard_motion(config)
    except Refused as e:                # SystemExit would end the bridge without a word to the client
        raise PermissionError(str(e)) from None


def turns(profile):
    """Which servo drives which joint, and which way: what the joint check vouches for."""
    return [[j["servoId"], j["jointName"].split("_", 1)[1], j["sign"]] for j in sorted(profile["joints"], key=lambda j: j["servoId"])]


def zeros(profile):
    """{servo: [zero in ticks, the servo's own stored offset at the joint check]}"""
    return {str(j["servoId"]): [j["zeroOffsetTicks"], j.get("homingOffsetRef")] for j in profile["joints"]}


def moved_zeros(profile, offsets):
    """Servos whose own zero is not the one that the profile was calibrated with. offsets: {servo: ticks} as the bridge reads them now."""
    out = []
    for j in profile["joints"]:
        was, now = j.get("homingOffsetRef"), offsets.get(j["servoId"])
        if was is None or now is None:
            out.append(f"servo {j['servoId']}: " + ("the profile does not say its offset" if was is None else "it does not say its offset"))
        elif abs(was - now) > SAME_HOME:
            out.append(f"servo {j['servoId']}: its offset is {now} ticks and was {was} at the calibration")
    return out


HIGH_MM, ASIDE_DEG, JAW_RAD = 10., 8., .05      # how far the known poses of the joint check may be from where a profile puts them


def wrong_poses(profile, j):
    """Where this profile believes the arm was in the known poses of the joint check, if that is not where it was. This finds a wrong zero of
    any joint, however it got into the profile."""
    from .bf.servo_log import mapping_from_profile, ticks_to_rad
    from .kin import CLOSED, ArmKinematics
    from .player import Hand
    kin, mapping, out = ArmKinematics("stock"), mapping_from_profile(profile), []
    hand, angles = Hand(kin), lambda raw: [float(ticks_to_rad(x, m)) for x, m in zip(raw, mapping)]
    shut = angles([*[0] * 6, j["poses"]["touching"]])[6]
    if abs(shut - CLOSED) > JAW_RAD:
        out.append(f"the jaw {abs(shut - CLOSED) * 57.3:.0f} degrees off while its tips touched")
    for raw, both in j["poses"]["table"]:
        q = angles(raw)
        tips = hand.tips(q[:6], max(0., kin.jaw.to_open(q[6])))
        high = 1e3 * (max(tips, key=abs) if both else min(tips))
        if abs(high) > HIGH_MM:
            out.append(f"a fingertip {abs(high):.0f} mm {'above' if high > 0 else 'below'} the table it stood on")
    q = angles(j["poses"]["straight"])
    out += [f"{name.split('_joint')[0].replace('_', ' ')} at {q[k] * 57.3:+.0f} degrees with the arm straight ahead" for k, name in ((0, "shoulder_pan"), (3, "wrist_flex"), (4, "wrist_yaw_joint"), (5, "wrist_roll"))
            if abs(q[k]) * 57.3 > ASIDE_DEG]
    return out


def guard_motion(config):
    """Before torque comes on: the owner has seen every joint turn the way the model says, and this profile puts the arm where it was in the
    poses that they set by hand."""
    if config.source == "mock":
        return
    j = config.joints
    if config.profile.get("calibrated") is not True or config.profile.get("zerosFrom") == "joint check":
        raise Refused("Torque stays off: the servo zeros are only set by eye so far. First python -m arm.calibrate touch, then python -m arm.fit.")
    if not j or not j.get("ok") or j.get("format") != "arm-joints/3" or j["turns"] != turns(config.profile):
        raise Refused(f"Torque stays off: no passed joint check for this servo profile. joints: {JOINTS}")
    if any(home != j["zeros"][servo][1] for servo, (_, home) in zeros(config.profile).items()):
        raise Refused(f"Torque stays off: the servos were given new zeros after the joint check. Do the check again. joints: {JOINTS}")
    from .kin import short
    if short(config.profile):
        raise Refused(f"Torque stays off: the scale of servo {', '.join(map(str, short(config.profile)))} ends inside the range that the tests need. The page says what to do.")
    wrong = wrong_poses(config.profile, j)
    if wrong:
        raise Refused("Torque stays off: this servo profile has a wrong zero. In the joint check it puts " + "; ".join(wrong) +
                      ". Do the touches again, or the joint check in a new folder.")
