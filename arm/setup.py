"""What only the owner knows about the built arm, and the guard in front of the real driver.

    private/arm.json   {"base_fixed": true, "port": ..., "profile": ..., "joints": ...}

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

ASK = {
    "base_fixed": "true once the base stands flat on the table the objects lie on, nothing under it, and is clamped as step 1 says",
    "port": "the arm's serial port on the machine that runs the bridge",
    "profile": "path of the servo profile Simulo's zero wizard saved, later of the one arm.fit writes",
}
JOINTS = "path of the joints.json that ``python -m arm.calibrate joints`` wrote; without it torque stays off"
OWNER = Path(os.environ.get("ARM_CONFIG") or HERE.parent / "private" / "arm.json")


owner_present = False           # set by arm/run.py from --owner-at-the-switch


class Refused(SystemExit):
    pass


@dataclass(frozen=True)
class ArmConfig:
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
    missing = [k for k in ASK if k not in c]
    if missing:
        raise Refused("The owner has to answer first:\n" + "\n".join(f"  {k}: {ASK[k]}" for k in missing))
    if c["base_fixed"] is not True:
        raise Refused(f"The arm stays off until its base is fixed. base_fixed: {ASK['base_fixed']}")
    return ArmConfig(**{k: c[k] for k in ASK}, joints=c.get("joints"), jaw=c.get("jaw", "stock"))


def owner_config(path=OWNER):
    if not Path(path).exists():
        raise Refused(f"{path} does not exist. The owner has to answer first:\n" + "\n".join(f"  {k}: {v}" for k, v in ASK.items()))
    c = json.loads(Path(path).read_text())
    for k in ("profile", "joints"):
        if isinstance(c.get(k), str):
            c[k] = json.loads((Path(path).parent / c[k]).read_text())
    return check(c)


def mock_profile(jaw="stock"):
    """bimanual-fold's prior profile. The 48 mm jaw needs another zero of servo 7: at the placeholder of 2048 its ticks
    run out 8.7 mm open (their decision 046)."""
    p = json.loads((MODELS / "profiles" / f"am-arm200-left{'-cloth' if jaw == 'parallel48' else ''}.profile.json").read_text())
    if jaw == "parallel48":
        p["joints"][6]["zeroOffsetTicks"] = 1300
    return p


def mock_config(jaw="stock"):
    return check(dict(base_fixed=True, port="mock", profile=mock_profile(jaw), jaw=jaw))


def profile_hash(profile):
    """Of what turns ticks into angles."""
    from .bf.servo_log import mapping_from_profile
    return hashlib.sha256(json.dumps(mapping_from_profile(profile), sort_keys=True).encode()).hexdigest()


def guard(config, owner_flag, env=None, stdin=None):
    """Before anything that can reach a servo. Mock arms pass; the real arm needs the owner at a terminal."""
    env, stdin = os.environ if env is None else env, stdin or sys.stdin
    if config.source == "mock":
        return
    why = []
    if env.keys() & {"SIMQ_HOME", "SIMQ_OUT", "SIMQ_SMOKE"}:
        why.append("this is a simulation queue job")
    if env.keys() & {"CLAUDECODE", "CLAUDE_CODE_ENTRYPOINT", "AI_AGENT"}:
        why.append("this shell belongs to an agent")
    if not stdin.isatty():
        why.append("no terminal: the stop key needs one")
    if not owner_flag:
        why.append("--owner-at-the-switch was not given")
    if not looks_like_serial_port(config.port):
        why.append(f"port {config.port!r} is not a serial port on this machine")
    if config.profile.get("calibrated") is not True:
        why.append("the servo profile is not calibrated: run Simulo's zero wizard first")
    if why:
        raise Refused("The real arm stays off: " + "; ".join(why) + ".")


def turns(profile):
    """Which servo drives which joint, and which way: what the joint check vouches for."""
    return [[j["servoId"], j["jointName"].split("_", 1)[1], j["sign"]] for j in sorted(profile["joints"], key=lambda j: j["servoId"])]


def guard_motion(config):
    """Before torque comes on: the owner has seen every joint turn the way the model says."""
    if config.source == "mock":
        return
    j = config.joints
    if not j or not j.get("ok") or j["turns"] != turns(config.profile):
        raise Refused(f"Torque stays off: no passed joint check for this servo profile. joints: {JOINTS}")
