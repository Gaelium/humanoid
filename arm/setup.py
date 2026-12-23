"""What only the owner knows about the built arm, and the guard in front of the real driver.

    private/arm.json   {"side": ..., "jaw": ..., "port": ..., "base_on_table": ..., "profile": ...}

There is no default for any of these. A missing key stops with the question to answer.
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
    "side": "Is the built arm the left or the right model? \"left\" or \"right\"",
    "jaw": "Which gripper is fitted: the hinged jaw it came with (\"stock\") or the printed 48 mm parallel jaw (\"parallel48\")?",
    "port": "Which serial port drives the arm, on the machine that runs the bridge?",
    "base_on_table": "Does the base stand directly on the table the objects lie on? true or false",
    "profile": "Path of the servo profile the calibration step wrote (its servo 7 zero must let the jaw close)",
}
OWNER = Path(os.environ.get("ARM_CONFIG") or HERE.parent / "private" / "arm.json")


owner_present = False           # set by arm/run.py from --owner-at-the-switch


class Refused(SystemExit):
    pass


@dataclass(frozen=True)
class ArmConfig:
    side: str
    jaw: str
    port: str
    base_on_table: bool
    profile: dict

    @property
    def source(self):
        return "mock" if self.port == "mock" else "real"


def check(c):
    missing = [k for k in ASK if k not in c]
    if missing:
        raise Refused("The owner has to answer first:\n" + "\n".join(f"  {k}: {ASK[k]}" for k in missing))
    if c["side"] not in ("left", "right") or c["jaw"] not in ("stock", "parallel48"):
        raise Refused(f"side {c['side']!r} or jaw {c['jaw']!r} is not one of the answers offered")
    if c["base_on_table"] is not True:
        raise Refused("Calibration and predictions assume the base stands on the same table as the objects.")
    return ArmConfig(**{k: c[k] for k in ASK})


def owner_config(path=OWNER):
    if not Path(path).exists():
        raise Refused(f"{path} does not exist. The owner has to answer first:\n" + "\n".join(f"  {k}: {v}" for k, v in ASK.items()))
    c = json.loads(Path(path).read_text())
    if isinstance(c.get("profile"), str):
        c["profile"] = json.loads((Path(path).parent / c["profile"]).read_text())
    return check(c)


def mock_profile(side, jaw):
    """bimanual-fold's prior profile, with the one change that lets servo 7 close: at the placeholder zero of
    2048 the 48 mm jaw's ticks run out 8.7 mm open (their decision 046)."""
    p = json.loads((MODELS / "profiles" / f"am-arm200-{side}{'-cloth' if jaw == 'parallel48' else ''}.profile.json").read_text())
    if jaw == "parallel48":
        p["joints"][6]["zeroOffsetTicks"] = 1300
    return p


def mock_config(side, jaw):
    return check(dict(side=side, jaw=jaw, port="mock", base_on_table=True, profile=mock_profile(side, jaw)))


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
