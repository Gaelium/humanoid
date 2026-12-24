"""The servo kit: feetech-servo-sdk and pyserial, which can make servos move. It lies in work/servokit, a folder of its own that is on no path, so that no
other program of the shared environment, no queue job and no other bridge can reach the arm. Only arm/bridge/drivers/feetech.py opens it, through ``load``,
and that asks the owner's guard first. Installed as requirements-servokit.txt says.
"""
import hashlib
import sys

from . import setup
from .kin import HERE

FOLDER = HERE.parent.parent / "servokit"
FILES = "1bfc6defeae07afdae82193340c71f2e2e7ac143d647d393ff7b61aa235f03b0"        # of every line of Python in it, as pip installed it from the two locked hashes


def fingerprint(folder):
    h = hashlib.sha256()
    for p in sorted(folder.rglob("*.py")):
        h.update(p.relative_to(folder).as_posix().encode() + b"\0" + p.read_bytes() + b"\0")
    return h.hexdigest()


def load(protocol, port):
    """Makes ``import scservo_sdk`` work in this process, after the owner's guard has passed. The folder does not stay on the path.

    :raises PermissionError: without the owner, or if the folder is not the locked kit
    """
    setup.guard_bus(protocol, port)
    unlocked()


def absent(p):
    """simq entry: what a queue job, an ordinary program of the shared environment, can see of the kit. -> {name: where it was found, or null}"""
    import importlib.util
    return dict(found={n: getattr(importlib.util.find_spec(n), "origin", None) for n in ("scservo_sdk", "serial", "feetech")}, folder_exists=FOLDER.is_dir(), path=sys.path, prefix=sys.prefix)


def unlocked():
    """For ``load`` and for the tests, which first put servos in memory in the place of the serial port."""
    if "scservo_sdk" in sys.modules:
        return
    if not FOLDER.is_dir() or fingerprint(FOLDER) != FILES:
        raise PermissionError(f"{FOLDER} is not there or not the locked servo kit. See requirements-servokit.txt.")
    sys.path.insert(0, str(FOLDER))
    try:
        import scservo_sdk, serial          # noqa: E401,F401  both stay in sys.modules
    finally:
        sys.path.remove(str(FOLDER))
