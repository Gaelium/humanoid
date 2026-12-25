"""The servo kit: feetech-servo-sdk and pyserial, which can make servos move. It lies in work/servokit, a folder of its own that is on no path, so that no
other program of the shared environment, no queue job and no other bridge can reach the arm. Only arm/bridge/drivers/feetech.py opens it, through ``load``,
and that asks the owner's guard first. There is no other function here that opens it. Installed as requirements-servokit.txt says.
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


def load(protocol, port, instead=None):
    """Makes ``import scservo_sdk`` work in this process, after the owner's guard has passed. The folder does not stay on the path.

    instead: for the tests only, a class that takes the place of serial.Serial before anything can open a port, so that nothing here reaches a device and no guard is
    asked. It stays there for as long as the process lives.
    :raises PermissionError: without the owner, or if the folder is not the locked kit, or if the class could reach a device
    """
    if instead is None:
        setup.guard_bus(protocol, port)
        if getattr(sys.modules.get("serial"), "STAND_IN", False):
            raise PermissionError("In this process the serial port was replaced by one in memory. The real arm needs a program of its own.")
    elif not isinstance(instead, type) or any(c.__module__.split(".")[0] in ("serial", "io", "_io", "socket", "os") for c in instead.__mro__) or hasattr(instead, "fileno"):
        raise PermissionError("Only a serial port that exists in memory may stand in for the real one.")
    elif "serial" in sys.modules and not hasattr(sys.modules["serial"], "STAND_IN"):
        raise PermissionError("The real serial port is open to this process already.")
    if "scservo_sdk" not in sys.modules:
        if not FOLDER.is_dir() or fingerprint(FOLDER) != FILES:
            raise PermissionError(f"{FOLDER} is not there or not the locked servo kit. See requirements-servokit.txt.")
        sys.path.insert(0, str(FOLDER))
        try:
            import serial
            if instead:
                serial.STAND_IN = True
                serial.Serial = serial.serialposix.Serial = serial.serial_for_url = instead
            import scservo_sdk                  # noqa: F401  both stay in sys.modules
        finally:
            sys.path.remove(str(FOLDER))
    if instead:
        import serial
        from scservo_sdk import port_handler
        serial.Serial = instead
        if port_handler.serial.Serial is not instead:
            raise PermissionError("The kit still has the real serial port.")


def absent(p):
    """simq entry: what a queue job, an ordinary program of the shared environment, can see of the kit. -> {name: where it was found, or null}"""
    import importlib.util
    return dict(found={n: getattr(importlib.util.find_spec(n), "origin", None) for n in ("scservo_sdk", "serial", "feetech")}, folder_exists=FOLDER.is_dir(), path=sys.path, prefix=sys.prefix)
