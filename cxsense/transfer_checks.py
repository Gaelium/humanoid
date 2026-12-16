"""Input and outcome checks for the camera-guided mug transfer experiment."""
import json
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np

from . import audit, study


def robot_xml(xml):
    """Compare the complete robot declaration while excluding the unknown scene."""
    tree = ET.fromstring(xml)
    world = tree.find("worldbody")
    bases = world.findall("body[@name='base']")
    if len(bases) != 1:
        raise ValueError("Expected one chassis")
    base, = bases
    for sensor in ("depth_unit", "depth_unit_l", "camera_seat", "camera_seat_l"):
        if len(base.findall(f".//geom[@name='{sensor}']")) != 1:
            raise ValueError("The two-post mount is missing or duplicated")
    for item in list(world):
        if item is not base:
            world.remove(item)
    text = ET.canonicalize(ET.tostring(tree, encoding="unicode"), strip_text=True)
    return study.digest(text.encode())


def command(program, binding):
    """Store array bytes, scalar parameters and all segment slots. Never use pickle."""
    if getattr(program, "feedback", None) is not None:
        raise ValueError("Feedback programs are outside this study")

    def serialize(value):
        if isinstance(value, np.ndarray):
            if value.dtype.hasobject:
                raise TypeError("Indirect command array")
            return dict(dtype=value.dtype.str, shape=value.shape, data_hex=value.tobytes().hex())
        if isinstance(value, np.generic):
            return value.item()
        kind = type(value)
        if isinstance(value, SimpleNamespace) or kind.__module__ in ("fable.program", "fable.kin"):
            attrs = dict(vars(value)) if hasattr(value, "__dict__") else {}
            for cls in kind.__mro__:
                for key in getattr(cls, "__slots__", ()):
                    attrs[key] = getattr(value, key)
            return dict(kind=kind.__module__+"."+kind.__qualname__, fields=attrs)
        raise TypeError(f"Unknown program field {kind}")

    return json.dumps(dict(binding=binding, program=program), default=serialize,
                      sort_keys=True, allow_nan=False, separators=(",", ":"))


def channel(seed, duration):
    """The original packet generator, independent of simulator state."""
    rng = np.random.default_rng([seed, 195])
    loss = rng.uniform(.01, .05)
    delay = int(rng.integers(2, 6))
    frames = round(200*duration)
    return dict(delay_ms=delay*5, frames_lost=int((rng.random(frames) < loss).sum()), frames=frames)


def old_control(row, old):
    ref = old[row["layout"], row["offset"], "S"]
    if int(ref["seed"]) != row["seed"] or ref["R_sha256"] != row["image_sha256"]:
        raise ValueError("Exposure differs from cxangle01")
    if row["method"] in ("S", "B"):
        r = row["observation"]
        ref = old[row["layout"], row["offset"], row["method"]]
        for key in ("direction", "refusal"):
            if (ref[key] or None) != r.get(key):
                raise ValueError("Optical response changed")
        for key in ("accepted", "correct", "target", "error_deg", "estimate_deg", "pose"):
            expected = float(ref[key]) if ref[key] else None
            if expected != r.get(key):
                raise ValueError("Pose control changed")


def verify_action(row):
    p, loads = row["physical"], row["loads"]
    m = p["metrics"]
    program = row["command"]
    if study.digest(program.encode()) != row["command_sha256"]:
        raise ValueError("Altered input program")
    if (row["robot_sha256"] != row["planner_robot_sha256"]
            or p["assets_sha256"] != row["frame_assets_sha256"]
            or m["initial_sha256"] != row["initial_sha256"] or not m["final_sha256"]):
        raise ValueError("Mismatched robot or scene")
    expected = channel(row["seed"], p["duration"])
    if (any(m[k] != expected[k] for k in ("delay_ms", "frames_lost")) or
            loads["samples"] != expected["frames"] or loads["drive"]["steps"] != expected["frames"]*20
            or loads["drive"]["dt_us"] != 250):
        raise ValueError("Delay, loss or integration mismatch")
    if (m["support_audit"]["peak_N"] != row["peak_N"] or m["support_audit"]["peak_N"] >
            loads["peak_support_excess_N"]+1.e-8 or abs(m["wrist_Nm"]-loads["wrist_Nm"]) > 1.e-8):
        raise ValueError("Inconsistent load audit")
    if any(row[k] != p[k] for k in ("events", "passed", "peak_N", "screen_mm", "executed", "duration", "sim_s")):
        raise ValueError("Dynamic result mismatch")


def verify_tape(directory, row):
    saved = row["loads"]["tape"]
    filename = Path(saved["file"])
    if filename.name != saved["file"] or filename.suffix != ".npz":
        raise ValueError("Unexpected tape path")
    path = directory/filename
    if (path.is_symlink() or path.stat().st_size != saved["size_bytes"]
            or study.digest(path.read_bytes()) != saved["sha256"]):
        raise ValueError("Changed replay artifact")
    with np.load(path, allow_pickle=False) as data:
        n = int(np.ceil(row["duration"]*20.-1.e-8))
        if (saved["frames"] != n or saved["fps"] != 20 or
                any(len(data[k]) != n for k in ("t", "phase", "qpos", "qvel", "ctrl", "item"))
                or not np.allclose(data["t"], np.arange(n)*.05, rtol=0., atol=1.e-8)):
            raise ValueError("Incomplete capture")


def conservative(row):
    return int(audit.score(row) and row["peak_N"] <= 10. and row["clearance"]["all"]["mm"] >= 0.)


def mechanical(row):
    if not row["executed"]:
        return set()
    task_events = {"park", "disturb", "acquire", "pair", "slip", "lift", "reorient", "place", "stable", "release"}
    return set(row["events"])-task_events
