"""Touch readings over robot-sim's bridge, torque off, and the bridge client they use (bimanual-fold decision 035).

Reduced copy: their servo-plan runner and command line are left out, because arm/robot.py is the only
code here that turns torque on. Changes are listed in arm/sources.json.
"""

from __future__ import annotations

import datetime as dt
import json
import time
from pathlib import Path
from typing import Callable

import numpy as np

from rig import record

from .ik import ARM_JOINTS
from .servo_log import mapping_from_profile, rad_to_ticks, ticks_to_rad

PROTOCOL_VERSION = 3
TOUCH_READS = 10
TOUCH_MAX_SPREAD_TICKS = 3  # the arm must be still: 3 ticks = 4.6 mrad
MAX_FRAME_BYTES = 1 << 20
TOUCH_FORMAT = "bimanual-fold-touch-log/1"


class BridgeError(RuntimeError):
    """The bridge answered ok: false."""


class SafetyStop(RuntimeError):
    """The bridge pushed safety_estop: torque is already cut bus-side."""


class BridgeClient:
    """Synchronous client for one bridge connection (protocol v3). `transport` is injectable for tests.

    A transport has send(text), recv(timeout) -> text and close().
    """

    def __init__(self, url: str, token: str, *, transport=None, timeout: float = 5.0) -> None:
        if transport is None:
            from websockets.sync.client import connect  # the bridge's own dependency

            transport = _WsTransport(connect(url, open_timeout=timeout, max_size=MAX_FRAME_BYTES))  # no Origin header
        self.t = transport
        self.timeout = timeout
        self._req = 0
        self.safety_reason: str | None = None
        reply = self.request("auth", token=token)
        ver = (reply.get("bridge") or {}).get("protocolVersion", 0)
        if ver < PROTOCOL_VERSION:
            raise BridgeError(f"bridge protocol {ver} < {PROTOCOL_VERSION}: refusing to drive hardware through it")
        self.bridge = reply["bridge"]

    def request(self, op: str, **payload) -> dict:
        self._req += 1
        rid = self._req
        self.t.send(json.dumps({"reqId": rid, "op": op, **payload}))
        deadline = time.monotonic() + self.timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise BridgeError(f"no answer to {op} within {self.timeout} s")
            msg = json.loads(self.t.recv(left))
            if msg.get("event") == "safety_estop":
                self.safety_reason = str(msg.get("reason", ""))
                raise SafetyStop(self.safety_reason)
            if msg.get("reqId") != rid:
                continue
            if not msg.get("ok"):
                raise BridgeError(f"{op}: {msg.get('error')} ({msg.get('code', '')})")
            return msg

    def connect_bus(self, port: str, baud: int, ids: list[int], protocol: str | None) -> dict:
        r = self.request("connect", port=port, baud=int(baud), servoIds=list(ids), **({"protocol": protocol} if protocol else {}))
        self.bridge = {**self.bridge, **r.get("bridge", {})}
        return r

    def read_state(self, ids: list[int]) -> list[dict]:
        return self.request("read_state", ids=list(ids))["servos"]

    def write_targets(self, targets: list[dict]) -> None:
        self.request("write_targets", targets=targets)

    def set_torque(self, enable: bool, ids: list[int] | None = None) -> None:
        self.request("set_torque", enable=bool(enable), **({"ids": list(ids)} if ids is not None else {}))

    def estop(self) -> None:
        self.request("estop")

    def close(self) -> None:
        try:
            self.request("disconnect")
        except (BridgeError, SafetyStop, OSError):
            pass
        self.t.close()


class _WsTransport:
    def __init__(self, ws) -> None:
        self.ws = ws

    def send(self, text: str) -> None:
        self.ws.send(text)

    def recv(self, timeout: float) -> str:
        return self.ws.recv(timeout=timeout)

    def close(self) -> None:
        self.ws.close()


# ---------------------------------------------------------------------------
# Touches (torque off)
# ---------------------------------------------------------------------------


def capture_touch(client: BridgeClient, ids: list[int], *, reads: int = TOUCH_READS, period: float = 0.02,
                  max_spread: int = TOUCH_MAX_SPREAD_TICKS, sleep: Callable[[float], None] = time.sleep) -> dict:
    """Median ticks of `reads` reads, and whether the arm held still (every servo's spread <= max_spread ticks)."""
    rows = []
    for k in range(reads):
        got = {int(s["id"]): int(s["ticks"]) for s in client.read_state(ids)}
        missing = [i for i in ids if i not in got]
        if missing:
            raise BridgeError(f"servos {missing} missing from read_state")
        rows.append([got[i] for i in ids])
        if k + 1 < reads:
            sleep(period)
    a = np.array(rows)
    spread = (a.max(0) - a.min(0)).astype(int)
    return {"ticks": {str(i): int(round(float(np.median(a[:, k])))) for k, i in enumerate(ids)},
            "spread": {str(i): int(s) for i, s in zip(ids, spread)}, "reads": reads, "still": bool(np.all(spread <= max_spread))}


def write_touch_header(fh, *, arm: str, sheet: str, profile: dict, tool: str, created: str, bridge: dict, notes: str = "") -> None:
    fh.write(json.dumps({"format": TOUCH_FORMAT, "kind": "header", "arm": arm, "sheet": sheet, "created": created,
                         "profile": {"profileId": profile.get("profileId"), "joints": mapping_from_profile(profile)},
                         "touch_tool": tool, "bridge": bridge, "notes": notes}, separators=(",", ":")) + "\n")
    fh.flush()


def write_touch_log(path: Path | str, q_by_label: dict, profile: dict, *, arm: str, sheet: str,
                    tool: str = "synthetic", created: str = "synthetic") -> Path:
    """A touch log as run_touches writes it, from joint angles (rad, the profile's first joints): synthetic sessions."""
    mapping = mapping_from_profile(profile)
    with Path(path).open("x") as fh:
        write_touch_header(fh, arm=arm, sheet=sheet, profile=profile, tool=tool, created=created, bridge={"version": "synthetic"})
        for t, (lab, q) in enumerate(q_by_label.items()):
            ticks = {str(m["servoId"]): int(rad_to_ticks(v, m)) for v, m in zip(q, mapping)}
            for m in mapping[len(q):]:
                ticks[str(m["servoId"])] = int(m["zeroOffsetTicks"])
            fh.write(json.dumps({"kind": "touch", "label": lab, "t": float(t), "ticks": ticks, "spread": {k: 0 for k in ticks},
                                 "reads": TOUCH_READS, "still": True}, separators=(",", ":")) + "\n")
    return Path(path)


def load_touches(path: Path | str, n_joints: int = 6, mapping: list[dict] | None = None) -> dict:
    """{label: q (n_joints,) rad} of the last still touch per label, plus the header, from a touch log.

    The log keeps raw ticks. They are decoded with the header's profile mapping, or with `mapping` (a profile's
    joint list, e.g. the one a grid fit was made against) when given: the raw ticks do not depend on the
    profile capture.py was run with, only their decoding does.
    """
    rows = record.lines(path)
    head = rows[0] if rows else {}
    if head.get("format") != TOUCH_FORMAT:
        raise ValueError(f"{path} is not a {TOUCH_FORMAT} log, or its first line is not whole")
    by_name = {m["jointName"]: m for m in (head["profile"]["joints"] if mapping is None else mapping)}
    mapping = [by_name[f"{head['arm']}_{j}"] for j in ARM_JOINTS[:n_joints]]  # arm joints in kinematic order, by name
    out = {}
    for obj in rows[1:]:
        if obj.get("kind") != "touch" or not obj.get("still"):
            continue
        out[obj["label"]] = np.array([float(ticks_to_rad(obj["ticks"][str(m["servoId"])], m)) for m in mapping])
    return {"header": head, "q": out}


FAR_CHECK_CORNERS = ("C1", "C4")  # charuco.FAR_CHECK_CORNERS (capture.py does not import OpenCV; a test keeps them equal)


def touch_labels(sheet: str, placement: str | None = None, labels: str | None = None) -> list[str]:
    """The labels a touch capture asks for: explicit --labels, else the sheet's defaults (step 1, 2 or 3)."""
    if placement is not None and sheet != "board":
        raise SystemExit("--placement is for the board sheet's check touches (step 3)")
    if labels:
        return labels.split(",")
    if sheet == "grid":
        return [f"P{k}" for k in range(1, 10)]
    if placement is not None:
        return [f"{placement}{c}" for c in FAR_CHECK_CORNERS]
    return ["T1", "T2", "T3", "T4", "C1", "C2", "C3", "C4"]


def run_touches(client: BridgeClient, profile: dict, labels: list[str], out: Path, *, arm: str, sheet: str, tool: str,
                ask: Callable[[str], str] = input, sleep: Callable[[float], None] = time.sleep) -> int:
    """Interactive: for each label, Connor holds the touch point on it and presses Enter. Torque stays off."""
    ids = [int(j["servoId"]) for j in profile["joints"]]
    client.set_torque(False)  # the bus opens with torque off; say so again before anyone handles the arm
    t0 = time.monotonic()
    n = 0
    with Path(out).open("x") as fh:
        write_touch_header(fh, arm=arm, sheet=sheet, profile=profile, tool=tool,
                           created=dt.datetime.now().isoformat(timespec="seconds"), bridge=client.bridge)
        for lab in labels:
            while True:
                reply = ask(f"[{arm} {sheet}] Hold the touch point on {lab}, keep still, press Enter (s = skip, q = quit): ").strip().lower()
                if reply == "q":
                    return n
                if reply == "s":
                    break
                r = capture_touch(client, ids, sleep=sleep)
                fh.write(json.dumps({"kind": "touch", "label": lab, "t": round(time.monotonic() - t0, 3), **r}, separators=(",", ":")) + "\n")
                fh.flush()
                if r["still"]:
                    n += 1
                    break
                print(f"  moved during the reads (spread {r['spread']} ticks): hold still and press Enter again")
    return n
