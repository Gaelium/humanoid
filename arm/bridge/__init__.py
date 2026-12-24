"""robot-sim real-robot bridge.

A small local process that exposes a servo bus (Feetech STS/SCS via the
pluggable drivers in ``bridge.drivers``) over a WebSocket so the browser
simulator can stream joint targets to a physical arm (and read its state
back). Run with ``python -m bridge --mock`` to develop without hardware.
"""

from .drivers import ServoBus, ServoGains, ServoInfo, ServoReading
from .server import BridgeServer

__all__ = [
    "BridgeServer",
    "ServoBus",
    "ServoGains",
    "ServoInfo",
    "ServoReading",
]
