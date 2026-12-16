"""Commit to a private random key without drawing any evaluation case.

This module has no code path for generating scenes or revealing a key.
The public digest alone can accompany the protocol and its future freezes.
"""
from datetime import datetime, timezone
from hashlib import sha256
import json
import os
from pathlib import Path
import secrets

ROOT = Path(__file__).resolve().parents[1]
LABEL = "cxhomes01"
DOMAIN = b"Gaelium/humanoid/codex-development/cxhomes01/key/v1\0"


def commitment(key):
    if type(key) is not bytes or len(key) != 32:
        raise ValueError("A 256-bit key is required")
    return sha256(DOMAIN + key).hexdigest()


def reserve(parent):
    parent = Path(parent)
    if parent != parent.resolve():
        raise ValueError("Use an absolute private directory without redirection")
    parent.mkdir(mode=0o700, exist_ok=True, parents=True)
    # A second invocation cannot silently replace the first commitment.
    root = parent/LABEL
    root.mkdir(mode=0o700)
    key = secrets.token_bytes(32)
    record = dict(benchmark=LABEL, scheme="sha256-v1", commitment=commitment(key),
                  reserved_utc=datetime.now(timezone.utc).isoformat(timespec="seconds"))
    for name, data in (("key.bin", key),
                       ("commitment.json", (json.dumps(record, sort_keys=True, indent=2)+"\n").encode())):
        fd = os.open(root/name, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        with os.fdopen(fd, "wb") as out:
            out.write(data)
            out.flush()
            os.fsync(fd)
    return record


if __name__ == "__main__":
    print(json.dumps(reserve(ROOT/".local"/"cxbench"), sort_keys=True, indent=2))
