"""Local synthetic uint16 frames. Preserve exact inputs across simulator versions."""
from hashlib import sha256
from pathlib import Path
import tempfile

import numpy as np

from robot import home_view

from .optics import Frame


def save(directory, original, frames, order):
    camera = home_view.calibration("right")
    if len(set(order)) != len(order) or set(frames) != set(order):
        raise ValueError("Wrong fixture set")
    ordered = [original]+[frames[key] for key in order]
    if any(frame.camera != camera for frame in ordered):
        raise ValueError("Unexpected camera")
    directory.mkdir(exist_ok=True)
    if directory.is_symlink():
        raise ValueError("Unexpected fixture location")
    with tempfile.NamedTemporaryFile(dir=directory, prefix="optics-", suffix=".npy", delete=False) as f:
        np.save(f, np.stack([frame.image for frame in ordered]), allow_pickle=False)
    path = Path(f.name)
    return dict(file=path.name, size_bytes=path.stat().st_size, sha256=sha256(path.read_bytes()).hexdigest())


def load(directory, row, order):
    item = row["archive"]
    path = directory/item["file"]
    if (path.name != item["file"] or path.suffix != ".npy" or directory.is_symlink() or path.is_symlink()
            or path.stat().st_size != item["size_bytes"] or sha256(path.read_bytes()).hexdigest() != item["sha256"]):
        raise ValueError("Modified optical archive")
    camera = home_view.calibration("right")
    images = np.load(path, allow_pickle=False)
    if images.dtype != np.uint16 or images.shape != (len(order)+1, camera.height, camera.width):
        raise ValueError("Wrong image count, type or resolution")
    first = Frame(camera, images[0])
    frames = {name: Frame(camera, image) for name, image in zip(order, images[1:], strict=True)}
    if (first.digest != row["image"] or
            any(frame.digest != row["scenarios"][name]["frame"] for name, frame in frames.items())):
        raise ValueError("Exposure digest differs")
    return first, frames
