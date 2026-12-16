"""Mug pose and a directed handle estimate from calibrated depth only.

The mug-specific branch of robot.depth_pose at 0db3004dc9689f8f8f0aa4af2199df5ce8d044ee
is reproduced with candidate diagnostics and an optional axial-heading gate.
No patch to the checkpoint, no scoring inputs, no encounter identifiers.
"""
from math import degrees
import time

import numpy as np

from robot import depth_pose, home_layout, side_view

from . import mug, policy

AXIS_LIMIT = .77


def candidate(scene, points, record):
    """Run the frozen mug fit up to, but excluding, its yaw prior."""
    nominal = np.asarray(home_layout.DIMS["mug"][:3])
    span = np.ptp(points, axis=0)
    record.update(pixels=len(points))
    if (span[:2].max() > max(.315, 1.55*nominal.max()) or
            len(points) < 24 or span[:2].min() < .008 or span[2] < .001):
        raise depth_pose.Unseen("footprint")
    center, dims, theta = depth_pose.circular("mug", points, scene.table)
    record.update(axis_deg=degrees(theta), diameter_mm=1000.*dims[0], height_mm=1000.*dims[2])
    ratio = np.asarray(dims)/nominal
    if np.any(ratio < [.75, .58, .68]) or np.any(ratio > [1.49, 1.46, 1.16]):
        raise depth_pose.Unseen("size")
    x, y = center
    if not (.47 < x < 1.43 and -.31 < y < .34):
        raise depth_pose.Unseen("position")
    rank = abs(y-.1) + .42*(x-scene.front) + .27*np.sum(np.abs(np.log(ratio)))
    rank += abs(np.log(ratio[0]*ratio[2]))*.35
    record.update(rank=float(rank), gate="axis" if abs(theta) >= AXIS_LIMIT else "passed")
    return rank, center, dims, theta


def select(scene, note, *, gated):
    """Keep the same ordered components and ranking, varying only axial eligibility."""
    if scene.task != "mug":
        raise ValueError("Only the mug has an experimental rim fit")
    records, options = [], []
    note["candidates"] = records
    for i, points in enumerate(depth_pose.pieces(scene)):
        record = {}
        records.append(record)
        try:
            fit = candidate(scene, points, record)
        except depth_pose.Unseen as exc:
            record["gate"] = str(exc)
            continue
        if not gated or record["gate"] == "passed":
            options.append((i, fit))
    if not options:
        raise depth_pose.Unseen("no_object")
    index, (_, center, dims, theta) = min(options, key=lambda choice: choice[1][0])
    note.update(selected=index, axis_deg=degrees(theta))
    return center, dims, theta


def body(frame, note, *, gated=False):
    """Assemble the full planning input with unaltered support, obstacle and wall fits."""
    camera, image = frame.camera, frame.image
    scene = depth_pose.worktop("mug", camera, image)
    center, dims, theta = select(scene, note, gated=gated)
    x, y = center
    z, front, back = scene.table, scene.front, scene.back
    if not .43 < z < 1.33 or not .35 < front < x-.095 or back <= x+.06:
        raise depth_pose.Unseen("layout")
    neighbors = depth_pose.obstacles(scene, center)
    drive = float(np.clip(front-.333, .07, .53))
    room = home_layout.nominal("mug")
    room.update(room_id="depth", item_id="category", mu=.50, material="assumed",
                shape="standard", skirt=0, layout="observed", neighbors=neighbors,
                clutter=len(neighbors), x=x-drive, y=y, z=z, yaw=theta, drive=drive,
                front=front-drive, wall=back-drive, dims=[*dims, room["dims"][3]])
    return side_view.include(camera, image, room)


def direct(frame, room, note, acquire=None):
    """A stem observation supplies the heading. Absence leaves the heading unresolved."""
    note.update(second=False, extra_s=0., extra_cpu_s=0.)
    try:
        angle, votes = mug.stem_angle(frame.camera.cloud(frame.image), room)
    except depth_pose.Unseen:
        if acquire is None:
            raise depth_pose.Unseen("stem_unknown") from None
        other = acquire()
        note["second"] = True
        start, cpu = time.perf_counter(), time.process_time()
        try:
            angle, votes = mug.stem_angle(other.camera.cloud(other.image), room)
        except depth_pose.Unseen:
            raise depth_pose.Unseen("stem_unknown") from None
        finally:
            note.update(extra_s=time.perf_counter()-start, extra_cpu_s=time.process_time()-cpu)
    note.update(direction="direct_stem", votes=votes)
    return dict(room, yaw=angle)


def estimate(task, frame, acquire=None):
    """Deployable input boundary. At most one further frame, only on request."""
    if task != "mug":
        return policy.estimate(task, (frame,), baseline=True)
    note = {}
    room = body(frame, note)
    return direct(frame, room, note, acquire), note
