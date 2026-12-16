"""Read and cross-check cxcloth09's measured frame stream without advancing dynamics."""
import hashlib
import json
from types import SimpleNamespace

import numpy as np

from .access import digest
from .coupled_log import boundary, closing, read_block
from .coupled_setup import (
    ACTIVATE, BASE, BEGIN, CELLS, DT, LIFT, MOVIE, SAMPLE, STEPS, SUBSTEPS,
    build, fingerprint, observer, stack_identity,
)


def ticks(start, end):
    """Include the unchanging fabric before activation just once in the first block."""
    begin = 0 if start == ACTIVATE else start
    return np.arange((begin+MOVIE-1)//MOVIE*MOVIE, end, MOVIE)


def frames(start, end, raw, initial, parts):
    """Yield the measured post-exchange cloth and rigid display transforms in order."""
    schedule = ticks(start, end)
    n = len(schedule)
    active = int(np.sum(schedule >= ACTIVATE))
    if (raw["views"].shape != (n, parts, 12) or raw["statistics"].shape != (n, 6)
            or raw["articles"].shape != (active, len(initial), 3)
            or not all(np.isfinite(raw[k]).all() for k in ("views", "statistics", "articles"))):
        raise ValueError("Invalid film frame arrays")
    if n:
        rotation = raw["views"][:, :, 3:].reshape(n, parts, 3, 3)
        np.testing.assert_allclose(rotation@rotation.swapaxes(-1, -2),
                                   np.broadcast_to(np.eye(3), rotation.shape), rtol=0., atol=1.e-9)
        if np.any(np.linalg.det(rotation) < .99999999):
            raise ValueError("Reflected rigid transform")
    j = 0
    for i, tick in enumerate(schedule):
        stats = raw["statistics"][i]
        if tick < ACTIVATE:
            x, loads = initial, np.zeros((2, 2))
        else:
            x, loads = raw["articles"][j], raw["journal"][tick-start, :, 2, :2]
            j += 1
        if stats[2] != loads[:, 0].min() or stats[4] != loads[:, 1].max():
            raise ValueError("Displayed force disagrees with its reaction journal")
        yield int(tick), raw["views"][i], x, stats, loads


def scene(name, stage):
    if name not in CELLS or stage not in ("profile", "grip", "full"):
        raise ValueError("Select a recorded control or factor cell")
    folder = BASE/name
    path = folder/(stage+".json")
    if path.resolve() != path:
        raise ValueError("Redirected result")
    content = path.read_bytes()
    record = json.loads(content)
    identity = {k: record[k] for k in ("source", "cell", "journal", "frame_rate", "block_ticks")}
    if (record["source"] != stack_identity() or record["phase"] != stage
            or fingerprint(identity) != record["root_sha256"]
            or record["frame_rate"] != 25 or abs(record["frame_rate"]*DT*MOVIE-1.) > 1.e-12):
        raise ValueError("Different registered conditions")
    a = build(name)
    if record["cell"] != a.record:
        raise ValueError("Reconstructed plant differs from the recorded geometry")
    return SimpleNamespace(folder=folder, a=a, stage=stage, record=record, report_sha256=digest(content))


def verify(decoded, show=None):
    a, result, stage, folder = decoded.a, decoded.record, decoded.stage, decoded.folder
    stop = {"profile": boundary(boundary(ACTIVATE)), "grip": LIFT+1, "full": STEPS}[stage]
    ledger = result["progress"]
    if (ledger["end"] != stop or ledger["begin"] != ACTIVATE
            or result["clock"] != (stop-ACTIVATE)*SUBSTEPS):
        raise ValueError("Missing or repeated simulation ticks")
    initial = a.x+a.origin
    archive = []
    probe = observer(a)
    acquisition = None
    begin, count, sha = ACTIVATE, 0, result["root_sha256"]
    film = hashlib.sha256()
    for j in range(ledger["blocks"]):
        end = boundary(begin)
        if end == STEPS:
            name = "tail-"+result["run"]+".npz"
            if name != result["tail"] or (folder/name).resolve().parent != folder:
                raise ValueError("Invalid terminal block")
        else:
            name = f"block-{j:04d}.npz"
        meta, raw, sha = read_block(folder/name, sha, begin, end)
        if "task" in meta:
            acquisition = meta["task"]["acquisition"]
        archive.append(raw["journal"])
        probe.rows.extend(meta["observations"])
        for tick, poses, cloth, stats, loads in frames(begin, end, raw, initial, a.m.ngeom):
            if tick != count*MOVIE:
                raise ValueError("Discontinuous timeline")
            for values in (poses, cloth, stats, loads):
                film.update(values.tobytes())
            if show is not None:
                show(tick, poses, cloth, stats, loads)
            count += 1
        begin = end
    history = np.concatenate(archive)
    if (begin != stop or count != len(range(0, stop, MOVIE)) or sha != ledger["chain_sha256"]
            or digest(history.tobytes()) != ledger["reactions_sha256"]
            or [r["tick"] for r in probe.rows] != list(range(BEGIN, min(stop, LIFT), SAMPLE))
            or (stage != "profile" and (closing(history, SimpleNamespace(acquisition=acquisition)) != result["grip"]
            or probe.score() != result["probe"]))):
        raise ValueError("Frame, contact or observer record changed")
    return dict(cell=a.name, stage=stage, report_sha256=decoded.report_sha256,
                frames=count, fps=25, display_s=count/25., final_sample_s=(count-1)*MOVIE*DT,
                geometry_and_statistics_sha256=film.hexdigest(), chain_sha256=sha,
                reactions_sha256=ledger["reactions_sha256"], matching_scores=True)
