"""Synthetic CPU control for the exact hand kernel used by cxcloth09.

Expose only the top article to one barrel. The only relative velocity is
along the barrel, so load, shear buildup, center moment and the full
per-vertex reaction can be checked independently. Never opens a CUDA device.
"""
import os
from types import SimpleNamespace

import numpy as np

from .coupled_setup import BASE, DT, SUBSTEPS, build, device_hand, observer
from .moving import barrel_sites


def expected(a, packet, steps):
    sheet = a.sheets[-1]
    sites = a.sensor
    p = sites.points(sheet.vertices)
    skin = observer(a).skin
    selected, normal, relative = barrel_sites(
        p, np.zeros_like(p), sites.area, packet, 1, skin)
    if len(selected) == 0 or np.max(np.abs(p[selected, 1])) >= .032:
        raise ValueError("Require interior barrel contact")
    np.testing.assert_allclose(relative, np.broadcast_to([0., .05, 0.], relative.shape), atol=1.e-12)
    center = packet[0]+[skin.radius-.008, 0., skin.radius-.029]
    n = p[selected]-center
    n[:, 1] = 0.
    n /= np.linalg.norm(n, axis=1)[:, None]
    shear_k = .5*skin.stiffness
    # Each call advances the stored elastic shear. The same velocity keeps
    # every saturated site on the Coulomb boundary until separation.
    trial = .05*(steps*DT/SUBSTEPS*shear_k+2.*skin.damping*np.sqrt(shear_k*skin.rho))
    f = np.zeros_like(p)
    f[selected] = n*normal[:, None]
    f[selected, 1] -= np.minimum(a.c["face_mu"]*normal, trial*sites.area[selected])
    force = f.sum(axis=0)
    moment = np.cross(p-packet[0], f).sum(axis=0)
    return normal.sum(), -force, -moment, sites.scatter(f, len(sheet.vertices))


def measure(a, wp):
    g = a.g
    n, top = len(g.vertices), len(a.sheets[-1].vertices)
    x = g.vertices.copy()
    x[:-top, 2] = -1.
    x[-top:, 2] = 0.
    material = np.vstack([np.tile([r, rho, 2-j], (count, 1))
                          for j, (count, r, rho) in enumerate(a.stack.strata)])
    shell = SimpleNamespace(dt=DT/SUBSTEPS, fixed=True, sheet=g,
                            x=wp.array(x, dtype=wp.vec3d), v=wp.zeros(n, dtype=wp.vec3),
                            faces=wp.array(g.triangles, dtype=wp.vec3i),
                            force=wp.zeros(n, dtype=wp.vec3l), high=wp.zeros(10, dtype=float),
                            material=wp.array(material, dtype=wp.vec3))
    hand = device_hand(a, shell)
    pose = np.zeros((2, 6, 3))
    pose[:, 1:4] = np.eye(3)
    center = np.unique(x[-top:, 0])[4]
    pose[0, 0] = [center+.008-.001*a.cell.end, 0., .029+.002-.0001]
    pose[0, 4, 1] = -.05
    pose[1, 0, 0] = .45
    hand.pose.assign(pose)
    checks = []
    for step in (1, 2):
        shell.force.zero_()
        hand.before(shell, 0)
        normal, force, moment, expected_vertices = expected(a, pose[0], step)
        out = hand.output.numpy()
        node = shell.force.numpy().astype(float)/2**32
        memory = hand.memory.numpy()
        if (not np.any(memory[:, 0]) or np.any(memory[:, 1]) or np.any(out[1])
                or np.any(out[0, 2, 1:]) or np.any(node[:-top]) or np.any(shell.high.numpy())
                or np.any(hand.high.numpy()[[0, 3]])):
            raise ValueError("Failed isolated barrel or material index control")
        np.testing.assert_allclose(out[0, 2, 0], normal, rtol=5.e-4, atol=5.e-6)
        np.testing.assert_allclose(out[0, 0], force, rtol=5.e-4, atol=5.e-6)
        np.testing.assert_allclose(out[0, 1], moment, rtol=5.e-4, atol=5.e-7)
        np.testing.assert_allclose(node[-top:], expected_vertices, rtol=5.e-4, atol=5.e-6)
        np.testing.assert_allclose(node.sum(axis=0), -out[0, 0], rtol=0., atol=1.e-6)
        checks.append(dict(step=step, normal_N=float(normal),
                           normal_error_N=float(abs(out[0, 2, 0]-normal)),
                           force_error_N=float(np.linalg.norm(out[0, 0]-force)),
                           moment_error_Nm=float(np.linalg.norm(out[0, 1]-moment)),
                           vertex_error_N=float(np.abs(node[-top:]-expected_vertices).max()),
                           balance_N=float(np.linalg.norm(node.sum(axis=0)+out[0, 0]))))
    pose[0, 0, 2] += .1
    hand.pose.assign(pose)
    shell.force.zero_()
    hand.before(shell, 0)
    if np.any(hand.memory.numpy()) or np.any(hand.output.numpy()) or np.any(shell.force.numpy()):
        raise ValueError("Residual shear or load after separation")
    return dict(cell=a.name, sites=a.record["sites"], checks=checks, separated=True)


def verify():
    if os.environ.get("CUDA_VISIBLE_DEVICES") != "" or len(os.sched_getaffinity(0)) != 1:
        raise RuntimeError("Require one CPU lane with GPU hidden")
    path = BASE.parent/"warp-cpu"
    if path.resolve() != path:
        raise ValueError("Unexpected cache directory")
    path.mkdir(parents=True, exist_ok=True)
    os.environ["WARP_CACHE_PATH"] = str(path)
    import warp as wp
    wp.config.quiet = True
    wp.init()
    with wp.ScopedDevice("cpu"):
        if wp.get_device().is_cuda:
            raise RuntimeError("No GPU for this check")
        return [measure(build(name), wp) for name in ("nodes2", "stagger2", "nodes8", "stagger8")]
