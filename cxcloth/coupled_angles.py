"""Optical comparisons of the same saved geometry under three inspection views."""
import math
import numpy as np


VARIANTS = ("original", "oblique", "tight")


def view_pair(camera, a, t, variant):
    from .coupled_view import camera_mix, views
    if variant not in VARIANTS:
        raise ValueError("Unknown view")
    if variant == "original":
        return views(camera, a, t)
    # The oblique camera tests the older Gallery azimuth. The tight camera
    # keeps the exact horizontal alignment with the nominal finger axes.
    top = a.stack.layers[-1]
    yaw = top["yaw"]
    offset = -.014 if variant == "tight" else .016
    dx = -.5*top["size"][0]+offset
    near = a.origin+np.array([dx*math.cos(yaw), dx*math.sin(yaw), .048])
    wide = np.array([.43, 0., .695])
    span = .120 if variant == "tight" else .165
    angle = math.degrees(yaw)-90. if variant == "tight" else -96.
    zoom = camera_mix(t)
    def blend(v, main):
        slide = (1.72/span)**(-v)
        distance = (slide-span/1.72)/(1.-span/1.72)
        focus = distance*wide+(1.-distance)*near
        az = (-124. if main else -112.)*(1.-v)+angle*v
        alt = (21.-8.*v) if main else (31.-11.*v)
        return camera(focus, az, alt, 1.72*slide)
    return [blend(zoom, True), blend(1.-zoom, False)]


def interval(view, wall, size, tips, radius):
    """Parallel-projection extents. A negative 4 mm gap denotes horizontal overlap."""
    focus, direction, span = view
    right = np.cross([0., 0., 1.], direction)
    right /= np.linalg.norm(right)
    rotation = wall[3:].reshape(3, 3)
    edge = (wall[:3]-focus)@right-np.abs(rotation.T@right)@size
    width = span*864./544.
    delta = tips[0, :3]-tips[1, :3]
    axes = tips[:, 3:].reshape(2, 3, 3)[:, :, 2]
    q = np.abs(axes@right).clip(0., 1.)
    half = .032*q+radius*np.sqrt(1.-q*q)
    gap = abs(delta@right)-half.sum()
    # Project a hypothetical 4 mm opening with both axes and centerline
    # direction fixed. This does not displace any rendered geometry.
    tight = abs(delta@right)/np.linalg.norm(delta)*(2.*radius+.004)-half.sum()
    return dict(horizontal_span_mm=1000.*width, partition_edge_px=(.5+edge/width)*864.,
                projected_barrel_mm=64.*q.max(), displayed_gap_mm=1000.*gap,
                projected_4mm_gap_mm=1000.*tight)


def optics(view, a, poses):
    wall = a.m.geom("partition-1").id
    tips = [a.m.geom(key+"nose").id for key in a.arm.keys]
    return {k: float(v) for k, v in interval(view, poses[wall], a.m.geom_size[wall],
                                           poses[tips], .001*a.cell.end).items()}
