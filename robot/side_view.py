"""Detect near side panels in a point cloud before choosing an arm and stop.

All distances in the fitted records use the camera calibration's initial base
frame. A moved base must not carry the perceived obstacles along with it.
"""
import numpy as np

from .depth_pose import peaks


def panels(points,front,back,nearest=False):
    """``nearest``: of the planes that could be the inner face of a return, take the one next to the robot instead of the one with most points. Beside the camera the inner face is
    seen at a flat angle and has few points. A slice of 7 mm through the front end and the top of the same return, up to 36 mm farther out, can have more and passes as a face."""
    x,y,z=np.asarray(points).T
    region=(x>.21)&(x<1.80)&(z>.230)&(z<1.55)
    result=[]
    for sign in (1,-1):
        side=sign*y
        ok=region&(side>.410)&(side<.865)
        found=peaks(side[ok&(x<front-.018)],minimum=25)
        for votes,inner in sorted(found,key=lambda p:p[1]) if nearest else found:
            plane=ok&(np.abs(side-inner)<.005)
            u,w=x[plane],z[plane]
            lo,hi=np.percentile(u,[.7,99.6])
            patch=u<front-.018
            if (patch.sum()<26 or np.ptp(u[patch])<.023 or np.ptp(w[patch])<.047
                    or hi-lo<.061 or np.ptp(w)<.070):
                continue
            # Distinguish a return alongside the robot from the rear of a recess.
            # Fit the near portion so the tall rear wall cannot set its height.
            near=u<front+.085
            top=float(np.percentile(w[near],99.8))
            if top<.45:
                continue
            # To infer a free upper edge, require distant returns above and
            # outboard or a visible top surface. With a clipped view close the volume.
            behind=(x>lo)&(x<front+.20)&(z>top+.015)&(z<top+.175)&(side>inner+.022)
            cap=(x>lo)&(x<front+.085)&(np.abs(z-top)<.005)&(side>inner+.010)&(side<inner+.052)
            bounded=bool(behind.sum()>=18 or (cap.sum()>=20 and np.ptp(x[cap])>.034))
            # Extrapolate the hidden leading edge up to the front of a typical
            # counter return. Retain the raw bounds so that errors can be scored.
            result.append(dict(sign=sign,inner=inner,near=float(lo),high=top,
                               start=float(max(.10,min(lo-.014,front-.175))),end=float(max(hi+.020,back)),
                               bounded=bounded,height=top+.021 if bounded else 1.65,
                               clear=inner-.006,points=int(plane.sum())))
            break
    return result


def include(camera,image,estimate):
    """No ray or solver access. The same uint16 frame is used for target and walls."""
    walls=panels(camera.cloud(image),estimate["front"]+estimate["drive"],
                 estimate["wall"]+estimate["drive"])
    if walls:
        # A near panel changes the side sweep into the existing high approach.
        return dict(estimate,observed_sides=walls,skirt=walls[0]["sign"])
    return estimate


def score(world,estimate):
    """Scoring only. A return is not the same thing as a far partition."""
    walls=estimate.get("observed_sides",[])
    actual=[]
    sign=world.get("skirt")
    if sign:
        actual.append((sign,1.09))
        if world.get("other_return"):
            actual.append((-sign,world["other_return"]))
    geom=[]
    for side,high in actual:
        panel=next((v for v in walls if v["sign"]==side),None)
        data=dict(sign=side,found=panel is not None)
        if panel:
            near=world["drive"]+world["front"]-.156
            y=.5*world["aisle"]-.021
            data.update(error_y_mm=1000.*(panel["inner"]-y),
                        error_x_mm=1000.*(panel["near"]-near),
                        error_top_mm=1000.*(panel["high"]-high),
                        unmodeled_mm=1000.*max(0.,panel["clear"]-y,panel["start"]-near,
                                              high-panel["height"],world["drive"]+world["wall"]-.35-panel["end"]))
        geom.append(data)
    return dict(faces=geom,detected=len(walls),
                false=len(walls)-sum(t["found"] for t in geom))
