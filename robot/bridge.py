"""Forearm elbow and wrist steps. Measure the working housing across adjacent links."""
import mujoco as mj
import numpy as np


def fore(tag,length,mass,height,metal):
    if not height:
        return f'<geom type="capsule" name="{tag}fore" fromto="0 0 0 {length} 0 0" size=".023" mass="{mass}" rgba="{metal}"/>'
    if not .06<=height<=.16 or mass<=.16:
        raise ValueError("Forearm outside the tested design bounds")
    return f"""<geom type="capsule" name="{tag}fore" fromto="0 0 {height} {length} 0 {height}" size=".023" mass="{mass-.16}" rgba="{metal}"/>
          <geom type="capsule" name="{tag}riser" fromto="0 0 0 0 0 {height}" size=".022" mass=".07" rgba="{metal}"/>
          <geom type="capsule" name="{tag}drop" fromto="{length} 0 0 {length} 0 {height}" size=".018" mass=".09" rgba="{metal}"/>"""


def palm(tag,mass,height,slider,inspect,paint,metal,relief=False):
    distal=.051 if slider else .063
    if relief and not height:
        raise ValueError("Relief requires a drop wrist")
    front=.040 if relief else .029 if height else -.001
    # At fixed mass, replace the inboard rectangular volume by a short spindle.
    width,center=(distal-front)*.5,(distal+front)*.5
    main_mass=mass-(.120 if slider else 0.)-(.075 if height else 0.)
    if not height:
        dims=(".026",".025") if slider else (".032",".031")
    else:
        dims=(f"{width:.6g}",f"{center:.6g}")
    main=(f'<geom type="box" name="{tag}palm" size="{dims[0]} .080 .028" '
          f'pos="{dims[1]} 0 0" mass="{main_mass}" rgba="{paint}"/>')
    if relief:
        main=(f'<geom type="box" name="{tag}palm" size="{dims[0]} .080 .022" '
              f'pos="{dims[1]} 0 -.006" mass="{main_mass}" rgba="{paint}"/>')
    if height:
        length=".040" if relief else ".029"
        main+=f'<geom type="cylinder" name="{tag}spindle" fromto="0 0 0 {length} 0 0" size=".016" mass=".075" rgba="{metal}"/>'
    elif inspect:
        # Same distal 29–51 or 29–63 mm interval, never a substitute collision volume.
        main+=(f'<geom type="box" name="{tag}distal" size="{(distal-.029)*.5} .080 .028" '
               f'pos="{(distal+.029)*.5} 0 0" mass="0" rgba="0 0 0 0" contype="0" conaffinity="0"/>')
    return main


def standby(c,p):
    if not c.get("stow_down"):
        return p
    out=np.asarray(p,dtype=float).copy()
    out[4]=-out[4]
    out[2]=.56
    return out


class Sweep:
    """Finite cylinders/capsules and oriented boxes, independent of collision filtering."""
    def __init__(self,b,m,v):
        self.pairs=[]
        self.m=m
        self.v=v
        self.result={}
        self.segment=np.empty(6)
        for _,tag in b.arms:
            distal=["palm" if b.bridge else "distal"]
            if tag in b.centers:
                distal+=["guide"]
            shafts=["fore","drop","riser"] if b.bridge else ["fore"]
            if b.packed:
                from .package import BLOCKS,HIGH
                shafts.extend(BLOCKS)
                if tag not in b.centers:
                    distal.append("carrier")
                if getattr(b,"shield",None):
                    distal.append("front")
                if b.remote:
                    shafts.append("beltcase")
                if b.bridge==HIGH or b.remote:
                    distal.extend(j+k for j in "lr" for k in ("stem","pad","strip","nose")
                                  if k not in ("strip","nose") or
                                  mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,tag+j+k)>=0)
            for shaft in shafts:
                for housing in distal:
                    first,second=tag+shaft,tag+housing
                    record=dict(mm=1e5,t=0.)
                    self.pairs.append((m.geom(first).id,m.geom(second).id,record))
                    self.result[first+"-"+second]=record
        self.bounds=None
        if b.packed:
            from .package import Clearance
            self.bounds=Clearance(m,self.pairs)

    def observe(self,t):
        if self.bounds is not None:
            return self.bounds.observe(self.v,t)
        low=.20
        for i,j,reading in self.pairs:
            distance=mj.mj_geomDistance(self.m,self.v,i,j,.20,self.segment)
            if distance*1000<reading["mm"]:
                reading.update(mm=1000*distance,t=t)
            low=min(low,distance)
        return low
