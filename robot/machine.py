"""Shared SI geometry, drive assumptions and actuator-limited articulated plant."""
import math
from dataclasses import dataclass,replace

from . import package

import numpy as np
import mujoco as mj


@dataclass(frozen=True)
class Design:
    name: str
    mass: float
    link: float
    shoulder: float
    rate: float
    play: float
    squeeze: float
    peak: tuple
    continuous: tuple
    stiffness: tuple
    velocity: tuple
    kd: tuple
    friction: tuple
    wheel_peak: float = 5.5
    offset: float = 0.12
    x0: float = 0.04
    track: float = .43
    wheel_radius: float = .085
    upper_kg: float = .88
    fore_kg: float = .72
    palm_kg: float = .54
    lift_kg: float = 1.1
    counter_kg: float = 0.
    zmin: float = .05
    stem_extra: float = 0.
    wheel_x: float = .16        # support polygon: drive wheels at (wheel_x, +-track/2) and either one caster at
    caster_x: float = -.21      # (caster_x, 0) or, with caster_half, two at (caster_x, +-caster_half)
    caster_half: float = 0.
    unit: object = None         # package.Unit, a wrist with a weight of its own. Off by default


# Design targets for the first motion screen. Not motor ratings.
AHA = Design("aha", 51, .315, .18, 66, .005, 18,
             (105, 5.2, 5.2, 3.2, 3.2, 2.8), (65, 1.5, 1.5, 1.0, 1.0, .85),
             (14000, 260, 190, 65, 65, 55), (.32, 3.2, 3.2, 4, 4, 4),
             (400, 18, 8.5, 1.8, 1.8, 1.5), (3, .12, .12, .08, .08, .08))
TWIN = Design("twin", 43, .365, .18, 200, .0015, 36,
              (125, 16, 12, 5.5, 5.5, 4), (80, 7, 5, 2.5, 2.5, 1.5),
              (27000, 1050, 660, 195, 195, 120), (.38, 2.5, 3.0, 4, 4, 4),
              (520, 45, 22, 4, 4, 2.8), (3, .16, .12, .08, .08, .08))
# Costed variants. Ratings are derated design hypotheses, never stall values.
# Mass includes counterweights. Center of the wrist pitch gear is in the hand.
BELT = Design("belt", 50, .365, .18, 200, .0035, 36,
              (106, 10.2, 10.2, 4, 5, 4), (74, 6.8, 6.8, 1.54, 2.30, 1.54),
              (23000, 620, 520, 145, 185, 125), (.18, 1.8, 1.8, 2.75, 1.65, 2.75),
              (740, 47, 24, 3.8, 4, 3.2), (5, .21, .18, .11, .12, .09),
              wheel_peak=4.08, upper_kg=1.93, fore_kg=.70, palm_kg=.78,
              lift_kg=2.18, counter_kg=1.8, zmin=.23)
CAN = Design("can", 46, .365, .18, 200, .0015, 36,
             (106, 16, 16, 4, 5, 4), (74, 8.1, 8.1, 1.54, 2.30, 1.54),
             (23000, 1050, 660, 145, 185, 125), (.18, 2.5, 3., 2.75, 1.65, 2.75),
             (680, 45, 22, 3.8, 4, 3.2), (5, .16, .12, .11, .12, .09),
             wheel_peak=4.08, upper_kg=.99, fore_kg=.70, palm_kg=.78,
             lift_kg=1.36, counter_kg=1.8, zmin=.23)
PACKED=replace(BELT,name="packed",offset=package.REACH)
DESIGNS = {d.name: d for d in (AHA, TWIN, BELT, CAN, PACKED)}
for _mm in (4,8):
    _name=f"packed{151+_mm}"
    DESIGNS[_name]=replace(PACKED,name=_name,offset=package.REACH+.001*_mm,stem_extra=.001*_mm,
                           mass=PACKED.mass+4*package.added_mass(.001*_mm))

# G2. Same wrist, deck and wheel centers. Two extended posts and one cross tie.
DESIGNS["outboard155"]=replace(DESIGNS["packed155"],name="outboard155",shoulder=.235,
                                zmin=.170,mass=DESIGNS["packed155"].mass+.94)

AXES = ("lift", "shoulder", "elbow", "yaw", "pitch", "roll")
BOUNDS = np.array([[.05, 1.30], [-2.85, 2.85], [-2.94, 2.94],
                   [-3.11, 3.11], [-1.83, 1.83], [-3.11, 3.11]])
BLUE = ".09 .28 .43 1"
GREEN = ".02 .58 .54 1"
METAL = ".67 .75 .8 1"
DARK = ".13 .16 .2 1"
ORANGE = ".96 .49 .09 1"


def vec(values):
    return " ".join(f"{v:.10g}" for v in values)


def rot(yaw, pitch, roll=0):
    a, b, c = np.cos([yaw, pitch, roll])
    x, y, z = np.sin([yaw, pitch, roll])
    return np.array([[a*b, a*y*z-x*c, a*y*c+x*z],
                     [x*b, x*y*z+a*c, x*y*c-a*z], [-y, b*z, b*c]])


def inverse(design, side, target, base_x=0.0):
    """Outward elbow solution. Return signed domain margin in m, even if clipped."""
    x, y, z, yaw, pitch, roll = target
    dx, dy, dz = rot(yaw, pitch, roll)[:, 0] * design.offset
    x -= base_x + design.x0 + dx
    y -= side*design.shoulder + dy
    r = math.hypot(x, y)
    alpha = math.acos(min(1, r/(2*design.link)))
    q1 = math.atan2(y, x) + side*alpha
    q2 = -side*2*alpha
    q3 = math.remainder(yaw-q1-q2, math.tau)
    return [z-dz, q1, q2, q3, pitch, roll], min(2*design.link-r, r)


class Build:
    def __init__(self, design, dt=.001, contact=.005, sample=None):
        self.d, self.dt, self.contact = design, dt, contact
        self.sample = sample
        self.finger_friction = ".28"
        self.build_mass=None
        self.shield=None
        self.flexible=None
        self.centers = {}
        self.packed=design.name=="packed" or design.stem_extra>0.
        self.remote=False
        self.jaw_drive=self.jaw_clock=self.jaw_series=None
        self.wrist_plant=None
        self.wrist_clock=None
        self.narrowphase=None
        self.depth_check=False
        self.bridge=package.STEP if self.packed else 0.
        self.sweep=self.packed
        self.relief=False
        self.pairs=[]
        self.tendons=[]
        self.bodies, self.act, self.sensors = [], [], []
        self.equalities = []
        self.assets, self.flags = "", ""
        self.start = {}
        self.names = []
        self.arms = []
        self.low_return=False
        self.short_end=""

    def xml(self):
        tendons="<tendon>"+"".join(self.tendons)+"</tendon>\n  " if self.tendons else ""
        contacts="<contact>"+"".join(self.pairs)+"</contact>\n  " if self.pairs else ""
        return f"""<mujoco model="household">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{self.dt}" integrator="implicitfast" cone="elliptic"
    impratio="8" iterations="35" tolerance="1e-9" gravity="0 0 -9.81">{self.flags}</option>
  <default>
    <geom solref="{self.contact} 1" solimp=".94 .99 .001" friction=".65 .003 .0005"
          rgba="{METAL}" condim="3"/>
    <joint solreflimit=".004 1"/>
  </default>
  <visual>
    <global offwidth="1280" offheight="720" azimuth="100" elevation="-20"/>
    <quality shadowsize="2048" offsamples="2"/>
    <headlight ambient=".39 .4 .42" diffuse=".56 .56 .56" specular=".15 .15 .15"/>
    <map znear=".005" zfar="12" shadowscale="1.5"/>
  </visual>
  <asset>{self.assets}
    <texture type="skybox" builtin="gradient" rgb1=".18 .3 .42" rgb2=".75 .84 .89" width="256" height="1536"/>
    <texture type="2d" name="tile" builtin="checker" rgb1=".77 .8 .82"
      rgb2=".70 .74 .77" width="256" height="256"/>
    <material name="tile" texture="tile" texuniform="true" texrepeat="2 2" reflectance=".035"/>
  </asset>
  <worldbody>
    <light pos="1 -1 3" dir="-.25 .2 -1" directional="true" castshadow="true" diffuse=".55 .5 .43"/>
    <geom name="floor" type="plane" size="12 12 .1" material="tile" friction=".05 .001 .0001"/>
    {''.join(self.bodies)}
  </worldbody>
  {contacts}{tendons}<actuator>{''.join(self.act)}</actuator>
  <equality>{''.join(self.equalities)}</equality>
  <sensor>{''.join(self.sensors)}</sensor>
</mujoco>"""

    def configure_pad(self,c):
        from .short_end import selected
        self.short_end=selected(c)
        self.low_return=c.get("low_return",False)
        if self.low_return and self.d.name!="outboard155":
            raise ValueError("The lower ballast path requires the outboard columns")
        if "shield" in c:
            from .shield import validate as cover
            self.shield=cover(c)
        if "flexible" in c:
            from .shoe_joint import validate as support
            self.flexible=support(c)
        if "build_mass" in c:
            from .cad_load import validate
            # The fitted hand has its own revision. Column changes must not
            # invalidate the immutable geometry and moment certification.
            hand=c["design"]
            if hand=="outboard155":
                original=DESIGNS["packed155"]
                if (self.d!=DESIGNS[hand] or self.d.offset!=original.offset or
                        self.d.stem_extra!=original.stem_extra or self.d.palm_kg!=original.palm_kg):
                    raise ValueError("Fitted hand does not match the packed155 CAD")
                hand=original.name
            self.build_mass=validate(dict(c,design=hand))
        if "wrist_plant" in c:
            from .wrist_load import Plant
            if not self.packed:
                raise ValueError("Paired wrist belongs to the packaged arm")
            self.wrist_plant=Plant(**c["wrist_plant"])
        if "wrist_clock" in c:
            from .wrist_drive import Clock
            if (not self.wrist_plant or not self.wrist_plant.gears or
                    c["model"] not in ("stand","counter","cycle","sink","home") or
                    (c["model"]=="counter" and not c.get("both")) or
                    not c.get("wrist_audit") or c.get("wrist_view")):
                raise ValueError("Voltage trials require two geared and monitored wrists")
            self.wrist_clock=Clock(**c["wrist_clock"])
            self.wrist_clock.ticks(self.dt,self.d.rate)
            if self.wrist_clock.wire and c.get("jaw_drive")!="series":
                raise ValueError("Serial comparison requires shaft hands")
        if c.get("wrist_unit"):
            from . import instruments
            if not self.packed or not hasattr(instruments.gravity,"unit"):
                raise ValueError("A wrist unit belongs to the packaged arm, inside package.carried()")
            self.d=replace(self.d,unit=package.UNITS[c["wrist_unit"]])
        elif isinstance(c.get("wrist_case"),str):      # a number under this name is the case of an older wrist study, no unit
            if not self.packed:
                raise ValueError("A wrist unit belongs to the packaged arm")
            self.d=replace(self.d,unit=package.case_alone(c["wrist_case"]))
        shape=c.get("shoe","box")
        if "strip_span" in c and shape!="stepped":
            raise ValueError("A separate nose width requires the stepped profile")
        self.narrowphase=c.get("narrowphase")
        self.depth_check=c.get("depth_check",False)
        if self.narrowphase and c["model"]!="sink" and self.narrowphase not in ("tight","strict"):
            raise ValueError("Unsupported contact pipeline")
        self.finger_friction=c.get("slide_friction",".28")
        self.centers=c.get("center_guides",{})
        self.bridge=c.get("bridge",self.bridge)
        if self.packed and self.bridge not in (package.STEP,package.HIGH):
            raise ValueError("Packed arm requires the raised beam")
        self.remote=c.get("remote_yaw",False)
        self.jaw_drive=c.get("jaw_drive")
        self.jaw_clock=c.get("jaw_clock")
        if self.jaw_clock and self.jaw_drive!="voltage":
            raise ValueError("Independent clock requires voltage command")
        if self.jaw_drive=="series":
            from .series import Spec
            if not self.packed or (c.get("model")=="stand" and not c.get("linked")) or "probe_cap" in c:
                raise ValueError("Series drive needs packed hand with linked fingers and position command")
            self.jaw_series=Spec(**c["series"])
        if self.jaw_drive not in (None,"audit","voltage","series"):
            raise ValueError("Unrecognized jaw law")
        if self.remote and (not self.packed or self.bridge!=package.STEP):
            raise ValueError("Remote yaw requires the 120 mm beam")
        self.relief=c.get("palm_relief",False)
        self.sweep=bool(self.bridge or c.get("wrist_check"))
        for tag,g in self.centers.items():
            if tag not in ("a","b") or not (0.<g["stroke"]<=.004 and g["spring"]>0.
                    and g["drag"]>=0. and g["loss"]>=0.):
                raise ValueError("Invalid transverse guide or arm")
            if "helper" in g:
                k=g["helper"]
                gap=g["dead"]
                if not (0.<gap<g["stroke"] and 0.<k<=30000.):
                    raise ValueError("Invalid secondary spring")
                self.tendons.append(f'<fixed name="{tag}helper" stiffness="{k}" springlength="{-gap} {gap}">'
                                    f'<joint joint="{tag}center" coef="1"/></fixed>')
        if shape=="box":
            return
        from .pad_shape import mesh_asset,pair
        if shape=="stepped":
            from .pad_shape import stepped,STRIP,STEP,strip_width
            if "shoe_span" in c:
                raise ValueError("The step uses the registered shoulder and strip widths")
            cut=c.get("cutback",STEP)
            width=strip_width(c.get("strip_span",STRIP))
            self.assets+=mesh_asset("round",width,True,cut)
            self.pad=lambda *args:stepped(*args,ORANGE,cut,width)
            return
        if shape in ("round_pair","flat_pair"):
            rounded=shape=="round_pair"
            span=c.get("shoe_span",.104)
            self.assets+=mesh_asset("round" if rounded else "flat_mesh",span)
            self.pad=lambda *args:pair(*args,rounded,ORANGE,span)
            return
        self.assets+=mesh_asset(shape)
        self.pad=self.mesh_pad

    @staticmethod
    def mesh_pad(tag,key,sign,p):
        return (f'<geom type="mesh" mesh="general_pad" name="{tag}{key}pad" pos="{p} {sign*.008} 0" '
                f'mass=".065" rgba="{ORANGE}" condim="4" friction=".85 .004 .0001"/>')

    def position(self, name, axis, i, q):
        d = self.d
        self.names.append(name)
        self.start[name] = q
        peak=d.peak[i]
        geared=i>=3 and self.wrist_plant and self.wrist_plant.gears
        if geared:
            from .wrist_load import PEAK,EFFICIENCY
            peak=PEAK*EFFICIENCY*self.wrist_plant.ratio[i-3]/.6
        self.act.append(f'<position name="{name}" joint="{name}" kp="{d.stiffness[i]}" '
                        f'kv="{d.kd[i]}" forcerange="{-peak} {peak}"/>')
        inertia = (1.2, .08, .045, .009, .009, .006)[i]
        dry,loss=d.friction[i],""
        if self.wrist_plant and i>=3:
            inertia,dry,viscous=self.wrist_plant.passive(i-3,dry)
            if viscous:
                loss=f' damping="{viscous}"'
        kind = "slide" if i == 0 else "hinge"
        bounds = BOUNDS[i].copy()
        if i == 0:
            bounds[0] = d.zmin
        if geared:
            bounds=self.wrist_plant.bounds(i-3,bounds)
            if not bounds[0]<=q<=bounds[1]:
                raise ValueError(f"Reset {name} is outside geared travel")
        return (f'<joint name="{name}" type="{kind}" axis="{axis}" range="{vec(bounds)}" '
                f'armature="{inertia}" frictionloss="{dry}"{loss}/>')

    def arm(self, side, target, gap, pad=None):
        d = self.d
        tag = "a" if side == 1 else "b"
        self.arms.append((side, tag))
        q, margin = inverse(d, side, target)
        if margin < 0 or (q < BOUNDS[:, 0]).any() or (q > BOUNDS[:, 1]).any():
            raise ValueError(f"Invalid reset pose {q}, workspace {margin}")
        js = [self.position(tag+name, axis, i, q[i]) for i, (name, axis) in
              enumerate(zip(AXES, ["0 0 1"]*4 + ["0 1 0", "1 0 0"]))]
        L, p = d.link, d.offset
        paint = GREEN if side == 1 else BLUE
        guide=self.centers.get(tag)
        from .bridge import palm,fore
        if self.packed:
            carrier=.115 if self.jaw_series else .120
            shaft,head,core=package.structure(tag,L,js,guide,paint,METAL,self.bridge,self.remote,carrier,
                                              self.wrist_plant.gears if self.wrist_plant else None)
        else:
            head=f"""<body name="{tag}wrist" pos="{L} 0 0">
            {js[3]}{js[4]}{js[5]}
            <site name="{tag}cut" size=".003"/>"""
            shaft=fore(tag,L,d.fore_kg,self.bridge,METAL)
            core=palm(tag,d.palm_kg,self.bridge,guide,self.sweep,paint,METAL,self.relief)
            if self.bridge:
                for piece in ("fore","riser","drop"):
                    self.pairs.append(f'<pair geom1="{tag}{piece}" geom2="{tag}palm" '
                                      f'solref="{self.contact} 1" solimp=".94 .99 .001"/>')
        if guide:
            # The rail is part of the palm mass. Both opposed jaw slides ride on it.
            rail=package.slide(tag,METAL,carrier) if self.packed else (f'<geom type="box" name="{tag}guide" '
                  f'size=".006 .075 .026" pos=".057 0 0" mass=".120" rgba="{METAL}"/>')
            core+=f"""
            <body name="{tag}sled">
              <joint name="{tag}center" type="slide" axis="0 1 0"
                     range="{-guide['stroke']} {guide['stroke']}" stiffness="{guide['spring']}"
                     damping="{guide['drag']}" frictionloss="{guide['loss']}" solreflimit=".003 1"/>
              {rail}"""
        if self.jaw_series:
            from .series import hub
            core+=hub(self,tag,gap)
        arm = f"""
    <body name="{tag}carriage" pos="{d.x0} {side*d.shoulder} 0">
      {js[0]}
      <geom name="{tag}block" type="box" size=".03 .04 .062" pos="-.042 0 0" mass="{d.lift_kg}" rgba="{DARK}"/>
      <body name="{tag}upper">
        {js[1]}
        <geom type="capsule" name="{tag}upper" fromto="0 0 0 {L} 0 0" size=".026" mass="{d.upper_kg}" rgba="{paint}"/>
        <body name="{tag}fore" pos="{L} 0 0">
          {js[2]}
          {shaft}
          {head}
            {core}
            <site name="{tag}tcp" pos="{p} 0 0" size=".002"/>
"""
        for key, sign in zip("lr", [1, -1]):
            name = tag+key
            self.start[name] = gap/2
            if self.jaw_drive=="voltage":
                from .rack import actuator
                self.act.append(actuator(name,d.squeeze))
            else:
                signal='gear="0" ' if self.jaw_series else ''
                self.act.append(f'<motor name="{name}" joint="{name}" {signal}ctrllimited="true" '
                                f'ctrlrange="{-d.squeeze} {d.squeeze}"/>')
            if tag in self.short_end:
                from .short_end import solids
                shape=solids(tag,key,sign,p,ORANGE)
            else:
                shape = (pad or self.pad)(tag, key, sign, p)
            if self.jaw_series:
                shape=self.jaw_series.mounted(name,sign,shape)
            x0,half=(str(package.STEM),".012") if self.packed else (".079",".021")
            stem_mass=".044"
            if d.stem_extra:
                x0=str(package.STEM+.5*d.stem_extra)
                half=str(.012+.5*d.stem_extra)
                stem_mass=str(.044+package.added_mass(d.stem_extra))
            arm += f"""
            <body name="{name}finger">
              <joint name="{name}" type="slide" axis="0 {sign} 0" range="0 .06"
                damping="18" frictionloss="{self.finger_friction}" armature="{'0' if self.jaw_series else '.04'}"/>
              <geom type="box" pos="{x0} {sign*.011} 0" size="{half} .006 .019"
                rgba="{DARK}" mass="{stem_mass}" name="{name}stem"/>
              {shape}
            </body>"""
        self.sensors.extend([f'<{typ} name="{tag}{typ}" site="{tag}cut"/>' for typ in ("force", "torque")])
        if guide:
            arm += "</body>"
        if self.packed:
            arm+="</body></body>"
        arm += "</body></body></body></body>"
        if d.counter_kg:
            # Move the return attachment down only on the extended posts.
            length,travel=(1.44,".13 1.28") if self.low_return else (1.63,".32 1.41")
            self.start[tag+"weight"] = length-q[0]
            arm += f"""
        <body name="{tag}cw" pos="-.127 {side*d.shoulder} 0">
          <joint name="{tag}weight" type="slide" axis="0 0 1" range="{travel}" damping="2"/>
          <geom name="{tag}ballast" type="box" size=".018 .018 .09" mass="{d.counter_kg}" rgba="{DARK}"/>
        </body>"""
            self.equalities.append(f'<joint joint1="{tag}weight" joint2="{tag}lift" '
                                   f'polycoef="{length} -1 0 0 0" solref=".004 1" solimp=".95 .99 .001"/>')
        return arm

    @staticmethod
    def pad(tag, key, sign, p):
        return (f'<geom type="box" name="{tag}{key}pad" pos="{p} {sign*.008} 0" '
                f'size=".029 .008 .052" mass=".065" rgba="{ORANGE}" '
                f'condim="4" friction=".85 .004 .0001"/>')

    def base(self, targets, gap, pad=None, tire=.68):
        d = self.d
        # Split mass among wheels, frame and vertical rails. Inactive arm stowed as ballast.
        weight = d.mass - (d.lift_kg+d.counter_kg+d.upper_kg+d.fore_kg+d.palm_kg+2*(.044+.065))*len(targets) - 2*1.1 - 2.8
        weight-=2*package.added_mass(d.stem_extra)*len(targets)
        wheels, rails = "", ""
        outboard=d.name=="outboard155"
        if outboard:
            weight-=.94
        for sign, name in zip((1, -1), ("left", "right")):
            wheels += f"""
        <body name="{name}" pos=".16 {sign*d.track/2} {d.wheel_radius}">
          <joint name="{name}" axis="0 1 0" damping=".03" armature=".025"/>
          <geom type="sphere" size="{d.wheel_radius}" name="{name}tire" mass="1.1"
            priority="2" friction="{tire} .002 .0001" rgba="{DARK}"/>
          <geom type="cylinder" size=".069 .027" contype="0" conaffinity="0" mass="0"
            pos="0 {sign*.044} 0" euler="1.5707963 0 0" rgba="{METAL}"/>
        </body>"""
            self.act.append(f'<velocity name="{name}" joint="{name}" kv="3.8" '
                            f'forcerange="{-d.wheel_peak} {d.wheel_peak}"/>')
            if outboard:
                rails+=f'<geom type="box" name="{name}mast" pos="{d.x0-.105} {sign*d.shoulder} .7325" size=".027 .026 .6325" mass="1.53" rgba="{BLUE}"/>'
                continue
            rails += f"""
        <geom type="box" name="{name}mast" pos="{d.x0-.105} {sign*d.shoulder} .785"
          size=".027 .026 .58" mass="1.4" rgba="{BLUE}"/>"""
        if outboard:
            rails+=f'<geom name="cross_tie" type="box" size=".020 .263 .010" pos="-.065 0 .205" mass=".68" rgba="{METAL}"/>'
        arms = "".join(self.arm(side, target, gap, pad) for side, target in targets)
        self.bodies.append(f"""
      <body name="base">
        <freejoint name="chassis"/>
        <geom name="box" type="box" size=".246 .18 .07" pos="-.015 0 .153"
          mass="{weight-.6}" rgba="{BLUE}"/>
        <geom name="caster" type="sphere" size=".052" pos="-.21 0 .052" mass=".6"
          priority="2" friction=".012 .0001 .0001" rgba="{DARK}"/>
        {wheels}{rails}{arms}
      </body>""")

    def create(self,xml=None):
        xml = self.xml() if xml is None else xml
        if self.narrowphase:
            from .witness import options
            xml=options(xml,self.narrowphase)
        if self.sample is not None:
            from .instruments import tolerances
            xml = tolerances(xml,self.sample,self)
        if self.wrist_clock:
            from .wrist_drive import install
            xml=install(xml,self)
        if self.build_mass:
            from .cad_load import install as fit_mass
            xml=fit_mass(xml,self.build_mass)
            if self.short_end:
                from .short_end import inertias
                xml=inertias(xml,self.short_end)
            if self.shield:
                from .shield import install as fit_shield
                xml=fit_shield(xml,self.build_mass,self.shield)
                if self.flexible:
                    from .shoe_joint import install as flex
                    xml=flex(xml,self.flexible)
        if self.d.unit is not None:
            xml=package.fit_unit(xml,self.d.unit,self.sample)
        m = mj.MjModel.from_xml_string(xml)
        v = mj.MjData(m)
        for name, q in self.start.items():
            v.joint(name).qpos[0] = q
            if name in self.names and not (self.wrist_clock and name in self.wrist_tuning):
                v.actuator(name).ctrl[0] = q
        mj.mj_forward(m, v)
        return m, v, xml


class Servo:
    """Position loop with a sampled target, play, hard effort limits and feedforward.

    The drive's internal kv is implicit in MuJoCo. Limit the setpoint slew.
    Model output backlash via the standard rate-independent play operator.
    """
    def __init__(self, build, m, v):
        self.d = build.d
        self.sides = [s for s, _ in build.arms]
        self.n = len(self.sides)
        self.ids = np.array([m.actuator(n).id for n in build.names])
        self.jids = np.array([m.joint(n).id for n in build.names])
        self.q = m.jnt_qposadr[self.jids]
        self.dof = m.jnt_dofadr[self.jids]
        self.fingers = np.array([m.actuator(t+k).id for _, t in build.arms for k in "lr"])
        self.gap_q = m.jnt_qposadr[m.actuator_trnid[self.fingers, 0]]
        self.cmd = v.qpos[self.q].copy()
        self.wrist_clock=build.wrist_clock
        if self.wrist_clock:
            self.wrist_index=np.arange(len(self.ids)).reshape(-1,6)[:,3:].ravel()
            self.wrist_ids=self.ids[self.wrist_index]
            self.wrist_tuning=build.wrist_tuning
            self.wrist_target=self.cmd[self.wrist_index].copy()
            self.wrist_ratio=np.tile(build.wrist_plant.ratio,self.n)
        self.raw = self.cmd.copy()
        self.next = 0
        self.wheel = np.array([m.actuator(n).id for n in ("left", "right")])
        self.wvel = m.jnt_dofadr[m.actuator_trnid[self.wheel, 0]]
        self.kp, self.kd, self.max_speed, self.limit, self.play = [
            np.tile(x, self.n) for x in (self.d.stiffness, self.d.kd,
                          self.d.velocity, self.d.peak, [.0005]+[self.d.play]*5)]
        # Compare to each installed actuator after manufacturing variation.
        # Keep the original nominal count available for matched historical audits.
        self.nominal_limit=self.limit
        pairs=m.actuator_forcerange[self.ids]
        if (not np.all(m.actuator_forcelimited[self.ids]) or np.any(pairs[:,1]<=0.)
                or not np.allclose(-pairs[:,0],pairs[:,1],atol=1.e-12,rtol=0.)):
            raise ValueError("Expected bounded symmetric joint efforts")
        self.limit=pairs[:,1].copy()
        self.nominal_saturated=0
        self.qmin, self.qmax = np.tile(BOUNDS, (self.n, 1)).T
        self.qmin[::6] = self.d.zmin
        if build.wrist_plant and build.wrist_plant.gears:
            self.qmin,self.qmax=m.jnt_range[self.jids].T.copy()
        self.reach = 1
        self.viol = 0
        self.slew = 0
        self.last = self.cmd.copy()
        self.rms = np.zeros(len(self.ids))
        self.peak = np.zeros_like(self.rms)
        self.speed = np.zeros_like(self.rms)
        self.samples = 0
        self.saturated = 0
        self.actual_limit = 0
        self.m = m
        self.v = v

    def drive(self, targets, base_x=0., base_vel=0., close=None, errors=None, feed=None,
              wheel_obs=None, gravity=None):
        v, d = self.v, self.d
        self.next += 1/d.rate
        goals = []
        for pose, side in zip(targets, self.sides, strict=True):
            q, reserve = inverse(d, side, pose, base_x)
            goals.extend(q)
            self.reach = min(self.reach, reserve)
        goals = np.array(goals)
        self.viol = max(self.viol, float(np.max(np.maximum(self.qmin-goals, goals-self.qmax))))
        step = self.max_speed / d.rate
        self.slew = max(self.slew, float(np.max(abs(goals-self.last)/step)))
        self.last = goals
        old = self.raw
        self.raw = np.clip(np.clip(goals, self.qmin, self.qmax), old-step, old+step)
        self.cmd = np.clip(self.cmd, self.raw-self.play/2, self.raw+self.play/2)
        if gravity is None:
            bias = v.qfrc_bias[self.dof].copy()
            bias[::6] -= d.counter_kg*9.81
        else:
            bias = gravity.copy()
        if feed is not None:
            bias += feed
        # Internal drive implements Kp(position) - Kv(velocity), equivalent bias in target.
        proposal = self.cmd + (bias + self.kd*((self.raw-old)*d.rate))/self.kp
        if errors is not None:
            proposal -= errors
        if self.wrist_clock:
            self.wrist_target=proposal[self.wrist_index]
            proposal[self.wrist_index]=v.ctrl[self.wrist_ids]
        v.ctrl[self.ids]=proposal
        if hasattr(close,"feedback"):
            close=close.feedback(self.gap())
        v.ctrl[self.fingers] = -d.squeeze if close is None else close
        x, yaw = (v.qpos[0], 2*math.atan2(v.qpos[6], v.qpos[3])) if wheel_obs is None else wheel_obs
        speed = base_vel + 6.0*(base_x-x)
        turn = -9.0*yaw*d.track/2
        v.ctrl[self.wheel] = np.clip([(speed-turn)/d.wheel_radius,
                                     (speed+turn)/d.wheel_radius], -7, 7)

    def gap(self):
        return self.v.qpos[self.gap_q]

    def sense(self):
        t = np.abs(self.v.actuator_force[self.ids])
        self.peak = np.maximum(self.peak, t)
        self.speed = np.maximum(self.speed, abs(self.v.qvel[self.dof]))
        self.rms += t*t
        self.nominal_saturated += int(np.any(t >= self.nominal_limit*.999))
        self.saturated += int(np.any(t >= self.limit*.999))
        q = self.v.qpos[self.q]
        self.actual_limit = max(self.actual_limit, float(np.max(np.maximum(self.qmin-q, q-self.qmax))))
        self.samples += 1

    def metrics(self):
        rms = np.sqrt(self.rms / max(self.samples, 1))
        ratio = (rms.reshape(-1, 6) / self.d.continuous).max(axis=0)
        return dict(reach_min_mm=self.reach*1000, limit_excess=self.viol,
                    hard_stop_excess=self.actual_limit, reference_speed_ratio=self.slew,
                    effort_peak=self.peak.reshape(-1, 6).max(axis=0).tolist(),
                    speed_peak=self.speed.reshape(-1, 6).max(axis=0).tolist(),
                    duty_axes=ratio.tolist(), duty_ratio=float(ratio.max()),
                    saturated_fraction=self.saturated/max(1, self.samples))


def chassis_metrics(v, servo):
    """Static gravity reserve from the projected whole-system robot subtree COM.

    Return the signed distance to the nearest side of the support polygon of
    this design, and the longitudinal tire velocity mismatch in the moving
    chassis frame at the two drive hubs.
    """
    d = servo.d
    base = v.body("base")
    rotation = base.xmat.reshape(3, 3)
    xy = base.subtree_com - base.xpos
    xy[2] = 0.
    x, y = (xy @ rotation)[:2]
    half = d.track/2
    length, taper = d.wheel_x-d.caster_x, half-d.caster_half
    margin = min(d.wheel_x-x, ((x-d.caster_x)*taper+d.caster_half*length-abs(y)*length)/math.hypot(length, taper))
    if d.caster_half:
        margin = min(margin, x-d.caster_x)
    speed = rotation[:, 0] @ v.qvel[:3]
    yaw_speed = v.qvel[5] * half
    left, right = servo.d.wheel_radius*v.qvel[servo.wvel]
    return margin, max(abs(left - speed + yaw_speed), abs(right - speed - yaw_speed))
