"""Sampled shaft, staged rack coupling and equalized slides for the Warp cloth rig.

Only the aperture and the transverse float are modeled here. The guide still
supplies a finite Cartesian wrist response. Positive shaft motion opens the hand.
"""
# The friction in dry() is model M6 of BAM (https://github.com/Rhoban/bam at a3d02daa3d97c0af5736bc9f47b3209537db7141, Apache 2.0, see NOTICE). Changed by Gaelium: numbers rounded, formula written again for Warp.
import numpy as np
import warp as wp

from . import shaft_drag
from .rack import EFFICIENCY, RATED, STALL, TARGET, TRAVEL, NO_LOAD
from .series import LIMIT, CTRL, ENC, R, MOTORS, SPRINGS, Spec
from .pin_law import CENTER,DAMPING,PITCH,Pin


D=wp.float64
ZERO=wp.constant(D(0.))
ONE=wp.constant(D(1.))
TWO=wp.constant(D(2.))
RADIUS=wp.constant(D(R))
EFF=wp.constant(D(EFFICIENCY))
MAX_CTRL=wp.constant(D(CTRL))
CEILING=wp.constant(D(LIMIT))
END=wp.constant(D(STALL))
FREE=wp.constant(D(NO_LOAD))
COUNT=wp.constant(D(ENC))
SAMPLE=wp.constant(D(.005))


def pin_constants(p):
    # stiffness * orbit^2 / (2 * rack radius), then sin of each engagement angle
    a,b=p.parts
    return wp.vec4d(a.stiffness*a.radius**2/(2.*PITCH),b.stiffness*b.radius**2/(2.*PITCH),
                    np.sin(a.angle),np.sin(b.angle))


NOMINAL=wp.constant(pin_constants(CENTER))


@wp.func
def circular(parameters:wp.vec4d,theta:D,sliding:D):
    y=wp.sin(theta)
    base=parameters[0]*wp.max(ZERO,y-parameters[2])+parameters[1]*wp.max(ZERO,y-parameters[3])
    return base*(wp.cos(theta)+sliding*y)


@wp.func
def target_arc(force:D):
    # Match the fixed no-friction inverse, independent of the installed pins.
    lower=D(0.)
    upper=D(.003)
    for j in range(48):
        middle=(lower+upper)*D(.5)
        if circular(NOMINAL,middle/RADIUS,ZERO)<force:
            lower=middle
        else:
            upper=middle
    return wp.where(force==ZERO,ZERO,(lower+upper)*D(.5))


@wp.func
def pin_force(constants:wp.vec4d,mu:D,stretch:D,rate:D):
    friction=wp.where(rate==ZERO,ZERO,wp.copysign(mu,stretch*rate))
    force=circular(constants,wp.abs(stretch)/RADIUS,friction)
    return -wp.copysign(force,stretch)-D(DAMPING)*rate


@wp.struct
class Drive:
    enabled:int
    every:int
    read:wp.array(dtype=int)
    apply:int
    bus:wp.array2d(dtype=D)
    plant:wp.vec3d
    nonlinear:int
    stiffness:wp.vec3d
    fitted:int
    pins:wp.vec4d
    resistance:D
    use_nominal:int
    soft_slide:int
    soft_rotor:int
    passive:int
    curve:wp.array(dtype=wp.vec2)
    play:D
    drag:D
    gain:D
    scale:D
    force:D
    slew:wp.vec3d
    state:wp.array2d(dtype=D)
    measure:wp.array2d(dtype=D)


@wp.func
def dry(d:Drive,motor:D,load:D,w:D):
    # Same two identified load laws as pendulum.Motor.dry.
    result=d.plant[1]
    if d.nonlinear==1:
        speed=wp.abs(w)/D(.115928079)
        weight=D(0.)
        if speed<=D(1.7):
            weight=wp.exp(-wp.pow(speed,D(9.98545980)))
        extra=D(0.)
        if motor*load<ZERO:
            if wp.abs(motor)>wp.abs(load):
                extra=D(.0006893798)*load*load
            elif wp.abs(motor)<wp.abs(load):
                extra=D(.0017805203)*motor*motor
        result+=wp.abs(D(.1547038432)*load-D(2.2651e-8)*motor)+weight*(
                D(3.60736e-8)+wp.abs(D(.257123022)*load-D(.1445127085)*motor)+extra)
    return result


@wp.func
def shaft(d:Drive,i:int,step:int,dt:D,q:D,v:D,request:D):
    """Hold motor effort between samples. Apply friction against the predicted velocity."""
    theta=d.state[i,0]
    w=d.state[i,1]
    lo=d.stiffness[0]
    hi=d.stiffness[1]
    depth=d.stiffness[2]
    if step%(5*d.every)==0:
        # The two equalized racks share a position in this reduced model.
        measured=wp.rint(q*d.scale)/d.scale
        u=wp.clamp(request,-d.force,d.force)
        target=measured+TWO*u*RADIUS*RADIUS/(EFF*d.gain)
        if u!=ZERO:
            delta=d.play+wp.min(wp.abs(u)/lo,depth)+wp.max(ZERO,wp.abs(u)-lo*depth)/hi
            if d.use_nominal==1:
                delta=target_arc(wp.abs(u))
            target+=wp.copysign(delta,u)
        slew=wp.where(u>ZERO,d.slew[1],d.slew[0])
        if wp.abs(u)<D(1.2):
            slew=d.slew[2]
        demand=d.state[i,2]
        d.state[i,3]=wp.rint(demand/(RADIUS*COUNT))
        d.state[i,2]=demand+wp.clamp(target-demand,-SAMPLE*slew,SAMPLE*slew)
    phase=step%d.every
    if phase==d.read[i]:
        error=d.state[i,3]-wp.rint(theta/COUNT)
        cmd=END/D(1000.)*wp.rint(d.gain*error*COUNT*D(1000.)/END)
        d.bus[i,0]=wp.clamp(cmd,-MAX_CTRL,MAX_CTRL)
        d.bus[i,1]+=ONE
    if phase==d.apply:
        d.state[i,4]=d.bus[i,0]
        d.bus[i,2]+=ONE
        d.bus[i,3]=wp.max(d.bus[i,3],wp.abs(d.state[i,4])/END)
    stretch=q-RADIUS*theta
    deflection=wp.max(ZERO,wp.abs(stretch)-d.play)
    elastic=lo*deflection+(hi-lo)*wp.max(ZERO,deflection-depth)
    push=-wp.copysign(elastic,stretch)-d.drag*(v-RADIUS*w)
    if d.fitted==1:
        push=pin_force(d.pins,d.resistance,stretch,v-RADIUS*w)
        if wp.abs(stretch)>RADIUS*D(.5):
            d.measure[i,11]=ONE
    load=-TWO*RADIUS*push
    motor=wp.clamp(d.state[i,4]-w*END/FREE,-CEILING,CEILING)
    loss=dry(d,motor,load,w)+wp.abs(load)*(ONE/EFF-ONE)
    momentum=d.plant[0]*w+dt*(motor+load)
    speed=wp.copysign(wp.max(ZERO,wp.abs(momentum)-dt*loss),momentum)/(d.plant[0]+d.plant[2]*dt)
    if d.soft_rotor==1:
        decay=TWO/(D(.95)*D(.002))
        drag=D(.90)*(motor+load+(decay*d.plant[0]-d.plant[2])*w)
        speed=(momentum-dt*wp.clamp(drag,-loss,loss))/(d.plant[0]+d.plant[2]*dt)
    d.state[i,0]=theta+dt*speed
    d.state[i,1]=speed
    d.measure[i,0]=wp.max(d.measure[i,0],wp.abs(speed)*RADIUS)
    d.measure[i,1]=wp.max(d.measure[i,1],wp.abs(stretch))
    d.measure[i,2]=wp.max(d.measure[i,2],wp.abs(push))
    d.measure[i,3]=wp.max(d.measure[i,3],wp.abs(motor))
    d.measure[i,4]+=dt*motor*motor
    d.measure[i,5]+=dt*wp.max(ZERO,motor*w)
    if motor*w>ZERO:
        d.measure[i,6]=wp.max(d.measure[i,6],wp.abs(motor)/END+wp.abs(w)/FREE)
    if wp.abs(motor)>=CEILING or wp.abs(d.state[i,4])>=MAX_CTRL:
        d.measure[i,7]+=dt
    d.measure[i,8]=wp.max(d.measure[i,8],wp.max(q,RADIUS*d.state[i,0]))
    d.measure[i,9]=wp.max(d.measure[i,9],wp.abs(q-d.state[i,2]))
    d.measure[i,10]+=dt
    if theta<D(-.35) or theta>D(5.4) or not wp.isfinite(speed):
        d.measure[i,11]=ONE
    return push


@wp.func
def axis(d:Drive,pair:int,j:int,dt:float,gap:float,rate:float,
         error:wp.vec3,diff:wp.vec3,effort:float,rig:wp.vec4,limit:float):
    # The common component does not enter the motor request or spring.
    request=wp.clamp(rig[1]*error[0]+rig[2]*diff[0]-effort,-limit,limit)
    return float(shaft(d,pair,j,D(dt),D(gap)/TWO,D(rate)/TWO,D(request)))


@wp.func
def float_force(d:Drive,pair:int,offset:float):
    d.measure[pair,12]=wp.max(d.measure[pair,12],wp.abs(D(offset)))
    # 680 N/m centering spring, helper after 2 mm, compliant 3 mm limit.
    f=680.*wp.abs(offset)+24000.*wp.max(0.,wp.abs(offset)-.002)+100000.*wp.max(0.,wp.abs(offset)-.003)
    return wp.copysign(f,offset)


@wp.func
def brake(v:float,step:float,damping:float,loss:float):
    return wp.copysign(wp.max(0.,wp.abs(v)-step*loss),v)/(1.+step*damping)


@wp.func
def damped(y:float,step:float,curve:wp.array(dtype=wp.vec2)):
    # For each segment invert s + step*F(s) exactly, holding F above the final knot.
    target=wp.abs(y)
    force=curve[6][1]
    speed=wp.max(0.,target-step*force)
    for i in range(6):
        lo=curve[i]
        hi=curve[i+1]
        a=lo[0]+step*lo[1]
        b=hi[0]+step*hi[1]
        if target>=a and target<=b:
            f=(target-a)/(b-a)
            speed=lo[0]+f*(hi[0]-lo[0])
            force=lo[1]+f*(hi[1]-lo[1])
    return wp.copysign(speed,y),force


@wp.func
def paired(d:Drive,pair:int,dt:float,mass:float,palm_v:float,
           rate:float,avg:wp.vec3,net:wp.vec3,opposed:float):
    # Equal rack travel with finite rail drag. 120 g floating carrier.
    step=dt/(2.*mass+.120)
    common=avg+step*net
    common[0]=palm_v+brake(common[0]-palm_v,step,8.,.08)
    opening=brake(.5*rate+(dt/mass)*opposed,dt/mass,18.,.28)
    if d.soft_slide==1:
        decay=2./(.95*.020)
        v=.5*rate
        drag=.90*(opposed+(mass*decay-18.)*v)
        opening=(v+(dt/mass)*(opposed-wp.clamp(drag,-.28,.28)))/(1.+18.*dt/mass)
    if d.passive!=0:
        opening,resist=damped(opening,dt/(mass+18.*dt),d.curve)
        watts=TWO*D(wp.abs(opening))*D(resist)
        d.measure[pair,14]=wp.max(d.measure[pair,14],D(resist))
        d.measure[pair,15]=wp.max(d.measure[pair,15],watts)
        d.measure[pair,16]+=watts*D(dt)
        d.measure[pair,17]+=D(wp.abs(opening))*D(dt)/(D(6.283185307179586)*RADIUS)
    d.measure[pair,13]=wp.max(d.measure[pair,13],D(wp.abs(opening)))
    return common,opening


LABELS=("speed_mm_s","deflection_mm","peak_N","peak_Nm","rms_Nm","work_J","curve",
        "limited_ms","max_mm","command_error_mm","seconds","outside","float_mm","slider_mm_s")
LIMITS={"jaw_speed":("speed_mm_s",1000*TARGET),"slider_speed":("slider_mm_s",1000*TARGET),
        "jaw_duty":("rms_Nm",RATED),"jaw_power":("curve",1.),"jaw_stroke":("max_mm",1000*TRAVEL),
        "spring_stop":("deflection_mm",3.),"spring_force":("peak_N",36.),
        "rotor_stop":("outside",0.),"float_stop":("float_mm",3.)}


def moving_mass(c):
    # The standalone bench without a robot uses the original 24 mm stem.
    from .machine import DESIGNS
    from .package import slide_mass
    return slide_mass(DESIGNS[c.get("design","packed")])


FRICTION={"hard":(0,0),"slide":(1,0),"rotor":(0,1),"both":(1,1)}


class Rack:
    def __init__(self,c,initial,support,yaw):
        self.data=d=Drive()
        count=len(yaw)//2
        active="series" in c
        d.enabled=int(active)
        loss=c.get("friction_model","hard")
        if loss not in FRICTION or (not active and loss!="hard"):
            raise ValueError("Unknown dry friction experiment or no series drive")
        d.soft_slide,d.soft_rotor=FRICTION[loss]
        self.initial=np.zeros((count,5))
        self.mass=c.get("mass",.109)
        self.wire=c.get("jaw_wire")
        reads=np.zeros(count,dtype=np.int32)
        if self.wire:
            from .bus_time import plan,ticks
            if not active or count not in (1,2):
                raise ValueError("Jaw serial timing requires one or two staged drives")
            tags=c.get("jaw_tags","ab"[:count])
            if tags not in (("a","b") if count==1 else ("ab",)):
                raise ValueError("Assign a valid read slot for each jaw")
            dt=c["dt"]
            p=plan(self.wire,dt)
            self.phases=[p.jaw(k) for k in tags]
            reads[:]=[ticks(r,dt) for r,w in self.phases]
            d.apply=ticks(p.jaw_lag,dt)
        d.read=wp.array(reads,dtype=int)
        d.bus=wp.zeros((count,4),dtype=D)
        if active:
            self.mass=moving_mass(c)
            if c.get("reflected_kg",0.) or not np.isclose(c.get("mass",self.mass),self.mass,rtol=0.,atol=1.e-12):
                raise ValueError("Series transmission requires the mass of the configured slides")
            dt=c["dt"]
            d.every=round(.001/dt)
            if not d.every or abs(d.every*dt-.001)>1.e-10:
                raise ValueError("Integration clock must divide the servo period")
            spec=Spec(**c["series"])
            d.fitted=int(bool(spec.cartridge))
            d.use_nominal=int(spec.pin_inverse)
            if spec.cartridge:
                if R!=PITCH:
                    raise ValueError("Wrong pitch for pin transmission")
                pin=Pin(spec.cartridge)
                d.pins=pin_constants(pin)
                d.resistance=pin.mu
            if spec.face:
                raise ValueError("Moving face not modeled on this carriage")
            law=SPRINGS[spec.spring]
            plant=MOTORS[spec.plant]
            d.plant=wp.vec3d(plant.inertia+2.5e-7,plant.friction,plant.viscous)
            d.nonlinear=int(plant.nonlinear)
            d.stiffness=wp.vec3d(law.k,law.high,law.dead)
            d.play=law.play
            d.drag=law.drag
            d.gain=spec.kp
            d.scale=1.e6/spec.scale_um
            d.force=spec.force
            d.slew=wp.vec3d(spec.speed,spec.opening or spec.speed,spec.touch)
            axes=np.stack((np.cos(yaw[::2]),np.sin(yaw[::2]),np.zeros(count)),axis=1)
            separation=initial[1::2]-initial[::2]
            distance=(axes*separation).sum(axis=1)
            q=.5*(distance-support[1::2,0]-support[::2,0])
            if np.any(q<=0.) or np.any(q>TRAVEL) or not np.allclose(distance[:,None]*axes,separation,atol=1.e-8):
                raise ValueError("Shaft hands require coplanar, aligned jaws within travel")
            self.initial[:,0]=q/R
            self.initial[:,2]=q
            self.initial[:,3]=np.rint(q/(R*ENC))
        d.state=wp.array(self.initial,dtype=D)
        curve=shaft_drag.table(c)
        d.passive=int(len(curve)>1)
        d.curve=wp.array(curve.astype(np.float32),dtype=wp.vec2)
        d.measure=wp.zeros((count,len(LABELS)+d.passive*len(shaft_drag.NAMES)),dtype=D)

    def reset(self):
        self.data.state.assign(self.initial)
        self.data.measure.zero_()
        self.data.bus.zero_()

    def score(self,m,events):
        if not self.data.enabled:
            return
        values=self.data.measure.numpy().copy()
        values[:,4]=np.sqrt(values[:,4]/np.maximum(1.e-12,values[:,10]))
        values[:,[0,1,7,8,9,12,13]]*=1000.
        readings=[dict(zip(LABELS,r[:len(LABELS)],strict=True)) for r in values]
        if self.data.passive:
            dampers=[shaft_drag.reading(r[len(LABELS):],a["slider_mm_s"])
                     for r,a in zip(values,readings,strict=True)]
            m.update(output_drag=dampers)
            if any(a["peak_rpm"]>50. for a in dampers):
                events.append("damper_speed")
        if self.wire:
            for out,stats,phase in zip(readings,self.data.bus.numpy(),self.phases,strict=True):
                out["bus"]=dict(read_us=phase[0],apply_us=phase[1],reads=int(stats[1]),
                                writes=int(stats[2]),peak_norm=stats[3])
        m.update(jaw_drive=readings)
        if self.mass!=.109:
            m.update(slide_mass_g=1000.*self.mass)
        for event,(key,threshold) in LIMITS.items():
            if event not in events and any(x[key]>threshold for x in readings):
                events.append(event)
        if self.data.fitted and any(x["deflection_mm"]>2.65 for x in readings) and "hard_stop" not in events:
            events.append("hard_stop")
