"""G1. Ordinary room and item draws. Units in m, kg, radians and N."""
import numpy as np

DISHES=("cup","mug","bowl","plate")
FURNITURE=("drawer","cupboard")
SOFT=("sock","towel","pile")
RIGID=(*DISHES,"spoon","block","scrubber",*FURNITURE,"shelf","handoff","bin","sink","rack")
FULL=(*RIGID,"palmbrush")
ALL=(*RIGID,*SOFT,"palmbrush")
# Box dimensions are full extents. Round items use the outside diameter.
DIMS={"cup":(.069,.069,.113,.145),"mug":(.077,.077,.095,.265),
      "bowl":(.174,.174,.066,.32),"plate":(.210,.210,.025,.38),
      "spoon":(.175,.021,.005,.040),"block":(.043,.034,.052,.070),
      "scrubber":(.085,.053,.042,.048),"drawer":(.026,.128,.026,1.8),
      "cupboard":(.025,.025,.130,2.4),"shelf":(.063,.063,.148,.22),
      "handoff":(.062,.052,.268,.235),"bin":(.166,.326,.092,.415),
      "sink":(.068,.068,.100,.13),"rack":(.064,.064,.109,.165),
      "sock":(.205,.083,.004,.026),"towel":(.240,.320,.003,.026),
      "pile":(.274,.342,.035,.086),"palmbrush":(.0635,.0635,.1016,.118)}


def machine():
    """Same 200 Hz outer loop, serial schedule and fitted motor law as F40b."""
    return dict(design="packed155",dt=.00025,both=True,bridge=.12,build_mass="guard",shoe="stepped",
                cutback=.014,strip_span=.064,jaw_drive="series",remote_yaw=True,palm_relief=True,
                series=dict(plant="m1",spring="early",force=31.5,opening=.021,speed=.015),
                center_guides=dict(b=dict(dead=.002,drag=8.,helper=24000.,loss=.08,spring=680.,stroke=.003)),
                wrist_check=True,wrist_plant=dict(gears="three",losses=True,model="m1"),
                wrist_audit=True,wrist_clock=dict(feedback="counts",period=.005,wire="three"),
                instrument=True,depth_check=True,linked=True)


def nominal(task):
    if task not in ALL:
        raise ValueError(task)
    x=.528
    y=.163
    height=.783
    pitch=.14
    if task in FURNITURE:
        x,y,height,pitch=.592,.145,.846,0.
    if task=="bin":
        y,pitch=0.,0.
    if task=="shelf":
        height,pitch,x=1.04,0.,.606
    if task in ("sink","rack"):
        height,pitch,x=(.733 if task=="sink" else .697),0.,.542
    if task=="sock":
        height=0.
    if task in SOFT:
        x,y,pitch=.54,0.,0.
    if task in ("spoon","handoff","scrubber","plate","bowl","palmbrush"):
        pitch=0.
    return dict(item=task,dims=list(DIMS[task]),x=x,y=y,z=height,yaw=pitch,mu=.63,
                drive=.31,front=.333,wall=1.005,aisle=1.78,clutter=0,
                lip=.145 if task=="sink" else .078,headroom=.273,
                pull=3.2 if task=="drawer" else .37,tire=.68,
                floor_mu=.36,room_id="studio",item_id="reference",material="dry")


def trial(task,mode="M",**updates):
    room=nominal(task)
    room.update(updates)
    return dict(machine(),model="home",task=task,mode=mode,seed=71203,room=room,
                start_label="Empty hands  /  ordinary supports  /  simulated home")


def draw(task,room_seed,item_seed,novel_room=False,novel_item=False):
    """Separate streams so an item change cannot alter its room or neighbors."""
    d=nominal(task)
    j=ALL.index(task)
    room=np.random.default_rng([room_seed,j,84])
    item=np.random.default_rng([item_seed,j,85])
    a,b,c,m=DIMS[task]
    scale=item.uniform(1.13,1.29) if novel_item else item.uniform(.94,1.065)
    aspect=item.uniform(.78,.90) if novel_item else item.uniform(.96,1.05)
    if task in DISHES+("sink","rack","shelf","palmbrush"):
        b=a
    else:
        b*=aspect
    mass=m*scale**2*item.uniform(.82,1.28)
    yaw=item.uniform(-.21,.21)
    if novel_item:
        yaw=item.choice([-1.,1.])*item.uniform(.28,.55)
    if task in FURNITURE:
        yaw=0.
    d.update(dims=[a*scale,b*scale,c*aspect,mass],yaw=yaw,
             mu=item.uniform(.22,.39) if novel_item else item.uniform(.48,.85),
             material="slick" if novel_item else "dry",
             item_id=("other-" if novel_item else "near-")+str(item_seed))
    x=room.uniform(.46,.60)
    if novel_room:
        x=room.uniform(.62,.805)
    approach=room.uniform(.16,.48)
    z=d["z"]+room.uniform(-.065,.062)
    if novel_room:
        z+=room.choice([-1.,1.])*room.uniform(.1,.19)
    if task=="sock":
        z=0.
    d.update(x=x,y=d["y"]+room.uniform(-.055,.055),z=z,
             front=room.uniform(.33,.37) if novel_room else room.uniform(.30,.34),
             wall=x+room.uniform(.19,.28) if novel_room else .995,
             lip=room.uniform(.148,.208) if novel_room else room.uniform(.085,.144),
             headroom=room.uniform(.155,.20) if novel_room else room.uniform(.23,.36),
             drive=approach,clutter=int(room.integers(1,3) if novel_room else room.integers(0,2)),
             aisle=room.uniform(.82,1.33) if novel_room else room.uniform(1.41,1.96),
             tire=room.uniform(.42,.80),floor_mu=room.uniform(.22,.64),
             pull=d["pull"]*room.uniform(.62,1.34),
             room_id=("other-" if novel_room else "near-")+str(room_seed))
    return {k:round(float(v),7) if isinstance(v,(float,np.floating)) else
            [round(x,7) for x in v] if isinstance(v,list) else v for k,v in d.items()}
