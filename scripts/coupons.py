"""Independent material validation, center loads and dimension brackets."""
from scripts.challenges import store


def setup(device="cuda:0"):
    return dict(model="coupon",design="belt",device=device,iterations=16,
                dt=1/1200,mesh=[17,25],density=.3046,modulus=1800.,bend=.00064,
                friction=.55,contact_ke=3000.,radius=.0015,self_collision=True,group=12,
                size=[.297,.420],ramp_s=.5,duration=1.5)


def cases():
    pulls=[dict(task="pull",load=4.903325,width=w,target=t,direction=d,gravity=[0.,0.,0.])
           for d,t in (("short",.008),("long",.006),("bias",.01))
           for w in ([None,.04] if d!="bias" else [.04])]
    tilts=[dict(task="tilt",ramp_s=3.,duration=3.,tilt_deg=45.,friction=f,target=.68) for f in (.55,.68)]
    disks=[dict(task="drape",plate_ratio=r,target=.437,pressure=.75) for r in (.6,.60**.5,1.)]
    return pulls+tilts+disks


if __name__=="__main__":
    store("fabriclab",dict(runtime="accelerated",common=setup(),cases=cases()))
