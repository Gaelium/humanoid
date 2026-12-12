"""F36 The same opposed-rack design on a free coupon and a bench stop."""
from scripts.grip_shells import setup,save


def shaft(plant):
    return dict(series=dict(plant=plant,spring="staged",speed=.015,opening=.021,force=31.5))


def bench():
    for hz in (4000,8000,48000):
        for pulse in (2.3,20.):
            for plant in ("m1","m6"):
                yield dict(dt=1./hz,pulse=pulse,**shaft(plant))


def testpoints():
    for layers in (1,2):
        for x in (-.119,0.):
            for aperture in (.036,.022):
                for k in ("round","stepped"):
                    shape=dict(gripper=k,center=[x,0.],layers=layers,opening=aperture)
                    if k=="stepped":
                        shape.update(cutback=.014)
                    for drive in (dict(reflected_kg=.04),shaft("m1"),shaft("m6")):
                        yield dict(shape,**drive)


def reference():
    return dict(setup(),refit=5,face_mu=.78,design="packed",axial_damping=58.,
                speed_trace=True,speed_gate=True,accumulation="fixed")


if __name__=="__main__":
    for dev,name in (("cpu","rackcpu"),("cuda:0","rackcuda")):
        save(name,dict(model="axis_check",task="shaft",design="packed",device=dev,
                       backend="Warp and native MuJoCo"),list(bench()))
    save("rackpick",reference(),list(testpoints()))
