"""F43e. Generated-velocity and paired slider checks on Warp CPU or CUDA."""
import argparse
import numpy as np
import warp as wp

from robot import elastic,shaft_drag
from robot.storage import Budget
from scripts import garment_drag


@wp.kernel
def test_curve(x:wp.array(dtype=wp.vec2),curve:wp.array(dtype=wp.vec2),out:wp.array(dtype=wp.vec2)):
    i=wp.tid()
    speed,force=elastic.damped(x[i][0],x[i][1],curve)
    out[i]=wp.vec2(speed,force)


@wp.kernel
def pair_case(rack:elastic.Drive,dt:float,mass:float,velocity:float,external:float,
              out:wp.array(dtype=wp.vec2)):
    common,opening=elastic.paired(rack,0,dt,mass,0.,2.*velocity,wp.vec3(),wp.vec3(),external)
    out[0]=wp.vec2(common[0],opening)


def check(device):
    wp.init()
    with wp.ScopedDevice(device):
        speeds=np.r_[np.linspace(-.11,.11,401),shaft_drag.SPEED*np.array(shaft_drag.RPM)]
        z=np.array([[v,step] for v in speeds for step in (0.,.00009,.0002,.01)],np.float32)
        x=wp.array(z,dtype=wp.vec2)
        out=wp.zeros(len(x),dtype=wp.vec2)
        cases=list(garment_drag.cases())
        worst=np.zeros(2)
        for k in ("201","301"):
            for j in (-1,0,1):
                p=shaft_drag.table(dict(series={},output_drag=dict(curve=k,tolerance=j)))
                curve=wp.array(p.astype(np.float32),dtype=wp.vec2)
                wp.launch(test_curve,len(x),inputs=[x,curve,out])
                wp.synchronize_device()
                got=out.numpy()
                expect=np.array([shaft_drag.scalar(float(a),float(b),p) for a,b in z])
                worst=np.maximum(worst,np.max(abs(got-expect),axis=0))
                assert (got[:,0]*z[:,0]>=0.).all() and min(got[:,1])>=0.
                assert np.max(abs(got[:,0])-abs(z[:,0]))<1.e-7
        assert worst[0]<1.e-6 and worst[1]<1.e-5
        err=0.
        n=0
        for _,c in cases[::4]:
            z=dict(c,jaw_tags="a")
            z.pop("jaw_wire")
            hw=elastic.Rack(z,np.array([[-.026,0.,0.],[.026,0.,0.]]),
                            np.tile([.008,.052,.029],(2,1)),np.array([0.,0.]))
            p=shaft_drag.table(c)
            a=wp.zeros(1,dtype=wp.vec2)
            dt,m=c["dt"],c["mass"]
            v=dt/m
            for speed in (0.,-.005,.02,.051,-.07):
                for force in (0.,-3.,3.):
                    hw.reset()
                    wp.launch(pair_case,1,inputs=[hw.data,dt,m,speed,force,a])
                    wp.synchronize_device()
                    if c["friction_model"]=="hard":
                        y=speed+v*force
                        y=np.copysign(max(0.,abs(y)-v*.28),y)/(1.+v*18.)
                    else:
                        drag=np.clip(.90*(force+(m*2./(.95*.020)-18.)*speed),-.28,.28)
                        y=(speed+v*(force-drag))/(1.+v*18.)
                    solved,f=shaft_drag.scalar(y,v/(1.+18.*v),p)
                    common,opening=a.numpy()[0]
                    assert common==0.
                    err=max(err,abs(opening-solved))
                    signals=hw.data.measure.numpy()[0]
                    np.testing.assert_allclose(signals[13],abs(opening),atol=1.e-9)
                    if len(p)>1:
                        watts=2.*abs(solved)*f
                        np.testing.assert_allclose(signals[14:],[f,watts,watts*dt,
                                                   dt*abs(solved)/(2*np.pi*.01)],rtol=1.e-5,atol=1.e-7)
                        row,events={},[]
                        hw.score(row,events)
                        assert ("damper_speed" in events)==(abs(solved)>50.*shaft_drag.SPEED)
                    else:
                        assert len(signals)==14
                    n+=1
        assert err<1.e-6
        print(device,wp.get_device().name,"curve",6*len(x),worst.tolist(),"paired",n,float(err))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("device",choices=("cpu","cuda:0"))
    with Budget().reserve(265_000_000):
        check(parser.parse_args().device)
