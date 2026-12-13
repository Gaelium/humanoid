"""F39s. Compare scalar slide and rotor friction with measured native forces."""
import numpy as np

from .pin_bench import Transmission
from .series import R
from .elastic import FRICTION


class FrictionMeter(Transmission):
    def bind(self,m,v,r):
        super().bind(m,v,r)
        # One free rotor followed by two free equalized slides. No wrist.
        assert (self.o,self.l,self.r)==(0,1,2) and m.nv==3
        self.loss=m.dof_frictionloss
        self.inertia=m.dof_M0.copy()
        np.testing.assert_allclose(self.inertia,1./m.dof_invweight0,rtol=1.e-12)
        np.testing.assert_allclose(m.dof_solimp[:,:2],np.array([[.9,.95]]*3))
        np.testing.assert_allclose(m.dof_solref[:,0],[.002,.020,.020])
        np.testing.assert_allclose(self.loss[1:],[.28,.28])
        self.decay=2./(m.dof_solimp[:,1]*m.dof_solref[:,0])
        self.imp=m.dof_solimp[:,0]
        self.raw=v.qfrc_smooth
        self.reaction=v.qfrc_constraint
        self.data=np.empty((len(self.trace),7))

    def observe(self,j):
        super().observe(j)
        self.data[j,:3]=self.raw
        self.data[j,3:6]=self.reaction
        self.data[j,6]=self.loss[0]

    def summarize(self,c,release,ref,act,reduced):
        inside=np.s_[round((release-.2)/c["dt"]):round(release/c["dt"])]
        velocity=np.column_stack((ref[:,3]/R,ref[:,1],ref[:,1]))
        limit=np.column_stack((self.data[:,6],np.full((len(ref),2),.28)))
        expected=-np.clip(self.imp*(self.data[:,:3]+self.inertia*self.decay*velocity),-limit,limit)
        actual=self.data[:,3:6]
        error=np.abs(actual-expected)/[2.*R,1.,1.]
        if not np.isfinite(error).all():
            raise ArithmeticError("Nonfinite force")
        mass=self.inertia[1]
        slide,shaft=FRICTION[c["friction_model"]]
        v=act[:,1]
        opposed=reduced+act[:,4]
        if slide:
            drag=-np.clip(.9*(opposed+(mass*self.decay[1]-18.)*v),-.28,.28)
        else:
            drag=-np.clip(opposed+v*mass/c["dt"],-.28,.28)
        def summarize(signal,spring,dry):
            section=signal[inside]
            velocity=section[:,1]
            contact=section[:,4]
            elastic=spring[inside]
            friction=dry[inside]
            total=elastic+contact+friction-18.*velocity
            return dict(pin_N=elastic.mean(),seat_N=contact.mean(),drag_N=friction.mean(),
                        damping_N=-18.*velocity.mean(),residual_N=total.mean(),
                        velocity_mm_s=1000.*velocity.mean(),peak_mm_s=1000.*abs(velocity).max(),
                        fixed_fraction=np.mean(velocity==0.),saturated=np.mean(abs(friction)>=.28-1.e-6))
        return dict(slide=bool(slide),rotor=bool(shaft),max_error_nN=error.max(axis=0)*1.e9,
                    max_at_step=error.argmax(axis=0),impedance=self.imp,decay=self.decay,
                    native=summarize(ref,self.trace[:,3],actual[:,1]),warp=summarize(act,reduced,drag))
