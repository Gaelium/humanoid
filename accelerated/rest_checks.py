"""Independent CPU Warp checks of rest torque and the measured moving support."""
import unittest
import numpy as np
import warp as wp
from robot import constitutive,driven_sheet,rest_angle,rest_torque,shell,textile,reduction
from tests.test_rest_angle import sample


class CurveCheck(unittest.TestCase):
    def setup_world(self,sign=1,fixed=True):
        shape=(5,7)
        c=dict(dt=1./24000,model="driven_sheet",accumulation="fixed" if fixed else "float",
               density=.3046,modulus=1800.,bend=.00004,rest_sign=sign,mesh=shape)
        x=sample()
        start=rest_angle.smooth(x,shape)
        sheet=textile.rectangle(shape,(.24,.36))
        world=shell.Shell(c,sheet,start)
        return world,start,x

    def test_bending(self):
        with wp.ScopedDevice("cpu"):
            w,x,start=self.setup_world()
            w.law=wp.vec4(0.,0.,0.,0.)
            op=rest_torque.Rest(w,start)
            def reaction(y):
                w.x.assign(y)
                w.force.zero_()
                w.internal()
                op.before(w,0)
                self.assertFalse(w.high.numpy()[5])
                return w.force.numpy().astype(float)/reduction.SCALE
            np.testing.assert_allclose(reaction(x),0.,atol=2.e-6)
            y=x+np.random.default_rng(920).normal(0.,.001,x.shape)
            force=reaction(y)
            ids,k=constitutive.hinges(w.sheet)
            def energy(z):
                phi=rest_angle.angles(ids,z)-rest_angle.angles(ids,x)
                return .5*w.c["bend"]*k@(phi**2)
            eps=1.e-7
            estimated=np.zeros_like(y)
            for i in np.ndindex(y.shape):
                step=np.zeros_like(y)
                step[i]=eps
                estimated[i]=(energy(y-step)-energy(y+step))/(2.*eps)
            self.assertLess(np.linalg.norm(force-estimated,axis=1).max(),2.e-6)
            self.assertLess(np.linalg.norm(force.sum(axis=0)),2.e-6)
            self.assertLess(np.linalg.norm(np.cross(y,force).sum(axis=0)),2.e-6)

    def test_support(self):
        with wp.ScopedDevice("cpu"):
            for fixed in (False,True):
                w,x,start=self.setup_world(fixed=fixed)
                ids=textile.marker_indices((5,7),(3,4))
                x0=x[ids[0,[0,-1]]]
                ends=np.stack([x0,x0+[.0001,0.,0.]])
                operator=driven_sheet.Boundary(ends,ids,50,50,True)
                operators=([rest_torque.Rest(w,start)] if fixed else [])+[operator]
                w.prepare(50,operators)
                w.tick()
                np.testing.assert_allclose(operator.out.numpy()[-1,[0,3]],ends[-1],atol=1.e-9,rtol=0.)
                self.assertEqual(int(operator.first.numpy().min()),2147483647)
                self.assertTrue(np.isfinite(operator.total.numpy()).all())
                self.assertFalse(bool(w.high.numpy()[5]))
