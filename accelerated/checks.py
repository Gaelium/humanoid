"""Numerical checks in the optional environment. No NVIDIA device needed."""
import unittest
import json

import numpy as np
from robot.ledger import ROOT,environment
from robot.run import expand
from robot import drop,textile


class NewtonCheck(unittest.TestCase):
    def test_ballistic_start(self):
        plan=json.loads((ROOT/"scenes/vbdcpu.json").read_text())
        self.assertIn("warp-lang",environment(plan))
        c=expand(plan)[0]
        with drop.device(c,300) as meter:
            self.assertIsNone(meter)
            sheet=textile.rectangle((7,5),(.24,.16))
            x=sheet.vertices+[.32,-.08,.25]
            world=drop.World(c,sheet,x,boxes=textile.table(0.))
            world.prepare(6)
            world.tick()
            target=.25-9.81*c["dt"]**2*21
            np.testing.assert_allclose(world.positions()[:,2],target,atol=5e-6)
            self.assertEqual(world.scores()[1],[])
            self.assertAlmostEqual(world.mass,.24*.16*c["density"],places=6)

    def test_free_edge_geometry(self):
        c=expand(json.loads((ROOT/"scenes/vbdcpu.json").read_text()))[0]
        r={}
        drop.solve(dict(c,mesh=[7,5],duration=.2),r)
        self.assertEqual(r["events"],[])
        m=r["metrics"]
        self.assertGreaterEqual(m["support_pairs"],35)
        self.assertLess(max(abs(d) for d in m["edge_mm"]),1.)

    def test_face_clearance(self):
        from robot.penetration import measure
        import warp as wp
        with wp.ScopedDevice("cpu"):
            boxes=wp.array([[0.,0.,0.]],dtype=wp.vec3)
            half=wp.array([[.5,.5,.5]],dtype=wp.vec3)
            f=wp.array([[0,1,2]],dtype=wp.vec3i)
            out=wp.zeros(1,dtype=float)
            for points,target in [
                    ([[-2,0,0],[1,2,0],[1,-2,0]],.5),
                    ([[-1,-1,.51],[1,-1,.51],[0,1,.51]],-.01),
                    ([[0,1,0],[1,0,0],[1,1,0]],0.),
                    ([[0,1.1,0],[1.1,0,0],[1,1,0]],-.05),
                    ([[0,.94,0],[.94,0,0],[1,1,0]],.03),
                    ([[0,1,1],[1,1,0],[1,0,1]],-1/6)]:
                x=wp.array(np.array(points,dtype=float),dtype=wp.vec3)
                out.fill_(-10.)
                wp.launch(measure,(1,1),inputs=[x,f,boxes,half,out])
                np.testing.assert_allclose(out.numpy(),[target],atol=1.e-6)


class ForceTests(unittest.TestCase):
    def test_energy_gradient_and_balance(self):
        import warp as wp
        from robot.constitutive import energy
        from robot.shell import Shell
        sheet=textile.rectangle([6,5],[.10,.08])
        rng=np.random.default_rng(783)
        rotation=np.linalg.qr(rng.normal(size=(3,3)))[0]
        x=(sheet.vertices+rng.normal(size=sheet.vertices.shape)*.001)@rotation+[.3,-.1,.5]
        with wp.ScopedDevice("cpu"):
            for stretch,bend in [(1800.,0.),(.0001,.00004),(1800.,.00016)]:
                c=dict(dt=1/24000,density=.3046,modulus=stretch,bend=bend)
                s=Shell(c,sheet,x)
                s.internal()
                f=s.force.numpy().copy()
                grad=x.copy()
                for i,j in np.ndindex(x.shape):
                    delta=np.zeros_like(x)
                    delta[i,j]=1.e-7
                    grad[i,j]=(sum(energy(sheet,x+delta,c))-sum(energy(sheet,x-delta,c)))/2.e-7
                scale=np.abs(f).max()
                self.assertLess(np.max(abs(f+grad))/scale,4.e-6)
                self.assertLess(np.linalg.norm(f.sum(axis=0))/scale,2.e-6)
                self.assertLess(np.linalg.norm(np.cross(x,f).sum(axis=0))/scale,2.e-6)

    def test_bristle(self):
        from robot.traction import solve
        from scripts.shell_trials import common,tests
        # A complete CPU tilt is slower and checked in the matched validation group.
        c=dict(common(),**tests()[7],device="cpu")
        c.update(duration=.03,ramp_s=.03,mesh=[5,7])
        r={}
        with self.assertRaisesRegex(ValueError,"Expected uniform"):
            solve(c,r)
        c.update(duration=.10,ramp_s=.1)
        solve(c,r)
        self.assertGreater(r["metrics"]["peak_point_N"],0.)
        self.assertLess(r["metrics"]["travel_error_mm"],.5)


if __name__=="__main__":
    unittest.main()
