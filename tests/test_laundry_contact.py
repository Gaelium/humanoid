import unittest
import numpy as np

from robot import laundry_contact as lc
from robot.run import expand
from scripts.laundry_trials import coupling


class ClothContact(unittest.TestCase):
    def test_free_start(self):
        for c in expand(coupling()):
            z,p,i=lc.room.prepare(c)
            self.assertTrue(i["executed"])
            self.assertEqual(len(z["grasp"]),2 if c["task"]=="towel" else 1)
            b,m,v,xml=lc.room.build(c,z,p)
            self.assertNotIn("<pin ",xml)
            self.assertNotIn("<weld ",xml)
            self.assertNotIn("relief_slot",xml)
            self.assertEqual(m.nflex,3 if c["task"]=="pile" else 1)
            mon=lc.Monitor(b,m,v,lc.instruments.loop(b,m,v,z))
            a=lc.Pickup(mon,z,p)
            result=a.sample(0.,"Stand by",mon.sample(0.,.005,a.allowed))
            self.assertEqual(result["lift"],0.)
            self.assertEqual(v.ncon,3)
            self.assertTrue(np.all(m.flex_vertbodyid>0))
            self.assertTrue(np.all(m.geom_condim<=3))
            self.assertTrue(np.all(m.body_dofnum[m.flex_vertbodyid]==3))
            self.assertLess(a.strain,1.e-6)
            for j,u in enumerate(lc.room.pieces(z["room"])):
                part=slice(*a.ends[j:j+2])
                self.assertAlmostEqual(np.sum(m.body_mass[m.flex_vertbodyid[part]]),u.mass)
                height=u.height+u.thickness*.5+z["room"]["z"]+.00035
                np.testing.assert_allclose(v.flexvert_xpos[part,2],height)
            np.testing.assert_allclose(v.site("atcp").xpos,lc.room.motion.stowed()[0,:3],atol=1.e-8)

    def test_miss_stays_a_miss(self):
        c=expand(coupling())[0]
        z,p,i=lc.room.prepare(c)
        b,m,v,xml=lc.room.build(c,z,p)
        mon=lc.Monitor(b,m,v,lc.instruments.loop(b,m,v,z))
        a=lc.Pickup(mon,z,p)
        for t in np.arange(0,p.duration,.005):
            pairs=mon.sample(t,.005,a.allowed)
            a.sample(t,p.phase(round(t,6)),pairs)
        self.assertEqual(a.finish()["hold_mm"],0.)
        self.assertTrue({"acquire","pair","lift","release"}.issubset(mon.events))

    def test_restart_preserves_flex_state_observers_and_contacts(self):
        from tempfile import TemporaryDirectory
        from robot.flex_resume import FlexState
        from robot.run import clean

        import os
        pitch=.025 if os.environ.get("FLEX_NATIVE_25")=="1" else .090

        def segment(path,stop):
            c=dict(expand(coupling())[4],pitch=pitch,pile_solver=os.environ.get("FLEX_METHOD","CG"))
            z,p,_=lc.room.prepare(c)
            b,m,v,xml=lc.room.build(c,z,p)
            servo=lc.instruments.loop(b,m,v,z)
            mon=lc.Monitor(b,m,v,servo)
            task=lc.Pickup(mon,z,p)
            metrics=dict(initial_sha256=lc.home.state_hash(v))
            guides=mon.center_recorder(metrics)
            wrist=lc.on_path(servo,z,100,p.phase)
            row=dict(revision="test",assets_sha256=lc.digest(xml.encode()),id="test",case=4,config_sha256="test")
            state=FlexState(row,task,wrist,guides,metrics,path)
            start=state.load()
            for i in range(start,stop):
                t=b.dt*i
                if t+1.e-7>=servo.next:
                    phase,poses,x,vel,closed=p.at(round(t,7))
                    servo.drive(poses,x,vel,close=lc.instruments.Jaws(.5*p.gap))
                guides.before()
                wrist.drive.update(i)
                lc.mj.mj_step(m,v)
                wrist.sample()
                guides.observe(t)
                if not i%20:
                    task.sample(t,phase,mon.sample(t,.005,task.allowed))
                if i==59:
                    task.before=task.x.copy()
                    task.patches_at_lift()
                    state.save(60,.01)
            return (start,state.state(),lc.canonical(clean(metrics)),lc.home.state_hash(v),
                    wrist.data[:,:stop],wrist.drive.data[:,:stop],task.patches[0][1],task.last,v.ncon)

        with TemporaryDirectory() as path:
            full=segment(path,100)
            resumed=segment(path,100)
            self.assertGreater(full[-1],3)
            self.assertEqual((full[0],resumed[0]),(0,60))
            for one,two in zip(full[1:],resumed[1:],strict=True):
                np.testing.assert_array_equal(one,two)
