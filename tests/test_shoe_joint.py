from itertools import product
from unittest import TestCase

import mujoco as mj
import numpy as np

from robot import cad_load as cad,cycle,seat_flex as s,shoe_joint as j,shield
from robot.backed_data import MOMENTS
from scripts import shoe_cycles
from tests import test_cad_load


def cases():
    return list(shoe_cycles.cases())


def rigid():
    return cases()[0]


def sample():
    return cases()[2]


class MountedEnd(TestCase):
    def test_profile(self):
        z=cases()
        self.assertEqual(len(z),80)
        self.assertEqual(list(shoe_cycles.fast()),[dict(c,dt=1/16000) for c in z[1::2]])
        self.assertEqual(len({(c["matched_case"],c["dt"]) for c in z}),16)
        self.assertEqual(sum("flexible" in c for c in z),64)
        for c in z:
            self.assertEqual(c["mode"],"M")
            if "flexible" in c:
                self.assertEqual(j.validate(c),c["flexible"])
        for updates in (dict(shield="fitted"),dict(flexible=dict(zeta=.1,support="land")),
                        dict(model="stand"),dict(outbound=True)):
            with self.assertRaises(ValueError):
                j.validate(dict(sample(),**updates))

    def test_partition(self):
        for level in ("guard","margin"):
            _,old,original,*_=cycle.build(dict(rigid(),build_mass=level))
            b,m,v,*_=cycle.build(dict(sample(),build_mass=level))
            record=j.Record(b,m,v,{})
            self.assertEqual(old.ngeom,m.ngeom)
            self.assertEqual((m.nv-old.nv,m.ntendon-old.ntendon,m.nu-old.nu),(12,12,0))
            for k in ("actuator_biasprm","actuator_gainprm","actuator_forcerange","actuator_ctrlrange"):
                np.testing.assert_array_equal(getattr(old,k),getattr(m,k))
            self.assertAlmostEqual(old.body_mass.sum(),m.body_mass.sum(),places=10)
            for g in range(old.ngeom):
                name=old.geom(g).name
                if not name:
                    continue
                np.testing.assert_allclose(original.geom(name).xpos,v.geom(name).xpos,atol=1.e-10)
                np.testing.assert_allclose(old.geom(name).friction,m.geom(name).friction)
            mass=np.empty((m.nv,m.nv))
            mj.mj_fullM(m,mass,v.qM)
            for i,tag in enumerate(j.TAGS):
                n=i%2
                tip=s.shoe_metric(n)
                incoming=[shield.component("slide"+str(n),MOMENTS)]
                if level=="margin":
                    incoming.append(cad.box(10.,[124.,8.-16*n,0.],[8.,6.,15.]))
                prior=cad.combine(incoming)
                a,x,t=tip
                smaller=cad.combine([prior,(-a,x,-t)])
                check=test_cad_load.BuildMass.validate
                check(self,old,tag+"finger",prior)
                check(self,m,tag+"finger",smaller)
                check(self,m,tag+"shoe",tip)
                self.assertEqual(m.body(tag+"shoe").parentid[0],m.body(tag+"finger").id)
                self.assertEqual(m.geom(tag+"stem").bodyid[0],m.body(tag+"finger").id)
                for key in j.SHAPES:
                    self.assertEqual(m.geom(tag+key).bodyid[0],m.body(tag+"shoe").id)
                self.assertEqual(m.joint(tag).frictionloss[0],old.joint(tag).frictionloss[0])
                ids=record.dof[i]
                np.testing.assert_allclose(mass[np.ix_(ids,ids)]/np.outer(s.SCALE,s.SCALE),
                                           s.mass(n),atol=1.e-8)

    def test_conjugacy(self):
        for c in cases()[2:10:2]:
            b,m,v,*_=cycle.build(c)
            r=j.Record(b,m,v,{})
            p=np.array([.0004,-.0012,.0009])
            velocity=np.array([.012,.002,-.007])
            v.qpos[r.q]=p
            v.qvel[r.dof]=velocity
            mj.mj_forward(m,v)
            q=c["flexible"]
            model=s.modes(0,j.FLEX[q["support"]],q["zeta"])
            wanted=-(r.K@(p*s.SCALE)+model.D@(velocity*s.SCALE))*s.SCALE
            for ids in r.dof:
                np.testing.assert_allclose(v.qfrc_passive[ids],wanted,rtol=1.e-8,atol=1.e-8)
            self.assertTrue(r.observe("move",0.,{}))
            r.flush({})
            self.assertAlmostEqual(r.peak["move"]["br"]["energy_mJ"],
                                   500.*(p*s.SCALE)@r.K@(p*s.SCALE))
            v.qpos[r.q[3,1]]=1.
            errors={}
            self.assertFalse(r.observe("move",.1,errors))
            self.assertIn("seat_instability",errors)

    def test_bounds_and_signs(self):
        b,m,v,*_=cycle.build(sample())
        r=j.Record(b,m,v,{})
        for move in ([0.,.03,-.04],[.0004,-.02,.015],[-.0003,.012,.018]):
            v.qpos[r.q]=move
            mj.mj_forward(m,v)
            center,large,error,gap=j.bounds(np.asarray(move))
            for n,tag in enumerate(j.TAGS):
                y=1-2*(n%2)
                finger=v.body(tag+"finger")
                shoe=v.body(tag+"shoe")
                R=finger.xmat.reshape(3,3).T
                def transform(x,a,z):
                    q=np.array([x,y*a,y*z])
                    world=shoe.xpos+shoe.xmat.reshape(3,3)@(q*.001)
                    d=1000.*R@(world-finger.xpos)
                    linear=1000.*s.point(x,z)@(s.SCALE*move)
                    return y*d[1]-a,abs(y*d[1]-a-linear),d[0]
                corners=np.stack([transform(*p) for start,end,width in j.REGIONS
                                  for p in product((start,end),(0.,16.),(-width,width))])
                self.assertAlmostEqual(center,transform(155.,0.,0.)[0])
                self.assertAlmostEqual(large,abs(corners[:,0]).max())
                self.assertAlmostEqual(error,corners[:,1].max())
                self.assertAlmostEqual(gap,corners[:,2].min()-121.4)
        v.qpos[r.q]=[0.,.09,.04]
        self.assertTrue(r.observe("moved",0.,{}))
        events={}
        r.flush(events)
        self.assertIn("shoe_linear",events)

    def test_driven_contact(self):
        # Isolate a controlled overlap with each heel, then step the complete inertial tree.
        for index in (2,3):
            c=sample()
            b,m,v,*_=cycle.build(c)
            p=j.Record(b,m,v,{})
            name=j.TAGS[index]
            pad=m.geom(name+"pad").id
            ceramic=m.geom("ceramic").id
            outside=~np.isin(np.arange(m.ngeom),[pad,ceramic])
            m.geom_contype[outside]=m.geom_conaffinity[outside]=0
            q=v.joint("plate").qpos
            R=v.geom(pad).xmat.reshape(3,3)
            q[:3]=v.geom(pad).xpos+R@[.007,(-1 if index==2 else 1)*(.008+c["thickness"]/2-.00025),0.]
            mj.mju_mat2Quat(q[3:],R.ravel())
            mj.mj_step(m,v)
            self.assertGreater(v.ncon,0)
            self.assertTrue(p.observe("transfer",0.,{}))
            fx=v.qfrc_constraint[p.dof[index,0]]
            self.assertGreater(fx,.05)
            self.assertGreater(v.qpos[p.q[index,0]],0.)
            p.flush({})
            self.assertAlmostEqual(p.peak["transfer"][name]["normal_N"],fx)
            self.assertEqual(p.peak["transfer"][name]["samples"],1)
