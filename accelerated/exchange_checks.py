"""Run the exchange kernels locally on Warp CPU, including their return wrenches."""
import unittest
import numpy as np
import mujoco as mj
import warp as wp

from scripts.hybrid_trials import trial,defaults
from robot import coupled_room as model,hybrid_pick as link
from robot.shell import Shell
from robot.coupling import Exchange


class ActionReaction(unittest.TestCase):
    def test_real_rigid_projection(self):
        for end in ("","ab"):
            c=dict(defaults(),**trial(end,4))
            z,p,_=model.room.prepare(c)
            _,m,v,_=model.rigid(z,p)
            u=model.Interface(m,v,z,np.zeros(3))
            v.qvel[:]=np.random.default_rng(18).normal(0.,.08,len(v.qvel))
            mj.mj_step1(m,v)
            packet=u.measure()
            np.testing.assert_allclose(np.linalg.det(packet[:,1:4]),1.)
            for j,k in enumerate(u.keys):
                nose=packet[j,0]+(u.profile[j]*.006)*packet[j,1]-(.027 if end else .021)*packet[j,3]
                np.testing.assert_allclose(nose,v.geom(k+"nose").xpos,atol=1.e-9)
            previous=v.qfrc_applied.copy()
            u.apply(np.random.default_rng(7).normal(size=(2,2,3)))
            self.assertLess(u.power_gap,2.e-12)
            self.assertGreater(np.linalg.norm(u.loads),1.)
            u.release()
            np.testing.assert_allclose(previous,v.qfrc_applied,atol=1.e-12)

    def test_material(self):
        for article in ("sock","towel"):
            z,_,_=model.room.prepare(dict(defaults(),**trial("ab",4,task=article)))
            areas=[]
            for h in (4,2):
                piece,g,x,_=model.textile(z,h)
                a=link.parameters(dict(defaults(),**trial("ab",h)),piece,g)
                self.assertIs(type(a["density"]),float)
                self.assertAlmostEqual(g.area*a["density"],piece.mass)
                np.testing.assert_allclose(np.ptp(x[:,0]),piece.size[0],atol=1.e-10)
                self.assertLess(np.max(abs(g.strain(x))),1.e-10)
                areas.append(g.area)
            self.assertLess(abs(areas[0]/areas[1]-1.),.0005)

    def test_coupled_patch(self):
        with wp.ScopedDevice("cpu"):
            for end in ("","ab"):
                c=dict(defaults(),**trial(end,4))
                z,p,_=model.room.prepare(c)
                piece,g,x,origin=model.textile(z,4)
                _,m,v,_=model.rigid(z,p)
                arm=model.Interface(m,v,z,origin)
                arm.measure()
                a=link.parameters(c,piece,g)
                s=Shell(a,g,x)
                hand=Exchange(a,s,arm)
                # Place one test finger just inside the outer fiber radius.
                for k in range(2):
                    arm.packet[k]=np.vstack(([k*.2,0.,.03295],np.eye(3),[.025,0.,0.],[0.,0.,0.]))
                hand.reset(s)
                hand.before(s,0)
                normal=hand.output.numpy()
                f=s.force.numpy()/4294967296.
                tau=np.cross(x-arm.packet[0,0],f).sum(axis=0)
                self.assertGreater(normal[0,2,0],.01)
                self.assertGreater(normal[0,0,2],0.)
                self.assertEqual(hand.high.numpy()[0],0.)
                self.assertEqual(np.linalg.norm(normal[1]),0.)
                np.testing.assert_allclose(f.sum(axis=0)+normal[0,0],0.,atol=2.e-5)
                np.testing.assert_allclose(tau+normal[0,1],0.,atol=2.e-6)
                arm.packet[0,0,2]=.029
                hand.pose.assign(arm.packet)
                hand.before(s,1)
                self.assertTrue(hand.high.numpy()[0])

    def test_movie_geometry(self):
        from robot import coupled_film as cf
        z,p,_=model.room.prepare(dict(defaults(),**trial("ab",4)))
        _,m,v,_=model.rigid(z,p)
        mj.mj_forward(m,v)
        parts=cf.model_parts(m)
        self.assertEqual(m.ngeom,len(parts))
        for i,cloud in enumerate(cf.moving(parts,v)):
            self.assertTrue(np.isfinite(cloud).all())
            if m.geom_type[i]==int(mj.mjtGeom.mjGEOM_PLANE):
                continue
            mid=(cloud[:,:3].min(0)+cloud[:,:3].max(0))*.5
            np.testing.assert_allclose(mid,v.geom_xpos[i],atol=1.e-6)

    def test_movie_broad_ends(self):
        from robot import coupled_film as cf
        cfg=dict(defaults(),**trial("",4,task="towel"))
        z,p,_=model.room.prepare(cfg)
        _,m,v,_=model.rigid(z,p)
        mj.mj_forward(m,v)
        ids=np.flatnonzero(m.geom_type==int(mj.mjtGeom.mjGEOM_MESH))
        self.assertGreaterEqual(len(ids),4)
        frames=list(cf.moving(cf.model_parts(m),v))
        for i in ids:
            # Every world vertex must match MuJoCo's end geometry once.
            idx=m.geom_dataid[i]
            k=m.mesh_vertadr[idx]
            xyz=m.mesh_vert[k:k+m.mesh_vertnum[idx]].astype(float)
            pos=xyz@v.geom_xmat[i].reshape(3,3).T+v.geom_xpos[i]
            cloud=frames[i][:,:3]
            self.assertEqual(len(cloud),3*m.mesh_facenum[idx])
            np.testing.assert_allclose(np.unique(cloud,axis=0),np.unique(pos.astype(np.float32),axis=0),
                                       rtol=0.,atol=1.e-6)

    def test_resume_equal_after_nonzero_force(self):
        from tempfile import TemporaryDirectory
        from robot import shell_resume as resume
        from robot import home
        from robot.traction import Load
        from robot.self_touch import SelfTouch
        from robot.instruments import loop
        from robot.monitor import Monitor

        c=dict(defaults(),**trial("",4,10),device="cpu")
        z,p,_=model.room.prepare(c)
        piece,g,x,_=model.textile(z,4)
        a=link.parameters(c,piece,g)
        ident=dict(id="prefix",revision="test",config_sha256="config",assets_sha256="asset",case=1)

        def check(path,stop,write):
            b,m,v,_=model.rigid(z,p)
            arm=model.Interface(m,v,z,np.zeros(3))
            arm.origin=arm.measure()[0,0].copy()-[.0,.0,.03295]
            arm.measure()
            s=Shell(a,g,x)
            hand=Exchange(a,s,arm)
            s.prepare(c["substeps"],[Load(a,g),SelfTouch(a,s),hand])
            state=resume.Progress(ident,0,8,arm,path)
            mon=Monitor(b,m,v,loop(b,m,v,z))
            witness=link.Witness(mon,z,p,g,x,arm.origin,hand)
            witness.before=witness.x.copy()
            witness.patches_at_lift()
            trace=[]
            for i in range(stop):
                mj.mj_step1(m,v)
                self.assertTrue(state.step(i,s,hand))
                mj.mj_step2(m,v)
                arm.release()
                if state.again(i):
                    state.recover(i,s,witness,trace)
                    continue
                witness.update(s,i*.005,"Stand by",[],True)
                trace.append([i,*hand.normal])
                if i==2 and write:
                    state.save(i,s,witness,trace)
            return (state.rewind,home.state_hash(v),resume.signature({k:v.numpy() for k,v in
                    resume.buffers(s).items()}),trace,witness.last,hand.max_force,witness.patches[0][0])

        with TemporaryDirectory() as folder,wp.ScopedDevice("cpu"):
            full=check(folder,8,True)
            repeat=check(folder,8,False)
            self.assertEqual((full[0],repeat[0]),(0,3))
            self.assertGreater(full[5],.01)
            self.assertEqual(full[1:4],repeat[1:4])
            np.testing.assert_array_equal(full[4],repeat[4])
            self.assertEqual(full[5],repeat[5])
            np.testing.assert_array_equal(full[6],repeat[6])
            path=next(resume.Path(folder).glob("*.npz"))
            buffers,sha=resume.unpack(path)
            buffers["journal"][0,0,0,0]+=.01
            np.savez(path,**buffers,sha256=sha)
            with self.assertRaisesRegex(ValueError,"digest"):
                resume.Progress(ident,0,8,type("Arm",(),dict(n=buffers["journal"].shape[1])),folder)

    def test_per_scalar_headroom_in_towel(self):
        from robot import reduction
        from robot.quadrature import samples
        c=dict(defaults(),**trial("ab",2,task="towel"),device="cpu")
        z,p,_=model.room.prepare(c)
        piece,g,x,_=model.textile(z,2)
        ids,_,_=samples(g,c["order"])
        n=reduction.check_terms(g,c,len(ids),4)
        self.assertTrue(np.all(g.edges[:,0]!=g.edges[:,1]))
        self.assertGreater(n+3*len(g.edges)*c["ee"],reduction.MAX_TERMS)
        self.assertLess(128*n*int(reduction.SCALE),1<<62)
        for cap in (-1,0,1.5,10**6):
            with self.assertRaises(ValueError):
                reduction.check_terms(g,dict(c,ee=cap),len(ids),4)
        with wp.ScopedDevice("cpu"):
            cfg=link.parameters(c,piece,g)
            s=Shell(cfg,g,x)
            _,m,v,_=model.rigid(z,p)
            arm=model.Interface(m,v,z,np.zeros(3))
            arm.measure()
            exchange=Exchange(cfg,s,arm)
            self.assertEqual(exchange.memory.shape,(len(ids),4))
