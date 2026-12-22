from types import SimpleNamespace
from unittest import TestCase

from cx import cloth_review, cuff_face as face, cuff_opening, cuff_reach, garment_epoch, garment_stop, isolated_device


class ContactTest(TestCase):
    def test_cap_clearance_flags_heel_and_core_exposure_independently(self):
        import numpy as np
        center = np.array([[6.,0.,0.]])
        self.assertEqual(face.beyond_cap(center),(10.,30.))
        self.assertEqual(face.beyond_cap(center+[0.,0.,32.]),(10.,-2.))
        self.assertEqual(face.beyond_cap(center+[0.,0.,-32.]),(10.,-2.))
        self.assertEqual(face.beyond_cap(center+[-10.,0.,0.]),(0.,30.))
        self.assertEqual(face.beyond_cap(center+[0.,3.,32.])[1],0.)
        with self.assertRaises(RuntimeError):
            face.beyond_cap(np.array([[np.nan,0.,0.]]))

    def test_hand_only_and_exact_perturbations(self):
        base = dict(face_mu=.78,stiffness=5.e7,layer_mu=.35,damping=.35,friction=.4)
        for name,parent in face.PARENTS.items():
            a = SimpleNamespace(name=name,c=dict(base),config=dict(base,task="pinch"),record=dict(
                cell=name,control=parent,textile_hand=face.law(name)))
            b = face.contact(a)
            self.assertEqual(a.c,base)
            self.assertEqual(a.config,dict(base,task="pinch"))
            self.assertIsNot(a.c,b.c)
            self.assertIsNot(a.config,b.config)
            self.assertEqual(b.c,dict(base,**face.law(name)))
            self.assertEqual(b.config,dict(b.c,task="pinch"))
            b.config["friction"] = 1.
            self.assertEqual(a.config["friction"],.4)
            a.record["textile_hand"]["face_mu"] *= .99
            with self.assertRaises(RuntimeError):
                face.contact(a)
            a.record["textile_hand"] = face.law(name)
            a.config["layer_mu"] += .01
            with self.assertRaises(RuntimeError):
                face.contact(a)
        self.assertEqual(face.law("fricshort"),face.law("friclong"))
        self.assertEqual(face.law("fricshort"),dict(face_mu=.975,stiffness=5.e7))
        self.assertEqual(face.law("softshort"),dict(face_mu=.78,stiffness=4.e7))
        self.assertEqual(face.law("wrapshort"),dict(face_mu=.975,stiffness=4.e7))
        self.assertEqual(face.law("wrapshort")["face_mu"]*4.e7,base["face_mu"]*base["stiffness"])

    def test_scoped_operator_and_restore(self):
        from cxcloth import coupled_setup as setup, coupled_frames as frames, coupled_study as worker, transfer
        old = (worker.build,worker.device_hand,worker.observer,frames.build,frames.observer,transfer.BASE)
        ids = dict(setup.CELLS)
        with face.configured():
            self.assertEqual(setup.CELLS["fricshort"],setup.CELLS["both2"])
            self.assertEqual(setup.CELLS["friclong"],setup.CELLS["both2"])
            self.assertIs(worker.device_hand,face.exchange)
            self.assertIs(worker.observer,face.probe)
            self.assertIs(frames.observer,face.probe)
            self.assertIs(setup.device_hand,old[1])
            self.assertEqual(transfer.BASE,face.BASE)
            self.assertEqual(transfer.BATCH,"cxcloth15")
        self.assertEqual(ids,setup.CELLS)
        self.assertEqual(old,(worker.build,worker.device_hand,worker.observer,frames.build,frames.observer,transfer.BASE))

    def test_signed_dispatch_and_rejections(self):
        self.assertEqual(tuple(face.PARENTS),("fricshort","softshort","wrapshort","friclong"))
        expected = []
        for module in (cuff_reach,cuff_opening,face):
            self.assertEqual(module.ORDER,[(s,k) for s in ("grip","full") for k in module.PARENTS])
            expected.extend(module.ORDER)
            for stage,cell in module.ORDER:
                self.assertIs(garment_epoch.pair_for(cell),module)
                self.assertEqual(garment_epoch.directory(cell),module.BASE/cell)
                guard = f"cloth-garment-{cell}-{stage}-resume-"+"b"*32+".csv"
                self.assertEqual(garment_stop.folder(guard).name,"physics-"+"b"*32)
                audit = "audit-"+"0"*32 if stage == "full" else None
                self.assertEqual(isolated_device.sources(audit,cell),isolated_device.sources(audit)+module.FILES)
                self.assertEqual(cloth_review.files({"cell":cell}),cloth_review.SOURCES+module.FILES)
                meta = dict(cell=cell,stage=stage,proof={"probe":"probe-"+"1"*32},ratio=7.,
                            files=dict.fromkeys(isolated_device.sources(audit,cell)))
                if audit:
                    meta["pacing"] = dict(audit=audit)
                meta["command"] = isolated_device.command(meta["proof"]["probe"],stage,cell,audit)
                self.assertEqual(isolated_device.registration(meta),audit)
                with self.assertRaises(RuntimeError):
                    isolated_device.registration(dict(meta,stage="grip" if audit else "full"))
                meta["files"].pop(module.FILES[0])
                with self.assertRaises(RuntimeError):
                    isolated_device.registration(meta)
        self.assertEqual(tuple(expected),garment_epoch.PAIR_ORDER)
        self.assertEqual(len(set(expected)),16)
        for name in ("softlong","wraplong","fricshort0","openshort0","../openlong","reach"):
            with self.assertRaises(RuntimeError):
                garment_epoch.directory(name)
            with self.assertRaises(RuntimeError):
                garment_stop.folder("cloth-garment-"+name+"-full-resume-"+"a"*32+".csv")
            with self.assertRaises(RuntimeError):
                face.law(name)
