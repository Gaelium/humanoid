from types import SimpleNamespace
from unittest import TestCase

import mujoco as mj
import numpy as np

from cxsense import relief, response, withdraw
from cxsense import withdraw_study as audit


def exercise(policy="PathBack",alarm=50,*,measured=.02,velocity=1.,future=0.):
    ones = np.ones(12)
    worker = withdraw.Withdraw(policy,ones*velocity,-ones,ones)
    desired,goals,base = [],[],[]
    for i in range(400):
        q = np.zeros(12)
        if i==10:
            q[:3] = [.016,.04,-.06]
            q[6:9] = [-.006,-.01,.012]
        q[relief.WRISTS] = .003*i
        if alarm is not None and i>=alarm+5:
            q[:] = future
        inp = response.Request(q,.15,.22,SimpleNamespace(force=(None,None)))
        out = worker.sender(i,inp)
        desired.append(q)
        goals.append(out.joints)
        base.append((out.position,out.velocity))
        if i==alarm:
            worker.signal(i,ones*measured,.10)
    data = dict(wanted=np.array(desired),sent=np.array(goals),q=np.zeros((400,6)),
                base=np.array(base),origin=worker.origin if alarm is not None else np.empty(0),
                lower=worker.lower,upper=worker.upper,step=worker.step,
                pairs=np.empty((0,4)),distance=np.empty((0,0)))
    return worker,data


class Withdrawal(TestCase):
    def test_scaling_is_per_arm_and_no_wrist_or_wheel_change(self):
        m,d = exercise()
        check = audit.check_commands(d,"PathBack",50,m.reason)
        np.testing.assert_allclose(check["offset_mm_mrad"],[8,20,-30,-6,-10,12])
        self.assertLess(check["max_rate_fraction"],.236)
        _,b = exercise("Stay")
        np.testing.assert_array_equal(d["sent"][:106],b["sent"][:106])
        np.testing.assert_array_equal(d["sent"][:,relief.WRISTS],b["sent"][:,relief.WRISTS])
        np.testing.assert_array_equal(d["base"],b["base"])
        np.testing.assert_array_equal(d["sent"][185],d["sent"][-1])
        self.assertTrue(np.any(d["sent"][106]!=b["sent"][106]))

    def test_liftback_never_descends_and_ignores_future_targets(self):
        m,d = exercise("LiftBack",future=4.)
        other,z = exercise("LiftBack",future=-4.)
        np.testing.assert_array_equal(z["sent"],d["sent"])
        np.testing.assert_allclose(audit.check_commands(d,"LiftBack",50,m.reason)["offset_mm_mrad"],
                                   [8,0,0,0,0,0])
        self.assertEqual(other.reason,"reversal")

    def test_short_or_unsettled_falls_back_to_stay(self):
        m,d = exercise(alarm=12)
        self.assertEqual(m.reason,"short history")
        self.assertFalse(m.offset.any())
        m,d = exercise(measured=.9,velocity=.12)
        self.assertEqual(m.reason,"hold still moving")
        audit.check_commands(d,"PathBack",50,m.reason)
        _,prior = exercise("Stay",measured=.9,velocity=.12)
        np.testing.assert_array_equal(d["sent"],prior["sent"])

    def test_no_alarm_identity_and_log_integrity(self):
        m,d = exercise(alarm=None)
        self.assertIsNone(audit.check_commands(d,"PathBack",None,m.reason))
        m,d = exercise()
        d["sent"][190,2] += .00025
        with self.assertRaises(ValueError):
            audit.check_commands(d,"PathBack",50,m.reason)
        with self.assertRaises(ValueError):
            m.sender(405,None)

    def test_speed_and_limit_apply_together(self):
        x = np.ones(12)
        target = np.zeros(12)
        target[0] = .999
        offset = withdraw.bounded("PathBack",x,target,x*.0001,-x,x)
        np.testing.assert_allclose(offset[withdraw.PROX],[.001,.001,.001,.0012,.0012,.0012])
        self.assertFalse(offset[relief.WRISTS].any())

    def test_sender_rejects_active_grasp(self):
        x = np.ones(12)
        m = withdraw.Withdraw("LiftBack",x,-x,x)
        request = response.Request(x,.05,0.,SimpleNamespace(force=(.2,None)))
        m.sender(0,request)
        m.signal(0,x,.05)
        for i in range(1,5):
            m.sender(i,request)
        with self.assertRaises(ValueError):
            m.sender(5,request)


class Witness(TestCase):
    def test_signed_witness_agrees_with_actual_contacts(self):
        model = mj.MjModel.from_xml_string(
            '<mujoco><worldbody><geom type="sphere" size=".1"/>'
            '<body pos=".19 0 0"><freejoint/><geom type="sphere" size=".1"/>'
            '</body></worldbody></mujoco>')
        data = mj.MjData(model)
        mj.mj_forward(model,data)
        mon = SimpleNamespace(m=model,v=data,robot={"robot"},ground=set(),floor="floor")
        observer = audit.Capture("Stay")
        observer.remote = SimpleNamespace(alarm=0)
        def pairs(*args):
            return [("robot","obstacle")]*data.ncon
        for i in range(51):
            if i==1:
                data.qpos[0] = .21
                mj.mj_forward(model,data)
            observer.u.append(None)
            observer.sample(mon,pairs,.005*i,.005,set())
        self.assertAlmostEqual(observer.pairs[(0,1)][1],-.01)
        self.assertAlmostEqual(observer.distances[0][0],.01)

    def test_independent_clearance_and_late_contact(self):
        dat = dict(pairs=np.array([[0,1,47,-.0001]]),distance=np.full((300,1),.003))
        loads = np.zeros((400,2))
        loads[47] = [1,7]
        result = audit.clearance(dat,50,loads)
        self.assertTrue(result["clear"])
        self.assertEqual(result["checked_samples"],150)
        dat["distance"][149] = .001
        self.assertTrue(audit.clearance(dat,50,loads)["clear"])
        dat["distance"][150] = .001
        self.assertFalse(audit.clearance(dat,50,loads)["clear"])
        dat["distance"][:] = .003
        loads[399] = [1,.01]
        self.assertFalse(audit.clearance(dat,50,loads)["clear"])
        loads[399] = 0
        dat["pairs"][0,3] = .05
        self.assertFalse(audit.clearance(dat,50,loads)["valid"])

    def test_lower_impulse_does_not_hide_new_contact_or_fault(self):
        first = dict(peak_N=20.,impulse_Ns=1.)
        before = dict(loads=dict(first_s=first,remaining=dict(first,impulse_Ns=2.)),events=["collision"])
        row = dict(loads=dict(first_s=first,remaining=first),withdrawal=dict(reason="reversal"),
                   clearance=dict(clear=True,new_pairs=0),metrics=dict(tip_mm=32.),events=[])
        self.assertTrue(audit.qualify(before,row)["passed"])
        row["events"].append("wrist_voltage")
        row["clearance"]["new_pairs"] = 1
        self.assertEqual(audit.qualify(before,row)["failed"],["no_new_pairs","events"])
