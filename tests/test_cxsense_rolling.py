import copy
import unittest

import numpy as np

from cxsense import overload, rolling, rolling_store as store


class MotionGate(unittest.TestCase):
    def setUp(self):
        self.q = np.zeros((8,6))
        self.scale = np.ones(6)
        self.pos = np.zeros_like(self.q)

    def flag(self):
        return overload.saturated(self.q,self.pos,self.scale*.001,self.scale*100.,self.scale*10.)

    def test_sustained_demand_one_axis_and_same_sign(self):
        self.pos[1,0] = .101
        self.pos[2,0] = -.101
        self.pos[3,1] = -.101
        self.assertFalse(self.flag().any())
        self.pos[4,1] = -.101
        np.testing.assert_array_equal(self.flag(),np.arange(8)>=4)

    def test_moving_position_and_count_boundary(self):
        self.pos[1:3,3] = .2
        self.q[2,3] = .003
        self.assertFalse(self.flag().any())
        self.q[2,3] = .002
        self.assertEqual(np.argmax(self.flag()),2)
        self.pos[3,4] = np.nan
        with self.assertRaises(ValueError):
            self.flag()

    def test_latency_and_false_alarms(self):
        self.assertEqual([overload.collision(a,2.) for a in (None,1.99,2.,2.25,2.2501)],
                         ["missed","early","timely","timely","late"])
        self.assertEqual(overload.collision(None,None),"absent")
        self.assertEqual(overload.collision(.0,None),"false")

    def test_no_undo_and_incompatible_streams(self):
        p = np.arange(6)==0
        latch = np.arange(6)>=4
        optical = np.arange(6)==1
        flags = overload.ingredients(p,latch,optical)
        np.testing.assert_array_equal(flags["PLC"],[True,True,False,False,True,True])
        with self.assertRaises(ValueError):
            overload.ingredients(p,~latch,optical)
        with self.assertRaises(ValueError):
            overload.ingredients(p,latch,optical[:-1])
        with self.assertRaises(ValueError):
            overload.ingredients(p,latch,optical.astype(int))

    def test_gates_are_cumulative(self):
        motion = np.r_[.007,np.zeros(10)]
        quiet = np.zeros(11,bool)
        flags = overload.ingredients(motion>0.,quiet,quiet)
        row = dict(request="x",windows=11,moving=1,alarm="timely",
                   scores={k:overload.scores(f,motion) for k,f in flags.items()})
        copy_row = copy.deepcopy(row)
        copy_row["alarm"] = "absent"
        result = overload.summarize([row,copy_row])
        self.assertEqual(result["requests"],1)
        self.assertTrue(result["policies"]["PL"]["advance"])
        self.assertFalse(result["policies"]["Camera"]["advance"])
        copy_row["alarm"] = "false"
        result = overload.summarize([row,copy_row])
        self.assertTrue(result["policies"]["P"]["advance"])
        self.assertFalse(result["policies"]["PLC"]["advance"])

    def test_real_two_arm_clock_is_disjoint_from_lift_and_links(self):
        from robot import home_view, machine
        case = store.study.requests()[0]
        b,m,v,_ = home_view.initial(case,home_view.environment(case))
        servo = machine.Servo(b,m,v)
        axes,ids,kp,limit = store.arm_drives(servo,m)
        self.assertEqual(list(axes),[0,1,2,6,7,8])
        self.assertTrue((kp>0).all() and (limit>0).all())
        servo.wrist_ids[0] = ids[0]
        with self.assertRaisesRegex(ValueError,"different servo loop"):
            store.arm_drives(servo,m)

    def test_checked_optical_sampling(self):
        self.assertEqual(rolling.checkpoints(327),(0,163,326))
        with self.assertRaises(ValueError):
            rolling.checkpoints(2)
        record = dict(different_mask=0,different_pixels=0,different_article=0,max_m=0.,
                      different_label=35)
        self.assertTrue(rolling.verify(record))
        for k in ("different_mask","different_pixels","different_article","max_m"):
            self.assertFalse(rolling.verify(dict(record,**{k:1})))

    def test_registered_drive_summary_and_all_recordings(self):
        panel = store.expected()
        rows = [r for (r,) in store.schedule().values()]
        self.assertEqual(sum(r["windows"]+2 for r in rows),8534)
        self.assertEqual(sum(r["moving"] for r in rows),952)
        self.assertEqual(len(set((r["task"],r["cell"]) for r in rows)),8)
        self.assertFalse(panel["advance"])
        for mode,n in (("C",74),("O",105),("P",21),("late",21)):
            measured = [r["policies"][mode] for r in rows]
            total = panel["policies"][mode]
            self.assertEqual(total["missed"],n)
            for key in ("missed","quiet_holds"):
                self.assertEqual(sum(r[key] for r in measured),total[key])
            self.assertAlmostEqual(max(r["worst_mm"] for r in measured),total["worst_mm"])
            self.assertEqual(sum(r["missed"]>0 for r in measured),total["tapes_missed"])
        which, = [r for r in rows if r["policies"]["P"]["missed"]]
        self.assertEqual((which["task"],which["cell"],which["mode"]),("bin","both","A"))
        self.assertEqual(which["policies"]["P"]["first_s"],7.85)
