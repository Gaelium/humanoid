"""No live readings or simulation launches."""
import unittest

from cx import device_pacing as pacing


class GuardedRamp(unittest.TestCase):
    def setUp(self):
        self.ramp = pacing.Ramp()
        self.i = 0

    def minute(self,package=51.,gpu=50.,free=7000,off=.7,allocation=167,fresh=0.):
        for _ in range(1220):
            i = self.i
            self.i += 1
            value = self.ramp.sample(i*.05,package,48.,i%8 != 1,off,gpu,free,allocation,fresh)
            if value is not None:
                return value
        self.fail("missing window")

    def test_fresh_uncontended_work_is_required(self):
        self.assertEqual(self.ramp.rule.ratio,7.)
        for blocked in (dict(fresh=None),dict(off=1.3),dict(allocation=0)):
            for _ in range(4):
                self.assertEqual(self.minute()["after"],7.)
            w = self.minute(**blocked)
            self.assertFalse(w["eligible"])
            self.assertEqual(w["after"],7.)
            self.assertEqual(w["cool"],0)
        for before,after in ((7,5),(5,3),(3,2),(2,1),(1,1)):
            for _ in range(4):
                self.assertEqual(self.minute()["after"],before)
            self.assertEqual(self.minute()["after"],after)

    def test_step_back_and_immediate_fallback(self):
        for _ in range(10):
            self.minute()
        self.assertEqual(self.ramp.rule.ratio,3.)
        self.assertEqual(self.minute(package=66.)["after"],3.)
        self.assertEqual(self.minute(gpu=68.)["after"],5.)
        self.ramp.sample(self.i*.05,83.,45.,False,.5,43.,7000,150,0.)
        self.assertEqual(self.ramp.rule.ratio,7.)
        with self.assertRaises(RuntimeError):
            self.ramp.sample((self.i+1)*.05,85.,44.,False,.7,45.,7000,160,0.)

    def test_rate_change_cannot_be_assigned_to_one_level(self):
        stats = pacing.rates([(0,0.),(200,60.),(400,120.),(600,160.)],[(84.,5.)])
        self.assertEqual(stats["7"]["shell_steps_s"],200.)
        self.assertEqual(stats["5"]["shell_steps_s"],300.)
        self.assertEqual(stats["mixed"]["exchanges"],200)
        with self.assertRaises(RuntimeError):
            pacing.rates([(0,0.),(201,8.)],[])

    def test_fixed_keeps_all_sensors_and_never_promotes(self):
        self.ramp = pacing.Ramp(fixed=True)
        for _ in range(22):
            w = self.minute()
            self.assertEqual((w["before"],w["after"],w["cool"],w["eligible"]),(7.,7.,0,False))
        self.assertTrue(self.minute(package=83.)["hot"])
        with self.assertRaises(RuntimeError):
            self.minute(package=85.)
        with self.assertRaises(RuntimeError):
            self.minute(free=2000)

    def test_fixed_registration_is_separate_from_an_adaptive_audit(self):
        run = pacing.isolated_device
        audit = "audit-"+"e"*32
        token = "fixed7:"+audit+":room-"+"d"*32
        probe = "probe-"+"c"*32
        cell = "fricshort"
        cmd = run.command(probe,"full",cell,token)
        meta = dict(proof=dict(probe=probe),ratio=7.,stage="full",cell=cell,command=cmd,
                    files=dict.fromkeys(run.sources(token,cell)),pacing=dict(fixed7=token))
        self.assertEqual(run.registration(meta),token)
        for bad in (dict(stage="grip"),dict(command=cmd[:-1]),dict(ratio=1.),dict(files={}),
                    dict(pacing=dict(audit=token)),dict(pacing=dict(fixed7=token,audit=audit)),
                    dict(pacing=dict(fixed7=audit)),dict(pacing=dict(fixed7=token[:-1]))):
            with self.assertRaises(RuntimeError):
                run.registration(dict(meta,**bad))
        for other in ("reachlong","lift44","short1","other"):
            with self.assertRaises(RuntimeError):
                run.command(probe,"full",other,token)
        with self.assertRaises(RuntimeError):
            pacing.admission(token,{})

    def test_only_a_full_receipt_can_accelerate(self):
        from unittest.mock import patch
        audit = "audit-"+"f"*32
        with patch.object(pacing,"_receipt",return_value={"audit":audit}) as validated:
            pacing.authorize(audit,{})
            validated.assert_called_once_with(audit,{},"full")

    def test_requested_pace_requires_full_stage_and_bound_source_set(self):
        run = pacing.isolated_device
        audit = "audit-"+"b"*32
        probe = "probe-"+"c"*32
        base = dict(proof=dict(probe=probe),ratio=7.,cell="long0",stage="full",
                    files=dict.fromkeys(run.SOURCES),command=run.command(probe,"full","long0"))
        self.assertIsNone(run.registration(base))
        selected = dict(base,pacing=dict(audit=audit),files=dict.fromkeys(run.sources(audit)),
                        command=run.command(probe,"full","long0",audit))
        self.assertEqual(run.registration(selected),audit)
        for edit in (dict(command=base["command"]),dict(ratio=3.),dict(files=base["files"]),
                     dict(stage="grip"),dict(pacing=dict(audit="audit-../invalid"))):
            with self.assertRaises(RuntimeError):
                run.registration(dict(selected,**edit))

    def test_markers_do_not_advance_after_a_failed_exchange(self):
        from unittest.mock import patch
        marks = []
        record = pacing.measured(lambda watch,tick,shell:tick != 47400,marks)
        with patch.object(pacing.time,"monotonic",side_effect=[55.,108.]):
            self.assertTrue(record(None,47201,None))
            self.assertFalse(record(None,47400,None))
            self.assertTrue(record(None,47600,None))
        self.assertEqual(marks,[[47200,55.],[47600,108.]])
        with self.assertRaises(RuntimeError):
            pacing.rates(marks,[])
