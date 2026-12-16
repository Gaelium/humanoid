"""Check the live adapter against the existing independent supervisor without starting a job."""
from io import BytesIO, StringIO
import signal
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from cx import adaptive as a, adaptive_live as live, adaptive_meter as m, cool, device


class Trial(TestCase):
    def test_qualification_tape_control(self):
        for name in ("cup","drawer"):
            ref = live.reference(name)
            self.assertGreater(ref["frames"],200)
            self.assertEqual(ref["credit"],1)
        with self.assertRaises(ValueError):
            live.reference("unregistered")

    def test_15_minute_recovery_then_single_sample_fallback(self):
        stream = m.Stream(a.REPORT.read_bytes())
        def step(t,temp=51.):
            stream.accept(t,temp,60.,.7,False)
        for i in range(15):
            for j in range(1001):
                step(1.+i*60.25+j*.06)
        self.assertEqual([r for _,r in stream.changes],[5,3,2])
        self.assertEqual(len(stream.windows),15)
        step(stream.last+.06,85.)
        self.assertEqual(stream.ratio,7)
        verdict = stream.complete()
        self.assertTrue(verdict["high_after_recovery"])
        self.assertEqual(verdict["peak_C"],85.)
        self.assertFalse(verdict["permanent_veto"])

    def test_hold_cannot_count_as_work(self):
        s = m.Stream(a.REPORT.read_bytes())
        for j in range(1001):
            s.accept(1.+j*.06,50.,52.,.1,True)
        self.assertEqual(s.windows[0]["grade"],"cool")
        self.assertEqual(s.windows[0]["streak"],0)
        self.assertEqual(s.total,0.)

    def test_native_stream_and_binary_readback_agree(self):
        buf = BytesIO()
        receipt = a.REPORT.read_bytes()
        sensor = Mock()
        sensor.read_text.return_value = "52000"
        with patch.object(m.heat_probe,"topology",return_value=({28:10},{10:sensor})):
            live_meter = m.Meter(receipt,buf)
        self.assertEqual(live_meter.temperature(),52.)
        sensor.read_text.return_value = "94000"
        with self.assertRaises(RuntimeError):
            live_meter.temperature()
        for i in range(1200):
            t = 10.+i*.06
            load = SimpleNamespace(last=t,previous={0:(i,0),28:(5*i,0)})
            live_meter.observe(t,50.,53.,bool(i%6),load)
        self.assertEqual(live_meter.complete(),m.reconstruct(receipt,buf.getvalue()))
        self.assertAlmostEqual(live_meter.off,1./(.06*m.heat_probe.HZ))
        with self.assertRaises(ValueError):
            m.reconstruct(receipt,buf.getvalue()[:-1])
        with self.assertRaises(ValueError):
            live_meter.accept(500.,51.,52.,.7,False)

    def test_inherited_temperature_and_counter_abort_after_recovery(self):
        self.assertEqual((cool.START,cool.WARM,cool.STOP,cool.ABORT),(65.,70.,76.,94.))
        self.assertEqual((device.FREE,device.MAX_GPU),(1332,85))
        for condition in ("temp","throttle","sensor"):
            proc,control,load = Mock(),Mock(),Mock()
            proc.poll.return_value = None
            proc.wait.return_value = 0
            if condition=="throttle":
                control.check.side_effect = RuntimeError("hardware throttle")
            fake = Mock(ratio=2)
            fake.temperature.return_value = 55.
            if condition=="sensor":
                fake.temperature.side_effect = RuntimeError("unavailable")
            with patch.object(cool.sys,"stderr",StringIO()), \
                 patch.object(cool.thermal,"read",return_value=94. if condition=="temp" else 51.), \
                 patch.object(cool.thermal,"notify") as notify, self.assertRaises(RuntimeError):
                cool.supervise(proc,[],StringIO(),light=True,counters=control,load=load,meter=fake)
            self.assertEqual([x.args[1] for x in notify.call_args_list],[signal.SIGTERM,signal.SIGCONT])
            fake.observe.assert_not_called()

    def test_speed_uses_whole_actions_at_both_endpoints_only(self):
        info = dict(start=1.,end=200.,steps=[(25.,5),(47.,3),(65.,2)],
                    high_after_recovery=False,permanent_veto=False)
        rows = [dict(case=k,start=2.+10*i,end=2.+10*i+(9 if i<6 else 6),
                     wall_s=9. if i<6 else 6.,cpu_s=1.) for i,k in enumerate(m.ORDER)]
        result = m.compare(info,rows)
        self.assertEqual(result["counts"],{"7":2,"5":1,"3":1,"2":7,"mixed":3})
        self.assertTrue(result["passed"])
        self.assertEqual(result["speedup"],1.5)
        self.assertEqual(result["total_action_s"],6*9.+8*6.)
        for change in (dict(high_after_recovery=True),dict(permanent_veto=True),dict(steps=[])):
            self.assertFalse(m.compare(dict(info,**change),rows)["passed"])
        slower = [dict(row,end=row["start"]+9.,wall_s=9.) for row in rows]
        self.assertTrue(m.compare(info,slower)["veto"]["slow"])
        with self.assertRaises(ValueError):
            m.compare(info,rows[:-1])
