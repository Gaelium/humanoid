"""Test read-only maintenance detection without contacting system services."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from cx import cool, heat_service as report


class Maintenance(TestCase):
    def test_defer_only_when_populated(self):
        with TemporaryDirectory() as folder, patch.object(cool.Maintenance,"root",Path(folder)):
            monitor = cool.Maintenance()
            monitor.path = Path(folder)/"absent"
            cool.Maintenance.preflight()
            for name in cool.Maintenance.transient:
                events = Path(folder)/(name+".service")/"cgroup.events"
                events.parent.mkdir()
                events.write_text("populated 1\nfrozen 0\n")
                self.assertEqual(monitor.running(),[name])
                self.assertRaises(RuntimeError,cool.Maintenance.preflight)
                with patch("sys.stderr"):
                    self.assertTrue(monitor.busy(monitor.next))
                events.write_text("populated 0\nfrozen 0\n")
                self.assertFalse(monitor.busy(monitor.next))
                cool.Maintenance.preflight()

    def test_bound_intervals_and_count_by_sibling(self):
        row = dict(t0=0.,t1=.001,t2=.2,t3=.201,lanes={"10":[1,15,1,0],"11":[0,3,0,1],
                   "28":[1,1,1,0]},ticks=[("code",1,3),("other",2,8)])
        self.assertEqual(report.section([row],.01,.22,100)["intervals"],0)
        result = report.section([row],0.,.22,100)
        self.assertEqual(result["core20_nice_s"],.18)
        self.assertEqual(result["nice_s"],.19)
        self.assertEqual(result["editor_group_s"],.03)
        self.assertEqual(result["core20_s"],{"user":.01,"system":.01,"irq":.01})

    def test_no_assumption_of_suspension(self):
        head = dict(cores={"10":20,"11":20,"28":44},hz=100)
        row = dict(t0=0.,t1=.001,t2=.2,t3=.201)
        with self.assertRaisesRegex(ValueError,"rest interval"):
            report.assess(head,[row],[(report.T0-.01,60.,"run"),(report.T0+.1,92.,"rest")])
