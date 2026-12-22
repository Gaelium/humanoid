"""Fast checks of the monitored executor: detectors, the supervisor's state machine on a
scripted plant, the disturbance draws, the outcome bookkeeping and one short real plant."""
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from robot import depth

from fable import recover


class FakeProgram:
    """Timed program with the attributes the supervisor reads from ``fable.program.Program``."""
    PLAN = (("Stand by", .2, ""), ("Approach", .4, ""), ("Park", .2, ""), ("Reach", .4, ""), ("Enter", .3, ""),
            ("Grip", 1., "a"), ("Lift", .5, "a"), ("Transfer", .5, "a"), ("Place", .5, "a"), ("Release", .3, ""),
            ("Withdraw", .3, ""), ("Settle", .2, ""))

    def __init__(self, effort=5.):
        self.names = [n for n, _, _ in self.PLAN]
        self.grips = [g for _, _, g in self.PLAN]
        t = np.cumsum([0.] + [d for _, d, _ in self.PLAN])
        self.path = SimpleNamespace(t=[round(float(x), 5) for x in t])
        self.duration = self.path.t[-1]
        self.gap, self.effort, self.reach = .060, effort, 1.
        stow, out = np.zeros((2, 6)), np.zeros((2, 6))
        out[0, 1] = .5
        self.segments = []
        for i, name in enumerate(self.names):
            q0 = stow if i <= 3 else out
            q1 = stow if i < 3 else out
            self.segments.append(SimpleNamespace(name=name, cart={}, q0=q0, q1=q1, t0=self.path.t[i],
                                                 t1=self.path.t[i + 1]))
        self.c = dict(room=dict(drive=.3))

    def index(self, t):
        return min(len(self.names) - 1, int(np.searchsorted(self.path.t, t, side="right")) - 1)

    def phase(self, t):
        return self.names[self.index(t)]

    def at(self, t):
        i = self.index(t)
        t0, t1 = self.path.t[i], self.path.t[i + 1]
        u = min(1., max(0., (t - t0) / (t1 - t0)))
        base = .3 * u if self.names[i] == "Approach" else (0. if i < 1 else .3)
        goals = np.zeros((2, 6))
        if i >= 3:
            goals[0, 1] = .5 * (u if self.names[i] == "Reach" else 1.)
        return self.names[i], goals, base, 0., self.grips[i]


class FakePlant:
    """Scripted physical side. ``width(attempt)`` is the opening at which closing jaws stop
    (0 = nothing between the pads); ``drop`` = (attempt, phase) at which the article is lost."""

    def __init__(self, width=lambda attempt: .034, drop=None, force=None, stuck=None):
        self.instrumented = True
        self.camera = SimpleNamespace(cam=depth.Camera((.002, -.235, 1.475), (.873, .074, .807)))
        self.stow = np.zeros((2, 6))
        self.i = self.attempt = 0
        self.width, self.drop, self.force, self.stuck = width, drop, force, stuck
        self.opening = .060
        self.lost = False
        self.calls = []
        self.phases = []

    def frame(self):
        return np.zeros((2, 2), np.uint16)

    def begin(self, plan):
        self.attempt += 1
        self.lost = False
        self.calls.append("begin")

    def gripping(self):
        self.calls.append("gripping")

    def abort(self, local, carried):
        self.calls.append(("abort", bool(carried)))

    def complete(self):
        self.calls.append("complete")

    def retreated(self, hand, arm):
        self.calls.append("retreated")

    def step(self, phase, goals, base, vel, closed, opening, effort, local=0.):
        self.i += 1
        self.phases.append(phase)
        if self.drop == (self.attempt, phase):
            self.lost = True
        if closed:
            stop = 0. if self.lost else self.width(self.attempt)
            self.opening = max(stop, self.opening - .0005)
        else:
            self.opening = min(opening, self.opening + .002)
        enc = np.asarray(goals, dtype=float).ravel().copy()
        if self.stuck and phase == self.stuck:
            enc[1] = 0.
        force = None
        if self.force is not None:
            force = np.array([self.force(self, phase, closed), 5.])
        return dict(enc=enc, gap=np.array([.5 * self.opening] * 2 + [.03, .03]), odo=float(base), odo_yaw=0., force=force)


ROOM = dict(item="block", x=.5, drive=.3, y=.1, z=.8, yaw=0., dims=[.04, .034, .05, .07])


def supervisor(plant, policy="watch", looks=None, **kw):
    """Executor on a scripted plant with a scripted estimator and planner."""
    looks = iter(looks) if looks is not None else None
    plans = []

    def fake_estimate(task, camera, image, sides=False):
        room = next(looks) if looks is not None else ROOM
        return (dict(room), {}) if room is not None else (None, "no_object")

    def fake_plan(case, room, options=None, squeeze=0., goal=None):
        plans.append(dict(squeeze=squeeze, goal=goal))
        prog = FakeProgram(effort=squeeze or 5.)
        return prog, dict(width=.034, force=prog.effort, plan_s=0., goal=([.9, .1, .8], 0.), duration=prog.duration)

    ex = recover.Executor(plant, dict(task="block"), policy=policy, source="stale", wait=10, **kw)
    with mock.patch.object(recover, "estimate", fake_estimate), mock.patch.object(recover, "make_plan", fake_plan), \
            mock.patch.object(recover, "plant_tcp", lambda plant, arm: np.zeros(3)):
        ex.run()
    return ex, plans


class Detectors(unittest.TestCase):
    def test_narrow_limit_is_the_inherited_rule(self):
        self.assertAlmostEqual(recover.narrow_limit(.034), .030)
        self.assertAlmostEqual(recover.narrow_limit(.100), .093)

    def test_registered_camera_moves_the_cloud_by_the_odometry(self):
        cam = depth.Camera((.002, -.235, 1.475), (.873, .074, .807))
        image = np.full((cam.height, cam.width), 900, np.uint16)
        delta = recover.registered(cam, .25).cloud(image) - cam.cloud(image)
        self.assertTrue(np.allclose(delta, [.25, 0., 0.], atol=1e-12))

    def test_moved_uses_position_height_and_heading_of_long_articles(self):
        P = recover.DEFAULTS
        self.assertEqual(recover.moved(ROOM, dict(ROOM, y=.1 + .5 * P["shift_xy"]), P)[0], [])
        self.assertEqual(recover.moved(ROOM, dict(ROOM, y=.1 + 2. * P["shift_xy"]), P)[0], ["xy"])
        self.assertEqual(recover.moved(ROOM, dict(ROOM, x=.52, drive=.28), P)[0], [])      # same world place
        self.assertEqual(recover.moved(ROOM, dict(ROOM, yaw=2. * P["shift_yaw"]), P)[0], ["yaw"])
        self.assertEqual(recover.moved(dict(ROOM, item="cup"), dict(ROOM, item="cup", yaw=1.), P)[0], [])
        self.assertEqual(recover.moved(ROOM, dict(ROOM, z=.8 + 2. * P["shift_z"]), P)[0], ["z"])

    def test_track_tolerates_lag_and_flags_a_blocked_joint_and_a_blocked_base(self):
        P = dict(recover.DEFAULTS)
        w = np.array([1., .9, .53, .19, .19, .1])
        track, hits = recover.Track(P, w), []
        path = [np.full(12, .002 * k) for k in range(200)]
        for k, goal in enumerate(path):
            track.command(goal, .001 * k)
            hits.append(track.read(path[max(0, k - 12)], .001 * max(0, k - 12)))   # 12 ticks behind
        self.assertEqual(set(hits), {None})
        self.assertLess(track.peak, 1e-9)
        blocked = recover.Track(P, w)
        for k, goal in enumerate(path):
            blocked.command(goal, 0.)
            hit = blocked.read(path[min(k, 20)], 0.)                                # stops at tick 20
            if hit:
                break
        self.assertEqual(hit, "arm")
        self.assertLess(k, 20 + P["track_lag"] + 40)
        base = recover.Track(P, w)
        for k in range(300):
            base.command(np.zeros(12), .001 * k)
            hit = base.read(np.zeros(12), .001 * min(k, 30))
            if hit:
                break
        self.assertEqual(hit, "base")

    def test_wrist_force_channel_is_seeded_and_filters_to_the_load(self):
        raw = np.array([[0., 0., -6.], [3., 4., 0.]])
        a, b = recover.WristForce(5), recover.WristForce(5)
        out = [(a.read(raw), b.read(raw)) for _ in range(400)][-1]
        self.assertTrue(np.array_equal(out[0], out[1]))
        self.assertTrue(np.allclose(out[0], [6., 5.], atol=.25))
        self.assertIsNone(recover.WristForce(5).read(raw))


class Supervisor(unittest.TestCase):
    def test_clean_run_claims_completion_without_alarm(self):
        plant = FakePlant()
        ex, plans = supervisor(plant)
        self.assertTrue(ex.claimed)
        self.assertIsNone(ex.declared)
        self.assertEqual([e["kind"] for e in ex.log if e["what"] == "alarm"], [])
        self.assertEqual(plant.calls, ["begin", "gripping", "complete"])
        self.assertEqual(ex.looks, 2)                       # first frame and the commit look
        self.assertIn("Look", plant.phases)

    def test_missed_grasps_stop_closing_retreat_and_end_in_a_declared_failure(self):
        plant = FakePlant(width=lambda attempt: 0.)
        ex, plans = supervisor(plant)
        self.assertFalse(ex.claimed)
        self.assertEqual(ex.declared, "retries")
        self.assertEqual([e["kind"] for e in ex.log if e["what"] == "alarm"], ["grip/narrow"] * 3)
        self.assertEqual(plant.attempt, 1 + recover.DEFAULTS["retries"])
        self.assertEqual(plant.calls.count(("abort", False)), 3)
        self.assertEqual(plant.calls.count("retreated"), 3)
        # The jaws were stopped above the fully closed position every time (pads never met).
        self.assertGreater(min(e["gap_mm"] for e in ex.log if e["what"] == "alarm"), 25.)
        self.assertIn("Back out", plant.phases)
        self.assertEqual(plant.phases[-1], "Check again")

    def test_article_gone_after_a_miss_is_declared_absent(self):
        plant = FakePlant(width=lambda attempt: 0.)
        ex, _ = supervisor(plant, looks=[ROOM, ROOM, None])
        self.assertEqual(ex.declared, "absent")
        self.assertEqual(plant.attempt, 1)

    def test_recovery_after_one_miss(self):
        plant = FakePlant(width=lambda attempt: 0. if attempt == 1 else .034)
        ex, plans = supervisor(plant)
        self.assertTrue(ex.claimed)
        self.assertEqual(plant.attempt, 2)
        self.assertEqual(plans[1]["squeeze"], 0.)           # a miss does not raise the jaw force
        self.assertIsNone(plans[1]["goal"])                 # and the goal follows the new look

    def test_loss_in_the_carry_raises_the_jaw_force_and_keeps_the_goal(self):
        plant = FakePlant(drop=(1, "Transfer"))
        ex, plans = supervisor(plant)
        self.assertTrue(ex.claimed)
        self.assertEqual([e["kind"] for e in ex.log if e["what"] == "alarm"], ["carry/gap"])
        self.assertIn(("abort", True), plant.calls)
        self.assertEqual(plans[1]["squeeze"], 10.)
        self.assertEqual(plans[1]["goal"], ([.9, .1, .8], 0.))

    def test_commit_look_replans_when_the_article_moved_and_declares_when_it_is_gone(self):
        there = dict(ROOM, y=.16)
        plant = FakePlant()
        ex, plans = supervisor(plant, looks=[ROOM, there, there])
        self.assertTrue(ex.claimed)
        self.assertEqual(len(plans), 2)
        self.assertEqual(plant.calls[:3], ["begin", ("abort", False), "begin"])
        self.assertNotIn("gripping", plant.calls[:2])       # nothing was touched before the re-plan
        plant = FakePlant()
        ex, _ = supervisor(plant, looks=[ROOM, None, None])
        self.assertEqual(ex.declared, "absent")
        self.assertNotIn("gripping", plant.calls)

    def test_blind_commit_look_continues_when_the_start_view_agrees(self):
        plant = FakePlant()
        ex, plans = supervisor(plant, looks=[ROOM, None, ROOM])
        self.assertTrue(ex.claimed)
        self.assertEqual(len(plans), 1)
        self.assertEqual(plant.attempt, 2)

    def test_open_policy_reacts_to_nothing(self):
        plant = FakePlant(width=lambda attempt: 0.)
        ex, _ = supervisor(plant, policy="open")
        self.assertTrue(ex.claimed)
        self.assertEqual(ex.looks, 1)
        self.assertNotIn("Look", plant.phases)

    def test_inherited_retry_rule_allows_one_new_attempt(self):
        plant = FakePlant(width=lambda attempt: 0.)
        ex, _ = supervisor(plant, policy="retry")
        self.assertEqual(ex.declared, "grip_warning")
        self.assertEqual(plant.attempt, 2)
        self.assertNotIn("Look", plant.phases)

    def test_obstruction_in_the_transit_backs_out_once_and_declares(self):
        plant = FakePlant(stuck="Reach")
        ex, plans = supervisor(plant, params=dict(track=.05, track_lag=10))
        self.assertEqual([e["kind"] for e in ex.log if e["what"] == "alarm"], ["track"])
        self.assertEqual(ex.declared, "obstructed")
        self.assertEqual(len(plans), 1)                     # the same motion is not tried again
        self.assertIn("unload", [e["what"] for e in ex.log])
        self.assertEqual(plant.phases[-1], "Check again")

    def test_obstruction_while_entering_is_answered_with_a_new_look(self):
        plant = FakePlant(stuck="Enter")
        ex, plans = supervisor(plant, params=dict(track=.05, track_lag=10))
        kinds = [e["kind"] for e in ex.log if e["what"] == "alarm"]
        self.assertEqual(kinds[0], "track")
        self.assertGreater(len(plans), 1)
        self.assertFalse(ex.claimed)

    def test_wide_closing_is_a_grasp_alarm_not_an_aborted_carry(self):
        plant = FakePlant(width=lambda attempt: .045 if attempt == 1 else .034)
        ex, plans = supervisor(plant)
        self.assertEqual([e["kind"] for e in ex.log if e["what"] == "alarm"], ["grip/wide"])
        self.assertIn(("abort", False), plant.calls)
        self.assertTrue(ex.claimed)

    def test_effort_alarms_act_only_under_watchF(self):
        def force(plant, phase, closed):
            return 5.                                        # no weight ever appears on the wrist
        ex, _ = supervisor(FakePlant(force=force), policy="watch")
        self.assertTrue(ex.claimed)
        self.assertEqual([s["kind"] for s in ex.shadow], ["weigh"])
        ex, _ = supervisor(FakePlant(force=force), policy="watchF")
        self.assertEqual([e["kind"] for e in ex.log if e["what"] == "alarm"], ["weigh"] * 3)
        self.assertEqual(ex.declared, "retries")

        def held(plant, phase, closed):
            return 5. + (1. if phase in ("Lift", "Transfer", "Place") else 0.)
        ex, _ = supervisor(FakePlant(force=held), policy="watchF")
        self.assertTrue(ex.claimed)
        self.assertEqual(ex.shadow, [])


class Requests(unittest.TestCase):
    def test_g9_conditions_are_the_nine_frozen_ones(self):
        reqs = recover.g9_requests()
        self.assertEqual(len(reqs), 9)
        self.assertEqual({r["seed"] for r in reqs}, {71203})
        self.assertEqual({(r["task"], r["kind"]) for r in reqs},
                         {(t, k) for t in ("block", "spoon", "cup") for k in ("still", "early", "late")})
        _, events, _ = recover.g9_condition(dict(kind="late"), {})
        self.assertEqual(events, [dict(kind="push", at=446, ticks=24, accel=[0., -8.6, 0.])])
        self.assertEqual(recover.g9_condition(dict(kind="still"), {})[1], [])

    def test_generated_sets_do_not_share_seeds(self):
        tune = {r["seed"] for r in recover.generated_requests("tune", 9)}
        ev = {r["seed"] for r in recover.generated_requests("eval", 9)}
        self.assertEqual(len(tune), 36)
        self.assertFalse(tune & ev)
        self.assertEqual({r["task"] for r in recover.generated_requests("eval", 2)}, set(recover.TASKS))

    def test_conditions_are_drawn_from_seed_and_kind_only(self):
        case = dict(task="cup", seed=930500)
        world = dict(mu=.6, dims=[.07, .07, .11, .19])
        for kind in recover.KINDS:
            a, b = recover.condition(case, kind, world), recover.condition(case, kind, world)
            self.assertEqual(recover.g7.plain(a), recover.g7.plain(b))
        w, events, detail = recover.condition(case, "slick", world)
        self.assertEqual(events, [])
        self.assertLess(w["mu"], .5 * world["mu"])
        self.assertLess(2. * w["mu"] * 9., world["dims"][3] * 9.81)         # slips at the default 9 N
        self.assertGreater(2. * w["mu"] * 22., world["dims"][3] * 9.81)     # holds at 22 N
        self.assertEqual(world["mu"], .6)
        _, events, _ = recover.condition(case, "push_wait", world)
        self.assertEqual((events[0]["kind"], events[0]["ticks"]), ("push", 24))
        self.assertLess(events[0]["at"] + 24 + recover.Plant.SETTLE, 400)   # settled before motion starts
        self.assertEqual(recover.condition(case, "none", world)[1], [])


class Bookkeeping(unittest.TestCase):
    def row(self, index, kind, name, claimed, placed, reacted=False, **kw):
        mode, source, policy = recover.G9_POLICIES[name]
        return dict(set="eval", index=index, kind=kind, mode=mode, source=source, policy=policy, claimed=claimed,
                    placed=placed, delivered=placed, strict=placed and not reacted, reacted=reacted, sim_s=20. +
                    10. * reacted, declared=None if claimed else "absent", alarms=["grip/narrow"] if reacted else [],
                    strict_events=[], retries=int(reacted), **kw)

    def test_outcome_labels(self):
        self.assertEqual(recover.outcome(dict(claimed=True, placed=True)), "completed")
        self.assertEqual(recover.outcome(dict(claimed=True, placed=False)), "silent")
        self.assertEqual(recover.outcome(dict(claimed=False, placed=False)), "declared")

    def test_summary_pairs_the_monitored_policy_with_the_open_loop_control(self):
        rows = []
        for i in range(4):
            rows.append(self.row(i, "push_wait", "stale", True, i == 0))                 # control: 1 placed, 3 silent
            rows.append(self.row(i, "push_wait", "watch", i < 3, i < 3, reacted=i > 0))  # 3 placed, 1 declared
        s = recover.summarize(rows)
        self.assertEqual(s["cells"]["stale/push_wait"]["silent"]["k"], 3)
        self.assertEqual(s["cells"]["watch/push_wait"]["declared"]["k"], 1)
        self.assertEqual(s["cells"]["watch/push_wait"]["silent"]["k"], 0)
        p = s["paired"]["watch/push_wait"]
        self.assertEqual((p["n"], p["control_placed"], p["placed"], p["gain"], p["loss"]), (4, 1, 3, 2, 0))
        self.assertEqual((p["detection_when_control_fails"]["k"], p["detection_when_control_fails"]["n"]), (3, 3))
        self.assertEqual(p["recovered_when_control_fails"]["k"], 2)
        self.assertAlmostEqual(p["added_s"], 10.)
        lo, hi = s["cells"]["watch/push_wait"]["placed"]["wilson95"]
        self.assertTrue(lo < .75 < hi)

    def test_false_alarms_are_reactions_where_the_control_passes_every_gate(self):
        rows = []
        for i in range(5):
            rows.append(self.row(i, "none", "stale", True, i < 4))                      # control strict on 4
            rows.append(self.row(i, "none", "watch", True, True, reacted=i in (0, 4)))  # reacts on 0 (false) and 4 (true)
        p = recover.summarize(rows)["paired"]["watch/none"]
        self.assertEqual((p["reaction_when_control_strict"]["k"], p["reaction_when_control_strict"]["n"]), (1, 4))
        self.assertEqual((p["reaction_when_control_not_strict"]["k"], p["reaction_when_control_not_strict"]["n"]), (1, 1))
        self.assertEqual((p["strict_gain"], p["strict_loss"]), (0, 1))

    def test_effort_policy_reuses_watch_sessions_without_an_effort_alarm(self):
        quiet = self.row(0, "push_reach", "watch", True, True, shadow=[], run="b-eval-000-push_reach-watch-A")
        loud = self.row(1, "push_reach", "watch", False, False, shadow=[dict(kind="bump")], run="b-eval-001-push_reach-watch-A")
        acted = self.row(1, "push_reach", "watchF", True, True, shadow=[], run="b-eval-001-push_reach-watchF-A")
        rows = recover.with_effort([quiet, loud, acted])
        made = [r for r in rows if r["policy"] == "watchF"]
        self.assertEqual(len(made), 2)
        self.assertEqual([r.get("copied_from") for r in made if r["index"] == 0], ["b-eval-000-push_reach-watch-A"])
        with self.assertRaises(ValueError):
            recover.with_effort([quiet, loud, dict(acted, index=2)])   # an effort alarm without its watchF session


class RealPlant(unittest.TestCase):
    def test_plant_matches_the_frozen_start_and_delivers_only_delayed_signals(self):
        case = next(c for c in recover.g9_requests() if c["task"] == "block" and c["kind"] == "early")
        world = dict(recover.view.environment(case), neighbors=[])
        c = recover.settings(dict(case, mode="A"), world)
        c.update(mode="A", seed=case["seed"])
        plant = recover.Plant(c, world, [dict(kind="push", at=4, ticks=24, accel=[0., -8.6, 0.])])
        # Same initial state as the frozen G9 rows (evidence/recovery.csv, column start).
        self.assertEqual(plant.stats["initial_sha256"],
                         "4314bd1906280127cd38b089445e878feec21c343d40ac8c950615ed26e9a9e7")
        d, report = recover.estimate("block", plant.camera.cam, plant.frame())
        self.assertIsNotNone(d)
        truth = plant.pose_room()
        self.assertLess(recover.shift_between(truth, d)[0], .006)
        seen = [plant.step("Observe", plant.stow, 0., 0., "", .092, 0.) for _ in range(40)]
        self.assertEqual([s is None for s in seen[:5]], [True, True, True, True, False])   # 20 ms link
        self.assertEqual(set(seen[-1]), {"enc", "gap", "odo", "odo_yaw", "force"})
        self.assertEqual(seen[-1]["enc"].shape, (12,))
        self.assertAlmostEqual(float(seen[-1]["gap"][0] + seen[-1]["gap"][1]), .092, places=3)
        self.assertGreater(abs(plant.item.xpos[1] - plant.first[1]), .003)                 # the push acted
        self.assertTrue(np.all(np.abs(seen[-1]["enc"] - plant.stow.ravel()) < .01))


if __name__ == "__main__":
    unittest.main()
