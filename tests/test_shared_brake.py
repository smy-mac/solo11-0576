"""Tests for the shared integer-tier brake (``shared_brake``) feature.

Covers the four required areas:

1. the drive report that only the first brake tick can survive is rejected
   at version/tick zero with the ledger and state untouched;
2. after a booked drive, manual trip -> deterministic car-first table ->
   reopen / idempotent replay -> remaining advances -> marker reindex ->
   probe/reset;
3. lowering ``V`` makes the first drive tick start the same braking flow
   directly via the original overspeed protection;
4. legacy joint scenes without ``shared_brake`` still use the seed ``b``
   formula, and the public worksheet/demo baseline stays green.

The chosen deterministic principle is documented in
:mod:`twinlift.shared_brake`: car-first (轿体优先) -- among feasible
tables the car gets the largest useful tier count each tick, giving the
narrative table ``[[2, 0], [0, 2]]`` for the symmetric state
``x=(3,3), v=(-2,-2)`` with budget 2 and final positions ``(3,1)``.
"""
import io
import json
import re
import unittest
from contextlib import redirect_stdout
from fractions import Fraction as Q
from pathlib import Path
from tempfile import TemporaryDirectory

from twinlift import demo, inputs, recheck, shared_brake, store
from twinlift.__main__ import main


def joint_seed(scene, **changes):
    """Build a joint seed document with the narrative's default values."""
    seed = dict(B=10, H=10, L=1, F=2, V=3, b=1, r=1,
                eC=4, eW=4, xC=5, xW=5, mC=2, mW=2, shared_brake=2)
    seed.update(changes)
    return dict(scene=scene, mode='joint', rule_version=1, seed=seed)


def event(scene, key, version, tick, op='step', **data):
    return dict(scene=scene, key=key, expected_version=version,
                expected_tick=tick, **data)


def brute_force_exists(x_c, v_c, x_w, v_w, b_c, b_w, budget, max_ticks=6):
    """Independent completeness oracle: enumerate every legal table."""
    x_c, v_c = Q(x_c), Q(v_c)
    x_w, v_w = Q(x_w), Q(v_w)
    b_c, b_w = Q(b_c), Q(b_w)

    def walk(xc, vc, xw, vw, left):
        if vc == 0 and vw == 0:
            return True
        if left == 0:
            return False
        rows = shared_brake.allocation_rows(vc, vw, budget)
        for kc, kw in rows:
            nvc = shared_brake.decelerate(vc, kc)
            nvw = shared_brake.decelerate(vw, kw)
            nxc, nxw = xc + nvc, xw + nvw
            if not (0 < nxc < b_c and 0 < nxw < b_w):
                continue
            if walk(nxc, nvc, nxw, nvw, left - 1):
                return True
        return False

    return walk(x_c, v_c, x_w, v_w, max_ticks)


class SolverTests(unittest.TestCase):
    def test_narrative_reject_state_has_no_table_with_budget_one(self):
        # First worked example: both at 9/2 with v=-2 after the drive.
        plan = shared_brake.solve_plan(Q('9/2') - 2, -2,
                                       Q('9/2') - 2, -2, 10, 10, 1)
        self.assertIsNone(plan)
        self.assertFalse(brute_force_exists(Q('5/2'), -2, Q('5/2'), -2, 10, 10, 1))

    def test_car_first_plan_for_symmetric_budget_two_state(self):
        plan = shared_brake.solve_plan(3, -2, 3, -2, 10, 10, 2)
        # Car gets both tiers on tick one and stops at x=3; the
        # counterweight then gets both tiers and stops at x=1.
        self.assertEqual(plan, [[2, 0], [0, 2]])
        trajectory = shared_brake.verify_plan(3, -2, 3, -2, 10, 10, 2, plan)
        self.assertEqual([t['allocation'] for t in trajectory],
                         [{'C': 2, 'W': 0}, {'C': 0, 'W': 2}])
        self.assertEqual(trajectory[0]['sides']['C']['x'], 3)
        self.assertEqual(trajectory[0]['sides']['W']['x'], 1)
        self.assertEqual(trajectory[1]['sides']['W']['x'], 1)

    def test_balanced_alternative_is_feasible_but_ends_at_2_2(self):
        # The other valid arrangement described in the task: one tier per
        # side per tick.  It ends at (2,2), so markers aC=3,aW=1 do not
        # satisfy anchor <= position for the car.
        balanced = [[1, 1], [1, 1]]
        trajectory = shared_brake.verify_plan(3, -2, 3, -2, 10, 10, 2, balanced)
        self.assertEqual(trajectory[-1]['sides']['C']['x'], 2)
        self.assertEqual(trajectory[-1]['sides']['W']['x'], 2)
        self.assertEqual(trajectory[-1]['sides']['C']['v'], 0)
        self.assertEqual(trajectory[-1]['sides']['W']['v'], 0)
        anchors = {'C': 3, 'W': 1}
        final = {'C': 2, 'W': 2}
        self.assertFalse(all(0 <= anchors[s] <= final[s] for s in 'CW'))

    def test_solver_is_complete_against_independent_enumeration(self):
        cases = [
            (Q('5/2'), -2, Q('5/2'), -2, 10, 10, 1),   # the rejection case
            (3, -2, 3, -2, 10, 10, 2),                  # car-first narrative
            (2, -1, 4, -3, 8, 12, 2),
            (Q('7/2'), Q('-3/2'), Q('15/4'), -2, 10, 10, 3),
            (1, -1, 1, -1, 10, 10, 1),                  # one metre margin
            (5, 3, 6, -4, 10, 12, 4),                   # mixed directions
        ]
        for args in cases:
            plan = shared_brake.solve_plan(*args)
            exists = brute_force_exists(*args)
            self.assertEqual(plan is not None, exists, f'completeness mismatch: {args}')
            if plan is not None:
                shared_brake.verify_plan(*args[:6], args[6], plan)
                self.assertLessEqual(len(plan), shared_brake.MAX_TICKS)

    def test_table_ending_on_boundary_is_invalid(self):
        # Car at x=1 with v=-2: zero tiers walks to -1; one tier leaves
        # post-speed -1 and lands exactly at x=0 (the upper hard stop),
        # which is not strictly interior and cannot count as a stop.
        self.assertIsNone(shared_brake.solve_plan(1, -2, 50, 0, 10, 100, 1))
        # The same geometry with budget 2 can give the car both tiers,
        # stopping it in place at x=1.
        plan = shared_brake.solve_plan(1, -2, 50, 0, 10, 100, 2)
        self.assertEqual(plan, [[2, 0]])
        shared_brake.verify_plan(1, -2, 50, 0, 10, 100, 2, plan)

    def test_six_tick_limit_is_enforced(self):
        # Huge speeds and generous strokes: stopping needs far more than
        # six shared ticks even at budget 4.
        self.assertIsNone(
            shared_brake.solve_plan(1000, -100, 1000, -100, 100000, 100000, 4))

    def test_budget_validation(self):
        for value in (1, 2, 3, 4):
            self.assertTrue(shared_brake.valid_budget(value))
        for value in (0, 5, 1.0, '2', True, False, None):
            self.assertFalse(shared_brake.valid_budget(value))


class SharedBrakeServiceTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'bench.sqlite'
        store.initialize(self.path)

    def create_scene(self, scene='shared', **changes):
        seed = joint_seed(scene, **changes)
        store.create(self.path, seed)
        return seed

    def show(self, scene='shared'):
        return store.show(self.path, scene)

    def write(self, obj, op='step'):
        return store.write(self.path, op, obj)

    def assertRejected(self, error, obj, op='step'):
        with self.assertRaises(inputs.Rejected) as caught:
            self.write(obj, op)
        self.assertEqual(caught.exception.result['error'], error)
        return caught.exception.result

    def test_first_example_drive_rejected_at_version_zero(self):
        self.create_scene('reject', xC='9/2', xW='9/2', shared_brake=1)
        before = self.show('reject')
        bad = event('reject', 'drive-zero', 0, 0, u=0, q=0)
        failure = self.assertRejected('RULE', bad)
        self.assertIn('no six-tick', failure['blocker'])
        self.assertEqual(failure['version'], 0)
        # Rollback: no event, version/tick and the whole snapshot unchanged.
        after = self.show('reject')
        self.assertEqual(after['version'], 0)
        self.assertEqual(after['tick'], 0)
        self.assertEqual(after['events'], [])
        self.assertEqual(after, before)

    def test_car_first_parking_reopen_replay_reindex_probe_reset(self):
        self.create_scene('demo')
        # First drive report: candidates (3,-2) both, extensions become 2.
        first = self.write(event('demo', 'drive-1', 0, 0, u=0, q=0))
        self.assertEqual(first['version'], 1)
        self.assertEqual(first['tick'], 1)
        self.assertEqual(first['result']['status'], 'RUNNING')
        self.assertEqual(first['result']['frames']['C']['actual'], dict(x=3, v=-2))
        self.assertEqual(first['result']['frames']['W']['actual'], dict(x=3, v=-2))
        self.assertEqual(first['result']['rope']['extension'], {'C': 2, 'W': 2})
        self.assertNotIn('shared_brake', first['result'])

        # Second identical report drives the car candidate exactly to 0:
        # rejected as outside the strict stroke, first booking preserved.
        second = event('demo', 'drive-2', 1, 1, u=0, q=0)
        failure = self.assertRejected('RULE', second)
        self.assertIn('strictly inside', failure['blocker'])
        snapshot = self.show('demo')
        self.assertEqual((snapshot['version'], snapshot['tick']), (1, 1))
        self.assertEqual({s: (b['x'], b['v']) for s, b in snapshot['state']['bodies'].items()},
                         {'C': (3, -2), 'W': (3, -2)})
        self.assertEqual({s: seg['extension'] for s, seg in snapshot['state']['segments'].items()},
                         {'C': 2, 'W': 2})

        # Manual trip from the booked first-drive state selects the table.
        trip = self.write(event('demo', 'trip-1', 1, 1, op='trip'), 'trip')
        self.assertEqual(trip['version'], 2)
        self.assertEqual(trip['tick'], 1)  # trip is not a physical tick
        self.assertEqual(trip['result']['status'], 'BRAKING')
        self.assertEqual(trip['result']['generation'], 1)
        self.assertEqual(trip['result']['shared_brake']['schedule'], [[2, 0], [0, 2]])

        # First brake tick redeems row one: both tiers to the car.
        adv1 = event('demo', 'adv-1', 2, 1, op='advance')
        one = self.write(adv1, 'advance')
        self.assertEqual((one['version'], one['tick']), (3, 2))
        self.assertEqual(one['result']['status'], 'BRAKING')
        self.assertEqual(one['result']['frames']['C']['actual'], dict(x=3, v=0))
        self.assertEqual(one['result']['frames']['W']['actual'], dict(x=1, v=-2))
        self.assertEqual(one['result']['rope']['extension'], {'C': 2, 'W': 0})
        self.assertEqual(one['result']['shared_brake']['allocation'], {'C': 2, 'W': 0})
        self.assertEqual(one['result']['shared_brake']['next'], 1)

        # Reopen the database through a fresh read session, then resubmit
        # the already committed brake message: the old receipt is returned
        # and no extra tick/row is redeemed.
        with store.session(self.path, readonly=True) as db:
            self.assertEqual(db.execute('SELECT COUNT(*) FROM event').fetchone()[0], 3)
        replayed = self.write(dict(adv1), 'advance')
        self.assertEqual(replayed, one)
        reopened = self.show('demo')
        self.assertEqual((reopened['version'], reopened['tick']), (3, 2))
        plan_state = reopened['state']['joint']['shared_plan']
        self.assertEqual(plan_state['next'], 1)
        self.assertEqual([[int(k) for k in row] for row in plan_state['schedule']],
                         [[2, 0], [0, 2]])

        # Second brake tick: both tiers to the counterweight; HELD at (3,1).
        two = self.write(event('demo', 'adv-2', 3, 2, op='advance'), 'advance')
        self.assertEqual((two['version'], two['tick']), (4, 3))
        self.assertEqual(two['result']['status'], 'HELD')
        self.assertEqual(two['result']['generation'], 1)
        self.assertEqual(two['result']['frames']['C']['actual'], dict(x=3, v=0))
        self.assertEqual(two['result']['frames']['W']['actual'], dict(x=1, v=0))
        self.assertEqual(two['result']['rope']['extension'], {'C': 2, 'W': 0})
        self.assertEqual(two['result']['shared_brake']['allocation'], {'C': 0, 'W': 2})
        final_state = self.show('demo')['state']
        self.assertEqual({s: (b['x'], b['v']) for s, b in final_state['bodies'].items()},
                         {'C': (3, 0), 'W': (1, 0)})
        self.assertEqual({s: seg['extension'] for s, seg in final_state['segments'].items()},
                         {'C': 2, 'W': 0})
        self.assertEqual(final_state['joint']['status'], 'HELD')
        self.assertEqual(final_state['joint']['shared_plan']['next'], 2)

        # show exposes the actual tier counts per brake event.
        shown = self.show('demo')
        allocations = {e['version']: next(l['data'] for l in e['ledger']
                                          if l['kind'] == 'shared_brake')
                       for e in shown['events'] if any(l['kind'] == 'shared_brake' for l in e['ledger'])}
        self.assertEqual(allocations[2]['schedule'], [[2, 0], [0, 2]])
        self.assertEqual(allocations[3]['allocation'], {'C': 2, 'W': 0})
        self.assertEqual(allocations[4]['allocation'], {'C': 0, 'W': 2})

        # Audit replays every original message and recomputes the same
        # selected table and actual results (four committed events so far).
        audit = store.audit(self.path, 'demo')
        self.assertEqual(audit['result']['events_verified'], 4)

        # The car-first markers aC=3,aW=1 fit the parked positions and clear
        # both segments; probe then reset continue the maintenance flow.
        reindexed = self.write(event('demo', 'ri-1', 4, 3, op='reindex', aC=3, aW=1), 'reindex')
        self.assertEqual(reindexed['version'], 5)
        self.assertEqual({s: seg['extension'] for s, seg in reindexed['result']['after'].items()},
                         {'C': 0, 'W': 0})
        self.assertFalse(self.show('demo')['state']['joint']['needs_reindex'])
        probe = self.write(event('demo', 'probe-1', 5, 3, op='probe'), 'probe')
        self.assertEqual(probe['version'], 6)
        self.assertEqual(probe['result']['credential']['generation'], 1)
        reset = self.write(event('demo', 'reset-1', 6, 3, op='reset'), 'reset')
        self.assertEqual(reset['version'], 7)
        self.assertEqual(reset['result']['status'], 'RUNNING')
        self.assertIsNone(self.show('demo')['state']['joint']['shared_plan'])
        self.assertEqual(store.audit(self.path, 'demo')['result']['events_verified'], 7)

    def test_speed_limit_starts_shared_flow_on_first_drive(self):
        self.create_scene('limit', V=2)
        drive = self.write(event('limit', 'drive-1', 0, 0, u=0, q=0))
        self.assertEqual(drive['version'], 1)
        self.assertEqual(drive['result']['status'], 'BRAKING')
        self.assertIn(dict(code='OVERSPEED', side='C'), drive['result']['reasons'])
        self.assertIn(dict(code='OVERSPEED', side='W'), drive['result']['reasons'])
        # The same car-first table is selected at booking, no trip needed.
        self.assertEqual(drive['result']['shared_brake']['schedule'], [[2, 0], [0, 2]])
        self.assertEqual(self.show('limit')['state']['joint']['generation'], 1)

        adv1 = self.write(event('limit', 'adv-1', 1, 1, op='advance'), 'advance')
        self.assertEqual(adv1['result']['status'], 'BRAKING')
        self.assertEqual(adv1['result']['frames']['W']['actual'], dict(x=1, v=-2))
        self.assertEqual(adv1['result']['shared_brake']['allocation'], {'C': 2, 'W': 0})

        adv2 = self.write(event('limit', 'adv-2', 2, 2, op='advance'), 'advance')
        self.assertEqual(adv2['result']['status'], 'HELD')
        self.assertEqual(adv2['result']['frames']['C']['actual'], dict(x=3, v=0))
        self.assertEqual(adv2['result']['frames']['W']['actual'], dict(x=1, v=0))
        self.assertEqual(adv2['result']['rope']['extension'], {'C': 2, 'W': 0})

        # The marker set is accepted by the car-first parking too.
        self.write(event('limit', 'ri-1', 3, 3, op='reindex', aC=3, aW=1), 'reindex')
        probe = self.write(event('limit', 'probe-1', 4, 3, op='probe'), 'probe')
        self.assertEqual(probe['result']['credential']['version'], 5)
        self.write(event('limit', 'reset-1', 5, 3, op='reset'), 'reset')
        self.assertEqual(store.audit(self.path, 'limit')['result']['events_verified'], 6)

    def test_downward_fractional_speed_one_gear_stops_inside(self):
        # Positive (downward) direction with a fractional drive speed:
        # mC=20 against a capacity-1 rope gives vC=19/20; one integer tier
        # clamps it to zero without moving, while the stationary W gets none.
        self.create_scene('down', B=20, H=20, V=4, shared_brake=1,
                          eC=0, eW=0, xC=2, xW=2, mC=20, mW=1)
        drive = self.write(event('down', 'd1', 0, 0, u=8, q=0))
        self.assertEqual(drive['result']['status'], 'RUNNING')
        self.assertEqual(drive['result']['frames']['C']['actual'],
                         dict(x='59/20', v='19/20'))
        trip = self.write(event('down', 't1', 1, 1, op='trip'), 'trip')
        self.assertEqual(trip['result']['shared_brake']['schedule'], [[1, 0]])
        advance = self.write(event('down', 'a1', 2, 1, op='advance'), 'advance')
        self.assertEqual(advance['result']['status'], 'HELD')
        self.assertEqual(advance['result']['shared_brake']['allocation'],
                         {'C': 1, 'W': 0})
        self.assertEqual(advance['result']['frames']['C']['actual'],
                         dict(x='59/20', v=0))
        self.assertEqual(advance['result']['frames']['W']['actual'], dict(x=2, v=0))
        # Zero delivered rope; the drive displacement already booked 19/20
        # into eC and the braking tick adds no displacement.
        self.assertEqual(advance['result']['rope']['extension'],
                         {'C': '19/20', 'W': 0})
        self.assertEqual(store.audit(self.path, 'down')['result']['events_verified'], 3)

    def test_stationary_trip_enters_held_without_table(self):
        self.create_scene('still')
        trip = self.write(event('still', 'trip-1', 0, 0, op='trip'), 'trip')
        self.assertEqual(trip['result']['status'], 'HELD')
        self.assertNotIn('shared_brake', trip['result'])
        self.assertIsNone(self.show('still')['state']['joint']['shared_plan'])
        failure = self.assertRejected('PRECONDITION',
                                      event('still', 'adv-1', 1, 0, op='advance'), 'advance')
        self.assertIn('HELD', failure['blocker'])

    def test_seed_validation_accepts_only_plain_integer_budget(self):
        good = joint_seed('ok', shared_brake=4)
        self.assertEqual(inputs.seed(good)['shared_brake'], 4)
        for bad_value in (0, 5, 1.0, '2', True, False, None, '2/1'):
            bad = joint_seed('bad', shared_brake=bad_value)
            with self.assertRaises(inputs.Rejected) as caught:
                inputs.seed(bad)
            self.assertEqual(caught.exception.result['error'], 'INPUT')
        # shared_brake is joint-only and never an event field.
        for mode, seed in (('bodies', dict(mC=2, mW=2, xC=2, xW=2, B=4, H=8, b=1,
                                           shared_brake=2)),
                           ('rope', dict(r=1, eC=0, eW=0, shared_brake=2))):
            with self.assertRaises(inputs.Rejected):
                inputs.seed(dict(scene='m', mode=mode, rule_version=1, seed=seed))
        with self.assertRaises(inputs.Rejected):
            inputs.event('step', dict(scene='ok', key='k', expected_version=0,
                                      expected_tick=0, u=0, q=0, shared_brake=2))

    def test_legacy_joint_scene_still_uses_seed_b(self):
        # Same flow as the public alpha-slip fixture but on a fresh scene:
        # no shared_brake registered -> advance applies the seed b formula.
        seed = dict(B=4, H=8, L=1, F=2, V=1, b=1, r=1, eC=0, eW=0,
                    xC=2, xW=2, mC=2, mW=2)
        store.create(self.path, dict(scene='legacy', mode='joint', rule_version=1, seed=seed))
        step = self.write(event('legacy', 'd1', 0, 0, u=1, q='1/2'))
        self.assertEqual(step['result']['rope']['grip'], 'SLIP')
        trip = self.write(event('legacy', 't1', 1, 1, op='trip'), 'trip')
        self.assertEqual(trip['result']['status'], 'BRAKING')
        self.assertNotIn('shared_brake', trip['result'])
        advance = self.write(event('legacy', 'a1', 2, 1, op='advance'), 'advance')
        self.assertEqual(advance['result']['status'], 'HELD')
        # b=1 removes the 1/2 drive speed in one tick; bodies stay at 5/2.
        self.assertEqual(advance['result']['frames']['C']['actual'], dict(x='5/2', v=0))
        self.assertEqual(advance['result']['frames']['W']['actual'], dict(x='5/2', v=0))
        state = self.show('legacy')['state']
        self.assertIsNone(state['joint']['shared_brake'])
        self.assertIsNone(state['joint']['shared_plan'])
        # Maintenance still completes with the legacy reindex/probe/reset.
        self.write(event('legacy', 'ri1', 3, 2, op='reindex', aC='5/2', aW='5/2'), 'reindex')
        self.write(event('legacy', 'p1', 4, 2, op='probe'), 'probe')
        reset = self.write(event('legacy', 'r1', 5, 2, op='reset'), 'reset')
        self.assertEqual(reset['result']['status'], 'RUNNING')
        self.assertEqual(store.audit(self.path, 'legacy')['result']['events_verified'], 6)

    def test_public_worksheet_and_demo_fixtures_remain_green(self):
        self.assertEqual(recheck.recheck(demo.FIXTURES),
                         {'scenarios': 12, 'checks': 135})
        summary = demo.run(self.path)
        self.assertEqual(len(summary['scenarios']), 12)


class CliSharedBrakeTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.work = Path(self.temp.name)
        self.db = self.work / 'cli.sqlite'

    def cli(self, *args):
        output = io.StringIO()
        with redirect_stdout(output):
            status = main(['--db', str(self.db), *args])
        return status, json.loads(output.getvalue())

    def write_file(self, name, payload):
        path = self.work / name
        path.write_text(json.dumps(payload, ensure_ascii=False))
        return path

    def test_cli_rejection_then_happy_flow_with_process_reopens(self):
        seed_path = self.write_file('seed.json', joint_seed('cli-demo'))
        status, init = self.cli('init', '--seed', str(seed_path))
        self.assertEqual(status, 0, init)

        e1 = self.write_file('e1.json', event('cli-demo', 'd1', 0, 0, u=0, q=0))
        status, receipt = self.cli('step', '--input', str(e1))
        self.assertEqual(status, 0, receipt)
        self.assertEqual(receipt['result']['frames']['C']['actual'], {'x': 3, 'v': -2})

        t1 = self.write_file('t1.json', event('cli-demo', 't1', 1, 1, op='trip'))
        status, trip = self.cli('trip', '--input', str(t1))
        self.assertEqual(status, 0, trip)
        self.assertEqual(trip['result']['shared_brake']['schedule'], [[2, 0], [0, 2]])

        a1 = self.write_file('a1.json', event('cli-demo', 'a1', 2, 1, op='advance'))
        status, adv1 = self.cli('advance', '--input', str(a1))
        self.assertEqual(status, 0, adv1)
        self.assertEqual(adv1['result']['shared_brake']['allocation'], {'C': 2, 'W': 0})

        # A fresh CLI process (fresh connection) replays the same file.
        status, replay = self.cli('advance', '--input', str(a1))
        self.assertEqual(status, 0, replay)
        self.assertEqual(replay, adv1)
        self.assertEqual((replay['version'], replay['tick']), (3, 2))

        a2 = self.write_file('a2.json', event('cli-demo', 'a2', 3, 2, op='advance'))
        status, adv2 = self.cli('advance', '--input', str(a2))
        self.assertEqual(status, 0, adv2)
        self.assertEqual(adv2['result']['status'], 'HELD')
        self.assertEqual(adv2['result']['frames']['W']['actual'], {'x': 1, 'v': 0})

        ri = self.write_file('ri.json', event('cli-demo', 'ri', 4, 3,
                                             op='reindex', aC=3, aW=1))
        status, _ = self.cli('reindex', '--input', str(ri))
        self.assertEqual(status, 0)
        status, shown = self.cli('show', '--scene', 'cli-demo')
        self.assertEqual(status, 0)
        self.assertEqual(shown['state']['segments']['C']['extension'], 0)
        self.assertEqual(shown['state']['segments']['W']['extension'], 0)
        status, audited = self.cli('audit', '--scene', 'cli-demo')
        self.assertEqual(status, 0)
        self.assertEqual(audited['result']['events_verified'], 5)

        # The budget-one / 9/2 example must exit 2 with the RULE rejection.
        bad_seed = self.write_file('bad-seed.json',
                                   joint_seed('cli-bad', xC='9/2', xW='9/2', shared_brake=1))
        self.cli('init', '--seed', str(bad_seed))
        bad = self.write_file('bad.json', event('cli-bad', 'd0', 0, 0, u=0, q=0))
        status, error = self.cli('step', '--input', str(bad))
        self.assertEqual(status, 2)
        self.assertEqual(error['error'], 'RULE')
        self.assertEqual(error['version'], 0)
        self.assertTrue(re.search(r'shared_brake', error['blocker']))


if __name__ == '__main__':
    unittest.main()
