"""Acceptance tests for the self-consistent ``u_range`` interval settlement.

Covers the teaching sequence from the work order:

* first seed (extensions 0 and 2, V = 1/3, u in [-1/4, 1/4], q = -1):
  the fixed ``COMMAND_FIRST`` booking takes the nominal grip group that
  honors q = -1 (delivered -1, both extensions 2/3, both velocities -1/3,
  positions 14/3); the whole-interval scan still flags BOTH sides at the
  exact speed limit (equality counts) via the nominal single-point grip
  solution; the beat books BRAKING; after reopen one ``advance`` stops both
  bodies at 14/3 and reaches HELD;
* the same seed with both extensions zero and q = 1 has no solution at the
  middle value u = 0 (endpoint slip solutions exist): the beat is rejected
  naming u = 0 with revision/tick/ledger untouched; re-reporting the same
  pending beat with q = 0 books normally with no overspeed;
* raising only V to 1/2 makes the identical q = -1 message book without
  protection (multiplicity is not overspeed);
* show/audit expose and recompute the booked group and the protection basis,
  including through the real CLI in a fresh subprocess;
* ordinary ``step`` without ``u_range`` keeps the original protocol.
"""
import json
import subprocess
import sys
import unittest
from contextlib import redirect_stdout
from fractions import Fraction as Q
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from twinlift import bench, coupled, inputs, store  # noqa: E402
from twinlift.__main__ import main  # noqa: E402

SCENE = 'interval-demo'

FIRST_SEED = dict(B=10, H=10, L=1, F=1, b=1, r=1,
                  eC=0, eW=2, xC=5, xW=5, mC=2, mW=2, V='1/3')
ZERO_EXT_SEED = dict(FIRST_SEED, eC=0, eW=0)
HALF_LIMIT_SEED = dict(FIRST_SEED, V='1/2')
RANGE = ['-1/4', '1/4']


def seed_object(seed_fields, scene=SCENE):
    return dict(scene=scene, mode='joint', rule_version=1, seed=dict(seed_fields))


class IntervalTestBase(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.work = Path(self.temp.name)
        self.db = self.work / 'bench.sqlite'
        store.initialize(self.db)

    def create_seed(self, fields=FIRST_SEED, scene=SCENE):
        seed = seed_object(fields, scene)
        store.create(self.db, seed)
        return seed

    def show(self, scene=SCENE):
        return store.show(self.db, scene)

    def step(self, key='beat-1', version=0, tick=0, scene=SCENE, **data):
        obj = dict(scene=scene, key=key, expected_version=version,
                   expected_tick=tick, **data)
        return store.write(self.db, 'step', obj)

    def advance(self, key='adv-1', version=1, tick=1, scene=SCENE):
        obj = dict(scene=scene, key=key, expected_version=version, expected_tick=tick)
        return store.write(self.db, 'advance', obj)

    def reject(self, call, *args, **kwargs):
        with self.assertRaises(inputs.Rejected) as caught:
            call(*args, **kwargs)
        return caught.exception.result


class CommandFirstContinuationTests(IntervalTestBase):
    """Policy A (default): honor the commanded delivery at the nominal u."""

    def test_nominal_grip_books_and_interval_scan_flags_both_sides_at_limit(self):
        self.create_seed()
        receipt = self.step(u=0, u_range=RANGE, q=-1)
        result = receipt['result']
        interval = result['interval']

        # The receipt must name the adopted booking principle and group.
        self.assertEqual(interval['settlement'], 'SELF_CONSISTENT_U_RANGE')
        self.assertEqual(interval['policy'], 'COMMAND_FIRST')
        self.assertEqual(interval['coverage'], 'FULL')
        self.assertEqual(interval['u_range'], RANGE)
        self.assertEqual(interval['nominal'], 0)

        selected = interval['selected']
        self.assertEqual(selected['branch'], 'GRIP')
        self.assertEqual(selected['delivered'], -1)
        self.assertEqual(selected['requested'], -1)
        self.assertEqual(selected['extension'], {'C': '2/3', 'W': '2/3'})
        self.assertEqual(selected['tension'], {'C': '8/3', 'W': '8/3'})
        self.assertEqual(selected['velocity'], {'C': '-1/3', 'W': '-1/3'})
        self.assertEqual(selected['position'], {'C': '14/3', 'W': '14/3'})
        self.assertEqual(selected['slip'], 0)

        # Top-level settlement mirrors the booked group through old shapes.
        self.assertEqual(result['tension'], {'C': '8/3', 'W': '8/3'})
        self.assertEqual(result['rope']['delivered'], -1)
        self.assertEqual(result['rope']['extension'], {'C': '2/3', 'W': '2/3'})
        self.assertEqual(result['rope']['slip_total'], 0)
        self.assertEqual(result['frames']['C']['actual'], dict(x='14/3', v='-1/3'))
        self.assertEqual(result['frames']['W']['actual'], dict(x='14/3', v='-1/3'))

        # Protection is interval-wide and equality with V counts on both sides,
        # witnessed by the nominal single-point grip solution at u = 0.
        self.assertEqual(result['reasons'],
                         [dict(code='OVERSPEED', side='C'),
                          dict(code='OVERSPEED', side='W')])
        self.assertEqual(interval['overspeed'], ['C', 'W'])
        witnesses = {item['side']: item for item in interval['protection']}
        self.assertEqual(set(witnesses), {'C', 'W'})
        for side in ('C', 'W'):
            witness = witnesses[side]
            self.assertEqual(witness['u'], 0)
            self.assertEqual(witness['speed'], '-1/3')  # |v| == V == 1/3
            self.assertEqual(witness['solution']['velocity'][side], '-1/3')
            self.assertEqual(witness['solution']['branch'], 'GRIP')

        # Both nominal groups are visible in the receipt: the adopted grip
        # group and the alternative slip group (delivered 0, bodies still).
        candidates = {(c['branch'], c['delivered']): c
                      for c in interval['nominal_candidates']}
        self.assertEqual(set(candidates), {('GRIP', -1), ('SLIP', 0)})
        slip = candidates[('SLIP', 0)]
        self.assertEqual(slip['extension'], {'C': 0, 'W': 2})
        self.assertEqual(slip['velocity'], {'C': 0, 'W': 0})
        self.assertEqual(slip['position'], {'C': 5, 'W': 5})
        self.assertEqual(slip['slip'], 3)  # |q - t| + G = 1 + 2

        # The two interval endpoints carry slip groups strictly below V; the
        # only limit-reaching group is the nominal single-point grip solution.
        scan = {(s['u'], s['branch']): s for s in interval['scan']}
        end_neg = scan[('-1/4', 'SLIP')]
        end_pos = scan[('1/4', 'SLIP')]
        self.assertEqual(end_neg['velocity'], {'C': '1/12', 'W': '1/12'})
        self.assertEqual(end_pos['velocity'], {'C': '-1/8', 'W': '-1/8'})
        self.assertLess(abs(Q(end_neg['velocity']['C'])), Q(1, 3))
        self.assertLess(abs(Q(end_pos['velocity']['C'])), Q(1, 3))

        # Booked velocities are nonzero -> BRAKING, one new fault generation,
        # and the booked grip branch needs no reindex.
        self.assertEqual(result['status'], 'BRAKING')
        self.assertEqual(result['generation'], 1)
        self.assertFalse(result['needs_reindex'])

        shown = self.show()
        self.assertEqual(shown['version'], 1)
        self.assertEqual(shown['tick'], 1)
        self.assertEqual(shown['state']['joint']['status'], 'BRAKING')
        self.assertEqual(shown['state']['joint']['generation'], 1)
        self.assertEqual(shown['state']['bodies']['C']['x'], '14/3')
        self.assertEqual(shown['state']['bodies']['W']['x'], '14/3')
        self.assertEqual(shown['state']['segments']['C']['extension'], '2/3')
        self.assertEqual(shown['state']['segments']['W']['extension'], '2/3')
        self.assertEqual(shown['state']['groove']['slip_total'], 0)
        # The interval block is also a ledger line readable via show.
        ledger_kinds = [(line['kind'], line['side'])
                        for event in shown['events'] for line in event['ledger']]
        self.assertIn(('interval', ''), ledger_kinds)

    def test_reopen_and_one_advance_stops_both_at_14_3_held(self):
        self.create_seed()
        self.step(u=0, u_range=RANGE, q=-1)
        # Every store call opens a fresh SQLite connection; the advance is the
        # first physical beat after the "reopen".
        advanced = self.advance()
        result = advanced['result']
        self.assertEqual(result['status'], 'HELD')
        self.assertEqual(result['generation'], 1)  # same fault generation
        self.assertEqual(result['frames']['C']['actual'], dict(x='14/3', v=0))
        self.assertEqual(result['frames']['W']['actual'], dict(x='14/3', v=0))

        shown = self.show()
        self.assertEqual(shown['version'], 2)
        self.assertEqual(shown['tick'], 2)
        self.assertEqual(shown['state']['joint']['status'], 'HELD')
        self.assertEqual(shown['state']['bodies']['C'],
                         dict(m=2, x='14/3', v=0))
        self.assertEqual(shown['state']['bodies']['W'],
                         dict(m=2, x='14/3', v=0))
        # First beat delivery and extensions remain queryable.
        first = shown['events'][0]
        self.assertEqual(first['operation'], 'step')
        self.assertEqual(first['receipt']['result']['rope']['delivered'], -1)
        self.assertEqual(first['receipt']['result']['rope']['extension'],
                         {'C': '2/3', 'W': '2/3'})
        self.assertEqual(first['receipt']['result']['interval']['policy'],
                         'COMMAND_FIRST')
        # audit replays the original messages in an independent database.
        audited = store.audit(self.db, SCENE)
        self.assertEqual(audited['result']['events_verified'], 2)

    def test_interval_receipt_is_idempotent_on_retry(self):
        self.create_seed()
        message = dict(scene=SCENE, key='retry-beat', expected_version=0,
                       expected_tick=0, u=0, u_range=RANGE, q=-1)
        first = store.write(self.db, 'step', message)
        second = store.write(self.db, 'step', message)
        self.assertEqual(first, second)


class IntervalGapAndReReportTests(IntervalTestBase):
    """Both extensions zero, q = 1: a real middle gap at u = 0."""

    def test_q1_rejected_naming_middle_zero_and_ledger_unchanged(self):
        self.create_seed(ZERO_EXT_SEED)
        before = self.show()
        error = self.reject(
            self.step, key='pending', u=0, u_range=RANGE, q=1)
        self.assertEqual(error['error'], 'RULE')
        self.assertEqual(error['missing_u'], Q(0))
        self.assertEqual(error['missing_u_text'], '0')
        self.assertIn('u=0', error['blocker'])
        self.assertEqual(error['u_range'], [Q(-1, 4), Q(1, 4)])
        # Version, tick, entities and accounts are exactly as before.
        after = self.show()
        self.assertEqual(after, before)
        self.assertEqual(after['version'], 0)
        self.assertEqual(after['tick'], 0)
        self.assertEqual(after['events'], [])
        self.assertEqual(after['state']['groove']['slip_total'], 0)
        self.assertEqual(after['state']['segments']['C']['extension'], 0)
        self.assertEqual(after['state']['segments']['W']['extension'], 0)

        # Engine-level proof: endpoints are covered slip groups, u=0 is not.
        state = self._live_state()
        plan_q1 = coupled.analyze(state, (Q(-1, 4), Q(1, 4)), Q(0), Q(1))
        self.assertEqual(plan_q1['missing'], Q(0))
        self.assertTrue(coupled.solutions_at(state, Q(-1, 4), Q(1)))
        self.assertTrue(coupled.solutions_at(state, Q(1, 4), Q(1)))
        self.assertEqual(coupled.solutions_at(state, Q(0), Q(1)), [])

    def test_same_pending_beat_reported_with_q0_books_without_overspeed(self):
        self.create_seed(ZERO_EXT_SEED)
        # The failed q=1 attempt consumed no key/version/tick; re-report the
        # same pending beat with q = 0 under the identical interval.
        self.reject(self.step, key='pending', u=0, u_range=RANGE, q=1)
        receipt = self.step(key='pending', u=0, u_range=RANGE, q=0)
        result = receipt['result']
        self.assertEqual(receipt['version'], 1)
        self.assertEqual(receipt['tick'], 1)
        self.assertEqual(result['status'], 'RUNNING')
        self.assertEqual(result['reasons'], [])
        interval = result['interval']
        self.assertEqual(interval['coverage'], 'FULL')
        self.assertEqual(interval['overspeed'], [])
        self.assertEqual(interval['protection'], [])
        selected = interval['selected']
        self.assertEqual(selected['branch'], 'GRIP')
        self.assertEqual(selected['delivered'], 0)
        self.assertEqual(selected['extension'], {'C': 0, 'W': 0})
        self.assertEqual(selected['velocity'], {'C': 0, 'W': 0})
        self.assertEqual(selected['position'], {'C': 5, 'W': 5})
        self.assertEqual(result['rope']['slip_total'], 0)
        self.assertFalse(result['needs_reindex'])
        self.assertEqual(self.show()['state']['joint']['status'], 'RUNNING')
        self.assertEqual(store.audit(self.db, SCENE)['result']['events_verified'], 1)

    def _live_state(self):
        seed = seed_object(ZERO_EXT_SEED)
        data = inputs.seed(seed)
        return bench.initial('joint', data)


class LimitRaiseAndLegacyPathTests(IntervalTestBase):
    def test_v_half_identical_message_advances_without_protection(self):
        self.create_seed(HALF_LIMIT_SEED)
        receipt = self.step(u=0, u_range=RANGE, q=-1)
        result = receipt['result']
        self.assertEqual(result['status'], 'RUNNING')
        self.assertEqual(result['generation'], 0)
        self.assertEqual(result['reasons'], [])
        interval = result['interval']
        self.assertEqual(interval['overspeed'], [])
        self.assertEqual(interval['protection'], [])
        # The multi-solution nominal group is still booked by policy A with
        # its |v| = 1/3 candidate, now strictly below V = 1/2.
        self.assertEqual(interval['selected']['velocity'],
                         {'C': '-1/3', 'W': '-1/3'})
        self.assertEqual(interval['extremes']['C']['max_abs_speed'], '1/3')
        # Endpoint slip groups remain in the scan below the raised limit.
        scan = {(s['u'], s['branch']): s for s in interval['scan']}
        self.assertIn(('-1/4', 'SLIP'), scan)
        self.assertIn(('1/4', 'SLIP'), scan)
        self.assertLess(abs(Q(scan[('-1/4', 'SLIP')]['velocity']['C'])), Q(1, 2))
        self.assertLess(abs(Q(scan[('1/4', 'SLIP')]['velocity']['C'])), Q(1, 2))
        self.assertEqual(store.audit(self.db, SCENE)['result']['events_verified'], 1)

    def test_plain_step_without_u_range_keeps_legacy_settlement(self):
        self.create_seed()
        receipt = self.step(u=0, q=0)
        result = receipt['result']
        self.assertNotIn('interval', result)
        # Legacy protocol judges grip at beat-start extensions (0 and 2).
        self.assertEqual(result['rope']['grip'], 'SLIP')
        self.assertEqual(result['rope']['delivered'], 0)
        self.assertEqual(result['rope']['extension'], {'C': 0, 'W': 2})
        self.assertEqual(result['rope']['slip'], 2)


class CliSubprocessReopenTests(unittest.TestCase):
    """Drive the real CLI in a fresh process: init -> interval step ->
    reopen -> advance -> show -> audit, exactly as the work order's console."""

    def test_cli_walkthrough(self):
        work = Path(self._temp())
        db = work / 'cli.db'
        seed_file = work / 'seed.json'
        step_file = work / 'step.json'
        adv_file = work / 'advance.json'
        seed_file.write_text(json.dumps(seed_object(FIRST_SEED, 'cli-interval')))
        step_file.write_text(json.dumps(dict(
            scene='cli-interval', key='cli-beat', expected_version=0,
            expected_tick=0, u=0, u_range=RANGE, q=-1)))
        adv_file.write_text(json.dumps(dict(
            scene='cli-interval', key='cli-advance', expected_version=1,
            expected_tick=1)))

        def run(args, database=db):
            proc = subprocess.run(
                [sys.executable, '-B', '-m', 'twinlift', '--db', str(database), *args],
                cwd=str(ROOT), capture_output=True, text=True, timeout=60)
            return proc.returncode, proc.stdout, proc.stderr

        code, out, err = run(['init', '--seed', str(seed_file)])
        self.assertEqual(code, 0, err)
        code, out, err = run(['step', '--input', str(step_file)])
        self.assertEqual(code, 0, err)
        receipt = json.loads(out)
        self.assertEqual(receipt['result']['interval']['policy'], 'COMMAND_FIRST')
        self.assertEqual(receipt['result']['status'], 'BRAKING')
        self.assertEqual(receipt['result']['reasons'][0]['side'], 'C')

        # A second process invocation reopens the database and runs advance.
        code, out, err = run(['advance', '--input', str(adv_file)])
        self.assertEqual(code, 0, err)
        advanced = json.loads(out)
        self.assertEqual(advanced['result']['status'], 'HELD')
        self.assertEqual(advanced['result']['frames']['C']['actual'],
                         dict(x='14/3', v=0))

        code, out, err = run(['show', '--scene', 'cli-interval'])
        self.assertEqual(code, 0, err)
        shown = json.loads(out)
        self.assertEqual(shown['state']['bodies']['W']['x'], '14/3')
        first = shown['events'][0]
        self.assertEqual(first['receipt']['result']['rope']['extension'],
                         {'C': '2/3', 'W': '2/3'})
        self.assertTrue(any(line['kind'] == 'interval'
                            for line in first['ledger']))

        code, out, err = run(['audit', '--scene', 'cli-interval'])
        self.assertEqual(code, 0, err)
        self.assertEqual(json.loads(out)['result']['events_verified'], 2)

        # The gap rejection is visible through the CLI exit code 2 and JSON.
        gap_db = work / 'gap.db'
        gap_seed = work / 'gap-seed.json'
        gap_event = work / 'gap-event.json'
        gap_seed.write_text(json.dumps(seed_object(ZERO_EXT_SEED, 'gap-scene')))
        gap_event.write_text(json.dumps(dict(
            scene='gap-scene', key='gap-beat', expected_version=0,
            expected_tick=0, u=0, u_range=RANGE, q=1)))
        code, _, err = run(['init', '--seed', str(gap_seed)], database=gap_db)
        self.assertEqual(code, 0, err)
        code, out, err = run(['step', '--input', str(gap_event)], database=gap_db)
        self.assertEqual(code, 2, err)
        error = json.loads(out)
        self.assertEqual(error['error'], 'RULE')
        self.assertEqual(error['missing_u'], 0)

    def _temp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        return temp.name


class CliInProcessTests(IntervalTestBase):
    def test_cli_main_reports_interval_and_audit(self):
        self.create_seed(HALF_LIMIT_SEED)
        event_file = self.work / 'event.json'
        event_file.write_text(json.dumps(dict(
            scene=SCENE, key='cli-inproc', expected_version=0, expected_tick=0,
            u=0, u_range=RANGE, q=-1)))
        # Re-init from the same seed file is a no-op conflict-free create.
        output = StringIO()
        with redirect_stdout(output):
            status = main(['--db', str(self.db), 'step', '--input', str(event_file)])
        self.assertEqual(status, 0)
        receipt = json.loads(output.getvalue())
        self.assertEqual(receipt['result']['status'], 'RUNNING')
        self.assertEqual(receipt['result']['interval']['overspeed'], [])

        output = StringIO()
        with redirect_stdout(output):
            status = main(['--db', str(self.db), 'audit', '--scene', SCENE])
        self.assertEqual(status, 0)
        self.assertEqual(json.loads(output.getvalue())['result']['events_verified'], 1)


if __name__ == '__main__':
    unittest.main()
