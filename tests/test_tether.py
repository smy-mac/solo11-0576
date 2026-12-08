"""Stdlib tests for the optional test-tether course in joint mode.

These tests drive the real persistence entry point (``store.write``) with the
exact rational seeds from the course specification, then check the historical
receipts/ledgers and entity state via ``store.show`` and replay via
``store.audit``.  The simultaneous-contact principle fixed by the
implementation is the sequential one: hard stops settle first, then the
intact tether (see ``twinlift/tether.py`` module docstring).
"""
import json
import subprocess
import sys
import unittest
from fractions import Fraction
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from twinlift import bench, inputs, store, tether  # noqa: E402
from twinlift.inputs import Rejected  # noqa: E402



def course_seed(scene, **overrides):
    seed = dict(B=8, H=8, b='1/8', V=2, r=3, L=1, F=1, eC=0, eW=0,
                xC='1/4', xW=2, mC=2, mW=2)
    seed.update(overrides)
    return dict(scene=scene, mode='joint', rule_version=1, seed=seed)


class TetherCourseTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'tether.sqlite'
        store.initialize(self.path)
        self.scene = None

    def create(self, seed):
        self.scene = seed['scene']
        store.create(self.path, seed)

    def show(self):
        return store.show(self.path, self.scene)

    def write(self, op, key=None, **data):
        now = self.show()
        payload = dict(scene=self.scene,
                      key=key or f'{op}-v{now["version"]}-{len(now["events"])}',
                      expected_version=now['version'], expected_tick=now['tick'], **data)
        return store.write(self.path, op, payload)

    def write_result(self, op, key=None, **data):
        return self.write(op, key, **data)['result']

    def rejects(self, error, call, *args, **kwargs):
        with self.assertRaises(Rejected) as caught:
            call(*args, **kwargs)
        self.assertEqual(caught.exception.result['error'], error)
        return caught.exception.result

    def test_simultaneous_hard_and_breaking_tether_cluster(self):
        # C reaches the upper stop and the tether reaches span=3 together at
        # t=1/2; after the hard stop (vC -1/2 -> 0) the tether trial needs
        # J=2, above break_impulse=1, so it breaks with zero realized tether
        # impulse/energy while the hard stop still books its own dissipation.
        seed = course_seed('tether-cluster-break', xC='1/4', xW=2,
                          tether=dict(span=3, break_impulse=1))
        data = inputs.seed(seed)
        state = bench.initial('joint', data)
        free = {'C': dict(x=Fraction(-1, 4), v=Fraction(-1, 2), direction=-1),
                'W': dict(x=4, v=2, direction=1)}
        sim = tether.simulate(state, free)
        hard, taut = sim['tether']['contacts']
        self.assertEqual((hard['kind'], hard['t'], hard['impulse'], hard['energy']),
                         ('HARD_STOP', Fraction(1, 2), 1, Fraction(1, 4)))
        self.assertEqual((taut['kind'], taut['t'], taut['required_impulse'],
                         taut['impulse'], taut['energy'], taut['broken']),
                        ('TETHER_TAUT', Fraction(1, 2), 2, 0, 0, True))
        self.assertEqual(taut['v_before'], dict(C=Fraction(0), W=Fraction(2)))
        self.assertEqual(state['tether']['broken'], True)
        self.assertEqual((state['bodies']['C']['x'], state['bodies']['C']['v']), (0, 0))
        self.assertEqual((state['bodies']['W']['x'], state['bodies']['W']['v']), (4, 2))
        self.assertEqual(sim['tether']['energy']['total'], Fraction(1, 4))

    # ------------------------------------------------------------------ #
    # Group 1: span=9/4, break=5/4 -> simultaneous upper stop + taut,
    # fixed sequential principle yields the "both leave the stop" branch.
    # ------------------------------------------------------------------ #
    def test_group1_simultaneous_contact_hard_then_tether(self):
        self.create(course_seed('tether-group1',
                               tether=dict(span='9/4', break_impulse='5/4')))
        receipt = self.write('step', 'g1-step', u=1, q=0)
        result = receipt['result']

        self.assertEqual((receipt['version'], receipt['tick']), (1, 1))
        self.assertEqual(result['status'], 'BRAKING')
        self.assertEqual(result['generation'], 1)
        # Beat-start rule keeps bodies.py candidates: (-1/2, +1/2).
        self.assertEqual(result['frames']['C']['candidate'],
                         dict(x='-1/4', v='-1/2', direction=-1))
        self.assertEqual(result['frames']['W']['candidate'],
                         dict(x='5/2', v='1/2', direction=1))
        # Segmented realization after the two impulses and the half-second glide.
        self.assertEqual(result['frames']['C']['actual'], dict(x='1/8', v='1/4'))
        self.assertEqual(result['frames']['W']['actual'], dict(x='19/8', v='1/4'))
        self.assertEqual(result['frames']['C']['displacement'], '-1/8')
        self.assertEqual(result['frames']['W']['displacement'], '3/8')

        report = result['tether']
        self.assertEqual(report['broken'], False)
        self.assertEqual([c['kind'] for c in report['contacts']],
                         ['HARD_STOP', 'TETHER_TAUT'])
        hard, taut = report['contacts']
        self.assertEqual((hard['t'], hard['side'], hard['bound']), ('1/2', 'C', 0))
        self.assertEqual((hard['impulse'], hard['energy'], hard['v_before']),
                         (1, '1/4', '-1/2'))
        self.assertEqual(hard['v_after'], 0)
        self.assertEqual((taut['t'], taut['xC'], taut['xW']),
                         ('1/2', 0, '9/4'))
        # Tether trial runs on the post-hard-stop velocities (0, +1/2).
        self.assertEqual(taut['v_before'], dict(C=0, W='1/2'))
        self.assertEqual((taut['required_impulse'], taut['impulse'], taut['energy']),
                         ('1/2', '1/2', '1/8'))
        self.assertEqual(taut['v_after'], dict(C='1/4', W='1/4'))
        self.assertEqual(report['impulse'],
                         dict(hard=dict(C=1, W=0), tether='1/2'))
        self.assertEqual(report['energy'],
                         dict(hard=dict(C='1/4', W=0), tether='1/8', total='3/8'))
        # Compatibility energy line and reasons.
        self.assertEqual(result['energy']['C']['E_hard'], '1/4')
        self.assertEqual(result['reasons'],
                         [dict(code='HARD_STOP', side='C'), dict(code='TETHER_TAUT')])
        # Beat-start traction tensions/delivered amount are used as-is.
        self.assertEqual(result['tension'], dict(C=3, W=1))
        self.assertEqual(result['rope']['grip'], 'GRIP')
        self.assertEqual(result['rope']['delivered'], 0)
        self.assertEqual(result['rope']['extension'], dict(C=0, W='3/8'))

        # Entity state after the beat: positions, velocities, tether intact.
        state = self.show()['state']
        self.assertEqual(state['bodies']['C'], dict(m=2, x='1/8', v='1/4'))
        self.assertEqual(state['bodies']['W'], dict(m=2, x='19/8', v='1/4'))
        self.assertEqual(state['tether'],
                         dict(enabled=True, span='9/4', break_impulse='5/4', broken=False))
        self.assertEqual(state['joint']['status'], 'BRAKING')

        # The first receipt/ledger keeps the counterweight rope extension 3/8
        # (historical fact across the reopen represented by the next write).
        first_event = self.show()['events'][0]
        self.assertEqual(first_event['receipt']['result']['rope']['extension']['W'], '3/8')
        self.assertIn('tether', {line['kind'] for line in first_event['ledger']})

        # Close/reopen is just a new service call (connections are per write):
        # the committed advance now proceeds with the brake candidate rule.
        advance = self.write_result('advance', 'g1-advance')
        self.assertEqual(advance['status'], 'BRAKING')
        self.assertEqual(advance['generation'], 1)
        self.assertEqual(advance['frames']['C']['candidate'],
                         dict(x='1/4', v='1/8', direction=1))
        self.assertEqual(advance['frames']['W']['candidate'],
                         dict(x='5/2', v='1/8', direction=1))
        self.assertEqual(advance['frames']['C']['actual'], dict(x='1/4', v='1/8'))
        self.assertEqual(advance['frames']['W']['actual'], dict(x='5/2', v='1/8'))
        self.assertEqual(advance['tether']['contacts'], [])
        # The first beat's W extension is still queryable in its receipt.
        self.assertEqual(self.show()['events'][0]['receipt']['result']['rope']['extension']['W'],
                         '3/8')
        audit = store.audit(self.path, self.scene)
        self.assertEqual(audit['result']['events_verified'], 2)

    # ------------------------------------------------------------------ #
    # Group 2: span=2 -> tether taut at 1/4 s alone, bodies stop inside
    # the track, course stays RUNNING and no phantom hard stop is booked.
    # ------------------------------------------------------------------ #
    def test_group2_tether_taut_first_stays_running(self):
        self.create(course_seed('tether-group2', tether=dict(span=2, break_impulse='5/4')))
        result = self.write_result('step', 'g2-step', u=1, q=0)
        self.assertEqual(result['status'], 'RUNNING')
        self.assertEqual(result['generation'], 0)
        self.assertEqual(result['frames']['C']['actual'], dict(x='1/8', v=0))
        self.assertEqual(result['frames']['W']['actual'], dict(x='17/8', v=0))
        self.assertEqual(result['energy'], {})
        report = result['tether']
        self.assertEqual(len(report['contacts']), 1)
        taut = report['contacts'][0]
        self.assertEqual((taut['kind'], taut['t']), ('TETHER_TAUT', '1/4'))
        self.assertEqual((taut['xC'], taut['xW']), ('1/8', '17/8'))
        self.assertEqual((taut['required_impulse'], taut['impulse'], taut['energy']),
                         (1, 1, '1/2'))
        self.assertFalse(taut['broken'])
        self.assertEqual(result['reasons'], [dict(code='TETHER_TAUT')])
        self.assertEqual(result['rope']['extension'], dict(C=0, W='1/8'))
        state = self.show()['state']
        self.assertEqual(state['joint']['active'], False)
        self.assertEqual(state['joint']['generation'], 0)
        self.assertEqual(state['tether']['broken'], False)
        # The naive free candidate would have clamped C at x=0 and opened a
        # generation; the ledger must contain no energy/hard-stop row.
        kinds = {line['kind'] for line in self.show()['events'][0]['ledger']}
        self.assertNotIn('energy', kinds)
        self.assertEqual(store.audit(self.path, self.scene)['result']['events_verified'], 1)

    # ------------------------------------------------------------------ #
    # Group 3: span=2, starts (1, 5/2), break threshold 3/4 -> the required
    # impulse 1 breaks the tether at 1/2 s; the beat flies on with the two
    # velocities and enters BRAKING; a reopened advance reaches (1/8, 27/8).
    # ------------------------------------------------------------------ #
    def test_group3_break_and_reopen_advance(self):
        self.create(course_seed('tether-break', xC=1, xW='5/2',
                                tether=dict(span=2, break_impulse='3/4')))
        result = self.write_result('step', 'g3-step', u=1, q=0)
        self.assertEqual(result['status'], 'BRAKING')
        self.assertEqual(result['generation'], 1)
        self.assertEqual(result['frames']['C']['actual'], dict(x='1/2', v='-1/2'))
        self.assertEqual(result['frames']['W']['actual'], dict(x=3, v='1/2'))
        self.assertEqual(result['energy'], {})
        report = result['tether']
        self.assertTrue(report['broken'])
        self.assertTrue(report['broke_this_beat'])
        self.assertEqual(report['impulse']['tether'], 0)
        self.assertEqual(report['energy']['tether'], 0)
        self.assertEqual(report['energy']['total'], 0)
        break_record = report['contacts'][0]
        self.assertEqual(break_record['kind'], 'TETHER_TAUT')
        self.assertEqual((break_record['t'], break_record['required_impulse'],
                          break_record['break_impulse']), ('1/2', 1, '3/4'))
        self.assertTrue(break_record['broken'])
        # Only the trial basis is carried; realized impulse/energy are zero and
        # the post-contact velocities are the untouched pre-contact ones.
        self.assertEqual((break_record['impulse'], break_record['energy']), (0, 0))
        self.assertEqual(break_record['v_after'],
                         dict(C='-1/2', W='1/2'))
        self.assertEqual(result['reasons'], [dict(code='TETHER_BREAK')])
        self.assertEqual(result['rope']['extension'], dict(C=0, W='1/2'))
        state = self.show()['state']
        self.assertEqual(state['tether']['broken'], True)

        # Reopen: next physical command is advance in BRAKING.
        advance = self.write_result('advance', 'g3-advance')
        self.assertEqual(advance['status'], 'BRAKING')
        self.assertEqual(advance['frames']['C']['actual'], dict(x='1/8', v='-3/8'))
        self.assertEqual(advance['frames']['W']['actual'], dict(x='27/8', v='3/8'))
        self.assertEqual(advance['tether']['contacts'], [])
        self.assertTrue(self.show()['state']['tether']['broken'])
        # No phantom trial energy anywhere in the first beat ledger/receipt.
        first = self.show()['events'][0]
        tether_ledger = next(line['data'] for line in first['ledger'] if line['kind'] == 'tether')
        self.assertEqual(tether_ledger['energy']['total'], 0)
        self.assertEqual(tether_ledger['impulse']['tether'], 0)
        self.assertNotIn('energy', {line['kind'] for line in first['ledger']})
        audit = store.audit(self.path, self.scene)
        self.assertEqual(audit['result']['events_verified'], 2)

    def test_threshold_equality_keeps_tether_intact(self):
        self.create(course_seed('tether-equal', xC=1, xW='5/2',
                                tether=dict(span=2, break_impulse=1)))
        result = self.write_result('step', 'eq-step', u=1, q=0)
        taut = result['tether']['contacts'][0]
        self.assertEqual(taut['required_impulse'], 1)
        self.assertEqual(taut['impulse'], 1)
        self.assertFalse(taut['broken'])
        self.assertEqual(result['status'], 'RUNNING')
        self.assertEqual(self.show()['state']['tether']['broken'], False)

    def test_contact_exactly_at_beat_end_is_settled(self):
        # u=2/r=8 gives candidate vC=-1 from xC=1: C reaches x=0 at t=1.
        self.create(course_seed('tether-end', xC=1, r=8,
                                tether=dict(span=20, break_impulse=5)))
        result = self.write_result('step', 'end-step', u=2, q=0)
        contacts = result['tether']['contacts']
        self.assertEqual(len(contacts), 1)
        hard = contacts[0]
        self.assertEqual((hard['kind'], hard['t'], hard['side']),
                         ('HARD_STOP', 1, 'C'))
        self.assertEqual((hard['impulse'], hard['energy']), (2, 1))
        self.assertEqual(result['frames']['C']['actual'], dict(x=0, v=0))
        self.assertEqual(result['frames']['W']['actual'], dict(x='5/2', v='1/2'))
        self.assertEqual(result['status'], 'BRAKING')

    def test_buffer_point_b_reach_rolls_back_entire_beat(self):
        # mC=20, u=-8, r=1 -> vC=2/5; xC=7/4, B=2 -> B reached at t=5/8.
        self.create(course_seed('tether-buffer', B=2, xC='7/4', mC=20, mW=20, r=1,
                                tether=dict(span=10, break_impulse=5)))
        before = self.show()
        error = self.rejects('RULE', self.write, 'step', 'buf-step', u=-8, q=0)
        self.assertIn('B', error['blocker'])
        after = self.show()
        self.assertEqual((after['version'], after['tick']), (0, 0))
        self.assertEqual(after['events'], [])
        self.assertEqual(after['state']['bodies']['C']['x'], '7/4')
        self.assertEqual(after['state']['tether']['broken'], False)
        self.assertEqual(before['version'], after['version'])
        # The rejected key leaves no event; the same beat can be retried and
        # an unrelated valid scene flow is unaffected.
        self.assertEqual(store.audit(self.path, self.scene)['result']['events_verified'], 0)

    def test_jog_respects_intact_tether_through_write_entry(self):
        # eC=eW=1, u=0 -> tensions 3/3 -> candidate v=(-1/2,-1/2).
        # C reaches upper stop at 1/2 s; W reaches its upper stop exactly at
        # 1 s; both end at (0,0) with zero velocity -> HELD generation 1.
        self.create(course_seed('tether-jog', eC=1, eW=1, xC='1/4', xW='1/2',
                                tether=dict(span=2, break_impulse='5/4')))
        step = self.write_result('step', 'jog-step', u=0, q=0)
        self.assertEqual(step['status'], 'HELD')
        self.assertEqual(step['frames']['C']['actual'], dict(x=0, v=0))
        self.assertEqual(step['frames']['W']['actual'], dict(x=0, v=0))

        # axis='W' jog from the W upper stop to x=3 would put the signed gap
        # at 3 - 0 = 3 > span 2: rejected, state and version untouched.
        self.rejects('PRECONDITION', self.write, 'jog', 'jog-bad', axis='W', x=3)
        self.assertEqual(self.show()['version'], 1)
        self.assertEqual(self.show()['state']['bodies']['W']['x'], 0)

        # Target x=1 keeps gap 1 <= span 2: the maintenance write commits.
        jog = self.write_result('jog', 'jog-ok', axis='W', x=1)
        self.assertEqual(jog['side'], 'W')
        self.assertEqual(jog['after'], 1)
        state = self.show()['state']
        self.assertEqual(state['bodies']['W']['x'], 1)
        self.assertEqual(state['bodies']['C']['x'], 0)
        self.assertEqual(state['tether']['broken'], False)
        self.assertEqual(store.audit(self.path, self.scene)['result']['events_verified'], 2)

    def test_flush_edge_with_outward_candidate_settled_at_time_zero(self):
        seed = course_seed('tether-flush', tether=dict(span='9/4', break_impulse='5/4'))
        data = inputs.seed(seed)
        state = bench.initial('joint', data)
        # Beat-start stored state: C flush at the upper stop and stationary.
        state['bodies']['C']['x'] = Fraction(0)
        state['bodies']['C']['v'] = Fraction(0)
        state['bodies']['W']['x'] = Fraction(2)
        state['bodies']['W']['v'] = Fraction(0)
        free = {'C': dict(x=Fraction(-1, 2), v=Fraction(-1, 2), direction=-1),
                'W': dict(x=Fraction(5, 2), v=Fraction(1, 2), direction=1)}
        sim = tether.simulate(state, free)
        contacts = sim['tether']['contacts']
        # The flush outward candidate is settled at t=0 immediately.
        first = contacts[0]
        self.assertEqual(first['kind'], 'HARD_STOP')
        self.assertEqual((first['t'], first['side']), (Fraction(0), 'C'))
        self.assertEqual(first['impulse'], 1)
        self.assertEqual(first['energy'], Fraction(1, 4))
        # Re-judging after that impulse: the tether tautens at t=1/2 on the
        # still-moving W and lifts C inward; the rest of the beat glides.
        self.assertEqual([(c['kind'], c['t']) for c in contacts[1:]],
                         [('TETHER_TAUT', Fraction(1, 2))])
        taut = contacts[1]
        self.assertEqual(taut['impulse'], Fraction(1, 2))
        self.assertEqual(state['bodies']['C'], dict(m=2, x=Fraction(1, 8), v=Fraction(1, 4)))
        self.assertEqual(state['bodies']['W'], dict(m=2, x=Fraction(19, 8), v=Fraction(1, 4)))

    def test_tether_seed_strict_format_and_build_time_span(self):
        # Equality at build time means already taut and is accepted.
        seed = course_seed('tether-seed-eq', xC='1/4', xW=2,
                           tether=dict(span='7/4', break_impulse=1))
        data = inputs.seed(seed)
        self.assertEqual(data['tether']['span'], Fraction(7, 4))
        # Span shorter than the initial signed gap is rejected.
        bad = course_seed('tether-seed-bad', tether=dict(span='1/2', break_impulse=1))
        with self.assertRaises(Rejected) as caught:
            inputs.seed(bad)
        self.assertEqual(caught.exception.result['error'], 'INPUT')
        # Float, boolean, duplicate-free strict fields and extra fields.
        for tether in (dict(span=1.5, break_impulse=1),
                       dict(span=True, break_impulse=1),
                       dict(span=2),
                       dict(span=2, break_impulse=1, extra=1)):
            with self.assertRaises(Rejected):
                inputs.seed(course_seed('tether-seed-fmt', tether=tether))
        # tether is joint-only.
        rope_seed = dict(scene='rope-tether', mode='rope', rule_version=1,
                         seed=dict(r=3, eC=0, eW=0,
                                   tether=dict(span=2, break_impulse=1)))
        with self.assertRaises(Rejected) as caught:
            inputs.seed(rope_seed)
        self.assertEqual(caught.exception.result['error'], 'MODE')

    def test_invariants_hold_on_group_receipts(self):
        self.create(course_seed('tether-inv1', tether=dict(span='9/4', break_impulse='5/4')))
        r1 = self.write_result('step', 'inv1-step', u=1, q=0)
        self._check_impulse_energy_invariants(r1)
        self.write_result('advance', 'inv1-adv')
        # Group 3 break scene: broken tether keeps each body's velocity.
        self.create(course_seed('tether-inv3', xC=1, xW='5/2',
                                tether=dict(span=2, break_impulse='3/4')))
        r3 = self.write_result('step', 'inv3-step', u=1, q=0)
        self._check_impulse_energy_invariants(r3)
        # Kinetic energy never grows across the beat (initial candidate KE).
        for result, masses in ((r1, dict(C=2, W=2)), (r3, dict(C=2, W=2))):
            pre = sum(masses[s] * Fraction(result['frames'][s]['candidate']['v']) ** 2 / 2
                      for s in 'CW')
            post = sum(masses[s] * Fraction(result['frames'][s]['actual']['v']) ** 2 / 2
                       for s in 'CW')
            self.assertLessEqual(post, pre)

    def _check_impulse_energy_invariants(self, result):
        masses = {s: result['frames'][s]['before']['m'] for s in 'CW'}
        for contact in result['tether']['contacts']:
            if contact['kind'] != 'TETHER_TAUT':
                continue
            if contact['broken']:
                self.assertEqual(contact['impulse'], 0)
                self.assertEqual(contact['energy'], 0)
                continue
            j = Fraction(contact['impulse'])
            c_before = Fraction(contact['v_before']['C'])
            w_before = Fraction(contact['v_before']['W'])
            # Equal and opposite impulses on the two bodies.
            self.assertEqual(Fraction(contact['v_after']['C']),
                             c_before + j / masses['C'])
            self.assertEqual(Fraction(contact['v_after']['W']),
                             w_before - j / masses['W'])
            rel = w_before - c_before
            self.assertEqual(Fraction(contact['energy']), j * rel / 2)
            self.assertGreaterEqual(j, 0)
        for contact in result['tether']['contacts']:
            if contact['kind'] == 'HARD_STOP':
                self.assertGreaterEqual(Fraction(contact['impulse']), 0)
                self.assertEqual(contact['v_after'], 0)


class TetherCliReopenTests(unittest.TestCase):
    """End-to-end CLI chain with a real process close/reopen between beats."""

    def test_cli_init_step_reopen_advance_show_audit(self):
        with TemporaryDirectory() as temp:
            work = Path(temp)
            db = work / 'cli-tether.db'
            seed = course_seed('cli-group1', tether=dict(span='9/4', break_impulse='5/4'))
            (work / 'seed.json').write_text(json.dumps(seed), encoding='utf-8')
            step_event = dict(scene='cli-group1', key='cli-step',
                             expected_version=0, expected_tick=0, u=1, q=0)
            (work / 'step.json').write_text(json.dumps(step_event), encoding='utf-8')
            advance_event = dict(scene='cli-group1', key='cli-advance',
                                 expected_version=1, expected_tick=1)
            (work / 'advance.json').write_text(json.dumps(advance_event), encoding='utf-8')

            def cli(*args):
                proc = subprocess.run(
                    [sys.executable, '-B', '-m', 'twinlift', '--db', str(db), *args],
                    cwd=str(ROOT), capture_output=True, text=True, timeout=60)
                self.assertEqual(proc.returncode, 0, proc.stderr + proc.stdout)
                return json.loads(proc.stdout)

            init = cli('init', '--seed', str(work / 'seed.json'))
            self.assertEqual(init['operation'], 'init')
            step = cli('step', '--input', str(work / 'step.json'))
            self.assertEqual(step['result']['status'], 'BRAKING')
            self.assertEqual(step['result']['frames']['C']['actual'],
                             dict(x='1/8', v='1/4'))
            # Separate process = the database is closed and reopened here.
            advance = cli('advance', '--input', str(work / 'advance.json'))
            self.assertEqual(advance['result']['frames']['C']['actual'],
                             dict(x='1/4', v='1/8'))
            self.assertEqual(advance['result']['frames']['W']['actual'],
                             dict(x='5/2', v='1/8'))
            show = cli('show', '--scene', 'cli-group1')
            first = show['events'][0]
            self.assertEqual(first['receipt']['result']['rope']['extension']['W'], '3/8')
            self.assertEqual(show['state']['tether']['broken'], False)
            audit = cli('audit', '--scene', 'cli-group1')
            self.assertEqual(audit['result']['events_verified'], 2)


if __name__ == '__main__':
    unittest.main()
