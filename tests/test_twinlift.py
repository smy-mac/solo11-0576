import concurrent.futures
import json
from contextlib import redirect_stdout
from io import StringIO
import sqlite3
import threading
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from twinlift import bench, bodies, demo, inputs, recheck, rope, safety, store
from twinlift.__main__ import main

ROOT = Path(__file__).resolve().parents[1]


class BenchTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)/'bench.sqlite'
        store.initialize(self.path)

    def seed(self, mode='joint', **changes):
        common = dict(B=4,H=8,L=1,F=2,V=1,b=1,r=1,eC=0,eW=0,xC=2,xW=2,mC=2,mW=2)
        common.update(changes)
        self.scene = mode
        seed = dict(scene=mode, mode=mode, rule_version=1,
                    seed={key: common[key] for key in inputs.GROUPS[mode].split()})
        store.create(self.path, seed)
        return seed

    def show(self):
        return store.show(self.path, self.scene)

    def payload(self, **data):
        now = self.show()
        return dict(scene=self.scene, key=f'v{now["version"]}', expected_version=now['version'],
                    expected_tick=now['tick'], **data)

    def write(self, op, **data):
        return store.write(self.path, op, self.payload(**data))['result']

    def rejects(self, error, call, *args, **kwargs):
        with self.assertRaises(inputs.Rejected) as caught:
            call(*args, **kwargs)
        self.assertEqual(caught.exception.result['error'], error)
        return caught.exception.result

    def test_actual_import_paths(self):
        for module in (bench, rope, bodies, safety, store):
            path = Path(module.__file__).resolve()
            print(path, flush=True)
            self.assertEqual(path.parent, ROOT/'twinlift')

    def test_public_demo_replay_and_independent_worksheet(self):
        first = demo.run(self.path)
        self.assertEqual(first, demo.run(self.path))
        self.assertEqual(len(first['scenarios']), 12)
        self.assertEqual(recheck.recheck(demo.FIXTURES), {'scenarios': 12, 'checks': 135})
        self.scene = 'beta-limit'
        self.assertIn({'code': 'OVERSPEED', 'side': 'C'}, self.show()['events'][0]['receipt']['reasons'])
        self.scene = 'gamma-short'
        self.assertEqual(self.show()['events'][0]['ledger'][0]['data']['E_end'], '5/8')

    def test_traction_low_side_switch_and_no_extension_debt(self):
        self.seed('rope', r=3)
        first = self.write('rope', mC=2,mW=2,u=-1,q=-1,dC=-2,dW=0)['rope']
        self.assertEqual(first['tension'], {'C': 1, 'W': 3})
        self.assertEqual(first['cap'], 3)
        self.assertEqual(first['extension'], {'C': 0, 'W': 0})
        second = self.write('rope', mC=2,mW=2,u=1,q=0,dC=1,dW=0)['rope']
        self.assertEqual(second['tension'], {'C': 3, 'W': 1})
        self.assertEqual(second['extension']['C'], 1)

    def test_capacity_exact_and_residual_contact(self):
        self.seed('safety', L='9/16', V='3/4')
        entry = self.write('safety', mC=4,vC='3/4',vW='-3/4',contact=True)
        self.assertEqual(entry['reasons'], [dict(code='OVERSPEED',side='C'), dict(code='OVERSPEED',side='W'), dict(code='CONTACT',side='C')])
        self.assertEqual(entry['energy']['C']['E_end'], 0)
        self.assertEqual(entry['energy']['C']['E_buffer'], '9/8')
        entry = self.write('safety', mC=4,vC='3/4',vW=0,contact=True)['energy']['C']
        self.assertEqual((entry['E_buffer'], entry['E_end']), (0, '9/8'))

    def test_two_sides_different_reasons_and_hard_stop_recovery(self):
        self.seed(xC='1/2',xW='15/2',r=3,V='1/2')
        result = self.write('step',u=1,q=0)
        self.assertEqual(result['status'], 'HELD')
        self.assertEqual(result['energy']['C']['E_hard'], '1/4')
        self.assertEqual(result['energy']['W']['bound'], 8)
        self.assertEqual(len(result['reasons']), 4)
        self.write('jog',axis='C',x=1)
        self.rejects('PRECONDITION', self.write, 'reindex', aC=1,aW=8)
        self.write('jog',axis='W',x=7)
        self.write('reindex',aC=1,aW=7)
        self.write('probe')
        self.write('reset')
        result = self.write('step',u=0,q=0)
        self.assertEqual(result['frames']['C']['actual'], dict(x=1,v=0))

    def test_contact_on_one_side_and_upper_stop_on_other(self):
        self.seed(xC='7/2',xW='1/2',mC=4,mW=2,r=3,V=1)
        result = self.write('step',u=-3,q=0)
        self.assertEqual(result['frames']['C']['reason'], 'CONTACT')
        self.assertEqual(result['frames']['W']['reason'], 'HARD_STOP')
        self.assertEqual(result['frames']['W']['actual'], dict(x=0,v=0))
        self.assertEqual(self.show()['state']['joint']['generation'], 1)

    def test_braking_contact_appends_to_same_generation(self):
        self.seed(xC='1/2', xW=2, H='11/4', r=3, V=4, b='1/4')
        first = self.write('step', u=1, q=0)
        self.assertEqual(first['status'], 'BRAKING')
        self.assertEqual(first['reasons'], [dict(code='HARD_STOP', side='C')])
        second = self.write('advance')
        self.assertEqual(second['status'], 'HELD')
        self.assertEqual(second['generation'], first['generation'])
        self.assertEqual(second['reasons'], [dict(code='HARD_STOP', side='W')])
        self.assertEqual(second['energy']['W']['E_hard'], '1/16')

    def test_recheck_locates_changed_public_number(self):
        cases = inputs.read(demo.FIXTURES)
        cases[0]['events'][0]['check']['result.rope.tension.C'] = 99
        altered = self.path.with_suffix('.json')
        altered.write_text(json.dumps(cases))
        with self.assertRaisesRegex(ValueError, r'alpha-grip.e1.result.rope.tension.C'):
            recheck.recheck(altered)

    def test_independent_brake_clamps_without_reversal(self):
        self.seed('bodies')
        self.write('bodies',action='drive',TC=3,TW=1)
        result = self.write('bodies',action='brake')
        self.assertEqual(result['frames']['C']['actual'], dict(x='3/2',v=0))
        self.assertEqual(result['frames']['W']['actual'], dict(x='5/2',v=0))
        self.assertEqual(result['energy'], {})

    def test_stale_credential_after_load_and_failed_probe_is_nonmutating(self):
        self.seed(r=3)
        self.write('trip')
        self.write('probe')
        self.write('load',mC=1,mW=2)
        before = self.show()
        rejection = self.rejects('PRECONDITION', self.write, 'reset')
        self.assertIn('stale', rejection['blocker'])
        self.rejects('PRECONDITION', self.write, 'probe')
        self.assertEqual(self.show(), before)
        self.write('reindex',aC=1,aW=2)
        rejection = self.rejects('PRECONDITION', self.write, 'probe')
        self.assertIn('candidate', rejection['blocker'])
        self.write('reindex',aC=2,aW=2)
        self.write('probe')
        self.write('reset')

    def test_validation_mode_retries_versions_ticks_and_scene_seed(self):
        seed = self.seed('rope')
        self.assertEqual(store.create(self.path, seed)['version'], 0)
        modified = dict(seed, seed=dict(seed['seed'],r=2))
        self.rejects('SEED_CONFLICT',store.create,self.path,modified)
        self.rejects('MODE',self.write,'step',u=0,q=0)
        first = self.payload(mC=2,mW=2,u=0,q=0,dC=0,dW=0)
        for corrupt in ({'u': True}, {'q':'2/4'}, {'q':'0/1'}, {'q':'1/1001'}, {'dC':21}, {'mW':0}, {'extra':1}):
            self.rejects('INPUT',store.write,self.path,'rope',dict(first,**corrupt))
        self.assertEqual(self.show()['version'], 0)
        receipt = store.write(self.path,'rope',first)
        self.assertEqual(store.write(self.path,'rope',dict(reversed(list(first.items())))), receipt)
        self.rejects('KEY_CONFLICT',store.write,self.path,'rope',dict(first,q=1))
        self.rejects('VERSION_CONFLICT',store.write,self.path,'rope',dict(first,key='new'))
        self.rejects('TICK_CONFLICT',store.write,self.path,'rope',dict(first,key='new',expected_version=1))
        self.assertEqual(self.show()['version'], 1)

    def test_event_limit_and_idempotent_retry_at_limit(self):
        self.seed('rope')
        for i in range(256):
            event = dict(scene='rope',key=f'event-{i}',expected_version=i,expected_tick=i,
                         mC=1,mW=1,u=0,q=0,dC=20,dW=-20)
            receipt = store.write(self.path,'rope',event)
        self.assertEqual(receipt['result']['rope']['extension']['C'], 5120)
        self.assertEqual(store.write(self.path,'rope',event),receipt)
        self.rejects('LIMIT',store.write,self.path,'rope',dict(event,key='new',expected_version=256,expected_tick=256))

    def test_concurrent_connections_single_winner(self):
        self.seed()
        barrier = threading.Barrier(2)
        def contest(key):
            barrier.wait(timeout=5)
            try:
                store.write(self.path,'step',dict(scene=self.scene,key=key,expected_version=0,expected_tick=0,u=0,q=0))
                return 'COMMITTED'
            except inputs.Rejected as exc:
                return exc.result['error']
        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            self.assertCountEqual(pool.map(contest,['left','right']),['COMMITTED','VERSION_CONFLICT'])
        self.assertEqual(len(self.show()['events']),1)

    def test_rollback_reopen_and_audit_first_tampered_field(self):
        self.seed(xC='7/2',mC=4,mW=1,L='1/4')
        data = self.payload(u=0,q=0)
        initial = self.show()
        with self.assertRaises(sqlite3.OperationalError):
            store.write(self.path,'step',data,demo.interrupted)
        self.assertEqual(self.show(),initial)
        result = store.write(self.path,'step',data)
        self.assertEqual(store.write(self.path,'step',data),result)
        self.write('jog',xC=3)
        before = self.show()
        raw = self.path.read_bytes()
        self.assertEqual(store.audit(self.path,self.scene)['result']['events_verified'],2)
        self.assertEqual(self.show(),before)
        self.assertEqual(self.path.read_bytes(),raw)
        with store.session(self.path) as db:
            db.execute("UPDATE ledger SET data=json_set(data,'$.E_end',0) WHERE kind='energy'")
            db.execute("UPDATE event SET op='nope' WHERE version=2")
        tampered = self.show()
        error = self.rejects('AUDIT_DIFFERENCE',store.audit,self.path,self.scene)
        self.assertEqual(error['version'],1)
        self.assertTrue(error['field'].endswith('.E_end'))
        self.assertEqual(self.show(),tampered)

    def test_cli_json_contract(self):
        seed = self.seed('rope')
        file = self.path.with_suffix('.json')
        def cli(*args):
            output = StringIO()
            with redirect_stdout(output):
                status = main(['--db', str(self.path), *args])
            return status, json.loads(output.getvalue())

        file.write_text(json.dumps(seed))
        self.assertEqual(cli('init', '--seed', str(file))[0], 0)
        file.write_text('{"scene":"rope","scene":"other"}')
        status, error = cli('rope', '--input', str(file))
        self.assertEqual(status, 2)
        self.assertIn('duplicate', error['blocker'])
        file.write_text(json.dumps(self.payload(mC=2,mW=2,u=0,q=0,dC=0,dW=0)))
        self.assertEqual(cli('rope', '--input', str(file))[0], 0)
        self.assertEqual(cli('show', '--scene', 'rope')[1]['tick'], 1)
