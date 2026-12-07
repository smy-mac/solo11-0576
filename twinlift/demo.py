"""Run public scenarios against the real transaction service."""
from pathlib import Path
from sqlite3 import OperationalError

from . import store
from .inputs import Rejected, read

FIXTURES = Path(__file__).resolve().parent.parent/'fixtures'/'benches.json'


def lookup(values, path):
    for key in path.split('.'):
        values = values[key]
    return values


def verify(values, checks, label):
    for field, expected in checks.items():
        try:
            actual = lookup(values, field)
        except KeyError as exc:
            raise Rejected('FIXTURE', f'{label}.{field} missing') from exc
        if type(actual) != type(expected) or actual != expected:
            raise Rejected('FIXTURE', f'{label}.{field}: {actual!r} != {expected!r}')


def interrupted():
    raise OperationalError('demo interruption before commit')


def run(path):
    store.initialize(path)
    results = []
    for case in read(FIXTURES):
        seed = case['seed']
        scene = seed['scene']
        store.create(path, seed)
        version = tick = 0
        snapshot = store.show(path, scene)
        existing = {event['key']: event for event in snapshot['events']}
        checks = []
        for i, event in enumerate(case['events']):
            key, op = f'e{i+1}', event['op']
            data = dict(scene=scene, key=key, expected_version=version, expected_tick=tick, **event['data'])
            if event.get('interrupt') and key not in existing:
                before = store.show(path, scene)
                try:
                    store.write(path, op, data, interrupted)
                except OperationalError as exc:
                    if str(exc) != 'demo interruption before commit':
                        raise
                else:
                    raise Rejected('FIXTURE', f'{scene}.{key} interruption did not occur')
                if store.show(path, scene) != before:
                    raise Rejected('FIXTURE', f'{scene}.{key} rollback changed facts')
            # Re-evaluate failed historical attempts in the independent replay below.
            if 'error' in event and snapshot['version'] > version:
                continue
            try:
                receipt = store.write(path, op, data)
            except Rejected as exc:
                if exc.result['error'] != event.get('error'):
                    raise
                continue
            if 'error' in event:
                raise Rejected('FIXTURE', f'{scene}.{key} failed to reject')
            version, tick = receipt['version'], receipt['tick']
            if event.get('retry') and store.write(path, op, data) != receipt:
                raise Rejected('FIXTURE', f'{scene}.{key} retry differs')
            checks.append((key, receipt, event['check']))
            if key not in existing:
                verify(dict(receipt, state=store.show(path, scene)['state']), event['check'], f'{scene}.{key}')
        verify_history(case, checks, store.show(path, scene))
        results.append(store.audit(path, scene))
    return dict(operation='demo', scenarios=results)


def verify_history(case, checks, actual):
    from tempfile import TemporaryDirectory

    with TemporaryDirectory() as temp:
        path = Path(temp)/'demo.db'
        store.initialize(path)
        seed = case['seed']
        scene = seed['scene']
        store.create(path, seed)
        version = tick = 0
        by_key = {key: (receipt, expected) for key, receipt, expected in checks}
        for i, event in enumerate(case['events'], 1):
            key = f'e{i}'
            data = dict(scene=scene, key=key, expected_version=version, expected_tick=tick, **event['data'])
            try:
                result = store.write(path, event['op'], data)
            except Rejected as exc:
                if exc.result['error'] != event.get('error'):
                    raise
                continue
            if key not in by_key or by_key[key][0] != result:
                raise Rejected('FIXTURE', f'{scene}.{key} receipt differs')
            version, tick = result['version'], result['tick']
            verify(dict(result, state=store.show(path, scene)['state']), by_key[key][1], f'{scene}.{key}')
        if actual != store.show(path, scene):
            raise Rejected('FIXTURE', f'{scene} stored history differs')
