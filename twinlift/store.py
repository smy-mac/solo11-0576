"""Versioned SQLite state, atomic commits, and snapshot replay."""
import json
import sqlite3
from contextlib import contextmanager
from fractions import Fraction
from pathlib import Path
from tempfile import TemporaryDirectory

from . import bench, inputs
from .inputs import Rejected, dump, require

SCHEMA = '''
CREATE TABLE IF NOT EXISTS scene (
    id TEXT PRIMARY KEY, seed TEXT NOT NULL, version INTEGER NOT NULL, tick INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS entity (
    scene TEXT NOT NULL REFERENCES scene(id), kind TEXT NOT NULL, side TEXT NOT NULL,
    data TEXT NOT NULL, PRIMARY KEY(scene, kind, side)
);
CREATE TABLE IF NOT EXISTS event (
    scene TEXT NOT NULL REFERENCES scene(id), key TEXT NOT NULL, version INTEGER NOT NULL,
    tick INTEGER NOT NULL, physical INTEGER NOT NULL CHECK(physical IN (0,1)),
    op TEXT NOT NULL, input TEXT NOT NULL, receipt TEXT NOT NULL,
    PRIMARY KEY(scene,key), UNIQUE(scene,version)
);
CREATE UNIQUE INDEX IF NOT EXISTS physical_tick ON event(scene,tick) WHERE physical=1;
CREATE TABLE IF NOT EXISTS ledger (
    scene TEXT NOT NULL, version INTEGER NOT NULL, kind TEXT NOT NULL, side TEXT NOT NULL,
    data TEXT NOT NULL, PRIMARY KEY(scene,version,kind,side),
    FOREIGN KEY(scene,version) REFERENCES event(scene,version)
);
'''


def connect(path, readonly=False):
    filename = Path(path).resolve().as_uri() + '?mode=ro' if readonly else path
    db = sqlite3.connect(filename, uri=readonly, timeout=3, isolation_level=None)
    db.row_factory = sqlite3.Row
    db.execute('PRAGMA foreign_keys=ON')
    return db


@contextmanager
def session(path, readonly=False):
    db = connect(path, readonly)
    try:
        yield db
    finally:
        db.close()


def initialize(path):
    with session(path) as db:
        db.execute('PRAGMA journal_mode=WAL')
        version = db.execute('PRAGMA user_version').fetchone()[0]
        require(version in (0, 1), 'unsupported schema version', 'RULE')
        db.executescript('BEGIN IMMEDIATE;\n' + SCHEMA + '\nPRAGMA user_version=1;\nCOMMIT;')


@contextmanager
def transaction(db, immediate=True):
    db.execute('BEGIN IMMEDIATE' if immediate else 'BEGIN')
    try:
        yield
        db.commit()
    except BaseException:
        db.rollback()
        raise


def scene_row(db, scene):
    require(db.execute('PRAGMA user_version').fetchone()[0] == 1, 'unsupported schema version', 'RULE')
    row = db.execute('SELECT * FROM scene WHERE id=?', (scene,)).fetchone()
    require(row is not None, 'unknown scene', 'NOT_FOUND')
    return row


def save_state(db, scene, state):
    for kind, value in state.items():
        rows = value.items() if kind in ('segments', 'bodies') else [('', value)]
        db.executemany('INSERT INTO entity VALUES(?,?,?,?) ON CONFLICT(scene,kind,side) DO UPDATE SET data=excluded.data',
                       [(scene, kind, side, dump(item)) for side, item in rows])


def exact_state(value):
    if isinstance(value, dict):
        return {k: exact_state(v) for k, v in value.items()}
    if type(value) is int or isinstance(value, str) and '/' in value:
        return Fraction(value)
    return value


def stored_json(text, field, version):
    try:
        return json.loads(text)
    except ValueError as exc:
        raise Rejected('AUDIT_DIFFERENCE', 'invalid stored JSON', field=field, version=version) from exc


def get_state(db, scene, version):
    result = {}
    for row in db.execute('SELECT kind,side,data FROM entity WHERE scene=? ORDER BY kind,side', (scene,)):
        kind, side = row['kind'], row['side']
        data = stored_json(row['data'], '.'.join(filter(None, ('state', kind, side))), version)
        if side:
            result.setdefault(kind, {})[side] = data
        else:
            result[kind] = data
    return result


def create(path, obj):
    data = inputs.seed(obj)
    scene = obj['scene']
    canonical = dump(obj)
    with session(path) as db, transaction(db):
        previous = db.execute('SELECT seed,version,tick FROM scene WHERE id=?', (scene,)).fetchone()
        if previous:
            if previous['seed'] != canonical:
                raise Rejected('SEED_CONFLICT', 'scene seed differs', version=previous['version'])
        else:
            db.execute('INSERT INTO scene VALUES(?,?,0,0)', (scene, canonical))
            save_state(db, scene, bench.initial(obj['mode'], data))
    return dict(scene=scene, version=0, tick=0, operation='init', result={'mode': obj['mode']}, reasons=[])


def record(db, scene, version, result):
    groups = [(kind, result.get(kind, {})) for kind in ('frames', 'energy')]
    groups.extend((kind, {'': result[kind]})
                  for kind in ('rope', 'credential', 'sample', 'reasons', 'shared_brake')
                  if kind in result)
    db.executemany('INSERT INTO ledger VALUES(?,?,?,?,?)',
                   [(scene, version, kind, side, dump(data)) for kind, records in groups for side, data in records.items()])


def write(path, op, obj, before_commit=None):
    with session(path) as db, transaction(db):
        if isinstance(obj, dict) and isinstance(obj.get('scene'), str):
            scene = obj['scene']
            inputs.identifier(scene)
        else:
            raise Rejected('INPUT', 'scene')
        row = scene_row(db, scene)
        try:
            key = obj.get('key')
            inputs.identifier(key)
            canonical = dump(obj)
            prior = db.execute('SELECT op,input,receipt FROM event WHERE scene=? AND key=?', (scene, key)).fetchone()
            if prior:
                require(prior['op'] == op and prior['input'] == canonical, 'event key already used', 'KEY_CONFLICT')
                return json.loads(prior['receipt'])
            data = inputs.event(op, obj)
            require(data['expected_version'] == row['version'], 'expected_version', 'VERSION_CONFLICT')
            require(data['expected_tick'] == row['tick'], 'expected_tick', 'TICK_CONFLICT')
            require(row['version'] < 256, 'scene event limit', 'LIMIT')
            seed = json.loads(row['seed'])
            inputs.seed(seed)
            state = exact_state(get_state(db, scene, row['version']))
            version = row['version']+1
            physical = op in inputs.TICKS
            tick = row['tick']+physical
            result = bench.apply(seed['mode'], op, state, data, version)
            receipt = dict(scene=scene, version=version, tick=tick, operation=op, result=result, reasons=result['reasons'])
            db.execute('INSERT INTO event VALUES(?,?,?,?,?,?,?,?)',
                       (scene, key, version, tick, physical, op, canonical, dump(receipt)))
            record(db, scene, version, result)
            save_state(db, scene, state)
            db.execute('UPDATE scene SET version=?,tick=? WHERE id=?', (version, tick, scene))
            if before_commit is not None:
                before_commit()
            return inputs.wire(receipt)
        except Rejected as exc:
            exc.result['version'] = row['version']
            raise


def show(path, scene):
    inputs.identifier(scene)
    with session(path, readonly=True) as db, transaction(db, immediate=False):
        row = scene_row(db, scene)
        events, orphan = history(db, scene)
        return dict(scene=scene, seed=stored_json(row['seed'], 'seed', 0), version=row['version'], tick=row['tick'],
                    events=events, state=get_state(db, scene, row['version']), orphan_ledger=orphan)


def history(db, scene):
    events = []
    ledgers = {}
    for entry in db.execute('SELECT version,kind,side,data FROM ledger WHERE scene=? ORDER BY version,kind,side', (scene,)):
        ledgers.setdefault(entry['version'], []).append(line_view(entry, entry['version']))
    for event in db.execute('SELECT * FROM event WHERE scene=? ORDER BY version', (scene,)):
        events.append(event_view(event, ledgers.pop(event['version'], [])))
    return events, {str(v): entries for v, entries in ledgers.items()}


def stored_event(db, scene, version):
    event = db.execute('SELECT * FROM event WHERE scene=? AND version=?', (scene, version)).fetchone()
    ledger = db.execute('SELECT kind,side,data FROM ledger WHERE scene=? AND version=? ORDER BY kind,side',
                        (scene, version))
    return event_view(event, [line_view(line, version) for line in ledger])


def event_view(event, ledger):
    return dict(version=event['version'], key=event['key'], operation=event['op'],
                tick=event['tick'], physical=event['physical'], input=stored_json(event['input'], 'event.input', event['version']),
                receipt=stored_json(event['receipt'], 'event.receipt', event['version']), ledger=ledger)


def line_view(line, version):
    kind, side = line['kind'], line['side']
    return dict(kind=kind, side=side, data=stored_json(line['data'], f'ledger.{kind}.{side}', version))


def first_difference(left, right, field):
    if type(left) != type(right):
        return field
    if isinstance(left, dict):
        if left.keys() != right.keys():
            return f'{field}.{sorted(left.keys() ^ right.keys())[0]}'
        for key in sorted(left):
            difference = first_difference(left[key], right[key], f'{field}.{key}')
            if difference:
                return difference
    elif isinstance(left, list):
        for i, (a, b) in enumerate(zip(left, right)):
            difference = first_difference(a, b, f'{field}[{i}]')
            if difference:
                return difference
        if len(left) != len(right):
            return f'{field}.length'
    elif left != right:
        return field
    return None


def audit(path, scene):
    original = show(path, scene)

    def compare(left, right, field, version):
        difference = first_difference(left, right, field)
        if difference:
            raise Rejected('AUDIT_DIFFERENCE', difference, version=version, field=difference,
                           current_version=original['version'])

    with TemporaryDirectory() as temp:
        replay = Path(temp)/'replay.db'
        initialize(replay)
        def replay_action(action, version, field):
            try:
                return action()
            except Rejected as exc:
                raise Rejected('AUDIT_DIFFERENCE', exc.result['blocker'], version=version, field=field,
                               current_version=original['version']) from exc

        compare(original['seed'].get('scene') if isinstance(original['seed'], dict) else None, scene, 'seed.scene', 0)
        replay_action(lambda: create(replay, original['seed']), 0, 'seed')
        for index, event in enumerate(original['events'], 1):
            version = event['version']
            compare(version, index, 'event.version', index)
            if event['operation'] not in inputs.COMMANDS:
                raise Rejected('AUDIT_DIFFERENCE', 'unknown operation', version=version, field='event.operation',
                               current_version=original['version'])
            compare(event['input'].get('scene') if isinstance(event['input'], dict) else None,
                    scene, 'event.input.scene', version)
            receipt = replay_action(lambda: write(replay, event['operation'], event['input']), version, 'event.input')
            compare(receipt['version'], version, 'event.input.key', version)
            with session(replay, readonly=True) as db:
                replayed = stored_event(db, scene, version)
            compare(event, replayed, 'event', version)
        recreated = show(replay, scene)
        for field in ('version', 'tick', 'state', 'orphan_ledger'):
            compare(original[field], recreated[field], field, original['version'])
    return dict(scene=scene, version=original['version'], tick=original['tick'], operation='audit',
                result={'events_verified': len(original['events'])}, reasons=[])
