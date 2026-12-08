"""Strict wire format for the teaching bench."""
import json
import re
from fractions import Fraction


class Rejected(Exception):
    def __init__(self, code, blocker, **details):
        self.result = dict(error=code, blocker=blocker, **details)
        super().__init__(blocker)


def require(condition, blocker, code='INPUT'):
    if not condition:
        raise Rejected(code, blocker)


def pairs(entries):
    result = {}
    for key, value in entries:
        require(key not in result, f'duplicate field: {key}')
        result[key] = value
    return result


def invalid_number(value):
    raise Rejected('INPUT', f'invalid JSON number: {value}')


def read(path):
    try:
        with open(path, encoding='utf-8') as stream:
            return json.load(stream, object_pairs_hook=pairs, parse_float=invalid_number,
                             parse_constant=invalid_number)
    except (OSError, ValueError, RecursionError) as exc:
        raise Rejected('INPUT', str(exc)) from exc


def wire(value):
    if isinstance(value, Fraction):
        return int(value) if value.denominator == 1 else str(value)
    if isinstance(value, dict):
        return {key: wire(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [wire(item) for item in value]
    return value


def dump(value):
    return json.dumps(wire(value), sort_keys=True, ensure_ascii=False, separators=(',', ':'))


def fields(value, names):
    require(isinstance(value, dict), 'expected object')
    missing, extra = set(names) - value.keys(), value.keys() - set(names)
    require(not (missing or extra), f'missing={sorted(missing)}, extra={sorted(extra)}')


def identifier(value):
    require(isinstance(value, str) and re.fullmatch(r'[A-Za-z0-9_-]{1,64}', value), 'invalid identifier')


def number(value, key, lower=None, upper=None, integer=False, open_lower=False):
    if type(value) is int:
        result = Fraction(value)
    else:
        require(not integer and isinstance(value, str) and re.fullmatch(r'-?[1-9][0-9]*/[1-9][0-9]{0,3}', value), key)
        try:
            result = Fraction(value)
        except ValueError as exc:
            raise Rejected('INPUT', key) from exc
        require(1 < result.denominator <= 1000 and str(result) == value, key)
    require(lower is None or (result > lower if open_lower else result >= lower), key)
    require(upper is None or result <= upper, key)
    return result


GROUPS = {'rope': 'r eC eW', 'bodies': 'mC mW xC xW B H b', 'safety': 'V L F'}
GROUPS['joint'] = ' '.join(GROUPS.values())
EXTRA = {'step': 'u q', 'rope': 'mC mW u q dC dW', 'safety': 'mC vC vW contact',
         'load': 'mC mW', 'reindex': 'aC aW', 'trip': '', 'advance': '', 'release': '',
         'probe': '', 'reset': '', 'safety-release': ''}
TICKS = {'step', 'rope', 'bodies', 'safety', 'advance'}
COMMANDS = sorted(EXTRA.keys() | {'jog', 'bodies'})
BOUNDS = {'r': (1, 8), 'B': (1, 20), 'H': (1, 20), 'eC': (0, 20), 'eW': (0, 20),
          'V': (0, 4), 'L': (0, 4), 'b': (0, 4), 'F': (0, 20), 'u': (-8, 8), 'q': (-4, 4),
          'dC': (-20, 20), 'dW': (-20, 20), 'vC': (-20, 20), 'vW': (-20, 20),
          'TC': (0, 100), 'TW': (0, 100), 'mC': (1, 20), 'mW': (1, 20),
          'expected_version': (0, None), 'expected_tick': (0, None)}


def measures(obj):
    result = {}
    for key, value in obj.items():
        if key in {'scene', 'key'}:
            identifier(value)
        elif key == 'contact':
            require(type(value) is bool, key)
        elif key != 'action' and key != 'axis':
            value = number(value, key, *BOUNDS.get(key, (0, None)),
                           integer=key in {'mC', 'mW', 'expected_version', 'expected_tick'},
                           open_lower=key in {'V', 'L', 'b', 'F'})
        result[key] = value
    return result


def seed(obj):
    fields(obj, ['scene', 'mode', 'rule_version', 'seed'])
    identifier(obj['scene'])
    require(type(obj['rule_version']) is int and obj['rule_version'] == 1, 'rule_version', 'RULE')
    mode = obj['mode']
    require(isinstance(mode, str) and mode in GROUPS, 'mode', 'MODE')
    raw_seed = obj['seed']
    require(isinstance(raw_seed, dict), 'seed')
    names = GROUPS[mode].split()
    missing = set(names) - raw_seed.keys()
    require(not missing, f'missing={sorted(missing)}')
    extra = set(raw_seed) - set(names)
    require(not extra or extra == {'tether'}, f'extra={sorted(extra)}')
    if extra:
        require(mode == 'joint', 'tether is only available in joint mode', 'MODE')
    data = measures({key: value for key, value in raw_seed.items() if key != 'tether'})
    if mode in {'bodies', 'joint'}:
        for side, bound in [('C', 'B'), ('W', 'H')]:
            require(0 < data['x'+side] < data[bound], 'x'+side)
    tether_raw = raw_seed.get('tether')
    if tether_raw is not None:
        require(isinstance(tether_raw, dict), 'tether')
        fields(tether_raw, ['span', 'break_impulse'])
        span = number(tether_raw['span'], 'tether.span', lower=0, open_lower=True)
        break_impulse = number(tether_raw['break_impulse'], 'tether.break_impulse',
                               lower=0, open_lower=True)
        require(data['xW'] - data['xC'] <= span, 'tether.span must cover xW-xC at scene start')
        data['tether'] = dict(span=span, break_impulse=break_impulse)
    return data


def event(op, obj):
    require(isinstance(obj, dict), 'expected object')
    if op == 'jog':
        extra = 'axis x' if 'axis' in obj else 'xC'
        if 'axis' in obj:
            require(obj['axis'] in ('C', 'W'), 'axis')
    elif op == 'bodies':
        require(obj.get('action') in ('drive', 'brake'), 'action')
        extra = 'action TC TW' if obj['action'] == 'drive' else 'action'
    else:
        extra = EXTRA[op]
    fields(obj, ('scene key expected_version expected_tick ' + extra).split())
    data = measures(obj)
    if op == 'safety' and data['contact']:
        require(data['vC'] > 0, 'contact requires vC > 0')
    return data
