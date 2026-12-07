"""Independent arithmetic for the public worksheets (no domain or storage imports)."""
import argparse
import json
from fractions import Fraction as Q
from pathlib import Path

PUBLIC = Path(__file__).resolve().parents[1]/'fixtures'/'benches.json'
SIDES = 'CW'


def rational(value):
    return Q(value) if type(value) is int or isinstance(value, str) and '/' in value else value


def on_wire(value):
    if isinstance(value, Q):
        return value.numerator if value.denominator == 1 else str(value)
    return value


class Worksheet:
    def __init__(self, seed):
        self.mode = seed['mode']
        self.p = {k: rational(v) for k, v in seed['seed'].items()}
        self.x = {s: self.p.get('x'+s) for s in SIDES}
        self.m = {s: self.p.get('m'+s) for s in SIDES}
        self.v = dict(C=Q(0), W=Q(0))
        self.e = {s: self.p.get('e'+s) for s in SIDES}
        self.compression = self.absorbed = self.end = self.slip = Q(0)
        self.generation = 0
        self.status = 'RUNNING'
        self.reindex = self.latched = self.clear = False

    def traction(self, mass, u, q):
        c = max(1, mass['C'] + self.e['C'] + u)
        w = max(1, mass['W'] + self.e['W'] - u)
        limit = min(c, w)*self.p['r']
        loss = max(0, max(c, w)-limit)
        sent = 0 if loss else q
        return dict(demand=dict(C=c,W=w), tension=dict(C=min(c,limit),W=min(w,limit)),
                    delivered=sent, slip=abs(q-sent)+loss, grip='SLIP' if loss else 'GRIP')

    def feedback(self, line, dc, dw):
        t = line['delivered']
        self.e = dict(C=max(0,self.e['C']+dc-t), W=max(0,self.e['W']+dw+t))
        self.slip += line.get('slip', 0)
        return dict(line, extension=self.e, slip_total=self.slip)

    def contact(self, mass, velocity):
        k = mass*velocity**2/2
        amount = min(k, self.p['F']*(self.p['L']-self.compression))
        self.compression += amount/self.p['F']
        self.absorbed += amount
        self.end += k-amount
        return dict(K=k, E_buffer=amount, E_end=k-amount, compression=self.compression,
                    reason='CONTACT' if amount == k else 'BOTTOM_OUT')

    def lock(self):
        self.generation += self.status == 'RUNNING'
        self.status = 'BRAKING' if any(self.v.values()) else 'HELD'

    def travel(self, op, data):
        line, tension = dict(delivered=0), None
        joint = self.mode == 'joint'
        if op == 'step':
            line = self.traction(self.m, data['u'], data['q'])
            self.reindex |= line['grip'] == 'SLIP'
            tension = line['tension']
        elif data.get('action') == 'drive':
            tension = {s: data['T'+s] for s in SIDES}
        before = self.x.copy()
        frames, energy = {}, {}
        trigger = False
        for s, bound in [('C','B'), ('W','H')]:
            start, velocity = self.x[s], self.v[s]
            if tension is None:
                b = self.p['b']
                speed = min(0, velocity+b) if velocity < 0 else max(0, velocity-b)
            else:
                speed = velocity+1-tension[s]/self.m[s]
            end = start+speed
            candidate = dict(x=end, v=speed)
            if op == 'step' and abs(speed) >= self.p['V']:
                trigger = True
            if speed < 0 and end <= 0 or speed > 0 and end >= self.p[bound]:
                if joint and s == 'C' and speed > 0:
                    energy[s] = self.contact(self.m[s], speed)
                    end = self.p[bound]+self.compression
                else:
                    energy[s] = dict(E_hard=self.m[s]*speed**2/2)
                    end = self.p[bound] if speed > 0 else 0
                speed, trigger = 0, True
            self.x[s], self.v[s] = end, speed
            frames[s] = dict(candidate=candidate, actual=dict(x=end,v=speed))
        result = dict(frames=frames, energy=energy, tension=tension)
        if joint:
            if trigger or op == 'advance':
                self.lock()
            result['rope'] = self.feedback(line, self.x['C']-before['C'], self.x['W']-before['W'])
        return result

    def run(self, op, data):
        d = {key: rational(value) for key, value in data.items()}
        result = {}
        if self.mode == 'joint':
            needed = 'RUNNING' if op in ('step','trip') else 'BRAKING' if op == 'advance' else 'HELD'
            if self.status != needed:
                raise ValueError('PRECONDITION')
        if op in ('step', 'advance', 'bodies'):
            result = self.travel(op, d)
        elif op == 'rope':
            line = self.traction({s: d['m'+s] for s in SIDES}, d['u'], d['q'])
            result['rope'] = self.feedback(line, d['dC'], d['dW'])
        elif op == 'safety':
            self.clear = not (d['contact'] or d['vC'] or d['vW'])
            self.latched |= max(abs(d['vC']),abs(d['vW'])) >= self.p['V']
            result['latched'] = self.latched
            result['energy'] = {'C': self.contact(d['mC'], d['vC'])} if d['contact'] else {}
        elif op == 'safety-release':
            if not self.clear or not (self.latched or self.compression):
                raise ValueError('PRECONDITION')
            self.latched, self.compression = False, 0
        elif op == 'trip':
            self.lock()
        elif op == 'jog':
            self.x['C'], self.reindex = d['xC'], True
        elif op == 'release':
            if not (self.compression and self.x['C'] < self.p['B']):
                raise ValueError('PRECONDITION')
            self.compression = 0
        elif op == 'load':
            self.m = {s: d['m'+s] for s in SIDES}
            self.reindex = True
        elif op == 'reindex':
            self.e = {s: self.x[s]-d['a'+s] for s in SIDES}
            self.reindex = False
        elif op == 'probe':
            line = self.traction(self.m, 0, 0)
            speed = {s: 1-line['tension'][s]/self.m[s] for s in SIDES}
            if self.reindex or any(speed.values()) or line['grip'] != 'GRIP':
                raise ValueError('PRECONDITION')
            result.update(credential=dict(tension=line['tension']), candidate={s: dict(v=speed[s]) for s in SIDES})
        elif op == 'reset':
            self.status = 'RUNNING'
        else:
            raise ValueError(f'unknown worksheet operation: {op}')
        result['status'] = self.status
        return dict(result=result, state=dict(joint=dict(generation=self.generation),
                    segments={s: dict(extension=self.e[s]) for s in SIDES}, latch=dict(latched=self.latched),
                    core=dict(compression=self.compression, buffer_total=self.absorbed, end_total=self.end)))


def recheck(path):
    with open(path, encoding='utf-8') as stream:
        cases = json.load(stream)
    count = 0
    for case in cases:
        worksheet = Worksheet(case['seed'])
        for i, event in enumerate(case['events'], 1):
            prefix = f'{case["seed"]["scene"]}.e{i}'
            try:
                result = worksheet.run(event['op'], event['data'])
            except ValueError as exc:
                if str(exc) == event.get('error'):
                    count += 1
                    continue
                raise ValueError(f'{prefix}.error: {exc}') from exc
            if 'error' in event:
                raise ValueError(f'{prefix}.error: expected {event["error"]}')
            for field, expected in event['check'].items():
                actual = result
                try:
                    for key in field.split('.'):
                        actual = actual[key]
                except KeyError as exc:
                    raise ValueError(f'{prefix}.{field}: missing field') from exc
                actual = on_wire(actual)
                if type(actual) != type(expected) or actual != expected:
                    raise ValueError(f'{prefix}.{field}: {actual!r} != {expected!r}')
                count += 1
    return dict(scenarios=len(cases), checks=count)


def main():
    parser = argparse.ArgumentParser(description='独立复算公开夹具')
    parser.add_argument('--fixtures', type=Path, default=PUBLIC)
    args = parser.parse_args()
    try:
        result = recheck(args.fixtures)
    except (ValueError, OSError) as exc:
        print(json.dumps(dict(error='RECHECK', blocker=str(exc)), ensure_ascii=False))
        return 2
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
