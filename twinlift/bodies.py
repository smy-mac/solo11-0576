"""Free candidates and per-body realized frames."""
from fractions import Fraction


def candidates(bodies, track, tension=None):
    result = {}
    for side, body in bodies.items():
        v = body['v']
        if tension is None:
            v = (1 if v > 0 else -1) * max(0, abs(v)-track['b'])
        else:
            v += 1 - Fraction(tension[side])/body['m']
        result[side] = dict(x=body['x']+v, v=v, direction=(v > 0)-(v < 0))
    return result


def kinetic(mass, speed):
    return Fraction(mass) * speed**2 / 2


def realize(bodies, track, free, buffer=None):
    frames, energy = {}, {}
    for side, body in bodies.items():
        x, v = free[side]['x'], free[side]['v']
        limit = track['B' if side == 'C' else 'H']
        reason = None
        if v < 0 and x <= 0 or v > 0 and x >= limit:
            bound = 0 if v < 0 else limit
            if side == 'C' and v > 0 and buffer is not None:
                entry = buffer(body['m'], v)
                x, reason = limit + entry['compression'], entry['reason']
            else:
                k = kinetic(body['m'], v)
                x, reason = bound, 'HARD_STOP'
                entry = dict(reason=reason, K=k, E_hard=k, bound=bound)
            energy[side] = entry
            v = 0
        frames[side] = dict(before=dict(body), candidate=free[side], actual=dict(x=x, v=v),
                            displacement=x-body['x'], reason=reason)
        body.update(x=x, v=v)
    return frames, energy
