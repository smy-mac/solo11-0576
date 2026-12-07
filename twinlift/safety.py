"""Speed latch and exact contact energy allocation."""
from .bodies import kinetic


def overspeed(latch, velocities):
    sides = [side for side, speed in velocities.items() if abs(speed) >= latch['V']]
    if sides:
        latch['latched'] = True
    return sides


def absorb(core, mass, velocity):
    k = kinetic(mass, velocity)
    prior = core['compression']
    h = min(core['L']-prior, k/core['F'])
    absorbed = core['F']*h
    end = k-absorbed
    core['compression'] += h
    core['buffer_total'] += absorbed
    core['end_total'] += end
    return dict(K=k, E_buffer=absorbed, E_end=end, h=h, compression_before=prior,
                compression=core['compression'], reason='BOTTOM_OUT' if end else 'CONTACT')


def sample(latch, core, data):
    velocities = {side: data['v'+side] for side in 'CW'}
    sides = overspeed(latch, velocities)
    entry = absorb(core, data['mC'], velocities['C']) if data['contact'] else None
    return sides, entry
