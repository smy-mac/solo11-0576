"""Traction and position feedback for two equivalent rope segments."""


def traction(groove, segments, masses, u, q):
    demand = {side: max(1, masses[side] + segments[side]['extension'] + sign*u)
              for side, sign in [('C', 1), ('W', -1)]}
    cap = groove['r'] * min(demand.values())
    tension = {side: min(value, cap) for side, value in demand.items()}
    gap = abs(demand['C']-demand['W']) - abs(tension['C']-tension['W'])
    delivered = q if gap == 0 else 0
    return dict(demand=demand, cap=cap, tension=tension, gap=gap, requested=q,
                delivered=delivered, grip='GRIP' if gap == 0 else 'SLIP',
                slip=abs(q-delivered)+gap)


def feedback(groove, segments, travel, entry=None):
    delivered = entry['delivered'] if entry else 0
    before = {side: segment['extension'] for side, segment in segments.items()}
    after = {side: max(0, before[side] + travel[side] + sign*delivered)
             for side, sign in [('C', -1), ('W', 1)]}
    for side, extension in after.items():
        segments[side]['extension'] = extension
    groove['slip_total'] += entry['slip'] if entry else 0
    return dict(entry or {}, delivered=delivered, displacement=travel, extension_before=before,
                extension=after, slip_total=groove['slip_total'])
