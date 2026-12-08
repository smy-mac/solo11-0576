"""Segmented exact-rational collision solver for the optional test tether course.

The tether course is enabled by an optional ``tether`` block in a ``joint`` seed
(``span`` and ``break_impulse``).  Coordinates keep the platform convention:
downward is positive for both bodies, the upper stop is ``x = 0`` and the
counterweight lower stop is ``x = H``; the car lower bound ``B`` is the buffer
contact point.  The tether measure is the signed relative distance
``d = xW - xC`` and an intact tether only constrains ``d <= span``.

Beat rule (shared with the rest of the joint platform):

* ``step``/``advance`` first apply :func:`twinlift.bodies.candidates`, i.e. the
  beat-start velocity update of ``bodies.py`` (rope drive for ``step``, brake
  deceleration for ``advance``).  The updated velocity is the uniform velocity
  of the first contact-free segment.
* Event times are found with exact rationals: a hard stop, the tether
  tautening, or the car reaching buffer point ``B``.
* After every impulse the remaining time and the new velocities are scanned
  again, so cascaded contacts and zero-time re-closure are handled in order.
* A contact exactly at the beat end and a constraint already flush at the beat
  start with outward velocity are both settled inside the current beat.

Fixed simultaneous-contact principle (implementation decision, pinned by the
public group with ``span=9/4`` / ``break_impulse=5/4``): at one contact instant
all active non-bouncy hard stops are settled first (perfectly inelastic,
inward-only impulses); the intact tether is then settled as a perfectly
inelastic taut constraint using the post-hard-stop velocities.  The tether
trial impulse is computed for that contact; when it is strictly greater than
``break_impulse`` the tether is removed at the contact instant and contributes
no realized impulse or energy.  Equality with the threshold keeps the tether
intact.  Only finally realized velocities, impulses and dissipation are
reported; the over-limit trial survives solely as the break basis.

If the segmented trajectory reaches the car buffer point ``B`` the whole beat
is aborted with :class:`~twinlift.inputs.Rejected`; the transaction service
rolls the write back, leaving positions, tether state and accounts untouched.
"""
from fractions import Fraction

from .inputs import Rejected

BEAT = Fraction(1)
MAX_ITERATIONS = 10000


def rational(value):
    """Coerce stored JSON values (ints or fraction strings) to Fraction."""
    return value if isinstance(value, Fraction) else Fraction(value)


def required_tether_impulse(masses, rel_speed):
    """Tensile impulse that kills separating relative speed on a taut tether.

    Impulse directions are ``+J`` on C (pulled toward W, increasing x) and
    ``-J`` on W.  Post-settlement ``vW' - vC' = 0`` gives
    ``J = rel / (1/mC + 1/mW)`` with ``rel = vW - vC``.
    """
    return rel_speed / (Fraction(1) / masses['C'] + Fraction(1) / masses['W'])


def tether_dissipation(impulse, rel_speed):
    """Energy lost by the inelastic tether capture: ``J * rel / 2``."""
    return impulse * rel_speed / 2


def simulate(state, free):
    """Run one ``step``/``advance`` beat on a tether-enabled joint scene.

    ``free`` is the :func:`twinlift.bodies.candidates` result; its per-side
    ``v`` is the beat-start-updated uniform velocity for the first segment and
    its ``x`` is the naive whole-second endpoint kept for the receipt frame.

    The bodies in ``state`` are updated to their beat-end positions/velocities
    on success.  A buffer-``B`` reach raises :class:`Rejected` and mutates
    nothing durable (the caller's transaction is rolled back).

    Returns a dict with ``frames`` (same shape as ``bodies.realize``),
    side-keyed aggregated ``energy`` lines for the hard stops, the full
    ``tether`` report with the ordered contact timeline and totals, and the
    trigger flags used by the bench orchestration.
    """
    bodies = state['bodies']
    track = state['track']
    config = state['tether']

    span = rational(config['span'])
    break_impulse = rational(config['break_impulse'])
    broken = bool(config.get('broken', False))

    mass = {side: rational(bodies[side]['m']) for side in 'CW'}
    x = {side: rational(bodies[side]['x']) for side in 'CW'}
    velocity = {side: rational(free[side]['v']) for side in 'CW'}
    start_x = dict(x)
    before = {side: dict(bodies[side]) for side in 'CW'}

    bound_b = rational(track['B'])
    bound_h = rational(track['H'])

    contacts = []
    energy = {}
    hard_impulse = {'C': Fraction(0), 'W': Fraction(0)}
    hard_energy = {'C': Fraction(0), 'W': Fraction(0)}
    tether_impulse_total = Fraction(0)
    tether_energy_total = Fraction(0)
    broke_this_beat = False

    elapsed = Fraction(0)
    remaining = BEAT
    iterations = 0

    def gap():
        return x['W'] - x['C']

    def settle_hard(side, bound, contact_time):
        """Perfectly inelastic hard stop: outward velocity is killed."""
        before_v = velocity[side]
        if bound == 0:
            # Moving toward the upper stop: before_v < 0, inward impulse is +x.
            impulse = mass[side] * (-before_v)
        else:
            # Moving toward a lower stop (W/H here; C/B is the buffer abort).
            # before_v > 0, inward impulse is -x on the body momentum balance,
            # reported as a positive magnitude.
            impulse = mass[side] * before_v
        dissipated = mass[side] * before_v * before_v / 2
        velocity[side] = Fraction(0)
        x[side] = rational(bound)
        record = dict(kind='HARD_STOP', side=side, t=contact_time, bound=rational(bound),
                      impulse=impulse, energy=dissipated,
                      v_before=before_v, v_after=Fraction(0), x=rational(bound))
        contacts.append(record)
        hard_impulse[side] += impulse
        hard_energy[side] += dissipated
        return record

    def settle_tether(contact_time):
        """Trial the intact tether, apply it, or break it past the threshold."""
        nonlocal broken, broke_this_beat, tether_impulse_total, tether_energy_total
        distance = gap()
        rel = velocity['W'] - velocity['C']
        required = required_tether_impulse(mass, rel)
        record = dict(kind='TETHER_TAUT', t=contact_time, span=span,
                      xC=x['C'], xW=x['W'],
                      v_before=dict(C=velocity['C'], W=velocity['W']),
                      required_impulse=required, break_impulse=break_impulse)
        if required > break_impulse:
            # Over-limit trial is only the break basis: no tether impulse or
            # dissipation is finally realized at this instant.
            broken = True
            broke_this_beat = True
            config['broken'] = True
            record.update(broken=True, impulse=Fraction(0), energy=Fraction(0),
                          v_after=dict(C=velocity['C'], W=velocity['W']))
        else:
            impulse = required
            velocity['C'] += impulse / mass['C']
            velocity['W'] -= impulse / mass['W']
            dissipated = tether_dissipation(impulse, rel)
            tether_impulse_total += impulse
            tether_energy_total += dissipated
            record.update(broken=False, impulse=impulse, energy=dissipated,
                          v_after=dict(C=velocity['C'], W=velocity['W']))
        contacts.append(record)
        return record

    while True:
        iterations += 1
        require_iteration_bound(iterations)

        events = []  # (time-to-event, tie priority, kind, side, bound)
        for side in 'CW':
            lower = bound_b if side == 'C' else bound_h
            if velocity[side] < 0:
                # Toward the upper hard stop at x = 0.
                tau = Fraction(0) if x[side] <= 0 else x[side] / (-velocity[side])
                if tau <= remaining:
                    events.append((tau, 0, 'HARD', side, Fraction(0)))
            elif velocity[side] > 0:
                if side == 'C':
                    # Reaching B means entering the car buffer point: the
                    # tether course does not model buffer compression, so the
                    # whole beat is rolled back.
                    tau = Fraction(0) if x[side] >= bound_b else (bound_b - x[side]) / velocity[side]
                    if tau <= remaining:
                        events.append((tau, 2, 'BUFFER_B', side, bound_b))
                else:
                    tau = Fraction(0) if x[side] >= bound_h else (bound_h - x[side]) / velocity[side]
                    if tau <= remaining:
                        events.append((tau, 0, 'HARD', side, bound_h))

        if not broken:
            distance = gap()
            rel = velocity['W'] - velocity['C']
            if distance < span and rel > 0:
                tau = (span - distance) / rel
                if tau <= remaining:
                    events.append((tau, 1, 'TETHER', None, span))
            elif distance == span and rel > 0:
                # Already taut at the segment start and still separating.
                events.append((Fraction(0), 1, 'TETHER', None, span))
            # distance == span with rel <= 0 means the strap is slackening or
            # neutral; free motion may carry it inside the span again.
            # distance > span cannot persist: seed validation and the jog
            # guard enforce the constraint, and every settlement restores it.

        if not events:
            # Contact-free glide over the rest of the second.
            for side in 'CW':
                x[side] += velocity[side] * remaining
            elapsed += remaining
            remaining = Fraction(0)
            break

        events.sort(key=lambda event: (event[0], event[1]))
        tau = events[0][0]
        cluster = [event for event in events if event[0] == tau]

        if any(kind == 'BUFFER_B' for _, _, kind, _, _ in cluster):
            raise Rejected('RULE',
                           'car reaches buffer point B on the segmented path; whole beat rolled back',
                           field='tether.buffer')

        # Advance the whole cluster to the common contact instant.
        for side in 'CW':
            x[side] += velocity[side] * tau
        elapsed += tau
        remaining -= tau
        contact_time = elapsed

        # Fixed principle: hard stops (priority 0) before the tether (1).
        for _, priority, kind, side, bound in sorted(cluster, key=lambda event: event[1]):
            if kind == 'HARD':
                settle_hard(side, bound, contact_time)
            elif kind == 'TETHER':
                settle_tether(contact_time)

        if remaining <= 0:
            break
        # Otherwise re-scan with the new velocities and residual time; any
        # re-closed constraint shows up as a zero-time event next iteration.

    # Commit the segmented trajectory to the bodies (the transaction commits
    # together with the receipt/ledger after bench returns).
    for side in 'CW':
        bodies[side]['x'] = x[side]
        bodies[side]['v'] = velocity[side]

    for side in 'CW':
        if hard_energy[side] != 0:
            side_bound = bound_b if side == 'C' else bound_h
            energy[side] = dict(reason='HARD_STOP', K=hard_energy[side],
                                E_hard=hard_energy[side], bound=side_bound,
                                impulse=hard_impulse[side],
                                contacts=[record for record in contacts
                                          if record['kind'] == 'HARD_STOP' and record['side'] == side])

    frames = {}
    for side in 'CW':
        frames[side] = dict(before=before[side], candidate=free[side],
                            actual=dict(x=x[side], v=velocity[side]),
                            displacement=x[side] - start_x[side],
                            reason='HARD_STOP' if hard_energy[side] != 0 else None)

    report = dict(span=span, break_impulse=break_impulse, broken=broken,
                  broke_this_beat=broke_this_beat, contacts=contacts,
                  impulse=dict(hard=hard_impulse, tether=tether_impulse_total),
                  energy=dict(hard=hard_energy, tether=tether_energy_total,
                              total=sum(hard_energy.values(), Fraction(0)) + tether_energy_total))
    return dict(frames=frames, energy=energy, tether=report,
                hard_sides=[side for side in 'CW' if hard_energy[side] != 0],
                broke=broke_this_beat, final_v=dict(velocity))


def require_iteration_bound(iterations):
    if iterations > MAX_ITERATIONS:
        raise Rejected('RULE', 'tether segmented contact loop failed to converge')
