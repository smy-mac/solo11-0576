"""Shared integer-tier brake allocation for the joint teaching bench.

A joint scene may register the optional integer seed parameter
``shared_brake`` (1..4).  It is the total number of brake tiers that may
be assigned across both bodies on each brake tick.

Rules (exact rational arithmetic, ``dt = 1 s``):

* Each side receives a non-negative integer tier count ``k``; the sum of
  the two counts on a tick is at most the registered budget.
* Every tier reduces that side's absolute directed speed by one; the
  reduction stops at zero (``|v'| = max(0, |v| - k)``).  A stationary
  side always receives zero tiers.
* The body walks the tick with the decelerated directed speed
  (``x' = x + v'``).
* A complete table may use at most ``MAX_TICKS`` (six) brake ticks.
* Every tick end must be strictly inside the side's own stroke
  (``0 < x < B`` for the car C, ``0 < x < H`` for the counterweight W).
  Reaching a hard stop or the buffer and being zeroed there is never a
  valid stop: the search only accepts strictly interior tick ends and
  both bodies stationary after the last row.

Deterministic selection principle -- **car-first (轿体优先)**:

The solver is a complete memoized depth-first search over every legal
allocation row.  At each tick rows are ordered by ``(-kC, -kW)``: among
the rows that still admit a feasible finish within the remaining ticks,
the car receives the largest useful tier count first (so the car travels
the least possible distance while braking), and any remaining budget is
used for the counterweight.  The first complete table found under this
order is the one persisted with the fault generation and then redeemed
one row per ``advance``.  The reporting party never supplies or chooses
a strategy; the table is recomputed deterministically by ``audit``.

Scenes without ``shared_brake`` keep the original per-side seed ``b``
brake formula in :mod:`twinlift.bodies`.
"""
from fractions import Fraction
from functools import lru_cache

MAX_TICKS = 6
MIN_BUDGET = 1
MAX_BUDGET = 4
SIDES = ('C', 'W')


def as_fraction(value):
    """Normalize int/Fraction/string rational to :class:`Fraction`."""
    return value if isinstance(value, Fraction) else Fraction(value)


def valid_budget(value):
    """Return True only for a plain JSON-style integer in 1..4."""
    return type(value) is int and not isinstance(value, bool) and MIN_BUDGET <= value <= MAX_BUDGET


def decelerate(velocity, tiers):
    """Directed speed after ``tiers`` one-unit reductions of ``|v|``.

    Each tier subtracts exactly one from the absolute speed; the result is
    clamped at zero so a side never reverses.
    """
    velocity = as_fraction(velocity)
    tiers = int(tiers)
    if velocity == 0 or tiers <= 0:
        return velocity
    magnitude = max(Fraction(0), abs(velocity) - tiers)
    return magnitude if velocity > 0 else -magnitude


def candidates(bodies, gears):
    """Build free candidates for a shared-tier tick.

    The returned mapping has the same shape as
    :func:`twinlift.bodies.candidates` so :func:`twinlift.bodies.realize`
    and the rope feedback path can be reused unchanged.
    """
    result = {}
    for side in SIDES:
        body = bodies[side]
        velocity = decelerate(body['v'], gears[side])
        position = body['x'] + velocity
        result[side] = dict(x=position, v=velocity,
                            direction=(velocity > 0) - (velocity < 0))
    return result


def ceil_abs(speed):
    """Smallest non-negative integer ``k`` with ``max(0, |v|-k) == 0``."""
    magnitude = abs(as_fraction(speed))
    if magnitude == 0:
        return 0
    return (magnitude.numerator + magnitude.denominator - 1) // magnitude.denominator


def allocation_rows(v_c, v_w, budget):
    """All legal ``(kC, kW)`` rows for one tick under the car-first order.

    Tier counts beyond ``ceil(|v|)`` are useless (the speed is already
    zero), so enumeration stops there; the per-tick sum cap is enforced.
    """
    cap_c = min(int(budget), ceil_abs(v_c)) if as_fraction(v_c) != 0 else 0
    cap_w = min(int(budget), ceil_abs(v_w)) if as_fraction(v_w) != 0 else 0
    rows = [(k_c, k_w)
            for k_c in range(cap_c + 1)
            for k_w in range(cap_w + 1)
            if k_c + k_w <= int(budget)]
    # Car gets as many useful tiers as possible; ties give W more tiers.
    rows.sort(key=lambda row: (-row[0], -row[1]))
    return rows


def solve_plan(x_c, v_c, x_w, v_w, bound_c, bound_w, budget,
               max_ticks=MAX_TICKS):
    """Find the canonical feasible allocation table.

    Returns a list of ``[kC, kW]`` rows (one per brake tick), or ``None``
    when no table stops both bodies strictly inside their strokes within
    ``max_ticks`` ticks.  The search is complete: every legal row is
    explored unless a cached state already proved unreachable.
    """
    x_c, v_c = as_fraction(x_c), as_fraction(v_c)
    x_w, v_w = as_fraction(x_w), as_fraction(v_w)
    bound_c, bound_w = as_fraction(bound_c), as_fraction(bound_w)
    budget = int(budget)
    if not MIN_BUDGET <= budget <= MAX_BUDGET:
        raise ValueError(f'shared_brake budget must be in {MIN_BUDGET}..{MAX_BUDGET}')

    @lru_cache(maxsize=None)
    def search(cx_c, cv_c, cx_w, cv_w, left):
        if cv_c == 0 and cv_w == 0:
            return ()
        if left <= 0:
            return None
        for k_c, k_w in allocation_rows(cv_c, cv_w, budget):
            nv_c = decelerate(cv_c, k_c)
            nv_w = decelerate(cv_w, k_w)
            nx_c = cx_c + nv_c
            nx_w = cx_w + nv_w
            # Every tick end must be strictly inside the stroke.  Boundary
            # contact followed by zeroing cannot serve as the stop.
            if not (0 < nx_c < bound_c and 0 < nx_w < bound_w):
                continue
            suffix = search(nx_c, nv_c, nx_w, nv_w, left - 1)
            if suffix is not None:
                return ((k_c, k_w),) + suffix
        return None

    found = search(x_c, v_c, x_w, v_w, int(max_ticks))
    if found is None:
        return None
    return [[int(k_c), int(k_w)] for k_c, k_w in found]


def verify_plan(x_c, v_c, x_w, v_w, bound_c, bound_w, budget, schedule,
                max_ticks=MAX_TICKS):
    """Re-simulate a table and return per-tick trajectories.

    Raises :class:`ValueError` if the table violates the budget, the tick
    limit, the strict interior rule, the stationary-side rule, or fails
    to leave both bodies stationary.  Used by tests and as a defensive
    check on persisted tables; ``audit`` re-solves rather than trusting
    stored tables.
    """
    x_c, v_c = as_fraction(x_c), as_fraction(v_c)
    x_w, v_w = as_fraction(x_w), as_fraction(v_w)
    bound_c, bound_w = as_fraction(bound_c), as_fraction(bound_w)
    budget = int(budget)
    if not isinstance(schedule, (list, tuple)) or not schedule:
        raise ValueError('shared brake schedule must be a non-empty list of rows')
    if len(schedule) > int(max_ticks):
        raise ValueError('shared brake schedule exceeds the six-tick limit')

    current = {'C': (x_c, v_c), 'W': (x_w, v_w)}
    trajectory = []
    for index, row in enumerate(schedule, 1):
        if not isinstance(row, (list, tuple)) or len(row) != 2:
            raise ValueError(f'tick {index}: allocation row must be [kC, kW]')
        k_c, k_w = int(row[0]), int(row[1])
        if type(row[0]) is not int or type(row[1]) is not int:
            raise ValueError(f'tick {index}: tier counts must be integers')
        if k_c < 0 or k_w < 0 or k_c + k_w > budget:
            raise ValueError(f'tick {index}: allocation {row} exceeds budget {budget}')
        tick = dict(tick=index, allocation={'C': k_c, 'W': k_w}, sides={})
        for side, tiers, bound in (('C', k_c, bound_c), ('W', k_w, bound_w)):
            x, v = current[side]
            if v == 0 and tiers != 0:
                raise ValueError(f'tick {index}: stationary side {side} cannot receive tiers')
            nv = decelerate(v, tiers)
            nx = x + nv
            if not (0 < nx < bound):
                raise ValueError(
                    f'tick {index}: side {side} ends at {nx} outside strict stroke (0, {bound})')
            tick['sides'][side] = dict(x=nx, v=nv, displacement=nx - x)
            current[side] = (nx, nv)
        trajectory.append(tick)
    if current['C'][1] != 0 or current['W'][1] != 0:
        raise ValueError('schedule ends with a moving body')
    return trajectory


def budget_of(state):
    """Registered budget for a joint state, or None for the legacy path."""
    budget = state.get('joint', {}).get('shared_brake')
    return None if budget is None else int(budget)


def solve_state(state):
    """Solve the canonical table from the bodies/track actually booked."""
    budget = budget_of(state)
    if budget is None:
        return None
    track = state['track']
    car, weight = state['bodies']['C'], state['bodies']['W']
    return solve_plan(car['x'], car['v'], weight['x'], weight['v'],
                      track['B'], track['H'], budget)


def make_plan(state, schedule, generation):
    """Build the persisted plan object stored inside ``state['joint']``."""
    return dict(budget=int(budget_of(state)),
                schedule=[[int(k_c), int(k_w)] for k_c, k_w in schedule],
                next=0, generation=int(generation))


def plan_view(plan, executed=None):
    """Wire/ledger-friendly plain view of a persisted plan.

    ``executed`` is ``(index, kC, kW)`` for the tick just redeemed.
    """
    if not plan:
        return None
    view = dict(budget=int(plan['budget']),
                schedule=[[int(k_c), int(k_w)] for k_c, k_w in plan['schedule']],
                next=int(plan['next']), ticks_total=len(plan['schedule']))
    if executed is not None:
        index, k_c, k_w = executed
        view.update(tick=int(index) + 1,
                    allocation={'C': int(k_c), 'W': int(k_w)})
    return view
