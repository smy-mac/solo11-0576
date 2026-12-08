"""Exact self-consistent interval settlement for joint ``step``.

The ordinary ``step`` protocol (see :mod:`twinlift.bench`) evaluates traction
from the extension at the *start* of the beat, then integrates the bodies and
only afterwards feeds the realized displacement back into the rope segments.

A ``step`` message carrying an optional closed ``u_range`` uses this module
instead.  For every instruction value ``u`` in the interval the grip judgment
must be made on the extension *after* the beat's own realized displacement
and actual delivery have updated it.  Tension, delivered rope, displacement
and extension therefore form one self-consistent group.

The solver enumerates every discrete piecewise regime (which ``max(1, ...)``
demand floor and ``max(0, ...)`` extension floor is active, grip versus
slip, and which demand is the groove minimum).  Inside one regime all
equations are linear over :class:`fractions.Fraction`; a critical-point
partition of the interval makes the coverage proof exhaustive: every
piecewise boundary (floor switches, grip/slip cone, travel ends and the
``|v| = V`` speed threshold) is a rational critical point, each open cell
has constant regime validity, and every critical point is evaluated
directly.  Endpoints having solutions never implies the middle is covered.

Only groups whose two beat-end positions are strictly inside their own
travel ranges are admissible; touching a stop or a buffer is not a solution
of this course.

Booking policy (fixed, deterministic, visible in the receipt as
``interval.policy = "COMMAND_FIRST"``): at the nominal instruction value,
prefer the self-consistent group that actually honors the commanded
delivery ``q`` (the GRIP group with ``delivered == q``); ties are broken by
the calmest candidate then a canonical rational order.  The whole interval
still feeds the protection scan: every admissible group at every checked
point is tested against ``|v| >= V`` with exact rationals (equality counts).
"""
from fractions import Fraction as Q
from itertools import product

from . import bodies, rope
from .inputs import Rejected

POLICY = 'COMMAND_FIRST'
SIDES = ('C', 'W')
SIGMA_U = {'C': Q(1), 'W': Q(-1)}   # RC uses +u, RW uses -u
SIGN_T = {'C': Q(-1), 'W': Q(1)}    # eC' = eC + dC - t ; eW' = eW + dW + t
BRANCH_RANK = {'GRIP': 0, 'SLIP': 1}


# ---------------------------------------------------------------------------
# State context
# ---------------------------------------------------------------------------

def context(state):
    """Extract exact rational parameters from the live joint state."""
    b, tr, groove, latch, segments = (state['bodies'], state['track'],
                                    state['groove'], state['latch'],
                                    state['segments'])
    return dict(
        m={s: Q(b[s]['m']) for s in SIDES},
        x0={s: Q(b[s]['x']) for s in SIDES},
        v0={s: Q(b[s]['v']) for s in SIDES},
        bound={'C': Q(tr['B']), 'W': Q(tr['H'])},
        r=Q(groove['r']),
        V=Q(latch['V']),
        e0={s: Q(segments[s]['extension']) for s in SIDES},
    )


def choices():
    """All discrete piecewise regimes."""
    for df_c, df_w, ef_c, ef_w, branch, order in product(
            (False, True), (False, True), (False, True), (False, True),
            ('GRIP', 'SLIP'), ('CW', 'WC')):
        yield dict(df={'C': df_c, 'W': df_w}, ef={'C': ef_c, 'W': ef_w},
                   branch=branch, order=order)


def tension_coefficients(ch):
    """Linear coefficients T_s = c_sC * D_C + c_sW * D_W for a regime.

    Entries may be the string ``'r'`` (the groove ratio) resolved against
    the seed by :func:`_coef`.
    """
    if ch['branch'] == 'GRIP':
        return {'C': (Q(1), Q(0)), 'W': (Q(0), Q(1))}
    if ch['order'] == 'CW':  # D_C <= D_W: C is the groove minimum
        return {'C': (Q(1), Q(0)), 'W': ('r', Q(0))}
    return {'C': (Q(0), 'r'), 'W': (Q(0), Q(1))}  # D_W <= D_C


def _coef(value, r):
    return r if value == 'r' else Q(value)


def _solve2(matrix, rhs):
    a, b = matrix[0]
    c, d = matrix[1]
    det = a * d - b * c
    if det == 0:
        return None
    return ((rhs[0] * d - b * rhs[1]) / det,
            (a * rhs[1] - rhs[0] * c) / det)


def _system(ctx, q, ch):
    """Build M e = rhs0 + ru*u for the two updated extensions e=(eC,eW)."""
    r = ctx['r']
    coeff = {s: tuple(_coef(v, r) for v in tension_coefficients(ch)[s]) for s in SIDES}
    m = [ctx['m']['C'], ctx['m']['W']]
    sigma = [SIGMA_U['C'], SIGMA_U['W']]
    df = [ch['df']['C'], ch['df']['W']]
    tau = [SIGN_T['C'], SIGN_T['W']]
    t = q if ch['branch'] == 'GRIP' else Q(0)
    matrix = [[Q(0), Q(0)], [Q(0), Q(0)]]
    rhs0, rhs_u = [Q(0), Q(0)], [Q(0), Q(0)]
    for row, side in enumerate(SIDES):
        if ch['ef'][side]:
            matrix[row][row] = Q(1)
            continue  # feedback floor pins e_s = 0
        cs = coeff[side]
        t_const = sum(cs[j] * (Q(1) if df[j] else m[j]) for j in range(2))
        matrix[row][0] = (Q(1) if row == 0 else Q(0)) + cs[0] * (Q(0) if df[0] else Q(1)) / m[row]
        matrix[row][1] = (Q(1) if row == 1 else Q(0)) + cs[1] * (Q(0) if df[1] else Q(1)) / m[row]
        rhs0[row] = (ctx['e0'][side] + ctx['v0'][side] + 1 + tau[row] * t
                     - t_const / m[row])
        rhs_u[row] = -sum(cs[j] * sigma[j] * (Q(0) if df[j] else Q(1))
                          for j in range(2)) / m[row]
    return matrix, rhs0, rhs_u, t


# ---------------------------------------------------------------------------
# Pointwise exhaustive solution enumeration
# ---------------------------------------------------------------------------

def solutions_at(state_or_ctx, u, q):
    """Return every admissible self-consistent group at one instruction u.

    ``state_or_ctx`` may be the live bench state or a :func:`context` dict.
    Every returned solution is fully exact and independently recomputable
    through :func:`solution_view` / the stored receipt.
    """
    ctx = context(state_or_ctx) if 'bodies' in state_or_ctx else state_or_ctx
    u, q = Q(u), Q(q)
    found = {}
    groove = {'r': ctx['r']}
    masses = dict(ctx['m'])
    for ch in choices():
        matrix, rhs0, rhs_u, t = _system(ctx, q, ch)
        e = _solve2(matrix, [rhs0[i] + rhs_u[i] * u for i in range(2)])
        if e is None:
            continue
        e_c, e_w = e
        segments = {'C': {'extension': e_c}, 'W': {'extension': e_w}}
        entry = rope.traction(groove, segments, masses, u, q)
        # The authoritative traction rule must agree with the regime branch.
        if entry['grip'] != ch['branch'] or entry['delivered'] != t:
            continue
        # Demand/tension linearization must match the authoritative rule.
        d_lin = {s: (Q(1) if ch['df'][s]
                     else ctx['m'][s] + (e_c if s == 'C' else e_w) + SIGMA_U[s] * u)
                 for s in SIDES}
        if d_lin != entry['demand']:
            continue
        coeff = {s: tuple(_coef(v, ctx['r']) for v in tension_coefficients(ch)[s])
                 for s in SIDES}
        t_lin = {s: sum(coeff[s][j] * d_lin[SIDES[j]] for j in range(2)) for s in SIDES}
        if t_lin != entry['tension']:
            continue
        # Dynamics with the authoritative tensions (dt = 1, g = 1).
        v = {s: ctx['v0'][s] + 1 - entry['tension'][s] / ctx['m'][s] for s in SIDES}
        delivered = entry['delivered']
        fed = {s: max(Q(0), ctx['e0'][s] + v[s] + SIGN_T[s] * delivered) for s in SIDES}
        if fed != {'C': e_c, 'W': e_w}:
            continue
        x = {s: ctx['x0'][s] + v[s] for s in SIDES}
        # The course admits only strictly interior beat-end positions.
        if not all(Q(0) < x[s] < ctx['bound'][s] for s in SIDES):
            continue
        sol = dict(u=u, branch=entry['grip'], order=ch['order'], t=delivered,
                   e={'C': e_c, 'W': e_w}, D=dict(entry['demand']), cap=entry['cap'],
                   T=dict(entry['tension']), gap=entry['gap'],
                   v=v, x=x, slip=entry['slip'], entry=entry, ch=ch)
        # Physical identity ignores the CW/WC order label when demands tie.
        key = (u, sol['branch'], delivered, e_c, e_w,
               entry['tension']['C'], entry['tension']['W'],
               v['C'], v['W'], x['C'], x['W'])
        found.setdefault(key, sol)
    return list(found.values())


# ---------------------------------------------------------------------------
# Exact critical-point partition and interval analysis
# ---------------------------------------------------------------------------

def _affine_pair(value_at_zero, value_at_one):
    return value_at_zero, value_at_one - value_at_zero


def _regime_roots(ctx, q, ch, lo, hi):
    """All rational u where any regime validity/speed boundary can move."""
    matrix, rhs0, rhs_u, t = _system(ctx, q, ch)
    e0 = _solve2(matrix, rhs0)
    es = _solve2(matrix, rhs_u)
    if e0 is None or es is None:
        return set()
    e_aff = {'C': _affine_pair(e0[0], e0[0] + es[0]),
             'W': _affine_pair(e0[1], e0[1] + es[1])}

    d_aff, v_aff, x_aff, fb_aff = {}, {}, {}, {}
    coeff = {s: tuple(_coef(v, ctx['r']) for v in tension_coefficients(ch)[s])
             for s in SIDES}
    for s in SIDES:
        if ch['df'][s]:
            d_aff[s] = (Q(1), Q(0))
        else:
            d_aff[s] = (ctx['m'][s] + e_aff[s][0],
                        e_aff[s][1] + SIGMA_U[s])
    for s in SIDES:
        tc0 = sum(coeff[s][j] * d_aff[SIDES[j]][0] for j in range(2))
        tcu = sum(coeff[s][j] * d_aff[SIDES[j]][1] for j in range(2))
        v0 = ctx['v0'][s] + 1 - tc0 / ctx['m'][s]
        vu = -tcu / ctx['m'][s]
        v_aff[s] = (v0, vu)
        x_aff[s] = (ctx['x0'][s] + v0, vu)
        fb_aff[s] = (ctx['e0'][s] + v0 + SIGN_T[s] * t, vu)

    expressions = []
    for s in SIDES:
        # Demand max-floor switch: raw demand equals 1.
        expressions.append((d_aff[s][0] - 1, d_aff[s][1]))
        # Extension feedback max-floor switch.
        expressions.append(fb_aff[s])
        # Travel ends (strict interior boundaries).
        expressions.append(x_aff[s])
        expressions.append((x_aff[s][0] - ctx['bound'][s], x_aff[s][1]))
        # Speed threshold equality (overspeed uses >=) and velocity sign kink.
        expressions.append((v_aff[s][0] - ctx['V'], v_aff[s][1]))
        expressions.append((v_aff[s][0] + ctx['V'], v_aff[s][1]))
        expressions.append(v_aff[s])
    dc, dw = d_aff['C'], d_aff['W']
    expressions.append((dw[0] - dc[0], dw[1] - dc[1]))
    expressions.append((dw[0] - ctx['r'] * dc[0], dw[1] - ctx['r'] * dc[1]))
    expressions.append((dc[0] - ctx['r'] * dw[0], dc[1] - ctx['r'] * dw[1]))

    roots = set()
    for f0, fu in expressions:
        if fu != 0:
            root = -f0 / fu
            if lo <= root <= hi:
                roots.add(root)
    return roots


def _solution_rank(sol, u0):
    return (BRANCH_RANK[sol['branch']],
            max(abs(sol['v']['C']), abs(sol['v']['W'])),
            abs(sol['v']['C']), abs(sol['v']['W']),
            sol['e']['C'], sol['e']['W'], sol['t'])


def analyze(state, u_range, nominal, q):
    """Exhaustive interval analysis. Pure: never mutates ``state``."""
    ctx = context(state) if 'bodies' in state else state
    lo, hi, u0, q = Q(u_range[0]), Q(u_range[1]), Q(nominal), Q(q)
    require_ordered(lo, hi, u0)
    points = {lo, hi, u0}
    for ch in choices():
        points |= _regime_roots(ctx, q, ch, lo, hi)
    points = sorted(points)

    at_points = {u: solutions_at(ctx, u, q) for u in points}
    midpoints = {}
    missing = None
    for a, b in zip(points, points[1:]):
        mu = (a + b) / 2
        sols = solutions_at(ctx, mu, q)
        midpoints[mu] = sols
        if not sols and missing is None:
            missing = mu
    if missing is None:
        for u in points:
            if not at_points[u] and missing is None:
                missing = u

    catalog = {}
    for group in list(at_points.values()) + list(midpoints.values()):
        for sol in group:
            catalog.setdefault(_catalog_key(sol), sol)
    catalog = sorted(catalog.values(), key=lambda s: (s['u'], _solution_rank(s, u0)))

    nominal_solutions = sorted(at_points[u0], key=lambda s: _solution_rank(s, u0))
    selected = nominal_solutions[0] if nominal_solutions else None

    protection = {}
    for side in SIDES:
        hits = [s for s in catalog if abs(s['v'][side]) >= ctx['V']]
        if hits:
            protection[side] = sorted(
                hits, key=lambda s: (s['u'] != u0, s['u'],
                                     BRANCH_RANK[s['branch']],
                                     max(abs(s['v']['C']), abs(s['v']['W']))))[0]
    overspeed = [s for s in SIDES if s in protection]

    extremes = {}
    for side in SIDES:
        if catalog:
            top = max(catalog, key=lambda s: abs(s['v'][side]))
            extremes[side] = dict(max_abs_speed=abs(top['v'][side]), at_u=top['u'])
        else:
            extremes[side] = dict(max_abs_speed=Q(0), at_u=u0)

    return dict(ctx=ctx, lo=lo, hi=hi, u0=u0, q=q, points=points,
                at_points=at_points, midpoints=midpoints, missing=missing,
                catalog=catalog, nominal_solutions=nominal_solutions,
                selected=selected, protection=protection, overspeed=overspeed,
                extremes=extremes)


def _catalog_key(sol):
    return (sol['u'], sol['branch'], sol['order'], sol['t'],
            sol['e']['C'], sol['e']['W'], sol['T']['C'], sol['T']['W'],
            sol['v']['C'], sol['v']['W'])


def require_ordered(lo, hi, u0):
    if not (lo <= u0 <= hi and lo <= hi):
        raise Rejected('INPUT', 'u must lie within ordered u_range')


# ---------------------------------------------------------------------------
# Receipt views and booking
# ---------------------------------------------------------------------------

def solution_view(sol):
    """Wire-compatible view of one self-consistent group (Fractions kept)."""
    return dict(u=sol['u'], branch=sol['branch'], order=sol['order'],
                delivered=sol['t'], requested=sol['entry']['requested'],
                extension=dict(sol['e']), demand=dict(sol['D']), cap=sol['cap'],
                tension=dict(sol['T']), gap=sol['gap'],
                velocity=dict(sol['v']), position=dict(sol['x']),
                displacement=dict(sol['v']), slip=sol['slip'])


def settle(state, data):
    """Run the interval settlement and book the nominal chosen group.

    Raises :class:`~twinlift.inputs.Rejected` (``RULE``) naming one
    instruction value with no admissible solution; in that case no state is
    mutated and the surrounding transaction rolls back.
    """
    lo, hi = data['u_range']
    u0, q = data['u'], data['q']
    plan = analyze(state, (lo, hi), u0, q)
    missing = plan['missing']
    if missing is not None:
        raise Rejected(
            'RULE',
            f'u_range [{lo}, {hi}] has no admissible self-consistent beat at u={missing}'
            f' (nominal u={u0}, q={q}); revision and ledger unchanged',
            missing_u=missing, missing_u_text=str(missing),
            u_range=[lo, hi], nominal=u0, q=q,
            partition_points=list(plan['points']))

    sel = plan['selected']
    # Book the chosen group through the existing body realization rules.
    free = {s: dict(x=sel['x'][s], v=sel['v'][s],
                    direction=(sel['v'][s] > 0) - (sel['v'][s] < 0))
            for s in SIDES}
    frames, energy = bodies.realize(state['bodies'], state['track'], free, None)
    travels = {s: frames[s]['displacement'] for s in SIDES}
    rope_result = rope.feedback(state['groove'], state['segments'], travels, sel['entry'])
    # The authoritative feedback update must be the solved extension.
    if rope_result['extension'] != sel['e']:  # pragma: no cover - invariant
        raise Rejected('RULE', 'interval settlement extension mismatch')

    joint = state['joint']
    state['latch']['latest'] = dict(vC=sel['v']['C'], vW=sel['v']['W'], contact=False)
    state['joint']['hard_total'] += sum(line.get('E_hard', Q(0)) for line in energy.values())
    if sel['branch'] == 'SLIP':
        joint['needs_reindex'] = True
    if plan['overspeed']:
        state['latch']['latched'] = True

    reasons = [dict(code='OVERSPEED', side=side) for side in plan['overspeed']]
    interval = dict(
        settlement='SELF_CONSISTENT_U_RANGE',
        policy=POLICY,
        policy_note=('nominal group honoring commanded q (GRIP delivered=q) preferred; '
                     'ties choose the calmest canonical group'),
        u_range=[lo, hi], nominal=u0, q=q,
        coverage='FULL',
        partition_points=list(plan['points']),
        cell_count=max(0, len(plan['points']) - 1),
        selected=solution_view(sel),
        nominal_candidates=[solution_view(s) for s in plan['nominal_solutions']],
        overspeed=list(plan['overspeed']),
        protection=[dict(side=side, u=plan['protection'][side]['u'],
                         speed=plan['protection'][side]['v'][side],
                         solution=solution_view(plan['protection'][side]))
                    for side in SIDES if side in plan['protection']],
        extremes=plan['extremes'],
        scan=[solution_view(s) for s in plan['catalog']],
    )
    return dict(frames=frames, energy=energy, reasons=reasons,
                tension=dict(sel['T']), rope=rope_result, interval=interval)
