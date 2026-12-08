"""Coordinates the independent domain models and joint maintenance workflow."""
from . import bodies, rope, safety, shared_brake
from .inputs import require


def initial(mode, data):
    state = {}
    if mode in ('rope', 'joint'):
        state.update(groove=dict(r=data['r'], slip_total=0),
                     segments={s: dict(extension=data['e'+s], anchor=None) for s in 'CW'})
    if mode in ('bodies', 'joint'):
        state.update(track={k: data[k] for k in ('B', 'H', 'b')},
                     bodies={s: dict(m=data['m'+s], x=data['x'+s], v=0) for s in 'CW'})
    if mode in ('safety', 'joint'):
        state.update(latch=dict(V=data['V'], latched=False, latest=None),
                     core=dict(L=data['L'], F=data['F'], compression=0, buffer_total=0, end_total=0))
    if mode == 'joint':
        budget = data.get('shared_brake')
        state['joint'] = dict(status='RUNNING', generation=0, active=False, needs_reindex=False,
                              credential=None, hard_total=0,
                              shared_brake=int(budget) if budget is not None else None,
                              shared_plan=None)
    return state


def allowed(condition, blocker):
    require(condition, blocker, 'PRECONDITION')


def motion(state, data, driving, joint=False, gears=None):
    dual, track = state['bodies'], state['track']
    entry = None
    tension = None
    if driving:
        if joint:
            entry = joint_traction(state, data['u'], data['q'])
            tension = entry['tension']
            if entry['grip'] == 'SLIP':
                state['joint']['needs_reindex'] = True
        else:
            tension = {s: data['T'+s] for s in 'CW'}
    if gears is not None:
        # Registered shared-brake tick: integer tier allocations replace the
        # per-side seed ``b`` deceleration for this one tick.
        free = shared_brake.candidates(dual, gears)
    else:
        free = bodies.candidates(dual, track, tension)
    speeds = {s: value['v'] for s, value in free.items()}
    reasons = []
    buffer = None
    if joint:
        if driving:
            reasons.extend(dict(code='OVERSPEED', side=s) for s in safety.overspeed(state['latch'], speeds))

        def buffer(mass, velocity):
            return safety.absorb(state['core'], mass, velocity)

    frames, energy = bodies.realize(dual, track, free, buffer)
    for side, line in energy.items():
        if line['reason'] == 'BOTTOM_OUT':
            reasons.append(dict(code='CONTACT', side=side))
        reasons.append(dict(code=line['reason'], side=side))
    result = dict(frames=frames, energy=energy, reasons=reasons, tension=tension)
    if joint:
        state['latch']['latest'] = dict(vC=speeds['C'], vW=speeds['W'], contact='C' in energy and
                                       energy['C']['reason'] != 'HARD_STOP')
        state['joint']['hard_total'] += sum(line.get('E_hard', 0) for line in energy.values())
        if reasons or state['joint']['active']:
            lock(state)
        if entry and entry['grip'] == 'SLIP':
            reasons.append(dict(code='SLIP'))
        result['rope'] = rope.feedback(state['groove'], state['segments'],
                                       {s: f['displacement'] for s, f in frames.items()}, entry)
    return result


def lock(state):
    joint = state['joint']
    if not joint['active']:
        joint['generation'] += 1
    joint.update(active=True, status='BRAKING' if any(b['v'] for b in state['bodies'].values()) else 'HELD')
    state['latch']['latched'] = True


def joint_traction(state, u, q):
    return rope.traction(state['groove'], state['segments'],
                         {s: b['m'] for s, b in state['bodies'].items()}, u, q)


def shared_enabled(state):
    """True for joint scenes that registered a ``shared_brake`` budget."""
    return state.get('joint', {}).get('shared_brake') is not None


def shared_precheck_step(state, data):
    """Validate a shared-brake drive tick before it is booked.

    Both checks must pass, otherwise the whole report is rejected (the
    caller's transaction rolls back, so segments, latch, version and tick
    stay unchanged):

    1. every drive candidate is strictly inside its own stroke;
    2. from the positions/velocities the tick will book (the candidates,
       since check 1 rules out boundary realization), a complete shared
       tier table exists for the following braking within six ticks.
    """
    joint, track = state['joint'], state['track']
    entry = joint_traction(state, data['u'], data['q'])
    free = bodies.candidates(state['bodies'], track, entry['tension'])
    for side in 'CW':
        position = free[side]['x']
        bound = track['B' if side == 'C' else 'H']
        require(0 < position < bound,
                f'shared_brake step candidate {side}={position} is not strictly inside (0,{bound})',
                'RULE')
    plan = shared_brake.solve_plan(free['C']['x'], free['C']['v'],
                                   free['W']['x'], free['W']['v'],
                                   track['B'], track['H'], int(joint['shared_brake']))
    require(plan is not None,
            'shared_brake: no six-tick allocation table stops both bodies strictly inside stroke',
            'RULE')
    return plan


def attach_shared_plan(state):
    """Solve the canonical table from the booked state and store it.

    The table is saved inside the joint state together with the current
    fault generation; later ``advance`` calls redeem exactly one row.
    """
    joint = state['joint']
    schedule = shared_brake.solve_state(state)
    require(schedule is not None,
            'shared_brake: booked state has no feasible allocation table', 'RULE')
    joint['shared_plan'] = shared_brake.make_plan(state, schedule, joint['generation'])
    return joint['shared_plan']


def shared_trip(state):
    """Manual trip in a shared-brake scene: latch and select the table."""
    lock(state)
    joint = state['joint']
    result = dict(reasons=[dict(code='MANUAL')],
                  actual={s: dict(b) for s, b in state['bodies'].items()})
    if any(body['v'] != 0 for body in state['bodies'].values()):
        attach_shared_plan(state)
        result['shared_brake'] = shared_brake.plan_view(joint['shared_plan'])
    else:
        joint['shared_plan'] = None
    return result


def shared_advance(state):
    """Redeem the next row of the persisted shared-brake table."""
    joint = state['joint']
    plan = joint.get('shared_plan')
    require(isinstance(plan, dict) and plan.get('schedule'),
            'shared_brake: no saved allocation table for the active fault generation',
            'PRECONDITION')
    index = int(plan['next'])
    schedule = plan['schedule']
    require(index < len(schedule), 'shared_brake: allocation table has no remaining tick',
            'PRECONDITION')
    k_c, k_w = int(schedule[index][0]), int(schedule[index][1])
    # The ordinary joint motion path realizes the tier candidates through
    # bodies.realize and feeds the real displacements to rope.feedback with
    # zero delivered rope during braking.
    result = motion(state, {}, False, joint=True, gears={'C': k_c, 'W': k_w})
    plan['next'] = index + 1
    result['shared_brake'] = shared_brake.plan_view(plan, executed=(index, k_c, k_w))
    return result


def maintenance(op, state, data, version):
    joint, dual, track, core = (state[key] for key in ('joint', 'bodies', 'track', 'core'))
    x = {s: b['x'] for s, b in dual.items()}
    bounds = dict(C=track['B'], W=track['H'])
    if op == 'load':
        prior = {s: b['m'] for s, b in dual.items()}
        updated = {s: data['m'+s] for s in 'CW'}
        for side, mass in updated.items():
            dual[side]['m'] = mass
        joint['needs_reindex'] = True
        return dict(before=prior, after=updated)
    if op == 'jog':
        side = data.get('axis', 'C')
        if 'axis' in data:
            allowed(core['compression'] == 0, 'buffer must be retracted')
            allowed(x[side] == 0 or (side == 'W' and x[side] == bounds[side]), 'body must be at hard stop')
            target = data['x']
        else:
            allowed(core['compression'] > 0 and x['C'] >= bounds['C'], 'car must be pressing buffer')
            target = data['xC']
        allowed(0 < target < bounds[side], 'jog target must be strictly interior')
        dual[side]['x'] = target
        joint['needs_reindex'] = True
        return dict(side=side, before=x[side], after=target, displacement=target-x[side])
    if op == 'release':
        allowed(core['compression'] > 0, 'buffer is already retracted')
        allowed(x['C'] < bounds['C'], 'car must clear buffer')
        prior = core['compression']
        core['compression'] = 0
        return dict(before=prior, after=0)
    if op in ('reindex', 'probe'):
        allowed(core['compression'] == 0, 'buffer must be retracted')
        allowed(all(0 < x[s] < bounds[s] for s in 'CW'), 'both bodies must be strictly interior')
    if op == 'reindex':
        anchors = {s: data['a'+s] for s in 'CW'}
        allowed(all(0 <= anchors[s] <= x[s] for s in 'CW'), 'anchor must be between zero and body position')
        before = {s: dict(segment) for s, segment in state['segments'].items()}
        for side, anchor in anchors.items():
            state['segments'][side].update(anchor=anchor, extension=x[side]-anchor)
        joint['needs_reindex'] = False
        return dict(before=before, after=state['segments'])
    if op == 'probe':
        allowed(not any(b['v'] for b in dual.values()), 'both bodies must be stationary')
        allowed(not joint['needs_reindex'], 'rope requires reindex')
        trial = joint_traction(state, 0, 0)
        free = bodies.candidates(dual, track, trial['tension'])
        allowed(trial['grip'] == 'GRIP', 'probe traction slipped')
        allowed(not any(f['v'] for f in free.values()), 'probe candidate is moving')
        credential = dict(generation=joint['generation'], version=version, tension=trial['tension'], position=x)
        joint['credential'] = credential
        return dict(credential=credential, candidate=free, rope_trial=trial)
    credential = joint['credential']
    allowed(credential is not None, 'probe credential required')
    allowed(credential['generation'] == joint['generation'], 'credential generation mismatch')
    allowed(credential['version'] == version-1, 'credential version is stale')
    joint.update(status='RUNNING', active=False, credential=None, shared_plan=None)
    state['latch']['latched'] = False
    return dict(before='HELD', after='RUNNING', consumed=credential)


def apply(mode, op, state, data, version):
    require(op == mode or (mode == 'safety' and op == 'safety-release') or
            (mode == 'joint' and op not in ('rope', 'bodies', 'safety', 'safety-release')),
            f'{op} unavailable in {mode}', 'MODE')
    if op == 'rope':
        entry = rope.traction(state['groove'], state['segments'], {s: data['m'+s] for s in 'CW'}, data['u'], data['q'])
        return dict(rope=rope.feedback(state['groove'], state['segments'], {s: data['d'+s] for s in 'CW'}, entry),
                    reasons=[dict(code=entry['grip'])])
    if op == 'bodies':
        return motion(state, data, data['action'] == 'drive')
    if op == 'safety':
        sides, entry = safety.sample(state['latch'], state['core'], data)
        state['latch']['latest'] = {k: data[k] for k in ('vC', 'vW', 'contact', 'mC')}
        reasons = [dict(code='OVERSPEED', side=s) for s in sides]
        if entry:
            reasons.append(dict(code='CONTACT', side='C'))
            if entry['reason'] == 'BOTTOM_OUT':
                reasons.append(dict(code='BOTTOM_OUT', side='C'))
        return dict(energy={'C': entry} if entry else {}, reasons=reasons,
                    sample=state['latch']['latest'], latched=state['latch']['latched'])
    if op == 'safety-release':
        latch, core = state['latch'], state['core']
        latest = latch['latest']
        allowed(latest and not (latest['contact'] or latest['vC'] or latest['vW']), 'latest sample must be stationary and clear')
        allowed(latch['latched'] or core['compression'], 'no latch or compression to release')
        before = dict(latched=latch['latched'], compression=core['compression'])
        latch['latched'], core['compression'] = False, 0
        return dict(before=before, after=dict(latched=False, compression=0), reasons=[])
    joint = state['joint']
    needed = 'RUNNING' if op in ('step', 'trip') else 'BRAKING' if op == 'advance' else 'HELD'
    allowed(joint['status'] == needed, f'{op} requires {needed}, current {joint["status"]}')
    shared = shared_enabled(state)
    if op == 'step':
        if shared:
            # Reject the whole report before booking when either the drive
            # candidate leaves the stroke or no shared table can finish.
            shared_precheck_step(state, data)
            result = motion(state, data, True, joint=True)
            if joint['active']:
                # The drive candidate triggered the original overspeed
                # protection: select and save the same shared flow now.
                attach_shared_plan(state)
                result['shared_brake'] = shared_brake.plan_view(joint['shared_plan'])
        else:
            result = motion(state, data, True, joint=True)
    elif op == 'advance':
        if shared:
            result = shared_advance(state)
        else:
            result = motion(state, data, False, joint=True)
    elif op == 'trip':
        if shared:
            result = shared_trip(state)
        else:
            lock(state)
            result = dict(reasons=[dict(code='MANUAL')], actual={s: dict(b) for s, b in state['bodies'].items()})
    else:
        result = dict(maintenance(op, state, data, version), reasons=[])
    return dict(result, status=joint['status'], generation=joint['generation'], needs_reindex=joint['needs_reindex'])
