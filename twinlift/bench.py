"""Coordinates the independent domain models and joint maintenance workflow."""
from fractions import Fraction

from . import bodies, rope, safety, tether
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
        state['joint'] = dict(status='RUNNING', generation=0, active=False, needs_reindex=False,
                              credential=None, hard_total=0)
        tether_seed = data.get('tether')
        if tether_seed is not None:
            state['tether'] = dict(enabled=True, span=tether_seed['span'],
                                   break_impulse=tether_seed['break_impulse'], broken=False)
    return state


def allowed(condition, blocker):
    require(condition, blocker, 'PRECONDITION')


def motion(state, data, driving, joint=False):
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
    free = bodies.candidates(dual, track, tension)
    speeds = {s: value['v'] for s, value in free.items()}
    reasons = []
    if joint and driving:
        reasons.extend(dict(code='OVERSPEED', side=s) for s in safety.overspeed(state['latch'], speeds))
    if joint and state.get('tether') is not None:
        return motion_tether(state, free, entry, reasons, speeds)
    buffer = None
    if joint:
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


def motion_tether(state, free, entry, reasons, speeds):
    """Segmented event-driven beat for a joint scene with the tether course."""
    sim = tether.simulate(state, free)
    frames, energy, report = sim['frames'], sim['energy'], sim['tether']
    for record in report['contacts']:
        if record['kind'] == 'HARD_STOP':
            reasons.append(dict(code='HARD_STOP', side=record['side']))
        elif record['kind'] == 'TETHER_TAUT':
            reasons.append(dict(code='TETHER_BREAK' if record['broken'] else 'TETHER_TAUT'))
    # The speed limit still watches the beat-start drive candidates.  A tether
    # tautening alone (intact) is not a fault: only overspeed, an actual hard
    # stop or a tether break opens/appends the fault generation.
    fault_codes = {'OVERSPEED', 'HARD_STOP', 'TETHER_BREAK'}
    triggered = any(reason['code'] in fault_codes for reason in reasons)
    state['latch']['latest'] = dict(vC=speeds['C'], vW=speeds['W'], contact=False)
    state['joint']['hard_total'] += sum(line.get('E_hard', 0) for line in energy.values())
    if triggered or state['joint']['active']:
        lock(state)
    if entry and entry['grip'] == 'SLIP':
        reasons.append(dict(code='SLIP'))
    result = dict(frames=frames, energy=energy, reasons=reasons,
                  tension=entry['tension'] if entry is not None else None, tether=report)
    # Rope segments are updated from the two bodies' FINAL realized travel;
    # the beat-start traction tension and delivered amount still drive this beat.
    result['rope'] = rope.feedback(state['groove'], state['segments'],
                                   {s: frame['displacement'] for s, frame in frames.items()}, entry)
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
        tether_cfg = state.get('tether')
        if tether_cfg is not None and not tether_cfg.get('broken', False):
            # The intact tether still bounds the signed relative distance xW-xC.
            candidate_x = dict(x)
            candidate_x[side] = target
            span = (tether_cfg['span'] if isinstance(tether_cfg['span'], Fraction)
                    else Fraction(tether_cfg['span']))
            allowed(candidate_x['W'] - candidate_x['C'] <= span,
                    'jog would stretch the intact tether beyond its span')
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
    joint.update(status='RUNNING', active=False, credential=None)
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
    if op in ('step', 'advance'):
        result = motion(state, data, op == 'step', joint=True)
    elif op == 'trip':
        lock(state)
        result = dict(reasons=[dict(code='MANUAL')], actual={s: dict(b) for s, b in state['bodies'].items()})
    else:
        result = dict(maintenance(op, state, data, version), reasons=[])
    return dict(result, status=joint['status'], generation=joint['generation'], needs_reindex=joint['needs_reindex'])
