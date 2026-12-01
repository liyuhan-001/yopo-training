"""S12B only: known-map guidance for the 4 m L corridor, SI units."""
from right_schedule import schedule
import math
import numpy as np
from rightcorner_geometry import route_segment, segment_box
from rightcorner_height_policy import project_height
from rightcorner_terminal_math import derivative, evaluate, norm_max

RADIUS = 3.5
ENTRY = 20.0 - RADIUS
EXIT = ENTRY + math.pi * RADIUS / 2
LENGTH = EXIT + 25.0 - RADIUS


def centerline(s):
    """Position and unit tangent along two straights joined by a quarter circle."""
    s = float(np.clip(s, 0, LENGTH))
    if s < ENTRY:
        return np.array([s, 0., 2.]), np.array([1., 0., 0.])
    if s < EXIT:
        a = (s - ENTRY) / RADIUS
        return (np.array([ENTRY + RADIUS*math.sin(a), -RADIUS*(1-math.cos(a)), 2.]),
                np.array([math.cos(a), -math.sin(a), 0.]))
    return np.array([20., -(RADIUS+s-EXIT), 2.]), np.array([0., -1., 0.])


def progress(p):
    angle = np.clip(math.atan2(p[0]-ENTRY, RADIUS+p[1]), 0, math.pi/2)
    choices = [np.clip(p[0], 0, ENTRY), ENTRY+angle*RADIUS,
               np.clip(EXIT-p[1]-RADIUS, EXIT, LENGTH)]
    return min(choices, key=lambda s: np.linalg.norm(centerline(s)[0][:2]-p[:2]))


def guide(p):
    return centerline(progress(p)+10.)[0]


def fits_route(c, duration, scene):
    n = max(1, math.ceil(duration/.05))
    pts = evaluate(c, np.linspace(0, duration, n+1)).T
    radius = .65 + norm_max(derivative(c, 2), duration)*(duration/n)**2/8
    if not np.all(np.isfinite(pts)):
        return False
    low, high = scene['route']['body_z_range']
    if np.min(pts[:,2]) < low+radius or np.max(pts[:,2]) > high-radius:
        return False
    # A chord whose endpoints are in one eroded rectangle lies wholly inside.
    covered = np.zeros(n, dtype=bool)
    for rect in scene['route']['rectangles']:
        inside = np.all((pts[:,:2] >= np.array(rect['min'])+radius) &
                        (pts[:,:2] <= np.array(rect['max'])-radius), axis=1)
        covered |= inside[:-1] & inside[1:]
    return all(not route_segment(pts[i], pts[i+1], scene, radius)
               for i in np.flatnonzero(~covered))


def clean_record(value):
    if isinstance(value, dict): return {k: clean_record(v) for k,v in value.items()}
    if isinstance(value, (list,tuple)): return [clean_record(v) for v in value]
    if isinstance(value, np.ndarray): return clean_record(value.tolist())
    if isinstance(value, (float,np.floating)): return float(value) if np.isfinite(value) else None
    if isinstance(value, np.integer): return int(value)
    return value


class SelectionFailure(ValueError):
    def __init__(self, attempts):
        super().__init__('no_checked_corridor_reference')
        self.attempts = attempts


def select_reference(p, v, a, candidates, scores, duration, scene):
    p, v, a = map(np.asarray, (p,v,a))
    start = progress(p)
    attempts = []
    def check(raw, source, index):
        attempt = dict(source=source, index=index, raw=clean_record(raw),
                       score=clean_record(float(scores[index])) if index >= 0 else None,
                       outcome='pending', stage='input')
        attempts.append(attempt)
        if not np.all(np.isfinite(raw)):
            raise ValueError('nonfinite_candidate')
        end = p+raw[:,0]
        station = progress(end)
        if station < min(LENGTH-.15, start+2.) or np.linalg.norm(end[:2]-centerline(station)[0][:2]) > .95:
            raise ValueError('insufficient_corridor_progress')
        attempt['stage'] = 'height_and_building'
        c, info = project_height(p, v, a, raw, duration, scene)
        attempt['stage'] = 'route'
        if not fits_route(c, duration, scene):
            raise ValueError('reference_outside_corridor')
        attempt['stage'] = 'dynamics'
        if norm_max(derivative(c,1),duration) > 4.2 or norm_max(derivative(c,2),duration) > 6.4:
            raise ValueError('reference_dynamics')
        attempt['stage'] = 'scheduling'
        raw, c, info = schedule(raw, c, info, p, v, a, duration, scene)
        checked_time = info['duration_s']
        attempt['stage'] = 'scheduled_recheck'
        if info['speed_scale'] < 1.:
            station = progress(p + raw[:,0])
            if (station < min(LENGTH-.15, start+2.) or
                    np.linalg.norm((p+raw[:,0])[:2]-centerline(station)[0][:2]) > .95 or
                    not fits_route(c, checked_time, scene) or
                    norm_max(derivative(c,1),checked_time) > 4.2 or
                    norm_max(derivative(c,2),checked_time) > 6.4):
                raise ValueError('scheduled_curve_rejected')
        info.update(reference_source=source, candidate_index=index,
                    guide_position=guide(p).tolist(), route_progress_m=float(start))
        attempt.update(stage='complete', outcome='accepted')
        info['candidate_diagnostics'] = attempts
        info['diagnostic_version'] = 'S13D_selection_trace_v1'
        return raw, c, info
    for index in np.argsort(scores)[:4]:
        if not np.isfinite(scores[index]):
            attempts.append(dict(source='guided_yopo',index=int(index),raw=clean_record(candidates[index]),score=None,outcome='rejected',stage='score',reason='nonfinite_score'))
            continue
        try:
            return check(candidates[index], 'guided_yopo', int(index))
        except ValueError as exc:
            attempts[-1].update(outcome='rejected', reason=str(exc))
            continue
    # Bounded alternative when the network offers no usable top-ranked curve.
    for speed in (4., 3.2, 2.4):
        s = min(LENGTH, start + duration*(min(4.,np.linalg.norm(v))+speed)/2)
        pos, tangent = centerline(s)
        end_speed = speed if s < LENGTH else float(np.clip(2*(LENGTH-start)/duration - np.dot(v,tangent), 0., speed))
        raw = np.column_stack((pos-p, tangent*end_speed, np.zeros(3)))
        try:
            return check(raw, 'map_centerline_fallback', -1)
        except ValueError as exc:
            attempts[-1].update(outcome='rejected', reason=str(exc))
            continue
    raise SelectionFailure(attempts)


class Passage:
    def __init__(self):
        self.previous = None
        self.crossed = 0

    def observe(self, p, scene):
        old = p if self.previous is None else self.previous
        self.previous = p.copy()
        if route_segment(old, p, scene, .35):
            return 'outside_assigned_corridor'
        for gate in scene['route']['gates'][self.crossed:]:
            axis = gate['axis']
            forward = (old[axis] < gate['value'] <= p[axis] if axis == 0
                       else old[axis] > gate['value'] >= p[axis])
            if not forward:
                break
            u = (gate['value']-old[axis])/(p[axis]-old[axis])
            side = (old+u*(p-old))[1-axis]
            lo,hi = gate['other_range']
            if not lo+.35 <= side <= hi-.35:
                break
            self.crossed += 1
        return None

    def missed(self, p, goal):
        return self.crossed == 2 and abs(p[0]-goal[0]) <= 1.65 and p[1] <= goal[1]


class Brake:
    """Straight deceleration to a fixed anchor. Fall back to position feedback at p."""
    def __init__(self, p, v, scene):
        self.p, self.v = np.asarray(p,dtype=float), np.asarray(v,dtype=float)
        self.duration = max(.65, 1.5*np.linalg.norm(self.v)/2.)
        self.anchor = self.p+self.v*self.duration/2
        low, high = scene['evaluation_domain']['min'],scene['evaluation_domain']['max']
        clear = (np.all(np.minimum(self.p,self.anchor) >= np.asarray(low)+.65)
                 and np.all(np.maximum(self.p,self.anchor) <= np.asarray(high)-.65)
                 and all(segment_box(self.p,self.anchor,b,.65)[0] > .65 for b in scene['buildings']))
        self.profile = 'checked_deceleration' if clear else 'current_position_feedback'
        if not clear:
            self.anchor = self.p.copy()
            self.duration = 0.

    def sample(self, elapsed):
        if elapsed >= self.duration or self.duration == 0:
            return self.anchor, np.zeros(3), np.zeros(3)
        u = max(0., elapsed)/self.duration
        return (self.p+self.v*self.duration*(u-u**3+.5*u**4),
                self.v*(1-3*u**2+2*u**3), self.v*(6*u*u-6*u)/self.duration)

