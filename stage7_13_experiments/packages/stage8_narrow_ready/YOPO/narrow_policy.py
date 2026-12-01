"""Known-map 2 m/s narrowing simulation experiment; original 2 m/s terminal limits, no retraining."""
import math
import numpy as np
from narrow_terminal_math import TerminalPlan, derivative, evaluate, norm_max
from narrow_height_policy import scalar_range, HEIGHT_SETTINGS
from narrow_geometry import scene_hash, segment_box

SETTINGS = dict(version='terminal_narrow2_v1',
    scene_sha256=HEIGHT_SETTINGS['scene_sha256'], cruise_speed_mps=2.0,
    trigger_distance_m=5.0, start_x_min_m=25.7,
    body_radius_m=.35, extra_clearance_m=.30,
    max_speed_mps=2.1, max_accel_mps2=2.0/3.0, max_jerk_mps3=2.0,
    curve_step_s=.05, durations_s=[3.5,4.,4.5,5.,5.5,6.,6.5,7.,7.5,8.],
    demonstrated_speed_mps=1.8, demonstrated_duration_s=1.0,
    max_cruise_actual_speed_mps=2.2)


def eligible(p, v, goal):
    """Geometric handoff zone. Bad velocity must fail, not silently skip braking."""
    p, v, goal = (np.asarray(x, dtype=float) for x in (p, v, goal))
    return bool(all(x.shape == (3,) and np.all(np.isfinite(x)) for x in (p, v, goal))
                and p[0] >= SETTINGS['start_x_min_m']
                and np.linalg.norm(p-goal) <= SETTINGS['trigger_distance_m'])


def checked_curve(plan, scene):
    """Check full curve, including when braking starts inside the corridor."""
    T, c = plan.duration, plan.c
    if not np.all(np.isfinite(c)):
        return False
    zlo, zhi = scalar_range(c[:, 2], T)
    target, band = HEIGHT_SETTINGS['target_m'], HEIGHT_SETTINGS['tolerance_m']
    if zlo < target-band-1e-9 or zhi > target+band+1e-9:
        return False
    for k, key in [(1, 'max_vertical_speed_mps'), (2, 'max_vertical_accel_mps2'),
                   (3, 'max_vertical_jerk_mps3')]:
        lo, hi = scalar_range(np.polynomial.polynomial.polyder(c[:, 2], k), T)
        if max(abs(lo), abs(hi)) > HEIGHT_SETTINGS[key]+1e-9:
            return False
    n = max(1, int(math.ceil(T/SETTINGS['curve_step_s'])))
    pts = evaluate(c, np.linspace(0, T, n+1)).T
    r = SETTINGS['body_radius_m']+SETTINGS['extra_clearance_m']+plan.bounds['acceleration']*(T/n)**2/8
    domain = scene['evaluation_domain']
    if np.any(pts < np.asarray(domain['min'])+r) or np.any(pts > np.asarray(domain['max'])-r):
        return False
    if zlo-r <= scene['ground_z_m']:
        return False
    for box in scene['buildings']:
        # The r inflation includes tracking allowance and a curvature bound.
        if np.any(pts.min(axis=0)-r > box['max']) or np.any(pts.max(axis=0)+r < box['min']):
            continue
        if any(segment_box(a, b, box, r)[0] <= r for a, b in zip(pts, pts[1:])):
            return False
    return True


def make_plan(p, v, a, goal, scene):
    if scene_hash(scene) != SETTINGS['scene_sha256']:
        raise ValueError('wrong_narrow_scene')
    p, v, a, goal = (np.asarray(x, dtype=float) for x in (p, v, a, goal))
    if not all(x.shape == (3,) and np.all(np.isfinite(x)) for x in (p, v, a, goal)):
        raise ValueError('nonfinite_or_invalid_terminal_state')
    if (goal.tolist() != scene['goal'] or not eligible(p, v, goal) or v[0] <= 0
            or np.linalg.norm(v) > SETTINGS['max_speed_mps']+1e-8
            or np.linalg.norm(a) > SETTINGS['max_accel_mps2']+1e-8):
        return None
    for duration in SETTINGS['durations_s']:
        plan = TerminalPlan(p, v, a, goal, duration)
        if (plan.bounds['speed'] <= SETTINGS['max_speed_mps']+1e-8
                and plan.bounds['acceleration'] <= SETTINGS['max_accel_mps2']+1e-8
                and plan.bounds['jerk'] <= SETTINGS['max_jerk_mps3']+1e-8
                and checked_curve(plan, scene)):
            return plan
    return None


def speed_evidence(rows, terminal_elapsed):
    """Consecutive recorded cruise samples above 90% target for at least 1 s.

    Gaps >50 ms break the interval. This is an observed-sample criterion,
    not a bound on exact continuous dynamics between samples.
    """
    if terminal_elapsed is None or not math.isfinite(terminal_elapsed):
        return dict(speed_target_demonstrated=False, cruise_fastest_interval_s=0.,
                    cruise_peak_speed_mps=None, speed_threshold_mps=SETTINGS['demonstrated_speed_mps'])
    best = 0.; start = None; previous = None; peak = None
    for row in rows:
        t = float(row['elapsed_s'])
        if t < 0 or t >= terminal_elapsed:
            continue
        speed = math.sqrt(sum(float(row[k])**2 for k in ('vx', 'vy', 'vz')))
        if not math.isfinite(t) or not math.isfinite(speed):
            raise ValueError('invalid_speed_samples')
        peak = speed if peak is None else max(peak, speed)
        if previous is not None and t <= previous:
            raise ValueError('nonincreasing_speed_time')
        if speed >= SETTINGS['demonstrated_speed_mps']:
            if start is None or previous is None or t-previous > .05+1e-9:
                start = t
            best = max(best, t-start)
        else:
            start = None
        previous = t
    return dict(speed_target_demonstrated=best >= SETTINGS['demonstrated_duration_s'],
                cruise_fastest_interval_s=best, cruise_peak_speed_mps=peak,
                speed_threshold_mps=SETTINGS['demonstrated_speed_mps'])
