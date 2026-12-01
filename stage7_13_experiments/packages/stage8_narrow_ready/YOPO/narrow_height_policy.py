"""Fixed-map simulation height projection; not a flight safety controller."""
import math
import numpy as np
from narrow_terminal_math import derivative, evaluate, norm_max, real_times, SETTINGS as TERMINAL
from narrow_geometry import segment_box, scene_hash

HEIGHT_SETTINGS = dict(version='narrow_height_v1', target_m=2.0, tolerance_m=0.30,
    max_vertical_speed_mps=0.5, max_vertical_accel_mps2=2.0/3.0,
    max_vertical_jerk_mps3=2.0, curve_step_s=0.05,
    max_cruise_reference_age_s=0.25, body_radius_m=0.35, tracking_margin_m=0.30,
    scene_sha256=TERMINAL['scene_sha256'])


def coefficients(p, v, a, end_p, end_v, end_a, duration):
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError('invalid_duration')
    values = np.asarray([p, v, a, end_p, end_v, end_a], dtype=float)
    if values.shape != (6, 3) or not np.all(np.isfinite(values)):
        raise ValueError('invalid_boundary_state')
    T = float(duration)
    c = np.zeros((6, 3)); c[:3] = [p, v, np.asarray(a)/2]
    matrix = np.array([[T**3,T**4,T**5], [3*T*T,4*T**3,5*T**4], [6*T,12*T*T,20*T**3]])
    rhs = np.array([end_p-evaluate(c,T), end_v-evaluate(derivative(c),T),
                    end_a-evaluate(derivative(c,2),T)])
    c[3:] = np.linalg.solve(matrix, rhs)
    return c


def scalar_range(c, duration):
    times = [0., duration] + real_times(np.polynomial.polynomial.polyder(c), duration)
    vals = np.polynomial.polynomial.polyval(times, c)
    return float(np.min(vals)), float(np.max(vals))


class AxisCurve:
    def __init__(self, c): self.c = np.asarray(c, dtype=float)
    def get_position(self, t): return np.polynomial.polynomial.polyval(t, self.c)
    def get_velocity(self, t): return np.polynomial.polynomial.polyval(t, np.polynomial.polynomial.polyder(self.c))
    def get_acceleration(self, t): return np.polynomial.polynomial.polyval(t, np.polynomial.polynomial.polyder(self.c, 2))


def verify_xy_solvers(x_solver, y_solver, c, duration):
    # Six distinct samples identify a degree-five curve. Check the actual
    # existing solver before publishing a geometrically checked reference.
    ts = np.linspace(0,duration,6)
    expected = evaluate(c,ts).T
    for axis,solver in enumerate((x_solver,y_solver)):
        actual = np.asarray(solver.get_position(ts))
        if actual.shape != ts.shape or not np.all(np.isfinite(actual)) or not np.allclose(actual,expected[:,axis],rtol=1e-9,atol=1e-7):
            raise ValueError('horizontal_solver_differs_from_checked_curve')


def project_height(p, v, a, endstate_relative, duration, scene):
    """Keep selected XY endpoint p/v/a, replace world Z endpoint by (2,0,0).

    The entire modified curve is checked against known buildings/ground.
    The evaluation box is an observed-flight boundary, not a long-horizon
    prediction boundary; the unchanged logger still enforces it on motion.
    """
    if scene_hash(scene) != HEIGHT_SETTINGS['scene_sha256']:
        raise ValueError('wrong_height_scene')
    p, v, a = (np.asarray(x,dtype=float) for x in (p,v,a))
    raw = np.asarray(endstate_relative,dtype=float)
    if raw.shape != (3,3) or not np.all(np.isfinite(raw)):
        raise ValueError('invalid_network_endstate')
    end_p, end_v, end_a = p+raw[:,0], raw[:,1].copy(), raw[:,2].copy()
    original_z = float(end_p[2])
    end_p[2] = HEIGHT_SETTINGS['target_m']; end_v[2] = end_a[2] = 0.
    c = coefficients(p,v,a,end_p,end_v,end_a,duration)
    lo, hi = scalar_range(c[:,2], duration)
    z = HEIGHT_SETTINGS['target_m']; band = HEIGHT_SETTINGS['tolerance_m']
    if lo < z-band-1e-9 or hi > z+band+1e-9:
        raise ValueError('reference_outside_height_band')
    maxima = {}
    for order,key,limit in [(1,'vertical_speed',HEIGHT_SETTINGS['max_vertical_speed_mps']),
                            (2,'vertical_accel',HEIGHT_SETTINGS['max_vertical_accel_mps2']),
                            (3,'vertical_jerk',HEIGHT_SETTINGS['max_vertical_jerk_mps3'])]:
        bounds = scalar_range(np.polynomial.polynomial.polyder(c[:,2],order), duration)
        maxima[key] = max(abs(x) for x in bounds)
        if maxima[key] > limit+1e-9: raise ValueError('reference_'+key+'_exceeded')
    n = max(1,int(math.ceil(duration/HEIGHT_SETTINGS['curve_step_s'])))
    pts = evaluate(c,np.linspace(0,duration,n+1)).T
    amax = norm_max(derivative(c,2),duration)
    radius = (HEIGHT_SETTINGS['body_radius_m']+HEIGHT_SETTINGS['tracking_margin_m']
              +amax*(duration/n)**2/8)
    if lo-radius <= scene['ground_z_m']: raise ValueError('reference_ground_contact')
    for box in scene['buildings']:
        # Conservative axis separation avoids unnecessary segment checks.
        if np.any(pts.min(axis=0)-radius > box['max']) or np.any(pts.max(axis=0)+radius < box['min']):
            continue
        if any(segment_box(x,y,box,radius)[0] <= radius for x,y in zip(pts,pts[1:])):
            raise ValueError('projected_reference_building_contact')
    info = dict(raw_selected_end_z_m=original_z, projected_end_z_m=float(end_p[2]),
                reference_height_range_m=[lo,hi], geometry_checked=True,
                duration_s=float(duration), **maxima)
    return c, info


def height_metrics(rows):
    """Time-weighted metrics for piecewise-linear recorded center height."""
    if not rows:
        return dict(height_band_satisfied=False, height_observed_seconds=0., height_max_error_m=None,
                    height_rmse_m=None, height_outside_seconds=None, height_min_m=None, height_max_m=None)
    t = np.array([r['elapsed_s'] for r in rows]); z = np.array([r['z'] for r in rows])
    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(z)) or np.any(np.diff(t)<=0):
        raise ValueError('Invalid height samples')
    e = z-HEIGHT_SETTINGS['target_m']; band = HEIGHT_SETTINGS['tolerance_m']
    outside = 0.; square_integral = 0.
    for dt,a,b in zip(np.diff(t),e[:-1],e[1:]):
        square_integral += dt*(a*a+a*b+b*b)/3
        cuts = [0.,1.]
        if a!=b:
            cuts += [x for x in ((-band-a)/(b-a),(band-a)/(b-a)) if 0<x<1]
        cuts.sort()
        for x,y in zip(cuts,cuts[1:]):
            if abs(a+(b-a)*(x+y)/2)>band: outside += dt*(y-x)
    duration = float(t[-1]-t[0])
    return dict(height_band_satisfied=bool(duration>0 and np.max(np.abs(e))<=band+1e-9),
                height_observed_seconds=duration, height_max_error_m=float(np.max(np.abs(e))),
                height_rmse_m=float(np.sqrt(square_integral/duration)) if duration>0 else None,
                height_outside_seconds=float(outside), height_min_m=float(z.min()), height_max_m=float(z.max()))
