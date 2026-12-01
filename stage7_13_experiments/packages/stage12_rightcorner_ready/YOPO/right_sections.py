"""Observed section metrics for comparing the S12B policy to S12A."""
import numpy as np
from rightcorner_geometry import segment_box

# Same spatial sections used to compare the S10 speed sweep.
SECTIONS = {'entry': ((8, 12), (-2, 2)), 'turn': ((16.5, 100), (-3.5, 0)),
            'exit': ((18, 22), (-12, -8))}


def clipped_interval(p, q, bounds):
    low, high = 0., 1.
    for start, stop, (left, right) in zip(p, q, bounds):
        if start == stop:
            if not left <= start <= right:
                return None
            continue
        a, b = sorted(((left-start)/(stop-start), (right-start)/(stop-start)))
        low, high = max(low, a), min(high, b)
    return (low, high) if high > low else None


def compare_sections(rows, scene):
    values = np.asarray([[float(row[k]) for k in ('elapsed_s','x','y','z','vx','vy','vz')]
                         for row in rows], dtype=float).reshape(-1,7)
    speed = np.linalg.norm(values[:,4:],axis=1)
    sections = {}
    for name, bounds in SECTIONS.items():
        elapsed = integral = 0.
        smallest = float('inf')
        for i in range(1, len(values)):
            p, q = values[i-1,1:4], values[i,1:4]
            clipped = clipped_interval(p[:2], q[:2], bounds)
            if clipped is None:
                continue
            lo, hi = clipped
            dt = (hi-lo)*(values[i,0]-values[i-1,0])
            elapsed += dt
            integral += dt*(speed[i-1]+.5*(lo+hi)*(speed[i]-speed[i-1]))
            left, right = p+lo*(q-p), p+hi*(q-p)
            for box in scene['buildings']:
                smallest = min(smallest, segment_box(left,right,box,.35)[0]-.35)
        sections[name] = dict(time_s=elapsed, mean_speed_mps=integral/elapsed if elapsed else None,
                              min_building_clearance_m=smallest if elapsed else None)
    return sections
