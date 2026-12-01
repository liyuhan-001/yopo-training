#!/usr/bin/env python3
"""Independently recompute clearance/contact metrics and fixed-route task outcome."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from analyze_stage6 import metrics
from rightcorner_geometry import GeometryTracker, GEOMETRY_FIELDS, load_scene, scene_hash


def analyze(folder):
    meta = json.loads((folder/'run.json').read_text(encoding='utf-8'))
    if meta.get('status') != 'finished':
        raise ValueError('Recording is not finished')
    scene = load_scene(folder/'scene.json')
    if scene_hash(scene) != meta['scene_sha256']:
        raise ValueError('Scene hash mismatch')
    for rel, sha in meta['files_sha256'].items():
        if sha == 'missing':
            raise ValueError('Required snapshot missing: '+rel)
        path = folder/'snapshot'/rel
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != sha:
            raise ValueError('Snapshot integrity failure: '+rel)
    with (folder/'odom.csv').open(newline='', encoding='utf-8') as f:
        rows = [{k:float(v) if v != '' else None for k,v in r.items()} for r in csv.DictReader(f)]
    if not rows:
        result = dict(run_id=meta['run_id'], finish_reason=meta.get('finish_reason'),
                      data_valid=False, task_success=False, collision_status='not_evaluated_no_samples')
        (folder/'metrics.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        return result, rows, scene
    tracker = GeometryTracker(scene, meta['body_radius'])
    entered = False
    entry_t = None
    for r in rows:
        if not all(math.isfinite(v) for v in r.values() if v is not None):
            raise ValueError('Non-finite CSV data')
        pos = [r[k] for k in ('x','y','z')]
        error = math.dist(pos, meta['goal'])
        speed = math.sqrt(sum(r[k]**2 for k in ('vx','vy','vz')))
        if error < meta['goal_radius'] and not entered:
            entered, entry_t = True, r['stamp']
        expected = dict(elapsed_s=r['stamp']-rows[0]['stamp'], speed_mps=speed,
                        goal_error_m=error, entered=int(entered))
        expected.update(tracker.add(r['stamp'], pos))
        if entry_t is not None:
            expected['after_entry_s'] = r['stamp']-entry_t
        elif r['after_entry_s'] is not None:
            raise ValueError('Unexpected entry clock')
        for key,value in expected.items():
            if r[key] is None or not math.isclose(value, r[key], rel_tol=1e-8, abs_tol=1e-8):
                raise ValueError('Recomputed field differs: '+key)
    result = metrics(rows, meta)
    result.update(tracker.summary())
    complete_window = (meta.get('finish_reason') == 'post_entry_window_complete'
                       and entry_t is not None and rows[-1]['stamp']-entry_t >= meta['post_seconds'])
    result['data_valid'] = bool(meta.get('scene_session_verified') and meta['frame_id'] == scene['frame']
                                and meta['samples'] == len(rows) and result['geometry_coverage_valid']
                                and meta.get('finish_reason') in ('post_entry_window_complete', 'no_entry_timeout'))
    result['task_success'] = bool(result['data_valid'] and complete_window and result['route_completed']
                                  and not result['collision_detected'] and result['position_and_speed_satisfied_at_end'])
    result['interpretation'] = ('Task success is limited to this assumed sphere, fixed scene, recorded time window, '
                                'piecewise-linear path and fixed 1m/0.3mps/1s end evaluation. '
                                'It does not prove physical crash-free flight or exact inter-sample motion.')
    (folder/'metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    return result, rows, scene


def plot(folder, rows, scene, result):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    ax = axes[0,0]
    for b in scene['buildings']:
        ax.add_patch(Rectangle(b['min'][:2], b['max'][0]-b['min'][0], b['max'][1]-b['min'][1],
                               color='#607d8b', alpha=.7))
    ax.plot([r['x'] for r in rows], [r['y'] for r in rows], color='#1565c0', label='Recorded center path')
    ax.scatter([scene['start'][0],scene['goal'][0]],[scene['start'][1],scene['goal'][1]], marker='x', color='black')
    ax.set(xlim=(scene['evaluation_domain']['min'][0],scene['evaluation_domain']['max'][0]), ylim=(scene['evaluation_domain']['min'][1],scene['evaluation_domain']['max'][1]), xlabel='x (m)', ylabel='y (m)', title='Building layout and path')
    ax.set_aspect('equal'); ax.legend(fontsize=8)
    t = [r['elapsed_s'] for r in rows]
    axes[0,1].plot(t, [r['goal_error_m'] for r in rows], label='Goal error (m)')
    axes[0,1].plot(t, [r['speed_mps'] for r in rows], label='Speed (m/s)')
    axes[0,1].axhline(1, linestyle=':', color='gray'); axes[0,1].legend()
    axes[1,0].plot(t, [r['segment_building_clearance_m'] for r in rows], label='Building clearance')
    axes[1,0].plot(t, [r['segment_obstacle_clearance_m'] for r in rows], label='All obstacles incl. ground')
    axes[1,0].axhline(0, color='red', linestyle='--', label='Contact boundary')
    axes[1,0].set_ylabel('Sphere surface clearance (m)'); axes[1,0].legend(fontsize=8)
    axes[1,1].plot(t, [r['z'] for r in rows], label='Center height')
    axes[1,1].set_ylabel('z (m)'); axes[1,1].legend()
    for ax in (axes[0,1], axes[1,0], axes[1,1]):
        ax.set_xlabel('Elapsed (s)'); ax.grid(alpha=.2)
    fig.suptitle(result['run_id']+' | geometric contact: '+str(result['collision_detected']))
    fig.tight_layout(); fig.savefig(folder/'curves.png', dpi=160); plt.close(fig)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('run_dir', type=Path)
    a = p.parse_args()
    result, rows, scene = analyze(a.run_dir)
    print(json.dumps(result, indent=2))
    if rows:
        try:
            plot(a.run_dir, rows, scene, result)
        except ImportError:
            print('metrics.json saved. matplotlib unavailable; no plot created.')
