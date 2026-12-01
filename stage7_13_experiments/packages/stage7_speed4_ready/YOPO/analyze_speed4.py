"""Retain S7C metrics, then separately validate the speed experiment settings."""
import argparse, csv, json
from pathlib import Path
from analyze_height import review as height_review
from speed4_policy import SETTINGS, speed_evidence


def review(folder):
    result = height_review(folder)
    meta = json.loads((folder/'run.json').read_text(encoding='utf-8'))
    supervisor = json.loads((folder/'supervisor.json').read_text(encoding='utf-8'))
    with (folder/'odom.csv').open(newline='', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    terminal = meta.get('terminal_plan') or {}
    elapsed = (terminal['start_ros_time']-meta['start_odom_stamp']
               if 'start_ros_time' in terminal and 'start_odom_stamp' in meta else None)
    evidence = speed_evidence(rows, elapsed)
    checked = (meta.get('terminal_settings') == SETTINGS and meta.get('speed') == 4
               and meta.get('goal_radius') == 1 and meta.get('variant') == 'S7E_speed4_v1_known_map'
               and all(supervisor.get(k) == 0 for k in ('logger_returncode', 'bag_returncode', 'planner_returncode')))
    result['navigation_success'] = bool(result['task_success'])
    result.update(evidence, speed4_settings_verified=checked)
    result['data_valid'] = bool(result['data_valid'] and checked)
    result['task_success'] = bool(result['navigation_success'] and result['data_valid']
                                  and evidence['speed_target_demonstrated'])
    result['interpretation'] += (' S7E configures cruise speed 4 m/s and an earlier checked terminal handoff;'
        ' it additionally requires at least 1 s of consecutive cruise samples at >=3.6 m/s.'
        ' Speed scaling also changes the original lattice acceleration and horizon; this is not an isolated speed-only causal test.')
    (folder/'metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('run_dir', type=Path)
    print(json.dumps(review(p.parse_args().run_dir), indent=2))
