"""Retain S7C metrics, then separately validate the speed experiment settings."""
import argparse, csv, json
from pathlib import Path
from rightcorner_analyze_height import review as height_review
from right_sections import compare_sections
from rightcorner_speed4_policy import SETTINGS, speed_evidence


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
               and meta.get('goal_radius') == 1 and meta.get('variant') == 'S13D_right_diag_v1'
               and all(supervisor.get(k) == 0 for k in ('logger_returncode', 'bag_returncode', 'planner_returncode')))
    checked = bool(checked and meta.get('scene_sha256')==SETTINGS['scene_sha256'])
    result['interpretation'] += ' S10 uses a known 4 m-wide L corridor with a single final goal at nominal 4 m/s with clearance-based cruise scheduling. Cruise evidence requires >=3.6 m/s for 1 s.'
    scene = json.loads((folder/'scene.json').read_text(encoding='utf-8'))
    result['section_metrics'] = compare_sections(rows, scene)
    heights = folder/'height.jsonl'
    counts = {}
    targets, scales = [], []
    if heights.exists():
        for line in heights.read_text(encoding='utf-8').splitlines():
            item = json.loads(line)
            if item.get('status') == 'accepted':
                if 'clearance_target_mps' in item and 'speed_scale' in item:
                    targets.append(item['clearance_target_mps'])
                    scales.append(item['speed_scale'])
                source = item.get('reference_source','unknown')
                counts[source] = counts.get(source,0)+1
    result.update(reference_sources=counts, fault_stop=meta.get('guard_at_finish'),
                  original_failure=meta.get('original_failure'), guidance=meta.get('guidance'))
    checked = checked and meta.get('guidance') == 'right_scheduled_centerline_guidance'
    checked = checked and bool(targets) and len(targets) == sum(counts.values())
    result.update(scheduled_cycles=len(targets), scaled_cycles=sum(x < 1 for x in scales),
                  lowest_cruise_target_mps=min(targets, default=None))
    if meta.get('original_failure') or meta.get('finish_reason') != 'post_entry_window_complete' or not counts or 'unknown' in counts:
        result['task_success'] = False
    result['interpretation'] += ' S13D diagnostic run retaining S12B uses internal map guidance and reports YOPO and map fallback counts separately.'
    result['navigation_success'] = bool(result['task_success'])
    result.update(evidence, rightcorner_settings_verified=checked)
    result['data_valid'] = bool(result['data_valid'] and checked)
    result['task_success'] = bool(result['navigation_success'] and result['data_valid']
                                  and evidence['speed_target_demonstrated'])
    if supervisor.get('brake_test_requested'):
        guard = meta.get('guard_at_finish') or {}
        result['brake_test_confirmed'] = bool(
            checked and supervisor.get('injected_speed_mps',0)>=.8
            and supervisor.get('bag_finalized') and not supervisor.get('abnormal_reason')
            and meta.get('finish_reason')=='fault_stop_confirmed'
            and guard.get('reason')=='injected_brake_test' and guard.get('phase')=='HOLD'
            and guard.get('stopped') and rows and rows[-1].get('speed_mps')
            and float(rows[-1]['speed_mps'])<=.3
            and not result.get('collision_detected') and result.get('geometry_coverage_valid'))
        result['task_success'] = False
    diagnostics = [json.loads(line) for line in heights.read_text(encoding='utf-8').splitlines()]
    accepted = [q for q in diagnostics if q.get('status') == 'accepted']
    traced = [q for q in accepted if q.get('diagnostic_version') == 'S13D_selection_trace_v1'
              and q.get('candidate_diagnostics') and q['candidate_diagnostics'][-1].get('outcome') == 'accepted']
    reasons = {}
    for q in diagnostics:
        for item in q.get('candidate_diagnostics') or []:
            if item.get('outcome') == 'rejected':
                reason = item.get('reason','unknown')
                reasons[reason] = reasons.get(reason,0)+1
    result.update(diagnostic_coverage_valid=bool(accepted) and len(traced)==len(accepted),
                  candidate_rejection_counts=reasons)
    (folder/'metrics.json').write_text(json.dumps(result, indent=2, allow_nan=False), encoding='utf-8')
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('run_dir', type=Path)
    print(json.dumps(review(p.parse_args().run_dir), indent=2))
