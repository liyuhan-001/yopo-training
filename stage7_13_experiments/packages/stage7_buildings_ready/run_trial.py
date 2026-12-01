#!/usr/bin/env python3
"""Record, analyze and package ONE flight; simulator/sensor/planner must already be ready."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import subprocess
import sys
import tarfile


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', required=True, type=Path)
    p.add_argument('--repeat', type=int, required=True, choices=(1,2,3))
    p.add_argument('--speed', type=float, default=2, choices=(2,4,6))
    p.add_argument('--goal-radius', type=float, default=1, choices=(1,2,5))
    p.add_argument('--body-radius', type=float, default=.35)
    p.add_argument('--tag', default='', help='Optional unique retry suffix, e.g. attempt02')
    a = p.parse_args()
    if a.tag and not re.fullmatch('[A-Za-z0-9_-]+', a.tag):
        p.error('Invalid tag')
    root = a.root.expanduser().resolve()
    candidates = [d for d in (root, root/'YOPO') if (d/'test_yopo_ros.py').is_file()]
    if len(candidates) != 1:
        raise SystemExit('Wrong project root')
    code = candidates[0]
    run_id = 'S7_A_w6_v%g_r%g_trial%02d' % (a.speed, a.goal_radius, a.repeat)
    if a.tag:
        run_id += '_'+a.tag
    runs = root/'stage7_experiment/runs'
    folder = runs/run_id
    if folder.exists():
        raise SystemExit('Run already exists; keep it. Use --tag attempt02 for a retry: '+str(folder))
    command = [sys.executable, str(code/'stage7_logger.py'), '--root', str(root),
               '--run-id', run_id, '--speed', str(a.speed), '--goal-radius', str(a.goal_radius),
               '--body-radius', str(a.body_radius), '--goal', '30', '0', '2',
               '--post-seconds', '10', '--timeout', '120', '--out-dir', str(runs)]
    process = subprocess.Popen(command, cwd=str(code))
    try:
        returncode = process.wait()
    except KeyboardInterrupt:
        # Terminal Ctrl+C reaches the ROS logger as well; let it flush its files.
        try:
            returncode = process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.terminate()
            returncode = process.wait(timeout=5)
    meta_file = folder/'run.json'
    if not meta_file.exists() or json.loads(meta_file.read_text())['status'] != 'finished':
        raise SystemExit('Preflight failed or interrupted before recording finalized. Keep output; restart and retry with a new tag.')
    subprocess.run([sys.executable, str(code/'analyze_stage7.py'), str(folder)], cwd=str(code), check=True)
    export = root/'stage7_experiment'/('%s_results_%s.tar.gz' % (run_id, datetime.now().strftime('%Y%m%d_%H%M%S_%f')))
    with tarfile.open(export, 'w:gz') as archive:
        archive.add(folder, arcname='runs/'+run_id)
    print('\nRESULT PACKAGE:', export)
    print('Recording complete; stop planner, then sensor, then simulator before the next flight.')
    if returncode:
        raise SystemExit(returncode)


if __name__ == '__main__':
    main()
