#!/usr/bin/env python3
"""Install/revert checked fixed-building map source. Compile Simulator after either action."""
import argparse
import ast
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil


def digest(path):
    return hashlib.sha256(Path(path).read_text(encoding='utf-8-sig').encode()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', required=True, type=Path)
    p.add_argument('--restore', action='store_true')
    args = p.parse_args()
    root = args.root.expanduser().resolve()
    bundle = Path(__file__).resolve().parent
    manifest = json.loads((bundle/'manifest.json').read_text(encoding='utf-8'))
    candidates = [d for d in (root, root/'YOPO') if (d/'test_yopo_ros.py').is_file()]
    if len(candidates) != 1 or not (root/'Simulator/src/src/maps.cpp').is_file():
        raise SystemExit('Wrong root or ambiguous planner directory. No files changed.')
    code = candidates[0]
    def dest(rel):
        return code/rel[5:] if rel.startswith('YOPO/') else root/rel
    state_path = root/'stage7_experiment/install_state.json'
    # Runtime/source integrity is mandatory; documentation is not an install input.
    for rel, sha in manifest['payload'].items():
        if not (bundle/rel).is_file():
            raise SystemExit('Required package file missing: '+rel+'; extract the complete package again. No files changed.')
        if digest(bundle/rel) != sha:
            raise SystemExit('Package checksum mismatch: '+rel)
        if rel.endswith('.py'):
            ast.parse((bundle/rel).read_text(encoding='utf-8'))
    state = json.loads(state_path.read_text()) if state_path.exists() else None
    if args.restore:
        if not state or state['status'] != 'installed':
            raise SystemExit('No active installation to restore.')
        checks = []
        for rel in manifest['replace']:
            target = dest(rel)
            saved = root/state['backup']/rel
            if digest(target) != manifest['payload'][rel] or digest(saved) != state['original'][rel]:
                raise SystemExit('Current or backup file changed; refusing to overwrite: '+rel)
            checks.append((saved, target))
        for saved, target in checks:
            shutil.copyfile(saved, target)
        state['status'] = 'restored'
        state_path.write_text(json.dumps(state, indent=2), encoding='utf-8')
        print('Original map source/config restored. Rebuild Simulator before forest experiments.')
        return
    for rel, expected in manifest['dependencies'].items():
        if not dest(rel).is_file() or digest(dest(rel)) != expected:
            raise SystemExit('Required stage-6 file differs/missing; no writes: '+rel)
    if state and state['status'] == 'installed':
        for rel in manifest['install']:
            if not dest(rel).is_file() or digest(dest(rel)) != manifest['payload'][rel]:
                raise SystemExit('Active stage-7 install differs: '+rel)
        print('Already installed and verified. Rebuild Simulator if not yet done.')
        return
    for rel in manifest['replace']:
        if not dest(rel).is_file() or digest(dest(rel)) not in manifest['accepted_originals'][rel]:
            raise SystemExit('Source/config version differs; no files written: '+rel)
    for rel in manifest['install']:
        if rel not in manifest['replace'] and dest(rel).exists() and digest(dest(rel)) != manifest['payload'][rel]:
            raise SystemExit('Different stage-7 file already exists: '+rel)
    backup = root/'stage7_experiment/backups'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    backup.mkdir(parents=True, exist_ok=False)
    originals = {}
    for rel in manifest['replace']:
        saved = backup/rel
        saved.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(dest(rel), saved)
        originals[rel] = digest(saved)
    state = dict(status='installing', backup=backup.relative_to(root).as_posix(), original=originals)
    state_path.write_text(json.dumps(state, indent=2), encoding='utf-8')
    try:
        for rel in manifest['install']:
            target = dest(rel)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(bundle/rel, target)
        for rel in manifest['install']:
            assert digest(dest(rel)) == manifest['payload'][rel], rel
    except Exception:
        for rel in manifest['replace']:
            shutil.copyfile(backup/rel, dest(rel))
        state['status'] = 'rolled_back'
        state_path.write_text(json.dumps(state, indent=2), encoding='utf-8')
        raise
    state['status'] = 'installed'
    state_path.write_text(json.dumps(state, indent=2), encoding='utf-8')
    print('STAGE7 INSTALLED. Backup:', backup)
    print('Planner directory:', code)
    print('Next: rebuild Simulator, then use run_sensor.py. Old sensor binary is not accepted.')


if __name__ == '__main__':
    main()
