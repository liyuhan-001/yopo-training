#!/usr/bin/env python3
"""Add a separate tightcornering experiment and clone Simulator/src without touching it."""
import argparse,ast,hashlib,json,shutil
from pathlib import Path

def digest(path):
    return hashlib.sha256(Path(path).read_text(encoding='utf-8-sig').encode()).hexdigest()

def raw_digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def source_inventory(src):
    result={}
    for p in sorted(src.rglob('*')):
        if p.is_symlink():raise SystemExit('Unexpected source symlink; no automatic clone: '+str(p))
        if p.is_file():result[p.relative_to(src).as_posix()]=raw_digest(p)
    return result

def verify(root,bundle,installed=False):
    manifest=json.loads((bundle/'manifest.json').read_text(encoding='utf-8'))
    if not (root/'YOPO/test_yopo_ros.py').is_file():raise SystemExit('Expected YOPO-source outer root.')
    for rel,sha in manifest['payload'].items():
        path=bundle/rel
        if not path.is_file() or digest(path)!=sha:raise SystemExit('Incomplete/changed package: '+rel)
        if rel.endswith('.py'):ast.parse(path.read_text(encoding='utf-8'),feature_version=(3,8))
    for rel,sha in manifest['dependencies'].items():
        path=root/rel
        if not path.is_file() or raw_digest(path)!=sha:raise SystemExit('Baseline differs/missing; no files changed: '+rel)
    for rel in manifest['install']:
        path=root/rel
        if path.exists() and digest(path)!=manifest['payload'][rel]:raise SystemExit('Different tightcorner file exists; refusing overwrite: '+rel)
        if installed and not path.is_file():raise SystemExit('Run install.py first: '+rel)
    sim=root/'Simulator_tightcorner';state_file=sim/'install_state.json'
    if sim.exists():
        if not state_file.is_file():raise SystemExit('Simulator_tightcorner already exists without installation state; keep it and inspect before retrying.')
        state=json.loads(state_file.read_text(encoding='utf-8'))
        if state.get('version')!=manifest['version'] or state.get('status')!='installed':raise SystemExit('Incomplete/different tightcorner simulator installation; do not compile.')
        if source_inventory(sim/'src')!=state['source_sha256']:raise SystemExit('Tightcorner simulator source changed; refusing to run.')
        for rel in manifest['simulator_payload']:
            if digest(root/rel)!=manifest['payload'][rel]:raise SystemExit('Tightcorner map/config mismatch: '+rel)
    elif installed:raise SystemExit('Run install.py before building Simulator_tightcorner.')
    return manifest

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',required=True,type=Path);a=p.parse_args()
    root=a.root.expanduser().resolve();bundle=Path(__file__).resolve().parent
    manifest=verify(root,bundle);sim=root/'Simulator_tightcorner';src=root/'Simulator/src'
    if not (src/'CMakeLists.txt').is_file() or not (src/'package.xml').is_file():
        raise SystemExit('Expected Simulator/src CMakeLists.txt and package.xml. No files changed.')
    if not sim.exists():
        original_inventory=source_inventory(src)
        sim.mkdir()
        state=dict(version=manifest['version'],status='preparing',original_source_sha256=original_inventory)
        state_file=sim/'install_state.json';state_file.write_text(json.dumps(state,indent=2),encoding='utf-8')
        # Only source is copied. Build products, caches and old binaries are not.
        shutil.copytree(src,sim/'src')
        if source_inventory(sim/'src')!=original_inventory:raise SystemExit('Clone verification failed; original Simulator untouched.')
        for rel in manifest['simulator_payload']:shutil.copyfile(bundle/rel,root/rel)
        state.update(status='installed',source_sha256=source_inventory(sim/'src'))
        state_file.write_text(json.dumps(state,indent=2),encoding='utf-8')
    for rel in manifest['install']:
        target=root/rel
        if not target.exists():
            with target.open('xb') as dst,(bundle/rel).open('rb') as source:shutil.copyfileobj(source,dst)
    verify(root,bundle,installed=True)
    print('TIGHTCORNER EXPERIMENT INSTALLED AND VERIFIED.')
    print('Original Simulator and all previous experiment files preserved. Build Simulator_tightcorner with CUDA 12.8 next.')

if __name__=='__main__':main()
