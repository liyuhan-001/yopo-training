#!/usr/bin/env python3
"""Add a separate rightcornering experiment and clone Simulator/src without touching it."""
import argparse,ast,hashlib,json,os,shutil,tempfile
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
        if path.exists() and digest(path)!=manifest['payload'][rel]:raise SystemExit('Different rightcorner file exists; refusing overwrite: '+rel)
        if installed and not path.is_file():raise SystemExit('Run install.py first: '+rel)
    sim=root/'Simulator_rightcorner';state_file=sim/'install_state.json'
    if sim.exists():
        if not state_file.is_file():raise SystemExit('Simulator_rightcorner already exists without installation state; keep it and inspect before retrying.')
        state=json.loads(state_file.read_text(encoding='utf-8'))
        if state.get('version')!=manifest['simulator_version'] or state.get('status')!='installed':raise SystemExit('Incomplete/different rightcorner simulator installation; do not compile.')
        if source_inventory(sim/'src')!=state['source_sha256']:raise SystemExit('Tightcorner simulator source changed; refusing to run.')
        for rel in manifest['simulator_payload']:
            if digest(root/rel)!=manifest['payload'][rel]:raise SystemExit('Tightcorner map/config mismatch: '+rel)
    elif installed:raise SystemExit('Run install.py before building Simulator_rightcorner.')
    return manifest

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',required=True,type=Path);a=p.parse_args()
    root=a.root.expanduser().resolve();bundle=Path(__file__).resolve().parent
    manifest=verify(root,bundle);sim=root/'Simulator_rightcorner';src=root/'Simulator_tightcorner/src'
    if not (src/'CMakeLists.txt').is_file() or not (src/'package.xml').is_file():
        raise SystemExit('Expected Simulator/src CMakeLists.txt and package.xml. No files changed.')
    if not sim.exists():
        original_inventory=source_inventory(src)
        with tempfile.TemporaryDirectory(dir=root) as temp:
            staging = Path(temp)/'Simulator_rightcorner'
            shutil.copytree(src, staging/'src')
            if source_inventory(staging/'src') != original_inventory:
                raise SystemExit('Simulator source snapshot differs.')
            for rel in manifest['simulator_payload']:
                shutil.copyfile(bundle/rel, staging/Path(rel).relative_to('Simulator_rightcorner'))
            state = dict(version=manifest['simulator_version'],status='installed',
                         original_source_sha256=original_inventory,source_sha256=source_inventory(staging/'src'))
            (staging/'install_state.json').write_text(json.dumps(state,indent=2),encoding='utf-8')
            staging.rename(sim)
    for rel in manifest['install']:
        target=root/rel
        if not target.exists():
            # An interrupted copy cannot leave a truncated installed module.
            with tempfile.NamedTemporaryFile(dir=target.parent,delete=False) as temp:
                pending=Path(temp.name)
            try:
                shutil.copyfile(bundle/rel,pending)
                os.link(pending,target)
            finally:
                pending.unlink()
    verify(root,bundle,installed=True)
    print('S12 RIGHT INSTALLED AND VERIFIED.')
    print('Build Simulator_rightcorner before the first flight.')

if __name__=='__main__':main()
