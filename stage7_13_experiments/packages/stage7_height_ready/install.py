#!/usr/bin/env python3
"""Install only new height experiment files; never overwrite baseline files."""
import argparse,ast,hashlib,json,shutil
from pathlib import Path

def digest(path):
    return hashlib.sha256(Path(path).read_text(encoding='utf-8-sig').encode('utf-8')).hexdigest()

def verify(root,bundle,installed=False):
    manifest=json.loads((bundle/'manifest.json').read_text(encoding='utf-8'))
    if not (root/'YOPO/test_yopo_ros.py').is_file():raise SystemExit('Expected YOPO-source with YOPO/Simulator/Controller subfolders.')
    for rel,sha in manifest['payload'].items():
        path=bundle/rel
        if not path.is_file() or digest(path)!=sha:raise SystemExit('Incomplete/changed package: '+rel)
        if rel.endswith('.py'):ast.parse(path.read_text(encoding='utf-8'),feature_version=(3,8))
    for rel,sha in manifest['dependencies'].items():
        path=root/rel
        if not path.is_file() or digest(path)!=sha:raise SystemExit('Baseline differs/missing; no files changed: '+rel)
    for rel in manifest['install']:
        path=root/rel
        if path.exists() and digest(path)!=manifest['payload'][rel]:raise SystemExit('Different height file exists; refusing overwrite: '+rel)
        if installed and not path.is_file():raise SystemExit('Run install.py first: '+rel)
    return manifest

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',required=True,type=Path);a=p.parse_args()
    root=a.root.expanduser().resolve();bundle=Path(__file__).resolve().parent
    manifest=verify(root,bundle)
    # Precheck every file before adding anything. A same-version reinstall is safe.
    created=[]
    try:
        for rel in manifest['install']:
            target=root/rel
            if target.exists():continue
            with target.open('xb') as dst:
                created.append(target)
                with (bundle/rel).open('rb') as src:shutil.copyfileobj(src,dst)
        verify(root,bundle,installed=True)
    except Exception:
        for path in created:path.unlink()
        raise
    print('HEIGHT EXPERIMENT INSTALLED AND VERIFIED.')
    print('Only new files added to:',root/'YOPO')
    print('No Simulator rebuild or model training required.')

if __name__=='__main__':main()
