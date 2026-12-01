"""Verify S12 and install uniquely named diagnostic modules without overwriting it."""
import argparse,ast,hashlib,importlib.util,json,os,shutil,tempfile
from pathlib import Path

def digest(path): return hashlib.sha256(path.read_text(encoding='utf-8-sig').encode()).hexdigest()
def verify(root,bundle,installed=False):
    manifest=json.loads((bundle/'manifest.json').read_text(encoding='utf-8'))
    for rel,sha in manifest['payload'].items():
        path=bundle/rel
        if not path.is_file() or digest(path)!=sha: raise SystemExit('Changed/incomplete diagnostic package: '+rel)
        if rel.endswith('.py'): ast.parse(path.read_text(encoding='utf-8'),feature_version=(3,8))
    for rel,sha in manifest['dependencies'].items():
        path=root/rel
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=sha:
            raise SystemExit('S12 dependency differs: '+rel)
    spec=importlib.util.spec_from_file_location('s12_verified_installer',root/'stage12_rightcorner_ready/install.py')
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    mod.verify(root,root/'stage12_rightcorner_ready',installed=True)
    for rel in manifest['install']:
        path=root/rel
        if path.exists() and digest(path)!=manifest['payload'][rel]: raise SystemExit('Different diagnostic file exists: '+rel)
        if installed and not path.is_file(): raise SystemExit('Run diagnostic install.py first: '+rel)
    return manifest

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);a=p.parse_args()
    root=a.root.expanduser().resolve();bundle=Path(__file__).resolve().parent
    manifest=verify(root,bundle)
    for rel in manifest['install']:
        target=root/rel
        if not target.exists():
            with tempfile.NamedTemporaryFile(dir=target.parent,delete=False) as f: pending=Path(f.name)
            try:
                shutil.copyfile(bundle/rel,pending);os.link(pending,target)
            finally: pending.unlink()
    verify(root,bundle,installed=True)
    print('S13 DIAGNOSTIC INSTALLED. Reuse S12 terminals 1-3; no simulator rebuild required.')
if __name__=='__main__':main()
