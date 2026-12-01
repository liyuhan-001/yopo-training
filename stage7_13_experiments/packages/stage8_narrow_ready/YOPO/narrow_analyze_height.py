"""Keep S7B evaluation and separately add the predeclared height criterion."""
import argparse, csv, json
from pathlib import Path
from narrow_analyze_terminal import review as terminal_review
from narrow_analyze_geometry import analyze as stage7_analyze
from narrow_height_policy import height_metrics, HEIGHT_SETTINGS


def review(folder):
    meta = json.loads((folder/'run.json').read_text(encoding='utf-8'))
    with (folder/'odom.csv').open(newline='',encoding='utf-8') as f:
        rows = [{k:float(v) for k,v in r.items() if v!=''} for r in csv.DictReader(f)]
    if rows:
        result = terminal_review(folder)
    else:
        result,_,_ = stage7_analyze(folder)
        result.update(variant=meta.get('variant'),terminal_control_complete=False)
    height = height_metrics(rows)
    evidence = meta.get('height_evidence',{})
    checked = bool(meta.get('height_settings')==HEIGHT_SETTINGS and evidence.get('accepted',0)>0
                   and evidence.get('rejected',0)==0)
    result['arrival_and_hold_success'] = bool(result['task_success'])
    result.update(height)
    result.update(height_settings=meta.get('height_settings'), height_projection_recorded=checked,
                  height_evidence=evidence)
    result['data_valid'] = bool(result['data_valid'] and checked)
    result['task_success'] = bool(result['arrival_and_hold_success'] and result['data_valid'] and height['height_band_satisfied'])
    result.setdefault('interpretation','')
    result['interpretation'] += ' S8 additionally requires recorded center height within 2 +/- 0.30 m throughout. Known fixed-map height projection, not a general urban-flight policy.'
    (folder/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('run_dir',type=Path)
    print(json.dumps(review(p.parse_args().run_dir),indent=2))
