"""Apply original S7 evaluation, then require healthy terminal control and bag closure."""
import json,argparse
from pathlib import Path
from narrow_analyze_geometry import analyze,plot

def review(folder):
    result,rows,scene=analyze(folder)
    meta=json.loads((folder/'run.json').read_text(encoding='utf-8'))
    supervisor=json.loads((folder/'supervisor.json').read_text(encoding='utf-8'))
    health=meta.get('control_health_at_finish',{})
    terminal_ok=bool(health.get('healthy') and health.get('mode')=='HOLD'
                     and 'TERMINAL' in health.get('modes_seen',[]) and meta.get('terminal_plan'))
    bag_ok=bool(supervisor.get('bag_finalized') and supervisor.get('logger_returncode')==0
                and supervisor.get('abnormal_reason') is None)
    result.update(variant=meta.get('variant'),terminal_control_complete=terminal_ok,
                  bag_finalized=bag_ok,terminal_plan=meta.get('terminal_plan'),
                  terminal_settings=meta.get('terminal_settings'))
    result['data_valid']=bool(result['data_valid'] and health.get('healthy') and bag_ok)
    result['task_success']=bool(result['task_success'] and result['data_valid'] and terminal_ok)
    result['interpretation']+=' Terminal v1 uses a known fixed map and existing position controller; not a general learned navigation result.'
    (folder/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
    if rows:
        try:plot(folder,rows,scene,result)
        except ImportError:pass
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('run_dir',type=Path);a=p.parse_args()
    print(json.dumps(review(a.run_dir),indent=2))
