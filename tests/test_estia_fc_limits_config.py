"""Validate opt-in FC limits and the optional status entity without devices."""
from pathlib import Path
import subprocess,sys,tempfile,yaml
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="estia-fc-limits-") as temp:
    temp=Path(temp);build=temp/'build'
    config={"esphome":{"name":"estia-fc-test","build_path":str(build)},"host":{},"logger":{"baud_rate":0},
            "external_components":[{"source":{"type":"local","path":str(root/'components')}}],
            "uart":{"port":"/dev/null","baud_rate":2400,"parity":"NONE"},
            "climate":[{"platform":"toshiba_ab","id":"estia","name":"DHW","frame_format":"estia"}]}
    path=temp/'case.yaml'
    def run(*args):
        path.write_text(yaml.safe_dump(config),encoding='utf-8')
        return subprocess.run([sys.executable,'-m','esphome',*args,str(path)],capture_output=True,text=True)
    result=run('compile','--only-generate');assert result.returncode==0,result.stdout+result.stderr
    source=(build/'src/main.cpp').read_text();assert 'set_zone1_fc_limits(false)' in source
    assert 'set_zone1_fc_limits_status(' not in source
    unit=config['climate'][0]
    unit['zone1_fc_limits']=True
    unit['zone1_fc_limits_status']={'name':'FC guard','id':'fc_guard'}
    result=run('compile','--only-generate');assert result.returncode==0,result.stdout+result.stderr
    source=(build/'src/main.cpp').read_text();assert 'set_zone1_fc_limits(true)' in source
    assert 'set_zone1_fc_limits_status(fc_guard)' in source
    for mode in ['a0','normal','tu2c','auto']:
        unit['frame_format']=mode;result=run('config')
        assert result.returncode and 'zone1_fc_limits requires frame_format: estia' in result.stdout+result.stderr
    unit['frame_format']='estia';unit['zone1_fc_limits']=False
    result=run('config');assert result.returncode and 'zone1_fc_limits_status requires' in result.stdout+result.stderr
print('FC-limit configuration checks passed')
