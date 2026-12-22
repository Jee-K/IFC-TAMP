"""Build one height variant. Use direct and clear in a disposable checkout only."""
from pathlib import Path
import json,sys
from generate import OUT,designs,bay,write
import control,access
def prepare(h,case):
    assert h in (250,350,400,500,640)
    designs['E']=(600,420,h,30)
    if case=='bay':
        stem=f'Deck_{h}'
        write(stem,bay(*designs['E']))
    elif case in ('direct','clear'):
        control.main(case)
        stem='GridE_access'
    else:
        assert case=='grid'
        stem=f'Deck_{h}_access'
        access.generate(stem)
    manifest=OUT/(stem+'.json')
    data=json.loads(manifest.read_text())
    assert len(data['members'])==(10 if case=='bay' else 90)
    assert len(data['connections'])==(12 if case=='bay' else 108)
    assert abs(data['aabb_max'][2]-(h+60)/1000)<1e-8
    if case!='grid': Path('probe.json').write_bytes(manifest.read_bytes())
if __name__=='__main__':prepare(int(sys.argv[1]),sys.argv[2])
