"""Create complete and target-only diagnostic scenes for design E."""
from generate import bay,write,designs,guid,OUT
import json
def grid(opened=False):
    for r,y in [('N',930),('M',0),('S',-930)]:
        for c,x in [('W',-1060),('C',0),('E',1060)]:
            if opened and r+c=='NC': continue
            for v in bay(*designs['E']):
                v['name']=v['name'].replace('_NC_',f'_{r+c}_')
                v['guid']=guid(v['name'])
                for key in ['center','aabb_min','aabb_max']:
                    v[key]=[round(a+b/1000,6) for a,b in zip(v[key],(x,y,0))]
                yield v
def generate(name):
    mode=name.split('_')[-1]
    ms=sorted(grid(mode=='open'),key=lambda v:(v['ifc_type'],v['guid']))
    target='J_NC_2' if mode=='exterior' else 'J_MC_2'
    for m in ms:
        r=['Joist','Beam','Column'].index(m['source_type'])
        if mode=='access':
            if '_NC_' not in m['name']:r=3 if m['name']==target else r+4
        elif mode=='first':
            if '_NC_' not in m['name']:r+=3
        elif mode!='layer' and m['name']!=target:r+=1
        m.update(group='grp_'+str(r),removal_rank=r)
    import generate as g
    import itertools
    edges=[]
    for a,b in itertools.combinations(ms,2):
        d=[min(u,v)-max(p,q) for u,v,p,q in zip(a['aabb_max'],b['aabb_max'],a['aabb_min'],b['aabb_min'])]
        if min(d)<-.02001:continue
        assert d[2]==0 and min(d[:2])>.002
        t,s=sorted((a,b),key=lambda v:v['removal_rank'])
        assert t['aabb_min'][2]==s['aabb_max'][2] and t['removal_rank']<s['removal_rank']
        edges.append(dict(a=a['guid'],b=b['guid'],above=t['guid'],below=s['guid'],direction='z',overlap_area=round(d[0]*d[1],6)))
    assert len(edges)==(96 if mode=='open' else 108)
    obj=dict(schema_version=2,source_ifc=name+'.ifc',members=ms,group_order=sorted({v['group'] for v in ms}),connections=edges)
    for k,op in [('aabb_min',min),('aabb_max',max)]:obj[k]=list(map(op,zip(*(v[k] for v in ms))))
    (OUT/(name+'.json')).write_text(json.dumps(obj,indent=2)+'\n')
    g.ifc(name,ms)
if __name__=='__main__':
    for mode in ('access','layer','end_first','closed','open','exterior'):generate('GridE_'+mode)
