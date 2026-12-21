"""Run with Python 3.10+ to regenerate IFC4 and IFC-TAMP v2 scenes. No dependencies."""
import argparse, uuid, json, itertools
from pathlib import Path
OUT=Path(__file__).resolve().parent
def guid(s):
    n=uuid.uuid5(uuid.NAMESPACE_URL,'https://example.org/frame-lab/bay10/'+s).int
    return ''.join('0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz_$'[(n>>i)&63] for i in range(126,-1,-6))
def bay(length,span,height,depth):
    code,x,y='NC',0,0
    half,dy=(length-40)//2,(span-40)//2
    # All authoring dimensions are integer mm. x,y locate the bay centre.
    def part(role,k,u,v,z,a,b,h):
        name=role[0]+ '_' +code+'_'+str(k)
        return dict(name=name,guid=guid(name),source_type=role,ifc_type='Ifc'+('Member' if role=='Joist' else role),
          aabb_min=[(x+u-a/2)/1000,(y+v-b/2)/1000,z/1000],
          aabb_max=[(x+u+a/2)/1000,(y+v+b/2)/1000,(z+h)/1000],
          dimensions=[a/1000,b/1000,h/1000],center=[(x+u)/1000,(y+v)/1000,(z+h/2)/1000])
    for s,v in [('S',-dy),('N',dy)]:
        for i,u in enumerate([-half,half]):
            yield part('Column',s+str(i),u,v,0,40,40,height)
        yield part('Beam',s,0,v,height,2*half+40,40,depth)
    for i,u in enumerate([round(i*half/4) for i in (-3,-1,1,3)]):
        yield part('Joist',i,u,0,height+depth,40,2*dy+40,depth)
def ifc(stem,ms):
    lines=[]
    def add(s):
        k='#'+str(len(lines)+1)
        lines.append(k+'='+s+';')
        return k
    def axis(x,y,z):
        p=add(f'IFCCARTESIANPOINT(({x:.3f},{y:.3f},{z:.3f}))')
        return add(f'IFCAXIS2PLACEMENT3D({p},$,$)')
    def gid(s): return "'"+guid(stem+'/'+s)+"'"
    o=axis(0,0,0)
    up=add('IFCDIRECTION((0.,0.,1.))')
    ctx=add(f"IFCGEOMETRICREPRESENTATIONCONTEXT($,'Model',3,1.E-6,{o},$)")
    units=[add(f'IFCSIUNIT(*,.{u}UNIT.,$,.{v}.)') for u,v in [('LENGTH','METRE'),('AREA','SQUARE_METRE'),('VOLUME','CUBIC_METRE'),('PLANEANGLE','RADIAN')]]
    unit=add('IFCUNITASSIGNMENT(('+','.join(units)+'))')
    root=add(f"IFCPROJECT({gid('project')},$,'{stem}',$,$,$,$,({ctx}),{unit})")
    pl='$'
    for typ,end in [('SITE',',$,$,$,$,$'),('BUILDING',',$,$,$'),('BUILDINGSTOREY',',0.')]:
        pl=add(f'IFCLOCALPLACEMENT({pl},{o})')
        el=add(f"IFC{typ}({gid(typ)},$,'{typ}',$,$,{pl},$,$,.ELEMENT.{end})")
        add(f"IFCRELAGGREGATES({gid('rel'+typ)},$,$,$,{root},({el}))")
        root=el
    ids=[]
    for m in ms:
        n=m['name']; role=m['source_type']; a,b,h=m['dimensions']
        pos=axis(*m['center'][:2],m['aabb_min'][2])
        loc=add(f'IFCLOCALPLACEMENT({pl},{pos})')
        profile=add(f'IFCRECTANGLEPROFILEDEF(.AREA.,$,$,{a:.4f},{b:.4f})')
        solid=add(f'IFCEXTRUDEDAREASOLID({profile},{o},{up},{h:.4f})')
        rep=add(f"IFCSHAPEREPRESENTATION({ctx},'Body','SweptSolid',({solid}))")
        body=add(f'IFCPRODUCTDEFINITIONSHAPE($,$,({rep}))')
        kind='MEMBER' if role=='Joist' else role.upper()
        prod=add(f"{m['ifc_type'].upper()}('{m['guid']}',$,'{n}',$,'{role}',{loc},{body},'{n}',.{kind}.)")
        ids.append(prod)
        g=add(f"IFCPROPERTYSINGLEVALUE('RemovalGroup',$,IFCLABEL('{m['group']}'),$)")
        rank=add(f"IFCPROPERTYSINGLEVALUE('RemovalRank',$,IFCINTEGER({m['removal_rank']}),$)")
        ps=add(f"IFCPROPERTYSET({gid('ps'+n)},$,'Pset_DeconTAMP',$,({g},{rank}))")
        add(f"IFCRELDEFINESBYPROPERTIES({gid('rel'+n)},$,$,$,({prod}),{ps})")
    add(f"IFCRELCONTAINEDINSPATIALSTRUCTURE({gid('contains')},$,$,$,({','.join(ids)}),{root})")
    (OUT/(stem+'.ifc')).write_text("""ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('ViewDefinition [ReferenceView_V1.2]'),'2;1');
FILE_NAME('%s.ifc','2026-12-21T12:00:00',('FrameLab'),('FrameLab'),'Python','FrameLab','');
FILE_SCHEMA(('IFC4'));
ENDSEC;
DATA;
%s
ENDSEC;
END-ISO-10303-21;
"""%(stem,'\n'.join(lines)))
def write(stem,parts):
    ms=sorted(parts,key=lambda m:(m['ifc_type'],m['guid']))
    for m in ms:
        r=['Joist','Beam','Column'].index(m['source_type'])
        m.update(removal_rank=r,group='grp_'+str(r))
    edges=[]
    for a,b in itertools.combinations(ms,2):
        d=[min(u,v)-max(p,q) for u,v,p,q in zip(a['aabb_max'],b['aabb_max'],a['aabb_min'],b['aabb_min'])]
        if min(d)<-.02001: continue
        assert d[2]==0 and min(d[:2])>.002
        t,s=sorted([a,b],key=lambda m:m['removal_rank'])
        assert t['aabb_min'][2]==s['aabb_max'][2] and t['removal_rank']<s['removal_rank']
        edges.append(dict(a=a['guid'],b=b['guid'],above=t['guid'],below=s['guid'],direction='z',overlap_area=round(d[0]*d[1],6)))
    assert len(ms)==10 and len(edges)==12
    obj=dict(schema_version=2,source_ifc=stem+'.ifc',members=ms,group_order=sorted(set(m['group'] for m in ms)),connections=edges)
    for key,op in [('aabb_min',min),('aabb_max',max)]: obj[key]=list(map(op,zip(*(m[key] for m in ms))))
    (OUT/(stem+'.json')).write_text(json.dumps(obj,indent=2)+'\n')
    ifc(stem,ms)
    print(stem,len(ms),len(edges))

# Outside beam length, outside joist length, post height and horizontal member depth in mm
designs = {
 'A': (1040,540,800,60),
 'B': (760,540,800,60),
 'C': (760,540,640,60),
 'D': (760,540,640,30),
 'E': (600,420,640,30),
 'F': (600,420,800,30),
}
if __name__=='__main__':
    for name,params in designs.items():
        write('Bay10_'+name,bay(*params))
