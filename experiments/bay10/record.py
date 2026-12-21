"""Render a portable audited IFC-TAMP Grid E plan. Run in its capture directory."""
import sys, os, math, json, time, subprocess
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
root=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(root/'examples/pybullet/tamp'),str(root)]
import audited_replay as ar
import pybullet as p
W,H,FPS=1280,720,24
data=json.loads(Path('plan.json').read_text())
actions=data['actions']
seed=data['metadata']['seed']
audit=json.loads(Path('audit.json').read_text())
assert audit['valid'] and len(audit['placements'])==11 and audit['placements'][-1]['body']=='J_MC_2'
assert [a['index'] for a in actions]==list(range(len(actions)))
print('AUDIT',seed,audit['samples'],len(actions),flush=True)
gui='DISPLAY' in os.environ and not os.getenv('DIRECT')
ar.connect(use_gui=gui,width=W,height=H,shadows=True)
if gui:
    p.configureDebugVisualizer(p.COV_ENABLE_GUI,0)
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING,0)
r=ar.Replay(data,headless=True)
robot=r.robot
targets=[a['object_name'] for a in actions if a['type']=='place']
assert len(set(targets))==11 and targets[-1]=='J_MC_2'
js=ar.get_movable_joints(robot)
states=[[] for a in actions]
def snap():
    r.update_held()
    states[r.action].append((ar.get_pose(robot),ar.get_joint_positions(robot,js),[ar.get_pose(r.bodies[n]) for n in targets]))
# The unmodified dense audit ran first. Collect the same tick poses for rendering.
r.tick=lambda *a,**kw:snap()
r.run()
assert sum(map(len,states))==audit['samples'],(sum(map(len,states)),audit['samples'])
for conn in r.problem.connections:
    if conn.marker is not None:p.removeBody(conn.marker)
def color(b,rgb):
    p.changeVisualShape(b,-1,rgbaColor=(*rgb,1.),textureUniqueId=-1)
for b in r.problem.surfaces:
    color(b,(.88,.91,.93) if b==r.problem.surfaces[0] else (.60,.71,.78))
def shade(n):
    if n=='J_MC_2': return (.0,.68,.55)
    if n in targets:return (.96,.56,.16)
    return {'J':(.45,.61,.71),'B':(.22,.38,.50),'C':(.34,.50,.62)}[n[0]]
for n,b in r.bodies.items():color(b,shade(n))
if gui:
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING,1)
    time.sleep(.4)
def font(sz,bold=False):
    return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf',sz)
f1,f2,f3,f4=font(23,True),font(17),font(17,True),font(14,True)
ink='#10273B';green='#44E0C1';white='#FAFCFF';smoke='#C5D7E2';orange='#FFC16B'
proj=p.computeProjectionMatrixFOV(44,W/H,.04,65.)
def render(xy,dist,az,el):
    eye=[xy[0]+dist*math.cos(az)*math.cos(el),xy[1]+dist*math.sin(az)*math.cos(el),.49+dist*math.sin(el)]
    view=p.computeViewMatrix(eye,[*xy,.49],[0,0,1])
    img=p.getCameraImage(W,H,view,proj,shadow=1,lightDirection=[3,4,9],lightAmbientCoeff=.62,lightDiffuseCoeff=.48,lightSpecularCoeff=.05,renderer=p.ER_BULLET_HARDWARE_OPENGL if gui else p.ER_TINY_RENDERER,flags=p.ER_NO_SEGMENTATION_MASK)
    if not np.isfinite(np.asarray(img[2])).all(): raise RuntimeError("invalid image")
    return Image.fromarray(np.asarray(img[2],dtype='uint8').reshape(H,W,4)).convert('RGB')
def hud(im,title,detail,count,xy,yaw,focus,final=False):
    d=ImageDraw.Draw(im,'RGBA')
    d.rounded_rectangle((24,22,521,102),12,fill=(12,34,51,238))
    d.text((41,32),title,font=f1,fill=white)
    d.text((41,68),detail,font=f2,fill=smoke)
    d.rounded_rectangle((W-205,22,W-24,102),12,fill=(12,34,51,238))
    d.text((W-189,34),'PLACED',font=f4,fill=smoke)
    d.text((W-189,56),f'{count:02d} / 11',font=f1,fill=green)
    # North-up site locator. One scale for the grid, storage plates and base.
    left=W-160; top=119
    d.rounded_rectangle((left,top,W-24,top+314),12,fill=(12,34,51,218))
    d.text((left+12,top+10),'SITE    N ↑',font=f4,fill=white)
    def loc(a,b):return (left+61+a*11.9,top+171-b*11.9)
    for plate in r.problem.surfaces[1:]:
        a,b=p.getAABB(plate)
        d.rectangle([loc(a[0],b[1]),loc(b[0],a[1])],fill=(121,149,166,155))
    for i in [-1,0,1]:
        for j in [-1,0,1]:
            x,y=loc(1.5+i*1.06,.6+j*.93)
            c=orange if (i,j)==(0,1) and count<10 else green if (i,j)==(0,0) else '#819BAD'
            if (i,j)!=(0,1) or count<10:d.rectangle((x-4,y-3,x+4,y+3),fill=c)
    x,y=loc(*xy)
    d.ellipse((x-5,y-5,x+5,y+5),fill=white,outline=ink)
    d.line((x,y,x+9*math.cos(yaw),y-9*math.sin(yaw)),fill=white,width=2)
    d.rectangle((0,H-51,W,H),fill=(12,34,51,243))
    d.text((27,H-36),'IFC-TAMP    /    GRID E',font=f3,fill=white)
    d.text((262,H-36),'Husky A200   +   UR5e   +   Hand-E',font=f2,fill=smoke)
    d.text((W-26,H-36),f'Seed {seed}   /   Kinematic replay   /   Variable speed',font=f2,fill=smoke,anchor='ra')
    for k in range(11):
        x=24+112*k
        d.rectangle((x,H-55,x+106,H-51),fill=green if k<count else orange if k==count else '#8297A6')
    return im
cmd=['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-c:v','libx264','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart','GridE.mp4']
enc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
frames=0
def put(im,repeats=1):
    global frames
    buf=im.tobytes()
    for _ in range(repeats):enc.stdin.write(buf)
    frames+=repeats
def restore(state):
    base,q,poses=state
    ar.set_pose(robot,base)
    ar.set_joint_positions(robot,js,q)
    for n,pose in zip(targets,poses): ar.set_pose(r.bodies[n],pose)
    return np.array(base[0][:2]),p.getEulerFromQuaternion(base[1])[2]
def scene_intro(last=False):
    s=states[-1][-1] if last else states[0][0]
    xy,yaw=restore(s)
    im=render([1.5,.6],4.8,1.25,1.0)
    label='Center joist placed' if last else 'Selective disassembly'
    detail='14 disconnects   /   11 placements checked' if last else 'Clear the orange bay to reach the teal joist'
    hud(im,label,detail,11 if last else 0,xy,yaw,None)
    im.save('complete.jpg' if last else 'overview.jpg',quality=93)
    put(im,48 if last else 60)
scene_intro()
if os.getenv('PREVIEW'):
    for i,a in enumerate(actions):
        if a['type']=='pick' and a['object_name']=='J_MC_2':
            s=states[i][len(states[i])//2]
            xy,yaw=restore(s)
            obj=np.array(s[2][10][0][:2])
            line=xy-obj
            im=render(obj+.46*line,2.36+max(0,np.linalg.norm(line)-.85)*.8,math.atan2(line[1],line[0])+1.18,.56)
            hud(im,'Pick','Center joist    /    J_MC_2',10,xy,yaw,'J_MC_2')
            im.save('sample.jpg',quality=95)
            assert np.std(np.array(im)[140:600,200:1050,:])>8
    enc.stdin.close()
    enc.wait()
    Path('GridE.mp4').unlink()
    ar.disconnect()
    sys.exit(0)
placed=0
held=''
for i,(act,seq) in enumerate(zip(actions,states)):
    if not seq:continue
    kind=act['type']
    name=act.get('object_name',act.get('extract_object',''))
    if kind=='move_base':
        title='Transport' if held else 'Reposition'
        name=held or next((v.get('object_name') or v.get('extract_object') for v in actions[i+1:] if v['type']!='move_base'),'')
    else:title={'disconnect':'Disconnect','pick':'Pick','place':'Place'}[kind]
    if name:
        color(r.bodies[name],(.0,.76,.58) if name=='J_MC_2' else (1.,.32,.035))
    target='Center joist' if name=='J_MC_2' else 'North bay'
    desc=target+'    /    '+str(name)
    if kind=='disconnect':desc+='   +   '+next((n for n in act['connection_bodies'] if n!=name),'')
    moving=kind=='move_base'
    n=int(np.clip(len(seq)/9,13,54)) if moving else (54 if kind=='disconnect' else 63)
    if name=='J_MC_2':n=int(n*1.55)
    mid=seq[len(seq)//2]
    obj=np.array(mid[2][targets.index(name)][0][:2]) if name in targets else np.array(mid[0][0][:2])
    line=np.array(mid[0][0][:2])-obj
    az=math.atan2(line[1],line[0])+1.18
    if not moving:
        center=obj+line*.46
        dist=2.36+max(0,np.linalg.norm(line)-.85)*.8
    for frame,k in enumerate(np.linspace(0,len(seq)-1,n).round().astype(int)):
        xy,yaw=restore(seq[k])
        if moving:im=render(xy,4.75,1.30,1.05)
        else:im=render(center,dist,az,.56)
        hud(im,title,desc,placed,xy,yaw,name)
        if frame==n//2 and kind=='pick' and name=='J_MC_2':im.save('center.jpg',quality=95)
        if frames%240==0:print('Rendered',frames,kind,name,flush=True)
        put(im)
    if name:color(r.bodies[name],shade(name))
    if kind=='place':placed+=1;held=''
    if kind=='pick':held=name
assert placed==11
scene_intro(True)
enc.stdin.close()
assert enc.wait()==0
print('Complete',frames,flush=True)
ar.disconnect()
