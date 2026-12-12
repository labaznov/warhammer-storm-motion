"""Read the Vicon XYZ performer, CMU Graphics Lab take 09_01, in metres."""
from pathlib import Path
import numpy as np


def axes(x=0.,y=0.,z=0.):
    a,b,c=np.cos(np.radians([x,y,z]))
    u,v,w=np.sin(np.radians([x,y,z]))
    return np.array([[c,-w,0],[w,c,0],[0,0,1]])@np.array([[b,0,v],[0,1,0],[-v,0,b]])@np.array([[1,0,0],[0,a,-u],[0,u,a]])


def positions():
    scale=.0254/.45
    body,tree=Path("build/09.asf").read_text().split(':hierarchy')
    bones={}
    for entry in body.split(':bonedata')[1].split('begin')[1:]:
        data={line.split()[0]:line.split()[1:] for line in entry.splitlines() if line.strip()}
        bones[data["name"][0]]=(
            axes(*map(float,data["axis"][:3])),
            np.array(data['direction'],float)*float(data['length'][0])*scale,
            [s[1] for s in data.get('dof',[])]
        )
    parents={child:line.split()[0] for line in tree.splitlines() for child in line.split()[1:]}
    frames=[]
    for line in Path('build/09_01.amc').read_text().splitlines():
        if line.isdigit():
            frames.append({})
        elif line and line[0].isalpha():
            name,*values=line.split()
            frames[-1][name]=list(map(float,values))
    output=[]
    for frame in frames:
        end={'root':np.array(frame['root'][:3])*scale}
        rotation={'root':axes(*frame['root'][3:])}
        for name,parent in parents.items():
            basis,offset,dof=bones[name]
            rotation[name]=rotation[parent]@basis@axes(**dict(zip(dof,frame.get(name,[]))))@basis.T
            end[name]=end[parent]+rotation[name]@offset
        output.append(end)
    return {name:np.array([row[name] for row in output]) for name in output[0]}


def stride(data):
    hip=(data['lhipjoint']+data['rhipjoint'])*.5
    mid=(data['rclavicle']+data['lclavicle'])*.5
    # Subtract global travel. Retain the lateral shift about the run line.
    travel=np.linspace(hip[40,0],hip[130,0],91)
    movement=hip[40:131].copy()
    movement[:,0]-=travel
    movement[:,2]=0
    tracks=[movement,(mid-hip)[40:131],(data['head']-mid)[40:131]]
    for side in ['r','l']:
        for name in ('hipjoint','femur','tibia','foot','clavicle','humerus','wrist','hand'):
            tracks.append((data[side+name]-hip)[40:131])
    values=np.stack(tracks,axis=1)
    # Match the two measured footfalls. Wrap the cycle without an orientation jump.
    values[44:,:]=values[44:,:]-(values[-1]-values[0])*np.linspace(0,1,47)[:,None,None]
    return values[:-1]


def write():
    data=positions()
    frames=stride(data)
    lines=['// CMU Graphics Lab 09_01.amc. Right strike to right strike, 120 Hz, metres.',
           '// pelvis, chest, head, then hip/knee/ankle/foot/shoulder/elbow/wrist/hand per side.',
           'const V capture[90][19]={']
    for frame in frames:
        lines.append('{'+','.join('{%.6f,%.6f,%.6f}'%tuple(point) for point in frame)+'},')
    Path('src/stride.hpp').write_text('\n'.join(lines+['};','']),encoding='ascii')


if __name__=='__main__':
    write()
