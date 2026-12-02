"""Import the unmodified robot graph into MuJoCo and compare TCP kinematics to CAD."""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG/'scripts'))
import scara_kinematics as k


def contour(x0,x1,y0,y1):
    points=[(x0,y0),(x1,y0),(x1,y1),(x0,y1),(x0,y0)]
    for a,b in zip(points,points[1:]):
        n=math.ceil(math.dist(a,b))
        for i in range(n):
            yield tuple(x+(y-x)*i/n for x,y in zip(a,b))
    yield points[-1]


def load():
    root=ET.parse(PKG/'urdf'/'robot.urdf').getroot()
    files={}
    prefix='package://scara_topload_description/meshes/'
    for mesh in root.findall('.//mesh'):
        uri=mesh.attrib['filename']
        assert uri.startswith(prefix),uri
        filename=uri.removeprefix(prefix)
        files[filename]=(PKG/'meshes'/filename).read_bytes()
        mesh.set('filename',filename)
    extension=ET.SubElement(root,'mujoco')
    ET.SubElement(extension,'compiler',discardvisual='false',fusestatic='false')
    model=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'),assets=files)
    return model,len(files)


def verify():
    m,meshes=load()
    data=mj.MjData(m)
    names=('shoulder_pan','elbow_pan','pen_lift')
    assert m.njnt==len(names)
    joints=[m.joint(n) for n in names]
    addresses=[int(j.qposadr.item()) for j in joints]
    ranges=np.array([j.range for j in joints])
    home=k.ik(*k.HOME)

    def pose(values):
        q=np.array(values)
        assert np.all(q>=ranges[:,0]-1e-10) and np.all(q<=ranges[:,1]+1e-10)
        data.qpos[addresses]=q
        mj.mj_forward(m,data)

    def tcp():
        return data.body('marker_tip').xpos.copy()*1000

    pose(np.zeros(3))
    initial=tcp()
    assert np.allclose(initial,[*k.HOME,0],atol=1e-6)
    for name in ('base_link','shoulder_link','forearm_link','pen_holder_link'):
        assert m.body(name).mass.item()>0,name
        assert all(m.body(name).inertia>0),name

    drawing_checks={}
    for label,box in [('a4',(k.A4_X0,k.A4_X1,k.A4_Y0,k.A4_Y1)),
                      ('margin',(k.X0,k.X1,k.Y0,k.Y1))]:
        pts=list(contour(*box))
        err=[]
        for x,y in pts:
            q1,q2=k.ik(x,y)
            pose((q1-home[0],q2-home[1],0))
            err.append(math.dist(tcp(),(x,y,0)))
        drawing_checks[label]={'points':len(pts),'max_error_mm':max(err)}
        assert max(err)<1e-6

    arc=[]
    for deg in np.linspace(0,k.LIFT_DEG,45):
        theta=math.radians(deg)
        pose((0,0,theta))
        lx,ly,lz=k.tip_local(theta)
        phi=sum(home)
        target=(k.HOME[0]+lx*math.cos(phi)-ly*math.sin(phi),
                k.HOME[1]+lx*math.sin(phi)+ly*math.cos(phi),lz)
        arc.append(math.dist(tcp(),target))
    assert max(arc)<1e-6
    raised=tcp()

    result={'simulator':'MuJoCo '+mj.__version__,'meshes_loaded':meshes,'movable_joints':list(names),
            'home_tcp_mm':initial.tolist(),'contours':drawing_checks,
            'wrist_samples':len(arc),'max_wrist_error_mm':max(arc),
            'raised_tcp_mm':raised.tolist()}
    (PKG/'verification.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__':
    verify()
