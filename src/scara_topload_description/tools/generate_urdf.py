"""Export the nominal SCARA TopLoad STEP assembly to a metre-based ROS 2 URDF."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import numpy as np
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GProp import GProp_GProps
from OCP.OCP.collections import Sequence_TDF_Label
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from scipy.spatial import ConvexHull

PKG=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PKG/'scripts'))
import scara_kinematics as k

NAME='scara_topload'
URI='package://scara_topload_description/meshes'
STL=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('tag','<u2')])
FILAMENT_DENSITY=550.0   # kg/m³ effective density including infill
SERVO_MASS=0.058        # kg, nominal simulation estimate
METRE=1e-3

# Prefix in STEP, mesh name, finish, approximate mass (kg, or None for prints),
# and whether this component gets a convex collision proxy.
COMPONENTS={
    'base_link':(
        ('01 |','stock_base','dark',None,True),
        ('STS3215 J1','j1_servo','metal',SERVO_MASS,True),
        ('SO-101 J1 / passive','j1_idler','metal',.0015,False),
    ),
    'shoulder_link':(
        ('02 |','shoulder_print','blue',None,True),
        ('SO-101 J1 / drive','j1_horn','metal',.002,False),
        ('STS3215 J2','j2_servo','metal',SERVO_MASS,True),
        ('SO-101 J2 / passive','j2_idler','metal',.0015,False),
        ('02b |','shoulder_spacer','blue',None,True),
    ),
    'forearm_link':(
        ('03 |','forearm_print','blue',None,True),
        ('SO-101 J2 / drive','j2_horn','metal',.002,False),
        ('04 |','wrist_mount','dark',None,True),
        ('STS3215 J3','j3_servo','metal',SERVO_MASS,True),
    ),
    'pen_holder_link':(
        ('05 |','top_load_holder','orange',None,True),
        ('SO-101 J3 / drive','j3_horn','metal',.002,False),
        ('Marker Ø14','marker','ink',.015,False),
    ),
}
PALETTE={'dark':'.18 .21 .26 1', 'blue':'.19 .39 .68 1', 'metal':'.48 .52 .57 1',
         'orange':'.94 .48 .17 1', 'ink':'.14 .16 .18 1', 'light':'.76 .8 .83 1'}


@dataclass
class Frame:
    xyz: np.ndarray  # global position in CAD millimetres
    yaw: float

    @property
    def R(self):
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        return np.array([[c,-s,0],[s,c,0],[0,0,1]])

    def point(self, world):
        return self.R.T@(np.array(world)-self.xyz)*METRE


def read_step(path):
    doc=TDocStd_Document(TCollection_ExtendedString('XmlXCAF'))
    reader=STEPCAFControl_Reader()
    reader.ReadFile(str(path))
    if not reader.Transfer(doc):
        raise RuntimeError(f'Cannot import {path}')
    tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots,children=Sequence_TDF_Label(),Sequence_TDF_Label()
    tool.GetFreeShapes(roots)
    tool.GetComponents_s(roots.Value(1),children)
    result={}
    for label in children:
        referred=TDF_Label()
        tool.GetReferredShape_s(label,referred)
        attr=TDataStd_Name()
        if not referred.FindAttribute(TDataStd_Name.GetID_s(),attr):
            raise RuntimeError('STEP component has no name')
        result[attr.Get().ToExtString()]=tool.GetShape_s(label)
    return result


def component(shapes,prefix):
    hits=[shape for name,shape in shapes.items() if name.startswith(prefix)]
    if len(hits)!=1:
        raise ValueError(f'STEP needs exactly one {prefix}: {len(hits)} found')
    return hits[0]


def coords(shape):
    return np.array(shape.Location().Transformation().TranslationPart().Coord())


def write_stl(path,triangles):
    records=np.zeros(len(triangles),STL)
    normals=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    lengths=np.linalg.norm(normals,axis=1)
    valid=lengths>1e-14
    records=records[valid]
    records['vertices']=triangles[valid]
    records['normal']=normals[valid]/lengths[valid,None]
    path.write_bytes(b'SCARA TopLoad SI metres'.ljust(80,b'\0')+
                     struct.pack('<I',len(records))+records.tobytes())


def mesh_triangles(shape,frame):
    with TemporaryDirectory() as temp:
        data=Path(temp)/'part.stl'
        BRepMesh_IncrementalMesh(shape,.09,False,.17,True)
        writer=StlAPI_Writer()
        writer.ASCIIMode=False
        if not writer.Write(shape,str(data)):
            raise RuntimeError('STEP tessellation failed')
        points=np.fromfile(data,STL,offset=84)['vertices'].astype(float)
    return (points-frame.xyz)@frame.R*METRE


def write_collision(path,visual):
    vertices=np.unique(visual.reshape(-1,3).round(7),axis=0)
    hull=ConvexHull(vertices)
    faces=hull.simplices.copy()
    tri=vertices[faces]
    normals=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
    inward=np.einsum('ij,ij->i',normals,hull.equations[:,:3])<0
    faces[inward]=faces[inward][:,[0,2,1]]
    write_stl(path,vertices[faces])


def mass_properties(shape,frame,mass):
    props=GProp_GProps()
    BRepGProp.VolumeProperties_s(shape,props)
    volume=props.Mass()
    if volume<=0:
        raise ValueError('CAD component has nonpositive volume')
    mass=volume*1e-9*FILAMENT_DENSITY if mass is None else mass
    center=frame.point(props.CentreOfMass().Coord())
    matrix=props.MatrixOfInertia()
    inertia=np.array([[matrix.Value(i,j) for j in range(1,4)] for i in range(1,4)])
    inertia=(frame.R.T@inertia@frame.R)*(mass/volume)*METRE**2
    return mass,center,inertia


def format_num(value):
    return f'{float(value):.12g}' if abs(value)>1e-12 else '0'


def vector(values):
    return ' '.join(map(format_num,values))


def inertial(link,properties):
    mass=sum(v[0] for v in properties)
    com=sum(v[0]*v[1] for v in properties)/mass
    K=np.zeros((3,3))
    for m,c,I in properties:
        offset=c-com
        K+=I+m*(np.dot(offset,offset)*np.eye(3)-np.outer(offset,offset))
    pos=np.linalg.eigvalsh(K)
    if pos[0]<=0 or pos[2]>pos[0]+pos[1]+1e-11:
        raise ValueError(f'Invalid inertia on {link.attrib["name"]}')
    node=ET.SubElement(link,'inertial')
    ET.SubElement(node,'origin',xyz=vector(com),rpy='0 0 0')
    ET.SubElement(node,'mass',value=format_num(mass))
    ET.SubElement(node,'inertia',**{'i'+a+b:format_num(K[i,j])
        for i,a in enumerate('xyz') for j,b in enumerate('xyz') if i<=j})
    return mass


def add_mesh(link,kind,name,mesh):
    item=ET.SubElement(link,kind,name=name)
    geo=ET.SubElement(item,'geometry')
    ET.SubElement(geo,'mesh',filename=f'{URI}/{mesh}.stl')
    return item


def add_primitive(link,name,xyz,shape,**params):
    item=ET.SubElement(link,'collision',name=name)
    ET.SubElement(item,'origin',xyz=vector(xyz),rpy='0 0 0')
    ET.SubElement(ET.SubElement(item,'geometry'),shape,**params)


def add_joint(tree,frames,name,parent,child,kind='fixed',axis=None,limits=None,effort=None,velocity=None,damping=None):
    j=ET.SubElement(tree,'joint',name=name,type=kind)
    ET.SubElement(j,'parent',link=parent)
    ET.SubElement(j,'child',link=child)
    p,c=frames[parent],frames[child]
    ET.SubElement(j,'origin',xyz=vector(p.point(c.xyz)),rpy=vector((0,0,c.yaw-p.yaw)))
    if axis is not None:
        ET.SubElement(j,'axis',xyz=vector(axis))
        ET.SubElement(j,'limit',lower=format_num(limits[0]),upper=format_num(limits[1]),
                      effort=format_num(effort),velocity=format_num(velocity))
        ET.SubElement(j,'dynamics',damping=format_num(damping),friction='0')


def gz_plugins(robot,actuators):
    gazebo=ET.SubElement(robot,'gazebo')
    bridge=[]
    for joint,speed in actuators.items():
        topic=f'/model/{NAME}/joint/{joint}/0/cmd_pos'
        plugin=ET.SubElement(gazebo,'plugin',filename='gz-sim-joint-position-controller-system',
                             name='gz::sim::systems::JointPositionController')
        for tag,value in {'joint_name':joint,'initial_position':'0','use_velocity_commands':'true',
                          'cmd_max':format_num(speed),'topic':topic}.items():
            ET.SubElement(plugin,tag).text=value
        bridge.append({'ros_topic_name':f'/{NAME}/{joint}/cmd_pos','gz_topic_name':topic,
                       'ros_type_name':'std_msgs/msg/Float64','gz_type_name':'gz.msgs.Double',
                       'direction':'ROS_TO_GZ'})
    state_topic=f'/model/{NAME}/joint_state'
    state=ET.SubElement(gazebo,'plugin',filename='gz-sim-joint-state-publisher-system',
                        name='gz::sim::systems::JointStatePublisher')
    ET.SubElement(state,'topic').text=state_topic
    for name in actuators:
        ET.SubElement(state,'joint_name').text=name
    bridge.extend([
        {'ros_topic_name':'/scara_topload/joint_states','gz_topic_name':state_topic,
         'ros_type_name':'sensor_msgs/msg/JointState','gz_type_name':'gz.msgs.Model','direction':'GZ_TO_ROS'},
        {'ros_topic_name':'/clock','gz_topic_name':'/clock','ros_type_name':'rosgraph_msgs/msg/Clock',
         'gz_type_name':'gz.msgs.Clock','direction':'GZ_TO_ROS'}])
    # JSON is a subset of YAML, supported by the bridge's YAML parser.
    (PKG/'config'/'bridge.yaml').write_text(json.dumps(bridge,indent=2)+'\n')


def build(source):
    shapes=read_step(source)
    home=k.ik(*k.HOME)
    theta=sum(home)
    base=np.zeros(3)
    shoulder=coords(component(shapes,'02 |'))
    elbow=coords(component(shapes,'03 |'))
    wrist=coords(component(shapes,'STS3215 J3'))
    tip=coords(component(shapes,'Marker Ø14'))
    frames={
        'world':Frame(base,0),'base_link':Frame(base,0),
        'shoulder_link':Frame(shoulder,home[0]),'forearm_link':Frame(elbow,theta),
        'pen_holder_link':Frame(wrist,theta),'marker_tip':Frame(tip,theta),
    }
    assert np.allclose(frames['shoulder_link'].point(elbow),[k.L1*METRE,0,.052],atol=1e-7)
    assert np.allclose(tip,[*k.HOME,0],atol=1e-6)
    assert np.allclose(frames['pen_holder_link'].point(tip),
                       [-k.PIVOT_X*METRE,-k.MOTOR_FACE_Y*METRE,-k.PIVOT_Z*METRE],atol=1e-7)
    robot=ET.Element('robot',name=NAME)
    robot.append(ET.Comment('CAD home is q=0. Lengths in metres and angles in radians.'))
    for name,rgba in PALETTE.items():
        ET.SubElement(ET.SubElement(robot,'material',name=name),'color',rgba=rgba)
    masses={}
    for name,frame in frames.items():
        link=ET.SubElement(robot,'link',name=name)
        properties=[]
        for prefix,stem,color,mass,collision in COMPONENTS.get(name,()):
            component_shape=component(shapes,prefix)
            visual=mesh_triangles(component_shape,frame)
            write_stl(PKG/'meshes'/f'{stem}.stl',visual)
            ET.SubElement(add_mesh(link,'visual',stem,stem),'material',name=color)
            if collision:
                write_collision(PKG/'meshes'/f'{stem}_collision.stl',visual)
                add_mesh(link,'collision',f'{stem}_collision',f'{stem}_collision')
            properties.append(mass_properties(component_shape,frame,mass))
        if properties:
            masses[name]=inertial(link,properties)
        if name=='pen_holder_link':
            add_primitive(link,'marker_barrel',frame.point(tip+[0,0,58.5]),'cylinder',
                          radius='.007',length='.099')
            add_primitive(link,'marker_contact',frame.point(tip+[0,0,1]),'sphere',radius='.001')
    add_joint(robot,frames,'world_mount','world','base_link')
    span=lambda bounds,shift: [math.radians(b)-shift for b in bounds]
    controls={
        'shoulder_pan':('base_link','shoulder_link','revolute',(0,0,1),
                       span(k.Q1_LIMIT,home[0]),1.0,2.0,.08),
        'elbow_pan':('shoulder_link','forearm_link','revolute',(0,0,1),
                    span(k.Q2_LIMIT,home[1]),1.0,2.0,.06),
        'pen_lift':('forearm_link','pen_holder_link','revolute',(0,-1,0),
                    (0,math.radians(k.LIFT_DEG)),.7,1.25,.05),
    }
    for name,args in controls.items():
        add_joint(robot,frames,name,*args)
    add_joint(robot,frames,'pen_tcp','pen_holder_link','marker_tip')
    ET.SubElement(ET.SubElement(robot,'gazebo',reference='world_mount'),
                  'preserveFixedJoint').text='true'
    gz_plugins(robot,{name:args[-2] for name,args in controls.items()})
    ET.indent(robot,space='  ')
    ET.ElementTree(robot).write(PKG/'urdf'/'robot.urdf',encoding='utf-8',xml_declaration=True)
    config={'source':source.name,'cad_home_offsets_rad':home,
            'tcp_home_m':(tip*METRE).tolist(),'j1_height_m':shoulder[2]*METRE,
            'j2_height_m':elbow[2]*METRE,'masses_kg':masses,
            'limits_and_velocity':{n:[*args[4],args[-2]] for n,args in controls.items()},
            'drawing_bounds_mm':[k.A4_X0,k.A4_X1,k.A4_Y0,k.A4_Y1]}
    (PKG/'config'/'model.json').write_text(json.dumps(config,indent=2)+'\n')
    print(f'Exported {len(controls)} movable joints and {len(list((PKG/"meshes").glob("*.stl")))} meshes.')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('step',type=Path,help='neutral STEP export from Fusion')
    build(parser.parse_args().step)
