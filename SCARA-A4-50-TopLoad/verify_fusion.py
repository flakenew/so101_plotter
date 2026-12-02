"""Drive the wrist in Fusion and record the measured motion."""
import importlib.util
import json
import math
from pathlib import Path

import adsk.core as core
import adsk.fusion as fusion

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('scara_builder',HERE/'build_fusion.py')
build=importlib.util.module_from_spec(spec)
spec.loader.exec_module(build)
k=build.k


def verify_motion(root, output_dir=HERE):
    joints=root.asBuiltJoints
    shoulder=joints.itemByName('J1 | shoulder Rz').jointMotion
    elbow=joints.itemByName('J2 | elbow Rz').jointMotion
    wrist=joints.itemByName('J3 | swing pen lift').jointMotion
    assert sum(j.jointMotion.jointType!=fusion.JointTypes.RigidJointType for j in joints)==3
    marker=next(o for o in root.occurrences if o.name.startswith('Marker Ø14'))

    def tip():
        return [v*10 for v in marker.transform2.translation.asArray()]

    home=k.ik(*k.HOME)
    planar=[]
    sweep=[]
    for x,y in ((k.X0,k.Y0),(k.X0,k.Y1),(k.X1,k.Y1),(k.X1,k.Y0),(k.X0,0),k.HOME):
        q1,q2=k.ik(x,y)
        for _ in range(2):
            shoulder.rotationValue=q1-home[0]
            elbow.rotationValue=q2-home[1]
        planar.append({'target_mm':[x,y,0],'measured_mm':tip()})
    try:
        for deg in (0,5,10,15,20,k.LIFT_DEG):
            wrist.rotationValue=-math.radians(deg)
            x,y,z=k.tip_local(math.radians(deg))
            phi=sum(home)
            target=[k.HOME[0]+math.cos(phi)*x-math.sin(phi)*y,
                    k.HOME[1]+math.sin(phi)*x+math.cos(phi)*y,z]
            sweep.append({'target_angle_deg':deg,'measured_angle_deg':-math.degrees(wrist.rotationValue),
                          'expected_mm':target,'measured_mm':tip()})
    finally:
        wrist.rotationValue=0
    result={'planar':planar,'wrist':sweep,'movable_joints':3,
            'max_planar_error_mm':max(math.dist(r['target_mm'],r['measured_mm']) for r in planar),
            'max_swing_error_mm':max(math.dist(r['expected_mm'],r['measured_mm']) for r in sweep)}
    (output_dir/'fusion_motion.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result)
    return result


def run(context):
    a=core.Application.get()
    verify_motion(fusion.Design.cast(a.activeProduct).rootComponent)
