"""Check the clearance of the revised solids in the Fusion assembly."""
import json
import math

import adsk.core as core
import adsk.fusion as fusion


SAMPLE_ANGLES = (0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22)


def check(root, source, output_dir):
    occurrences = list(root.occurrences)

    def occurrence(prefix):
        return next(item for item in occurrences if item.component.name.startswith(prefix))

    def body_in_frame(item, frame):
        transform = item.transform2.copy()
        transform.transformBy(frame)
        return source.moved(item.component.bRepBodies.item(0), transform)

    def overlap(a, b):
        c = source.BREP.copy(a)
        if source.BREP.booleanOperation(c, b, fusion.BooleanTypes.IntersectionBooleanType):
            return max(0.0, c.volume * 1000) if c.faces.count else 0.0
        return 0.0

    bracket = occurrence('04 |')
    inverse = bracket.transform2.copy()
    inverse.invert()
    mount = source.BREP.copy(bracket.component.bRepBodies.item(0))
    motor = occurrence('STS3215 J3')
    motor_transform = motor.transform2.copy()
    motor_transform.transformBy(inverse)
    motor_bodies = [source.moved(b, motor_transform) for b in motor.component.bRepBodies]
    fixed = {'servo mount': [mount], 'servo housing': motor_bodies}
    axis = source.vec(0, 1, 0)
    pivot = source.pt(source.k.PIVOT_X, 0, source.k.PIVOT_Z)

    diameter_results = {}
    for size in source.k.HOLDER_DIAMETERS:
        part = occurrence('05 |') if size == source.k.REFERENCE_DIAMETER else occurrence(f'Top-load holder Ø{size} option')
        moving = part.component.bRepBodies.item(0)
        sample = {}
        for angle in SAMPLE_ANGLES:
            move = core.Matrix3D.create()
            move.setToRotation(-math.radians(angle), axis, pivot)
            holder = source.moved(moving, move)
            sample[angle] = {name: round(sum(overlap(holder, b) for b in bodies), 4)
                             for name, bodies in fixed.items()}
        diameter_results[size] = sample

    shoulder = occurrence('02 |')
    shoulder_inverse = shoulder.transform2.copy()
    shoulder_inverse.invert()
    spacer = body_in_frame(occurrence('02b |'), shoulder_inverse)
    result = {
        'solid_overlap_mm3_at_lift_deg_by_holder_diameter_mm': diameter_results,
        'servo_mount_vs_servo_housing_mm3': round(sum(overlap(mount, b) for b in motor_bodies),4),
        'shoulder_vs_spacer_mm3': round(overlap(shoulder.component.bRepBodies.item(0), spacer),4),
    }
    (output_dir / 'print_geometry.json').write_text(json.dumps(result, indent=2) + '\n')
    return result
