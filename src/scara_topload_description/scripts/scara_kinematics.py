"""Millimetres and radians. Origin at the shoulder axis on the drawing plane."""
import csv
import json
import math
from pathlib import Path

L1, L2 = 224.0, 256.0
A4_X0, A4_X1 = 155.0, 365.0
A4_Y0, A4_Y1 = -148.5, 148.5
MARGIN = 50.0
X0, X1 = A4_X0 - MARGIN, A4_X1 + MARGIN
Y0, Y1 = A4_Y0 - MARGIN, A4_Y1 + MARGIN
HOME = ((A4_X0 + A4_X1) / 2, 0.0)
Q1_LIMIT = (-138.0, 12.0)
Q2_LIMIT = (27.0, 159.0)
PIVOT_X, MOTOR_FACE_Y, PIVOT_Z = -31.0, -10.0, 76.0
LIFT_DEG = 22.0
REFERENCE_DIAMETER = 14.0
MARKER_DIAMETERS = (8, 14, 24)
HOLDER_DIAMETERS = (8,10,12,14,16,18,20,22,24)
HOLDER_FLOOR_MM = 48.0


def marker_offset(diameter):
    return 0.0  # All bores share the same centerline.


def ik(x, y, diameter=REFERENCE_DIAMETER, *, lift=0.0):
    length = L2 + tip_local(lift, diameter)[0]
    elbow = math.acos((x*x + y*y - L1*L1 - length*length) / (2*L1*length))
    shoulder = math.atan2(y, x) - math.atan2(length*math.sin(elbow), L1 + length*math.cos(elbow))
    return shoulder, elbow


def fk(q1, q2, diameter=REFERENCE_DIAMETER):
    length = L2
    return (L1*math.cos(q1) + length*math.cos(q1 + q2),
            L1*math.sin(q1) + length*math.sin(q1 + q2))


def tip_local(angle, diameter=REFERENCE_DIAMETER):
    """The marker tip in the wrist frame. Positive angle lifts the pen."""
    x = marker_offset(diameter) - PIVOT_X
    c, s = math.cos(angle), math.sin(angle)
    return PIVOT_X + c*x + s*PIVOT_Z, 0.0, PIVOT_Z + s*x - c*PIVOT_Z


def check_diameter(diameter):
    ranges = [[math.inf, -math.inf], [math.inf, -math.inf]]
    total = reached = 0
    max_error = 0.0
    misses = []
    for i in range(round(X1-X0) + 1):
        for j in range(round(Y1-Y0) + 1):
            x, y = X0 + i, Y0 + j
            q = ik(x, y, diameter)
            error = math.dist((x, y), fk(*q, diameter))
            max_error = max(max_error, error)
            total += 1
            valid = error < 0.01
            for r, bound, angle in zip(ranges, (Q1_LIMIT, Q2_LIMIT), q):
                a = math.degrees(angle)
                r[0], r[1] = min(r[0], a), max(r[1], a)
                valid &= bound[0] <= a <= bound[1]
            reached += int(valid)
            if not valid:
                misses.append((x, y))
    return {'diameter_mm': diameter, 'points': total, 'reached': reached, 'misses_xy_mm': misses,
            'q1_q2_deg': ranges, 'max_fk_residual_mm': max_error}


def check():
    result = {'a4_bounds_mm': [A4_X0, A4_X1, A4_Y0, A4_Y1],
              'workspace_bounds_mm': [X0, X1, Y0, Y1], 'margin_mm': MARGIN,
              'reference_diameter_mm': REFERENCE_DIAMETER,
              'diameters': [check_diameter(d) for d in MARKER_DIAMETERS],
              'lift_angle_deg': LIFT_DEG,
              'raised_tip_local_mm': {d: tip_local(math.radians(LIFT_DEG), d) for d in MARKER_DIAMETERS}}
    path = Path(__file__).parent
    (path / 'coverage.json').write_text(json.dumps(result, indent=2) + '\n')
    write_contour(path / 'a4_contour.csv', A4_X0, A4_X1, A4_Y0, A4_Y1)
    write_contour(path / 'margin_contour.csv', X0, X1, Y0, Y1)
    print(json.dumps(result, indent=2))

def write_contour(path, x0, x1, y0, y1):
    points = [(x0,y0), (x1,y0), (x1,y1), (x0,y1), (x0,y0)]
    with path.open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('x_mm', 'y_mm', 'q1_deg', 'q2_deg'))
        for (xa, ya), (xb, yb) in zip(points, points[1:]):
            n = math.ceil(math.hypot(xb-xa, yb-ya))
            for i in range(n):
                x, y = xa+(xb-xa)*i/n, ya+(yb-ya)*i/n
                writer.writerow((x, y, *map(math.degrees, ik(x,y))))
        writer.writerow((*points[-1], *map(math.degrees, ik(*points[-1]))))



if __name__ == '__main__':
    check()
