"""Generate nominal joint references for the supplied SCARA. Lengths in metres."""
import argparse
import csv
from math import acos, atan2, ceil, cos, hypot, pi, sin, sqrt
from pathlib import Path

# Bottom of the spherical contact geom is 1 mm below its centre.
def joints(x, y, z):
    low, high = 0, 0.383972
    for _ in range(48):
        lift = (low + high) / 2
        height = .076 + .031*sin(lift) - .075*cos(lift) - .001
        if height < z:
            low = lift
        else:
            high = lift
    reach = .225 + .031*cos(lift) + .075*sin(lift)
    bend = acos((x*x + y*y - .224**2 - reach**2) / (2*.224*reach))
    shoulder = atan2(y,x) - atan2(reach*sin(bend), .224+reach*cos(bend))
    q = shoulder + 1.10572225074, bend - 2.00369445596, lift
    if not (-1.30283 <= q[0] <= 1.31516 and -1.53245555 <= q[1] <= .771379):
        raise ValueError(f"Joint limit at {x}, {y}, {z}")
    return q

def write_path(name, points):
    previous = None
    step = 0
    with Path(__file__).with_name(name+".csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow("time_s x_m y_m z_m shoulder_pan_rad elbow_pan_rad pen_lift_rad".split())
        for a,b in zip(points,points[1:]):
            length = sqrt(sum((v-u)**2 for u,v in zip(a,b)))
            count = max(1,ceil(length*pi/2/.025/.02))
            for i in range(0 if previous is None else 1,count+1):
                fraction = (1-cos(pi*i/count))/2
                p = tuple(u+(v-u)*fraction for u,v in zip(a,b))
                q = joints(*p)
                if previous and any(abs(v-u)/.02 > limit for u,v,limit in zip(previous,q,(2,2,1.25))):
                    raise ValueError("Joint speed limit")
                writer.writerow([round(step*.02,4), *[round(v,9) for v in (*p,*q)]])
                previous = q
                step += 1
    print(name, step, "samples")

def draw(name, xy):
    write_path(name, [(*xy[0],.005), *[(x,y,0.0) for x,y in xy], (*xy[-1],.005)])

def rectangle(w,h):
    return [(.26+w*i/2,h*j/2) for i,j in [(-1,-1),(1,-1),(1,1),(-1,1),(-1,-1)]]

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--square-mm", type=float, default=30)
    args = parser.parse_args()
    side = args.square_mm / 1000
    if not 0 < side <= 0.210:
        parser.error("square must fit the sheet (0 < side <= 210 mm)")

    draw("square", rectangle(side, side))
    draw("outline", rectangle(.210, .297))
    draw("triangle", [(.24, -.02), (.28, -.02), (.26, .02), (.24, -.02)])
    line = [(.19, -.06), (.33, -.06)]
    circle = [
        (.26 + .04 * cos(2 * pi * i / 100), .035 + .04 * sin(2 * pi * i / 100))
        for i in range(101)
    ]
    points = []
    for stroke in (line, circle):
        points.extend([(*stroke[0], .005), *[(x, y, 0.0) for x, y in stroke], (*stroke[-1], .005)])
    write_path("primitives", points)

    points = []
    for j in range(7):
        for i in (range(5) if j % 2 == 0 else reversed(range(5))):
            x, y = .155 + .210 * i / 4, -.1485 + .297 * j / 6
            points.extend([(x, y, .005), (x, y, 0.0), (x, y, .005)])
    write_path("grid", points)


if __name__ == "__main__":
    main()

