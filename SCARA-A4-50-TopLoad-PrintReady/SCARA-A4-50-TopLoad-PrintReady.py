"""Generate the printable SCARA fork in Autodesk Fusion. Dimensions in mm."""
import importlib.util
import json
import math
import os
import traceback
from pathlib import Path

import adsk.core as core
import adsk.fusion as fusion


OUTPUT = Path(__file__).resolve().parent
ORIGINAL = OUTPUT.with_name('SCARA-A4-50-TopLoad')
NAME = 'SCARA-A4-50-TopLoad-PrintReady'


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


source = load('scara_topload_source', ORIGINAL / 'build_fusion.py')


def sloped_block(bounds, offset, z_at_plane, slope, above=True, along_y=False):
    """Clip a rectangular block along X or Y with an inclined plane."""
    tangent = source.vec(0, 1, slope) if along_y else source.vec(1, 0, slope)
    tangent.normalize()
    span = source.vec(1, 0, 0) if along_y else source.vec(0, 1, 0)
    up = source.vec(0, -slope, 1) if along_y else source.vec(-slope, 0, 1)
    up.normalize()
    margin = 35.0
    sign = 1 if above else -1
    center = source.pt(
        ((bounds[0] + bounds[3]) / 2 if along_y else offset) + sign * margin * up.x,
        (offset if along_y else (bounds[1] + bounds[4]) / 2) + sign * margin * up.y,
        z_at_plane + sign * margin * up.z,
    )
    plane_box = core.OrientedBoundingBox3D.create(
        center, tangent, span, 14.0, 8.0, 7.0
    )
    return source.boolean(
        source.box(*bounds), source.BREP.createBox(plane_box),
        source.F.IntersectionBooleanType,
    )


class PrintVariant:
    output_dir = OUTPUT
    model_name = NAME

    @staticmethod
    def shoulder(body):
        # Put the underside of the beam itself on the bed. The original dropped
        # horn seat is a separate, keyed spacer clamped by the same four axes.
        split_z = 10.0
        # The existing motor cradle begins 3.8 mm above the beam. A low
        # platform carries that first flange directly from the print bed.
        source.join(body, source.box(163, -22.25, split_z, 203, 22.45, 14.3))
        screw_head_seat_z = 23.3
        screw_axes = ((7, 0), (-7, 0), (0, 7), (0, -7))
        for x, y in screw_axes:
            source.join(body, source.cyl(x, y, 4.8, screw_head_seat_z, 3.02))
            source.cut(body, source.cyl(x, y, 0, 29, 1.65))
        beam = source.boolean(
            source.BREP.copy(body), source.box(-20,-30,split_z,210,30,65),
            source.F.IntersectionBooleanType,
        )
        spacer = source.boolean(
            body, source.box(-20,-30,0,210,30,split_z),
            source.F.IntersectionBooleanType,
        )
        source.join(spacer, source.cyl(0,0,split_z-.15,split_z+1.6,4.90))
        source.cut(spacer, source.cyl(0,0,0,split_z+2,3.15))
        source.cut(beam, source.cyl(0,0,split_z-.2,split_z+1.85,5.15))
        return beam, spacer

    @staticmethod
    def servo_mount(body, top):
        # The 50 × 34 mm mounting flange prints face down. Brace the stop
        # tongue toward it along the outside edge, clear of the adjuster bore.
        brace = sloped_block((-76, 8.7, 91, -44, 11, top-6), -44, 94, -1, above=False)
        return source.join(body, brace)

    @staticmethod
    def marker_holder(body, outer, radius):
        # A continuous foot carries the inclined web from the first layer
        # through the horn plate and stop. The stop widens on its free side.
        web = sloped_block((-50, -8.75, 48, -3, -1, 76), -28, 48, -1.12)
        source.cut(web, source.box(-39, -9, 70, -2, -.9, 76.1))
        stop = sloped_block((-50, -1.2, 63, -39, 9, 76), -28, 48, -1.12)
        mask = sloped_block((-50, -1.2, 63, -39, 9, 76), -1.1, 63, 1.12, along_y=True)
        source.boolean(stop, mask, source.F.IntersectionBooleanType)
        boss = sloped_block((outer-3.1, -5, 48, outer+6, 5, 59), outer-.2, 48, 1.0)
        source.join(body, web, stop, boss)
        source.cut(
            body, source.cyl(0,0,47,71,radius),
            source.tube(2.25,(radius-.8,0,59),(outer+7,0,59)),
            source.tube(2.72,(outer+.2,0,59),(outer+7,0,59)),
        )
        x, z = source.k.PIVOT_X, source.k.PIVOT_Z
        source.cut(body, source.tube(3.2,(x,-10,z),(x,1,z)))
        for dx, dz in ((7,0),(-7,0),(0,7),(0,-7)):
            source.cut(body, source.tube(1.65,(x+dx,-10,z+dz),(x+dx,1,z+dz)),
                       source.tube(2.95,(x+dx,-5.3,z+dz),(x+dx,1,z+dz)))
        return body

    @staticmethod
    def print_parts(base, spacer, parts):
        return [(base,'01_stock_base'), *parts[:1], (spacer,'02b_shoulder_spacer'), *parts[1:]]

    @staticmethod
    def orientation(filename, default):
        if filename.startswith('01_'):
            return 'stock base down'
        return default


def run(context):
    app = core.Application.get()
    try:
        cache = Path('/tmp/so101-scara-stock')
        if cache.is_dir():
            os.environ.setdefault('SCARA_FUSION_STOCK_CACHE', str(cache))
        source.build(app, PrintVariant())
        root = fusion.Design.cast(app.activeProduct).rootComponent
        verification = load('scara_motion', ORIGINAL / 'verify_fusion.py')
        verification.verify_motion(root, output_dir=OUTPUT)
        report = load('scara_print_checks', OUTPUT / 'verify_print_design.py')
        report.check(root, source, OUTPUT)
        (OUTPUT / 'build_failure.txt').unlink(missing_ok=True)
    except Exception:
        (OUTPUT / 'build_failure.txt').write_text(traceback.format_exc())
        raise
