"""Build the SCARA drawing mechanism in Autodesk Fusion. Dimensions in mm."""
import gzip
import importlib.util
import math
import os
import shutil
import struct
from pathlib import Path
from tempfile import TemporaryDirectory

import adsk.core as core
import adsk.fusion as fusion

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('scara_kinematics', HERE / 'kinematics.py')
k = importlib.util.module_from_spec(spec)
spec.loader.exec_module(k)
BREP = fusion.TemporaryBRepManager.get()
F = fusion.BooleanTypes
Z = fusion.JointDirections.ZAxisJointDirection
X = fusion.JointDirections.XAxisJointDirection


def pt(x, y, z):
    return core.Point3D.create(x/10, y/10, z/10)


def vec(x, y, z):
    return core.Vector3D.create(x, y, z)


def box(xa, ya, za, xb, yb, zb):
    ob = core.OrientedBoundingBox3D.create(
        pt((xa+xb)/2, (ya+yb)/2, (za+zb)/2), vec(1,0,0), vec(0,1,0),
        (xb-xa)/10, (yb-ya)/10, (zb-za)/10)
    return BREP.createBox(ob)


def tube(r, a, b, r_end=None):
    return BREP.createCylinderOrCone(pt(*a), r/10, pt(*b), (r if r_end is None else r_end)/10)


def cyl(x, y, z0, z1, r):
    return tube(r, (x,y,z0), (x,y,z1))


def boolean(a, b, mode):
    if not BREP.booleanOperation(a, b, mode):
        raise RuntimeError('Boolean failed: ' + str(mode))
    return a


def join(first, *tools):
    for tool in tools:
        boolean(first, tool, F.UnionBooleanType)
    return first


def cut(first, *tools):
    for tool in tools:
        boolean(first, tool, F.DifferenceBooleanType)
    return first


def frame(x=0,y=0,z=0,a=0):
    m = core.Matrix3D.create()
    m.setToRotation(a, vec(0,0,1), pt(0,0,0))
    m.translation = vec(x/10,y/10,z/10)
    return m


def plane_y(x,y,z):
    m = core.Matrix3D.create()
    m.setWithCoordinateSystem(pt(x,y,z), vec(1,0,0), vec(0,0,-1), vec(0,1,0))
    return m


def moved(b,m):
    out = BREP.copy(b)
    if not BREP.transform(out,m):
        raise RuntimeError('Cannot transform BRep')
    return out


def stock_parts(app):
    cache = os.environ.get('SCARA_FUSION_STOCK_CACHE')
    if cache:
        cached = [Path(cache) / f'piece-{i}.smt' for i in range(9)]
        if all(f.is_file() for f in cached):
            cache_doc = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
            try:
                temp = fusion.Design.cast(app.activeProduct)
                temp.designType = fusion.DesignTypes.DirectDesignType
                pieces = []
                for path in cached:
                    component = temp.rootComponent.occurrences.addNewComponent(frame()).component
                    options = app.importManager.createSMTImportOptions(str(path))
                    if not app.importManager.importToTarget(options, component):
                        raise RuntimeError('Cannot load cached solid '+str(path))
                    bodies = list(component.bRepBodies)
                    if not bodies:
                        for occurrence in component.allOccurrences:
                            bodies.extend(occurrence.bRepBodies)
                    if len(bodies)!=1:
                        raise RuntimeError('Unexpected SMT contents '+str(path)+': '+str(len(bodies)))
                    pieces.append(BREP.copy(bodies[0]))
                return pieces[:8], pieces[8]
            finally:
                cache_doc.close(False)
    archive = HERE / 'assets' / 'so101-source.step.gz'
    with TemporaryDirectory(prefix='so101-cad-') as directory:
        source = Path(directory) / 'so101.step'
        with gzip.open(archive, 'rb') as packed, source.open('wb') as unpacked:
            shutil.copyfileobj(packed, unpacked)
        options = app.importManager.createSTEPImportOptions(str(source))
        doc = app.importManager.importToNewDocument(options)
    try:
        r = fusion.Design.cast(app.activeProduct).rootComponent
        motor = next(o for o in r.allOccurrences if o.name.startswith('ST3215 Servo v2:'))
        base = next(o for o in r.allOccurrences if o.name.startswith('Base_SO101'))
        # Axis fitted to the cylindrical rim of the actual active horn. The rim
        # centre lies 1.25 mm below the mating plane of the horn and printed part.
        canonical = core.Matrix3D.create()
        canonical.setWithCoordinateSystem(
            core.Point3D.create(-0.0779910321387,-0.1909428659452,6.1373019692844),
            vec(0.999924196, -0.008669673, -0.008725874),
            vec(0.008669343, 0.99996242, -0.000075646),
            vec(0.008726203244,0,0.999961925964))
        # Enforce an exactly orthonormal rotation.
        p, x, _, z = canonical.getAsCoordinateSystem()
        z.normalize()
        y = z.crossProduct(x)
        y.normalize()
        x = y.crossProduct(z)
        canonical.setWithCoordinateSystem(p,x,y,z)
        canonical.invert()
        pieces = [moved(b,canonical) for b in motor.bRepBodies]
        base_body = moved(base.bRepBodies.item(0),canonical)
        if cache:
            Path(cache).mkdir(parents=True, exist_ok=True)
            for path, body in zip(cached, [*pieces,base_body]):
                if not BREP.exportToFile([body],str(path)):
                    print('Cannot cache',path)
        return pieces, base_body
    finally:
        doc.close(False)


def horn_plate(extension, height=23):
    hub = cyl(0,0,1.25,height,13)
    join(hub, box(0,-12,10,extension,12,height))
    cut(hub, cyl(0,0,0, height+1,3.15))
    for x,y in ((7,0),(-7,0),(0,7),(0,-7)):
        cut(hub, cyl(x,y,0,height+1,1.65),
            cyl(x,y,5.25,height+1,2.95))
    return hub


def lightening(body, starts, z0, z1):
    for start,end in starts:
        radius = 7.5
        pocket = join(box(start,-radius,z0,end,radius,z1),
                      cyl(start,0,z0,z1,radius),cyl(end,0,z0,z1,radius))
        cut(body,pocket)


def add(root,name,bodies,transform=None):
    o = root.occurrences.addNewComponent(transform or frame())
    o.component.name = name
    feature = o.component.features.baseFeatures.add()
    feature.name = 'Geometry | '+name.split(' | ')[-1]
    feature.startEdit()
    for i,b in enumerate(bodies):
        added = o.component.bRepBodies.add(b,feature)
        if not added or not added.isSolid:
            raise RuntimeError('Invalid solid in '+name)
        added.name = name if len(bodies)==1 else name+' / '+str(i+1)
    feature.finishEdit()
    return o


def joint(root, moving, fixed, name, anchor=None, kind=None, lo=0, hi=0, plane=None):
    geometry = None
    if kind:
        if plane is None:
            planes = root.constructionPlanes
            plane_input = planes.createInput()
            plane_input.setByOffset(root.xYConstructionPlane, core.ValueInput.createByReal(anchor[2]/10))
            plane = planes.add(plane_input)
            plane.isLightBulbOn = False
        sketch = root.sketches.add(plane)
        sketch.name = 'Axis – '+name
        sp = sketch.sketchPoints.add(sketch.modelToSketchSpace(pt(*anchor)))
        geometry = fusion.JointGeometry.createByPoint(sp)
        sketch.isLightBulbOn = False
    js = root.asBuiltJoints
    inp = js.createInput(moving,fixed,geometry)
    if kind == 'R':
        ok = inp.setAsRevoluteJointMotion(Z)
    elif kind == 'P':
        ok = inp.setAsSliderJointMotion(Z)
    else:
        ok = inp.setAsRigidJointMotion()
    if not ok:
        raise RuntimeError('Cannot set joint motion '+name)
    j = js.add(inp)
    j.name = name
    j.isLightBulbOn = False
    def limit(limits, minimum, maximum):
        limits.minimumValue = minimum
        limits.maximumValue = maximum
        limits.isMinimumValueEnabled = True
        limits.isMaximumValueEnabled = True

    if kind == 'R':
        limit(j.jointMotion.rotationLimits,lo,hi)
    return j


def surface_material(app, occurrence, color_names):
    for library in app.materialLibraries:
        for name in color_names:
            try:
                appearance = library.appearances.itemByName(name)
                for b in occurrence.component.bRepBodies:
                    b.appearance = appearance
                return
            except RuntimeError:
                continue


def interference(pairs, output_dir=HERE):
    import json
    output = {}
    for name,a,b in pairs:
        solids = []
        for ba in a.bRepBodies:
            for bb in b.bRepBodies:
                ta,tb = BREP.copy(ba), BREP.copy(bb)
                if BREP.booleanOperation(ta,tb,F.IntersectionBooleanType) and ta.faces.count:
                    solids.append(round(ta.volume * 1000, 4))
        output[name] = sum(solids)
    (output_dir/'cad_interference.json').write_text(json.dumps(output, indent=2)+'\n')
    print(output)


def place_stl_on_bed(path, orientation):
    """Reorient a Fusion binary STL and translate its lowest point to Z=0."""
    data = path.read_bytes()
    triangle = struct.Struct('<12fH')
    records = [list(t) for t in triangle.iter_unpack(data[84:])]
    if len(records) != struct.unpack_from('<I',data,80)[0]:
        raise RuntimeError(f'Malformed STL {path}')
    if orientation == 'top down':
        transform = lambda x,y,z: (x,-y,-z)
    elif orientation == 'frame side':
        transform = lambda x,y,z: (x,z,-y)
    elif orientation == 'stock base down':
        # The imported SO-101 base has a 0.5° tilt in the horn-aligned frame.
        c, s = math.cos(math.radians(.5)), math.sin(math.radians(.5))
        transform = lambda x,y,z: (c*x+s*z,y,c*z-s*x)
    else:
        transform = lambda x,y,z: (x,y,z)
    for record in records:
        for i in (0,3,6,9):
            record[i:i+3] = transform(*record[i:i+3])
    z_min = min(r[i] for r in records for i in (5,8,11))
    for record in records:
        for i in (5,8,11):
            record[i] -= z_min
    path.write_bytes(data[:84]+b''.join(triangle.pack(*r) for r in records))


def build(app, print_variant=None):
    output_dir = print_variant.output_dir if print_variant else HERE
    model_name = print_variant.model_name if print_variant else 'SCARA-A4-50-TopLoad'
    motor, base = stock_parts(app)
    stock_base = BREP.copy(base)
    fitting_tools = []
    for body in motor[:3]:
        overlap = BREP.copy(base)
        if BREP.booleanOperation(overlap,body,F.IntersectionBooleanType) and overlap.volume>0.000001:
            fitting_tools.append(body)
            print('Stock housing relief in mm3:',round(overlap.volume*1000,2))
    cut(base,*fitting_tools)
    # Preserve the stock mounting surfaces and their M2 screw access.
    cradle = boolean(BREP.copy(base), box(-65,-25,-38.2,-21,25,8), F.IntersectionBooleanType)
    # Recess below this crop joins the original mount to the new beam.
    print('Cradle faces:', cradle.faces.count, 'volume cm3:', cradle.volume)
    doc = app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
    design = fusion.Design.cast(app.activeProduct)
    design.designType = fusion.DesignTypes.ParametricDesignType
    root = design.rootComponent
    q1,q2 = k.ik(*k.HOME)
    ex, ey = k.L1*math.cos(q1), k.L1*math.sin(q1)
    hx,hy = k.HOME
    az = q1+q2
    s1 = -base.boundingBox.minPoint.z*10
    s2 = s1+52
    shoulder = frame(0,0,s1,q1)
    elbow = frame(ex,ey,s2,az)
    head_t = frame(hx,hy,0,az)
    base_o = add(root,'01 | Original printed SO-101 base', [moved(stock_base,frame(z=s1))])
    base_o.isGrounded = True

    # Shoulder link, integrated elbow mount. Ribbed thru-pockets leave two full rails.
    arm1 = horn_plate(k.L1-54, height=28)
    join(arm1, box(k.L1-60,-12,10,k.L1-49,12,17),
         moved(cradle,frame(k.L1,0,52)))
    lightening(arm1, [(26,62),(82,117),(137,154)], 9,29)
    shoulder_spacer = None
    if print_variant:
        arm1, spacer = print_variant.shoulder(arm1)
        shoulder_spacer = add(root,'02b | Shoulder horn spacer',[spacer],shoulder)
    arm1_o = add(root,f'02 | Shoulder link {k.L1:g} mm', [arm1], shoulder)
    case1 = add(root,'STS3215 J1 / housing', motor[:3], frame(z=s1))
    horn1 = add(root,'SO-101 J1 / drive horn', motor[6:7], shoulder)
    idle1 = add(root,'SO-101 J1 / passive horn', motor[7:], frame(z=s1))
    case2 = add(root,'STS3215 J2 / housing', motor[:3], frame(ex,ey,s2,q1))
    horn2 = add(root,'SO-101 J2 / drive horn', motor[6:7], elbow)
    idle2 = add(root,'SO-101 J2 / passive horn', motor[7:], frame(ex,ey,s2,q1))

    arm2 = horn_plate(k.L2-53, height=28)
    for x in (k.L2-94,k.L2-64):
        join(arm2,box(x-6,-17,10,x+6,17,28))
        for y in (-10,10):
            cut(arm2,cyl(x,y,9,29,1.7))
    lightening(arm2, [(26,62),(82,120)], 9,29)
    arm2_o = add(root,f'03 | Elbow link {k.L2:g} mm', [arm2], elbow)

    # Fixed saddle for the stock servo and a screw-adjustable down stop.
    top = s2+10
    x,z = k.PIVOT_X,k.PIVOT_Z
    motor_z = plane_y(x,k.MOTOR_FACE_Y,z)
    head = moved(cradle,motor_z)
    join(head,box(-89,-12,87,-70,13,top-5),
         box(-104,-17,top-8,-54,17,top),
         box(-78,2.5,86,-44,11,94))
    for bx in (-94,-64):
        for by in (-10,10):
            cut(head,cyl(bx,by,top-7,top+1,2.1))
    cut(head,cyl(-47.5,6,85,95,1.65),
             cyl(-47.5,6,89,95,2.1))
    if print_variant:
        head = print_variant.servo_mount(head, top)
    head_o = add(root,'04 | Servo mount and down stop', [head],head_t)
    mt = motor_z.copy()
    mt.transformBy(head_t)
    case3 = add(root,'STS3215 J3 / housing', motor[:3], mt)
    horn3 = add(root,'SO-101 J3 / drive horn', motor[6:7], mt)

    # Keep the horn and stop interface. Bore size changes around a common TCP.
    options=[]
    for size in k.HOLDER_DIAMETERS:
        radius=(size+.4)/2
        outer=radius+3.8
        lo,hi=k.HOLDER_FLOOR_MM,70
        holder=join(tube(12.8,(x,-8.75,z),(x,-2.75,z)),
                    box(-35,-8.75,57,-radius-.7,-1,77),
                    cyl(0,0,lo,hi,outer),
                    box(-50,-7.8,75,-39,9,80),
                    tube(5,(outer-2,0,59),(outer+6,0,59)))
        cut(holder,cyl(0,0,lo-1,hi+1,radius),
            tube(radius,(0,0,hi-1.5),(0,0,hi+.01),radius+.9),
            tube(2.25,(radius-.8,0,59),(outer+7,0,59)),
            tube(2.72,(outer+.2,0,59),(outer+7,0,59)),
            tube(3.2,(x,-10,z),(x,-1,z)))
        for dx,dz in ((7,0),(-7,0),(0,7),(0,-7)):
            cut(holder,tube(1.65,(x+dx,-10,z+dz),(x+dx,-1,z+dz)),
                tube(2.95,(x+dx,-5.3,z+dz),(x+dx,-1,z+dz)))
        if print_variant:
            holder = print_variant.marker_holder(holder, outer, radius)
        if size==k.REFERENCE_DIAMETER:
            holder_o=add(root,'05 | Top-load holder Ø14',[holder],head_t)
            option=holder_o
        else:
            option=add(root,f'Top-load holder Ø{size} option',[holder],
                       frame(-110,-220+size*9))
            option.isGrounded=True
            option.isLightBulbOn=False
        options.append((size,option))

    marker = join(cyl(0,0,9,108,7),tube(2,(0,0,0),(0,0,10),7))
    marker_o = add(root,'Marker Ø14 / reference', [marker],head_t)
    paper = add(root,'A4 210 × 297 mm | Z=0',
                [box(k.A4_X0,k.A4_Y0,-.25,k.A4_X1,k.A4_Y1,0)])
    paper.isGrounded = True
    reserve = cut(box(k.X0,k.Y0,-.35,k.X1,k.Y1,-.05),
                  box(k.A4_X0,k.A4_Y0,-1,k.A4_X1,k.A4_Y1,1))
    reserve_o = add(root,'50 mm margin | 310 × 397 mm total', [reserve])
    reserve_o.isGrounded = True

    disturbance = [
        ('J1 base versus link',base_o,arm1_o),
        ('J2 support versus motor',arm1_o,case2),
        ('J2 support versus arm2',arm1_o,arm2_o),
        ('J3 mount versus motor',head_o,case3),
        ('J3 holder versus fixed mount',holder_o,head_o),
        ('J3 holder versus motor',holder_o,case3),
        ('Holder versus marker',holder_o,marker_o),
    ]
    interference(disturbance, output_dir)
    if shoulder_spacer:
        joint(root,shoulder_spacer,arm1_o,'Printed shoulder spacer')
    for moving,fixed,name in ((case1,base_o,'J1 housing'),(idle1,base_o,'J1 back horn'),
        (horn1,arm1_o,'J1 horn'),(case2,arm1_o,'J2 housing'),(idle2,arm1_o,'J2 back horn'),
        (horn2,arm2_o,'J2 horn'),(case3,head_o,'J3 housing'),
        (horn3,holder_o,'J3 horn'),(head_o,arm2_o,'J3 adapter'),
        (marker_o,holder_o,'Marker reference')):
        joint(root,moving,fixed,name)
    joint(root,arm1_o,base_o,'J1 | shoulder Rz', (0,0,s1),'R',
          math.radians(k.Q1_LIMIT[0])-q1,math.radians(k.Q1_LIMIT[1])-q1)
    joint(root,arm2_o,arm1_o,'J2 | elbow Rz', (ex,ey,s2),'R',
          math.radians(k.Q2_LIMIT[0])-q2,math.radians(k.Q2_LIMIT[1])-q2)
    def world_at(x,y,z):
        p = pt(x,y,z)
        p.transformBy(head_t)
        return tuple(v*10 for v in p.asArray())

    pen_plane = head_o.component.xZConstructionPlane.createForAssemblyContext(head_o)
    joint(root,holder_o,head_o,'J3 | swing pen lift',world_at(x,0,z),'R',
          -math.radians(k.LIFT_DEG),0,pen_plane)
    for o in (base_o,head_o):
        surface_material(app,o,('Plastic - Matte (Dark Gray)','Plastic - Matte (Black)'))
    for o in (arm1_o,arm2_o):
        surface_material(app,o,('Plastic - Matte (Blue)','Plastic - Glossy (Blue)'))
    surface_material(app,holder_o,('Plastic - Matte (Orange)','Plastic - Glossy (Orange)'))
    surface_material(app,paper,('Plastic - Matte (White)','Plastic - Glossy (White)'))

    surface_material(app,reserve_o,('Plastic - Matte (Gray)','Plastic - Matte (Light Gray)'))

    (output_dir/'STL').mkdir(exist_ok=True)
    exports = design.exportManager
    printed = [(arm1_o,f'02_link_{k.L1:g}'),(arm2_o,f'03_link_{k.L2:g}'),
               (head_o,'04_servo_mount')]
    printed.extend((o,f'05_top_load_holder_{size:02d}') for size,o in options)
    if print_variant:
        printed = print_variant.print_parts(base_o, shoulder_spacer, printed)
    for o,filename in printed:
        opts = exports.createSTLExportOptions(o.component,str(output_dir/'STL'/f'{filename}.stl'))
        opts.meshRefinement = fusion.MeshRefinementSettings.MeshRefinementHigh
        opts.isBinaryFormat = True
        visible = o.isLightBulbOn
        o.isLightBulbOn = True
        try:
            if not exports.execute(opts) or not Path(opts.filename).is_file():
                raise RuntimeError('STL export failed: '+filename)
            orientation = 'top down' if filename.startswith('03_') else 'frame side' if filename.startswith('04_') else 'base down'
            if print_variant:
                orientation = print_variant.orientation(filename, orientation)
            place_stl_on_bed(Path(opts.filename),orientation)
        finally:
            o.isLightBulbOn = visible

    app.activeViewport.fit()
    cam = app.activeViewport.camera
    cam.viewOrientation = core.ViewOrientations.IsoTopRightViewOrientation
    cam.cameraType = core.CameraTypes.OrthographicCameraType
    cam.isFitView = False
    cam.target = pt(189,0,30)
    cam.eye = pt(470,-520,600)
    cam.upVector = vec(0,0,1)
    cam.setExtents(64,47)
    app.activeViewport.camera = cam
    app.activeViewport.refresh()
    app.activeViewport.saveAsImageFile(str(output_dir/'Fusion.png'),1500,1050)
    for method,filename in ((exports.createFusionArchiveExportOptions,f'{model_name}.f3d'),
                             (exports.createSTEPExportOptions,f'{model_name}.step')):
        if not exports.execute(method(str(output_dir/filename))):
            raise RuntimeError('Export failed: '+filename)
    print('Fusion document:',doc.name, '| STL:',len(printed), '| plate centre:',k.HOME)
    return doc


def run(context):
    app = core.Application.get()
    documents = list(app.documents)
    try:
        build(app)
    except Exception:
        for doc in list(app.documents):
            if all(doc != current for current in documents):
                doc.close(False)
        raise
