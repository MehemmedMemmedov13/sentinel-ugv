
# Sentinel tabletop chassis builder v4 (2026-11-23): FRONT BRAIN, REAR DOOR, power in the rear side pods.
# Front is +Y. Brain block (top script) sits over the nose between the front wheels; the bay door is at the rear (low Y).
# Scene: 1 unit = 1 cm.  All numbers below are millimetres, heights above ground.  Run this first, then Sentinel_top_build.py.
import bpy, bmesh, math
from mathutils import Matrix, Vector

X0, Z0, S = 1.358, -1.209, 0.1          # centreline X and ground Z (scene units)
HW, TW, WALL = 105.0, 76.0, 3.0         # main body half width, end half width (between the wheels), wall
YR, YT, YN, YF = 8.0, 96.0, 278.0, 366.0   # rear face (door) | tail-main joint | main-nose joint | front face (brain end)
ZB, ZF, ZT = 10.0, 13.0, 55.0           # belly (ground clearance), floor top, rim
BAYW = 47.0                             # bay inner half width (94 mm clear)
PODI, PODO, TPODO = BAYW + WALL, HW - WALL, TW - WALL    # pod inner / outer limits, end-pod outer limit
YBH0, YBH1 = 319.5, 322.5               # bulkhead: bay ends at 319.5, front compartment (under the brain) starts at 322.5
YSPLIT = 210.0                          # print split (rear half 210 x 205, front half 210 x 156)
HY, HZ, HR = 5.25, ZF - 0.5, 2.5        # rear door hinge axis
AXR, AXF, AXZ, WHEEL_D, WHEEL_W = 60.0, 314.0, 32.5, 65.0, 26.0     # rear axle, front axle, axle height, yellow TT wheel
WHEEL_X0 = TW + 3.0                     # tyre inner face
MOT_T, MOT_H, MOT_GB, MOT_L = 18.8, 22.5, 37.0, 64.0    # TT motor: thickness, height, gearbox length, body length
MOT_SH, MOT_HOLE_Y, MOT_HOLE_DZ = 11.0, 20.6, 8.75      # shaft from gearbox end, M3 holes from shaft, +/- from centre
SEAT = 1.5                              # motor seat sunk into the end wall
# ---- rear power zone, in the side pods (all reference blocks) ----
BAT = (53.0, 122.0, 41.0, 77.0, 20.0)   # 2x18650 holder in each main pod: x0, y0, width, length, height (just ahead of the rear axle)
DRV = (77.0, 99.5, 20.5)                # TB6612FNG module in each pod, rear outboard corner: x0, y0, size
BUCK = (76.0, 99.0, 214.0, 262.0, 14.0) # 5 V 5 A buck, right pod: x0 x1 y0 y1 height
BMS = (51.0, 67.0, 214.0, 259.0, 4.0)   # 2S BMS, left pod
FUSE = (76.0, 88.0, 218.0, 248.0, 12.0) # inline fuse holder, left pod
LID = [(64, 357), (98.5, 140), (98.5, 185), (98.5, 268), (66.5, 17)]   # screw bosses to the rim (x, y), both sides
LID_HANG = [(43.5, 72), (43.5, 255), (43.5, 283)]                      # tabs under the rim on the bay wall (bay cover + front deck)
# ---- front compartment (under the brain block) ----
SON_X, SON_Z = 36.0, 35.0               # front sonars: board centres +/-X, transducer height; transducers 26 apart, 16 dia
SW_Z = 26.0                             # 12 mm main switch, front wall, centreline
# ---- rear door servo (MG90S), left rear pod, output shaft through the bay wall ----
SV_Y, SV_Z = 30.0, 40.0                 # output shaft axis (along X)

def ring(x0, x1, y0, y1, r, d, n=10):
    x0 += d; x1 -= d; y0 += d; y1 -= d
    pts = []
    for (cx, cy, rad, a0, sx, sy) in ((x0, y0, r[0], 180, 1, 1), (x1, y0, r[1], 270, -1, 1), (x1, y1, r[2], 0, -1, -1), (x0, y1, r[3], 90, 1, -1)):
        rad = max(rad - d, 0.05)
        for i in range(n + 1):
            a = math.radians(a0 + 90 * i / n)
            pts.append((cx + sx * rad + rad * math.cos(a), cy + sy * rad + rad * math.sin(a)))
    return pts

def loft(x0, x1, y0, y1, r, secs, n=10):
    bm = bmesh.new(); rings = []
    for z, d in secs:
        rings.append([bm.verts.new((x, y, z)) for x, y in ring(x0, x1, y0, y1, r, d, n)])
    m = len(rings[0])
    for a, b in zip(rings, rings[1:]):
        for i in range(m):
            bm.faces.new((a[i], a[(i + 1) % m], b[(i + 1) % m], b[i]))
    bm.faces.new(list(reversed(rings[0]))); bm.faces.new(rings[-1])
    return bm

def box(x0, x1, y0, y1, z0, z1):
    bm = bmesh.new()
    M = Matrix.Translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)) @ Matrix.Diagonal((abs(x1 - x0), abs(y1 - y0), abs(z1 - z0), 1))
    bmesh.ops.create_cube(bm, size=1.0, matrix=M)
    return bm

def cyl(axis, c, r, lo, hi, n=32):
    bm = bmesh.new(); mid = (lo + hi) / 2
    if axis == 'z': M = Matrix.Translation((c[0], c[1], mid))
    elif axis == 'x': M = Matrix.Translation((mid, c[0], c[1])) @ Matrix.Rotation(math.pi / 2, 4, 'Y')
    else: M = Matrix.Translation((c[0], mid, c[1])) @ Matrix.Rotation(math.pi / 2, 4, 'X')
    bmesh.ops.create_cone(bm, cap_ends=True, segments=n, radius1=r, radius2=r, depth=abs(hi - lo), matrix=M)
    return bm

def join(*bms):
    out = bms[0]
    for b in bms[1:]:
        me = bpy.data.meshes.new('_j'); b.to_mesh(me); b.free(); out.from_mesh(me); bpy.data.meshes.remove(me)
    return out

scene = bpy.context.scene
if bpy.context.mode != 'OBJECT':
    bpy.ops.object.mode_set(mode='OBJECT')

def get_coll(name):
    c = bpy.data.collections.get(name)
    if not c:
        c = bpy.data.collections.new(name); scene.collection.children.link(c)
    return c

for o in [o for o in bpy.data.objects if o.name.startswith(('Sentinel_', '_tmp'))]:
    me = o.data; bpy.data.objects.remove(o)
    if me and me.users == 0: bpy.data.meshes.remove(me)

_n = [0]
def put(bm, coll, name='_tmp'):
    _n[0] += 1
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    ob = bpy.data.objects.new('%s_%03d' % (name, _n[0]) if name == '_tmp' else name, me); coll.objects.link(ob)
    return ob

def tmpc(name):
    c = bpy.data.collections.get(name)
    if c: bpy.data.collections.remove(c)
    c = bpy.data.collections.new(name); scene.collection.children.link(c); return c

def evaluate(ob, steps):
    for op, operand in steps:
        m = ob.modifiers.new('b', 'BOOLEAN'); m.operation = op; m.solver = 'EXACT'
        if isinstance(operand, bpy.types.Collection):
            m.operand_type = 'COLLECTION'; m.collection = operand
        else:
            m.operand_type = 'OBJECT'; m.object = operand
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
    ob.modifiers.clear()
    return me

cBase, cP, cA, cC, cD, cDC = [tmpc(n) for n in ('_tmpBase', '_tmpPock', '_tmpAdd', '_tmpCut', '_tmpDoorAdd', '_tmpDoorCut')]

# ---- outer shell: wide main body with belt-line groove, narrow tail (door end) and nose (brain end) between the wheels ----
ENDS = [(ZB, 2), (ZB + 2, 0), (ZT - 1, 0), (ZT, 1)]
base = put(loft(-HW, HW, YT, YN, (6, 6, 6, 6), [(ZB, 2), (ZB + 2, 0), (34, 0), (34.8, 0.8), (38.2, 0.8), (39, 0), (ZT - 1, 0), (ZT, 1)]), cBase)
tail = put(loft(-TW, TW, YR, YT + 12, (14, 14, 2, 2), ENDS), cBase)
nose = put(loft(-TW, TW, YN - 12, YF, (2, 2, 14, 14), ENDS), cBase)

# ---- pockets ----
PS = [(ZF, 1.5), (ZF + 1.5, 0), (ZT - 0.8, 0), (ZT + 2, -2.8)]
put(loft(PODI, PODO, YT + WALL, YN - WALL, (2, 3, 3, 2), PS), cP)             # main pods (power zone at the rear end)
put(loft(-PODO, -PODI, YT + WALL, YN - WALL, (3, 2, 2, 3), PS), cP)
for a, b in ((PODI, TPODO), (-TPODO, -PODI)):
    put(loft(a, b, YR + WALL, YT + WALL + 4, (2, 2, 2, 2), PS), cP)           # rear end pods (rear motors, door servo on the left)
    put(loft(a, b, YN - WALL - 4.6, YF - 32, (2, 2, 2, 2), PS), cP)             # front end pods (front motors)
put(loft(-TPODO, TPODO, YBH1, YF - WALL, (2, 2, 11, 11), PS), cP)             # front compartment under the brain block (sonars, switch, S3 pins)
put(loft(-BAYW, BAYW, YR - 14, YBH0, (2, 2, 2, 2), [(ZF, 0), (ZT - 0.8, 0), (ZT + 2, -2.8)]), cP)   # bay, open to the rear door

# ---- added features ----
for s in (-1, 1):
    def bx(a, b, y0, y1, z0, z1, coll=cA):
        return put(box(min(s * a, s * b), max(s * a, s * b), y0, y1, z0, z1), coll)
    def cx(c, r, a, b, coll=cC):
        return put(cyl('x', c, r, min(s * a, s * b), max(s * a, s * b)), coll)
    # TT motors: bolted to the end wall from inside, shaft through the wall, wheel outside. d = which way the motor body points.
    for axy, d, yend in ((AXR, 1, YT + WALL + 1), (AXF, -1, YN - WALL - 1)):
        bx(55, TPODO + 0.5, axy - 8 * d, yend - 6 * d, ZF - 1, AXZ - MOT_H / 2 - 0.3)                 # pad under the gearbox
        bx(TPODO - 1, TPODO + SEAT, axy - (MOT_SH + 0.4) * d, yend, AXZ - MOT_H / 2 - 0.25, AXZ + MOT_H / 2 + 0.25, cC)   # motor seat
        cx((axy, AXZ), 4.5, TPODO - 1, TW + 1)                                                    # shaft hole
        bx(TPODO - 1, TW + 1, axy - 4.5, axy + 4.5, AXZ, ZT + 2, cC)                              # ...open to the top, motor drops in
        cx((axy, AXZ), 4.0, BAYW - 1, PODI + 1)                                                   # inner stub of a dual-shaft motor
        bx(BAYW - 1, PODI + 1, axy - 4.0, axy + 4.0, AXZ, ZT + 2, cC)
        bx(TPODO - 1, TW + 1, axy, axy + 13.5 * d, AXZ - 2.5, AXZ + 2.5, cC)                      # gearbox nub slot
        for dz in (-MOT_HOLE_DZ, MOT_HOLE_DZ):
            cx((axy + MOT_HOLE_Y * d, AXZ + dz), 1.7, TPODO - 1, TW + 1)                          # 2 x M3 motor screws
    # print-split flanges (outer part of the pod, between battery and buck)
    bx(68, PODO + 0.5, YSPLIT - 3, YSPLIT + 3, ZF - 1, ZT - 0.5)
    for fx in (75, 95):
        put(cyl('y', (s * fx, 34), 1.7, YSPLIT - 4.5, YSPLIT + 4.5), cC)
    bx(79, 91, YSPLIT - 4.5, YSPLIT + 4.5, 40, ZT + 2, cC)                                  # wire notch (pack + to the front)
    for lx, ly in LID:
        put(cyl('z', (s * lx, ly), 4.0, ZF - 1, ZT), cA)
        put(cyl('z', (s * lx, ly), 1.4, ZT - 25, ZT + 1), cC)
    for lx, ly in LID_HANG:
        bx(lx - 3.5, BAYW + 0.5, ly - 3.5, ly + 3.5, ZT - 7, ZT - 0.5)
        put(cyl('z', (s * lx, ly), 1.4, ZT - 6, ZT + 1), cC)
    bx(44.5, 47.5, 11.0, 13.8, ZF - 1, ZT)                                                  # door stops (rear)
    bx(31, 46.5, HY, 10.5, ZB + 0.3, ZF - 0.3)                                              # hinge knuckles on the body
    put(cyl('x', (HY, HZ), HR, min(s * 31.2, s * 46.3), max(s * 31.2, s * 46.3)), cA)
    put(cyl('y', (s * 56, 27), 2.6, 6, 14), cC)                                             # 5 mm tail LEDs beside the door
    put(cyl('y', (s * 56, 27), 4.0, 7, 8.8), cC)
    for dx in (-13, 13):                                                                    # front sonar eyes, low in the nose wall
        put(cyl('y', (s * SON_X + dx, SON_Z), 8.2, YF - 5, YF + 2), cC)
put(cyl('x', (HY, HZ), 1.05, -48, 48), cC)                                                 # hinge pin bore
put(cyl('y', (0, SW_Z), 6.0, YF - 5, YF + 2, 48), cC)                                      # 12 mm power switch, front wall
# door servo mount (left rear pod): ear blocks + screw holes, shaft hole through the bay wall
put(box(-74.0, -58.4, SV_Y - 6, SV_Y + 6, ZF - 1, 22.3), cA)
put(box(-74.0, -58.4, SV_Y - 6, SV_Y + 6, 46.1, 51.5), cA)
for ez in (20.7, 48.3):
    put(cyl('x', (SV_Y, ez), 0.9, -66, -58), cC)
put(cyl('x', (SV_Y, SV_Z), 6.0, -51.5, -45.5), cC)

full_me = evaluate(base, [('UNION', tail), ('UNION', nose), ('DIFFERENCE', cP), ('UNION', cA), ('DIFFERENCE', cC)])
full = bpy.data.objects.new('_tmp_full', full_me); cBase.objects.link(full)
kR = put(box(-300, 300, -100, YSPLIT, -100, 200), cBase)
kF = put(box(-300, 300, YSPLIT, 500, -100, 200), cBase)
me_rear = evaluate(full, [('INTERSECT', kR)])
me_front = evaluate(full, [('INTERSECT', kF)])

# ---- rear door (drop ramp), hinged at the floor edge, opens backwards ----
door = put(box(-46.5, 46.5, YR, YR + 2.8, ZF + 0.5, ZT - 0.3), cBase)
put(box(-30.5, 30.5, HY, YR + 1, ZF + 0.5, ZF + 4), cD)
put(box(-30.5, 30.5, HY, YR - 0.3, HZ, ZF + 1), cD)
put(cyl('x', (HY, HZ), HR, -30.5, 30.5), cD)
for z in range(int(ZF) + 7, int(ZT) - 3, 6):
    put(box(-40, 40, YR + 2.6, YR + 3.4, z, z + 1.2), cD)                                # grip ribs on the inside face
put(cyl('x', (HY, HZ), 1.2, -40, 40), cDC)
me_door = evaluate(door, [('UNION', cD), ('DIFFERENCE', cDC)])

# ---- finish ----
def mat(name, col, rough=0.6, metal=0.0):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = col; m.roughness = rough; m.metallic = metal
    return m
M_body = mat('Sentinel_Body', (0.20, 0.25, 0.20, 1)); M_door = mat('Sentinel_Door', (0.82, 0.82, 0.78, 1))
M_pin = mat('Sentinel_Steel', (0.6, 0.6, 0.62, 1), 0.3, 1.0)
M_bat = mat('Ref_Battery', (0.9, 0.55, 0.05, 1)); M_tyre = mat('Ref_Tyre', (0.03, 0.03, 0.03, 1)); M_tt = mat('Ref_TT_Yellow', (0.95, 0.75, 0.05, 1))
M_drv = mat('Ref_MotorDriver', (0.55, 0.06, 0.06, 1)); M_pwr = mat('Ref_Power', (0.15, 0.35, 0.75, 1)); M_bms = mat('Ref_BMS', (0.1, 0.5, 0.2, 1))
M_fuse = mat('Ref_Fuse', (0.85, 0.1, 0.1, 1)); M_sv = mat('Ref_Servo', (0.1, 0.25, 0.7, 1)); M_son = mat('Ref_Sonar', (0.05, 0.25, 0.6, 1))
M_sw = mat('Ref_Switch', (0.05, 0.05, 0.05, 1))

stats = {}
def finish(me, name, coll, material, origin=(0, 0, 0)):
    bm = bmesh.new(); bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.0005)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=0.0005)
    loose = [e for e in bm.edges if not e.link_faces]
    if loose: bmesh.ops.delete(bm, geom=loose, context='EDGES')
    lv = [v for v in bm.verts if not v.link_edges]
    if lv: bmesh.ops.delete(bm, geom=lv, context='VERTS')
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    for f in bm.faces: f.smooth = True
    bad = 0
    for e in bm.edges:
        if len(e.link_faces) == 2: e.smooth = e.calc_face_angle(0) < math.radians(35)
        else: bad += 1
    vol = bm.calc_volume()
    cos = [v.co.copy() for v in bm.verts]
    dims = [round(max(c[i] for c in cos) - min(c[i] for c in cos), 1) for i in range(3)]
    o = Vector(origin)
    bmesh.ops.transform(bm, matrix=Matrix.Diagonal((S, S, S, 1)) @ Matrix.Translation(-o), verts=bm.verts)
    bm.to_mesh(me); bm.free(); me.name = name
    ob = bpy.data.objects.new(name, me); coll.objects.link(ob)
    ob.location = (X0 + o.x * S, o.y * S, Z0 + o.z * S)
    me.materials.append(material)
    stats[name] = {'size_mm': dims, 'volume_cm3': round(vol / 1000, 1), 'verts': len(me.vertices), 'non_manifold_edges': bad}
    return ob

cMain = get_coll('Sentinel_Chassis'); cRef = get_coll('Sentinel_Components_Reference')
finish(me_rear, 'Sentinel_Chassis_Rear', cMain, M_body)
finish(me_front, 'Sentinel_Chassis_Front', cMain, M_body)
finish(me_door, 'Sentinel_BayDoor', cMain, M_door, (0, HY, HZ))
def simple(bm, name, coll, material, origin=(0, 0, 0)):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    return finish(me, name, coll, material, origin)
simple(cyl('x', (HY, HZ), 1.0, -46.5, 46.5), 'Sentinel_HingePin_2mm', cMain, M_pin, (0, HY, HZ))

# ---- reference parts (not printed) ----
def sx(s, a, b): return (min(s * a, s * b), max(s * a, s * b))
for s, tag in ((-1, 'L'), (1, 'R')):
    a, b = sx(s, BAT[0], BAT[0] + BAT[2])
    simple(box(a, b, BAT[1], BAT[1] + BAT[3], ZF, ZF + BAT[4]), 'Sentinel_Ref_Battery_2x18650_' + tag, cRef, M_bat)
    a, b = sx(s, DRV[0], DRV[0] + DRV[2])
    simple(box(a, b, DRV[1], DRV[1] + DRV[2], ZF + 3, ZF + 9), 'Sentinel_Ref_MotorDriver_TB6612_' + tag, cRef, M_drv)
    for axy, d, end in ((AXR, 1, 'R'), (AXF, -1, 'F')):
        m0 = TPODO + SEAT - MOT_T; m1 = TPODO + SEAT; a, b = sx(s, m0, m1)
        g0 = axy - MOT_SH * d; g1 = g0 + MOT_GB * d; g2 = g0 + MOT_L * d
        a2, b2 = sx(s, m0 - 9, m1 + 9)
        motor = join(box(a, b, min(g0, g1), max(g0, g1), AXZ - MOT_H / 2, AXZ + MOT_H / 2),
                     cyl('y', (s * (m0 + m1) / 2, AXZ), 9.4, min(g1, g2), max(g1, g2)),
                     cyl('x', (axy, AXZ), 2.7, a2, b2))
        simple(motor, 'Sentinel_Ref_TT_Motor_%s%s' % (end, tag), cRef, M_tt)
        a, b = sx(s, WHEEL_X0, WHEEL_X0 + WHEEL_W)
        simple(cyl('x', (axy, AXZ), WHEEL_D / 2, a, b, 64), 'Sentinel_Ref_Wheel_Tyre_%s%s' % (end, tag), cRef, M_tyre)
        a, b = sx(s, WHEEL_X0 - 2.5, WHEEL_X0 + WHEEL_W + 0.4)
        simple(cyl('x', (axy, AXZ), WHEEL_D / 2 - 8, a, b, 48), 'Sentinel_Ref_Wheel_Rim_%s%s' % (end, tag), cRef, M_tt)
    # front sonar (RCWL-1601, 45 x 20 board), behind the nose wall, transducers through it
    a, b = sx(s, SON_X - 22.5, SON_X + 22.5)
    son = join(box(a, b, YF - 12.6, YF - 11, SON_Z - 10, SON_Z + 10),
               *[cyl('y', (s * SON_X + dx, SON_Z), 8.0, YF - 11, YF + 1) for dx in (-13, 13)])
    simple(son, 'Sentinel_Ref_Sonar_Front' + tag, cRef, M_son)
simple(box(BUCK[0], BUCK[1], BUCK[2], BUCK[3], ZF, ZF + BUCK[4]), 'Sentinel_Ref_Buck_5V5A', cRef, M_pwr)
simple(box(-BMS[1], -BMS[0], BMS[2], BMS[3], ZF + 2, ZF + 2 + BMS[4]), 'Sentinel_Ref_BMS_2S', cRef, M_bms)
simple(box(-FUSE[1], -FUSE[0], FUSE[2], FUSE[3], ZF, ZF + FUSE[4]), 'Sentinel_Ref_Fuse_10A', cRef, M_fuse)
simple(join(cyl('y', (0, SW_Z), 5.8, YF - 22, YF), cyl('y', (0, SW_Z), 8.0, YF, YF + 2)), 'Sentinel_Ref_Switch', cRef, M_sw)
# MG90S door servo: body in the left rear pod lying on its side, output toward the bay; horn inside the bay (linkage to the door TBD)
servo = join(box(-72.5, -50.5, SV_Y - 6.1, SV_Y + 6.1, SV_Z - 17.2, SV_Z + 5.6),
             box(-58.35, -55.85, SV_Y - 6.1, SV_Y + 6.1, SV_Z - 21.6, SV_Z + 10.6),
             cyl('x', (SV_Y, SV_Z), 5.9, -50.5, -46.5),
             cyl('x', (SV_Y, SV_Z), 2.4, -46.5, -45.5))
simple(servo, 'Sentinel_Ref_Servo_MG90S_Door', cRef, M_sv)
simple(join(cyl('x', (SV_Y, SV_Z), 3.5, -45.5, -43.5), box(-45.5, -43.5, SV_Y - 3, SV_Y + 3, SV_Z, SV_Z + 10)), 'Sentinel_Ref_ServoHorn_Door', cRef, M_door)

# ---- tidy up ----
for c in (cBase, cP, cA, cC, cD, cDC):
    for o in list(c.objects):
        me = o.data; bpy.data.objects.remove(o)
        if me.users == 0: bpy.data.meshes.remove(me)
    bpy.data.collections.remove(c)
scene.unit_settings.system = 'METRIC'; scene.unit_settings.scale_length = 0.01; scene.unit_settings.length_unit = 'MILLIMETERS'
result = stats
