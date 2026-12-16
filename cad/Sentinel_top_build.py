
# Sentinel top builder v4 (2026-11-23): FRONT BRAIN BLOCK over the nose, one-piece removable bay cover, pod lids, GPS + compass pod.
# Front is +Y. Scene: 1 unit = 1 cm.  All numbers below are millimetres.  Parts are named SentinelTop_* (the chassis script leaves them alone).
import bpy, bmesh, math
from mathutils import Matrix, Vector

X0, Z0, S = 1.358, -1.209, 0.1
HW, TW, YR, YT, YN, YF, ZT = 105.0, 76.0, 8.0, 96.0, 278.0, 366.0, 55.0     # must match Sentinel_chassis_build.py
LID_POD = [(98.5, 140), (98.5, 185), (98.5, 268), (66.5, 17)]   # chassis LID bosses under the pod lids
LID_DECK = [(64, 357)]                                          # chassis LID bosses under the front deck
HANG_BAY = [(43.5, 72), (43.5, 255)]; HANG_DECK = [(43.5, 283)] # chassis LID_HANG tabs
RT = 3.0; ZR = ZT + RT                       # roof thickness, roof top (58)
BAYC = 51.0                                  # bay cover half width (bay 47 + wall 3 + 1)
# ---- front brain block ----
HUMP_H, HWALL = 28.0, 2.5                    # height above the deck (top at 86), wall
HB = (-76.0, 76.0, YN, YF, (2, 2, 14, 14))   # base: whole nose between the front wheels
HT = (-68.0, 68.0, 300.0, YF, (4, 4, 10, 10))  # top: vertical sensor face at the front, sloped back and sides
COVER_FIX = [(-57, 290), (57, 290), (-60, 345), (60, 345)]   # block screwed to the deck from below (columns tied into the top)
ESP_C, ESP_L, ESP_W = (0.0, 336.2), 62.7, 25.4   # ESP32-S3-DevKitC-1, flat on the deck, pins down into the front compartment, USB to +X
CAM_Z = 72.0                                 # camera lens height
# ---- GPS + compass pod on the bay cover, centred between the axles (Y 187) ----
NB = (-24.0, 24.0, 151.0, 223.0, 6.0); NT = (-20.0, 20.0, 157.0, 217.0, 5.0); NAV_H = 16.0
NAV_FIX = [(-19, 168), (19, 168), (-19, 206), (19, 206)]

scene = bpy.context.scene
if bpy.context.mode != 'OBJECT':
    bpy.ops.object.mode_set(mode='OBJECT')

def ring(x0, x1, y0, y1, r, d, n=10):
    if not isinstance(r, (tuple, list)): r = (r, r, r, r)
    x0 += d; x1 -= d; y0 += d; y1 -= d
    pts = []
    for (cx, cy, rad, a0, sx, sy) in ((x0, y0, r[0], 180, 1, 1), (x1, y0, r[1], 270, -1, 1), (x1, y1, r[2], 0, -1, -1), (x0, y1, r[3], 90, 1, -1)):
        rad = max(rad - d, 0.05)
        for i in range(n + 1):
            a = math.radians(a0 + 90 * i / n)
            pts.append((cx + sx * rad + rad * math.cos(a), cy + sy * rad + rad * math.sin(a)))
    return pts
def prism(sections):
    bm = bmesh.new(); rings = [[bm.verts.new((x, y, z)) for x, y in pts] for z, pts in sections]
    m = len(rings[0])
    for a, b in zip(rings, rings[1:]):
        for i in range(m): bm.faces.new((a[i], a[(i + 1) % m], b[(i + 1) % m], b[i]))
    bm.faces.new(list(reversed(rings[0]))); bm.faces.new(rings[-1]); return bm
def hull(sections):
    bm = bmesh.new()
    for z, pts in sections:
        for x, y in pts: bm.verts.new((x, y, z))
    r = bmesh.ops.convex_hull(bm, input=bm.verts)
    junk = list({e for e in r['geom_interior'] + r['geom_unused'] if isinstance(e, bmesh.types.BMVert)})
    if junk: bmesh.ops.delete(bm, geom=junk, context='VERTS')
    return bm
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = min(x0, x1), max(x0, x1); y0, y1 = min(y0, y1), max(y0, y1)
    p = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]; return prism([(z0, p), (z1, p)])
def cyl(c, r, z0, z1, n=48):
    pts = [(c[0] + r * math.cos(2 * math.pi * i / n), c[1] + r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    return prism([(z0, pts), (z1, pts)])
def cyl_y(cx, cz, r, y0, y1, n=32):
    bm = bmesh.new()
    a = [bm.verts.new((cx + r * math.cos(2 * math.pi * i / n), y0, cz + r * math.sin(2 * math.pi * i / n))) for i in range(n)]
    b = [bm.verts.new((v.co.x, y1, v.co.z)) for v in a]
    for i in range(n): bm.faces.new((a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]))
    bm.faces.new(a); bm.faces.new(list(reversed(b))); return bm

tmp = bpy.data.collections.get('_tmpTop') or bpy.data.collections.new('_tmpTop')
if tmp.name not in scene.collection.children: scene.collection.children.link(tmp)
def ob(bm):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new('_t'); bm.to_mesh(me); bm.free()
    o = bpy.data.objects.new('_t', me); tmp.objects.link(o); return o
def solve(base, add=(), cut=(), keep=()):
    b = ob(base)
    for op, items in (('UNION', add), ('DIFFERENCE', cut), ('INTERSECT', keep)):
        for it in items:
            m = b.modifiers.new('b', 'BOOLEAN'); m.operation = op; m.solver = 'EXACT'; m.object = ob(it)
    bpy.context.view_layer.update()
    return bpy.data.meshes.new_from_object(b.evaluated_get(bpy.context.evaluated_depsgraph_get()))
def bm_of(me):
    bm = bmesh.new(); bm.from_mesh(me); bpy.data.meshes.remove(me); return bm

def mat(name, rgba):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name); m.diffuse_color = rgba; return m
M_body = bpy.data.materials.get('Sentinel_Body') or mat('Sentinel_Body', (0.20, 0.25, 0.20, 1))
M_cover = mat('Sentinel_BayCover', (0.26, 0.31, 0.26, 1))
M_esp = mat('Ref_ESP32', (0.05, 0.12, 0.35, 1))

for o in [o for o in bpy.data.objects if o.name.startswith('SentinelTop_')]:
    me = o.data; bpy.data.objects.remove(o)
    if me and me.users == 0: bpy.data.meshes.remove(me)
def get_coll(name):
    c = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    if c.name not in scene.collection.children: scene.collection.children.link(c)
    return c
coll = get_coll('Sentinel_Top'); cBay = get_coll('Sentinel_BayCover')
stats = {}
def finish(me, name, material, origin=(0, 0, 0), c=None):
    bm = bm_of(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    vol = bm.calc_volume(); bad = sum(1 for e in bm.edges if not e.is_manifold)
    xs = [v.co.x for v in bm.verts]; ys = [v.co.y for v in bm.verts]; zs = [v.co.z for v in bm.verts]
    o = Vector(origin)
    for v in bm.verts: v.co = (v.co - o) * S
    me = bpy.data.meshes.new(name); bm.to_mesh(me); bm.free()
    obj = bpy.data.objects.new(name, me); (c or coll).objects.link(obj)
    obj.location = (X0 + o.x * S, o.y * S, Z0 + o.z * S); me.materials.append(material)
    stats[name] = {'size_mm': [round(max(a) - min(a), 1) for a in (xs, ys, zs)], 'volume_cm3': round(vol / 1000, 1), 'non_manifold_edges': bad}
    return obj

def slab(x0, x1, y0, y1, r):
    return prism([(ZT, ring(x0, x1, y0, y1, r, 0)), (ZR - 0.6, ring(x0, x1, y0, y1, r, 0)), (ZR, ring(x0, x1, y0, y1, r, 0.6))])
def roof_body():
    return bm_of(solve(slab(-HW, HW, YT, YN, (6, 6, 6, 6)), [slab(-TW, TW, YR, YT + 12, (14, 14, 2, 2))]))
def holes(pts, r=1.7, both=True):
    return [cyl((s * x, y), r, ZT - 1, ZR + 1, 24) for x, y in pts for s in ((-1, 1) if both else (1,))]

# ---- bay cover: ONE part over the whole bay, from the rear door to the brain block ----
bay_cut = holes(HANG_BAY) + holes(NAV_FIX, both=False) + [cyl((0, 187), 5.0, ZT - 1, ZR + 1, 32)]     # 4 screws, nav pod screws, nav wire hole
finish(solve(slab(-BAYC, BAYC, YR, YN, (2, 2, 2, 2)), (), bay_cut), 'SentinelTop_BayCover', M_cover, c=cBay)

# ---- pod lids (left / right): over the side pods and the rear end pods; open them to reach batteries, drivers, BMS, buck ----
for s, tag in ((-1, 'L'), (1, 'R')):
    keep = box(s * BAYC, s * 200, 0, YN, 0, 300)
    finish(solve(roof_body(), (), [cyl((s * x, y), 1.7, ZT - 1, ZR + 1, 24) for x, y in LID_POD], [keep]), 'SentinelTop_PodLid_' + tag, M_body)

# ---- front deck: plate over the nose (front compartment), carries the boards; block sits on it ----
ex, ey = ESP_C
deck_add = [box(ex - ESP_L / 2 - 2.3, ex - ESP_L / 2 - 0.3, ey - 6, ey + 6, ZR - 0.5, ZR + 3)]                        # end stop (antenna end)
deck_add += [box(sx * 22, sx * 31, ey - ESP_W / 2 - 2, ey - ESP_W / 2, ZR - 0.5, ZR + 3) for sx in (-1, 1)]            # rear side stops
deck_add += [box(sx * 8, sx * 17, ey + ESP_W / 2, ey + ESP_W / 2 + 2, ZR - 0.5, ZR + 3) for sx in (-1, 1)]             # front side stops
deck_cut = holes(LID_DECK) + holes(HANG_DECK) + [cyl(p, 1.7, ZT - 1, ZR + 1, 24) for p in COVER_FIX]
deck_cut.append(box(ex - 28, ex + 28, ey - 12, ey + 12, ZT - 1, ZR + 1))                                              # S3 header pins drop into the front compartment
finish(solve(slab(-TW, TW, YN, YF, (2, 2, 14, 14)), deck_add, deck_cut), 'SentinelTop_FrontDeck', M_body)

# ---- front brain block: vertical sensor face, sloped back and sides ----
def hump(d, ztop, zbase):
    return hull([(zbase, ring(*HB[:4], HB[4], d)), (ztop - 1.5, ring(*HT[:4], HT[4], d)), (ztop, ring(*HT[:4], HT[4], d + 1.5))])
shell = solve(hump(0, ZR + HUMP_H, ZR), (), [hump(HWALL, ZR + HUMP_H - HWALL, ZR - 1)])
cols = [bm_of(solve(cyl(p, 4.5, ZR, ZR + HUMP_H + 1, 24), (), (), [hump(0, ZR + HUMP_H, ZR)])) for p in COVER_FIX]  # screw columns tied into the walls
fb_cut = [cyl(p, 1.4, ZR - 1, ZR + 8, 16) for p in COVER_FIX]
fb_cut.append(cyl_y(0, CAM_Z, 4.5, 355, 372))                                  # camera lens hole
fb_cut.append(box(21, 50, 355, 372, 63.5, 76.5))                               # TF-Luna window (both lenses)
fb_cut.append(box(-59, -17, 355, 372, 63, 76))                                 # LD2450 window (close with a thin plastic cover, K8)
fb_cut.append(box(60, 85, 326, 340, ZR - 1, ZR + 10))                          # USB-C slot for the ESP32-S3 (right side wall)
finish(solve(bm_of(shell), cols, fb_cut), 'SentinelTop_FrontBlock', M_body)

# ---- GPS + compass pod ----
def nav(d, ztop, zbase):
    return hull([(zbase, ring(*NB[:4], NB[4], d)), (ztop - 1.5, ring(*NT[:4], NT[4], d)), (ztop, ring(*NT[:4], NT[4], d + 1.5))])
nshell = solve(nav(0, ZR + NAV_H, ZR), (), [nav(2.0, ZR + NAV_H - 2.0, ZR - 1)])
ncols = [bm_of(solve(cyl(p, 3.0, ZR + 0.4, ZR + NAV_H + 1, 24), (), (), [nav(0, ZR + NAV_H, ZR)])) for p in NAV_FIX]
finish(solve(bm_of(nshell), ncols, [cyl(p, 1.2, ZR - 1, ZR + 7, 16) for p in NAV_FIX]), 'SentinelTop_NavPod', M_body)

# ---- reference electronics (not printed) ----
M_cam, M_rad, M_lid, M_lens = mat('Ref_ESP32_CAM', (0.02, 0.02, 0.03, 1)), mat('Ref_Radar', (0.05, 0.45, 0.15, 1)), mat('Ref_Lidar', (0.08, 0.08, 0.09, 1)), mat('Ref_Lens', (0.55, 0.75, 0.95, 1))
M_gps, M_ant, M_cmp = mat('Ref_GPS', (0.1, 0.3, 0.6, 1)), mat('Ref_GPS_Antenna', (0.8, 0.75, 0.6, 1)), mat('Ref_Compass', (0.6, 0.1, 0.5, 1))
finish(solve(box(ex - ESP_L / 2, ex + ESP_L / 2, ey - ESP_W / 2, ey + ESP_W / 2, ZR, ZR + 5)), 'SentinelTop_Ref_ESP32_S3', M_esp)
finish(solve(box(-20.25, 20.25, 295.5, 322.5, ZR + 1.5, ZR + 6.5)), 'SentinelTop_Ref_ESP32_CAM', M_cam)         # 40.5 x 27 board, flat, behind the S3
finish(solve(box(-4, 4, 357, 363, CAM_Z - 4, CAM_Z + 4)), 'SentinelTop_Ref_Camera_OV2640', M_lens)           # on a long ribbon, behind the lens hole
finish(solve(box(-60, -16, 360.2, 363.2, 62, 77)), 'SentinelTop_Ref_Radar_LD2450', M_rad)                    # 44 x 15, antenna face forward
finish(solve(box(18, 53, 349.7, 363.2, 59.5, 80.75)), 'SentinelTop_Ref_Lidar_TFLuna', M_lid)                 # 35 x 21.25 x 13.5
finish(solve(box(22, 33, 363.2, 363.5, 64.5, 75.5), [box(38, 49, 363.2, 363.5, 64.5, 75.5)]), 'SentinelTop_Ref_Lidar_Lenses', M_lens)
finish(solve(box(-12.5, 12.5, 180, 216, ZR + 1.5, ZR + 3)), 'SentinelTop_Ref_GPS_NEO6M', M_gps)            # GY-NEO6MV2 board
finish(solve(box(-12.5, 12.5, 185.5, 210.5, ZR + 3, ZR + 11)), 'SentinelTop_Ref_GPS_Antenna', M_ant)        # ceramic patch, facing the sky
finish(solve(box(-7, 7, 160, 174, 69.6, 71.2)), 'SentinelTop_Ref_Compass_GY271', M_cmp)                      # under the pod top, X arrow forward

for o in list(tmp.objects):
    me = o.data; bpy.data.objects.remove(o)
    if me.users == 0: bpy.data.meshes.remove(me)
bpy.data.collections.remove(tmp)
result = stats
