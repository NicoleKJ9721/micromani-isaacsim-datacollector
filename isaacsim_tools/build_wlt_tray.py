"""Replace the resin OperationTable with the WLT-000 machined tray and fill its pockets.

Builds (never edits existing outputs):
  outputs/wlt_tray_20261123/wlt_tray.usd       static tray + frame (WLT-001..004), origin = base bottom centre
  outputs/wlt_tray_20261123/parts/*.usd        dynamic part assets (gold L1/L3, ring L1-L3, peg L1-L3, block)
  outputs/wlt_tray_20261123/layout.usda        sublayers the latest scene, swaps the table, places 33 parts
  outputs/wlt_tray_20261123/placement.json     pocket -> prim manifest
Run with a Python that has cadquery, usd-core, trimesh and numpy:
  ~/.venvs/micromani-cad/bin/python isaacsim_tools/build_wlt_tray.py
Geometry follows drawings WLT-000..004 (2026-11-22); units in the drawings are mm, USD stage units are m.
Physical coefficients for the new parts are estimates, like config/assembly_contact.json.
"""
import json, math
from pathlib import Path
import numpy as np, cadquery as cq, trimesh
from pxr import Usd, UsdGeom, UsdShade, UsdPhysics, Sdf, Gf

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs/wlt_tray_20261123'
BASE_LAYER = '../sync_supply/layout.usda'          # latest approved scene (assembly_vertical + sync supply poses)
TABLE_ASSETS = '../table_parts_20261109'            # existing gold_cavity.usd / sleeve.usd
TRAY_XY_M = (0.0, -0.093)                           # tray centre in world XY (drawing WLT-000, note 7)
MOUNT_Z_M = 0.010                                   # breadboard top = base bottom (same as former OperationTable)
H_TOTAL = 188.0                                     # base bottom -> tray top, mm
GAP = 0.01                                          # mm, initial clearance above pocket floor

# ---------------- drawing parameters (mm, tray frame: origin at tray top centre, X right, Y rear, Z up)
PLATE = (126.0, 66.0, 8.0)
CX_L, CX_R = [-50.5, -37.5, -24.5], [24.5, 37.5, 50.5]
SPEC = {"JQ": ("round", 2.90, 0.85), "FZ": ("square", 4.20, 1.70), "ZH": ("round", 4.00, 0.75),
        "FK": ("square", 6.20, 1.00), "TT": ("round", 4.30, 1.80)}
GROUPS = []
for i, cx in enumerate(CX_L): GROUPS.append((f"J{i+1}", "JQ", i + 1, [(cx - 3, 14), (cx + 3, 14), (cx, 4)]))
for i, cx in enumerate(CX_L): GROUPS.append((f"F{i+1}", "FZ", i + 1, [(cx, -5), (cx, -15), (cx, -25)]))
for i, cx in enumerate(CX_R): GROUPS.append((f"H{i+1}", "ZH", i + 1, [(cx, 15), (cx, 6), (cx, -3)]))
GROUPS += [("K", "FK", 0, [(25, -17), (37.5, -17), (50, -17)]), ("T", "TT", 0, [(-11.5, -22), (0, -22), (11.5, -22)]),
           ("HZ", "ZH", 0, [(-8, -7)]), ("KZ", "FK", 0, [(8, -7)])]
RANDOM = (-16, 1.5, 16, 18.5); SCREWS = [(sx * 59, sy * 28) for sx in (-1, 1) for sy in (-1, 1)]; DOWELS = [(-59, 0), (59, 0)]
RELIEF, VENT = 1.2, 1.0
SIDE = dict(T=8.0, D=66.0, H=168.0, x_out=63.0); HOLE_X = 59.0
JOINT_Y, JOINT_Z = 28.0, (-146.0, -93.0, -40.0)
BACK = dict(W=110.0, T=10.0, H=167.8, y0=23.0, y1=33.0); WIN = dict(w=70.0, h=110.0, r=6.0)
BASE = dict(W=160.0, D=120.0, T=12.0, r=3.0); SLOT_CC = 25.0
M6_SLOTS = [(sx * 50.0, sy * 50.0) for sx in (-1, 1) for sy in (-1, 1)]
M4_SLOTS = [(sx * HOLE_X, y) for sx in (-1, 1) for y in (-20.0, 20.0)] + [(x, JOINT_Y) for x in (-30.0, 30.0)]
Z0, Z1 = -8.0, -176.0
# part sizes per level (mm)
GOLD_OD = {1: 2.670, 2: 2.700, 3: 2.710}; RING_ID = {1: 3.250, 2: 3.220, 3: 3.210}; PEG_A = {1: 3.950, 2: 3.980, 3: 3.990}

# ---------------- CAD
def tray_plate():
    W, D, T = PLATE
    plate = cq.Workplane("XY").box(W, D, T).translate((0, 0, -T / 2))
    cuts = []
    for code, typ, lv, pts in GROUPS:
        shape, s, dep = SPEC[typ]
        for (x, y) in pts:
            if shape == "round": cuts.append(cq.Workplane("XY").center(x, y).circle(s / 2).extrude(-dep))
            else:
                cuts.append(cq.Workplane("XY").center(x, y).rect(s, s).extrude(-dep))
                for sx in (-1, 1):
                    for sy in (-1, 1): cuts.append(cq.Workplane("XY").center(x + sx * s / 2, y + sy * s / 2).circle(RELIEF / 2).extrude(-dep))
            cuts.append(cq.Workplane("XY").center(x, y).circle(VENT / 2).extrude(-T - 1))
            if typ == "ZH":
                for k in range(4):
                    a = math.radians(45 + 90 * k); r = s / 2 + 1.0
                    cx_, cy_ = x + r * math.cos(a), y + r * math.sin(a)
                    cuts.append(cq.Workplane("XY").center(cx_, cy_).rect(1.0, 0.2).extrude(-0.05).rotate((cx_, cy_, 0), (cx_, cy_, 1), math.degrees(a)))
    x0, y0, x1, y1 = RANDOM
    c = ((x0 + x1) / 2, (y0 + y1) / 2)
    cuts.append(cq.Workplane("XY").center(*c).rect(x1 - x0 + 0.2, y1 - y0 + 0.2).extrude(-0.05).cut(cq.Workplane("XY").center(*c).rect(x1 - x0 - 0.2, y1 - y0 - 0.2).extrude(-0.05)))
    for (x, y) in SCREWS:
        cuts.append(cq.Workplane("XY").center(x, y).circle(1.7).extrude(-T - 1))
        cuts.append(cq.Workplane().add(cq.Solid.makeCone(3.25, 0, 3.25, cq.Vector(x, y, 0), cq.Vector(0, 0, -1))))
    for (x, y) in DOWELS: cuts.append(cq.Workplane("XY").center(x, y).circle(1.5).extrude(-T - 1))
    for c_ in cuts: plate = plate.cut(c_)
    return plate

def side_plate(sign):
    t = SIDE["T"]; x0 = sign * (SIDE["x_out"] - t / 2)
    sp = cq.Workplane("XY").box(t, SIDE["D"], SIDE["H"]).translate((x0, 0, (Z0 + Z1) / 2))
    for y in (-28.0, 28.0): sp = sp.cut(cq.Workplane("XY").workplane(offset=Z0).center(sign * HOLE_X, y).circle(1.25).extrude(-10))
    sp = sp.cut(cq.Workplane("XY").workplane(offset=Z0).center(sign * HOLE_X, 0).circle(1.5).extrude(-8))
    for y in (-20.0, 20.0): sp = sp.cut(cq.Workplane("XY").workplane(offset=Z1).center(sign * HOLE_X, y).circle(1.65).extrude(12))
    for z in JOINT_Z: sp = sp.cut(cq.Workplane().add(cq.Solid.makeCylinder(2.25, t + 2, cq.Vector(sign * (SIDE["x_out"] + 1), JOINT_Y, z), cq.Vector(-sign, 0, 0))))
    return sp

def back_plate():
    hw = BACK["W"] / 2; yc = (BACK["y0"] + BACK["y1"]) / 2
    bp = cq.Workplane("XY").box(BACK["W"], BACK["T"], BACK["H"]).translate((0, yc, Z1 + BACK["H"] / 2))
    for sign in (-1, 1):
        for z in JOINT_Z: bp = bp.cut(cq.Workplane().add(cq.Solid.makeCylinder(1.65, 12, cq.Vector(sign * hw, JOINT_Y, z), cq.Vector(-sign, 0, 0))))
    for x in (-30.0, 30.0): bp = bp.cut(cq.Workplane("XY").workplane(offset=Z1).center(x, JOINT_Y).circle(1.65).extrude(12))
    win = cq.Workplane("XZ").workplane(offset=-BACK["y1"] - 1).center(0, (Z0 + Z1) / 2).rect(WIN["w"], WIN["h"]).extrude(BACK["T"] + 2)
    return bp.cut(win.edges("|Y").fillet(WIN["r"]))

def base_plate():
    bp = cq.Workplane("XY").box(BASE["W"], BASE["D"], BASE["T"]).translate((0, 0, Z1 - BASE["T"] / 2)).edges("|Z").fillet(BASE["r"])
    zb, zt = Z1 - BASE["T"], Z1
    for (x, y) in M4_SLOTS:
        bp = bp.cut(cq.Workplane("XY").workplane(offset=zb).center(x, y).slot2D(SLOT_CC + 4.5, 4.5, angle=90).extrude(BASE["T"]))
        bp = bp.cut(cq.Workplane("XY").workplane(offset=zb).center(x, y).slot2D(SLOT_CC + 8, 8, angle=90).extrude(4.5))
    for (x, y) in M6_SLOTS:
        bp = bp.cut(cq.Workplane("XY").workplane(offset=zb).center(x, y).slot2D(SLOT_CC + 6.6, 6.6).extrude(BASE["T"]))
        bp = bp.cut(cq.Workplane("XY").workplane(offset=zt).center(x, y).slot2D(SLOT_CC + 11, 11).extrude(-6.5))
    return bp

def gold(od):     # JQ-01: L 2.5, ID 2.5, bottom 0.1 with Ø1.3 hole, slot 0.8 x 0.5 at open end; closed end down
    r = od / 2
    g = cq.Workplane("XY").circle(r).extrude(2.5).faces("<Z").edges().fillet(0.1)
    g = g.cut(cq.Workplane("XY").workplane(offset=0.1).circle(1.25).extrude(2.5)).cut(cq.Workplane("XY").circle(0.65).extrude(0.1))
    return g.cut(cq.Workplane("XY").box(0.8, od + 1, 0.5).translate((0, 0, 2.25)))

def ring(idia):   # ZDH-001C: OD 3.8, H 2.2, 2 cross holes Ø1.6 (4 openings along ±X, ±Y)
    r = cq.Workplane("XY").circle(1.9).circle(idia / 2).extrude(2.2)
    for d in ((1, 0, 0), (0, 1, 0)):
        r = r.cut(cq.Workplane().add(cq.Solid.makeCylinder(0.8, 6, cq.Vector(-3 * d[0], -3 * d[1], 1.1), cq.Vector(*d))))
    return r

def peg(a):       # FZ-001B: a x a x 5, 4 x C0.15 long edges
    return cq.Workplane("XY").rect(a, a).extrude(5.0).edges("|Z").chamfer(0.15)

def block():      # FK-002: 6 x 6 x 3, 4 x C0.2 outer edges, hole 4.000 square with R0.08 corners
    b = cq.Workplane("XY").rect(6, 6).extrude(3).edges("|Z").chamfer(0.2)
    return b.cut(cq.Workplane("XY").rect(4.0, 4.0).extrude(3).edges("|Z").fillet(0.08))

# ---------------- USD helpers
def tess(shape, tol, ang, shift=(0, 0, 0)):
    vs, fs = [], []
    for sol in shape.vals():
        v, f = sol.tessellate(tol, ang)
        o = len(vs); vs += [(p.x + shift[0], p.y + shift[1], p.z + shift[2]) for p in v]; fs += [(a + o, b + o, c + o) for a, b, c in f]
    v = np.asarray(vs) * 1e-3; f = np.asarray(fs, dtype=np.int64)
    tm = trimesh.Trimesh(v, f, process=True)
    return tm

def densify_up_faces(tm, max_area_mm2=0.12):
    """Re-triangulate every upward-facing planar region (tray top, pocket floors) with a conforming
    Delaunay mesh (max triangle area in mm^2). Boundary vertices are kept and no Steiner points are
    put on boundary segments ('YY'), so the plate stays watertight."""
    import triangle as tr
    from shapely.geometry import Polygon, Point
    from shapely.ops import unary_union
    from shapely.prepared import prep
    up = tm.face_normals[:, 2] > 0.9999
    zc = np.round(tm.triangles_center[:, 2] * 1e6).astype(np.int64)      # um
    V = [tm.vertices]; F = [tm.faces[~up]]; nv = len(tm.vertices)
    for z in np.unique(zc[up]):
        sel = np.where(up & (zc == z))[0]
        sub = tm.faces[sel]
        if tm.area_faces[sel].sum() * 1e6 < 2.0: F.append(sub); continue  # engraving grooves: leave as is
        e = np.sort(np.concatenate([sub[:, [0, 1]], sub[:, [1, 2]], sub[:, [2, 0]]]), axis=1)
        u, c = np.unique(e, axis=0, return_counts=True); b = u[c == 1]
        vids = np.unique(b); loc = {v: i for i, v in enumerate(vids)}
        pts = tm.vertices[vids][:, :2] * 1e3
        segs = np.array([[loc[a], loc[c_]] for a, c_ in b])
        t = tr.triangulate(dict(vertices=pts, segments=segs), f'pYYQq20a{max_area_mm2}')
        tv, tt = t['vertices'], t['triangles']
        region = prep(unary_union([Polygon(tm.vertices[f][:, :2] * 1e3) for f in sub]).buffer(1e-6))
        inside = np.array([region.contains(Point(*p)) for p in tv[tt].mean(1)])
        tt = tt[inside]; extra = tv[len(vids):]
        idmap = np.concatenate([vids, nv + np.arange(len(extra))])
        V.append(np.column_stack([extra / 1e3, np.full(len(extra), tm.vertices[vids[0], 2])])); nv += len(extra)
        F.append(idmap[tt])
    out = trimesh.Trimesh(np.vstack(V), np.vstack(F), process=True)
    out.fix_normals()
    assert out.is_watertight and abs(out.volume - tm.volume) < 1e-12, 'densified plate not watertight'
    return out

def new_stage(path):
    s = Usd.Stage.CreateNew(str(path)); UsdGeom.SetStageMetersPerUnit(s, 1.0); UsdGeom.SetStageUpAxis(s, UsdGeom.Tokens.z); return s

def look(stage, path, color, metal, rough):
    mat = UsdShade.Material.Define(stage, path); sh = UsdShade.Shader.Define(stage, path + '/Surface'); sh.CreateIdAttr('UsdPreviewSurface')
    for k, t, v in [('diffuseColor', Sdf.ValueTypeNames.Color3f, Gf.Vec3f(*color)), ('metallic', Sdf.ValueTypeNames.Float, metal),
                    ('roughness', Sdf.ValueTypeNames.Float, rough), ('ior', Sdf.ValueTypeNames.Float, 1.5)]: sh.CreateInput(k, t).Set(v)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface'); return mat

def mesh(stage, path, tm, mat, color):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr([Gf.Vec3f(*map(float, p)) for p in tm.vertices]); m.CreateFaceVertexCountsAttr([3] * len(tm.faces))
    m.CreateFaceVertexIndicesAttr(tm.faces.flatten().tolist()); m.CreateSubdivisionSchemeAttr('none')
    m.CreateExtentAttr([Gf.Vec3f(*map(float, tm.bounds[0])), Gf.Vec3f(*map(float, tm.bounds[1]))])
    m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat, bindingStrength=UsdShade.Tokens.strongerThanDescendants)
    return m.GetPrim()

def attr(p, name, typ, value): p.CreateAttribute(name, typ, custom=False).Set(value)
def contact(p, offset):
    p.AddAppliedSchema('PhysxCollisionAPI'); attr(p, 'physxCollision:contactOffset', Sdf.ValueTypeNames.Float, offset); attr(p, 'physxCollision:restOffset', Sdf.ValueTypeNames.Float, 0.)

TRAY_BLACK = ((.018, .020, .022), 0., .43)
MATS = {'brass': dict(look=((.72, .46, .16), 1., .25), static=0.6, dynamic=0.5, density=8500.),          # same as gold_cavity
        'steel': dict(look=((.60, .62, .65), 1., .30), static=0.6, dynamic=0.45, density=7700.)}         # 9Cr18Mo, estimate

def write_tray(path):
    s = new_stage(path); root = UsdGeom.Xform.Define(s, '/WLTTray'); s.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetCustomDataByKey('drawing', 'WLT-000 assembly: WLT-001 tray plate, 2 x WLT-002 side plate, WLT-003 back plate, WLT-004 base')
    mat = look(s, '/WLTTray/Looks/BlackAnodized', *TRAY_BLACK)
    shift = (0, 0, H_TOTAL)    # tray frame -> asset frame (z = 0 at base bottom)
    report = {}
    for name, solid, tol in [('WLT_001_tray_plate', tray_plate(), 0.004), ('WLT_002_side_left', side_plate(-1), 0.02), ('WLT_002_side_right', side_plate(1), 0.02),
                             ('WLT_003_back_plate', back_plate(), 0.02), ('WLT_004_base_plate', base_plate(), 0.02)]:
        tm = tess(solid, tol, 0.1, shift)
        if name == 'WLT_001_tray_plate':
            # Static triangle mesh vs dynamic SDF: PhysX samples the static triangles, so the long CAD
            # triangles of the flat top let a sleeve flange sink. Re-mesh the up-facing faces (~0.5 mm).
            tm = densify_up_faces(tm)
        p = mesh(s, f'/WLTTray/{name}', tm, mat, TRAY_BLACK[0])
        UsdPhysics.CollisionAPI.Apply(p).CreateCollisionEnabledAttr(True); UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr('none'); contact(p, 1e-5)
        report[name] = dict(triangles=int(len(tm.faces)), watertight=bool(tm.is_watertight), bounds_m=tm.bounds.round(6).tolist())
    s.GetRootLayer().Save(); return report

def write_part(path, solid, kind, sdf_res):
    s = new_stage(path); root = UsdGeom.Xform.Define(s, '/Part'); s.SetDefaultPrim(root.GetPrim()); p = root.GetPrim()
    m = MATS[kind]; vis = look(s, '/Part/Looks/Visual', *m['look'])
    phys = UsdShade.Material.Define(s, '/Part/Looks/Physics'); pm = UsdPhysics.MaterialAPI.Apply(phys.GetPrim())
    pm.CreateStaticFrictionAttr(m['static']); pm.CreateDynamicFrictionAttr(m['dynamic']); pm.CreateRestitutionAttr(0.)
    phys.GetPrim().AddAppliedSchema('PhysxMaterialAPI'); attr(phys.GetPrim(), 'physxMaterial:frictionCombineMode', Sdf.ValueTypeNames.Token, 'multiply')
    tm = tess(solid, 0.002, 0.1)
    # SDF contacts sample the other body's triangles: keep edges <= 0.3 mm (fingers use 0.5 mm)
    v, f = trimesh.remesh.subdivide_to_size(tm.vertices, tm.faces, max_edge=3e-4, max_iter=12)
    tm = trimesh.Trimesh(v, f, process=True)
    assert tm.is_watertight and tm.volume > 0, path
    c = mesh(s, '/Part/Mesh', tm, vis, m['look'][0])
    UsdPhysics.CollisionAPI.Apply(c); UsdPhysics.MeshCollisionAPI.Apply(c).CreateApproximationAttr('sdf'); c.AddAppliedSchema('PhysxSDFMeshCollisionAPI')
    attr(c, 'physxSDFMeshCollision:sdfResolution', Sdf.ValueTypeNames.Float, float(sdf_res)); attr(c, 'physxSDFMeshCollision:sdfSubgridResolution', Sdf.ValueTypeNames.Int, 6)
    attr(c, 'physxSDFMeshCollision:sdfNarrowBandThickness', Sdf.ValueTypeNames.Float, .01); contact(c, 2e-6)
    UsdShade.MaterialBindingAPI.Apply(c).Bind(phys, materialPurpose='physics')
    UsdPhysics.RigidBodyAPI.Apply(p).CreateRigidBodyEnabledAttr(True); p.AddAppliedSchema('PhysxRigidBodyAPI')
    for n, v in [('solverPositionIterationCount', 32), ('solverVelocityIterationCount', 8)]: attr(p, 'physxRigidBody:' + n, Sdf.ValueTypeNames.Int, v)
    for n, v in [('sleepThreshold', 0.), ('stabilizationThreshold', 0.), ('maxDepenetrationVelocity', .02), ('linearDamping', .02), ('angularDamping', .02)]: attr(p, 'physxRigidBody:' + n, Sdf.ValueTypeNames.Float, v)
    tm.density = m['density']; eig, axes = np.linalg.eigh(tm.moment_inertia)
    if np.linalg.det(axes) < 0: axes[:, 0] *= -1
    ma = UsdPhysics.MassAPI.Apply(p); ma.CreateMassAttr(float(tm.mass)); ma.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, tm.center_mass)))
    ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, eig))); ma.CreatePrincipalAxesAttr(Gf.Quatf(Gf.Matrix3d(axes.T.tolist()).ExtractRotation().GetQuat()))
    s.GetRootLayer().Save()
    return dict(mass_kg=float(tm.mass), volume_m3=float(tm.volume), triangles=int(len(tm.faces)), bounds_m=tm.bounds.round(7).tolist())

def tray_to_world(x, y, z):   # mm, tray frame -> m, world
    return (TRAY_XY_M[0] + x * 1e-3, TRAY_XY_M[1] + y * 1e-3, MOUNT_Z_M + (H_TOTAL + z) * 1e-3)

def measure_existing():
    """Local offsets of the existing assets in their scene orientation (gold: +90 deg about Y, see place_table_parts.py)."""
    out = {}
    for name, rot, length in [('gold_cavity', Gf.Rotation(Gf.Vec3d(0, 1, 0), 90), 0.0025), ('sleeve', Gf.Rotation(Gf.Vec3d(0, 0, 1), 0), 0.003)]:
        st = Usd.Stage.Open(str(ROOT / 'outputs/table_parts_20261109' / f'{name}.usd')); cache = UsdGeom.XformCache(); pts = []
        for p in st.Traverse():
            if p.IsA(UsdGeom.Mesh):
                M = cache.GetLocalToWorldTransform(p); pts += [rot.TransformDir(M.Transform(Gf.Vec3d(*v))) for v in UsdGeom.Mesh(p).GetPointsAttr().Get()]
        pts = np.array(pts); lo, hi = pts.min(0), pts.max(0)
        assert abs((hi[2] - lo[2]) - length) < 2e-4, (name, lo, hi)          # asset must be in metres
        # gold: closed end rests on the pocket floor; sleeve: origin is the flange underside (STEP z = 0, body -1.5..+1.5 mm)
        zref = float(lo[2]) if name == 'gold_cavity' else 0.0
        if name == 'sleeve': assert abs(lo[2] + 0.0015) < 5e-5 and abs(hi[2] - 0.0015) < 5e-5, (lo, hi)
        out[name] = (None, (float((lo[0] + hi[0]) / 2), float((lo[1] + hi[1]) / 2), zref), lo.round(6).tolist(), hi.round(6).tolist())
    return out

def main():
    existing_bounds = measure_existing()
    OUT.mkdir(parents=True, exist_ok=True); (OUT / 'parts').mkdir(exist_ok=True)
    report = {'tray': write_tray(OUT / 'wlt_tray.usd'), 'parts': {}}
    assets = {}
    for lv in (1, 3): assets[f'gold_L{lv}'] = ('brass', gold(GOLD_OD[lv]), 1024)
    for lv in (1, 2, 3): assets[f'ring_L{lv}'] = ('steel', ring(RING_ID[lv]), 1024)
    for lv in (1, 2, 3): assets[f'peg_L{lv}'] = ('steel', peg(PEG_A[lv]), 1024)
    assets['block'] = ('steel', block(), 1024)
    for n, (kind, solid, res) in assets.items(): report['parts'][n] = write_part(OUT / 'parts' / f'{n}.usd', solid, kind, res)
    # ---- layout layer
    s = Usd.Stage.CreateNew(str(OUT / 'layout.usda')); s.GetRootLayer().subLayerPaths = [BASE_LAYER]
    UsdGeom.SetStageMetersPerUnit(s, 1.); UsdGeom.SetStageUpAxis(s, UsdGeom.Tokens.z)
    lay = s.GetRootLayer()
    tbl = Sdf.CreatePrimInLayer(lay, '/World/OperationTable'); tbl.specifier = Sdf.SpecifierOver
    tbl.referenceList.explicitItems = [Sdf.Reference('./wlt_tray.usd')]     # explicit list replaces the resin table reference
    tbl.customData = {'mount': 'WLT-000 machined tray; base bottom on breadboard top; tray centre world (0, -93) mm, top 198 mm',
                      'replaces': 'outputs/material_table_20261109/operation_table.usd (resin table)'}
    a = Sdf.AttributeSpec(tbl, 'xformOp:transform', Sdf.ValueTypeNames.Matrix4d)
    a.default = Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(TRAY_XY_M[0], TRAY_XY_M[1], MOUNT_Z_M))
    placed = []
    def put(path, ref, x, y, floor_z, off, quat=None, note=''):
        ox, oy, zmin_local = off
        spec = Sdf.CreatePrimInLayer(lay, path)
        if ref:
            spec.specifier = Sdf.SpecifierDef; spec.typeName = 'Xform'; spec.referenceList.Prepend(Sdf.Reference(ref))
        else: spec.specifier = Sdf.SpecifierOver
        w = tray_to_world(x, y, floor_z + GAP)
        t = Sdf.AttributeSpec(spec, 'xformOp:translate', Sdf.ValueTypeNames.Double3); t.default = Gf.Vec3d(w[0] - ox, w[1] - oy, w[2] - zmin_local)
        ops = ['xformOp:translate']
        if quat is not None:
            o = Sdf.AttributeSpec(spec, 'xformOp:orient', Sdf.ValueTypeNames.Quatf); o.default = quat; ops.append('xformOp:orient')
        if ref:
            ord_ = Sdf.AttributeSpec(spec, 'xformOpOrder', Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform); ord_.default = ops
        spec.customData = {'placement': note}
        placed.append(dict(prim=path, pocket_xy_mm=[x, y], world_translate_m=[w[0] - ox, w[1] - oy, w[2] - zmin_local], note=note))
    q45 = Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), 45).GetQuat())
    gz = existing_bounds['gold_cavity'][1]; sz = existing_bounds['sleeve'][1]; Z = (0., 0., 0.)
    report['existing_asset_bounds_m'] = {k: dict(lo=v[2], hi=v[3]) for k, v in existing_bounds.items()}
    n_gold2 = 0
    for code, typ, lv, pts in GROUPS:
        shape, size, dep = SPEC[typ]
        for k, (x, y) in enumerate(pts, 1):
            pocket = f'{code}-{k}'
            if typ == 'JQ' and lv == 2:     # existing physics-tuned gold cavities (OD 2.700 = L2)
                n_gold2 += 1; put(f'/World/TableParts/gold_cavity_{n_gold2}', None, x, y, -dep, gz, note=f'pocket {pocket}; existing asset, L2, closed end down')
            elif typ == 'JQ': put(f'/World/TableParts/gold_L{lv}_{k}', f'./parts/gold_L{lv}.usd', x, y, -dep, Z, note=f'pocket {pocket}; OD {GOLD_OD[lv]:.3f}, closed end down')
            elif typ == 'FZ': put(f'/World/TableParts/peg_L{lv}_{k}', f'./parts/peg_L{lv}.usd', x, y, -dep, Z, note=f'pocket {pocket}; {PEG_A[lv]:.3f} square')
            elif typ == 'ZH' and code != 'HZ': put(f'/World/TableParts/ring_L{lv}_{k}', f'./parts/ring_L{lv}.usd', x, y, -dep, Z, q45, note=f'pocket {pocket}; ID {RING_ID[lv]:.3f}; side holes on 45 deg tick marks')
            elif typ == 'FK' and code == 'K': put(f'/World/TableParts/block_{k}', './parts/block.usd', x, y, -dep, Z, note=f'pocket {pocket}; FK-002')
            elif typ == 'TT': put(f'/World/TableParts/sleeve_{k}', None, x, y, 0., sz, note=f'pocket {pocket}; existing asset; flange bottom on tray top')
            # HZ / KZ assembly seats stay empty
    lay.customLayerData = {'wltTray': {'drawings': 'WLT-000..004 (2026-11-22)', 'parts_placed': len(placed), 'initial_gap_mm': GAP,
                                       'note': 'Existing gold_cavity_1..3 (L2) and sleeve_1..3 keep their physics; new parts are steel 9Cr18Mo / brass estimates'}}
    lay.Save()
    report['placed'] = placed
    (OUT / 'placement.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
    return report

if __name__ == '__main__':
    r = main(); print(json.dumps({k: r[k] for k in ('tray', 'parts', 'existing_asset_bounds_m')}, indent=1)); print('placed', len(r['placed']))
