"""Photo-matched display finishes for the assembly layer. Dimensions are in metres."""
import math
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
from micromani_lerobot_schema import CAMERA_SPECS, FORCE_TORQUE_SENSORS

# Linear RGB, metallic fraction, perceptual roughness. Visual estimates.
FINISHES = {
    "Reference/SatinSilver": ((.64, .62, .59), .91, .31),  # nickel-plated KXL stages
    "Reference/BlackAnodized": ((.025, .026, .029), .48, .33),
    "Reference/MachinedSteel": ((.59, .60, .61), .92, .22),
    "Reference/EPGDarkHousing": ((.082, .083, .086), .49, .38),
    "PlatformPhoto/SatinMachinedAluminium": ((.68, .68, .66), .88, .30),
    "PlatformPhoto/BlackAnodizedHousing": ((.025, .027, .030), .44, .36),
    "PlatformPhoto/CableInsulation": ((.012, .013, .015), .0, .66),
    "EPG/CharcoalSatin": ((.145, .145, .15), .55, .33),
    "EPG/DarkEndcaps": ((.031, .032, .035), .32, .41),
    "EPG/JawFinish": ((.025, .026, .028), .0, .72),  # printed TPU tips
    "EPG/SilverSlides": ((.57, .57, .56), .91, .27),
    "EPG/CableRubber": ((.012, .013, .014), .0, .67),
    "EPG/BlueIndicator": ((.012, .26, .52), .02, .21),
    "BreadboardSatinSteel": ((.44, .45, .46), .89, .41),
}


def bind(shape, material):
    UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)


def place(shape, position):
    shape.MakeMatrixXform().Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(*position)))


def support_rod(stage, path, start, end, radius, material):
    delta = end - start
    rod = UsdGeom.Cylinder.Define(stage, path)
    rod.CreateHeightAttr(delta.GetLength())
    rod.CreateRadiusAttr(radius)
    matrix = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), delta))
    matrix.SetTranslateOnly((start + end) * .5)
    rod.MakeMatrixXform().Set(matrix)
    bind(rod, material)


def wrist_mount_point(camera, rear):
    # Read vertices from the silver adapter subset in camera coordinates.
    cache = UsdGeom.XformCache()
    camera_inverse = cache.GetLocalToWorldTransform(camera).GetInverse()
    points = []
    for prim in Usd.PrimRange(camera.GetParent().GetChild('visuals')):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        subset = prim.GetChild('Photo_silver')
        if not subset:
            continue
        mesh = UsdGeom.Mesh(prim)
        faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        ids = np.unique(faces[np.asarray(UsdGeom.Subset(subset).GetIndicesAttr().Get())])
        matrix = np.asarray(cache.GetLocalToWorldTransform(prim) * camera_inverse)
        vertices = np.asarray(mesh.GetPointsAttr().Get())[ids]
        points.append(vertices @ matrix[:3, :3] + matrix[3, :3])
    if not points:
        raise ValueError(f'Missing wrist camera adapter at {camera.GetPath()}')
    points = np.concatenate(points)
    nearest = points[np.argmin(np.linalg.norm(points - np.asarray(rear), axis=1))]
    return Gf.Vec3d(*map(float, nearest))


def apply_surface_finish(stage):
    materials = {}
    for name, (color, metal, roughness) in FINISHES.items():
        path = '/World/Looks/' + name
        material = UsdShade.Material.Get(stage, path)
        shader = UsdShade.Shader.Get(stage, path + '/Surface')
        if not material or not shader:
            raise ValueError(f'Missing assembly finish {path}')
        materials[name] = material
        shader.GetInput('diffuseColor').Set(Gf.Vec3f(*color))
        shader.GetInput('metallic').Set(metal)
        rough = shader.GetInput('roughness')
        # Keep the supplied directional grain on nickel; use a scalar on anodized parts.
        if name == 'Reference/SatinSilver':
            texture = UsdShade.Shader.Get(stage, path + '/Roughness')
            texture.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(.65))
            texture.CreateInput('bias', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(.09))
        else:
            rough.DisconnectSource()
        rough.Set(roughness)

    # Three metal inserts in the dark HKVL face, as in the series photograph.
    # One mesh per sensor; these annuli are cosmetic, with no physics bindings.
    for sensor in FORCE_TORQUE_SENSORS.values():
        path = sensor['sensor_prim_path']
        points, indices = [], []
        for x, z in ((0., .0056), (-.0048, -.0028), (.0048, -.0028)):
            start = len(points)
            for i in range(16):
                a = 2. * math.pi * i / 16
                for radius in (.0019, .0010):
                    points.append((x + radius * math.cos(a), -.01072, z + radius * math.sin(a)))
            for i in range(16):
                j, k = start + 2*i, start + 2*((i+1) % 16)
                indices.extend((j, k, k+1, j+1))
        rings = UsdGeom.Mesh.Define(stage, path + '/FaceInserts')
        rings.CreatePointsAttr(points)
        rings.CreateFaceVertexCountsAttr([4] * (len(indices)//4))
        rings.CreateFaceVertexIndicesAttr(indices)
        rings.CreateSubdivisionSchemeAttr('none')
        bind(rings, materials['Reference/MachinedSteel'])

    mat = UsdShade.Material.Define(stage, '/World/Looks/OpticalGlass')
    shader = UsdShade.Shader.Define(stage, '/World/Looks/OpticalGlass/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set((.012, .024, .027))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.10)
    shader.CreateInput('ior', Sdf.ValueTypeNames.Float).Set(1.52)
    shader.CreateOutput('surface', Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    materials['OpticalGlass'] = mat

    # Camera origins point down local -Z. All three components sit behind the
    # optical centre. These generic housings do not specify the IMX335 module size.
    for name, spec in CAMERA_SPECS.items():
        path = spec['prim_path'] + '/ExternalHousing'
        if name in ('left_wrist', 'right_wrist'):
            # The wrist CAD already includes the physical camera.
            UsdGeom.Xform.Define(stage, path).GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        case = UsdGeom.Cube.Define(stage, path + '/Case')
        case.CreateSizeAttr(1.)
        width = .034 if name == 'global' else .023
        transform = Gf.Matrix4d().SetScale(Gf.Vec3d(width, width, width*.75))
        transform.SetTranslateOnly(Gf.Vec3d(0., 0., .009 + width*.375))
        case.MakeMatrixXform().Set(transform)
        bind(case, materials['PlatformPhoto/BlackAnodizedHousing'])
        for part, radius, height, z, surface in (
            ('LensBarrel', width*.35, .009, .005, 'EPG/DarkEndcaps'),
            ('FrontElement', width*.23, .00045, .00042, 'OpticalGlass'),
        ):
            shape = UsdGeom.Cylinder.Define(stage, path + '/' + part)
            shape.CreateRadiusAttr(radius)
            shape.CreateHeightAttr(height)
            place(shape, (0., 0., z))
            bind(shape, materials[surface])

        # Approximate brackets from the platform photograph. The fixed camera's
        # mounting height follows its existing extrinsics; it has its own stand.
        camera = stage.GetPrimAtPath(spec['prim_path'])
        rear = Gf.Vec3d(0, 0, .009 + width*.75 - .001)
        metal = materials['PlatformPhoto/SatinMachinedAluminium']
        if name != 'global':
            anchor = wrist_mount_point(camera, rear)
            support_rod(stage, path + '/Adapter', anchor, rear, .003, metal)
        else:
            transform = UsdGeom.XformCache().GetLocalToWorldTransform(camera)
            back = transform.Transform(rear)
            away = transform.TransformDir(Gf.Vec3d(0, 0, 1))
            offset = Gf.Vec3d(away[0], away[1], 0).GetNormalized() * .075
            elbow = back + offset
            foot = Gf.Vec3d(elbow[0], elbow[1], .01)
            support = '/World/GlobalCameraStand'
            support_rod(stage, support + '/Post', foot, elbow, .007, metal)
            support_rod(stage, support + '/TopArm', elbow, back, .005, metal)
            support_rod(stage, support + '/Base', foot - Gf.Vec3d(0, 0, .01),
                        foot + Gf.Vec3d(0, 0, .005), .027, materials['Reference/BlackAnodized'])
