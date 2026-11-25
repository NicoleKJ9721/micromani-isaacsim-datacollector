"""Seeded tray placement for the WLT fixture, used only at an explicit scene reset."""
import json
import math
import random


def sample_offset(rng, shape, width, pocket, max_xy, max_yaw):
    if not all(math.isfinite(v) for v in (width, pocket, max_xy, max_yaw)) or not (0 < width < pocket and max_xy >= 0 and 0 <= max_yaw <= 45):
        raise ValueError('invalid pocket dimensions or placement bounds')
    # Per wall: two contact skins (10 + 2 um) and the 30 um settling allowance
    # from the unperturbed WLT drop test (observed maximum XY drift 28.43 um).
    pocket -= 2 * (.010 + .002 + .030)
    if pocket <= width:
        raise ValueError('insufficient clearance for contact and settling allowances')
    if shape == 'square':
        ratio = min(1., pocket / (math.sqrt(2) * width))
        max_yaw = min(max_yaw, 45 - math.degrees(math.acos(ratio)))
    elif shape != 'round':
        raise ValueError(f'unknown pocket shape {shape}')
    yaw = rng.uniform(-max_yaw, max_yaw)
    angle = math.radians(yaw)
    projected = width if shape == 'round' else width * (math.cos(angle) + abs(math.sin(angle)))
    radius = min(max_xy, max(0., (pocket - projected) / 2)) * math.sqrt(rng.random())
    direction = rng.uniform(-math.pi, math.pi)
    return radius * math.cos(direction), radius * math.sin(direction), yaw


# WLT drawing dimensions (mm). For T the seated stem is 4 mm wide.
POCKETS = {'J': ('round', 2.90, (2.670, 2.700, 2.710)), 'F': ('square', 4.20, (3.950, 3.980, 3.990)),
           'H': ('round', 4., (3.8, 3.8, 3.8)), 'K': ('square', 6.20, (6.,)), 'T': ('round', 4.30, (4.,))}


class TrayReset:
    def __init__(self, stage, manifest, limits):
        import numpy as np
        from pxr import UsdGeom
        rows = json.loads(manifest.read_text())['placed']
        by_path = {row['prim']: row for row in rows}
        self.paths = list(by_path)
        self.limits = limits
        self.parts = []
        self.nominal = []
        self.rotations = []
        cache = UsdGeom.XformCache()
        for path in self.paths:
            row = by_path[path]
            group = row['note'].split()[1].split('-')[0]
            shape, pocket, widths = POCKETS[group[0]]
            level = int(group[1:]) if group[1:] else 1
            matrix = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
            nominal = row['world_translate_m']
            if not np.allclose(matrix.ExtractTranslation(), nominal, atol=1e-5, rtol=0):
                raise ValueError(f'placement manifest does not match stage at {path}')
            self.parts.append((shape, widths[level-1], pocket))
            self.nominal.append(nominal)
            self.rotations.append(matrix.ExtractRotation())

    def bind(self):
        from isaacsim.core.prims import RigidPrim
        self.views = [RigidPrim(path, reset_xform_properties=False) for path in self.paths]
        for view in self.views:
            view.initialize()

    def apply(self, seed):
        import numpy as np
        from pxr import Gf
        rng = random.Random(seed)
        positions = np.array(self.nominal)
        quats = []
        offsets = {}
        for i, (path, bounds) in enumerate(zip(self.paths, self.parts)):
            dx, dy, yaw = sample_offset(rng, *bounds, self.limits['xy_mm'], self.limits['yaw_deg'])
            positions[i, :2] += np.array([dx, dy]) * .001
            rotation = self.rotations[i] * Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw)
            q = rotation.GetQuat()
            quats.append([q.GetReal(), *q.GetImaginary()])
            offsets[path] = [dx, dy, yaw]
        for i, (pos, quat) in enumerate(zip(positions, quats)):
            self._place(i, pos, quat)
        return {'seed': seed, 'fields': ['dx_mm', 'dy_mm', 'yaw_deg'], 'offsets': offsets,
                'centered_after_settling': {}}

    def _place(self, i, position, quaternion):
        import numpy as np
        view = self.views[i]
        view.set_world_poses(np.array([position], np.float32), np.array([quaternion], np.float32))
        view.set_velocities(np.zeros((1, 6), np.float32))
        actual, quat_actual = view.get_world_poses()
        if not np.allclose(actual[0], position, atol=1e-6, rtol=0) or abs(np.dot(quat_actual[0], quaternion)) < .999999:
            raise RuntimeError(f'physics tray reset readback mismatch at {self.paths[i]}')

    def verify(self, placement, settle):
        checks = self.check_settled()
        for i, row in enumerate(checks):
            if not row['ok']:
                path = row['path']
                q = self.rotations[i].GetQuat()
                self._place(i, self.nominal[i], [q.GetReal(), *q.GetImaginary()])
                placement['centered_after_settling'][path] = {
                    'sampled_offset': placement['offsets'][path], 'initial_check': row}
                placement['offsets'][path] = [0., 0., 0.]
        if placement['centered_after_settling']:
            settle()
            checks = self.check_settled()
        placement['failed_pockets'] = [row['path'] for row in checks if not row['ok']]
        placement['settled_pockets'] = len(checks) - len(placement['failed_pockets'])
        return checks

    def check_settled(self):
        import numpy as np
        from pxr import Gf
        rows = []
        for i, (path, view, bounds) in enumerate(zip(self.paths, self.views, self.parts)):
            pos, quat = view.get_world_poses()
            delta_mm = (pos[0] - np.array(self.nominal[i])) * 1000
            rot = Gf.Rotation(Gf.Quatd(float(quat[0,0]), Gf.Vec3d(*map(float, quat[0,1:]))))
            # Map the drawn part orientation back to its tray-relative axes.
            relative = self.rotations[i].GetInverse() * rot
            z_axis = relative.TransformDir(Gf.Vec3d(0, 0, 1))
            tilt = math.degrees(math.acos(np.clip(z_axis[2], -1, 1)))
            x_axis = relative.TransformDir(Gf.Vec3d(1, 0, 0))
            yaw = math.atan2(x_axis[1], x_axis[0])
            shape, width, pocket = bounds
            if shape == 'round':
                margin = (pocket-width)/2 - np.linalg.norm(delta_mm[:2])
            else:
                margin = (pocket-width*(abs(math.cos(yaw))+abs(math.sin(yaw))))/2 - abs(delta_mm[:2]).max()
            # Check pocket membership, not an exact point-to-mesh distance.
            rows.append(dict(path=path, dz_mm=float(delta_mm[2]), tilt_deg=tilt,
                             planar_margin_mm=float(margin), ok=bool(margin >= -.002 and abs(delta_mm[2]) < .15 and tilt < 1.)))
        return rows
