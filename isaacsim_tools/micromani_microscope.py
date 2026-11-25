"""显微成像单元：整幅缩小图 micro + 原分辨率局部图 micro_roi。

两路都是同一光心的针孔相机。micro_roi 等价于从 4K 传感器上裁出的一块，
所以它的光圈按像素数裁剪、焦距与 micro 相同。几何计算不依赖 Isaac，可离线测试。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'microscope_camera.json'
CAMERA_NAMES = ('microscope', 'microscope_roi')


def load_config(path=None):
    cfg = json.loads(Path(path or DEFAULT_CONFIG).read_text(encoding='utf-8'))
    return {k: v for k, v in cfg.items() if not k.startswith('_')}


def geometry(cfg):
    """返回两路相机的位姿、光圈、焦距和分辨率（光圈/焦距单位 mm）。"""
    sw, sh = (int(v) for v in cfg['sensor_px'])
    mw, mh = (int(v) for v in cfg['micro_resolution'])
    rw, rh = (int(v) for v in cfg['roi_size_px'])
    cx, cy = (float(v) for v in cfg['roi_center_px'])
    pitch = float(cfg['pixel_pitch_mm'])
    wd = float(cfg['working_distance_m'])
    fov_w = float(cfg['fov_width_m'])
    if min(sw, sh, mw, mh, rw, rh) <= 0 or pitch <= 0 or wd <= 0 or fov_w <= 0:
        raise ValueError('microscope sizes must be positive')
    if mw * sh != mh * sw:
        raise ValueError('micro_resolution must keep the sensor aspect ratio')
    if not (rw / 2 <= cx <= sw - rw / 2 and rh / 2 <= cy <= sh - rh / 2):
        raise ValueError('ROI must lie inside the sensor')
    el, az = math.radians(float(cfg['elevation_deg'])), math.radians(float(cfg['azimuth_deg']))
    target = [float(v) for v in cfg['target_world_m']]
    offset = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
    eye = [t + wd * o for t, o in zip(target, offset)]
    h_ap, v_ap = sw * pitch, sh * pitch
    focal = wd * 1000 * h_ap / (fov_w * 1000)
    common = {'eye': eye, 'target': target, 'focal_length_mm': focal, 'focus_distance_m': wd}
    return {
        'microscope': {**common, 'prim_path': cfg['prim_paths']['micro'], 'resolution': (mw, mh),
                       'horizontal_aperture_mm': h_ap, 'vertical_aperture_mm': v_ap,
                       'horizontal_aperture_offset_mm': 0., 'vertical_aperture_offset_mm': 0.},
        'microscope_roi': {**common, 'prim_path': cfg['prim_paths']['micro_roi'], 'resolution': (rw, rh),
                           'horizontal_aperture_mm': rw * pitch, 'vertical_aperture_mm': rh * pitch,
                           # 图像 y 向下、USD 竖直偏移向上，所以取反。
                           'horizontal_aperture_offset_mm': (cx - sw / 2) * pitch,
                           'vertical_aperture_offset_mm': -(cy - sh / 2) * pitch},
        'object_pixel_um': fov_w / sw * 1e6,
        'fov_m': (fov_w, fov_w * sh / sw),
    }


def apply_to_stage(stage, cfg):
    """在已打开的 stage 上创建/更新两路显微相机；只改运行时 stage，不保存 USD 文件。"""
    from pxr import Gf, UsdGeom
    from micromani_configure_cameras import set_world_camera_pose
    geo = geometry(cfg)
    dof = cfg.get('depth_of_field', {})
    for name in CAMERA_NAMES:
        spec = geo[name]
        set_world_camera_pose(stage, spec['prim_path'], spec['eye'], spec['target'])
        cam = UsdGeom.Camera.Get(stage, spec['prim_path'])
        cam.CreateHorizontalApertureAttr().Set(spec['horizontal_aperture_mm'])
        cam.CreateVerticalApertureAttr().Set(spec['vertical_aperture_mm'])
        cam.CreateHorizontalApertureOffsetAttr().Set(spec['horizontal_aperture_offset_mm'])
        cam.CreateVerticalApertureOffsetAttr().Set(spec['vertical_aperture_offset_mm'])
        cam.CreateFocalLengthAttr().Set(spec['focal_length_mm'])
        cam.CreateFocusDistanceAttr().Set(spec['focus_distance_m'])
        # fStop=0 关闭景深；开启后按配置的光圈数渲染离焦模糊。
        cam.CreateFStopAttr().Set(float(dof.get('f_stop', 8.)) if dof.get('enabled') else 0.)
        cam.CreateClippingRangeAttr().Set(Gf.Vec2f(0.001, 1.0))
    return geo


def metadata(cfg):
    geo = geometry(cfg)
    return {'config': cfg, 'objectPixelUm': round(geo['object_pixel_um'], 4),
            'fovM': [round(v, 6) for v in geo['fov_m']],
            'roiSemantics': 'native-resolution crop of the 4K sensor, same optical centre as micro'}
