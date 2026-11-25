"""显微相机几何、v4 契约、误差注入与 5 路相机 LeRobot 导出；合成夹具，不代表物理验收。"""
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
from PIL import Image
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'isaacsim_tools'))
from micromani_microscope import geometry, load_config as load_micro
from micromani_error_injection import ErrorInjector, DelayLine, LINEAR, ROTARY, load_config as load_errors
from micromani_sim_contract import SimContract, VERSION, V3_VERSION
from micromani_episode import EpisodeSession
from test_sim_recording import config


class MicroscopeGeometryTests(unittest.TestCase):
    def test_default_geometry(self):
        cfg = load_micro(); g = geometry(cfg)
        self.assertAlmostEqual(g['microscope']['focal_length_mm'], 100 * 6.144 / 5, places=6)
        self.assertAlmostEqual(g['object_pixel_um'], 5000 / 3840, places=6)
        self.assertEqual(g['microscope']['resolution'], (1280, 720))
        self.assertEqual(g['microscope_roi']['resolution'], (768, 768))
        self.assertAlmostEqual(g['microscope_roi']['horizontal_aperture_mm'], 768 * 0.0016)
        self.assertEqual(g['microscope_roi']['horizontal_aperture_offset_mm'], 0.)
        d = [e - t for e, t in zip(g['microscope']['eye'], g['microscope']['target'])]
        self.assertAlmostEqual(math.dist(g['microscope']['eye'], g['microscope']['target']), .100)
        self.assertAlmostEqual(math.degrees(math.atan2(d[2], math.hypot(d[0], d[1]))), 45.)
        self.assertGreater(d[1], 0)  # 位于 +Y（后方）一侧，避开全局相机和腕部相机

    def test_invalid_roi_and_aspect_rejected(self):
        cfg = load_micro(); cfg['roi_center_px'] = [100, 1080]
        with self.assertRaises(ValueError): geometry(cfg)
        cfg = load_micro(); cfg['micro_resolution'] = [1280, 960]
        with self.assertRaises(ValueError): geometry(cfg)

    def test_off_centre_roi_offset_sign(self):
        cfg = load_micro(); cfg['roi_center_px'] = [2020, 980]
        g = geometry(cfg)['microscope_roi']
        self.assertAlmostEqual(g['horizontal_aperture_offset_mm'], 100 * .0016)
        self.assertAlmostEqual(g['vertical_aperture_offset_mm'], 100 * .0016)


class ContractV4Tests(unittest.TestCase):
    def test_cameras_shapes_and_round_trip(self):
        c = SimContract(config(), microscope=load_micro())
        self.assertEqual(c.version, VERSION)
        self.assertEqual(c.camera_shapes['microscope'], (720, 1280, 3))
        self.assertEqual(c.camera_shapes['microscope_roi'], (768, 768, 3))
        f = c.features()
        self.assertEqual(f['observation.images.micro']['shape'], (720, 1280, 3))
        self.assertEqual(f['observation.images.micro_roi']['shape'], (768, 768, 3))
        again = SimContract.from_metadata(json.loads(json.dumps(c.metadata())))
        self.assertEqual(again.metadata(), json.loads(json.dumps(c.metadata())))

    def test_version_rules(self):
        with self.assertRaises(ValueError): SimContract(config())
        with self.assertRaises(ValueError): SimContract(config(), version=V3_VERSION, microscope=load_micro())
        self.assertEqual(len(SimContract(config(), version=V3_VERSION).camera_keys), 3)


class InjectionTests(unittest.TestCase):
    home = [.002, .005, .034, 0., 0., 0., .00225, .002, .045, .034, 0., 0., 0., .001]

    def test_disabled_is_identity(self):
        inj = ErrorInjector({**load_errors(), 'enabled': False}, 1)
        self.assertEqual(inj.physical(self.home), self.home)
        self.assertEqual(inj.latency_frames, 0)
        self.assertEqual(inj.quantize_gripper(self.home), self.home)

    def test_bias_backlash_and_inverse(self):
        cfg = {**load_errors(), 'linear_bias_um': [10, 10], 'linear_backlash_um': [4, 4]}
        inj = ErrorInjector(cfg, 3)
        out = inj.physical(self.home)
        for i in LINEAR: self.assertAlmostEqual(abs(out[i] - self.home[i]), 10e-6, places=12)
        moved = list(self.home); moved[0] += 1e-6          # 小于半间隙：输出不动
        self.assertAlmostEqual(inj.physical(moved)[0], out[0], places=12)
        moved[0] += 5e-6                                    # 越过间隙：开始跟随
        self.assertGreater(inj.physical(moved)[0], out[0])
        back = inj.command_frame(inj.physical(moved))
        for a, b in zip(back, moved): self.assertAlmostEqual(a, b, places=12)

    def test_rotary_resampled_only_on_new_target(self):
        inj = ErrorInjector(load_errors(), 5)
        inj.on_target(self.home)
        self.assertEqual([inj.rotary[i] for i in ROTARY], [0.] * 6)
        t = list(self.home); t[3] = .1
        inj.on_target(t)
        self.assertNotEqual(inj.rotary[3], 0.)
        self.assertLessEqual(abs(inj.rotary[3]), math.radians(.01))
        self.assertEqual(inj.rotary[4], 0.)
        self.assertEqual(ErrorInjector(load_errors(), 5).sampled(), ErrorInjector(load_errors(), 5).sampled())

    def test_gripper_quantization_and_delay(self):
        inj = ErrorInjector(load_errors(), 0)
        q = inj.quantize_gripper(self.home)
        step = load_errors()['gripper_gap_quantization_mm']
        self.assertAlmostEqual(q[6] * 2000 / step, round(q[6] * 2000 / step))
        self.assertLessEqual(abs(q[6] - self.home[6]) * 2000, step / 2 + 1e-12)
        d = DelayLine(2); d.push(0, 'a'); d.push(1, 'b')
        self.assertEqual(d.due(1), []); self.assertEqual(d.due(2), ['a']); self.assertEqual(d.due(3), ['b'])


class ExportV4Tests(unittest.TestCase):
    def test_five_camera_export_and_ground_truth_sidecar(self):
        from micromani_export_session import export_session
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        with tempfile.TemporaryDirectory() as tmp:
            root, out = Path(tmp) / 'raw', Path(tmp) / 'export'
            c = SimContract(config(), microscope=load_micro())
            s = EpisodeSession(root, c, fps=30, task='synthetic fixture', stage='test')
            pngs = {}
            for name, (h, w, _) in c.camera_shapes.items():
                buf = io.BytesIO(); Image.new('RGB', (w, h), (10, 20, 30)).save(buf, format='PNG'); pngs[name] = buf.getvalue()
            inj = ErrorInjector(load_errors(), 0)
            s.start(extra={'errorInjection': inj.sampled()})
            q = [.01, .02, .03, .1, .02, .3, .004] * 2
            for i in range(2):
                t = i / 30
                s.append(sim_time=t, state=q, action=q, force=list(range(12)), images=pngs,
                         source_times={k: t for k in ('state', 'force', *c.camera_keys)}, action_time=t,
                         action_source='synthetic_fixture', measured_state=inj.physical(q),
                         finger_contact_n=[.5, .5, .4, .4])
            s.save('success'); s.finish()
            report = export_session(root, out, 'micromani/test_v4')
            self.assertEqual(report['frames'], 2)
            d = LeRobotDataset('micromani/test_v4', root=out, return_uint8=True)
            self.assertEqual(tuple(d[0]['observation.images.micro'].shape), (3, 720, 1280))
            self.assertEqual(tuple(d[0]['observation.images.micro_roi'].shape), (3, 768, 768))
            self.assertIn('observation.grip_force', d.features)
            np.testing.assert_allclose(np.asarray(d[0]['observation.state']), c.to_dataset(q), rtol=1e-6)
            side = json.loads((out / 'provenance/episode_000000.jsonl').read_text().splitlines()[0])
            self.assertIn('measured_state', side)
            info = json.loads((out / 'meta/micromani_info.json').read_text())
            self.assertEqual(info['episodes'][0]['errorInjection']['seed'], 0)


if __name__ == '__main__':
    unittest.main()
