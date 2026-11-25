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
        self.assertAlmostEqual(g['microscope']['focal_length_mm'], 100 * 6.144 / 18, places=6)
        self.assertAlmostEqual(g['object_pixel_um'], 18000 / 3840, places=6)
        self.assertEqual(g['microscope']['resolution'], (1280, 720))
        self.assertEqual(g['microscope_roi']['resolution'], (768, 768))
        self.assertAlmostEqual(g['microscope_roi']['horizontal_aperture_mm'], 768 * 0.0016)
        self.assertEqual(g['microscope_roi']['horizontal_aperture_offset_mm'], 0.)
        d = [e - t for e, t in zip(g['microscope']['eye'], g['microscope']['target'])]
        self.assertAlmostEqual(math.dist(g['microscope']['eye'], g['microscope']['target']), .100)
        self.assertAlmostEqual(math.degrees(math.atan2(d[2], math.hypot(d[0], d[1]))), 60.)
        self.assertAlmostEqual(math.degrees(math.atan2(d[1], d[0])), 105.)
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


class WristFilterTests(unittest.TestCase):
    def test_step_is_independent_of_physics_substep(self):
        from micromani_wrist_filter import WristLowpass
        for hz in (240, 960):
            filt = WristLowpass(10)
            filt.update([0.] * 12, 1 / hz)
            for _ in range(hz // 30):
                out = filt.update([1.] * 6 + [-2.] * 6, 1 / hz)
            gain = 1 - math.exp(-2 * math.pi * 10 / 30)
            np.testing.assert_allclose(out, [gain] * 6 + [-2 * gain] * 6)

    def test_history_and_legacy_round_trip(self):
        from micromani_wrist_filter import WristLowpass
        filt = WristLowpass(10)
        self.assertEqual(filt.update([2.] * 12, 1/240), [2.] * 12)
        legacy = SimContract(config(), microscope=load_micro())
        current = SimContract(config(), microscope=load_micro(), wrist_lowpass=True)
        for contract, enabled in ((legacy, False), (current, True)):
            meta = contract.metadata()
            self.assertEqual('lowpass' in meta['forceModel'], enabled)
            self.assertEqual(SimContract.from_metadata(meta).wrist_lowpass, enabled)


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


class PocketPlacementTests(unittest.TestCase):
    def test_envelopes_fit_and_reproduce(self):
        import random
        from micromani_tray_reset import sample_offset
        for shape, width, pocket in [('round', 2.71, 2.9), ('square', 6., 6.2)]:
            for seed in range(64):
                args = shape, width, pocket, .3, 2.
                actual = sample_offset(random.Random(seed), *args)
                self.assertEqual(actual, sample_offset(random.Random(seed), *args))
                x, y, angle = actual
                self.assertLessEqual(math.hypot(x, y), .3)
                self.assertLessEqual(abs(angle), 2.)
                if shape == 'round':
                    self.assertLess(math.hypot(x, y) + width / 2, pocket / 2)
                else:
                    yaw = math.radians(angle)
                    extent = width * (abs(math.sin(yaw)) + abs(math.cos(yaw))) / 2
                    self.assertLess(max(abs(x), abs(y)) + extent, pocket / 2)


    def test_rejected_stock_is_reseated_and_checked_again(self):
        from unittest.mock import Mock
        from micromani_tray_reset import TrayReset
        tray = TrayReset.__new__(TrayReset)
        tray.nominal = [[0,0,0]]
        rotation = Mock()
        rotation.GetQuat.return_value.GetReal.return_value = 1.
        rotation.GetQuat.return_value.GetImaginary.return_value = [0.,0.,0.]
        tray.rotations = [rotation]
        tray._place = Mock()
        initial = {'path':'part', 'ok':False}
        tray.check_settled = Mock(side_effect=[[initial], [{'path':'part','ok':True}]])
        settle = Mock()
        placement = {'offsets':{'part':[.01,0.,1.]}, 'centered_after_settling':{}}
        tray.verify(placement, settle)
        settle.assert_called_once()
        tray._place.assert_called_once_with(0, [0,0,0], [1.,0.,0.,0.])
        self.assertEqual(placement['offsets']['part'], [0.,0.,0.])
        self.assertEqual(placement['centered_after_settling']['part']['sampled_offset'], [.01,0.,1.])
        self.assertEqual(placement['settled_pockets'], 1)
        self.assertEqual(placement['failed_pockets'], [])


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
