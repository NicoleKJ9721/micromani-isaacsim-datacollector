import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'isaacsim_tools'))
from micromani_error_injection import load_config as errors
from micromani_lerobot_schema import DEFAULT_HOME_ACTION
from micromani_microscope import load_config as microscope
from micromani_sim_contract import SimContract
from micromani_square_recording import SquareRecording
from test_sim_recording import config


class SquareRecordingTests(unittest.TestCase):
    def test_parallel_camera_encoding_preserves_bytes_and_commits_only_complete_frames(self):
        import io
        import threading
        from PIL import Image

        with tempfile.TemporaryDirectory() as temp:
            contract = SimContract(config(), microscope=microscope(), wrist_lowpass=True)
            job = SquareRecording(Path(temp)/'raw', Path(__file__), contract, 'square', errors(), 30001, {})
            home = list(DEFAULT_HOME_ACTION)
            job.applied = home
            job.wrist.update([0.]*12, 1/960)
            samples = {}
            expected = {}
            for i, name in enumerate(contract.camera_keys, start=1):
                pixels = np.full(contract.camera_shapes[name], i, dtype=np.uint8)
                samples[name] = (pixels, 1.)
                stream = io.BytesIO()
                Image.fromarray(pixels).save(stream, format='PNG', compress_level=1)
                expected[name] = stream.getvalue()

            pair = threading.Barrier(2, timeout=5)
            original = Image.Image.save
            def simultaneous_save(image, *args, **kwargs):
                if image.getpixel((0, 0))[0] in (1, 2):
                    pair.wait()
                return original(image, *args, **kwargs)

            with patch('micromani_square_recording.synchronize_cameras', return_value=samples):
                try:
                    with patch.object(Image.Image, 'save', side_effect=OSError('encoder error')):
                        with self.assertRaisesRegex(OSError, 'encoder error'):
                            job.append(SimpleNamespace(current_time=1.), {}, home, home, [0.]*4, {})
                    self.assertEqual(job.session.frame_count, 0)
                    self.assertFalse(any(job.directory.rglob('*.png')))
                    with patch.object(Image.Image, 'save', simultaneous_save):
                        job.append(SimpleNamespace(current_time=1.), {}, home, home, [0.]*4, {})
                    row = json.loads((job.directory/'frames.jsonl').read_text())
                    self.assertEqual(row['frame_index'], 0)
                    self.assertEqual(row['source_times'], dict.fromkeys(['state', 'force', *samples], 1.))
                    for name, path in row['images'].items():
                        self.assertEqual((job.directory/path).read_bytes(), expected[name])
                finally:
                    job.interrupt('end of test')

    def test_deferred_frame_owns_sensor_buffers_and_flushes_before_finish(self):
        import threading
        from PIL import Image
        from micromani_square_recording import encode_camera_png

        with tempfile.TemporaryDirectory() as tmp:
            contract = SimContract(config(), microscope=microscope(), wrist_lowpass=True)
            job = SquareRecording(Path(tmp)/'raw', Path(__file__), contract, 'square', errors(), 30000, {})
            q = list(DEFAULT_HOME_ACTION)
            job.applied = q.copy()
            job.wrist.update([1.] * 12, 1/480)
            pixels = {k: (np.full(shape, 37, np.uint8), 1.) for k, shape in contract.camera_shapes.items()}
            run = threading.Event()
            def delayed(source):
                if not run.wait(3):
                    raise TimeoutError('physics thread blocked by PNG encoder')
                return encode_camera_png(source)
            try:
                with patch('micromani_square_recording.synchronize_cameras', return_value=pixels), \
                        patch('micromani_square_recording.encode_camera_png', delayed):
                    index = job.capture(SimpleNamespace(current_time=1.), {}, q, q, [0.] * 4, {'phase':'carry'})
                    self.assertEqual(index, 0)
                    self.assertFalse((job.directory/'frames.jsonl').exists())
                    for rgb, _ in pixels.values():
                        rgb[:] = 192
                    job.wrist.values[:] = [9.] * 12
                    q[0] += .001
                    run.set()
                    job.finish(None, {})
                row = json.loads((job.directory/'frames.jsonl').read_text())
                self.assertEqual(row['action'], list(DEFAULT_HOME_ACTION))
                self.assertEqual(row['observation_force_torque'], [1.] * 12)
                for rel in row['images'].values():
                    with Image.open(job.directory/rel) as img:
                        self.assertEqual(img.getpixel((0, 0)), (37, 37, 37))
            finally:
                run.set()
                if job.session.active:
                    job.interrupt('test cleanup')

    def test_pre_record_physics_includes_a_transient_between_camera_frames(self):
        from micromani_record_square_trial import advance_square_physics
        from unittest.mock import Mock

        world=Mock()
        world.tick=0
        def advance(*,render):
            self.assertFalse(render)
            world.tick+=1
        world.step.side_effect=advance
        quat=np.array([[1.,0.,0.,0.]])
        def view(index):
            def measured():
                # At time step 4 the peg crosses the support surface, then recovers.
                z=-1.e-6 if index==0 and world.tick==4 else 3.e-6
                return np.array([[float(index),float(world.tick),z]]),quat
            return SimpleNamespace(get_world_poses=measured)
        bodies=[view(i) for i in range(4)]
        pending=[];counts=[];hits=[]
        def flush():
            poses=np.asarray(pending)
            counts.append(len(poses))
            hits.extend(poses[poses[:,0,2]<0,0,1].tolist())
            np.testing.assert_array_equal(poses[0,:,0],np.arange(4))
            pending.clear()
        for _ in range(37):
            advance_square_physics(world,bodies,pending,flush)
        flush()
        self.assertEqual(counts,[32,5])
        self.assertEqual(hits,[4])

    def test_replay_pose_layout_matches_native_link_and_stock_order(self):
        from micromani_square_recording import SquareScenePoses

        # PhysX view order need not match USD traversal or alphabetical order.
        robot=np.array([[[.1,0.,0.,0.,0.,0.,1.],[.2,0.,0.,0.,0.,0.,1.]]],np.float32)
        stock=np.array([[0.,.3,0.,0.,0.,0.,1.]],np.float32)
        scene=SquareScenePoses(SimpleNamespace(link_paths=[['/wrist','/base']],get_link_transforms=lambda:robot),
                               SimpleNamespace(prim_paths=['/pin'],get_transforms=lambda:stock))
        self.assertEqual(scene.paths,['/wrist','/base','/pin'])
        snapshot=scene.read()
        robot[0,0,0]=0.
        self.assertAlmostEqual(snapshot[0][0],.1)
        np.testing.assert_array_equal(snapshot[1:],np.concatenate((robot[0,1:],stock)))

    def test_delay_and_privileged_pose_separation(self):
        with tempfile.TemporaryDirectory() as temp:
            dest=Path(temp)/'raw'
            contract=SimContract(config(),microscope=microscope(),wrist_lowpass=True)
            pose=[[.1,0.,0.,0.,0.,0.,1.]]
            scene=SimpleNamespace(paths=['/pin'],read=lambda:pose)
            job=SquareRecording(dest,Path(__file__),contract,'square pin',errors(),30001,{'slot':2},scene_poses=scene)
            initial=list(DEFAULT_HOME_ACTION)
            later=initial.copy()
            later[0]+=.001
            job.applied=initial
            job.errors.on_target(later)
            for _ in range(64):
                job.drive(later)
                self.assertEqual(job.applied,initial)
            job.drive(later)
            self.assertEqual(job.applied,later)
            job.wrist.update([0.]*12,1/960)
            images={key:(np.zeros(contract.camera_shapes[key],np.uint8),1.) for key in contract.camera_keys}
            for rgb,_ in images.values():
                rgb[0,0]=255
            bad='microscope_roi'
            images[bad][0][0,0]=0
            with patch('micromani_square_recording.synchronize_cameras',return_value=images):
                with self.assertRaisesRegex(ValueError,'black frame.*microscope_roi'):
                    job.append(SimpleNamespace(current_time=1.),{},initial,later,[0.]*4,{})
            self.assertEqual(job.session.frame_count,0)
            images[bad][0][0,0]=255
            with patch('micromani_square_recording.synchronize_cameras',return_value=images):
                job.append(SimpleNamespace(current_time=1.),{},initial,later,[0.]*4,{'peg_pose_m':np.eye(4).tolist()})
            job.finish(None,{'trial_kind':'sensor_check'})
            folder=dest/'episode_000000'
            row=json.loads((folder/'frames.jsonl').read_text())
            self.assertEqual(len(row['images']),5)
            self.assertNotIn('peg_pose_m',row)
            self.assertNotIn('scene_poses',row)
            self.assertEqual(json.loads((folder/'expert.jsonl').read_text())['scene_poses'],pose)
            self.assertEqual(json.loads((dest/'session.json').read_text())['episodes'][0]['scenePoseLayout']['paths'],['/pin'])
            self.assertIn('peg_pose_m',json.loads((folder/'expert.jsonl').read_text()))
            self.assertEqual(json.loads((dest/'session.json').read_text())['episodes'][0]['outcome'],'unlabeled')


class SquareClockTests(unittest.TestCase):
    def test_latency_stays_two_camera_frames_at_1920hz(self):
        with tempfile.TemporaryDirectory() as temp:
            contract=SimContract(config(),microscope=microscope(),wrist_lowpass=True)
            job=SquareRecording(Path(temp)/'raw',Path(__file__),contract,'square',errors(),30001,{},
                                physics_hz=1920)
            start=list(DEFAULT_HOME_ACTION); later=start.copy();later[0]+=.0001
            job.applied=start
            try:
                for _ in range(128):
                    job.drive(later)
                    self.assertEqual(job.applied,start)
                job.drive(later)
                self.assertEqual(job.applied,later)
            finally:
                job.interrupt('clock test')

    def test_new_rotary_error_cannot_reach_the_drive_before_its_command(self):
        with tempfile.TemporaryDirectory() as temp:
            job=SquareRecording(Path(temp)/'raw',Path(__file__),
                                SimContract(config(),microscope=microscope(),wrist_lowpass=True),
                                'square',errors(),30001,{},physics_hz=1920)
            home=list(DEFAULT_HOME_ACTION)
            target=home.copy()
            target[3]+=.02
            try:
                job.errors.on_target(home)
                for _ in range(129):
                    job.drive(home)
                job.errors.on_target(target)
                for _ in range(128):
                    self.assertEqual(job.drive(target)[3],home[3])
                self.assertAlmostEqual(job.drive(target)[3],target[3]+job.errors.rotary[3])
            finally:
                job.interrupt('rotary timing test')

    def test_rotary_error_follows_the_stroke_and_is_continuous_at_retarget(self):
        with tempfile.TemporaryDirectory() as temp:
            cfg={**errors(),'action_latency_frames':0}
            job=SquareRecording(Path(temp)/'raw',Path(__file__),
                                SimContract(config(),microscope=microscope(),wrist_lowpass=True),
                                'square',cfg,30001,{})
            home=np.array(DEFAULT_HOME_ACTION);target=home.copy();target[3]+=.02
            mid=(home+target)/2
            try:
                job.errors.on_target(home)
                job.drive(home)
                job.errors.on_target(target)
                first=job.errors.rotary[3]
                self.assertNotEqual(first,0.)
                self.assertAlmostEqual(job.drive(home,0.)[3],home[3])
                driven_mid=job.drive(mid,.5)[3]
                self.assertAlmostEqual(driven_mid,mid[3]+first/2)
                job.errors.on_target(home)
                self.assertAlmostEqual(job.drive(mid,0.)[3],driven_mid)
                self.assertAlmostEqual(job.drive(home,1.)[3],home[3]+job.errors.rotary[3])
            finally:
                job.interrupt('rotary profile test')

    def test_only_requested_formal_success_counts_and_failed_attempts_stay_saved(self):
        from unittest.mock import Mock
        for formal,passed,outcome,accepted in (
                (False,True,None,False),(False,False,False,False),
                (True,True,True,True),(True,False,False,False)):
            with self.subTest(formal=formal,passed=passed):
                job=SquareRecording.__new__(SquareRecording)
                job.finish=Mock()
                quality={'passed':passed,'fail_reasons':[] if passed else ['lost grip']}
                job.finish_trial(quality,formal=formal)
                job.finish.assert_called_once_with(outcome,quality)
                self.assertEqual(quality['counted_as_accepted_demonstration'],accepted)
                self.assertEqual(quality['trial_kind'],'formal_collection' if formal else 'recording_commissioning')
