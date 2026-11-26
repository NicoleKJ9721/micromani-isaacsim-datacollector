"""Simulation-clock recording for the square-peg trials at KZ."""
import hashlib
import io
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from PIL import Image

from micromani_episode import EpisodeSession
from micromani_error_injection import DelayLine, ErrorInjector
from micromani_record_session import synchronize_cameras
from micromani_wrist_filter import WristLowpass


def encode_camera_png(rgb):
    output = io.BytesIO()
    Image.fromarray(rgb).save(output, format='PNG', compress_level=1)
    return output.getvalue()


class SquareScenePoses:
    """World transforms in PhysX order for replay of a square-task frame."""
    def __init__(self, articulation, stock):
        self.articulation = articulation
        self.stock = stock
        self.paths = list(articulation.link_paths[0]) + list(stock.prim_paths)

    def read(self):
        links = self.articulation.get_link_transforms()[0]
        return np.concatenate((links, self.stock.get_transforms())).tolist()


class SquareRecording:
    def __init__(self, root, stage_path, contract, task, errors, seed, randomization, physics_hz=960, *, scene_poses=None):
        self.contract = contract
        path = Path(stage_path).resolve()
        self.session = EpisodeSession(root, contract, fps=30, task=task,
                                      stage={'path':str(path), 'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
        self.errors = ErrorInjector(errors, seed)
        params = self.errors.sampled()
        params['grasp_pose_offset_applied'] = True
        params['rotary_repeatability_profile'] = 'stroke_fraction_before_command_delay'
        self.scene_poses = scene_poses
        metadata = {'errorInjection':params, 'randomization':randomization}
        if scene_poses is not None:
            metadata['scenePoseLayout'] = {'paths':scene_poses.paths, 'frame':'world', 'positionUnit':'m',
                                           'fields':['x','y','z','qx','qy','qz','qw']}
        self.session.start(extra=metadata)
        self.directory = self.session.root / self.session.active['directory']
        self.truth = (self.directory/'expert.jsonl').open('x')
        self._encoders = ThreadPoolExecutor(max_workers=3)
        self._pending_frame = None
        self.delay = DelayLine(self.errors.latency_frames * (physics_hz//30))
        self.step_index = 0
        self.applied = None
        self._drive_target = None
        self.wrist = WristLowpass(contract.metadata()['forceModel']['lowpass']['cutoffHz'])

    def drive(self, command, stroke_fraction=1.):
        if self.applied is None:
            self.applied = list(command)
        if self._drive_target is None:
            self._drive_target = self.errors.physical(self.applied, 0.)
        # Queue the nominal and physical values together so a later target cannot alter an older command.
        physical = self.errors.physical(command, stroke_fraction)
        self.delay.push(self.step_index, (list(command), physical))
        for due in self.delay.due(self.step_index):
            self.applied, self._drive_target = due
        self.step_index += 1
        return self._drive_target

    def append(self, world, cameras, measured, next_action, readings, privileged):
        self.capture(world, cameras, measured, next_action, readings, privileged)
        self.flush_frame()

    def capture(self, world, cameras, measured, next_action, readings, privileged):
        """Copy one exposure and its sensor readings before the next physics step."""
        self.flush_frame()
        stamp = float(world.current_time)
        samples = synchronize_cameras(world, cameras, shapes=self.contract.camera_shapes)
        times = dict(state=stamp, force=stamp)
        for name, (rgb, source_time) in samples.items():
            if not rgb.any():
                raise ValueError(f'black frame from {name} at simulation time {source_time:.6f} s')
            times[name] = source_time
        if self.scene_poses is not None:
            privileged = dict(privileged, scene_poses=self.scene_poses.read())
        index = self.session.frame_count
        expert = json.dumps(dict(frame_index=index, sim_time_s=stamp, **privileged), allow_nan=False)
        state = list(self.applied)
        for jaw in (6, 13):
            state[jaw] = measured[jaw]
        row = dict(sim_time=stamp, state=self.errors.quantize_gripper(state), action=list(next_action),
                   force=list(self.wrist.values), measured_state=list(measured), source_times=times,
                   action_time=stamp, action_source='square_peg_expert', finger_contact_n=list(readings))
        images = {name: self._encoders.submit(encode_camera_png, rgb.copy())
                  for name, (rgb, _) in samples.items()}
        self._pending_frame = row, expert, images
        return index

    def flush_frame(self):
        """Commit the previous exposure in order after all five encoders succeed."""
        if self._pending_frame is None:
            return
        row, expert, images = self._pending_frame
        self._pending_frame = None
        self.session.append(**row, images={name: job.result() for name, job in images.items()})
        self.truth.write(expert + '\n')

    def finish_trial(self, quality, *, formal):
        passed = quality['passed']
        quality['trial_kind'] = 'formal_collection' if formal else 'recording_commissioning'
        quality['counted_as_accepted_demonstration'] = bool(formal and passed)
        self.finish(passed if formal or not passed else None, quality)

    def finish(self, passed, quality):
        self.flush_frame()
        self._encoders.shutdown(wait=True)
        self.truth.close()
        self.session.active['quality'] = quality
        self.session.save('unlabeled' if passed is None else 'success' if passed else 'failure')
        self.session.finish()

    def interrupt(self, exception):
        self._pending_frame = None
        self._encoders.shutdown(wait=True, cancel_futures=True)
        self.truth.close()
        self.session.interrupt(exception)
