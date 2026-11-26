"""Independently render selected measured square-trial frames for comparison with their five original images."""
import argparse
import hashlib
import json
from pathlib import Path
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation


class SquarePoseReplay:
    def __init__(self, stage, paths):
        from pxr import UsdGeom
        if stage.GetEditTarget().GetLayer() != stage.GetSessionLayer():
            raise ValueError('render replay requires the session layer')
        cache = UsdGeom.XformCache()
        self.ops = []
        for path in paths:
            prim = stage.GetPrimAtPath(path)
            xf = UsdGeom.Xformable(prim)
            parent_inverse = cache.GetParentToWorldTransform(prim).GetInverse()
            self.ops.append((xf.MakeMatrixXform(), parent_inverse))

    def apply(self, poses):
        from pxr import Gf, Sdf
        rows = np.asarray(poses,dtype=float)
        if rows.shape != (len(self.ops),7) or not np.isfinite(rows).all():
            raise ValueError('invalid saved square-scene poses')
        matrices = np.repeat(np.eye(4)[None],len(rows),axis=0)
        matrices[:,:3,:3] = Rotation.from_quat(rows[:,3:]).as_matrix()
        matrices[:,:3,3] = rows[:,:3]
        with Sdf.ChangeBlock():
            for (op,parent_inverse), matrix in zip(self.ops,matrices):
                # A float USD orientation op can discard small rotations near identity.
                op.Set(Gf.Matrix4d(matrix.T.tolist()) * parent_inverse)


def selected_rows(path, indices):
    result = {}
    with path.open('rb') as f:
        for line in f:
            if not line.endswith(b'\n'):
                break
            row = json.loads(line)
            index = row['frame_index']
            if index in indices:
                result[index] = row
            if index >= max(indices):
                break
    if set(result) != indices:
        raise ValueError(f'missing requested frames in {path}')
    return result


def render(raw, indices, output):
    from PIL import Image
    from micromani_sim_contract import SimContract
    from micromani_lerobot_schema import CAMERA_SPECS
    from micromani_microscope import apply_to_stage
    from micromani_square_randomization import lights
    meta = json.loads((raw/'session.json').read_text())
    episode, = meta['episodes']
    layout = episode.get('scenePoseLayout')
    if not layout or layout['fields'] != ['x','y','z','qx','qy','qz','qw'] or layout['frame'] != 'world' or layout['positionUnit'] != 'm':
        raise ValueError('this trial does not contain measured world poses for render replay')
    folder = raw/episode['directory']
    public = selected_rows(folder/'frames.jsonl',indices)
    expert = selected_rows(folder/'expert.jsonl',indices)
    stage_path = Path(meta['stage']['path'])
    if hashlib.sha256(stage_path.read_bytes()).hexdigest() != meta['stage']['sha256']:
        raise ValueError('square trial stage has changed')
    if output.exists():
        raise FileExistsError(output)
    contract = SimContract.from_metadata(meta['dataContract'])
    output.parent.mkdir(parents=True,exist_ok=True)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless':True,'renderer':'RaytracedLighting'})
    try:
        import carb
        import omni.replicator.core as rep
        import omni.usd
        for setting in ('/app/asyncRendering','/app/asyncRenderingLowLatency','/omni/replicator/asyncRendering'):
            carb.settings.get_settings().set(setting,False)
        ctx = omni.usd.get_context()
        if ctx.open_stage(str(stage_path)) is False:
            raise RuntimeError(f'could not open {stage_path}')
        for _ in range(50):
            app.update()
        stage = ctx.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        microscope = episode['dataContract']['microscope']['config']
        apply_to_stage(stage,microscope)
        rnd = episode['randomization']
        if lights(stage,rnd['seed']) != rnd['lights']:
            raise ValueError('replay lighting differs from the captured trial')
        camera_paths = {name:spec['prim_path'] for name,spec in CAMERA_SPECS.items()}
        camera_paths.update(microscope=microscope['prim_paths']['micro'],microscope_roi=microscope['prim_paths']['micro_roi'])
        replay = SquarePoseReplay(stage,layout['paths'])
        annotators = {}
        products = []
        for name,path in camera_paths.items():
            h,w,_ = contract.camera_shapes[name]
            rp = rep.create.render_product(path,(w,h))
            ann = rep.AnnotatorRegistry.get_annotator('rgb')
            ann.attach([rp])
            products.append(rp)
            annotators[name] = ann
        with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
            dest = Path(tmp)/'frames'
            dest.mkdir()
            report = {}
            for i in sorted(indices):
                row,truth = public[i],expert[i]
                if abs(row['simulation_time']-truth['sim_time_s'])>1e-6:
                    raise ValueError(f'unsynchronized exposure at frame {i}')
                replay.apply(truth['scene_poses'])
                rep.orchestrator.step(rt_subframes=8,delta_time=0.,pause_timeline=True)
                metrics = {}
                for name,ann in annotators.items():
                    rgb = np.asarray(ann.get_data())[...,:3]
                    with Image.open(folder/row['images'][name]) as original:
                        ref = np.asarray(original.convert('RGB'))
                    if rgb.shape != ref.shape or rgb.dtype != np.uint8 or not rgb.any():
                        raise ValueError(f'invalid replay image at {i} for {name}')
                    Image.fromarray(rgb).save(dest/f'{i:06d}_{name}.png')
                    diff = rgb.astype(np.float32)-ref
                    metrics[name] = {'rmse_8bit':float(np.sqrt(np.mean(diff*diff))), 'mean_abs_8bit':float(np.abs(diff).mean())}
                report[i] = {'simulation_time_s':row['simulation_time'],'phase':truth['phase'],'image_difference':metrics}
            (dest/'comparison.json').write_text(json.dumps(report,indent=2)+'\n')
            dest.rename(output)
    finally:
        app.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw',type=Path,help='square trial raw session directory')
    parser.add_argument('--frames',type=int,nargs='+',required=True)
    parser.add_argument('--out',type=Path,required=True)
    args = parser.parse_args()
    render(args.raw,set(args.frames),args.out)
