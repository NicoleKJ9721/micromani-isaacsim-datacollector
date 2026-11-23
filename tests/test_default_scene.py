import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

class DefaultSceneTests(unittest.TestCase):
    def resolve_scene(self, override=None):
        env = os.environ.copy()
        env.pop('MICROMANI_STAGE', None)
        env['PYTHONPATH'] = str(ROOT / 'isaacsim_tools')
        if override is not None:
            env['MICROMANI_STAGE'] = override
        return subprocess.check_output(
            [sys.executable, '-c', 'from micromani_lerobot_schema import STAGE_PATH; print(STAGE_PATH)'],
            cwd='/', env=env, text=True).strip()

    def test_project_default_is_wlt(self):
        self.assertEqual(self.resolve_scene(), str(ROOT / 'outputs/wlt_tray_20261123/layout.usda'))

    def test_explicit_stage_has_priority(self):
        self.assertEqual(self.resolve_scene('/tmp/fixture.usda'), '/tmp/fixture.usda')

    def test_published_scene_resolves_from_checkout(self):
        try:
            from pxr import UsdUtils
        except ImportError:
            self.skipTest('requires the OpenUSD Python bindings')
        layers, assets, missing = UsdUtils.ComputeAllDependencies(self.resolve_scene())
        # OmniPBR is supplied by Isaac Sim and may be outside standalone USD's search path.
        self.assertEqual(set(missing) - {'OmniPBR.mdl'}, set())
        for layer in layers:
            self.assertTrue(Path(layer.realPath).is_relative_to(ROOT), layer.identifier)
        for asset in map(Path, assets):
            if asset.name != 'OmniPBR.mdl':
                self.assertTrue(asset.is_relative_to(ROOT) and asset.is_file(), str(asset))
