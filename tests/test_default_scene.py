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
