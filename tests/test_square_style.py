import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_randomization import operator_style


class SquareStyleTests(unittest.TestCase):
    def test_seeded_choices_stay_inside_operator_ranges(self):
        first = operator_style(30001)
        self.assertEqual(first, operator_style(30001))
        self.assertNotEqual(first, operator_style(30002))
        styles = [operator_style(i) for i in range(30000,30200)]
        self.assertTrue(any(s['micro_adjustments'] for s in styles))
        self.assertTrue(any(not s['pauses_s'] for s in styles))
        for s in styles:
            self.assertLessEqual(len(s['pauses_s']),4)
            self.assertLessEqual(len(s['micro_adjustments']),2)
            for sec in s['pauses_s'].values():
                self.assertTrue(.3 <= sec <= 1.5)
            for action in s['micro_adjustments'].values():
                self.assertTrue(20 <= abs(action['dy_um']) <= 100)
                self.assertTrue(.5 <= action['duration_s'] <= 1.)
            self.assertLessEqual(max(map(abs,s['carry_midpoint_offset_mm'])),1.)


    def test_light_stream_is_reproducible_and_separate_from_stock_yaw(self):
        import random
        try:
            from pxr import Usd, UsdLux
        except ImportError:
            self.skipTest('requires OpenUSD')
        from micromani_square_randomization import lights
        from micromani_tray_reset import sample_offset

        def sample(seed):
            stage = Usd.Stage.CreateInMemory()
            key = UsdLux.DistantLight.Define(stage, '/Key')
            key.CreateIntensityAttr(100.)
            settings = lights(stage, seed)['/Key']
            self.assertAlmostEqual(key.GetIntensityAttr().Get(), 100*settings['gain'], places=4)
            self.assertAlmostEqual(key.GetColorTemperatureAttr().Get(), settings['kelvin'], places=2)
            return settings

        self.assertEqual(sample(30000), sample(30000))
        for seed in (30000, 30001, 30002):
            width = (3.95, 3.98, 3.99)[seed-30000]
            _, _, yaw = sample_offset(random.Random(seed), 'square', width, 4.2, .3, 1.)
            # Formerly the same first draw set both yaw and gain: yaw = 4*(gain - 1).
            self.assertNotAlmostEqual(yaw, 4*(sample(seed)['gain']-1.))

    def test_drive_errors_are_independent_of_the_initial_stock_yaw(self):
        import json
        import random
        from micromani_error_injection import ErrorInjector, load_config
        from micromani_square_randomization import square_drive_error_seed
        from micromani_tray_reset import sample_offset

        schedule = Path(__file__).resolve().parents[1]/'config/square_collection_schedule.json'
        seeds = set()
        bias_signs = [set(), set()]
        cfg = load_config()
        for row in json.loads(schedule.read_text())['rows']:
            if row['task'] != 'T3':
                continue
            seed = row['seed']
            width = (3.95, 3.98, 3.99)[row['tier']-1]
            yaw = sample_offset(random.Random(seed), 'square', width, 4.2, .3, 1.)[2]
            error_seed = square_drive_error_seed(seed)
            self.assertEqual(error_seed, square_drive_error_seed(seed))
            seeds.add(error_seed)
            if yaw < 0:
                error = ErrorInjector(cfg, error_seed)
                bias_signs[int(yaw >= -.5)].add(error.bias[0] > 0)
        self.assertEqual(len(seeds), 200)
        self.assertEqual(bias_signs, [{False, True}, {False, True}])
