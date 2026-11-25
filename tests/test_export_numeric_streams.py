import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_export_session import numeric_features
from micromani_lerobot_schema import DEFAULT_HOME_ACTION
from micromani_sim_contract import SimContract, V3_VERSION
from test_sim_recording import config


class ExportNumericTests(unittest.TestCase):
    def test_sensor_side_order_and_optional_gripper(self):
        calibration=config()
        calibration['operator_left_model_side']='right'
        contract=SimContract(calibration,version=V3_VERSION)
        row=dict(action=list(DEFAULT_HOME_ACTION),observation_state=list(DEFAULT_HOME_ACTION),
                 observation_force_torque=list(range(12)),observation_grip_force=[.041,.007])
        got=numeric_features(row,contract)
        np.testing.assert_array_equal(got['observation.force_left'],np.arange(6,12,dtype='float32'))
        np.testing.assert_array_equal(got['observation.force_right'],np.arange(6,dtype='float32'))
        np.testing.assert_array_equal(got['observation.grip_force'],np.array([.007,.041],dtype='float32'))
        del row['observation_grip_force']
        self.assertNotIn('observation.grip_force',numeric_features(row,contract))
