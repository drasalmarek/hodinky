"""Tests for the GUI checkbox to firmware sensor-mask mapping."""

import unittest

from controller_process.main import expected_sensor_selection_acks
from controller_testing.app import sensor_mask_from_checks


class SensorSelectionTests(unittest.TestCase):
    def test_bno_only_maps_to_mask_one_and_matching_ack(self) -> None:
        mask = sensor_mask_from_checks(True, False)
        self.assertEqual(mask, 1)
        self.assertEqual(
            expected_sensor_selection_acks(mask),
            {"BNO055 enabled", "BMI270 disabled"},
        )

    def test_bmi_only_maps_to_mask_two_and_matching_ack(self) -> None:
        mask = sensor_mask_from_checks(False, True)
        self.assertEqual(mask, 2)
        self.assertEqual(
            expected_sensor_selection_acks(mask),
            {"BNO055 disabled", "BMI270 enabled"},
        )

    def test_both_map_to_mask_three(self) -> None:
        self.assertEqual(sensor_mask_from_checks(True, True), 3)

    def test_no_selection_maps_to_zero_for_gui_validation(self) -> None:
        self.assertEqual(sensor_mask_from_checks(False, False), 0)


if __name__ == "__main__":
    unittest.main()
