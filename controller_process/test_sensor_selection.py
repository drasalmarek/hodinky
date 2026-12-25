"""Tests for the controller/firmware sensor-selection handshake."""

import unittest

from controller_process.main import (
    WatchController,
    expected_sensor_selection_acks,
    parse_sensor_selection_ack,
)


class SensorSelectionHandshakeTests(unittest.TestCase):
    @staticmethod
    def make_controller() -> WatchController:
        return WatchController(
            address="AA:BB:CC:DD:EE:FF",
            sensor_mask=1,
            device_id="test-watch",
            queue_capacity=10,
            scan_timeout=1,
            reconnect_min=1,
            reconnect_max=2,
        )

    @staticmethod
    def bmi_frame() -> bytes:
        return (
            b"\xA5\x5A\x02"
            + (1234).to_bytes(4, "little")
            + (100).to_bytes(2, "little", signed=True)
            + (200).to_bytes(2, "little", signed=True)
            + (300).to_bytes(2, "little", signed=True)
        )

    def test_mask_one_confirms_bno_only(self) -> None:
        self.assertEqual(
            expected_sensor_selection_acks(1),
            {"BNO055 enabled", "BMI270 disabled"},
        )

    def test_mask_two_confirms_bmi_only(self) -> None:
        self.assertEqual(
            expected_sensor_selection_acks(2),
            {"BNO055 disabled", "BMI270 enabled"},
        )

    def test_mask_three_confirms_both(self) -> None:
        self.assertEqual(
            expected_sensor_selection_acks(3),
            {"BNO055 enabled", "BMI270 enabled"},
        )

    def test_ack_parser_reads_firmware_responses(self) -> None:
        self.assertEqual(
            parse_sensor_selection_ack(b"BNO055 enabled\r\nBMI270 disabled\r\n"),
            {"BNO055 enabled", "BMI270 disabled"},
        )

    def test_ack_parser_ignores_initialization_messages(self) -> None:
        self.assertEqual(
            parse_sensor_selection_ack(b"Failed to initialize BMI270\r\n"),
            set(),
        )

    def test_rejects_empty_or_invalid_mask(self) -> None:
        for mask in (0, 4, -1):
            with self.subTest(mask=mask), self.assertRaises(ValueError):
                expected_sensor_selection_acks(mask)

    def test_controller_reports_unexpected_sensor_mask_without_hiding_frame(self) -> None:
        controller = self.make_controller()
        controller._on_notification(
            None, bytearray(b"BNO055 enabled\r\nBMI270 disabled\r\n")
        )
        controller._on_notification(None, bytearray(self.bmi_frame()))

        self.assertEqual(controller.sensor_mask_mismatches, 1)
        self.assertEqual(controller.health()["last_device_sensor_mask"], 2)
        self.assertEqual(len(controller.blocks), 1)
        self.assertIn("bmi270", controller.blocks[0])

    def test_discards_old_sensor_frames_until_new_mask_is_confirmed(self) -> None:
        controller = self.make_controller()
        controller._on_notification(None, bytearray(self.bmi_frame()))

        self.assertEqual(len(controller.blocks), 0)
        self.assertEqual(controller.health()["preselection_frames_discarded"], 1)

        controller._on_notification(
            None, bytearray(b"BNO055 enabled\r\nBMI270 disabled\r\n")
        )
        controller._on_notification(None, bytearray(self.bmi_frame()))
        self.assertEqual(len(controller.blocks), 1)
        self.assertEqual(controller.sensor_mask_mismatches, 1)


if __name__ == "__main__":
    unittest.main()
