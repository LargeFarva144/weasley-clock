import json
import sys
import types
import unittest
from unittest.mock import MagicMock, patch

if "adafruit_servokit" not in sys.modules:
    _mock_servokit = types.ModuleType("adafruit_servokit")
    _mock_servokit.ServoKit = MagicMock
    sys.modules["adafruit_servokit"] = _mock_servokit

if "gpiozero" not in sys.modules:
    _mock_gpiozero = types.ModuleType("gpiozero")
    _mock_gpiozero.DigitalInputDevice = MagicMock
    sys.modules["gpiozero"] = _mock_gpiozero

from clock_engine.clock_manager import ClockManager
from clock_engine.main import CONFIG_PATH, on_message
from clock_engine.servo_control import ClockHandController
from ui import app as ui_app


class FakeServoChannel:
    def __init__(self):
        self._throttle = 0.0
        self.throttle_history = []

    @property
    def throttle(self):
        return self._throttle

    @throttle.setter
    def throttle(self, value):
        self._throttle = value
        self.throttle_history.append(value)


class FakeServoKit:
    def __init__(self, channels=16):
        self._channels = channels
        self.servo = [MagicMock() for _ in range(channels)]
        self.continuous_servo = [FakeServoChannel() for _ in range(channels)]


class TestGearReversedHandControl(unittest.TestCase):
    def test_hand_and_servo_angle_conversion(self):
        kit = FakeServoKit()
        with patch("clock_engine.servo_control.DigitalInputDevice", return_value=MagicMock()):
            controller = ClockHandController(kit, servo_channel=0, feedback_gpio_pin=4)

        self.assertAlmostEqual(controller.hand_to_servo_angle(0.0), 0.0, places=4)
        self.assertAlmostEqual(controller.hand_to_servo_angle(27.7), 332.3, places=4)
        self.assertAlmostEqual(controller.hand_to_servo_angle(90.0), 270.0, places=4)
        self.assertAlmostEqual(controller.hand_to_servo_angle(332.4), 27.6, places=4)

        controller.feedback.get_angle_degrees = MagicMock(return_value=270.0)
        self.assertEqual(controller.get_hand_angle_degrees(), 90.0)

        controller.feedback.get_angle_degrees = MagicMock(return_value=332.3)
        self.assertAlmostEqual(controller.get_hand_angle_degrees(), 27.7, places=4)

    def test_motor_position_control_drives_servo_in_opposite_direction(self):
        kit = FakeServoKit()
        with patch("clock_engine.servo_control.DigitalInputDevice", return_value=MagicMock()):
            controller = ClockHandController(kit, servo_channel=0, feedback_gpio_pin=4)

        # Servo starts at 0° (hand at 0°). Commanding hand to +30° requires servo -> 330° (-30°).
        servo_angle = 0.0

        def read_servo_angle():
            return servo_angle

        def advance_servo(_sleep):
            nonlocal servo_angle
            throttle = kit.continuous_servo[0].throttle
            # Positive throttle increases servo angle; negative throttle decreases it.
            if throttle > 0:
                servo_angle = (servo_angle + 15.0) % 360.0
            elif throttle < 0:
                servo_angle = (servo_angle - 15.0) % 360.0

        controller.feedback.get_angle_degrees = read_servo_angle
        with patch("clock_engine.servo_control.time.sleep", side_effect=advance_servo):
            controller.motor_position_control(30.0, tolerance_degrees=1.0, timeout_sec=5.0)

        # First non-zero throttle should be negative so servo decreases toward 330°.
        non_zero = [t for t in kit.continuous_servo[0].throttle_history if t != 0.0]
        self.assertTrue(non_zero)
        self.assertLess(non_zero[0], 0.0)
        self.assertEqual(servo_angle, 330.0)
        self.assertEqual(controller.get_hand_angle_degrees(), 30.0)
        self.assertEqual(kit.continuous_servo[0].throttle, 0.0)

    def test_clock_manager_get_current_angle_uses_hand_coordinates(self):
        kit = FakeServoKit()
        with patch("clock_engine.servo_control.DigitalInputDevice", return_value=MagicMock()):
            manager = ClockManager(kit=kit)
            manager.register_hand("hand_0", servo_channel=0, feedback_gpio_pin=4)

        manager.hands["hand_0"].feedback.get_angle_degrees = MagicMock(return_value=300.0)
        self.assertEqual(manager.get_current_angle("hand_0"), 60.0)
        manager.shutdown()

    def test_mqtt_on_message_keeps_config_face_angles_and_handles_wraparound(self):
        manager = MagicMock()
        manager.get_current_angle.return_value = 359.5
        userdata = {
            "manager": manager,
            "user_to_hand_id": {"cami": "hand_0"},
            "location_angles": {"dentist": 0.0, "home": 27.7},
            "hands_config": {
                "hand_0": {
                    "hand_id": "hand_0",
                    "name": "Camille",
                    "zero_offset": 0.0,
                    "angle_offset": 0.5,
                }
            },
        }
        msg = MagicMock()
        msg.topic = "weasley_clock/hand/cami/set_location"
        msg.payload = b"dentist"

        # Target is 0.5°, current is 359.5° (1.0° apart across 0/360) -> should skip move.
        on_message(None, userdata, msg)
        manager.set_hand_angle.assert_not_called()

        msg.payload = b"home"
        on_message(None, userdata, msg)
        manager.set_hand_angle.assert_called_once_with("hand_0", 28.2)


class TestUIDebugPositions(unittest.TestCase):
    def setUp(self):
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            self.config = json.load(f)

        self.mock_manager = MagicMock()
        self.mock_manager.hands = {h["hand_id"]: MagicMock() for h in self.config["hands"]}
        self.mock_manager.servos = {6: MagicMock()}
        self.mock_manager.get_servo_angle.return_value = 0.0

        ui_app.clock_manager = self.mock_manager
        ui_app.app_context = {"sg90_channel": 6}
        ui_app.clock_state["last_hand_id"] = None
        ui_app.clock_state["last_target_angle"] = None
        self.client = ui_app.app.test_client()

    def tearDown(self):
        ui_app.clock_manager = None
        ui_app.app_context = None

    def test_index_renders_position_debugger_and_locations_endpoint(self):
        page_resp = self.client.get("/")
        self.assertEqual(page_resp.status_code, 200)
        html = page_resp.get_data(as_text=True)
        self.assertIn("Clock Face Position Debugger", html)
        self.assertIn("All Hands (Together)", html)
        for loc in self.config["locations"]:
            self.assertIn(f'data-location="{loc}"', html)

        loc_resp = self.client.get("/api/locations")
        self.assertEqual(loc_resp.status_code, 200)
        payload = loc_resp.get_json()
        self.assertTrue(payload["ok"])
        self.assertEqual(payload["locations"], self.config["locations"])

    def test_debug_move_single_hand_to_location(self):
        resp = self.client.post(
            "/api/debug/location",
            json={"hand_id": "hand_0", "location": "home"},
        )
        self.assertEqual(resp.status_code, 200)
        data = resp.get_json()
        self.assertTrue(data["ok"])
        # hand_0: home (27.7) + zero_offset (90.0) + angle_offset (2.3) = 120.0
        self.assertEqual(data["moved"][0]["target_angle"], 120.0)
        self.mock_manager.set_hand_angle.assert_called_once_with(
            "hand_0", 120.0, override_pending=True
        )

        self.mock_manager.set_hand_angle.reset_mock()
        resp_no_overlap = self.client.post(
            "/api/debug/location",
            json={"hand_id": "hand_0", "location": "home", "include_overlap": False},
        )
        self.assertEqual(resp_no_overlap.status_code, 200)
        self.assertEqual(resp_no_overlap.get_json()["moved"][0]["target_angle"], 117.7)
        self.mock_manager.set_hand_angle.assert_called_once_with(
            "hand_0", 117.7, override_pending=True
        )

    def test_debug_move_all_hands_to_single_location(self):
        resp = self.client.post(
            "/api/debug/location",
            json={"hand_id": "all", "location": "school"},
        )
        self.assertEqual(resp.status_code, 200)
        data = resp.get_json()
        self.assertTrue(data["ok"])
        self.assertEqual(len(data["moved"]), len(self.config["hands"]))
        self.assertEqual(data["state"]["last_hand_id"], "all")
        self.assertEqual(data["state"]["last_target_angle"], 55.4)

        expected_calls = []
        base = self.config["locations"]["school"]
        for hand in self.config["hands"]:
            expected_angle = round(
                (base + hand["zero_offset"] + hand["angle_offset"]) % 360.0, 2
            )
            expected_calls.append((hand["hand_id"], expected_angle))

        actual_calls = [
            (call.args[0], call.args[1])
            for call in self.mock_manager.set_hand_angle.call_args_list
        ]
        self.assertEqual(actual_calls, expected_calls)

    def test_debug_location_validation_errors(self):
        self.assertEqual(
            self.client.post("/api/debug/location", json={"hand_id": "all"}).status_code,
            400,
        )
        self.assertEqual(
            self.client.post("/api/debug/location", json={"location": "home"}).status_code,
            400,
        )
        self.assertEqual(
            self.client.post(
                "/api/debug/location",
                json={"hand_id": "all", "location": "azkaban"},
            ).status_code,
            404,
        )
        self.assertEqual(
            self.client.post(
                "/api/debug/location",
                json={"hand_id": "hand_99", "location": "home"},
            ).status_code,
            404,
        )
        self.assertEqual(
            self.client.post(
                "/api/debug/location",
                json={"hand_id": "all", "location": "home", "include_overlap": "yes"},
            ).status_code,
            400,
        )

        ui_app.clock_manager = None
        self.assertEqual(
            self.client.post(
                "/api/debug/location",
                json={"hand_id": "all", "location": "home"},
            ).status_code,
            503,
        )


if __name__ == "__main__":
    unittest.main()
