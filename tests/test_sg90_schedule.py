from datetime import datetime
import sys
import time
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
from clock_engine.main import (
    SG90Scheduler,
    build_clock_system,
    get_sg90_target_angle,
    seconds_until_next_sg90_transition,
    start_clock_background,
    stop_clock_background,
)
from ui import app as ui_app


class FakeServo:
    def __init__(self):
        self.actuation_range = 180.0
        self.angle = None
        self.pulse_range = None

    def set_pulse_width_range(self, min_pulse, max_pulse):
        self.pulse_range = (min_pulse, max_pulse)


class FakeServoKit:
    def __init__(self, channels=16):
        self._channels = channels
        self.servo = [FakeServo() for _ in range(channels)]
        self.continuous_servo = [MagicMock() for _ in range(channels)]


class TestSG90Schedule(unittest.TestCase):
    def test_target_angle_between_6am_and_6pm_is_zero(self):
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 13, 6, 0, 0)), 0.0)
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 13, 12, 30, 0)), 0.0)
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 13, 17, 59, 59)), 0.0)

    def test_target_angle_between_6pm_and_6am_is_180(self):
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 13, 18, 0, 0)), 180.0)
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 13, 23, 59, 59)), 180.0)
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 14, 0, 0, 0)), 180.0)
        self.assertEqual(get_sg90_target_angle(datetime(2026, 12, 14, 5, 59, 59)), 180.0)

    def test_seconds_until_next_transition(self):
        self.assertAlmostEqual(
            seconds_until_next_sg90_transition(datetime(2026, 12, 13, 5, 59, 45)),
            15.0,
        )
        self.assertAlmostEqual(
            seconds_until_next_sg90_transition(datetime(2026, 12, 13, 17, 59, 20)),
            40.0,
        )
        self.assertAlmostEqual(
            seconds_until_next_sg90_transition(datetime(2026, 12, 13, 12, 0, 0)),
            60.0,
        )
        self.assertAlmostEqual(
            seconds_until_next_sg90_transition(datetime(2026, 12, 13, 23, 59, 0)),
            60.0,
        )

    def test_scheduler_sync_and_clamping_to_actuation_range(self):
        kit = FakeServoKit()
        manager = ClockManager(kit=kit)
        manager.register_servo(channel=6, actuation_range=175.0, min_pulse=600, max_pulse=2400)

        scheduler = SG90Scheduler(manager=manager, channel=6)

        day_angle = scheduler.sync_once(now=datetime(2026, 12, 13, 9, 0, 0))
        self.assertEqual(day_angle, 0.0)
        self.assertEqual(manager.get_servo_angle(6), 0.0)

        # Same period should not re-command unless forced
        self.assertIsNone(scheduler.sync_once(now=datetime(2026, 12, 13, 15, 0, 0)))

        # Night transition commands 180 clamped to servo actuation_range (175.0)
        night_angle = scheduler.sync_once(now=datetime(2026, 12, 13, 18, 0, 0))
        self.assertEqual(night_angle, 175.0)
        self.assertEqual(manager.get_servo_angle(6), 175.0)

        manager.shutdown()
        self.assertIsNone(manager.get_servo_angle(6))

    def test_scheduler_background_thread_updates_on_transition(self):
        kit = FakeServoKit()
        manager = ClockManager(kit=kit)
        manager.register_servo(channel=6, actuation_range=180.0, min_pulse=600, max_pulse=2400)

        scheduler = SG90Scheduler(manager=manager, channel=6, max_poll_seconds=0.05)
        fake_times = iter([
            datetime(2026, 12, 13, 17, 59, 59),
            datetime(2026, 12, 13, 17, 59, 59),
            datetime(2026, 12, 13, 18, 0, 0),
        ])
        last_time = datetime(2026, 12, 13, 18, 0, 0)

        def next_fake_time():
            nonlocal last_time
            try:
                last_time = next(fake_times)
            except StopIteration:
                pass
            return last_time

        with patch("clock_engine.main.datetime") as mock_datetime:
            mock_datetime.now.side_effect = next_fake_time
            scheduler.start()
            self.assertEqual(manager.get_servo_angle(6), 0.0)

            deadline = time.monotonic() + 2.0
            while manager.get_servo_angle(6) != 180.0 and time.monotonic() < deadline:
                time.sleep(0.02)

            scheduler.stop()

        self.assertEqual(manager.get_servo_angle(6), 180.0)
        manager.shutdown()

    def test_build_clock_system_and_ui_status_integration(self):
        kit = FakeServoKit()
        mock_mqtt_client = MagicMock()

        def make_manager(*args, **kwargs):
            return ClockManager(kit=kit)

        with (
            patch("clock_engine.main.ClockManager", side_effect=make_manager),
            patch("clock_engine.servo_control.DigitalInputDevice", return_value=MagicMock()),
            patch("clock_engine.main.run_startup_routine"),
            patch("clock_engine.main.mqtt.Client", return_value=mock_mqtt_client),
            patch("clock_engine.main.datetime") as mock_datetime,
        ):
            mock_datetime.now.return_value = datetime(2026, 12, 13, 14, 0, 0)
            system = build_clock_system()

            self.assertEqual(system["manager"].get_servo_angle(6), 0.0)

            ui_app.init_app_system(system)
            client = ui_app.app.test_client()
            resp = client.get("/api/status")
            self.assertEqual(resp.status_code, 200)
            self.assertEqual(resp.get_json()["sg90_angle"], 0.0)

            start_clock_background(system)
            stop_clock_background(system)

            self.assertIsNone(system["manager"].get_servo_angle(6))


if __name__ == "__main__":
    unittest.main()
