import time
import logging
from adafruit_servokit import ServoKit
from gpiozero import DigitalInputDevice

logger = logging.getLogger(__name__)

class DutyCycleFeedback:
    """
    Feedback controller to calculate angle position from feedback pin duty cycle.
    """
    def __init__(self, gpio_pin: int):
        self.gpio = gpio_pin
        self.sensor = DigitalInputDevice(self.gpio)

        self.min_dc = 0.029
        self.max_dc = 0.971

        self._t_rise = 0.0
        self._t_fall = 0.0
        self.duty_cycle = 0.0

    def get_angle_degrees(self) -> float:
        """
        Returns current servo angle position in degrees.
        """
        while True:
            while self.sensor.value == 1:
                pass
            while self.sensor.value == 0:
                pass
            t_start = time.perf_counter()
            while self.sensor.value == 1:
                pass
            t_cycle_high = time.perf_counter()
            while self.sensor.value == 0:
                pass
            t_end = time.perf_counter()

            t_high = t_cycle_high - t_start
            t_cycle = t_end - t_start
            duty_cycle = t_high / t_cycle

            angle = 360 - ((duty_cycle - self.min_dc) * 360) / (self.max_dc - self.min_dc)
            return angle

    def cleanup(self):
        """Safely releases the pin."""
        self.sensor.close()


class ClockHandController:
    """Combines PCA9685 continuous servo output with 910Hz PWM feedback to drive

    a clock hand to a target angle (0 - 360 degrees).
    """

    def __init__(
        self,
        servo_kit: ServoKit,
        servo_channel: int,
        feedback_gpio_pin: int,
        positive_increases_angle: bool = True,
        kp: float = 0.0,
        kd: float = 0.0,
        min_throttle: float = 0.052, #.052 mechanical limit
        max_throttle: float = 0.052,  #.06
        invert_direction: bool = True,
    ):
        self.channel = servo_channel
        self.servo = servo_kit.continuous_servo[servo_channel]
        self.feedback = DutyCycleFeedback(gpio_pin=feedback_gpio_pin)
        self.positive_increases_angle = positive_increases_angle
        self.kp = kp
        self.kd = kd
        self.min_throttle = min_throttle
        self.max_throttle = max_throttle
        self.invert_direction = invert_direction

    def hand_to_servo_angle(self, hand_angle_degrees: float) -> float:
        """Convert a clock-face hand angle [0, 360) into the geared servo angle."""
        normalized = hand_angle_degrees % 360.0
        if self.invert_direction:
            # 1:1 external gear mesh reverses rotation between servo and hand.
            return (-normalized) % 360.0
        return normalized

    def servo_to_hand_angle(self, servo_angle_degrees: float) -> float:
        """Convert a raw servo feedback angle into the clock-face hand angle [0, 360)."""
        if self.invert_direction:
            return (-servo_angle_degrees) % 360.0
        return servo_angle_degrees % 360.0

    def get_hand_angle_degrees(self) -> float:
        """Return the current clock-face hand angle in degrees."""
        return self.servo_to_hand_angle(self.feedback.get_angle_degrees())

    @staticmethod
    def _get_shortest_path_error(target: float, current: float) -> float:
        """Calculates signed shortest distance [-180, 180] degrees."""
        error = target - current
        while error > 180.0:
            error -= 360.0
        while error < -180.0:
            error += 360.0
        return error

    def motor_throttle_control(self, throttle: int):
        """
        Sets servo to desired throttle value.
        """
        self.servo.throttle = throttle
        logger.debug("Moving servo on channel %i to target throttle: %.3f...", self.channel, throttle)

    def motor_position_control(
        self,
        target_angle_degrees: float,
        tolerance_degrees: float = 3.0,
        timeout_sec: float = 5.0,
        creep_zone_deg: float = 6.0,
        creep_min_throttle: float = 0.052,
        settle_samples: int = 3,
    ):
        """
        Drives the hand to the desired clock-face angular position with
        near-target speed tapering and derivative damping to reduce overshoot.
        """
        target_hand_angle = target_angle_degrees % 360.0
        target_servo_angle = self.hand_to_servo_angle(target_hand_angle)
        t_start = time.time()
        loop_dt = 0.025  # 25 ms (40 Hz) for smoother damping and settle checks

        kd = getattr(self, "kd", 0.0)
        prev_error = None
        settled_count = 0

        logger.debug(
            "Moving servo on channel %i to hand angle %.1f° (servo target %.1f°)...",
            self.channel,
            target_hand_angle,
            target_servo_angle,
        )

        try:
            while True:
                try:
                    current_servo_angle = self.feedback.get_angle_degrees()
                except RuntimeError as e:
                    logger.error("Error reading position: %s", e)
                    break

                error = self._get_shortest_path_error(target_servo_angle, current_servo_angle)
                abs_err = abs(error)

                if abs_err <= tolerance_degrees:
                    settled_count += 1
                    self.servo.throttle = 0.0
                    if settled_count >= settle_samples:
                        logger.debug("Target reached and settled (error=%.2f°).", error)
                        break
                    time.sleep(loop_dt)
                    continue
                else:
                    settled_count = 0

                if (time.time() - t_start) > timeout_sec:
                    logger.debug("Timeout reached (final error=%.2f°).", error)
                    break

                # Positive d_error means error is growing; negative means approaching target
                d_error = 0.0 if prev_error is None else (error - prev_error)
                prev_error = error

                # PD magnitude with damping when closing in on target
                raw_speed = (abs_err * self.kp) + (kd * d_error)
                raw_speed = max(0.0, raw_speed)

                if abs_err > creep_zone_deg:
                    floor = self.min_throttle
                else:
                    # Smoothly taper minimum drive near the target to prevent limit-cycle bounce
                    ratio = abs_err / max(creep_zone_deg, 1e-6)
                    floor = creep_min_throttle + ratio * (self.min_throttle - creep_min_throttle)

                speed = max(floor, min(self.max_throttle, raw_speed))

                # Deadband near zero so tiny residual error doesn't buzz/hunt
                if abs_err <= (tolerance_degrees * 0.5) and raw_speed < floor:
                    speed = 0.0

                if error < 0:
                    speed = -speed
                if not self.positive_increases_angle:
                    speed = -speed

                self.servo.throttle = speed
                time.sleep(loop_dt)
        finally:
            self.servo.throttle = 0.0
