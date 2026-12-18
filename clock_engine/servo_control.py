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
        min_throttle: float = 0.052,
        max_throttle: float = 0.06,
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
        tolerance_degrees: float = 1.0,
        timeout_sec: float = 10.0,
        creep_zone_deg: float = 6.0,
        pulse_duration_sec: float = 0.020,
        max_pulse_duration_sec: float = 0.040,
        pulse_boost_step_sec: float = 0.004,
        stall_min_move_deg: float = 0.35,
        settle_sec:float  = 0.060,
        settle_samples: int = 3,
    ):
        """
        Drives the hand to the target angle using proportional drive for larger
        errors and pulse-and-pause bursts near the setpoint, automatically
        increasing pulse duration if a hand stalls against static friction.
        """
        target_hand_angle = target_angle_degrees % 360.0
        target_servo_angle = self.hand_to_servo_angle(target_hand_angle)
        t_start = time.time()

        settled_count = 0
        stall_count = 0 

        prev_angle = None
        prev_direction = None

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
                    stall_count = 0
                    self.servo.throttle = 0.0
                    if settled_count >= settle_samples:
                        logger.debug("Channel %i: Target reached and settled (error=%.2f°).", self.channel, error)
                        break
                    time.sleep(settle_sec)
                    continue
                else:
                    settled_count = 0

                if (time.time() - t_start) > timeout_sec:
                    logger.debug("Channel %i: Timeout reached (final error=%.2f°).",self.channel, error)
                    break

                direction = -1.0 if error < 0 else 1.0
                if not self.positive_increases_angle:
                    direction = -direction

                if prev_direction is not None and direction != prev_direction:
                    stall_count = 0
                prev_direction = direction
    
                if abs_err > creep_zone_deg:
                    speed = self.max_throttle
                    self.servo.throttle = direction * speed
                    prev_angle = current_servo_angle
                    time.sleep(0.030)
                else:
                    if prev_angle is not None:
                        moved_deg = abs(self._get_shortest_path_error(current_servo_angle, prev_angle))
                        if moved_deg < stall_min_move_deg:
                            stall_count += 1
                        else:
                            stall_count = 0

                    scale = max(0.35, min(1.0, abs_err / max(creep_zone_deg, 1e-6)))
                    base_pulse = pulse_duration_sec * scale
                    boosted_pulse = base_pulse + (stall_count * pulse_boost_step_sec)
                    active_pulse = min(max_pulse_duration_sec, max(pulse_duration_sec * 0.5, boosted_pulse))

                    logger.debug(
                        "Creep pulse ch=%i err=%.2f moved=%.2f stall=%i pulse=%.4fs",
                        self.channel,
                        error,
                        0.0 if prev_angle is None else abs(
                            self._get_shortest_path_error(current_servo_angle, prev_angle)
                        ),
                        stall_count,
                        active_pulse,
                    )

                    self.servo.throttle = direction * self.min_throttle
                    time.sleep(active_pulse)
                    self.servo.throttle = 0.0
                    prev_angle = current_servo_angle
                    time.sleep(settle_sec) 
        finally:
            self.servo.throttle = 0.0
