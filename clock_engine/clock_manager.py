import logging
import math
import queue
import threading
from typing import Dict, Optional
from adafruit_servokit import ServoKit

from clock_engine.servo_control import ClockHandController

logger = logging.getLogger(__name__)

class ClockManager:
    """
    Manages multiple clock hands concurrently using background threads and queues.
    """

    def __init__(self, kit: Optional[ServoKit] = None, channels: int = 16):
        self.kit = kit or ServoKit(channels=channels)
        self.hands: Dict[str, ClockHandController] = {}
        self.servos: Dict[int, object] = {}
        self.servo_angles: Dict[int, float] = {}
        self.queues: Dict[str, queue.Queue] = {}
        self.threads: Dict[str, threading.Thread] = {}
        self.current_targets: Dict[str, float] = {}
        self._servo_lock = threading.Lock()
        self.running = True

    def register_hand(
        self,
        hand_id: str,
        servo_channel: int,
        feedback_gpio_pin: int,
        invert_direction: bool = True,
    ):
        """
        Registers a new hand, creates its controller, and starts its dedicated worker thread.
        """
        controller = ClockHandController(
            servo_kit=self.kit,
            servo_channel=servo_channel,
            feedback_gpio_pin=feedback_gpio_pin,
            invert_direction=invert_direction,
        )

        self.hands[hand_id] = controller
        self.queues[hand_id] = queue.Queue()
        self.current_targets[hand_id] = 0.0

        worker = threading.Thread(
            target=self._hand_worker_loop,
            args=(hand_id,),
            name=f"Worker-{hand_id}",
            daemon=True,
        )
        self.threads[hand_id] = worker
        worker.start()
        logger.info("Registered and started thread for hand: '%s'", hand_id)

    def register_servo(
        self,
        channel: int,
        actuation_range: float = 180.0,
        min_pulse: Optional[int] = None,
        max_pulse: Optional[int] = None,
    ):
        """Registers a standard positional servo (e.g., SG90) on the given channel."""
        total_channels = getattr(self.kit, "_channels", 16)
        if channel < 0 or channel >= total_channels:
            raise ValueError(f"Servo channel {channel} out of range (0-{total_channels - 1}).")
        if any(controller.channel == channel for controller in self.hands.values()):
            raise ValueError(f"Servo channel {channel} is already assigned to a clock hand.")

        with self._servo_lock:
            servo = self.kit.servo[channel]
            servo.actuation_range = actuation_range
            if min_pulse is not None and max_pulse is not None:
                servo.set_pulse_width_range(min_pulse, max_pulse)
            self.servos[channel] = servo

        logger.info("Registered positional servo on channel %i (0-%.0f°)", channel, actuation_range)

    def set_servo_angle(self, channel: int, angle: float) -> float:
        """Commands a registered positional servo to a clamped angle within [0, actuation_range]."""
        if channel not in self.servos:
            raise KeyError(f"Positional servo on channel {channel} is not registered with ClockManager.")
        if isinstance(angle, bool) or not math.isfinite(float(angle)):
            raise ValueError("Servo angle must be a finite number.")

        servo = self.servos[channel]
        max_angle = float(getattr(servo, "actuation_range", 180.0))
        clamped = round(max(0.0, min(max_angle, float(angle))), 2)

        with self._servo_lock:
            servo.angle = clamped
            self.servo_angles[channel] = clamped

        logger.info("Commanded positional servo on channel %i to %.2f°", channel, clamped)
        return clamped

    def get_servo_angle(self, channel: int) -> Optional[float]:
        """Returns the last commanded angle for a registered positional servo."""
        with self._servo_lock:
            return self.servo_angles.get(channel)

    def _hand_worker_loop(self, hand_id: str):
        """Worker loop executing sequentially queued targets for a single hand."""
        controller = self.hands[hand_id]
        q = self.queues[hand_id]

        while self.running:
            try:
                command = q.get(timeout=1.0)
            except queue.Empty:
                continue

            if command is None:
                q.task_done()
                break

            if isinstance(command, (int, float)):
                controller.motor_position_control(command)

            elif isinstance(command, tuple):
                cmd_type, value = command

                if cmd_type == "THROTTLE":
                    controller.motor_throttle_control(value)

                elif cmd_type == "POSITION":
                    controller.motor_position_control(value)

            q.task_done()

    def set_hand_throttle(self, hand_id: str, throttle: float, override_pending: bool = True):
        """
        Commands a hand to move at a target throttle asynchronously.
        If override_pending is True, drops older unprocessed commands in queue.
        """
        if hand_id not in self.hands:
            raise KeyError(f"Hand '{hand_id}' is not registered with ClockManager.")
        
        q = self.queues[hand_id]
        
        if override_pending:
            while not q.empty():
                try:
                    q.get_nowait()
                    q.task_done()
                except queue.Empty:
                    break

        q.put(("THROTTLE", throttle))
            

    def set_hand_angle(self, hand_id: str, target_angle: float, override_pending: bool = True):
        """
        Commands a hand to move to a target angle asynchronously.
        If override_pending is True, drops older unprocessed target commands in queue.
        """
        if hand_id not in self.hands:
            raise KeyError(f"Hand '{hand_id}' is not registered with ClockManager.")

        q = self.queues[hand_id]

        if override_pending:
            while not q.empty():
                try:
                    q.get_nowait()
                    q.task_done()
                except queue.Empty:
                    break

        normalized_angle = target_angle % 360.0
        self.current_targets[hand_id] = normalized_angle
        q.put(("POSITION", normalized_angle))

    def stop_all_hands(self):
        """Stops all hand motors immediately."""
        for hand_id in self.hands:
            q = self.queues[hand_id]
            
            while not q.empty():
                try:
                    q.get_nowait()
                    q.task_done()
                except queue.Empty:
                    break
            
            q.put(("THROTTLE", 0.0))
            

    def get_current_angle(self, hand_id: str) -> Optional[float]:
        """
        Reads real-time physical hand angle from feedback sensor without stopping movement.
        """
        if hand_id in self.hands:
            try:
                return self.hands[hand_id].get_hand_angle_degrees()
            except Exception as e:
                logger.error("[%s] Error reading angle: %s", hand_id, e)
                return None
        return None

    def shutdown(self):
        """
        Gracefully stops all worker threads and releases GPIO resources.
        """
        logger.info("Shutting down ClockManager...")
        self.stop_all_hands()
        self.running = False

        for hand_id, q in self.queues.items():
            q.put(None)

        for hand_id, thread in self.threads.items():
            thread.join(timeout=3.0)

        for hand_id, controller in self.hands.items():
            controller.feedback.cleanup()

        with self._servo_lock:
            for channel, servo in self.servos.items():
                try:
                    servo.angle = None
                    self.servo_angles.pop(channel, None)
                except Exception as e:
                    logger.warning("Failed to release servo on channel %i: %s", channel, e)

        logger.info("ClockManager shutdown complete.")
