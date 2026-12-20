from datetime import datetime, timedelta
import json
import logging
import sys
import random
import threading
import time
from pathlib import Path
from typing import Optional
import paho.mqtt.client as mqtt

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
CONFIG_PATH = PROJECT_ROOT / "config.json"
SG90_SERVO_CHANNEL = 6
SG90_MIN_PULSE_US = 550
SG90_MAX_PULSE_US = 2550 #2400
SG90_DAY_START_HOUR = 6
SG90_NIGHT_START_HOUR = 18
SG90_DAY_ANGLE = 180.0
SG90_NIGHT_ANGLE = 0.0
SG90_SCHEDULE_POLL_SECONDS = 60.0
LOCATION_COUNT = 13
DEFAULT_FACE_SKEW_OFFSET = 10.0

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from clock_engine.clock_manager import ClockManager

LOG_FORMAT = "%(asctime)s [%(levelname)s] %(message)s"
DATE_FORMAT = "%Y-%m-%d %H:%M:%S"

logging.basicConfig(
    level=logging.DEBUG,
    format=LOG_FORMAT,
    datefmt=DATE_FORMAT,
    handlers=[
        logging.StreamHandler(sys.stdout)
    ]
)
logger = logging.getLogger(__name__)


def compute_location_base_angle(
    location_position: float,
    face_skew_offset: float = DEFAULT_FACE_SKEW_OFFSET,
    location_count: int = LOCATION_COUNT,
) -> float:
    """Convert a 1-based CCW location index on the dial into a clock-face angle [0, 360)."""
    raw = (float(location_position) * (360.0 / location_count) + float(face_skew_offset)) % 360.0
    rounded = round(raw, 2)
    return 0.0 if rounded >= 360.0 else rounded


def compute_hand_target_angle(
    base_angle: float,
    zero_offset: float = 0.0,
    angle_offset: float = 0.0,
) -> float:
    """Compute final hand target angle in [0, 360) with zero_offset and overlap offset applied once."""
    raw = (float(base_angle) + float(zero_offset) + float(angle_offset)) % 360.0
    rounded = round(raw, 2)
    return 0.0 if rounded >= 360.0 else rounded


def build_location_angles(
    location_positions: dict,
    face_skew_offset: float = DEFAULT_FACE_SKEW_OFFSET,
    location_count: int = LOCATION_COUNT,
) -> dict:
    """Return a {location_name: base_angle} mapping for all configured locations."""
    return {
        loc_name: compute_location_base_angle(
            pos,
            face_skew_offset=face_skew_offset,
            location_count=location_count,
        )
        for loc_name, pos in location_positions.items()
    }

def get_sg90_target_angle(now: Optional[datetime] = None) -> float:
    """Return 0.0 between 6am and 6pm, and 180.0 between 6pm and 6am."""
    current_time = now if now is not None else datetime.now()
    if SG90_DAY_START_HOUR <= current_time.hour < SG90_NIGHT_START_HOUR:
        return SG90_DAY_ANGLE
    return SG90_NIGHT_ANGLE


def seconds_until_next_sg90_transition(
    now: Optional[datetime] = None,
    max_wait_seconds: float = SG90_SCHEDULE_POLL_SECONDS,
) -> float:
    """Return seconds until the next 06:00 or 18:00 boundary, capped at max_wait_seconds."""
    current_time = now if now is not None else datetime.now()
    if current_time.hour < SG90_DAY_START_HOUR:
        next_boundary = current_time.replace(
            hour=SG90_DAY_START_HOUR, minute=0, second=0, microsecond=0
        )
    elif current_time.hour < SG90_NIGHT_START_HOUR:
        next_boundary = current_time.replace(
            hour=SG90_NIGHT_START_HOUR, minute=0, second=0, microsecond=0
        )
    else:
        next_boundary = (current_time + timedelta(days=1)).replace(
            hour=SG90_DAY_START_HOUR, minute=0, second=0, microsecond=0
        )

    remaining = (next_boundary - current_time).total_seconds()
    return max(0.5, min(max_wait_seconds, remaining))


class SG90Scheduler:
    """Periodically updates the SG90 servo to 0° (06:00-18:00) or 180° (18:00-06:00)."""

    def __init__(
        self,
        manager: ClockManager,
        channel: int,
        max_poll_seconds: float = SG90_SCHEDULE_POLL_SECONDS,
    ):
        self.manager = manager
        self.channel = channel
        self.max_poll_seconds = max_poll_seconds
        self._stop_event = threading.Event()
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._last_target_angle: Optional[float] = None

    def sync_once(
        self,
        now: Optional[datetime] = None,
        force: bool = False,
    ) -> Optional[float]:
        """Command the SG90 servo if the day/night target changed (or force is True)."""
        target_angle = get_sg90_target_angle(now)
        with self._lock:
            if not force and self._last_target_angle == target_angle:
                return None
            applied_angle = self.manager.set_servo_angle(self.channel, target_angle)
            self._last_target_angle = target_angle
        logger.info(
            "SG90 day/night schedule set channel %i to %.1f°.",
            self.channel,
            applied_angle,
        )
        return applied_angle

    def start(self):
        """Start the background thread that monitors 6am/6pm transitions."""
        try:
            self.sync_once()
        except Exception as exc:
            logger.error("Error performing initial SG90 schedule sync: %s", exc)

        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._run,
                name=f"SG90Scheduler-CH{self.channel}",
                daemon=True,
            )
            self._thread.start()
        logger.info("Started SG90 day/night scheduler for channel %i.", self.channel)

    def _run(self):
        while not self._stop_event.is_set():
            wait_seconds = seconds_until_next_sg90_transition(
                max_wait_seconds=self.max_poll_seconds
            )
            if self._stop_event.wait(wait_seconds):
                break
            try:
                self.sync_once()
            except Exception as exc:
                logger.error("Error updating SG90 schedule: %s", exc)

    def stop(self):
        """Stop the SG90 schedule thread cleanly."""
        self._stop_event.set()
        with self._lock:
            thread = self._thread
            self._thread = None
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)


def run_startup_routine(clock_manager: ClockManager, hands_config: dict):
    """Spins all hands randomly for 6 seconds, then homes them."""
    logger.info("Initiating clock startup routine...")
    speed_options = [-0.1, -0.08, -0.06, 0.06, 0.08, 0.1]

    for hand_id in hands_config.keys():
        throttle = random.choice(speed_options)
        clock_manager.set_hand_throttle(hand_id, throttle)

    time.sleep(3.0)

    for hand_id in hands_config.keys():
        clock_manager.set_hand_angle(hand_id, 0.0)

def on_connect(client, userdata, flags, rc, properties=None):
    """Handles subscription to MQTT messages."""
    if rc == 0:
        logger.info("Connected successfully to MQTT Broker.")
        client.subscribe("weasley_clock/hand/+/set_location")
        logger.info("Subscribed to: weasley_clock/hand/+/set_location")
    else:
        logger.error("Failed to connect to MQTT Broker, return code: %s", rc)


def on_message(client, userdata, msg):
    """Handles incoming MQTT messages using context from userdata."""
    try:
        manager = userdata["manager"]
        user_to_hand_id = userdata["user_to_hand_id"]
        location_positions = userdata["location_positions"]
        hands_config = userdata["hands_config"]

        topic_parts = msg.topic.split("/")
        ha_user = topic_parts[2]
        location_name = msg.payload.decode("utf-8").strip()

        hand_id = user_to_hand_id.get(ha_user)

        if not hand_id:
            logger.warning("Unknown Home Assistant user '%s' in MQTT payload.", ha_user)
            return

        logger.info("Received MQTT command for '%s': Location = '%s'", hand_id, location_name)

        if location_name not in location_positions:
            logger.warning("Location '%s' not defined in config.", location_name)
            return

        hand_info = hands_config[hand_id]
        face_skew_offset = userdata.get("face_skew_offset", DEFAULT_FACE_SKEW_OFFSET)
        base_angle = compute_location_base_angle(
            location_positions[location_name],
            face_skew_offset=face_skew_offset,
        )
        zero_offset = hand_info.get("zero_offset", 0.0)
        overlap_offset = hand_info.get("angle_offset", 0.0)
        target_angle = compute_hand_target_angle(
            base_angle,
            zero_offset=zero_offset,
            angle_offset=overlap_offset,
        )

        current_angle = manager.get_current_angle(hand_id)
        angular_diff = (
            abs(((target_angle - current_angle + 180.0) % 360.0) - 180.0)
            if current_angle is not None
            else None
        )

        if angular_diff is not None and angular_diff < 2.0:
            logger.info("'%s' (%s) already at %s (%.1f).", hand_info['name'], hand_id, location_name, current_angle)

        else:
            logger.info(
                "Moving '%s' (%s) to %s - (Base: %.1f°, Offset: %.1f° -> Target: %.1f°)",
                hand_info['name'],
                hand_id,
                location_name,
                base_angle,
                overlap_offset,
                target_angle
            )
            manager.set_hand_angle(hand_id, target_angle)

    except Exception as e:
        logger.error("Error processing MQTT message: %s", e)

def build_clock_system():
    """Initialize config, ClockManager, registered hands, and MQTT client."""
    with open(CONFIG_PATH, "r", encoding="utf-8") as f:
        config = json.load(f)

    mqtt_broker = config["mqtt"].get("broker", "localhost")
    mqtt_port = config["mqtt"].get("port", 1883)
    mqtt_user = config["mqtt"].get("user")
    mqtt_password = config["mqtt"].get("password")

    location_positions = config.get("locations", {})
    face_skew_offset = float(config.get("face_skew_offset", DEFAULT_FACE_SKEW_OFFSET))
    hands_config = {hand["hand_id"]: hand for hand in config.get("hands", [])}
    user_to_hand_id = {
        hand["ha_user"]: hand["hand_id"]
        for hand in config.get("hands", [])
        if "ha_user" in hand
    }

    manager = ClockManager()

    for hand_id, hand_info in hands_config.items():
        logger.info(
            "Registering '%s' (%s) on channel %i, GPIO %i...",
            hand_info["name"],
            hand_id,
            hand_info["servo_channel"],
            hand_info["feedback_gpio"],
        )
        manager.register_hand(
            hand_id=hand_id,
            servo_channel=hand_info["servo_channel"],
            feedback_gpio_pin=hand_info["feedback_gpio"],
        )

    sg90_channel = int(config.get("sg90_channel", SG90_SERVO_CHANNEL))
    logger.info("Registering TowerPro SG90 servo on channel %i...", sg90_channel)
    manager.register_servo(
        channel=sg90_channel,
        actuation_range=180.0,
        min_pulse=SG90_MIN_PULSE_US,
        max_pulse=SG90_MAX_PULSE_US,
    )

    sg90_scheduler = SG90Scheduler(manager=manager, channel=sg90_channel)
    sg90_scheduler.sync_once(force=True)

    run_startup_routine(manager, hands_config)

    app_context = {
        "manager": manager,
        "user_to_hand_id": user_to_hand_id,
        "location_positions": location_positions,
        "face_skew_offset": face_skew_offset,
        "hands_config": hands_config,
        "sg90_channel": sg90_channel,
    }

    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, userdata=app_context)

    if mqtt_user and mqtt_password:
        client.username_pw_set(mqtt_user, mqtt_password)

    client.on_connect = on_connect
    client.on_message = on_message

    return {
        "config": config,
        "mqtt_broker": mqtt_broker,
        "mqtt_port": mqtt_port,
        "manager": manager,
        "client": client,
        "app_context": app_context,
        "sg90_scheduler": sg90_scheduler,
    }


def run_clock_daemon(system):
    """Run the MQTT loop until interrupted and shut down cleanly."""
    client = system["client"]
    manager = system["manager"]
    mqtt_broker = system["mqtt_broker"]
    mqtt_port = system["mqtt_port"]
    sg90_scheduler = system.get("sg90_scheduler")

    try:
        if sg90_scheduler is not None:
            sg90_scheduler.start()
        logger.info("Connecting to MQTT broker at %s:%s...", mqtt_broker, mqtt_port)
        client.connect(mqtt_broker, mqtt_port, 60)
        client.loop_forever()
    except KeyboardInterrupt:
        logger.info("\nStopping MQTT daemon...")
    finally:
        if sg90_scheduler is not None:
            sg90_scheduler.stop()
        client.disconnect()
        manager.shutdown()

def start_clock_background(system):
    """Connect MQTT and run its network loop in a background thread."""
    client = system["client"]
    manager = system["manager"]
    mqtt_broker = system["mqtt_broker"]
    mqtt_port = system["mqtt_port"]
    sg90_scheduler = system.get("sg90_scheduler")

    if sg90_scheduler is not None:
        sg90_scheduler.start()
    client.connect(mqtt_broker, mqtt_port, 60)
    client.loop_start()  # Runs MQTT network & callbacks in a background thread
    return manager, client


def stop_clock_background(system):
    """Stop the MQTT background thread, disconnect, and shut down ClockManager."""
    client = system["client"]
    manager = system["manager"]
    sg90_scheduler = system.get("sg90_scheduler")

    if sg90_scheduler is not None:
        sg90_scheduler.stop()
    client.loop_stop()
    client.disconnect()
    manager.shutdown()

def main():
    """Main CLI entry point."""
    system = build_clock_system()
    run_clock_daemon(system)


if __name__ == "__main__":
    main()
