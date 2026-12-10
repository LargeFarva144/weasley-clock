import json
import logging
import sys
import random
import time
from pathlib import Path
import paho.mqtt.client as mqtt

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
CONFIG_PATH = PROJECT_ROOT / "config.json"

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from clock_engine.clock_manager import ClockManager

LOG_FORMAT = "%(asctime)s [%(levelname)s] %(message)s"
DATE_FORMAT = "%Y-%m-%d %H:%M:%S"

logging.basicConfig(
    level=logging.INFO,
    format=LOG_FORMAT,
    datefmt=DATE_FORMAT,
    handlers=[
        logging.StreamHandler(sys.stdout)
    ]
)
logger = logging.getLogger(__name__)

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
        location_angles = userdata["location_angles"]
        hands_config = userdata["hands_config"]

        topic_parts = msg.topic.split("/")
        ha_user = topic_parts[2]
        location_name = msg.payload.decode("utf-8").strip()

        hand_id = user_to_hand_id.get(ha_user)

        if not hand_id:
            logger.warning("Unknown Home Assistant user '%s' in MQTT payload.", ha_user)
            return

        logger.info("Received MQTT command for '%s': Location = '%s'", hand_id, location_name)

        if location_name not in location_angles:
            logger.warning("Location '%s' not defined in config.", location_name)
            return

        hand_info = hands_config[hand_id]
        base_angle = location_angles[location_name]
        zero_offset = hand_info.get("zero_offset", 0.0)
        overlap_offset = hand_info.get("angle_offset", 0.0)
        target_angle = (base_angle + zero_offset + overlap_offset) % 360.0

        current_angle = manager.get_current_angle(hand_id)

        if abs(current_angle - target_angle) < 2.0:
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

    location_angles = config.get("locations", {})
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

    run_startup_routine(manager, hands_config)

    app_context = {
        "manager": manager,
        "user_to_hand_id": user_to_hand_id,
        "location_angles": location_angles,
        "hands_config": hands_config,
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
    }


def run_clock_daemon(system):
    """Run the MQTT loop until interrupted and shut down cleanly."""
    client = system["client"]
    manager = system["manager"]
    mqtt_broker = system["mqtt_broker"]
    mqtt_port = system["mqtt_port"]

    try:
        logger.info("Connecting to MQTT broker at %s:%s...", mqtt_broker, mqtt_port)
        client.connect(mqtt_broker, mqtt_port, 60)
        client.loop_forever()
    except KeyboardInterrupt:
        logger.info("\nStopping MQTT daemon...")
    finally:
        client.disconnect()
        manager.shutdown()

def start_clock_background(system):
    """Connect MQTT and run its network loop in a background thread."""
    client = system["client"]
    manager = system["manager"]
    mqtt_broker = system["mqtt_broker"]
    mqtt_port = system["mqtt_port"]

    client.connect(mqtt_broker, mqtt_port, 60)
    client.loop_start()  # Runs MQTT network & callbacks in a background thread
    return manager, client


def stop_clock_background(system):
    """Stop the MQTT background thread, disconnect, and shut down ClockManager."""
    client = system["client"]
    manager = system["manager"]

    client.loop_stop()
    client.disconnect()
    manager.shutdown()

def main():
    """Main CLI entry point."""
    system = build_clock_system()
    run_clock_daemon(system)


if __name__ == "__main__":
    main()
