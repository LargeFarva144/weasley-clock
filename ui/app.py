import atexit
import json
import math
import os
import tempfile
import threading
from flask import abort, Flask, jsonify, render_template, request

from clock_engine.main import (
    CONFIG_PATH,
    DEFAULT_FACE_SKEW_OFFSET,
    SG90_SERVO_CHANNEL,
    build_clock_system,
    build_location_angles,
    compute_hand_target_angle,
    compute_location_base_angle,
    start_clock_background,
    stop_clock_background,
)

app = Flask(__name__)

ZERO_OFFSET_MIN = 0.0
ZERO_OFFSET_MAX = 360.0

config_lock = threading.Lock()
clock_manager = None
app_context = None
clock_state = {
    "last_hand_id": None,
    "last_target_angle": None,
    "sg90_angle": None,
    "cabinet_lights": False,
}


def init_app_system(system):
    """Attach the shared ClockManager and MQTT app_context to the Flask app."""
    global clock_manager, app_context
    clock_manager = system["manager"]
    app_context = system.get("app_context")
    sg90_angle = clock_manager.get_servo_angle(_get_sg90_channel())
    if sg90_angle is not None:
        clock_state["sg90_angle"] = sg90_angle
    return app


def _load_config():
    """Read config.json safely under config_lock."""
    with config_lock:
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            return json.load(f)


def _find_hand(config, hand_id):
    """Return the hand dictionary matching hand_id (normalized as string)."""
    target_id = str(hand_id)
    for hand in config.get("hands", []):
        if str(hand.get("hand_id")) == target_id:
            return hand
    return None


def _parse_finite_float(value, field_name):
    """Parse a JSON value into a finite float, rejecting booleans and NaN/Inf."""
    if isinstance(value, bool):
        raise ValueError(f"{field_name} must be a number")
    try:
        parsed = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field_name} must be a number") from exc
    if not math.isfinite(parsed):
        raise ValueError(f"{field_name} must be a finite number")
    return parsed


def _normalize_zero_offset(value):
    """Normalize zero_offset into [0.0, 360.0) with 2-decimal precision."""
    normalized = round(value % 360.0, 2)
    if normalized >= 360.0:
        normalized = 0.0
    return normalized


def _save_hand_zero_offset(hand_id, new_offset):
    """Atomically persist zero_offset to config.json and sync in-memory state."""
    target_id = str(hand_id)
    with config_lock:
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            config = json.load(f)

        hand = _find_hand(config, target_id)
        if hand is None:
            return None

        hand["zero_offset"] = new_offset

        tmp_fd, tmp_path = tempfile.mkstemp(
            dir=CONFIG_PATH.parent,
            prefix=".config.",
            suffix=".tmp",
        )
        try:
            with os.fdopen(tmp_fd, "w", encoding="utf-8") as tmp_file:
                json.dump(config, tmp_file, indent=4)
                tmp_file.write("\n")
                tmp_file.flush()
                os.fsync(tmp_file.fileno())
            os.replace(tmp_path, CONFIG_PATH)
        except Exception:
            if os.path.exists(tmp_path):
                os.unlink(tmp_path)
            raise

        if app_context is not None:
            hands_config = app_context.get("hands_config", {})
            if target_id in hands_config:
                hands_config[target_id]["zero_offset"] = new_offset

        return dict(hand)


def _require_registered_hand(hand_id):
    """Validate ClockManager readiness and that hand_id is registered."""
    if clock_manager is None:
        return None, (jsonify({"ok": False, "error": "ClockManager not initialized"}), 503)
    target_id = str(hand_id)
    if target_id not in clock_manager.hands:
        return None, (jsonify({"ok": False, "error": f"Unknown hand_id '{target_id}'"}), 404)
    return target_id, None


def _command_hand_zero(hand_id, zero_offset):
    """Command a hand to logical 0° including its zero_offset (applied once)."""
    target_id = str(hand_id)
    target_angle = round((0.0 + zero_offset) % 360.0, 2)
    clock_manager.set_hand_angle(target_id, target_angle, override_pending=True)
    clock_state["last_hand_id"] = target_id
    clock_state["last_target_angle"] = target_angle
    return target_angle


def _get_face_skew_offset(config):
    """Return the validated clock-face skew offset from config."""
    return _parse_finite_float(
        config.get("face_skew_offset", DEFAULT_FACE_SKEW_OFFSET),
        "face_skew_offset",
    )


def _compute_location_target_angle(hand, base_angle, include_overlap=True):
    """Compute the clock-face target angle for a hand at a configured location."""
    zero_offset = _parse_finite_float(hand.get("zero_offset", 0.0), "zero_offset")
    overlap_offset = (
        _parse_finite_float(hand.get("angle_offset", 0.0), "angle_offset")
        if include_overlap
        else 0.0
    )
    return compute_hand_target_angle(
        base_angle,
        zero_offset=zero_offset,
        angle_offset=overlap_offset,
    )


def _get_sg90_channel():
    """Return the configured SG90 servo channel."""
    if app_context is not None and "sg90_channel" in app_context:
        return int(app_context["sg90_channel"])
    return SG90_SERVO_CHANNEL


@app.get("/")
def index():
    config = _load_config()
    hands = config.get("hands", [])
    return render_template("index.html", hands=hands)


@app.get("/join")
def join_clock():
    return render_template("join.html")


@app.get("/settings")
def debug_tools():
    config = _load_config()
    hands = config.get("hands", [])
    locations = config.get("locations", {})
    face_skew_offset = _get_face_skew_offset(config)
    location_angles = build_location_angles(locations, face_skew_offset=face_skew_offset)
    return render_template(
        "debug.html",
        hands=hands,
        locations=locations,
        location_angles=location_angles,
        sg90_channel=_get_sg90_channel(),
    )


@app.get("/hand/<hand_id>")
def hand_settings(hand_id):
    config = _load_config()
    hand = _find_hand(config, hand_id)
    if hand is None:
        abort(404)
    return render_template(
        "hand_settings.html",
        hand=hand,
        zero_offset_min=ZERO_OFFSET_MIN,
        zero_offset_max=ZERO_OFFSET_MAX,
    )


@app.get("/api/status")
def get_status():
    if clock_manager is not None:
        sg90_angle = clock_manager.get_servo_angle(_get_sg90_channel())
        if sg90_angle is not None:
            clock_state["sg90_angle"] = sg90_angle
    return jsonify(clock_state)


@app.get("/api/hands")
def get_hands():
    config = _load_config()
    return jsonify({"ok": True, "hands": config.get("hands", [])})


@app.get("/api/locations")
def get_locations():
    config = _load_config()
    locations = config.get("locations", {})
    face_skew_offset = _get_face_skew_offset(config)
    location_angles = build_location_angles(locations, face_skew_offset=face_skew_offset)
    return jsonify({
        "ok": True,
        "locations": locations,
        "location_angles": location_angles,
        "face_skew_offset": face_skew_offset,
    })


@app.post("/api/debug/location")
def move_hand_to_location():
    if clock_manager is None:
        return jsonify({"ok": False, "error": "ClockManager not initialized"}), 503

    data = request.get_json(silent=True) or {}
    location = data.get("location")
    raw_hand_id = data.get("hand_id")
    include_overlap = data.get("include_overlap", True)

    if not isinstance(location, str) or not location.strip():
        return jsonify({"ok": False, "error": "location is required"}), 400
    if raw_hand_id is None or (isinstance(raw_hand_id, str) and not raw_hand_id.strip()):
        return jsonify({"ok": False, "error": "hand_id is required"}), 400
    if not isinstance(include_overlap, bool):
        return jsonify({"ok": False, "error": "include_overlap must be a boolean"}), 400

    config = _load_config()
    locations = config.get("locations", {})
    if location not in locations:
        return jsonify({"ok": False, "error": f"Unknown location '{location}'"}), 404

    try:
        location_position = _parse_finite_float(locations[location], "location position")
        face_skew_offset = _get_face_skew_offset(config)
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    base_angle = compute_location_base_angle(
        location_position,
        face_skew_offset=face_skew_offset,
    )

    target_selector = str(raw_hand_id).strip()
    planned_moves = []

    if target_selector == "all":
        configured_hands = config.get("hands", [])
        if not configured_hands:
            return jsonify({"ok": False, "error": "No hands configured"}), 400
        for hand in configured_hands:
            hid, err_response = _require_registered_hand(hand.get("hand_id"))
            if err_response is not None:
                return err_response
            try:
                target_angle = _compute_location_target_angle(
                    hand, base_angle, include_overlap=include_overlap
                )
            except ValueError as exc:
                return jsonify({"ok": False, "error": str(exc)}), 400
            planned_moves.append((hid, hand.get("name", hid), target_angle))
    else:
        hid, err_response = _require_registered_hand(target_selector)
        if err_response is not None:
            return err_response
        hand = _find_hand(config, hid)
        if hand is None:
            return jsonify({"ok": False, "error": f"Hand '{hid}' not found in config"}), 404
        try:
            target_angle = _compute_location_target_angle(
                hand, base_angle, include_overlap=include_overlap
            )
        except ValueError as exc:
            return jsonify({"ok": False, "error": str(exc)}), 400
        planned_moves.append((hid, hand.get("name", hid), target_angle))

    moved = []
    for hid, hand_name, target_angle in planned_moves:
        clock_manager.set_hand_angle(hid, target_angle, override_pending=True)
        moved.append({
            "hand_id": hid,
            "name": hand_name,
            "target_angle": target_angle,
        })

    if target_selector == "all":
        clock_state["last_hand_id"] = "all"
        clock_state["last_target_angle"] = round(base_angle % 360.0, 2)
    else:
        clock_state["last_hand_id"] = moved[0]["hand_id"]
        clock_state["last_target_angle"] = moved[0]["target_angle"]

    return jsonify({
        "ok": True,
        "location": location,
        "position": location_position,
        "base_angle": base_angle,
        "include_overlap": include_overlap,
        "moved": moved,
        "state": clock_state,
    })


@app.post("/api/hand")
def move_hand():
    data = request.get_json(silent=True) or {}
    raw_hand_id = data.get("hand_id")
    target_angle = data.get("target_angle")
    override_pending = bool(data.get("override_pending", True))

    if raw_hand_id is None or target_angle is None:
        return jsonify({"ok": False, "error": "hand_id and target_angle are required"}), 400

    hand_id, err_response = _require_registered_hand(raw_hand_id)
    if err_response is not None:
        return err_response

    try:
        angle = _parse_finite_float(target_angle, "target_angle") % 360.0
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    clock_manager.set_hand_angle(hand_id, angle, override_pending=override_pending)

    clock_state["last_hand_id"] = hand_id
    clock_state["last_target_angle"] = angle
    return jsonify({"ok": True, "state": clock_state})


@app.post("/api/hands/<hand_id>/home")
def home_hand_to_zero(hand_id):
    target_id, err_response = _require_registered_hand(hand_id)
    if err_response is not None:
        return err_response

    config = _load_config()
    hand = _find_hand(config, target_id)
    if hand is None:
        return jsonify({"ok": False, "error": f"Hand '{target_id}' not found in config"}), 404

    try:
        raw_offset = _parse_finite_float(hand.get("zero_offset", 0.0), "zero_offset")
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    zero_offset = _normalize_zero_offset(raw_offset)
    target_angle = _command_hand_zero(target_id, zero_offset)
    return jsonify({
        "ok": True,
        "hand": hand,
        "target_angle": target_angle,
        "state": clock_state,
    })


@app.post("/api/hands/<hand_id>/zero_offset")
def update_hand_zero_offset(hand_id):
    target_id, err_response = _require_registered_hand(hand_id)
    if err_response is not None:
        return err_response

    data = request.get_json(silent=True) or {}
    raw_offset = data.get("zero_offset")
    if raw_offset is None:
        return jsonify({"ok": False, "error": "zero_offset is required"}), 400

    try:
        parsed_offset = _parse_finite_float(raw_offset, "zero_offset")
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    normalized_offset = _normalize_zero_offset(parsed_offset)
    updated_hand = _save_hand_zero_offset(target_id, normalized_offset)
    if updated_hand is None:
        return jsonify({"ok": False, "error": f"Hand '{target_id}' not found in config"}), 404

    target_angle = _command_hand_zero(target_id, normalized_offset)
    return jsonify({
        "ok": True,
        "hand": updated_hand,
        "target_angle": target_angle,
        "clamped": False,
        "state": clock_state,
    })


@app.post("/api/servos/<int:channel>")
def move_positional_servo(channel):
    if clock_manager is None:
        return jsonify({"ok": False, "error": "ClockManager not initialized"}), 503
    if channel not in clock_manager.servos:
        return jsonify({"ok": False, "error": f"Unknown servo channel {channel}"}), 404

    data = request.get_json(silent=True) or {}
    raw_angle = data.get("angle")
    if raw_angle is None:
        return jsonify({"ok": False, "error": "angle is required"}), 400

    try:
        parsed_angle = _parse_finite_float(raw_angle, "angle")
    except ValueError as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400

    clamped_angle = round(max(0.0, min(180.0, parsed_angle)), 2)
    applied_angle = clock_manager.set_servo_angle(channel, clamped_angle)

    if channel == _get_sg90_channel():
        clock_state["sg90_angle"] = applied_angle

    return jsonify({
        "ok": True,
        "channel": channel,
        "angle": applied_angle,
        "state": clock_state,
    })


if __name__ == "__main__":
    clock_system = build_clock_system()
    start_clock_background(clock_system)
    init_app_system(clock_system)
    atexit.register(stop_clock_background, clock_system)

    try:
        # Keep debug=False with live hardware so Werkzeug does not double-initialize
        app.run(host="0.0.0.0", port=5000, debug=False, use_reloader=False)
    finally:
        stop_clock_background(clock_system)
