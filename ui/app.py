import atexit
from flask import Flask, jsonify, render_template, request

from clock_engine.main import(
    build_clock_system,
    start_clock_background,
    stop_clock_background,
)

app = Flask(__name__)

clock_manager = None
clock_state = {
    "last_hand_id": None,
    "last_target_angle": None,
    "cabinet_lights": False,
}

def init_app_system(system):
    global clock_manager
    clock_manager = system["manager"]
    return app

@app.get("/")
def index():
    return render_template("index.html")

@app.get("/api/status")
def get_status():
    return jsonify(clock_state)

@app.post("/api/hand")
def move_hand():
    if clock_manager is None:
        return jsonify({"ok": False, "error": "ClockManager not initialized"}), 503
    
    data = request.get_json(silent=True) or {}
    hand_id = data.get("hand_id")
    target_angle = data.get("target_angle")
    override_pending = bool(data.get("override_pending", True))

    if hand_id is None or target_angle is None:
        return jsonify({"ok": False, "error": "hand_id and target_angle are required"}), 400

    try:
        angle = float(target_angle)
    except (TypeError, ValueError):
        return jsonify({"ok": False, "error": "target_angle must be a number"}), 400

    clock_manager.set_hand_angle(hand_id, angle, override_pending=override_pending)

    clock_state["last_hand_id"] = hand_id
    clock_state["last_target_angle"] = angle
    return jsonify({"ok": True, "state": clock_state})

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