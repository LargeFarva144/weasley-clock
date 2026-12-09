
from flask import Flask, jsonify, render_template, request

app = Flask(__name__)

clock_state = {
    "location": "Home",
    "cabinet_lights": False,
}

@app.route("/")
def index():
    return render_template("index.html")

@app.get("/api/status")
def get_status():
    return jsonify(clock_state)

@app.post("/api/test-toggle")
def test_toggle():
    data = request.get_json(silent=True) or {}
    if "location" in data:
        clock_state["location"] = str(data["location"])
    if "cabinet_lights" in data:
        clock_state["cabinet_lights"] = bool(data["cabinet_lights"])
    return jsonify({"ok": True, "state": clock_state})

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, debug=True)