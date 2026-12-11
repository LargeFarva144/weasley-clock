# Weasley Clock — Project Guidelines

## Project Overview
An IoT-enabled physical Weasley Clock running on a **Raspberry Pi 5** with a mobile-friendly local web UI.
- **Hardware:** Raspberry Pi 5, Adafruit Servo HAT (PCA9685), discrete feedback sensors/GPIOs, addressable LEDs, and 3D-printed 16P gear assemblies (1.25" center-to-center shaft spacing).
- **Backend & Engine:** Python (`.venv`), Flask (`web/app.py`), Jinja2 templates (`web/templates/`), static assets (`web/static/`), and the core hardware/MQTT engine (`clock_engine/`).
- **Frontend:** Vanilla HTML/CSS/JS using the Fetch API (`POST` JSON payloads, `GET` status/config).

## Critical Architecture & Concurrency Rules
1. **Single-Process Execution:** Launch the Flask web app in the **same Python process** as the background MQTT thread (`loop_start()`) so both share the single `ClockManager` instance. Never initialize a second `ClockManager` or start Flask with a reloader (`use_reloader=False`, `debug=False` when touching hardware).
2. **Thread & Queue Safety:** `ClockManager` already manages per-hand movement queues (`override_pending` clears queued moves for that hand). Do not wrap `ClockManager` calls in redundant locks or re-run startup homing/initialization routines from web routes.
3. **Configuration Persistence:** `config.json` is the source of truth for per-hand settings (including `hand_id`, `name`, `zero_offset`, `servo_channel`, and location mappings). Whenever updating `config.json` from Flask:
   - Normalize `hand_id` keys consistently as strings when indexing in Python/JSON payloads.
   - Write atomically (`tempfile.mkstemp` in the same directory + `os.replace`) under a threading lock so power loss or mid-write errors never corrupt `config.json`.
   - Do not double-apply `zero_offset`: verify whether `ClockManager` applies `zero_offset` internally or expects `logical_angle + zero_offset`, and apply it in **only one layer**.

## Hardware Safety Guardrails (Strict)
- **Never run live servo/GPIO test scripts or start the Flask hardware server autonomously** without explicit user confirmation—physical clock hands and 24P gears may be mechanically coupled or mid-calibration.
- Validate and clamp all angles and `zero_offset` values before commanding hardware (e.g., clamp `zero_offset` to safe mechanical bounds such as `-90.0` to `+90.0` degrees and reject `NaN` or non-numeric inputs).
- Keep Flask routes thin: validate JSON inputs, update `config.json` or call `ClockManager`, and return clean JSON (`{"ok": true, ...}` or `{"ok": false, "error": "..."}` with proper HTTP status codes).

## UI & Design Conventions
- **Theme:** Wizarding / Celestial Horology aesthetic—deep midnight-slate backgrounds, warm brass/gold accents, serif headings (`Cinzel` / `Georgia` fallback), and clean mobile-first touch targets.
- **Structure:** Keep templates modular (`index.html` for the hand registry/dashboard, `hand_settings.html` for per-hand calibration and settings) with shared styles in `web/static/style.css`.
- **Zero-Offset Calibration Flow:** Selecting a hand opens its settings page, commands that hand to `0°` (`override_pending=True`), and lets the user nudge `zero_offset` up/down, saving to `config.json` and re-commanding `0°` on each adjustment.

## Workflow Expectations
- Read existing files (`web/app.py`, `clock_engine/main.py`, `config.json`) before proposing edits so function signatures and JSON keys match the live codebase.
- Propose a concise plan before multi-file refactors, and keep changes scoped to the requested feature.