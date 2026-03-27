#!/usr/bin/env python3
"""
Human-readable MQTT monitor for MicroVIT multi-robot flow.

Reads `mosquitto_sub -v` lines from stdin:
  <topic> <json_payload>

Prints sections like:
  [1] ROBOT1 OBSTACLE
  [2] CONTROLLER -> COMMAND
  [3] CONTROLLER AI DECISION
  [4] HELPER ROBOT STATUS
"""

import json
import sys
import time
from datetime import datetime


LINE = "-" * 62
PENDING_TIMEOUT_S = 8.0


def split_part1_part2(text: str):
    if not text:
        return "", ""
    s = str(text).strip()
    low = s.lower()
    idx = low.find("part 2")
    if idx == -1:
        return s, ""
    part1 = s[:idx].strip()
    j = s.find("{", idx)
    k = s.rfind("}")
    if j != -1 and k != -1 and k > j:
        return part1, s[j : k + 1].strip()
    return part1, ""


def parse_json_block(text: str):
    if not text:
        return None
    try:
        return json.loads(text)
    except Exception:
        return None


def print_robot1_obstacle(d: dict):
    oc = d.get("obstacle_coordinates") or {}
    print()
    print("[1] ROBOT1 OBSTACLE (from jetson1)")
    print(LINE)
    print("Natural language message:")
    print("  {}".format(d.get("natural_message", "")))
    print()
    print(
        "Obstacle coordinates: ({}, {})".format(
            oc.get("x"), oc.get("y")
        )
    )
    print(
        "Distance / Angle: {} m / {} deg".format(
            oc.get("obstacle_distance"), oc.get("obstacle_angle_deg")
        )
    )


def print_controller_command(d: dict):
    full = d.get("ai_decision") or d.get("ai_message") or ""
    part1, part2 = split_part1_part2(full)
    part2_obj = parse_json_block(part2)
    target = d.get("recipient", "jetson2")

    print()
    print("[2] CONTROLLER -> COMMAND (to {})".format(target))
    print(LINE)
    print("Action: {}".format(d.get("action")))
    print("Natural language / AI message passed to robot:")
    print("  {}".format(part1 or d.get("ai_message") or ""))
    print()
    print("Part 2:")
    if part2_obj:
        print("  {}".format(json.dumps(part2_obj, separators=(",", ":"))))
    elif part2:
        print("  {}".format(part2))
    else:
        print("  (not present)")

    oc = d.get("obstacle_coordinates") or {}
    print("Target location: ({}, {})".format(oc.get("x"), oc.get("y")))
    print("  (Helper jetson2 should respond with [4] — ensure Helper service is running)")

    print()
    print("[3] CONTROLLER AI DECISION")
    print(LINE)
    print(
        "Action: {} | Target: {}".format(
            d.get("action"), target
        )
    )
    print("Reasoning: {}".format(d.get("ai_reasoning", "AI analysis of situation")))


def print_helper_status(d: dict):
    loc = d.get("location") or {}
    print()
    print("[4] HELPER ROBOT STATUS (from jetson2)")
    print(LINE)
    print("Action taken: {}".format(d.get("action_taken")))
    print(
        "Status: {} | Command received: {}".format(
            d.get("status"), d.get("command_received")
        )
    )
    print("Target location: ({}, {})".format(loc.get("x"), loc.get("y")))
    print("Timestamp: {}".format(d.get("timestamp", datetime.now().isoformat())))
    msg = (
        d.get("ai_message_received")
        or d.get("ai_message")
        or d.get("ai_understanding")
        or d.get("ai_decision")
        or d.get("ai_reasoning")
    )
    if msg:
        print("AI message (Helper-side human readable):")
        for line in str(msg).splitlines():
            print("  {}".format(line))
    else:
        print("AI message (Helper-side human readable):")
        print("  (not present in this status payload)")


def print_pending_warning(ctx: str, action: str, age_s: float):
    print()
    print("[4] HELPER ROBOT STATUS (from jetson2)")
    print(LINE)
    print("Status: waiting_for_helper_status")
    print("Context: {}".format(ctx))
    print("Expected action: {}".format(action))
    print("Note: command reached controller->helper, but no helper status seen for {:.1f}s yet.".format(age_s))


def main():
    pending_helper = {}  # ctx -> {"ts": float, "action": str}
    for raw in sys.stdin:
        line = raw.strip()
        if not line:
            continue
        try:
            topic, payload = line.split(" ", 1)
            d = json.loads(payload)
        except Exception:
            continue

        # Emit timeout warnings for pending helper contexts.
        now = time.time()
        timed_out = []
        for pctx, meta in pending_helper.items():
            age = now - float(meta.get("ts", now))
            if age >= PENDING_TIMEOUT_S:
                print_pending_warning(pctx, str(meta.get("action", "unknown")), age)
                timed_out.append(pctx)
        for pctx in timed_out:
            pending_helper.pop(pctx, None)

        if topic == "robots/jetson1/obstacle":
            print_robot1_obstacle(d)
        elif topic == "robots/jetson2/command":
            print_controller_command(d)
            ctx = d.get("context_id")
            if ctx:
                pending_helper[str(ctx)] = {
                    "ts": now,
                    "action": d.get("action", "unknown"),
                }
        elif topic == "robots/jetson2/status" or topic.endswith("/status"):
            print_helper_status(d)
            ctx = d.get("context_id")
            if ctx:
                pending_helper.pop(str(ctx), None)
        sys.stdout.flush()


if __name__ == "__main__":
    main()
