#!/usr/bin/env python3
"""
Helper Robot AI Service - Complete Package
Lightweight AI system for task execution on Helper Robot (8GB RAM)
Uses Ollama with lightweight models for local AI processing
"""

import json
import math
import os
import sys
import time
import uuid
import requests
import yaml
from datetime import datetime
from typing import Dict, Any, Optional
import paho.mqtt.client as mqtt
import logging
from dotenv import load_dotenv
from flask import Flask, request, jsonify
import threading

# Load environment: config/.env first (stable when cwd is not helper_robot/), then cwd
_HELPER_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
load_dotenv(os.path.join(_HELPER_ROOT, "config", ".env"))
load_dotenv()

# Try to load device config for navigation
def _get_config_path():
    p = os.getenv("HELPER_CONFIG")
    if p:
        if os.path.isabs(p):
            return p
        return os.path.join(os.path.dirname(__file__), "..", p)
    return os.path.join(os.path.dirname(__file__), "..", "config", "device_config.yaml")
_CONFIG_PATH = _get_config_path()

# Setup logging
_log_dir = os.getenv('LOG_DIR', './logs')
_handlers = [logging.StreamHandler()]
# Avoid crashing if ./logs doesn't exist (common on fresh setups / laptops).
if os.path.isdir(_log_dir):
    _handlers.insert(0, logging.FileHandler(os.path.join(_log_dir, 'helper_robot_ai.log')))
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s',
    handlers=_handlers
)
logger = logging.getLogger(__name__)


def _fix_lan_subnet_typo(value: str, label: str = "host") -> str:
    """Common typo: 10.13.68.x instead of 10.131.114.x (MQTT / Ollama URLs)."""
    if not value:
        return value
    v = value.strip()
    if "10.13.68." in v:
        fixed = v.replace("10.13.68.", "10.131.114.")
        logger.warning("%s subnet looks wrong (%s); using %s", label, value, fixed)
        return fixed
    return v


class HelperRobotAIService:
    def __init__(self):
        self.robot_id = os.getenv('ROBOT_ID', 'jetson2')
        self.ollama_host = _fix_lan_subnet_typo(os.getenv('OLLAMA_HOST', 'http://localhost:11434'), "OLLAMA_HOST")
        self.ollama_model = os.getenv('OLLAMA_MODEL', 'phi3:mini')
        self.ai_temperature = float(os.getenv('AI_TEMPERATURE', '0.5'))
        self.ai_max_tokens = int(os.getenv('AI_MAX_TOKENS', '180'))
        self.ai_timeout = int(os.getenv('AI_TIMEOUT', '25'))
        self.mqtt_broker_host = _fix_lan_subnet_typo(os.getenv('MQTT_BROKER_HOST', 'localhost'), "MQTT_BROKER_HOST")
        self.mqtt_broker_port = int(os.getenv('MQTT_BROKER_PORT', 1883))
        self.flask_port = int(os.getenv('FLASK_PORT', 5000))
        
        # Navigation controller (go-to-point)
        self.navigation = self._load_navigation()
        
        # Initialize components
        self.mqtt_client = None
        self.flask_app = None
        self._ollama_available = False
        # Suppress repeated near-identical commands that cause continuous re-targeting.
        self._last_cmd_action = None
        self._last_cmd_target = None
        self._last_cmd_time = 0.0
        # Cache Helper's own latest natural-language understanding for status stream.
        self._last_helper_ai_message = None
        self.setup_mqtt()
        self.setup_ollama()
        self.setup_flask()
    
    def _get_nav_config(self):
        """Load navigation config dict."""
        try:
            path = _get_config_path()
            if os.path.isfile(path):
                with open(path) as f:
                    cfg = yaml.safe_load(f) or {}
                return cfg.get("navigation", {})
        except Exception:
            pass
        return {}

    def _load_navigation(self):
        """Load navigation controller from config."""
        try:
            path = _get_config_path()
            if os.path.isfile(path):
                with open(path) as f:
                    cfg = yaml.safe_load(f) or {}
                nav_cfg = cfg.get("navigation", {})
                # Override from env
                nav_cfg["motor_backend"] = os.getenv("NAVIGATION_MOTOR_BACKEND", nav_cfg.get("motor_backend", "simulated"))
                _src = os.path.dirname(os.path.abspath(__file__))
                if _src not in sys.path:
                    sys.path.insert(0, _src)
                from navigation import create_navigation_from_config
                ctrl = create_navigation_from_config(nav_cfg)
                if ctrl:
                    logger.info("Navigation controller ready (motor_backend=%s)", nav_cfg.get("motor_backend", "simulated"))
                    return ctrl
        except Exception as e:
            logger.warning("Could not load navigation: %s", e)
        return None
    
    def setup_mqtt(self):
        """Setup MQTT client"""
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message
        
        try:
            self.mqtt_client.connect(self.mqtt_broker_host, self.mqtt_broker_port, 60)
            self.mqtt_client.loop_start()
            logger.info("Connected to MQTT broker at %s:%s", self.mqtt_broker_host, self.mqtt_broker_port)
        except Exception as e:
            logger.error("MQTT connection failed: %s", e)
    
    def setup_ollama(self):
        """Setup Ollama AI service. Tries OLLAMA_HOST, then localhost if remote refused."""
        base = self.ollama_host.rstrip("/")
        candidates = [base]
        fallback = _fix_lan_subnet_typo(os.getenv("OLLAMA_FALLBACK_HOST", "http://10.131.114.159:11434"), "OLLAMA_FALLBACK_HOST").rstrip("/")
        if fallback and fallback not in candidates:
            candidates.append(fallback)
        if "127.0.0.1" not in base and "localhost" not in base:
            candidates.append("http://127.0.0.1:11434")
        tried = []
        for host in candidates:
            if host in tried:
                continue
            tried.append(host)
            try:
                response = requests.get("{}/api/tags".format(host), timeout=5)
                if response.status_code != 200:
                    logger.warning("Ollama at %s returned HTTP %s", host, response.status_code)
                    continue
                self.ollama_host = host
                models = response.json().get('models', [])
                model_names = [model['name'] for model in models]
                logger.info("Helper Robot Ollama connected at %s. Models: %s", host, model_names)
                if self.ollama_model not in model_names:
                    logger.warning("Model %s not found. Available: %s", self.ollama_model, model_names)
                    if model_names:
                        self.ollama_model = model_names[0]
                        logger.info("Using model: %s", self.ollama_model)
                if host != base:
                    logger.info("Using local Ollama (remote %s was unreachable). Set OLLAMA_HOST=http://127.0.0.1:11434 in config/.env to skip remote.", base)
                self._ollama_available = True
                return
            except Exception as e:
                logger.warning("Ollama probe failed for %s: %s", host, e)
        self._ollama_available = False
        logger.warning(
            "Ollama not running (expected if you did not start it). Navigation still works. "
            "Fix: on Orin ssh jetbot@10.131.114.159 then: OLLAMA_NO_GPU=1 ollama serve "
            "OR install ollama on this Jetson and set OLLAMA_HOST=http://127.0.0.1:11434"
        )
    
    def setup_flask(self):
        """Setup Flask web service for motor control"""
        self.flask_app = Flask(__name__)
        
        @self.flask_app.route('/')
        def index():
            return "Helper Robot {} AI Service is running!".format(self.robot_id)
        
        @self.flask_app.route('/health', methods=['GET'])
        def health():
            return jsonify({
                "status": "healthy",
                "robot_id": self.robot_id,
                "ai_model": self.ollama_model
            })
        
        @self.flask_app.route('/move', methods=['POST'])
        def move():
            """Execute movement command with AI analysis"""
            try:
                data = request.get_json()
                direction = data.get('direction', 'forward')
                distance = data.get('distance', 1.0)
                speed = data.get('speed', 0.5)
                
                # Use AI to analyze the movement
                ai_analysis = self.analyze_movement_with_ai(direction, distance, speed)
                
                # Simulate movement execution
                result = self.execute_movement(direction, distance, speed)
                
                return jsonify({
                    "success": True,
                    "direction": direction,
                    "distance": distance,
                    "speed": speed,
                    "ai_analysis": ai_analysis,
                    "execution_result": result
                })
            except Exception as e:
                return jsonify({"success": False, "error": str(e)}), 500
        
        @self.flask_app.route('/task', methods=['POST'])
        def execute_task():
            """Execute AI-analyzed task"""
            try:
                data = request.get_json()
                task_type = data.get('task_type', 'investigation')
                location = data.get('location', {})
                priority = data.get('priority', 'medium')
                
                # Use AI to plan task execution
                ai_plan = self.plan_task_with_ai(task_type, location, priority)
                
                # Execute the task
                result = self.execute_task_plan(ai_plan)
                
                return jsonify({
                    "success": True,
                    "task_type": task_type,
                    "ai_plan": ai_plan,
                    "execution_result": result
                })
            except Exception as e:
                return jsonify({"success": False, "error": str(e)}), 500
    
    def on_mqtt_connect(self, client, userdata, flags, rc):
        """MQTT connection callback"""
        if rc == 0:
            logger.info("MQTT Connected successfully")
            client.subscribe("robots/{}/command".format(self.robot_id))
        else:
            logger.error("MQTT Connection failed with code %s", rc)
    
    def on_mqtt_message(self, client, userdata, msg):
        """Handle incoming MQTT messages"""
        try:
            message = json.loads(msg.payload.decode())
            logger.info("Received command: %s", message)
            
            # Process command with AI
            self.process_command_with_ai(message)
                
        except Exception as e:
            logger.error("Error processing MQTT message: %s", e)
    
    def analyze_movement_with_ai(self, direction: str, distance: float, speed: float) -> str:
        """Use AI to analyze movement parameters"""
        try:
            prompt = """
            You are Helper Robot {}. You need to move {} for {} meters at speed {}.
            Analyze this movement and provide:
            1. Safety considerations
            2. Optimal path planning
            3. Expected duration
            4. Potential obstacles to watch for
            
            Keep response under 100 words and be practical.
            """.format(self.robot_id, direction, distance, speed)
            
            response = requests.post(
                "{}/api/generate".format(self.ollama_host),
                json={
                    "model": self.ollama_model,
                    "prompt": prompt,
                    "stream": False,
                    "options": {
                        "temperature": 0.6,
                        "top_p": 0.8,
                        "max_tokens": 150
                    }
                },
                timeout=20
            )
            
            if response.status_code == 200:
                result = response.json()
                ai_analysis = result.get('response', '').strip()
                logger.info("Movement AI analysis: %s", ai_analysis)
                return ai_analysis
            else:
                return "Movement analysis: {} for {}m at {} speed".format(direction, distance, speed)
                
        except Exception as e:
            logger.error("Movement AI analysis failed: %s", e)
            return "Standard movement: {} for {}m".format(direction, distance)
    
    def plan_task_with_ai(self, task_type: str, location: Dict, priority: str) -> Dict[str, Any]:
        """Use AI to plan task execution"""
        try:
            prompt = """
            You are Helper Robot {}. You need to execute a {} task.
            Location: {}
            Priority: {}
            
            Create a task execution plan with:
            1. Step-by-step actions
            2. Safety measures
            3. Expected outcomes
            4. Contingency plans
            
            Respond in JSON format:
            {{
                "steps": ["step1", "step2", "step3"],
                "safety_measures": ["measure1", "measure2"],
                "expected_outcome": "description",
                "contingency": "backup plan"
            }}
            """.format(self.robot_id, task_type, location, priority)
            
            response = requests.post(
                "{}/api/generate".format(self.ollama_host),
                json={
                    "model": self.ollama_model,
                    "prompt": prompt,
                    "stream": False,
                    "options": {
                        "temperature": 0.7,
                        "top_p": 0.9,
                        "max_tokens": 200
                    }
                },
                timeout=25
            )
            
            if response.status_code == 200:
                result = response.json()
                ai_response = result.get('response', '').strip()
                logger.info("Task AI plan: %s", ai_response)
                
                # Try to parse JSON response
                try:
                    import re
                    json_match = re.search(r'\{.*\}', ai_response, re.DOTALL)
                    if json_match:
                        return json.loads(json_match.group())
                except json.JSONDecodeError:
                    pass
                
                # Fallback plan
                return {
                    "steps": ["Execute {} task".format(task_type), "Monitor progress", "Report completion"],
                    "safety_measures": ["Check environment", "Maintain safe distance"],
                    "expected_outcome": "Successful {} execution".format(task_type),
                    "contingency": "Retreat and report if obstacles encountered"
                }
            else:
                return self.create_fallback_plan(task_type, priority)
                
        except Exception as e:
            logger.error("Task AI planning failed: %s", e)
            return self.create_fallback_plan(task_type, priority)
    
    def create_fallback_plan(self, task_type: str, priority: str) -> Dict[str, Any]:
        """Create fallback task plan when AI is unavailable"""
        return {
            "steps": [
                "Navigate to task location",
                "Execute {} operation".format(task_type),
                "Monitor for obstacles",
                "Complete task and report"
            ],
            "safety_measures": [
                "Maintain safe operating distance",
                "Stop if obstacles detected",
                "Report status regularly"
            ],
            "expected_outcome": "Successful completion of {} task".format(task_type),
            "contingency": "Stop and request assistance if issues arise"
        }
    
    def process_command_with_ai(self, command: Dict[str, Any]):
        """Process incoming command with AI analysis"""
        try:
            action = command.get('action', 'unknown')
            context_id = command.get('context_id')
            # Prefer obstacle_coordinates when delegating to helper (Controller passes obstacle coords)
            location = command.get('obstacle_coordinates') or command.get('location', {})
            if isinstance(location, dict):
                location = dict(location)  # copy so we can modify
            priority = command.get('priority', 'medium')
            ai_decision = command.get('ai_decision', '')
            ai_msg = command.get('ai_message', command.get('ai_reasoning', ''))

            # Apply buffer when Robot1 odom may be bad (Helper often stops short)
            # Skip buffer when frame_id is "map" (SLAM mode - coords are accurate)
            frame_id = (command.get('obstacle_coordinates') or {}).get('frame_id', '') or (location or {}).get('frame_id', '')
            obstacle_dist = command.get('obstacle_distance')
            obstacle_angle = command.get('obstacle_angle_deg', 0)
            relative_mode_applied = False
            # WITHOUT-SLAM stabilization (optional):
            # Robot1 world-frame (x,y) can drift due to odom/heading calibration.
            # When enabled, Helper drives by relative forward distance only.
            # Default is OFF so Helper follows actual obstacle (x,y) from Controller.
            # Default ON for WITHOUT-SLAM: keep helper movement front-only and stable.
            use_relative_target = os.getenv("HELPER_WITHOUT_SLAM_RELATIVE_TARGET", "true").lower() in ("1", "true", "yes")
            if use_relative_target and isinstance(location, dict) and obstacle_dist is not None and frame_id != 'map':
                try:
                    d = float(obstacle_dist)
                    # Keep a configurable standoff so Helper stops near obstacle.
                    standoff = float(self._get_nav_config().get('relative_stop_standoff_m', 0.05))
                    min_move_target = float(self._get_nav_config().get('relative_min_move_m', 0.10))
                    target_forward = max(0.0, d - standoff)
                    # Clamp to sane range; enforce only a small minimum move.
                    target_forward = max(min_move_target, min(2.0, target_forward))
                    location['x'] = round(target_forward, 3)
                    location['y'] = 0.0
                    relative_mode_applied = True
                    logger.info(
                        "WITHOUT-SLAM target mode: using relative forward target (x=%.2f, y=0.00) from obstacle_distance=%.2fm (standoff=%.2f, min_move=%.2f)",
                        location['x'], d, standoff, min_move_target
                    )
                except Exception as e:
                    logger.warning("Relative forward target compute failed: %s", e)
            elif isinstance(location, dict) and obstacle_dist is not None and frame_id != 'map':
                logger.info(
                    "WITHOUT-SLAM target mode disabled (HELPER_WITHOUT_SLAM_RELATIVE_TARGET=false) — using obstacle (x,y) directly."
                )
            if isinstance(location, dict) and obstacle_dist is not None and frame_id != 'map' and not relative_mode_applied:
                buf = float(self._get_nav_config().get('obstacle_target_buffer_m', 0.5))
                if buf > 0 and abs(obstacle_angle) < 35:  # obstacle roughly ahead
                    import math
                    x, y = location.get('x', 0), location.get('y', 0)
                    if abs(x) < 5 and abs(y) < 5:  # likely relative coords (small values)
                        angle_rad = math.radians(float(obstacle_angle))
                        location['x'] = round(float(x) + buf * math.cos(angle_rad), 3)
                        location['y'] = round(float(y) + buf * math.sin(angle_rad), 3)
                        logger.info("Applied %.1fm buffer to target (odom may be bad); new target: (%.2f, %.2f)", buf, location['x'], location['y'])

            if self._is_duplicate_near_target(action, location):
                self.report_status(
                    "duplicate_command_ignored",
                    location,
                    action="ignored_{}".format(action),
                    command_received=action
                )
                logger.info("Ignored duplicate near target for action=%s location=%s", action, location)
                return

            # Publish after coordinate processing so monitor shows the same effective
            # target that Helper will actually execute.
            self.report_status(
                "command_received",
                location,
                action="received_{}".format(action),
                command_received=action,
                ai_message=ai_msg[:300] if ai_msg else None
            )
            logger.info(
                "TRACK_COORD [HLP RX] ctx=%s action=%s obstacle=(%s,%s) effective_target=(%s,%s)",
                context_id,
                action,
                (command.get('obstacle_coordinates') or {}).get('x'),
                (command.get('obstacle_coordinates') or {}).get('y'),
                location.get('x') if isinstance(location, dict) else None,
                location.get('y') if isinstance(location, dict) else None,
            )
            logger.info("Processing %s command — target location (obstacle coords): %s", action, location)
            self._remember_command(action, location)

            # Use AI to understand the command (skip if Ollama down so motors move immediately)
            ai_understanding = self.understand_command_with_ai(action, ai_decision, location)
            if ai_understanding:
                self._last_helper_ai_message = str(ai_understanding)[:500]
            
            # Execute based on action type (collision_detection -> investigation)
            if action == 'collision_detection':
                action = 'investigation'
            if action == 'investigation':
                self.execute_investigation(location, ai_understanding)
            elif action == 'obstacle_removal':
                self.execute_obstacle_removal(location, ai_understanding)
            elif action == 'reroute':
                self.execute_reroute(location, ai_understanding)
            elif action == 'monitor':
                self.execute_monitor(location, ai_understanding)
            else:
                logger.warning("Unknown action: %s", action)
            
        except Exception as e:
            logger.error("Error processing command: %s", e)

    def _is_duplicate_near_target(self, action: str, location: Dict[str, Any]) -> bool:
        """Return True when command repeats same/near target in a short time window."""
        try:
            if not isinstance(location, dict):
                return False
            x = location.get("x")
            y = location.get("y")
            if x is None or y is None:
                return False
            x = float(x)
            y = float(y)
            if self._last_cmd_target is None:
                return False
            prev_x, prev_y = self._last_cmd_target
            dt = time.time() - float(self._last_cmd_time or 0.0)
            nav_cfg = self._get_nav_config()
            # Ignore repeats close to previous target for a brief window.
            repeat_window_s = float(nav_cfg.get("duplicate_target_window_s", 12.0))
            repeat_tol_m = float(nav_cfg.get("duplicate_target_tolerance_m", max(0.25, float(nav_cfg.get("tolerance", 0.45)))))
            dist = math.hypot(x - prev_x, y - prev_y)
            return action == self._last_cmd_action and dt <= repeat_window_s and dist <= repeat_tol_m
        except Exception:
            return False

    def _remember_command(self, action: str, location: Dict[str, Any]) -> None:
        """Store accepted command target for duplicate suppression."""
        try:
            if not isinstance(location, dict):
                return
            x = location.get("x")
            y = location.get("y")
            if x is None or y is None:
                return
            self._last_cmd_action = action
            self._last_cmd_target = (float(x), float(y))
            self._last_cmd_time = time.time()
        except Exception:
            pass
    
    def understand_command_with_ai(self, action: str, ai_decision: str, location: Dict) -> str:
        """Use AI to understand and interpret the command"""
        if not getattr(self, "_ollama_available", False):
            return "Ollama offline; driving to target now."
        try:
            prompt = """
            You are Helper Robot {}. You received a command to perform: {}
            AI Decision Context: {}
            Target Location: {}
            
            Interpret this command and explain:
            1. What you need to do
            2. How to approach the task
            3. What to watch out for
            4. How to report back
            
            Keep response practical and under 100 words.
            """.format(self.robot_id, action, ai_decision, location)
            
            response = requests.post(
                "{}/api/generate".format(self.ollama_host),
                json={
                    "model": self.ollama_model,
                    "prompt": prompt,
                    "stream": False,
                    "options": {
                        "temperature": self.ai_temperature,
                        "top_p": 0.8,
                        "num_predict": self.ai_max_tokens
                    }
                },
                timeout=self.ai_timeout
            )
            
            if response.status_code == 200:
                result = response.json()
                understanding = result.get('response', '').strip()
                logger.info("Command AI understanding: %s", understanding)
                return understanding
            else:
                return "Executing {} at {} as commanded".format(action, location)
                
        except Exception as e:
            logger.error("Command AI understanding failed: %s", e)
            return "Standard execution of {} command".format(action)
    
    def _navigate_to_location(self, location: Dict) -> bool:
        """Navigate to target (x, y). Returns True if reached or no coords."""
        x = location.get("x") if isinstance(location, dict) else None
        y = location.get("y") if isinstance(location, dict) else None
        if x is None or y is None:
            logger.warning("No valid target coordinates (x, y) in location: %s", location)
            return False
        if not self.navigation:
            logger.warning("Navigation not available, skipping movement")
            return False
        logger.info("Helper navigating to obstacle at (%.2f, %.2f) — ensure both robots started at same origin", float(x), float(y))
        return self.navigation.navigate_to(float(x), float(y))

    def execute_investigation(self, location: Dict, ai_understanding: str):
        """Navigate to obstacle site, then execute investigation."""
        logger.info("Executing investigation at %s - %s", location, ai_understanding)
        # Publish Helper's own AI understanding in human-readable form
        self.report_status(
            "navigating_to_obstacle",
            location,
            action="investigation",
            command_received="investigation",
            ai_message=ai_understanding,
        )
        reached = self._navigate_to_location(location)
        # On-site investigation
        time.sleep(2)
        self.report_status("investigation_complete", location, action="investigation_complete", command_received="investigation")
    
    def execute_obstacle_removal(self, location: Dict, ai_understanding: str):
        """Navigate to obstacle site, then execute obstacle removal."""
        logger.info("Executing obstacle removal at %s - %s", location, ai_understanding)
        # Publish Helper's own AI understanding in human-readable form
        self.report_status(
            "navigating_to_obstacle",
            location,
            action="obstacle_removal",
            command_received="obstacle_removal",
            ai_message=ai_understanding,
        )
        reached = self._navigate_to_location(location)
        # On-site removal
        time.sleep(3)
        self.report_status("obstacle_removed", location, action="obstacle_removed", command_received="obstacle_removal")
    
    def execute_reroute(self, location: Dict, ai_understanding: str):
        """Navigate to location, then execute reroute."""
        logger.info("Executing reroute at %s - %s", location, ai_understanding)
        # Publish Helper's own AI understanding in human-readable form
        self.report_status(
            "navigating",
            location,
            action="reroute",
            command_received="reroute",
            ai_message=ai_understanding,
        )
        reached = self._navigate_to_location(location)
        time.sleep(1)
        self.report_status("reroute_complete", location, action="reroute_complete", command_received="reroute")
    
    def execute_monitor(self, location: Dict, ai_understanding: str):
        """Navigate to location, then execute monitoring."""
        logger.info("Executing monitoring at %s - %s", location, ai_understanding)
        # Publish Helper's own AI understanding in human-readable form
        self.report_status(
            "navigating",
            location,
            action="monitor",
            command_received="monitor",
            ai_message=ai_understanding,
        )
        reached = self._navigate_to_location(location)
        time.sleep(1)
        self.report_status("monitoring_active", location, action="monitoring_active", command_received="monitor")
    
    def execute_movement(self, direction: str, distance: float, speed: float) -> Dict[str, Any]:
        """Execute movement command"""
        logger.info("Moving %s for %sm at %s speed", direction, distance, speed)
        # Simulate movement
        time.sleep(1)
        return {"status": "completed", "direction": direction, "distance": distance}
    
    def execute_task_plan(self, plan: Dict[str, Any]) -> Dict[str, Any]:
        """Execute task according to AI plan"""
        logger.info("Executing task plan: %s", plan.get('steps', []))
        # Simulate task execution
        time.sleep(2)
        return {"status": "completed", "plan_executed": True}
    
    def report_status(self, status: str, location: Dict, action: str = None, command_received: str = None, ai_message: str = None):
        """Report status back to controller (includes action taken for monitoring)."""
        msg_to_publish = ai_message
        # If this status call did not pass a message explicitly, attach Helper's
        # latest AI understanding so monitor terminal always has readable context.
        if msg_to_publish is None and self._last_helper_ai_message:
            msg_to_publish = self._last_helper_ai_message
        status_message = {
            "robot_id": self.robot_id,
            "status": status,
            "location": location,
            "timestamp": datetime.now().isoformat(),
            "ai_model": self.ollama_model,
            "action_taken": action or status,
            "command_received": command_received
        }
        if msg_to_publish is not None:
            status_message["ai_message_received"] = msg_to_publish
        
        topic = "robots/{}/status".format(self.robot_id)
        self.mqtt_client.publish(topic, json.dumps(status_message), qos=1)
        logger.info("Reported status: %s (action_taken=%s)", status, action or status)

    def _run_flask(self):
        """Bind Flask; if FLASK_PORT is busy (old process), try next ports."""
        import errno
        port = int(self.flask_port)
        for _ in range(6):
            try:
                self.flask_port = port
                logger.info("Flask HTTP on 0.0.0.0:%s", port)
                self.flask_app.run(
                    host="0.0.0.0", port=port, debug=False, threaded=True, use_reloader=False
                )
                return
            except OSError as e:
                if getattr(e, "errno", None) in (errno.EADDRINUSE, 98) or "Address already in use" in str(e):
                    logger.warning("Flask port %s in use — trying %s (stop old helper or: pkill -f helper_robot_ai_service)", port, port + 1)
                    port += 1
                    continue
                logger.warning("Flask error: %s", e)
                return
        logger.warning("Flask HTTP disabled — no free port in range")
    
    def start(self):
        """Start the helper robot AI service"""
        try:
            logger.info("Starting Helper Robot AI Service...")
            logger.info("Using Ollama AI at %s with model %s", self.ollama_host, self.ollama_model)
            logger.info("Flask service (initial port %s)", self.flask_port)
            
            flask_thread = threading.Thread(target=self._run_flask)
            flask_thread.daemon = True
            flask_thread.start()
            
            # Keep MQTT running
            while True:
                time.sleep(1)
                
        except KeyboardInterrupt:
            logger.info("Helper Robot AI stopped by user")
        except Exception as e:
            logger.error("Helper Robot AI error: %s", e)

if __name__ == "__main__":
    helper_ai = HelperRobotAIService()
    try:
        helper_ai.start()
    except KeyboardInterrupt:
        logger.info("Helper Robot AI stopped by user")
    except Exception as e:
        logger.error("Helper Robot AI error: %s", e)

