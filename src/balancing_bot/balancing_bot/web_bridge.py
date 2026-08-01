#!/usr/bin/env python3
"""
Web Server and ROS 2 Bridge for Self-Balancing Robot.
Serves a beautiful Pokemon-themed web dashboard for:
- Live PID tuning (Kp, Ki, Kd)
- Teleoperation control (virtual joystick / buttons)
- Monitoring live Pitch telemetry and PID output.

Requires: pip install flask flask-socketio eventlet
"""
import os
import sys
import threading
import time
import math
from flask import Flask, render_template_string
from flask_socketio import SocketIO, emit
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter


# ---------- ROS 2 Node ----------
class WebBridgeNode(Node):
    def __init__(self):
        super().__init__('web_bridge_node', namespace='balancer')
        
        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.battle_pub = self.create_publisher(Twist, '/balancer/battle_move', 10)
        
        # Subscribers for diagnostics
        self.pitch_sub = self.create_subscription(
            Float64, '/balancer/pitch', self.pitch_callback, 10)
        self.output_sub = self.create_subscription(
            Float64, '/balancer/pid_output', self.output_callback, 10)
        self.health_sub = self.create_subscription(
            Float64, '/balancer/battle_health', self.health_callback, 10)
            
        self.latest_pitch = 0.0
        self.latest_output = 0.0
        self.latest_health = 100.0
        
    def pitch_callback(self, msg):
        self.latest_pitch = msg.data
        
    def output_callback(self, msg):
        self.latest_output = msg.data

    def health_callback(self, msg):
        self.latest_health = msg.data

    def set_pid_parameters(self, kp, ki, kd):
        import subprocess
        try:
            subprocess.run(["ros2", "param", "set", "/balancer/balancer_controller", "Kp", str(float(kp))], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.run(["ros2", "param", "set", "/balancer/balancer_controller", "Ki", str(float(ki))], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.run(["ros2", "param", "set", "/balancer/balancer_controller", "Kd", str(float(kd))], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            self.get_logger().error(f"Failed to set params via subprocess: {e}")

    def send_cmd(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def trigger_battle_move(self, move_id):
        msg = Twist()
        msg.linear.x = float(move_id)
        self.battle_pub.publish(msg)


# ---------- Flask & SocketIO Server ----------
app = Flask(__name__)
app.config['SECRET_KEY'] = 'pika_pika_pi'
socketio = SocketIO(app, cors_allowed_origins="*")

# In-memory PID states (default)
pid_state = {"Kp": 100.0, "Ki": 1.0, "Kd": 5.0}

HTML_TEMPLATE = """
<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <title>Poké-Balance Dashboard</title>
    <link href="https://fonts.googleapis.com/css2?family=Outfit:wght@400;600;800&family=Press+Start+2P&display=swap" rel="stylesheet">
    <style>
        :root {
            --poke-red: #ff1c1c;
            --poke-yellow: #ffcb05;
            --poke-blue: #3b4cca;
            --poke-dark: #121214;
            --poke-panel: rgba(30, 30, 38, 0.7);
            --neon-blue: #00f0ff;
            --neon-red: #ff0055;
            --neon-green: #39ff14;
        }

        body {
            margin: 0;
            background: linear-gradient(135deg, #0f0c1b 0%, #151124 50%, #050508 100%);
            color: #ffffff;
            font-family: 'Outfit', sans-serif;
            overflow-x: hidden;
            display: flex;
            flex-direction: column;
            align-items: center;
            min-height: 100vh;
        }

        header {
            width: 100%;
            padding: 20px 0;
            background: rgba(0, 0, 0, 0.4);
            border-bottom: 3px solid var(--poke-yellow);
            text-align: center;
            box-shadow: 0 4px 20px rgba(255, 203, 5, 0.2);
            position: relative;
        }

        h1 {
            font-family: 'Press Start 2P', monospace;
            font-size: 24px;
            color: var(--poke-yellow);
            text-shadow: 3px 3px 0px var(--poke-blue), -1px -1px 0px var(--poke-blue), 1px -1px 0px var(--poke-blue), -1px 1px 0px var(--poke-blue);
            margin: 0;
            letter-spacing: 2px;
        }

        .subtitle {
            font-size: 14px;
            color: #8a8d9a;
            margin-top: 8px;
            letter-spacing: 1px;
            text-transform: uppercase;
        }

        .container {
            max-width: 1200px;
            width: 95%;
            margin: 40px 0;
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 30px;
        }

        @media (max-width: 900px) {
            .container {
                grid-template-columns: 1fr;
            }
        }

        .card {
            background: var(--poke-panel);
            backdrop-filter: blur(12px);
            border: 2px solid rgba(255, 255, 255, 0.05);
            border-radius: 20px;
            padding: 30px;
            box-shadow: 0 10px 30px rgba(0, 0, 0, 0.5);
            transition: all 0.3s ease;
            position: relative;
            overflow: hidden;
        }

        .card::before {
            content: '';
            position: absolute;
            top: 0;
            left: 0;
            width: 4px;
            height: 100%;
            background: var(--poke-yellow);
        }

        .card.pid-card::before {
            background: var(--poke-red);
        }

        .card.teleop-card::before {
            background: var(--poke-blue);
        }

        .card:hover {
            transform: translateY(-5px);
            box-shadow: 0 15px 40px rgba(0, 240, 255, 0.15);
            border-color: rgba(0, 240, 255, 0.2);
        }

        h2 {
            font-family: 'Press Start 2P', monospace;
            font-size: 14px;
            color: #ffffff;
            margin-top: 0;
            margin-bottom: 25px;
            display: flex;
            align-items: center;
            gap: 10px;
        }

        /* PID Tuning Styles */
        .tuning-group {
            margin-bottom: 25px;
        }

        .tuning-group label {
            display: flex;
            justify-content: space-between;
            font-size: 16px;
            font-weight: 600;
            margin-bottom: 10px;
            color: #c9cddb;
        }

        .tuning-group label span {
            font-family: 'Press Start 2P', monospace;
            font-size: 12px;
            color: var(--poke-yellow);
        }

        .slider {
            -webkit-appearance: none;
            width: 100%;
            height: 8px;
            border-radius: 4px;
            background: #252431;
            outline: none;
            transition: background 0.3s;
        }

        .slider::-webkit-slider-thumb {
            -webkit-appearance: none;
            appearance: none;
            width: 24px;
            height: 24px;
            border-radius: 50%;
            background: var(--poke-red);
            cursor: pointer;
            box-shadow: 0 0 10px var(--poke-red);
            border: 2px solid #ffffff;
            transition: transform 0.1s;
        }

        .slider::-webkit-slider-thumb:hover {
            transform: scale(1.2);
        }

        /* Teleop Joystick Styles */
        .joystick-container {
            display: flex;
            flex-direction: column;
            align-items: center;
            justify-content: center;
            height: 250px;
        }

        .dpad {
            display: grid;
            grid-template-columns: 60px 60px 60px;
            grid-template-rows: 60px 60px 60px;
            gap: 10px;
        }

        .dbtn {
            background: #252431;
            border: 2px solid rgba(255, 255, 255, 0.1);
            color: #ffffff;
            font-size: 20px;
            border-radius: 12px;
            cursor: pointer;
            display: flex;
            align-items: center;
            justify-content: center;
            transition: all 0.2s;
            user-select: none;
        }

        .dbtn:hover {
            background: var(--poke-blue);
            box-shadow: 0 0 15px var(--poke-blue);
            transform: scale(1.05);
            border-color: var(--neon-blue);
        }

        /* Health bar stylesheet */
        .health-container {
            margin: 20px 0;
            background: #252431;
            border: 2px solid #ffffff;
            border-radius: 10px;
            overflow: hidden;
            height: 24px;
            box-shadow: 0 0 10px rgba(0, 0, 0, 0.5);
            position: relative;
        }

        .health-bar {
            height: 100%;
            width: 100%;
            background: linear-gradient(90deg, #39ff14, #7fff00);
            box-shadow: 0 0 15px #39ff14;
            transition: width 0.3s ease;
        }

        .health-text {
            position: absolute;
            width: 100%;
            height: 100%;
            top: 0;
            left: 0;
            display: flex;
            align-items: center;
            justify-content: center;
            font-family: 'Press Start 2P', monospace;
            font-size: 10px;
            color: #ffffff;
            text-shadow: 1px 1px 2px #000;
        }

        /* Battle moves list stylesheet */
        .moves-grid {
            display: grid;
            grid-template-columns: 1fr 1fr;
            gap: 15px;
            margin-top: 20px;
        }

        .move-btn {
            background: #1e1d2a;
            border: 2px solid var(--poke-yellow);
            color: #ffffff;
            font-family: 'Outfit', sans-serif;
            font-weight: 800;
            font-size: 13px;
            padding: 12px;
            border-radius: 12px;
            cursor: pointer;
            transition: all 0.2s;
            text-transform: uppercase;
            letter-spacing: 1px;
            display: flex;
            flex-direction: column;
            align-items: center;
        }

        .move-btn span {
            font-size: 9px;
            font-family: 'Press Start 2P', monospace;
            color: #8a8d9a;
            margin-top: 4px;
        }

        .move-btn:hover {
            background: var(--poke-yellow);
            color: var(--poke-dark);
            box-shadow: 0 0 15px var(--poke-yellow);
            transform: scale(1.05);
        }

        .move-btn.iron-btn {
            border-color: var(--neon-blue);
        }
        .move-btn.iron-btn:hover {
            background: var(--neon-blue);
            color: var(--poke-dark);
            box-shadow: 0 0 15px var(--neon-blue);
        }

        .move-btn.heal-btn {
            border-color: var(--neon-red);
        }
        .move-btn.heal-btn:hover {
            background: var(--neon-red);
            color: #ffffff;
            box-shadow: 0 0 15px var(--neon-red);
        }

        .dbtn:active {
            transform: scale(0.95);
        }

        .dbtn.center-btn {
            background: var(--poke-red);
            border-color: #ffffff;
        }

        .dbtn.center-btn:hover {
            background: #d11515;
            box-shadow: 0 0 15px var(--poke-red);
        }

        /* Pokeball Loading Indicator */
        .pokeball {
            width: 50px;
            height: 50px;
            background: linear-gradient(to bottom, var(--poke-red) 50%, white 50%);
            border-radius: 50%;
            border: 3px solid #121214;
            position: relative;
            animation: spin 3s linear infinite;
            margin: 20px auto;
        }

        .pokeball::before {
            content: '';
            position: absolute;
            width: 100%;
            height: 4px;
            background: #121214;
            top: calc(50% - 2px);
        }

        .pokeball::after {
            content: '';
            position: absolute;
            width: 14px;
            height: 14px;
            background: white;
            border: 3px solid #121214;
            border-radius: 50%;
            top: calc(50% - 10px);
            left: calc(50% - 10px);
        }

        /* Telemetry Fields */
        .telemetry-row {
            display: flex;
            justify-content: space-between;
            margin-bottom: 15px;
            padding-bottom: 15px;
            border-bottom: 1px solid rgba(255, 255, 255, 0.05);
        }

        .telemetry-label {
            font-weight: 600;
            color: #8a8d9a;
        }

        .telemetry-value {
            font-family: 'Press Start 2P', monospace;
            font-size: 12px;
            color: var(--neon-green);
            text-shadow: 0 0 5px rgba(57, 255, 20, 0.5);
        }

        @keyframes spin {
            from { transform: rotate(0deg); }
            to { transform: rotate(360deg); }
        }
    </style>
</head>
<body>

    <header>
        <h1>Poké-Balance</h1>
        <div class="subtitle">Self-Balancing Robot Battle Terminal</div>
    </header>

    <div class="pokeball"></div>

    <div class="container">
        
        <!-- Live PID Tuning Card -->
        <div class="card pid-card">
            <h2>🔴 GYM LEADER PARAMETERS</h2>
            
            <div class="tuning-group">
                <label>PROPORTIONAL (Kp) <span id="kp-val">180.0</span></label>
                <input type="range" class="slider" id="kp-slider" min="10" max="300" value="180" step="1">
            </div>

            <div class="tuning-group">
                <label>INTEGRAL (Ki) <span id="ki-val">8.0</span></label>
                <input type="range" class="slider" id="ki-slider" min="0" max="25" value="8" step="0.1">
            </div>

            <div class="tuning-group">
                <label>DERIVATIVE (Kd) <span id="kd-val">15.0</span></label>
                <input type="range" class="slider" id="kd-slider" min="0" max="40" value="15" step="0.1">
            </div>
            
            <!-- Pokémon Move Selection Actions -->
            <h2 style="margin-top: 30px;">⚡ PIKACHU BATTLE MOVES</h2>
            <div class="moves-grid">
                <button class="move-btn" onclick="useMove(1)">
                    ⚡ SWIFT
                    <span>Speed Boost</span>
                </button>
                <button class="move-btn iron-btn" onclick="useMove(2)">
                    🛡️ IRON DEFENSE
                    <span>Stiffen PID</span>
                </button>
                <button class="move-btn heal-btn" onclick="useMove(3)">
                    🍒 ORAN BERRY
                    <span>Restore HP</span>
                </button>
            </div>
        </div>

        <!-- Telemetry & Teleop Card -->
        <div class="card teleop-card">
            <h2>🔵 BATTLE FIELD STATUS</h2>
            
            <div class="health-container">
                <div class="health-bar" id="health-bar" style="width: 100%;"></div>
                <div class="health-text" id="health-text">HP: 100/100</div>
            </div>
            
            <div class="telemetry-row">
                <span class="telemetry-label">Battle State:</span>
                <span class="telemetry-value" id="status-display" style="color: var(--poke-yellow); text-shadow: none;">READY...</span>
            </div>
            
            <div class="telemetry-row">
                <span class="telemetry-label">IMU Pitch (Tilt):</span>
                <span class="telemetry-value" id="pitch-display">0.000 rad</span>
            </div>

            <div class="telemetry-row">
                <span class="telemetry-label">PID Balance Cmd:</span>
                <span class="telemetry-value" id="output-display" style="color: var(--neon-blue); text-shadow: 0 0 5px rgba(0, 240, 255, 0.5);">0.00</span>
            </div>

            <div class="joystick-container">
                <div class="dpad">
                    <div></div>
                    <button class="dbtn" id="btn-up">▲</button>
                    <div></div>
                    <button class="dbtn" id="btn-left">◀</button>
                    <button class="dbtn center-btn" id="btn-stop">🛑</button>
                    <button class="dbtn" id="btn-right">▶</button>
                    <div></div>
                    <button class="dbtn" id="btn-down">▼</button>
                    <div></div>
                </div>
            </div>
        </div>

    </div>

    <script src="https://cdnjs.cloudflare.com/ajax/libs/socketio/4.0.1/socketio.js"></script>
    <script>
        const socket = io();

        // PID Controls
        const sliders = {
            Kp: document.getElementById('kp-slider'),
            Ki: document.getElementById('ki-slider'),
            Kd: document.getElementById('kd-slider')
        };
        const displays = {
            Kp: document.getElementById('kp-val'),
            Ki: document.getElementById('ki-val'),
            Kd: document.getElementById('kd-val')
        };

        function updatePID() {
            const Kp = parseFloat(sliders.Kp.value);
            const Ki = parseFloat(sliders.Ki.value);
            const Kd = parseFloat(sliders.Kd.value);
            
            displays.Kp.textContent = Kp.toFixed(1);
            displays.Ki.textContent = Ki.toFixed(1);
            displays.Kd.textContent = Kd.toFixed(1);

            socket.emit('update_pid', { Kp, Ki, Kd });
        }

        Object.values(sliders).forEach(slider => {
            slider.addEventListener('input', updatePID);
        });

        // Trigger Battle moves
        function useMove(moveId) {
            socket.emit('trigger_move', { move_id: moveId });
        }

        // Teleoperation
        function sendCmd(linear, angular) {
            socket.emit('drive_cmd', { linear, angular });
        }

        const btnEvents = {
            'btn-up': [1.5, 0.0],
            'btn-down': [-1.5, 0.0],
            'btn-left': [0.0, 1.2],
            'btn-right': [0.0, -1.2],
            'btn-stop': [0.0, 0.0]
        };

        Object.entries(btnEvents).forEach(([btnId, [lin, ang]]) => {
            const btn = document.getElementById(btnId);
            btn.addEventListener('mousedown', () => sendCmd(lin, ang));
            btn.addEventListener('touchstart', (e) => { e.preventDefault(); sendCmd(lin, ang); });
        });

        // Release buttons
        const btns = ['btn-up', 'btn-down', 'btn-left', 'btn-right'];
        btns.forEach(btnId => {
            const btn = document.getElementById(btnId);
            btn.addEventListener('mouseup', () => sendCmd(0.0, 0.0));
            btn.addEventListener('mouseleave', () => sendCmd(0.0, 0.0));
            btn.addEventListener('touchend', () => sendCmd(0.0, 0.0));
        });

        // Receive telemetry
        socket.on('telemetry', (data) => {
            document.getElementById('pitch-display').textContent = data.pitch.toFixed(3) + ' rad';
            document.getElementById('output-display').textContent = data.output.toFixed(2);
            
            // Update Battle Health bar
            const health = data.health || 0.0;
            const healthBar = document.getElementById('health-bar');
            const healthText = document.getElementById('health-text');
            const statusDisplay = document.getElementById('status-display');
            
            healthBar.style.width = health.toFixed(0) + '%';
            healthText.textContent = `HP: ${health.toFixed(0)}/100`;
            
            // Adjust bar colors dynamically
            if (health > 50) {
                healthBar.style.background = 'linear-gradient(90deg, #39ff14, #7fff00)';
                healthBar.style.boxShadow = '0 0 15px #39ff14';
            } else if (health > 20) {
                healthBar.style.background = 'linear-gradient(90deg, #ffa500, #ff8c00)';
                healthBar.style.boxShadow = '0 0 15px #ffa500';
            } else {
                healthBar.style.background = 'linear-gradient(90deg, #ff0000, #ff4500)';
                healthBar.style.boxShadow = '0 0 15px #ff0000';
            }
            
            // Update Status Messages
            if (health <= 0) {
                statusDisplay.textContent = '❌ PIKACHU FAINTED!';
                statusDisplay.style.color = 'var(--poke-red)';
            } else if (Math.abs(data.pitch) > 0.35) {
                statusDisplay.textContent = '⚠️ PIKACHU IS STRUGGLING!';
                statusDisplay.style.color = 'var(--poke-red)';
            } else {
                statusDisplay.textContent = '🟢 PIKACHU IS BALANCING!';
                statusDisplay.style.color = 'var(--neon-green)';
            }
        });
    </script>
</body>
</html>
"""

@app.route('/')
def index():
    return render_template_string(HTML_TEMPLATE)

@socketio.on('update_pid')
def handle_pid(data):
    kp = data.get('Kp', 100.0)
    ki = data.get('Ki', 1.0)
    kd = data.get('Kd', 5.0)
    ros_node.set_pid_parameters(kp, ki, kd)

@socketio.on('drive_cmd')
def handle_drive(data):
    linear = data.get('linear', 0.0)
    angular = data.get('angular', 0.0)
    ros_node.get_logger().info(f"SocketIO received drive command: lin={linear}, ang={angular}")
    ros_node.send_cmd(linear, angular)


@socketio.on('trigger_move')
def handle_move(data):
    move_id = data.get('move_id', 0)
    ros_node.trigger_battle_move(move_id)


def ros2_spin():
    rclpy.spin(ros_node)


def main(args=None):
    # Initialize ROS2
    rclpy.init(args=args)
    global ros_node
    ros_node = WebBridgeNode()
    
    # Run ROS2 node in a background thread
    ros_thread = threading.Thread(target=ros2_spin, daemon=True)
    ros_thread.start()
    
    # Broadcast live telemetry back to the page
    def telemetry_loop():
        while rclpy.ok():
            socketio.emit('telemetry', {
                'pitch': ros_node.latest_pitch,
                'output': ros_node.latest_output,
                'health': ros_node.latest_health
            })
            time.sleep(0.05)
            
    telemetry_thread = threading.Thread(target=telemetry_loop, daemon=True)
    telemetry_thread.start()
    
    # Auto-open browser after 1 second
    import webbrowser
    def open_browser():
        time.sleep(1.0)
        webbrowser.open("http://localhost:5000")
        
    browser_thread = threading.Thread(target=open_browser, daemon=True)
    browser_thread.start()
    
    # Run Web Server
    socketio.run(app, host='0.0.0.0', port=5000)

if __name__ == '__main__':
    main()
