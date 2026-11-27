"""
Browser 3D Viewer for Command-Velocity Balance Bot.

Runs the newest trained policy from cmd_mission/runs/ and streams 3D poses
to a three.js web page. Automatically hot-reloads every time your training
process saves an updated best_model.zip or checkpoint!

Usage (run in a separate terminal while train_cmd.py is running):
    python cmd_mission/web_viewer_cmd.py

Then open in your browser:
    http://localhost:8000
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import threading
import time
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from stable_baselines3 import PPO

# Ensure project root in sys.path
ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cmd_mission.env_cmd import BalanceBotCmdEnv, DEFAULT_XML_PATH

MESH_DIR = DEFAULT_XML_PATH.parent / "meshes"
WEB_DIR = ROOT / "web"
BODIES = ["chassis", "left_wheel_link", "right_wheel_link"]


def _json_default(obj):
    if isinstance(obj, (np.floating, np.float32, np.float64)):
        return float(obj)
    if isinstance(obj, (np.integer, np.int32, np.int64)):
        return int(obj)
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    return str(obj)


def visual_geoms() -> list[dict]:
    """Mesh geoms from the MJCF with their pose in the parent body frame."""
    root = ET.parse(DEFAULT_XML_PATH).getroot()
    mesh_files = {m.get("name"): m.get("file") for m in root.iter("mesh")}
    out = []
    for body in root.iter("body"):
        for g in body.findall("geom"):
            if g.get("class") == "visual":
                out.append({
                    "body": body.get("name"),
                    "file": mesh_files[g.get("mesh")],
                    "pos": [float(v) for v in g.get("pos", "0 0 0").split()],
                    "rgba": [float(v) for v in g.get("rgba", "1 1 1 1").split()],
                })
    return out


class CmdSim:
    def __init__(self, model_arg: str | None = None):
        self.model_arg = model_arg
        self.env = BalanceBotCmdEnv(render_mode=None, domain_rand=None)
        self.policy: PPO | None = None
        self.policy_path: Path | None = None
        self.policy_mtime: float = 0.0
        self.lock = threading.Lock()
        self.state: dict = {}
        self.push_force = 0.0
        self.push_steps = 0
        self.reset_request = False
        self.episode = 0
        self.last_returns: list[float] = []

        # Cyclic test commands to demonstrate capabilities in browser
        self.commands = [
            (0.0, 0.0),
            (0.3, 0.0),
            (-0.3, 0.0),
            (0.0, 0.6),
            (0.0, -0.6),
        ]
        self.cmd_idx = 0

    def _find_policy(self) -> Path | None:
        if self.model_arg:
            return Path(self.model_arg)
        # Find newest best_model.zip in cmd_mission/runs/
        candidates = list(Path("cmd_mission/runs").glob("**/best_model.zip"))
        if not candidates:
            candidates = list(Path("cmd_mission/runs").glob("**/*.zip"))
        if not candidates:
            return None
        return max(candidates, key=lambda p: p.stat().st_mtime)

    def _maybe_reload(self):
        path = self._find_policy()
        if path is None or not path.exists():
            return
        mtime = path.stat().st_mtime
        if path == self.policy_path and mtime == self.policy_mtime:
            return
        try:
            time.sleep(0.1)  # Ensure write is flushed
            new_policy = PPO.load(str(path), device="cpu")
            self.policy = new_policy
            self.policy_path = path
            self.policy_mtime = mtime
            print(f"\n[Browser Viewer] Reloaded latest policy: {path.name} (mtime={mtime})")
        except Exception as e:
            # File may be mid-write by EvalCallback
            pass

    def run(self):
        obs, _ = self.env.reset()
        ep_ret, ep_len = 0.0, 0
        last_check = 0.0
        dt = 0.01  # 100 Hz
        next_t = time.perf_counter()
        cmd_step = 0

        while True:
            now = time.perf_counter()
            if now - last_check > 2.0:
                self._maybe_reload()
                last_check = now

            # Switch command every 200 steps (~2 seconds)
            if cmd_step % 200 == 0:
                v, y = self.commands[self.cmd_idx % len(self.commands)]
                self.cmd_idx += 1
                self.env._cmd_vel = v
                self.env._cmd_yaw = y
                obs[4] = v
                obs[5] = y
            cmd_step += 1

            # Handle interactive push button from web UI
            if self.push_steps > 0:
                self.env.data.xfrc_applied[self.env._chassis_id, 0] = self.push_force
                self.push_steps -= 1

            if self.policy is not None:
                action, _ = self.policy.predict(obs, deterministic=True)
            else:
                action = np.zeros(2, dtype=np.float32)

            obs, reward, terminated, truncated, info = self.env.step(action)
            self.env.data.xfrc_applied[self.env._chassis_id, :] = 0.0
            ep_ret += reward
            ep_len += 1

            with self.lock:
                d = self.env.data
                self.state = {
                    "bodies": {b: {"pos": [float(x) for x in d.body(b).xpos], "quat": [float(x) for x in d.body(b).xquat]} for b in BODIES},
                    "t": float(round(ep_len * dt, 2)),
                    "episode": int(self.episode),
                    "return": float(round(ep_ret, 1)),
                    "pitch_err_deg": float(round(float(np.degrees(info["pitch_err"])), 2)),
                    "pitch_eq_deg": float(round(float(np.degrees(self.env.pitch_eq)), 2)),
                    "speed": float(round(float(info["vel_actual"]), 3)),
                    "torque": [float(round(float(a), 3)) for a in action],
                    "policy": f"{self.policy_path.name} (Cmd: v={self.env._cmd_vel:.2f}, yaw={self.env._cmd_yaw:.2f})" if self.policy_path else "Waiting for weights...",
                    "last_returns": [float(r) for r in self.last_returns[-5:]],
                    "fell": False,
                }

            if terminated or truncated or self.reset_request:
                with self.lock:
                    self.state["fell"] = bool(terminated)
                self.last_returns.append(float(round(ep_ret, 1)))
                self.episode += 1
                self.reset_request = False
                if terminated:
                    time.sleep(0.5)
                obs, _ = self.env.reset()
                ep_ret, ep_len = 0.0, 0
                cmd_step = 0
                next_t = time.perf_counter()

            next_t += dt
            sleep_time = next_t - time.perf_counter()
            if sleep_time > 0:
                time.sleep(sleep_time)

    def snapshot(self) -> dict:
        with self.lock:
            return dict(self.state)


def make_handler(sim: CmdSim, geoms: list[dict]):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body: bytes, ctype: str, code: int = 200):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send((WEB_DIR / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/config":
                self._send(json.dumps({"geoms": geoms}).encode(), "application/json")
            elif self.path.startswith("/meshes/"):
                f = MESH_DIR / Path(self.path).name
                if f.is_file():
                    self._send(f.read_bytes(), "application/octet-stream")
                else:
                    self._send(b"not found", "text/plain", 404)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                try:
                    while True:
                        snap = sim.snapshot()
                        if snap and "bodies" in snap:
                            self.wfile.write(f"data: {json.dumps(snap, default=_json_default)}\n\n".encode())
                            self.wfile.flush()
                        time.sleep(1 / 50)
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass
            else:
                self._send(b"not found", "text/plain", 404)

        def do_POST(self):
            if self.path == "/push":
                sim.push_force = float(np.random.choice([-1, 1]) * np.random.uniform(2.0, 3.5))
                sim.push_steps = 10
            elif self.path == "/reset":
                sim.reset_request = True
            self._send(b"ok", "text/plain")

    return Handler


def main():
    parser = argparse.ArgumentParser(description="Browser 3D Viewer for Command-Velocity Balance Bot")
    parser.add_argument("--model", default=None, help="Policy .zip path (default: newest in cmd_mission/runs/)")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=9000)
    args = parser.parse_args()

    print("=" * 65)
    print("  Command-Velocity Balance Bot - Browser 3D Viewer")
    print(f"  Watching for checkpoints in cmd_mission/runs/...")
    print(f"  Open in your browser: http://localhost:{args.port}")
    print("=" * 65)

    sim = CmdSim(args.model)
    threading.Thread(target=sim.run, daemon=True).start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(sim, visual_geoms()))
    server.daemon_threads = True
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping web viewer.")


if __name__ == "__main__":
    main()

