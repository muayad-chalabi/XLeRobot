#!/usr/bin/env python3
"""XLeRobot web control: digital twin (MuJoCo) + keyboard / gamepad / Joy-Con teleop + browser view,
and optionally the real robot.

    python3 variants/twin/twin.py --variant lite          # default | lite | max; then open http://localhost:8900
    python3 variants/twin/twin.py --variant max --real    # drive the real robot; the twin mirrors it
    python3 variants/twin/twin.py --variant max --real-sim   # the same on simulated buses
    python3 variants/twin/twin.py --viewer                # also open MuJoCo's own viewer window
    python3 variants/twin/twin.py --no-joycons            # no Joy-Cons (keyboard and gamepads only)

Gamepads are read by the browser (Gamepad API). Joy-Cons are read on this computer with joy_station's
reader (hid-nintendo / evdev): pair them over Bluetooth; they are picked up whenever they connect.
"""
import argparse
import asyncio
import hashlib
import http
import json
import logging
import math
import mimetypes
import os
import threading
import time

import mujoco
import numpy as np
import websockets
from websockets.datastructures import Headers
from websockets.http11 import Response

from control import ARM_JOINTS, Teleop
from model import VARIANTS, build

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
CTRL_RATE = 50.0        # Hz: teleop + IK (joy_station runs at 60 Hz)
PHYS_CHUNK = 0.01       # s of physics per real-time sync
WHEEL_TEST_MAX_S = 20.0  # a manual calibration test auto-stops after this long, in case the page disconnects
AUTOCAL_SETTLE_S = 0.5   # per step: let the servo's velocity loop settle before reading it back
AUTOCAL_ITERS = 3        # correction passes per wheel/direction (converges fast: the response is near-linear)


class Twin:
    def __init__(self, joycons=None, native_viewer=False, variant="lite", scene=None, real=None):
        """real: None, or {"sim": None | sim spec string} to drive the real robot (robot.py)."""
        self.spec, self.m, self.meta = build(variant, scene)
        self.z = self.meta["z"]
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.teleop = Teleop(self.meta["config"], self.meta, joycons)
        self.holonomic = self.teleop.base.holonomic
        self.act = {m.actuator(i).name: i for i in range(m.nu)}
        self.pads = {}                  # client id -> {pad index: state}
        self.qadr = {m.joint(i).name: m.jnt_qposadr[i] for i in range(m.njnt)}
        self.lock = threading.Lock()     # MjData + held keys
        self.tlock = threading.Lock()    # teleop state
        self.keys = {}                  # client id -> set of held keys
        self.native_viewer = native_viewer
        self.running = True
        self.rtf = 1.0
        self.robot = self.link = None
        self.wheel_test = None          # None, or {wheel_name: rad/s} while a manual calibration test is running
        self.wheel_test_started = 0.0
        self.wheel_autocal = None       # None, or {"running", "current", "log"} while auto-calibrating
        self._autocal_stop = threading.Event()
        if real is not None:
            from real import RealLink
            from robot import Robot, sim_ports
            ranges = {n: float(np.ptp(m.jnt_range[m.joint(mo["joint"]).id])) for n, mo in self.meta["motors"].items()
                      if mo["kind"] == "joint"}
            self.robot = Robot(self.meta["variant"], 2 * math.pi * self.z["mm_per_rad"], self.z["travel_mm"], ranges,
                               sim=sim_ports(real["sim"], self.meta["variant"]) if real.get("sim") else None)
            self.link = RealLink(self.teleop, self.robot, self.meta, self.m)
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        keep = None
        if self.link:                    # real robot: only the twin's base pose resets, the motors stay put
            keep = ({s: dict(a.q) for s, a in self.teleop.arms.items()}, dict(self.teleop.z), dict(self.teleop.head))
        self.teleop.reset()
        self.wheel_test = None
        self.wheel_autocal = None
        self._autocal_stop.set()
        if keep:
            for s, a in self.teleop.arms.items():
                a.q = keep[0][s]
            self.teleop.z, self.teleop.head = keep[1], keep[2]
        for side in ("left", "right"):
            for jn in ARM_JOINTS:
                d.qpos[self.qadr[f"{side}_{jn}"]] = self.teleop.arms[side].q[jn]
        for name, v in self.teleop.head.items():
            d.qpos[self.qadr[name]] = v
        for ax in self.z["axes"]:
            zt = self.teleop.z[ax["name"]]
            d.qpos[self.qadr[ax["joint"]]] = zt
            for tj, sgn in ax["turns"]:      # screw / pinion angle that goes with it
                d.qpos[self.qadr[tj]] = sgn * zt * 1000 / self.z["mm_per_rad"]
        self._apply()
        mujoco.mj_forward(m, d)

    def _apply(self):
        d, a, t = self.d, self.act, self.teleop
        for name, w in t.wheels.items():          # spool: the drive; holonomic: the wheels just spin along
            d.ctrl[a[name]] = w
        if self.holonomic:
            d.ctrl[a["base_vx"]], d.ctrl[a["base_vy"]], d.ctrl[a["base_wz"]] = t.base.v, t.base.vy, t.base.w
        for name, v in t.head.items():
            d.ctrl[a[name]] = v
        for ax in self.z["axes"]:
            for name in ax["actuators"]:
                d.ctrl[a[name]] = t.z[ax["name"]]
        for side, arm in t.arms.items():
            for jn in ARM_JOINTS:
                d.ctrl[a[f"{side}_{jn}"]] = arm.q[jn]

    def held_keys(self):
        with self.lock:
            return set().union(*self.keys.values()) if self.keys else set()

    def _apply_wheel_test(self):
        """Call with tlock held, right after teleop.update(): overrides teleop.wheels for a calibration
        test (--real only), so both the real motors (via RealLink) and the twin's simulated wheels show it."""
        if self.wheel_test is None:
            return
        if time.monotonic() - self.wheel_test_started > WHEEL_TEST_MAX_S:
            self.wheel_test = None
            return
        self.teleop.wheels = dict(self.wheel_test)

    def gamepads(self):
        with self.lock:
            return {f"{c}:{i}": p for c, pads in self.pads.items() for i, p in pads.items()}

    def advance(self, seconds, keys=()):
        """Run teleop + physics for `seconds` of sim time as fast as possible (tests, scripts)."""
        m, d = self.m, self.d
        n_sub = max(1, round(1.0 / CTRL_RATE / m.opt.timestep))
        for _ in range(max(1, round(seconds * CTRL_RATE))):
            self.teleop.set_gamepads(self.gamepads())
            self.teleop.update(1.0 / CTRL_RATE, set(keys))
            self._apply_wheel_test()
            if self.link:
                self.link.after_update()
            self._apply()
            for _ in range(n_sub):
                mujoco.mj_step(m, d)

    def control_loop(self):
        """Inputs -> commands at CTRL_RATE in its own thread: a hard IK solve must not stall the physics."""
        period, nxt = 1.0 / CTRL_RATE, time.perf_counter()
        while self.running:
            keys = self.held_keys()
            with self.tlock:
                self.teleop.set_gamepads(self.gamepads())
                self.teleop.update(period, keys)
                self._apply_wheel_test()
                if self.link:
                    self.link.after_update()
            nxt += period
            time.sleep(max(0.0, nxt - time.perf_counter()))
            if time.perf_counter() - nxt > 0.5:
                nxt = time.perf_counter()

    def loop(self):
        """Physics in real time; applies the latest commands every PHYS_CHUNK seconds."""
        m, d = self.m, self.d
        n_sub = max(1, round(PHYS_CHUNK / m.opt.timestep))
        viewer = None
        if self.native_viewer:
            from mujoco import viewer as mj_viewer
            viewer = mj_viewer.launch_passive(m, d)
        wall0, sim0 = time.perf_counter(), d.time
        rtf_wall, rtf_sim = wall0, d.time
        while self.running:
            with self.lock:
                with self.tlock:
                    self._apply()
                for _ in range(n_sub):
                    mujoco.mj_step(m, d)
            if viewer is not None:
                if not viewer.is_running():
                    viewer = None
                else:
                    with self.lock:
                        viewer.sync()
            now = time.perf_counter()
            if now - rtf_wall > 1.0:
                self.rtf = (d.time - rtf_sim) / (now - rtf_wall)
                rtf_wall, rtf_sim = now, d.time
            ahead = (d.time - sim0) - (now - wall0)
            if ahead > 0:
                time.sleep(ahead)
            elif ahead < -0.25:          # can't keep up: don't try to catch up in a burst
                wall0, sim0 = now, d.time

    # ------------------------------------------------------------------ messages
    def handle(self, client, msg):
        """Returns a reply for this client, or None."""
        kind = msg.get("type")
        if kind in ("real_wheel_test_start", "real_wheel_test_stop", "real_wheel_trim_set", "real_wheel_trim_reset"):
            if not self.link:
                return {"type": "error", "message": "not connected to the real robot (start with --real)"}
            with self.tlock:
                errs = self._wheel_cal(msg)
            return {"type": "real_result", "request": kind, "errors": errs}
        if kind == "real_wheel_autocal_start":
            if not self.link:
                return {"type": "error", "message": "not connected to the real robot (start with --real)"}
            errs = self._start_autocal(msg)
            return {"type": "real_result", "request": kind, "errors": errs}
        if kind == "real_wheel_autocal_stop":
            if not self.link:
                return {"type": "error", "message": "not connected to the real robot (start with --real)"}
            self._autocal_stop.set()
            with self.tlock:
                self.wheel_test = None
                if self.wheel_autocal:
                    self.wheel_autocal = {**self.wheel_autocal, "running": False, "current": None}
            return {"type": "real_result", "request": kind, "errors": []}
        if kind.startswith("real_"):
            if not self.link:
                return {"type": "error", "message": "not connected to the real robot (start with --real)"}
            errs = self.link.handle(msg)       # talks to the bus threads: no teleop lock needed
            if kind == "real_estop":
                with self.tlock:
                    self.wheel_test = None
            return {"type": "real_result", "request": kind, "errors": errs}
        if kind == "keys":
            with self.lock:
                self.keys[client] = {str(k).lower() for k in msg.get("down", [])}
        elif kind == "reset":
            with self.lock, self.tlock:
                self.reset()
        elif kind == "gamepads":           # {"pads": {index: {"name", "axes", "buttons"}}}, {} when none
            with self.lock:
                self.pads[client] = {str(i): {"name": str(p.get("name", ""))[:80],
                                              "axes": [float(x) for x in p.get("axes", [])[:4]],
                                              "buttons": [float(x) for x in p.get("buttons", [])[:17]]}
                                     for i, p in (msg.get("pads") or {}).items()}
        elif kind == "gamepad_mode":
            with self.tlock:
                self.teleop.set_pad_mode(msg["id"], msg["mode"])
        elif kind == "joycon_mode":
            self.teleop.set_mode(msg["id"], msg["mode"])
        elif kind == "joycon_motion":
            with self.tlock:
                self.teleop.set_motion(msg["id"], bool(msg["on"]))
        elif kind == "recalibrate":
            self.teleop.recalibrate(msg["id"])
        elif kind == "speed_level":
            with self.tlock:
                self.teleop.base.level = min(max(int(msg["level"]), 0), len(self.teleop.base.cfg["speed_levels"]) - 1)

    def _wheel_cal(self, msg):
        """Wheel calibration messages (tlock held): a live test drive plus per-wheel direction trim, for
        fixing asymmetric forward/backward or left/right driving (a servo or gearbox that responds
        differently in its two directions)."""
        kind = msg["type"]
        if kind == "real_wheel_trim_set":
            return self.robot.set_wheel_trim(msg["name"], msg["direction"], msg["value"])
        if kind == "real_wheel_trim_reset":
            return self.robot.reset_wheel_trim(msg.get("name"))
        if kind == "real_wheel_test_stop":
            self.wheel_test = None
            return []
        names = list(self.meta["wheel_module"]["wheels"])
        pattern = msg["pattern"]
        speed = max(0.1, min(6.0, float(msg.get("speed", 1.5))))
        if pattern == "single":
            wheel, direction = msg["wheel"], msg["direction"]
            if wheel not in names:
                return [f"unknown wheel {wheel!r}"]
            if direction not in ("pos", "neg"):
                return [f"unknown direction {direction!r}"]
            cmd = {n: 0.0 for n in names}
            cmd[wheel] = speed if direction == "pos" else -speed
        else:
            cmd = self.teleop.base.pattern_wheels(pattern, speed)
            if cmd is None:
                return [f"unknown pattern {pattern!r}"]
        self.wheel_test = cmd
        self.wheel_test_started = time.monotonic()
        return [] if all(self.robot.state(n) == "on" for n in names) else \
            ["set Wheels to Follow for the real motors to move"]

    # ------------------------------------------------------------------ auto wheel calibration
    def _start_autocal(self, msg):
        """Spawns a background thread: for each wheel, for each direction, drive it alone and read its
        own measured speed back, correcting that wheel's trim until measured matches target. Returns
        right away; progress streams through state()["real"]["wheel_autocal"]."""
        if self.wheel_autocal and self.wheel_autocal.get("running"):
            return ["already calibrating: stop it first"]
        names = list(self.meta["wheel_module"]["wheels"])
        speed = max(0.3, min(4.0, float(msg.get("speed", 1.5))))
        with self.tlock:
            self.wheel_autocal = {"running": True, "current": None, "log": []}
        self._autocal_stop.clear()
        threading.Thread(target=self._autocal_run, args=(names, speed), daemon=True, name="wheel-autocal").start()
        return []

    def _autocal_run(self, names, speed):
        r = self.robot
        if not all(r.state(n) == "on" for n in names):
            r.set_group("wheels", "on")
            time.sleep(0.3)
        for name in names:
            if self._autocal_stop.is_set() or not self.running:
                break
            for direction, sign in (("pos", 1), ("neg", -1)):
                if self._autocal_stop.is_set() or not self.running:
                    break
                target = sign * speed
                trim = r.get_wheel_trim(name)[direction]
                measured = None
                for _ in range(AUTOCAL_ITERS):
                    if self._autocal_stop.is_set() or not self.running:
                        break
                    with self.tlock:
                        self.wheel_autocal = {**self.wheel_autocal, "current": f"{name} {direction}"}
                        self.wheel_test = {n: (target if n == name else 0.0) for n in names}
                        self.wheel_test_started = time.monotonic()
                    time.sleep(AUTOCAL_SETTLE_S)
                    measured = r.measured(name)
                    if measured is None or abs(measured) < 0.05:
                        break          # missing, or not responding: nothing to correct against
                    trim = max(0.5, min(1.5, trim * (target / measured)))
                    r.set_wheel_trim(name, direction, trim)
                entry = {"wheel": name, "direction": direction, "target": round(target, 3),
                         "measured": None if measured is None else round(measured, 3), "trim": round(trim, 3)}
                with self.tlock:
                    self.wheel_autocal = {**self.wheel_autocal, "log": self.wheel_autocal["log"] + [entry]}
        with self.tlock:
            self.wheel_test = None
            if self.wheel_autocal:
                self.wheel_autocal = {**self.wheel_autocal, "running": False, "current": None}

    def state(self):
        m, d, t = self.m, self.d, self.teleop
        with self.lock:
            poses = np.concatenate([d.xpos, d.xquat], axis=1)[1:].round(5).ravel().tolist()
            q = d.qpos[self.qadr["base_free"] + 3:self.qadr["base_free"] + 7]
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
            vel = d.qvel[:2]
            cy, sy_ = math.cos(yaw), math.sin(yaw)
            z_axes = []
            for ax in self.z["axes"]:
                pos = float(d.qpos[self.qadr[ax["joint"]]])
                z_axes.append({"name": ax["name"], "pos_mm": round(pos * 1000, 1),
                               "target_mm": round(t.z[ax["name"]] * 1000, 1),
                               "top_mm": round(self.z["top0_mm"] + pos * 1000, 1),
                               "force_N": round(float(sum(d.actuator_force[self.act[n]] for n in ax["actuators"])), 1)})
            out = {
                "type": "state", "t": round(d.time, 3), "rtf": round(self.rtf, 2), "poses": poses,
                "base": {"x": round(float(d.qpos[0]), 3), "y": round(float(d.qpos[1]), 3), "yaw": round(yaw, 3),
                         "v": round(float(vel[0] * cy + vel[1] * sy_), 3), "vy": round(float(-vel[0] * sy_ + vel[1] * cy), 3),
                         "w": round(float(d.qvel[5]), 3), "level": t.base.level,
                         "levels": t.base.cfg["speed_levels"], "max_speed": t.base.cfg["max_speed"]},
                "head": {n: round(float(d.qpos[self.qadr[n]]), 3) for n in t.head},
                "z": {"axes": z_axes, "travel_mm": round(self.z["travel_mm"], 1)},
                "arms": {s: a.status() for s, a in list(t.arms.items())},
                "keys": sorted(set().union(*self.keys.values())) if self.keys else [],
            }
        out["joycons"] = t.joycon_status()
        out["gamepads"] = t.gamepad_status()
        if self.link:
            out["real"] = self.robot.status()
            out["real"]["disabled"] = self.link.disabled()
            out["real"]["wheel_test"] = dict(self.wheel_test) if self.wheel_test else None
            out["real"]["wheel_autocal"] = self.wheel_autocal
        return out

    # ------------------------------------------------------------------ scene for the browser
    def scene(self):
        """Visual geoms (with deduplicated meshes) and the body list; poses stream separately."""
        m = self.m
        meshes, index, chunks, offset = [], {}, [], 0
        geoms = []
        for g in range(m.ngeom):
            if m.geom_group[g] != 1 or m.geom_rgba[g][3] == 0:
                continue
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
                geoms.append({"name": m.geom(g).name, "body": int(m.geom_bodyid[g]) - 1, "box": (2 * m.geom_size[g]).tolist(),
                              "pos": m.geom_pos[g].tolist(), "quat": m.geom_quat[g].tolist(), "rgba": m.geom_rgba[g].tolist()})
                continue
            if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mid = m.geom_dataid[g]
            va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            v = m.mesh_vert[va:va + vn].astype(np.float32).tobytes()
            f = m.mesh_face[fa:fa + fn].astype(np.uint32).tobytes()
            key = hashlib.sha1(v + f).hexdigest()
            if key not in index:
                index[key] = len(meshes)
                meshes.append({"name": m.mesh(mid).name, "v_offset": offset, "nv": int(vn),
                               "f_offset": offset + len(v), "nf": int(fn)})
                chunks += [v, f]
                offset += len(v) + len(f)
            geoms.append({"name": m.geom(g).name, "body": int(m.geom_bodyid[g]) - 1, "mesh": index[key],
                          "pos": m.geom_pos[g].tolist(), "quat": m.geom_quat[g].tolist(),
                          "rgba": m.geom_rgba[g].tolist()})
        bodies = [m.body(i).name for i in range(1, m.nbody)]
        z = {k: self.z[k] for k in ("label", "what", "note", "travel_mm")}
        z["axes"] = [{"name": a["name"], "side": a["side"]} for a in self.z["axes"]]
        z["arm_mount"] = self.z.get("arm_mount", "upright")
        z["variant"] = self.meta["variant"]
        # motor name -> the bodies it moves directly, for greying out motors that are missing
        motors = {}
        for name, mo in self.meta["motors"].items():
            for jn in [mo["joint"], *mo.get("also", [])]:
                motors.setdefault(name, []).append(int(m.jnt_bodyid[m.joint(jn).id]) - 1)
        cfg = self.meta["config"]
        info = {"variant": self.meta["variant"], "title": cfg.get("title", self.meta["variant"]),
                "base": self.meta["wheel_module"]["kind"],
                "holonomic": self.holonomic, "head": bool(self.teleop.head), "z_axes": len(self.z["axes"])}
        return ({"bodies": bodies, "geoms": geoms, "meshes": meshes, "z": z, "motors": motors, "info": info,
                 "real": self.link is not None}, b"".join(chunks))


# ---------------------------------------------------------------------- server
class Session:
    """The running twin; switch() replaces it with another variant (the page reloads)."""

    def __init__(self, joycons, viewer, real):
        self.joycons, self.viewer, self.real = joycons, viewer, real
        self.twin = None
        self.lock = threading.Lock()

    def start(self, variant):
        twin = Twin(self.joycons, native_viewer=self.viewer, variant=variant, real=self.real)
        m = twin.m
        print(f"[twin] {twin.meta['config'].get('title')}: {m.nbody - 1} bodies, {m.nu} actuators, "
              f"{twin.meta['wheel_module']['kind']} base, {len(twin.z['axes'])} Z axes", flush=True)
        scene_json, blob = twin.scene()
        scene_json["info"]["variants"] = list(VARIANTS)
        self.scene_bytes, self.mesh_blob = json.dumps(scene_json).encode(), blob
        self.etag = hashlib.sha1(blob).hexdigest()[:16]
        threading.Thread(target=twin.loop, daemon=True).start()
        threading.Thread(target=twin.control_loop, daemon=True).start()
        self.twin = twin

    def stop(self):
        t = self.twin
        if t is None:
            return
        t.running = False
        if t.robot:
            t.robot.estop()
            t.robot.close()

    def switch(self, variant):
        if variant not in VARIANTS or (self.twin and variant == self.twin.meta["variant"]):
            return False
        with self.lock:
            self.stop()
            self.start(variant)
        return True


def make_server(session, port):
    clients = set()

    def respond(status, body, ctype="text/plain; charset=utf-8", cache="no-cache"):
        headers = Headers([("Content-Type", ctype), ("Content-Length", str(len(body))), ("Cache-Control", cache)])
        return Response(status.value, status.phrase, headers, body)

    def process_request(connection, request):
        path = request.path.split("?")[0]
        if path == "/ws":
            return None
        if path == "/api/scene":
            return respond(http.HTTPStatus.OK, session.scene_bytes, "application/json")
        if path == "/api/meshes.bin":
            return respond(http.HTTPStatus.OK, session.mesh_blob, "application/octet-stream", f"max-age=0, etag={session.etag}")
        rel = os.path.normpath(path.lstrip("/") or "index.html")
        full = os.path.join(WEB, rel)
        if rel.startswith("..") or not os.path.isfile(full):
            return respond(http.HTTPStatus.NOT_FOUND, b"not found")
        with open(full, "rb") as f:
            body = f.read()
        ctype = "text/javascript" if full.endswith(".js") else (mimetypes.guess_type(full)[0] or "application/octet-stream")
        return respond(http.HTTPStatus.OK, body, ctype)

    async def handler(ws):
        cid = id(ws)
        clients.add(ws)
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                    twin = session.twin
                    if msg.get("type") == "switch_variant":            # rebuild: a few seconds, off the event loop
                        if await asyncio.to_thread(session.switch, str(msg.get("variant"))):
                            for c in list(clients):
                                await c.send(json.dumps({"type": "reload"}))
                        continue
                    if str(msg.get("type", "")).startswith("real_"):     # waits on the buses: off the event loop
                        reply = await asyncio.to_thread(twin.handle, cid, msg)
                    else:
                        reply = twin.handle(cid, msg)
                    if reply:
                        await ws.send(json.dumps(reply))
                except (KeyError, ValueError, TypeError, AttributeError) as e:
                    await ws.send(json.dumps({"type": "error", "message": f"bad message: {e}"}))
        finally:
            clients.discard(ws)
            twin = session.twin
            with twin.lock:
                twin.keys.pop(cid, None)
                twin.pads.pop(cid, None)

    async def broadcast(rate=40.0):
        while True:
            await asyncio.sleep(1.0 / rate)
            if not clients:
                continue
            if session.lock.locked():                         # switching variants
                continue
            msg = json.dumps(session.twin.state())
            for ws in list(clients):
                try:
                    await ws.send(msg)
                except websockets.exceptions.ConnectionClosed:
                    clients.discard(ws)

    async def main():
        async with websockets.serve(handler, "0.0.0.0", port, process_request=process_request,
                                    max_size=2 ** 20, compression=None):
            print(f"[twin] open http://localhost:{port}", flush=True)
            await broadcast()

    return main


class _QuietHandshakes(logging.Filter):
    """Port probes and plain HTTP clients that hang up show as failed WebSocket handshakes: not errors."""

    def filter(self, record):
        return "opening handshake failed" not in record.getMessage()


def main():
    logging.getLogger("websockets.server").addFilter(_QuietHandshakes())
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8900)
    ap.add_argument("--variant", default="lite", help="default | lite | max, or a config .json")
    ap.add_argument("--real", action="store_true", help="drive the real robot: config/real_robot.json")
    ap.add_argument("--real-sim", nargs="?", const="auto", metavar="SPEC",
                    help="like --real with simulated buses; SPEC lists the IDs that answer on each bus, e.g. "
                         "'left_arm=1-6;right_arm=1,2,3,5,6;base=7-10,3' (default: every bus, one motor left out)")
    ap.add_argument("--no-joycons", action="store_true", help="keyboard only")
    ap.add_argument("--viewer", action="store_true", help="also open MuJoCo's native viewer")
    args = ap.parse_args()

    joycons = None
    if not args.no_joycons:
        try:
            from joycon import JoyConManager       # joy_station's reader (control.py put it on the path)
            joycons = JoyConManager()
        except Exception as e:                     # no evdev / no permission: keyboard still works
            print(f"[twin] Joy-Cons disabled: {e}", flush=True)
    real = {"sim": args.real_sim} if (args.real or args.real_sim) else None
    session = Session(joycons, args.viewer, real)
    session.start(args.variant)
    try:
        asyncio.run(make_server(session, args.port)())
    except KeyboardInterrupt:
        pass
    finally:
        session.stop()
        if joycons:
            joycons.stop()


if __name__ == "__main__":
    main()
