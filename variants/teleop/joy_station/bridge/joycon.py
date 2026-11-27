"""Joy-Con access through the hid-nintendo kernel driver's evdev devices.

Each Joy-Con exposes "Nintendo Switch {Left,Right} Joy-Con" (buttons + stick) and
"... Joy-Con IMU" (accelerometer + gyroscope). The IMU frame (identical for both sides, set by
the driver): x toward the shoulder buttons, y to the left, z out of the button face.

Attitude: a Mahony filter (gyro integration, roll/pitch corrected toward gravity) runs on every
IMU sample in the reader thread, using the driver's MSC_TIMESTAMP for dt. The gyro bias is
measured while the Joy-Con lies still (automatically after connecting, and on Minus/Plus).
"""
import glob
import math
import select
import threading
import time

import evdev
import numpy as np
from evdev import ecodes
from scipy.spatial.transform import Rotation

ACCEL_LSB_PER_G = 4096.0     # hid-nintendo JC_IMU_ACCEL_RES_PER_G
GYRO_LSB_PER_DPS = 14247.0   # hid-nintendo JC_IMU_GYRO_RES_PER_DPS: value / 14247 = deg/s
STICK_MAX = 32767.0

NAMES = {"left": "Nintendo Switch Left Joy-Con", "right": "Nintendo Switch Right Joy-Con"}

# Side-agnostic button names: each pairs the mirrored left/right buttons.
KEYMAP = {
    "left": {
        ecodes.BTN_TL: "shoulder", ecodes.BTN_TL2: "trigger", ecodes.BTN_TR: "sl", ecodes.BTN_TR2: "sr",
        ecodes.BTN_THUMBL: "stick", ecodes.BTN_SELECT: "minus_plus", ecodes.BTN_Z: "capture_home",
        ecodes.BTN_DPAD_UP: "up_x", ecodes.BTN_DPAD_DOWN: "down_b",
        ecodes.BTN_DPAD_LEFT: "left_y", ecodes.BTN_DPAD_RIGHT: "right_a",
    },
    "right": {
        ecodes.BTN_TR: "shoulder", ecodes.BTN_TR2: "trigger", ecodes.BTN_TL: "sl", ecodes.BTN_TL2: "sr",
        ecodes.BTN_THUMBR: "stick", ecodes.BTN_START: "minus_plus", ecodes.BTN_MODE: "capture_home",
        ecodes.BTN_NORTH: "up_x", ecodes.BTN_SOUTH: "down_b",
        ecodes.BTN_WEST: "left_y", ecodes.BTN_EAST: "right_a",
    },
}
BUTTONS = ["shoulder", "trigger", "sl", "sr", "stick", "minus_plus", "capture_home",
           "up_x", "down_b", "left_y", "right_a"]
STICK_AXES = {"left": (ecodes.ABS_X, ecodes.ABS_Y), "right": (ecodes.ABS_RX, ecodes.ABS_RY)}


class MahonyAttitude:
    """body -> world rotation; world: z up, x = Joy-Con heading at the last heading reset."""

    def __init__(self, kp=1.0, accel_gate=0.15):
        self.kp, self.accel_gate = kp, accel_gate
        self.q = Rotation.identity()

    def reset_from_accel(self, a):
        ax, ay, az = a
        self.q = Rotation.from_euler("ZYX", [0.0, math.atan2(-ax, math.hypot(ay, az)), math.atan2(ay, az)])

    def reset_heading(self):
        _, pitch, roll = self.q.as_euler("ZYX")
        self.q = Rotation.from_euler("ZYX", [0.0, pitch, roll])

    def update(self, gyro, accel_g, dt):
        w = np.asarray(gyro, float)
        a = np.asarray(accel_g, float)
        n = np.linalg.norm(a)
        if abs(n - 1.0) < self.accel_gate:
            w = w + self.kp * np.cross(a / n, self.q.inv().apply([0.0, 0.0, 1.0]))
        self.q = self.q * Rotation.from_rotvec(w * dt)

    def rpy(self):
        yaw, pitch, roll = self.q.as_euler("ZYX")
        return roll, pitch, yaw

    def correct_yaw(self, angle):
        """Rotate the estimate about the world vertical (leaves roll/pitch untouched)."""
        self.q = Rotation.from_euler("z", angle) * self.q


YAW_GAIN = 0.5               # 1/s: drift correction time constant ~2 s
YAW_MAX_ERR = math.radians(60)   # larger disagreement = bad measurement, ignore
YAW_MAX_RATE = 1.5           # rad/s: skip while twisting fast (camera lags the gyro)


class JoyCon:
    CALIB_SECONDS = 1.5
    STILL_GYRO = 0.06  # rad/s; calibration restarts while the Joy-Con moves more than this

    def __init__(self, side, stick_path, imu_path):
        self.side = side
        self.stick_dev = evdev.InputDevice(stick_path)
        self.imu_dev = evdev.InputDevice(imu_path)
        self.uniq = (self.stick_dev.uniq or f"{side}").lower()
        self.id = f"{side}:{self.uniq}"
        self.lock = threading.Lock()
        self.stick = [0.0, 0.0]          # +x right, +y up, -1..1
        self.buttons = {b: False for b in BUTTONS}
        self.accel_g = np.array([0.0, 0.0, 1.0])
        self.gyro = np.zeros(3)          # rad/s, raw (bias not removed)
        self.gyro_bias = np.zeros(3)
        self.attitude = MahonyAttitude()
        self._raw = [0] * 6
        self._last_ts = None
        self.imu_rate = 0.0
        self._rate_count, self._rate_t0 = 0, time.monotonic()
        # hand-tracking fusion state (set by the bridge)
        self.yaw_offset = None       # IMU yaw - hand heading, learned when anchoring
        self.vision = {"tracked": False, "pos": None, "heading": None, "yaw_err": None, "anchored": False}
        self.start_calibration()

    def anchor_yaw(self, heading):
        """Lock the current IMU yaw to the current hand heading (grip + frame offset)."""
        with self.lock:
            self.yaw_offset = None if heading is None else math.remainder(self.attitude.rpy()[2] - heading, 2 * math.pi)

    def fuse_heading(self, heading, dt):
        """Pull the IMU yaw toward hand heading + offset; returns the yaw error (rad) or None."""
        with self.lock:
            if heading is None or self.yaw_offset is None or self.calibrating:
                return None
            yaw = self.attitude.rpy()[2]
            err = math.remainder(heading + self.yaw_offset - yaw, 2 * math.pi)
            rate = float(np.linalg.norm(self.gyro - self.gyro_bias))
            if abs(err) < YAW_MAX_ERR and rate < YAW_MAX_RATE:
                self.attitude.correct_yaw(YAW_GAIN * err * dt)
            return err

    def start_calibration(self):
        with self.lock:
            self.yaw_offset = None  # heading resets with the attitude; re-anchor afterwards
            self.calibrating = True
            self._calib_g, self._calib_a = [], []
            self._calib_t0 = None

    def fds(self):
        return {self.stick_dev.fd: self._on_stick, self.imu_dev.fd: self._on_imu}

    def read(self, fd):
        dev = self.stick_dev if fd == self.stick_dev.fd else self.imu_dev
        handler = self._on_stick if dev is self.stick_dev else self._on_imu
        for ev in dev.read():
            handler(ev)

    def close(self):
        for d in (self.stick_dev, self.imu_dev):
            try:
                d.close()
            except OSError:
                pass

    def _on_stick(self, ev):
        ax_x, ax_y = STICK_AXES[self.side]
        with self.lock:
            if ev.type == ecodes.EV_ABS and ev.code == ax_x:
                self.stick[0] = ev.value / STICK_MAX
            elif ev.type == ecodes.EV_ABS and ev.code == ax_y:
                self.stick[1] = -ev.value / STICK_MAX  # kernel: down positive
            elif ev.type == ecodes.EV_KEY and ev.code in KEYMAP[self.side]:
                self.buttons[KEYMAP[self.side][ev.code]] = bool(ev.value)

    def _on_imu(self, ev):
        if ev.type == ecodes.EV_ABS and ev.code in (ecodes.ABS_X, ecodes.ABS_Y, ecodes.ABS_Z,
                                                     ecodes.ABS_RX, ecodes.ABS_RY, ecodes.ABS_RZ):
            idx = {ecodes.ABS_X: 0, ecodes.ABS_Y: 1, ecodes.ABS_Z: 2,
                   ecodes.ABS_RX: 3, ecodes.ABS_RY: 4, ecodes.ABS_RZ: 5}[ev.code]
            self._raw[idx] = ev.value
        elif ev.type == ecodes.EV_MSC and ev.code == ecodes.MSC_TIMESTAMP:
            self._ts = ev.value  # microseconds
        elif ev.type == ecodes.EV_SYN and ev.code == ecodes.SYN_REPORT:
            self._sample()

    def _sample(self):
        a = np.array(self._raw[:3], float) / ACCEL_LSB_PER_G
        g = np.radians(np.array(self._raw[3:], float) / GYRO_LSB_PER_DPS)
        ts = getattr(self, "_ts", None)
        if ts is None or self._last_ts is None:
            dt = 1.0 / 200.0
        else:
            dt = ((ts - self._last_ts) & 0xFFFFFFFF) / 1e6
            dt = dt if 0 < dt < 0.1 else 1.0 / 200.0
        self._last_ts = ts
        now = time.monotonic()
        self._rate_count += 1
        if now - self._rate_t0 >= 1.0:
            self.imu_rate = self._rate_count / (now - self._rate_t0)
            self._rate_count, self._rate_t0 = 0, now
        with self.lock:
            self.accel_g, self.gyro = a, g
            if self.calibrating:
                self._calibrate_step(g, a, now)
            else:
                self.attitude.update(g - self.gyro_bias, a, dt)

    def _calibrate_step(self, g, a, now):
        if self._calib_t0 is None or np.linalg.norm(g - (np.mean(self._calib_g, axis=0) if self._calib_g else g)) > self.STILL_GYRO:
            # moving: (re)start the window
            self._calib_g, self._calib_a, self._calib_t0 = [], [], now
        self._calib_g.append(g)
        self._calib_a.append(a)
        if now - self._calib_t0 >= self.CALIB_SECONDS:
            self.gyro_bias = np.mean(self._calib_g, axis=0)
            self.attitude.reset_from_accel(np.mean(self._calib_a, axis=0))
            self.calibrating = False

    def battery(self):
        for path in glob.glob(f"/sys/class/power_supply/*{self.uniq}*/capacity_level"):
            try:
                return open(path).read().strip()
            except OSError:
                pass
        return None

    def snapshot(self):
        with self.lock:
            roll, pitch, yaw = self.attitude.rpy()
            x, y, z, w = self.attitude.q.as_quat()
            return {
                "id": self.id, "side": self.side, "mac": self.uniq,
                "calibrating": self.calibrating,
                "stick": list(self.stick),
                "buttons": dict(self.buttons),
                "accel_g": self.accel_g.tolist(),
                "gyro": (self.gyro - self.gyro_bias).tolist(),
                "rpy": [roll, pitch, yaw],
                "quat": [x, y, z, w],
                "imu_rate": round(self.imu_rate),
                "battery": self.battery(),
                "vision": dict(self.vision),
            }


class JoyConManager:
    """Finds Joy-Cons, reads them in one background thread, picks them up again after reconnects."""

    def __init__(self, rescan_period=1.0):
        self.rescan_period = rescan_period
        self.joycons = {}  # id -> JoyCon
        self.lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
        for jc in self.joycons.values():
            jc.close()

    def get(self, jc_id):
        with self.lock:
            return self.joycons.get(jc_id)

    def all(self):
        with self.lock:
            return list(self.joycons.values())

    def _scan(self):
        found = {}
        for path in evdev.list_devices():
            try:
                d = evdev.InputDevice(path)
            except OSError:
                continue
            found.setdefault((d.name, d.phys, d.uniq), path)
            d.close()
        with self.lock:
            known = {(jc.side, jc.uniq) for jc in self.joycons.values()}
        for side, name in NAMES.items():
            for (n, _, uniq), stick_path in found.items():
                if n != name or (side, (uniq or side).lower()) in known:
                    continue
                imu = next((p for (n2, _, u2), p in found.items() if n2 == name + " IMU" and u2 == uniq), None)
                if imu is None:
                    continue
                try:
                    jc = JoyCon(side, stick_path, imu)
                except OSError:
                    continue
                with self.lock:
                    self.joycons[jc.id] = jc
                print(f"[joycon] connected {jc.id}", flush=True)

    def _drop(self, jc):
        jc.close()
        with self.lock:
            self.joycons.pop(jc.id, None)
        print(f"[joycon] disconnected {jc.id}", flush=True)

    def _loop(self):
        last_scan = 0.0
        while self._running:
            if time.monotonic() - last_scan > self.rescan_period:
                last_scan = time.monotonic()
                self._scan()
            fds = {}
            for jc in self.all():
                for fd in jc.fds():
                    fds[fd] = jc
            if not fds:
                time.sleep(0.1)
                continue
            try:
                ready, _, _ = select.select(list(fds), [], [], 0.2)
            except (OSError, ValueError):
                for jc in set(fds.values()):
                    self._drop(jc)
                continue
            for fd in ready:
                jc = fds[fd]
                if self.get(jc.id) is not jc:
                    continue  # dropped earlier in this pass
                try:
                    jc.read(fd)
                except BlockingIOError:
                    pass
                except OSError:
                    self._drop(jc)
