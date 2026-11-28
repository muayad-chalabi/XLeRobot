"""The real robot: Feetech STS3215 buses, each run by its own thread. The buses and motors of each
variant are in config/real_robot.json:

  default  port1: left arm 1-6 + head 7, 8; port2: right arm 1-6 + LeKiwi 7, 8, 9 (upstream, 12 V)
  lite     left_arm 1-6, right_arm 1-6 (12 V); base: spool wheels 6 (left), 5 (right) (7.4 V)
  max      left_arm 1-6, right_arm 1-6 (12 V); base: mecanum 7-10 (FL, FR, RL, RR) + racks 3 (left),
           1 (right) (7.4 V)

Motor names are the twin's joint names. Any motor, or a whole bus, may be missing: it is reported as
"missing" and the others keep working. Missing motors are pinged once a second and buses are scanned
every two seconds, so plugging something in later picks it up.

Each motor is in one of these states:
  missing   not answering
  off       torque off (arms: move them by hand)
  hold      torque on, holding where it is (wheels / Z: speed 0)
  on        following the commands (arm goal positions, wheel speeds, Z heights)
  homing    Z only: driving down slowly until it stalls on the bottom cap, which becomes Z = 0
A motor that appears is never switched to "on" by itself.

Units at this module's interface: arm joints 0..1 across the calibrated range (joy_station's
convention: 0..1 spans the URDF joint limits), wheels rad/s, Z metres above the bottom of travel.

Wheels and Z run in the servo's velocity (wheel) mode. Z position is the unwrapped encoder count
(it is read at ~60 Hz, far faster than half a turn), referenced by homing or "Z = 0 here".
"""
import json
import math
import os
import queue
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "config", "real_robot.json")
LOCAL = os.path.join(HERE, "config", "real_robot.local.json")
CAL_DIR = os.path.join(HERE, "config", "calibration")

# STS3215 control table
ADDR_MODE = 33            # 0 position, 1 velocity (wheel)
ADDR_TORQUE = 40
ADDR_ACC = 41
ADDR_GOAL_POS = 42
ADDR_GOAL_SPEED = 46      # sign-magnitude, bit 15
ADDR_TORQUE_LIMIT = 48    # 0..1000
ADDR_LOCK = 55            # 0 = EEPROM writable
ADDR_STATE = 56           # pos, speed, load, volt, temp, -, status, moving, -, -, current
STATE_LEN = 15
ADDR_VOLT = 62
STEPS = 4096
GROUPS = ("left_arm", "right_arm", "head", "wheels", "z")
BUS_RATE = 60.0
MISS_LIMIT = 5            # consecutive failed reads before a motor counts as missing


def sm_decode(v, bit):
    return -(v & ((1 << bit) - 1)) if v & (1 << bit) else v


def sm_encode(v, bit):
    return (min(abs(int(v)), (1 << bit) - 1) | (1 << bit)) if v < 0 else min(int(v), (1 << bit) - 1)


def pos_decode(v):
    """Present position, as station reads it (a negative homing-offset result wraps)."""
    return (STEPS - (v & 0xFFF)) & 0xFFF if v & 0x8000 else v & 0xFFF


class PortGone(Exception):
    pass


# ---------------------------------------------------------------------- transports
class SerialPort:
    """Feetech protocol 0 over a USB serial adapter."""

    def __init__(self, device, baud, timeout=0.012):
        import serial
        self._serial = serial
        self.device, self.timeout = device, timeout
        try:
            self.s = serial.Serial(device, baud, timeout=0.002, write_timeout=0.05, exclusive=True)
        except (serial.SerialException, OSError) as e:
            raise PortGone(str(e)) from e

    def _txrx(self, pid, inst, params=(), reply=True):
        body = [pid, len(params) + 2, inst, *params]
        pkt = bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])
        try:
            self.s.reset_input_buffer()
            self.s.write(pkt)
            if not reply:
                return None
            t_end = time.monotonic() + self.timeout
            buf = bytearray()
            while time.monotonic() < t_end:
                buf += self.s.read(max(1, self.s.in_waiting))
                i = buf.find(b"\xff\xff")
                if i < 0:
                    del buf[:-1]
                    continue
                if len(buf) < i + 4:
                    continue
                if buf[i + 2] == 0xFF:            # three 0xFF in a row: realign
                    del buf[:i + 1]
                    continue
                n = buf[i + 3]
                if len(buf) < i + 4 + n:
                    continue
                p = buf[i + 2:i + 4 + n]          # id, len, error, params..., checksum
                if (~sum(p[:-1])) & 0xFF != p[-1] or p[0] != pid:
                    return None
                return bytes(p[3:-1])
            return None
        except (self._serial.SerialException, OSError) as e:
            raise PortGone(str(e)) from e

    def ping(self, pid):
        return self._txrx(pid, 0x01) is not None

    def read(self, pid, addr, n):
        d = self._txrx(pid, 0x02, (addr, n))
        return d if d is not None and len(d) == n else None

    def write(self, pid, addr, data):
        return self._txrx(pid, 0x03, (addr, *data)) is not None

    def sync_write(self, addr, n, items):
        if items:
            params = [addr, n]
            for pid, data in items.items():
                params += [pid, *data]
            self._txrx(0xFE, 0x83, params, reply=False)

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


class SimMotor:
    """Rough STS3215 for testing without hardware. stops = (lo, hi) unwrapped steps for a rack."""

    def __init__(self, volt, pos=2048, stops=None):
        self.regs = bytearray(80)
        self.u = float(pos)       # unwrapped position
        self.speed = 0.0
        self.stops = stops
        self.regs[ADDR_VOLT] = int(volt * 10)
        self.regs[ADDR_TORQUE_LIMIT:ADDR_TORQUE_LIMIT + 2] = (1000).to_bytes(2, "little")
        self.regs[ADDR_GOAL_POS:ADDR_GOAL_POS + 2] = int(pos).to_bytes(2, "little")
        self.t = time.monotonic()

    def u16(self, a):
        return self.regs[a] | self.regs[a + 1] << 8

    def step(self):
        now = time.monotonic()
        dt, self.t = now - self.t, now
        prev = self.u
        if self.regs[ADDR_TORQUE]:
            if self.regs[ADDR_MODE] == 1:
                self.u += sm_decode(self.u16(ADDR_GOAL_SPEED), 15) * dt
            else:
                err = (self.u16(ADDR_GOAL_POS) - self.u % STEPS + STEPS / 2) % STEPS - STEPS / 2
                self.u += max(-3000 * dt, min(3000 * dt, err))
        if self.stops:
            self.u = min(max(self.u, self.stops[0]), self.stops[1])
        self.speed = (self.u - prev) / dt if dt > 0 else 0.0
        self.regs[56:58] = (int(self.u) % STEPS).to_bytes(2, "little")
        self.regs[58:60] = sm_encode(self.speed, 15).to_bytes(2, "little")
        self.regs[63] = 30


class SimPort:
    """In-memory bus of SimMotors with the SerialPort interface."""

    def __init__(self, device, motors, serial=None):
        self.device, self.motors, self.serial_number = device, motors, serial

    def ping(self, pid):
        return pid in self.motors

    def read(self, pid, addr, n):
        m = self.motors.get(pid)
        if m is None:
            return None
        m.step()
        return bytes(m.regs[addr:addr + n])

    def write(self, pid, addr, data):
        m = self.motors.get(pid)
        if m is None:
            return False
        m.step()
        m.regs[addr:addr + len(data)] = bytes(data)
        return True

    def sync_write(self, addr, n, items):
        for pid, data in items.items():
            self.write(pid, addr, data)

    def close(self):
        pass


def sim_ports(spec, variant, config=CONFIG):
    """Simulated buses. spec "auto": every bus of the variant with right_4 and right_z missing (to show
    what a missing motor looks like); or "bus=ids;bus=ids", e.g. "left_arm=1-6;right_arm=1,2,3,5,6;base=7-10,3"."""
    with open(config) as f:
        buses = json.load(f)["variants"][variant]["buses"]
    if spec == "auto":
        spec = ";".join(f"{role}=" + ",".join(str(_mid(v)) for n, v in b["motors"].items() if n not in ("right_4", "right_z"))
                        for role, b in buses.items())
    ports = []
    for part in filter(None, (p.strip() for p in spec.split(";"))):
        role, _, ids = part.partition("=")
        found = set()
        for tok in filter(None, ids.split(",")):
            a, _, b = tok.partition("-")
            found |= set(range(int(a), int(b or a) + 1))
        volt = 7.4 if buses[role].get("volt") == "low" else 12.0
        racks = {_mid(v) for n, v in buses[role]["motors"].items() if n.endswith("_z")}
        motors = {i: SimMotor(volt, 2048, stops=(2048 - 400, 2048 + int(4.3 * STEPS)) if i in racks else None) for i in found}
        ports.append(SimPort(f"sim:{role}", motors, serial=f"SIM-{role}"))
    return ports


def _mid(v):
    return int(v["id"] if isinstance(v, dict) else v)


# ---------------------------------------------------------------------- calibration (arms)
class Calibration:
    """Per arm (keyed by the bus's serial number): each joint's range as (min raw, span in steps)."""

    def __init__(self, key, joints=None):
        self.key = key
        self.joints = joints or {}        # joint -> {"min", "span", "invert"}

    @property
    def path(self):
        return os.path.join(CAL_DIR, "".join(c if c.isalnum() or c in "-_" else "_" for c in self.key) + ".json")

    @classmethod
    def load(cls, key):
        c = cls(key)
        try:
            with open(c.path) as f:
                c.joints = json.load(f)["joints"]
        except (OSError, ValueError, KeyError):
            pass
        return c

    def save(self):
        os.makedirs(CAL_DIR, exist_ok=True)
        with open(self.path, "w") as f:
            json.dump({"key": self.key, "saved": time.strftime("%Y-%m-%d %H:%M:%S"), "joints": self.joints}, f, indent=2)

    def to_rel(self, jn, raw):
        """Steps above the range's minimum (negative below it), never wrapping through the range."""
        c = self.joints[jn]
        rel = (raw - c["min"]) % STEPS
        return rel - STEPS if rel > c["span"] + (STEPS - c["span"]) / 2 else rel

    def to_norm(self, jn, raw):
        c = self.joints.get(jn)
        if not c:
            return None
        n = self.to_rel(jn, raw) / c["span"]
        return 1.0 - n if c.get("invert") else n

    def to_raw(self, jn, norm):
        c = self.joints[jn]
        n = min(max(norm, 0.0), 1.0)
        if c.get("invert"):
            n = 1.0 - n
        return int(round(c["min"] + n * c["span"])) % STEPS


# ---------------------------------------------------------------------- motors and buses
def _group(name):
    if name.endswith("_wheel"):
        return "wheels"
    if name.endswith("_z"):
        return "z"
    if name.startswith("head_"):
        return "head"
    return name.split("_")[0] + "_arm"


class Motor:
    def __init__(self, name, bus, mid, sign=1):
        self.name, self.bus, self.id, self.sign = name, bus, mid, sign
        self.group = _group(name)
        self.kind = {"wheels": "wheel", "z": "rack"}.get(self.group, "joint")
        # calibration key: arm joints by number (a bus keeps its calibration if the arms are swapped)
        self.joint = (name.split("_", 1)[1] if self.group.endswith("_arm") else name) if self.kind == "joint" else None
        self.state = "missing"
        self.misses = 0
        self.raw = None           # present position, 0..4095
        self.speed = self.load = self.volt = self.temp = self.current = 0
        self.mode = None
        self.target = None        # set by Robot.command: norm / rad/s / m
        self.goal_raw = None      # arm: rate-limited goal position
        self.unwrapped = None     # Z: encoder count, unwrapped
        self.z_ref = None         # Z: unwrapped count at Z = 0 (None = not referenced)
        self.homing = None        # Z: {"t0", "stall"} while homing
        self.away = 0.0           # Z: how long it has moved against the command
        self.fault = None

    def reset_reading(self):
        self.raw = self.unwrapped = self.goal_raw = self.homing = None
        if self.kind == "rack":
            self.z_ref = None     # turns are lost while it was gone


class Bus(threading.Thread):
    """Owns one port; every read and write on it happens in this thread."""

    def __init__(self, robot, port, role, serial):
        super().__init__(daemon=True, name=f"bus-{role}")
        self.robot, self.port, self.role, self.serial = robot, port, role, serial
        self.requests = queue.Queue()
        self.running = True
        self.rate = 0.0
        self.volt = None
        self.cal = None
        self.recording = None     # arm calibration in progress: id -> [unwrapped, last raw, min, max]
        self.error = None

    @property
    def motors(self):
        return [m for m in self.robot.motors.values() if self.robot.role_of(m) == self.role]

    def call(self, fn, *args):
        """Run fn(*args) in the bus thread; returns a Queue that receives its result."""
        q = queue.Queue(1)
        self.requests.put((fn, args, q))
        return q

    def run(self):
        period, nxt, last_probe, n, t_rate = 1.0 / BUS_RATE, time.perf_counter(), 0.0, 0, time.perf_counter()
        try:
            while self.running:
                while not self.requests.empty():
                    fn, args, q = self.requests.get_nowait()
                    try:
                        q.put(fn(*args))
                    except PortGone:
                        raise
                    except Exception as e:
                        q.put(e)
                self._read()
                self._write()
                if time.monotonic() - last_probe > 1.0:
                    last_probe = time.monotonic()
                    self._probe()
                n += 1
                if time.perf_counter() - t_rate > 1.0:
                    self.rate, n, t_rate = n / (time.perf_counter() - t_rate), 0, time.perf_counter()
                nxt += period
                time.sleep(max(0.0, nxt - time.perf_counter()))
                if time.perf_counter() - nxt > 0.2:
                    nxt = time.perf_counter()
        except PortGone as e:
            self.error = str(e)
            print(f"[robot] {self.role} bus {self.port.device} lost: {e}", flush=True)
        finally:
            for m in self.motors:
                self._lost(m)
            self.port.close()
            self.robot.bus_closed(self)

    # ------------------------------------------------------------ reading
    def _read(self):
        volts = []
        for m in self.motors:
            if m.state == "missing":
                continue
            d = self.port.read(m.id, ADDR_STATE, STATE_LEN)
            if d is None:
                m.misses += 1
                if m.misses >= MISS_LIMIT:
                    self._lost(m)
                continue
            m.misses = 0
            u16 = lambda i: d[i] | d[i + 1] << 8   # noqa: E731
            raw = pos_decode(u16(0))
            if m.unwrapped is None:
                m.unwrapped = raw
            elif m.raw is not None:
                m.unwrapped += (raw - m.raw + STEPS // 2) % STEPS - STEPS // 2
            m.raw = raw
            m.speed = sm_decode(u16(2), 15)
            m.load = sm_decode(u16(4), 10) / 10.0
            m.volt, m.temp = d[6] / 10.0, d[7]
            m.current = sm_decode(u16(13), 15) * 6.5
            volts.append(m.volt)
            if self.recording is not None and m.kind == "joint":
                r = self.recording.setdefault(m.id, [raw, raw, raw, raw])
                r[0] += (raw - r[1] + STEPS // 2) % STEPS - STEPS // 2
                r[1] = raw
                r[2], r[3] = min(r[2], r[0]), max(r[3], r[0])
        if volts:
            self.volt = round(sum(volts) / len(volts), 1)

    def _lost(self, m):
        if m.state != "missing" and self.running:
            print(f"[robot] {m.name} (ID {m.id} on {self.role}) is missing", flush=True)
        m.state, m.misses = "missing", 0
        m.reset_reading()

    def _probe(self):
        for m in self.motors:
            if m.state == "missing" and self.port.ping(m.id):
                self._found(m)

    def _found(self, m):
        d = self.port.read(m.id, ADDR_MODE, 8)
        if d is None:
            return
        m.mode, torque = d[0], d[7]
        m.fault = None
        if m.kind == "joint":
            m.state = "hold" if torque else "off"       # leave a holding arm holding
            if torque:
                p = self.port.read(m.id, ADDR_STATE, 2)
                if p is not None:
                    self.port.write(m.id, ADDR_GOAL_POS, (pos_decode(p[0] | p[1] << 8)).to_bytes(2, "little"))
        else:
            self.port.write(m.id, ADDR_GOAL_SPEED, (0).to_bytes(2, "little"))
            self.port.write(m.id, ADDR_TORQUE, (0,))
            m.state = "off"
        print(f"[robot] {m.name} (ID {m.id} on {self.role}) found, {m.state}", flush=True)

    # ------------------------------------------------------------ state changes (bus thread)
    def set_state(self, m, state):
        """Returns None, or why it can't."""
        if m.state == "missing":
            return f"{m.name} is missing"
        if m.raw is None:
            return f"{m.name} has not been read yet"
        if state == m.state:
            return None
        if state == "off":
            if m.kind != "joint":
                self.port.write(m.id, ADDR_GOAL_SPEED, (0).to_bytes(2, "little"))
            ok = self.port.write(m.id, ADDR_TORQUE, (0,))
            if m.homing is not None:
                self.port.write(m.id, ADDR_TORQUE_LIMIT, (1000).to_bytes(2, "little"))
                m.homing = None
        elif m.kind == "joint":
            if state == "on" and (self.cal is None or self.cal.to_norm(m.joint, m.raw) is None):
                return f"{m.name}: arm not calibrated"
            if state == "on" and self.recording is not None:
                return f"{m.name}: calibration in progress"
            if m.mode not in (0, None):
                return f"{m.name} is in mode {m.mode}, not position mode"
            m.goal_raw = m.raw
            self.port.write(m.id, ADDR_GOAL_POS, m.raw.to_bytes(2, "little"))
            ok = self.port.write(m.id, ADDR_TORQUE, (1,))
        else:
            if state in ("on",) and m.kind == "rack" and m.z_ref is None:
                return f"{m.name}: Z not referenced (home it, or set Z = 0 at the bottom)"
            if state not in ("on", "hold", "homing"):
                return f"unknown state {state}"
            if not self._velocity_mode(m):
                return f"{m.name}: could not switch to velocity mode"
            self.port.write(m.id, ADDR_GOAL_SPEED, (0).to_bytes(2, "little"))
            self.port.write(m.id, ADDR_ACC, (int(self.robot.cfg["wheels"]["acc"]) if m.kind == "wheel" else 0,))
            if state == "homing":
                self.port.write(m.id, ADDR_TORQUE_LIMIT, int(self.robot.cfg["z"]["home_torque_limit"]).to_bytes(2, "little"))
                m.homing = {"t0": time.monotonic(), "stall": None}
            elif m.homing is not None:
                self.port.write(m.id, ADDR_TORQUE_LIMIT, (1000).to_bytes(2, "little"))
                m.homing = None
            ok = self.port.write(m.id, ADDR_TORQUE, (1,))
            m.away = 0.0
        if not ok:
            return f"{m.name}: no reply"
        m.state = state
        if state != "off":
            m.fault = None
        return None

    def _velocity_mode(self, m):
        if m.mode == 1:
            return True
        self.port.write(m.id, ADDR_TORQUE, (0,))
        self.port.write(m.id, ADDR_LOCK, (0,))
        self.port.write(m.id, ADDR_MODE, (1,))
        self.port.write(m.id, ADDR_LOCK, (1,))
        d = self.port.read(m.id, ADDR_MODE, 1)
        m.mode = d[0] if d else None
        return m.mode == 1

    def _fault(self, m, why):
        print(f"[robot] {m.name}: {why}", flush=True)
        self.set_state(m, "off")
        m.fault = why

    # ------------------------------------------------------------ writing
    def _write(self):
        cfg = self.robot.cfg
        fresh = time.monotonic() - self.robot.cmd_time < cfg["watchdog_s"]
        pos, spd = {}, {}
        max_step = cfg["arms"]["max_speed"] / BUS_RATE
        for m in self.motors:
            if m.state not in ("on", "hold", "homing") or m.raw is None:
                continue
            if m.kind == "joint":
                if m.state != "on" or m.target is None or self.cal is None:
                    continue
                span = self.cal.joints[m.joint]["span"]
                urdf_range = self.robot.joint_range.get(m.name, 2 * math.pi)
                step = max(1, int(max_step / urdf_range * span))
                # ramp inside the calibrated range (never the short way round through the end stops)
                cur = self.cal.to_rel(m.joint, m.goal_raw)
                d = self.cal.to_rel(m.joint, self.cal.to_raw(m.joint, m.target)) - cur
                m.goal_raw = int(self.cal.joints[m.joint]["min"] + cur + max(-step, min(step, d))) % STEPS
                pos[m.id] = m.goal_raw.to_bytes(2, "little")
            elif m.kind == "wheel":
                v = 0.0
                if m.state == "on" and fresh and m.target is not None:
                    # trim is keyed by the target's own sign (the wheel's "forward"/"backward" in the
                    # robot frame, the same direction the calibration UI and patterns use) -- not by the
                    # sign of v below, which also carries m.sign (the mounting flip) and would otherwise
                    # swap the two buckets on every wheel mounted the other way round.
                    trim = self.robot.get_wheel_trim(m.name)
                    v = m.sign * m.target * (trim["pos"] if m.target >= 0 else trim["neg"]) * STEPS / (2 * math.pi)
                lim = cfg["wheels"]["max_steps"]
                spd[m.id] = sm_encode(max(-lim, min(lim, v)), 15).to_bytes(2, "little")
            else:
                spd[m.id] = sm_encode(self._rack_speed(m, fresh), 15).to_bytes(2, "little")
        self.port.sync_write(ADDR_GOAL_POS, 2, pos)
        self.port.sync_write(ADDR_GOAL_SPEED, 2, spd)

    def _rack_speed(self, m, fresh):
        """Z in velocity mode: homing, or a P loop on the unwrapped encoder. Returns steps/s."""
        zc, r = self.robot.cfg["z"], self.robot
        to_steps = STEPS / r.z_mm_per_rev * m.sign       # mm/s -> steps/s
        if m.homing is not None:
            h, now = m.homing, time.monotonic()
            if now - h["t0"] > 0.5 and abs(m.speed) < 30:
                h["stall"] = h["stall"] or now
                if now - h["stall"] > 0.3:
                    m.z_ref = m.unwrapped
                    m.homing = None
                    self.port.write(m.id, ADDR_TORQUE_LIMIT, (1000).to_bytes(2, "little"))
                    m.state = "hold"
                    print(f"[robot] {m.name} homed", flush=True)
                    return 0
            else:
                h["stall"] = None
            if now - h["t0"] > 1.5 * r.z_travel_mm / zc["home_speed_mm_s"]:
                self._fault(m, "homing found no end stop")
                return 0
            return -zc["home_speed_mm_s"] * to_steps
        if m.state != "on" or not fresh or m.target is None or m.z_ref is None:
            return 0
        z = (m.unwrapped - m.z_ref) * m.sign * r.z_mm_per_rev / STEPS
        goal = min(max(m.target * 1000, 0.0), r.z_travel_mm)
        err = goal - z
        v = 0.0 if abs(err) < zc["deadband_mm"] else max(-zc["max_speed_mm_s"], min(zc["max_speed_mm_s"], zc["kp"] * err))
        if (z < -zc["margin_mm"] and v < 0) or (z > r.z_travel_mm + zc["margin_mm"] and v > 0):
            v = 0.0
        moving = m.speed * m.sign * r.z_mm_per_rev / STEPS      # mm/s, measured
        if abs(v) > 10 and moving * math.copysign(1, v) < -5:
            m.away += 1 / BUS_RATE
            if m.away > 0.3:
                self._fault(m, "moves against the command: flip its sign in config/real_robot.json")
                return 0
        else:
            m.away = 0.0
        return v * to_steps

    # ------------------------------------------------------------ calibration (bus thread)
    def calibrate(self, action):
        joints = [m for m in self.motors if m.kind == "joint"]
        if action == "start":
            for m in joints:
                if m.state != "missing":
                    self.set_state(m, "off")
            self.recording = {}
            return None
        if self.recording is None:
            return "not calibrating"
        if action == "cancel":
            self.recording = None
            return None
        rec, self.recording = self.recording, None
        cal = Calibration(self.cal.key if self.cal else self.serial or self.port.device, dict(self.cal.joints) if self.cal else {})
        short = []
        for m in joints:
            r = rec.get(m.id)
            if r is None:
                continue
            span = r[3] - r[2]
            if span < 100:
                short.append(m.joint)
                continue
            cal.joints[m.joint] = {"min": int(r[2] % STEPS), "span": int(min(span, STEPS - 1)),
                                   "invert": cal.joints.get(m.joint, {}).get("invert", False)}
        if short:
            self.recording = rec        # keep going
            return f"joints {', '.join(short)} barely moved: move each joint end stop to end stop"
        if not cal.joints:
            return "no joints were read"
        cal.save()
        self.cal = cal
        print(f"[robot] {self.role}: calibration saved to {cal.path}", flush=True)
        return None

    def calibration_ranges(self):
        if self.recording is None:
            return None
        return {str(i): r[3] - r[2] for i, r in self.recording.items()}


# ---------------------------------------------------------------------- the robot
class Robot:
    def __init__(self, variant, z_mm_per_rev, z_travel_mm, joint_range, sim=None, config=CONFIG):
        with open(config) as f:
            self.cfg = json.load(f)
        self.variant = variant
        self.layout = self.cfg["variants"][variant]
        self.roles = tuple(self.layout["buses"])
        self.pins = dict(self.cfg.get("ports") or {})
        self.wheel_trim = {}      # motor name -> {"pos": gain, "neg": gain}, applied to its goal speed
        try:
            with open(LOCAL) as f:
                local = json.load(f)
                self.pins.update({k: v for k, v in local.get("ports", {}).get(variant, {}).items() if v})
                self.wheel_trim = {k: dict(v) for k, v in local.get("wheel_trim", {}).get(variant, {}).items()}
        except (OSError, ValueError, AttributeError):
            pass
        self.z_mm_per_rev, self.z_travel_mm = z_mm_per_rev, z_travel_mm
        self.joint_range = joint_range         # motor -> joint range (rad), for the arm speed limit
        self.sim = sim                         # list of SimPorts, or None for real serial ports
        self.motors = {}
        for role, b in self.layout["buses"].items():
            for name, v in b["motors"].items():
                self.motors[name] = Motor(name, role, _mid(v), int(v.get("sign", 1)) if isinstance(v, dict) else 1)
        self.groups = [g for g in GROUPS if any(m.group == g for m in self.motors.values())]
        self.buses = {}                        # role -> Bus
        self.lock = threading.Lock()
        self.cmd_time = 0.0
        self.running = True
        self.scanner = threading.Thread(target=self._scan_loop, daemon=True, name="bus-scan")
        self.scanner.start()

    def role_of(self, m):
        return m.bus

    # ------------------------------------------------------------ bus discovery
    def _candidates(self):
        if self.sim is not None:
            return [(p.device, p.serial_number, p) for p in self.sim]
        from serial.tools import list_ports
        out = []
        for p in list_ports.comports():
            if "ttyACM" in p.device or "ttyUSB" in p.device:
                out.append((p.device, p.serial_number, None))
        return out

    def _pinned(self, device, serial):
        for role, pin in self.pins.items():
            if pin and (pin in (device, serial) or os.path.realpath(str(pin)) == os.path.realpath(device)):
                return role
        return None

    def _scan_loop(self):
        while self.running:
            try:
                self._scan()
            except Exception as e:      # never let discovery die
                print(f"[robot] scan error: {e!r}", flush=True)
            time.sleep(2.0)

    def _scan(self):
        with self.lock:
            used = {b.port.device for b in self.buses.values()}
            free_roles = [r for r in self.roles if r not in self.buses]
        if not free_roles:
            return
        found = []
        for device, serial, sim in self._candidates():
            if device in used:
                continue
            pinned = self._pinned(device, serial)
            if pinned and pinned not in free_roles:
                continue
            try:
                port = sim or SerialPort(device, self.cfg["baud"])
            except PortGone:
                continue
            ids = [i for i in range(1, 13) if port.ping(i)]
            if not ids:
                port.close()
                continue
            v = port.read(ids[0], ADDR_VOLT, 1)
            volt = v[0] / 10.0 if v else None
            found.append((pinned, serial or "", device, port, volt, ids))
        found.sort(key=lambda f: (f[0] is None, f[1], f[2]))     # pinned first, then by serial number
        for pinned, serial, device, port, volt, ids in found:
            with self.lock:
                free = [r for r in self.roles if r not in self.buses]
                role = pinned if pinned in free else None
                if role is None and not pinned:
                    scores = [(self._score(r, ids, volt), r) for r in free if not self._pin_present(r)]
                    scores = [sr for sr in scores if sr[0] > 0]
                    if scores:
                        best = max(s_ for s_, _ in scores)
                        role = next(r for s_, r in scores if s_ == best)      # ties: the roles' order
                if role is None:
                    port.close()
                    continue
                bus = Bus(self, port, role, serial or None)
                if any(m.kind == "joint" for m in self.motors.values() if m.bus == role):
                    bus.cal = Calibration.load(serial or device)
                    if self.sim is not None and not bus.cal.joints:      # simulated arms: a plausible range
                        bus.cal.joints = {m.joint: {"min": 1024, "span": 2048, "invert": False}
                                          for m in self.motors.values() if m.bus == role and m.kind == "joint"}
                self.buses[role] = bus
            print(f"[robot] {role} bus on {device} ({serial or 'no serial'}), "
                  f"{volt if volt is not None else '?'} V, IDs {ids}", flush=True)
            for m in bus.motors:
                if m.id in ids:
                    bus.requests.put((bus._found, (m,), queue.Queue(1)))
            bus.start()

    def _score(self, role, ids, volt):
        """how well the IDs that answer (and the voltage) fit a bus of this variant"""
        want = {m.id for m in self.motors.values() if m.bus == role}
        got = set(ids)
        score = len(got & want) - len(got - want) - 0.5 * len(want - got)
        hint = self.layout["buses"][role].get("volt")
        if volt is not None and volt > 3.0 and hint:                 # USB-only power reads ~5 V: ignore that
            score += 3 if (volt < 9.5) == (hint == "low") else -3
        return score

    def _pin_present(self, role):
        """Is the device pinned to this role plugged in (so another bus must not take the role)?"""
        pin = self.pins.get(role)
        return bool(pin) and any(pin in (d, s) or os.path.realpath(str(pin)) == os.path.realpath(d)
                                 for d, s, _ in self._candidates())

    def bus_closed(self, bus):
        with self.lock:
            if self.buses.get(bus.role) is bus:
                del self.buses[bus.role]

    def _bus(self, group_or_role):
        """the bus of a role, or of a group (the first one carrying its motors)"""
        if group_or_role in self.buses:
            return self.buses[group_or_role]
        for m in self.motors.values():
            if m.group == group_or_role and m.bus in self.buses:
                return self.buses[m.bus]
        return None

    # ------------------------------------------------------------ interface for the twin
    def command(self, joints=None, wheels=None, z=None):
        """joints: {name: 0..1}, wheels: {name: rad/s}, z: {name: m}. Called at the control rate."""
        for src in (joints, wheels, z):
            for name, v in (src or {}).items():
                m = self.motors.get(name)
                if m is not None:
                    m.target = float(v)
        self.cmd_time = time.monotonic()

    def state(self, name):
        return self.motors[name].state

    def measured(self, name):
        """Arm joint 0..1 (None if uncalibrated), Z in m (None if not referenced), wheel rad/s."""
        m = self.motors[name]
        if m.state == "missing" or m.raw is None:
            return None
        if m.kind == "joint":
            bus = self.buses.get(m.bus)
            return bus.cal.to_norm(m.joint, m.raw) if bus and bus.cal else None
        if m.kind == "rack":
            if m.z_ref is None or m.unwrapped is None:
                return None
            return (m.unwrapped - m.z_ref) * m.sign * self.z_mm_per_rev / STEPS / 1000
        return m.speed * m.sign * 2 * math.pi / STEPS

    def _run(self, bus, fn, *args, timeout=3.0):
        try:
            r = bus.call(fn, *args).get(timeout=timeout)
        except queue.Empty:
            return "the bus did not answer"
        return str(r) if isinstance(r, Exception) else r

    def set_group(self, group, state):
        """Every present motor of a group to state; returns a list of problems."""
        ms = [m for m in self.motors.values() if m.group == group]
        if not any(m.bus in self.buses for m in ms):
            return [f"{group}: bus not connected"]
        errs = []
        for m in ms:
            if m.state != "missing" and m.bus in self.buses:
                bus = self.buses[m.bus]
                e = self._run(bus, bus.set_state, m, state)
                if e:
                    errs.append(e)
        return errs

    def set_motor(self, name, state):
        m = self.motors[name]
        bus = self.buses.get(m.bus)
        if bus is None:
            return [f"{name}: bus not connected"]
        e = self._run(bus, bus.set_state, m, state)
        return [e] if e else []

    def estop(self):
        """Wheels and Z: torque off. Arms: hold where they are."""
        errs = []
        for g in ("wheels", "z"):
            if self._bus(g):
                errs += self.set_group(g, "off")
        for m in self.motors.values():
            if m.kind == "joint" and m.state == "on":
                errs += self.set_motor(m.name, "hold")
        return errs

    def home_z(self, name=None):
        errs = []
        for m in self.motors.values():
            if m.kind == "rack" and m.state != "missing" and name in (None, m.name):
                errs += self.set_motor(m.name, "homing")
        return errs

    def zero_z(self, name=None):
        """Z = 0 at the current position (the carriage sits on its bottom cap)."""
        bus = self._bus("z")
        if bus is None:
            return ["Z bus not connected"]

        def zero(m):
            if m.unwrapped is None:
                return f"{m.name} has not been read yet"
            m.z_ref = m.unwrapped
            m.fault = None
            return None
        return [e for e in (self._run(bus, zero, m) for m in self.motors.values()
                            if m.kind == "rack" and m.state != "missing" and name in (None, m.name)) if e]

    def calibrate(self, group, action):
        """record the range of every joint on the bus that carries this group (arm, or head)"""
        bus = self._bus(group if group.endswith("_arm") or group == "head" else f"{group}_arm")
        if bus is None:
            return [f"{group}: bus not connected"]
        e = self._run(bus, bus.calibrate, action)
        return [e] if e else []

    # ------------------------------------------------------------ wheel trim (direction-asymmetry fix)
    def get_wheel_trim(self, name):
        """{"pos", "neg"}: multiplier on this wheel's goal speed, keyed by its own target's sign (the
        robot-frame direction the calibration UI uses: "pos" rolls the robot forward). Since a given
        motor's mounting sign is fixed, each bucket still corresponds to one consistent physical servo
        direction, so this corrects the servo/gearbox's own forward/backward asymmetry either way."""
        t = self.wheel_trim.get(name, {})
        return {"pos": float(t.get("pos", 1.0)), "neg": float(t.get("neg", 1.0))}

    def set_wheel_trim(self, name, direction, value):
        m = self.motors.get(name)
        if m is None or m.kind != "wheel":
            return [f"{name}: not a wheel motor"]
        if direction not in ("pos", "neg"):
            return [f"unknown direction {direction!r}"]
        trim = self.wheel_trim.setdefault(name, {"pos": 1.0, "neg": 1.0})
        trim[direction] = max(0.3, min(1.7, float(value)))
        self._save_wheel_trim()
        return []

    def reset_wheel_trim(self, name=None):
        if name is None:
            for n, m in list(self.motors.items()):
                if m.kind == "wheel":
                    self.wheel_trim.pop(n, None)
        else:
            self.wheel_trim.pop(name, None)
        self._save_wheel_trim()
        return []

    def _save_wheel_trim(self):
        try:
            local = {}
            if os.path.exists(LOCAL):
                with open(LOCAL) as f:
                    local = json.load(f)
            local.setdefault("wheel_trim", {})[self.variant] = self.wheel_trim
            with open(LOCAL, "w") as f:
                json.dump(local, f, indent=2)
        except (OSError, ValueError) as e:
            print(f"[robot] could not save wheel trim: {e}", flush=True)

    def swap_arms(self):
        """Swap the two arm buses (left <-> right), and remember it by serial number."""
        ra, rb = self.layout.get("swap", [None, None])
        errs = []
        for g in ("left_arm", "right_arm", "head"):
            if self._bus(g):
                errs += [e for e in self.set_group(g, "off") if "missing" not in e]
        with self.lock:
            a, b = self.buses.get(ra), self.buses.get(rb)
            pins = {ra: self.pins.get(rb), rb: self.pins.get(ra)}
            if a is not None:
                pins[rb] = a.serial or a.port.device
            if b is not None:
                pins[ra] = b.serial or b.port.device
            self.pins.update(pins)
            for bus in (a, b):                  # stop both; the scanner reopens them under their new roles
                if bus is not None:
                    bus.running = False
        try:
            local = {}
            if os.path.exists(LOCAL):
                with open(LOCAL) as f:
                    local = json.load(f)
            local.setdefault("ports", {}).setdefault(self.variant, {}).update({k: v for k, v in pins.items() if v})
            with open(LOCAL, "w") as f:
                json.dump(local, f, indent=2)
        except (OSError, ValueError) as e:
            errs.append(f"could not save {LOCAL}: {e}")
        return errs

    def status(self):
        groups = {}
        for g in self.groups:
            ms = [m for m in self.motors.values() if m.group == g]
            states = {m.state for m in ms if m.state != "missing"}
            groups[g] = {"state": (states.pop() if len(states) == 1 else "mixed") if states else "missing",
                         "present": sum(m.state != "missing" for m in ms), "total": len(ms)}
        buses = {}
        for role in self.roles:
            b = self.buses.get(role)
            if b is None:
                buses[role] = None
                continue
            buses[role] = {"device": b.port.device, "serial": b.serial, "volt": b.volt, "rate": round(b.rate),
                           "calibrated": bool(b.cal and b.cal.joints) if b.cal is not None else None,
                           "calibrating": b.calibration_ranges()}
        motors = {}
        for name, m in self.motors.items():
            meas = self.measured(name) if m.state != "missing" else None
            motors[name] = {"group": m.group, "bus": m.bus, "id": m.id, "kind": m.kind, "state": m.state, "fault": m.fault,
                            "raw": m.raw, "pos": None if meas is None else round(meas, 4),
                            "target": None if m.target is None else round(float(m.target), 4),
                            "temp": m.temp, "volt": m.volt, "load": m.load,
                            "referenced": m.z_ref is not None if m.kind == "rack" else None}
        return {"variant": self.variant, "buses": buses, "groups": groups, "motors": motors,
                "swap": self.layout.get("swap"),
                "wheel_trim": {n: self.get_wheel_trim(n) for n, m in self.motors.items() if m.kind == "wheel"}}

    def close(self):
        """Stop the wheels and Z (torque off); arms keep holding whatever they hold."""
        self.running = False
        for g in ("wheels", "z"):
            if self._bus(g):
                self.set_group(g, "off")
        for b in list(self.buses.values()):
            b.running = False
        for b in list(self.buses.values()):
            b.join(timeout=1.0)
