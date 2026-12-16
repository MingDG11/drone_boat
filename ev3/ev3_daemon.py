"""EV3 50 Hz real-time motor and gyro daemon for ev3dev2."""

import argparse
import json
import logging
import select
import signal
import socket
import time
from typing import Any, Dict, Optional, Tuple

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [EV3] %(levelname)s %(message)s",
)
logger = logging.getLogger("ev3_daemon")

SLEW_RATE_PER_SEC = 1.5  # Smooth thrust ramp for 36 in x 19 in catamaran inertia (AUTO mode)
USB_WATCHDOG_S = 1.0
BATTERY_READ_INTERVAL_S = 1.0
MAX_THRUST_RPM = 170.0
MAX_CONVEYOR_RPM = 150.0
DEFAULT_CONVEYOR_SPEED = 0.85
MIN_CONVEYOR_SPEED = 0.20
MAX_CONVEYOR_SPEED = 1.00
LEFT_MOTOR_SIGN = 1
RIGHT_MOTOR_SIGN = -1


def clamp(value: float, low: float, high: float) -> float:
    """Clamp numeric value to [low, high]."""
    return max(low, min(high, value))


def wrap_angle_deg(angle: float) -> float:
    """Wrap angle error into [-180, 180] degrees."""
    return (angle + 180.0) % 360.0 - 180.0


class EV3Command:
    """Latest command packet received from Raspberry Pi 5."""

    def __init__(
        self,
        seq: int = 0,
        mode: str = "MANUAL",
        throttle: float = 0.0,
        yaw_rate: float = 0.0,
        conveyor: int = 0,
        conveyor_speed: float = DEFAULT_CONVEYOR_SPEED,
        gyro_reset: bool = False,
    ) -> None:
        self.seq = seq
        self.mode = mode
        self.throttle = throttle
        self.yaw_rate = yaw_rate
        self.conveyor = conveyor
        self.conveyor_speed = conveyor_speed
        self.gyro_reset = gyro_reset


class EV3Telemetry:
    """Telemetry packet returned to Raspberry Pi 5."""

    def __init__(
        self,
        seq_ack: int = 0,
        gyro_yaw_deg: float = 0.0,
        gyro_rate_dps: float = 0.0,
        gyro_drift_ok: bool = False,
        left_rpm: float = 0.0,
        right_rpm: float = 0.0,
        conveyor_rpm: float = 0.0,
        conveyor_jam: bool = False,
        prop_stall: bool = False,
        battery_v: float = 0.0,
        watchdog_tripped: bool = True,
    ) -> None:
        self.seq_ack = seq_ack
        self.gyro_yaw_deg = gyro_yaw_deg
        self.gyro_rate_dps = gyro_rate_dps
        self.gyro_drift_ok = gyro_drift_ok
        self.left_rpm = left_rpm
        self.right_rpm = right_rpm
        self.conveyor_rpm = conveyor_rpm
        self.conveyor_jam = conveyor_jam
        self.prop_stall = prop_stall
        self.battery_v = battery_v
        self.watchdog_tripped = watchdog_tripped

    def to_dict(self) -> Dict[str, Any]:
        return {
            "seq_ack": self.seq_ack,
            "gyro_yaw_deg": round(self.gyro_yaw_deg, 2),
            "gyro_rate_dps": round(self.gyro_rate_dps, 2),
            "gyro_drift_ok": self.gyro_drift_ok,
            "left_rpm": round(self.left_rpm, 1),
            "right_rpm": round(self.right_rpm, 1),
            "conveyor_rpm": round(self.conveyor_rpm, 1),
            "conveyor_jam": self.conveyor_jam,
            "prop_stall": self.prop_stall,
            "battery_v": round(self.battery_v, 2),
            "watchdog_tripped": self.watchdog_tripped,
        }


class HardwareBackend:
    """Abstract actuator & sensor interface for EV3 hardware."""

    def read_sensors(self, dt: float) -> Dict[str, float]:
        raise NotImplementedError

    def write_actuators(
        self, left_duty: float, right_duty: float, conv_duty: float
    ) -> None:
        raise NotImplementedError

    def stop_all(self) -> None:
        raise NotImplementedError

    def reset_gyro(self) -> None:
        raise NotImplementedError


class Ev3DevHardwareBackend(HardwareBackend):
    """LEGO Mindstorms EV3 hardware backend via python-ev3dev2."""

    def __init__(self) -> None:
        from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, OUTPUT_D
        from ev3dev2.power import PowerSupply
        from ev3dev2.sensor import INPUT_1
        from ev3dev2.sensor.lego import GyroSensor

        self.left_motor = LargeMotor(OUTPUT_A)
        self.right_motor = LargeMotor(OUTPUT_D)
        self.conv_motor = LargeMotor(OUTPUT_B)
        self.gyro = GyroSensor(INPUT_1)
        self.power = PowerSupply()
        self._gyro_offset = 0.0
        self._last_left_sp = None  # type: Optional[int]
        self._last_right_sp = None  # type: Optional[int]
        self._last_conv_sp = None  # type: Optional[int]
        self._left_running = False
        self._right_running = False
        self._conv_running = False
        self._cached_battery_v = None  # type: Optional[float]
        self._battery_age_s = BATTERY_READ_INTERVAL_S

        for m in (self.left_motor, self.right_motor, self.conv_motor):
            m.stop_action = "brake"

    def reset_gyro(self) -> None:
        angle, _ = self.gyro.angle_and_rate
        self._gyro_offset = float(angle)

    def _apply_motor_sp(
        self, motor: Any, sp: int, last_sp: Optional[int], running: bool
    ) -> Tuple[Optional[int], bool]:
        if sp == 0:
            if running or last_sp != 0:
                motor.stop()
            return 0, False
        if sp != last_sp or not running:
            motor.duty_cycle_sp = sp
            motor.run_direct()
        return sp, True

    def write_actuators(
        self, left_duty: float, right_duty: float, conv_duty: float
    ) -> None:
        left_sp = int(round(clamp(left_duty, -1.0, 1.0) * LEFT_MOTOR_SIGN * 100))
        right_sp = int(round(clamp(right_duty, -1.0, 1.0) * RIGHT_MOTOR_SIGN * 100))
        conv_sp = 0 if abs(conv_duty) < 0.02 else int(round(clamp(conv_duty, -1.0, 1.0) * 100))

        self._last_left_sp, self._left_running = self._apply_motor_sp(
            self.left_motor, left_sp, self._last_left_sp, self._left_running
        )
        self._last_right_sp, self._right_running = self._apply_motor_sp(
            self.right_motor, right_sp, self._last_right_sp, self._right_running
        )
        self._last_conv_sp, self._conv_running = self._apply_motor_sp(
            self.conv_motor, conv_sp, self._last_conv_sp, self._conv_running
        )

    def stop_all(self) -> None:
        for m in (self.left_motor, self.right_motor, self.conv_motor):
            try:
                m.stop()
            except Exception:
                pass
        self._last_left_sp = None
        self._last_right_sp = None
        self._last_conv_sp = None
        self._left_running = False
        self._right_running = False
        self._conv_running = False

    def read_sensors(self, dt: float) -> Dict[str, float]:
        angle, rate = self.gyro.angle_and_rate
        self._battery_age_s += dt
        if self._cached_battery_v is None or self._battery_age_s >= BATTERY_READ_INTERVAL_S:
            self._cached_battery_v = float(self.power.measured_volts)
            self._battery_age_s = 0.0
        return {
            "gyro_yaw_deg": (float(angle) - self._gyro_offset) % 360.0,
            "gyro_rate_dps": float(rate),
            "left_rpm": float(self.left_motor.speed) * LEFT_MOTOR_SIGN * 60.0 / 360.0,
            "right_rpm": float(self.right_motor.speed) * RIGHT_MOTOR_SIGN * 60.0 / 360.0,
            "conveyor_rpm": float(self.conv_motor.speed) * 60.0 / 360.0,
            "battery_v": self._cached_battery_v,
        }


class EV3Controller:
    """Deterministic 50 Hz EV3 control loop independent of socket I/O."""

    def __init__(
        self,
        backend: HardwareBackend,
        drift_check_window_s: float = 2.0,
    ) -> None:
        self.backend = backend
        self.cmd = EV3Command()
        self.last_packet_time = None

        self._left_duty = 0.0
        self._right_duty = 0.0
        self._heading_lock_deg = None

        # Boot stationary gyro drift check
        self._drift_window_s = drift_check_window_s
        self._drift_stable_s = 0.0
        self._gyro_drift_ok = False

        # Conveyor jam reflex state machine
        self._conv_stall_s = 0.0
        self._conv_phase = "RUN"  # RUN | PAUSE | REVERSE
        self._conv_phase_timer = 0.0
        self._conv_retries = 0
        self._conveyor_jam = False

        # Propeller stall state
        self._prop_stall_s = 0.0
        self._prop_stall = False

        self.telemetry = EV3Telemetry(
            watchdog_tripped=True,
        )

    def handle_packet(self, payload: Dict[str, Any], now: Optional[float] = None) -> Dict[str, Any]:
        """Update latest command from Pi 5 JSON packet and return current telemetry."""
        t = time.monotonic() if now is None else now
        self.last_packet_time = t

        if payload.get("gyro_reset"):
            self.backend.reset_gyro()
            self._heading_lock_deg = 0.0

        prev_conv = self.cmd.conveyor
        new_conv = int(clamp(int(payload.get("conveyor", 0)), -1, 1))
        if new_conv == 0 and prev_conv != 0:
            self._conv_retries = 0
            self._conv_stall_s = 0.0
            self._conv_phase = "RUN"
            self._conveyor_jam = False

        conv_speed = clamp(
            float(payload.get("conveyor_speed", self.cmd.conveyor_speed)),
            MIN_CONVEYOR_SPEED,
            MAX_CONVEYOR_SPEED,
        )

        self.cmd = EV3Command(
            seq=int(payload.get("seq", 0)),
            mode=str(payload.get("mode", "MANUAL")),
            throttle=clamp(float(payload.get("throttle", 0.0)), -1.0, 1.0),
            yaw_rate=clamp(float(payload.get("yaw_rate", 0.0)), -1.0, 1.0),
            conveyor=new_conv,
            conveyor_speed=conv_speed,
            gyro_reset=bool(payload.get("gyro_reset", False)),
        )
        self.telemetry.seq_ack = self.cmd.seq
        return self.telemetry.to_dict()

    def step(self, dt: float = 0.02, now: Optional[float] = None) -> EV3Telemetry:
        """Advance control loop by dt seconds (50 Hz)."""
        t = time.monotonic() if now is None else now
        sensors = self.backend.read_sensors(dt)

        gyro_yaw = sensors["gyro_yaw_deg"]
        gyro_rate = sensors["gyro_rate_dps"]

        # Stationary gyro drift check
        if not self._gyro_drift_ok:
            if abs(gyro_rate) <= 1.0:
                self._drift_stable_s += dt
                if self._drift_stable_s >= self._drift_window_s:
                    self._gyro_drift_ok = True
            else:
                self._drift_stable_s = 0.0

        # 1.0 s USB Watchdog
        link_stale = self.last_packet_time is None or (t - self.last_packet_time) > USB_WATCHDOG_S
        if link_stale:
            self._left_duty = 0.0
            self._right_duty = 0.0
            self._heading_lock_deg = None
            self.backend.stop_all()
            self.telemetry = EV3Telemetry(
                seq_ack=self.cmd.seq,
                gyro_yaw_deg=gyro_yaw,
                gyro_rate_dps=gyro_rate,
                gyro_drift_ok=self._gyro_drift_ok,
                left_rpm=sensors["left_rpm"],
                right_rpm=sensors["right_rpm"],
                conveyor_rpm=sensors["conveyor_rpm"],
                conveyor_jam=self._conveyor_jam,
                prop_stall=self._prop_stall,
                battery_v=sensors["battery_v"],
                watchdog_tripped=True,
            )
            return self.telemetry

        # Differential thrust + Gyro heading hold when driving straight
        yaw_cmd = self.cmd.yaw_rate
        if abs(yaw_cmd) < 0.05 and abs(self.cmd.throttle) > 0.05:
            if self._heading_lock_deg is None:
                self._heading_lock_deg = gyro_yaw
            err = wrap_angle_deg(self._heading_lock_deg - gyro_yaw)
            pid_yaw = clamp(0.018 * err - 0.004 * gyro_rate, -0.35, 0.35)
        else:
            self._heading_lock_deg = None
            pid_yaw = yaw_cmd

        target_left = clamp(self.cmd.throttle + pid_yaw, -1.0, 1.0)
        target_right = clamp(self.cmd.throttle - pid_yaw, -1.0, 1.0)

        # Instant response in MANUAL (and instant zero-stop); smooth slew ramp in AUTO
        if self.cmd.mode == "MANUAL" or (abs(target_left) < 0.02 and abs(target_right) < 0.02):
            self._left_duty = target_left
            self._right_duty = target_right
        else:
            max_delta = SLEW_RATE_PER_SEC * dt
            self._left_duty += clamp(target_left - self._left_duty, -max_delta, max_delta)
            self._right_duty += clamp(target_right - self._right_duty, -max_delta, max_delta)

        # Prop stall detection
        if abs(self.cmd.throttle) > 0.25 and (
            abs(sensors["left_rpm"]) < 0.20 * abs(self._left_duty) * MAX_THRUST_RPM
            or abs(sensors["right_rpm"]) < 0.20 * abs(self._right_duty) * MAX_THRUST_RPM
        ):
            self._prop_stall_s += dt
            if self._prop_stall_s >= 1.0:
                self._prop_stall = True
        else:
            self._prop_stall_s = 0.0
            self._prop_stall = False

        # Conveyor control + encoder jam-reverse reflex
        conv_duty = self._step_conveyor(dt, sensors["conveyor_rpm"])

        self.backend.write_actuators(self._left_duty, self._right_duty, conv_duty)

        self.telemetry = EV3Telemetry(
            seq_ack=self.cmd.seq,
            gyro_yaw_deg=gyro_yaw,
            gyro_rate_dps=gyro_rate,
            gyro_drift_ok=self._gyro_drift_ok,
            left_rpm=sensors["left_rpm"],
            right_rpm=sensors["right_rpm"],
            conveyor_rpm=sensors["conveyor_rpm"],
            conveyor_jam=self._conveyor_jam,
            prop_stall=self._prop_stall,
            battery_v=sensors["battery_v"],
            watchdog_tripped=False,
        )
        return self.telemetry

    def _step_conveyor(self, dt: float, actual_rpm: float) -> float:
        if self.cmd.conveyor == 0 or self._conveyor_jam:
            return 0.0

        if self._conv_phase == "PAUSE":
            self._conv_phase_timer -= dt
            if self._conv_phase_timer <= 0.0:
                self._conv_phase = "REVERSE"
                self._conv_phase_timer = 0.8
            return 0.0

        if self._conv_phase == "REVERSE":
            self._conv_phase_timer -= dt
            if self._conv_phase_timer <= 0.0:
                self._conv_phase = "RUN"
                self._conv_stall_s = 0.0
            return -0.60 * float(self.cmd.conveyor)

        # Normal forward/reverse run
        speed = clamp(self.cmd.conveyor_speed, MIN_CONVEYOR_SPEED, MAX_CONVEYOR_SPEED)
        target_rpm = MAX_CONVEYOR_RPM * speed
        if abs(actual_rpm) < 0.25 * target_rpm:
            self._conv_stall_s += dt
            if self._conv_stall_s >= 0.6:
                if self._conv_retries >= 2:
                    self._conveyor_jam = True
                    return 0.0
                self._conv_retries += 1
                self._conv_phase = "PAUSE"
                self._conv_phase_timer = 0.1
                self._conv_stall_s = 0.0
                return 0.0
        else:
            self._conv_stall_s = 0.0

        return speed * float(self.cmd.conveyor)


def run_udp_server(host: str, port: int) -> None:
    """Run 50 Hz EV3 control loop alongside non-blocking UDP telemetry socket."""
    backend = Ev3DevHardwareBackend()
    controller = EV3Controller(backend=backend)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((host, port))
    sock.setblocking(False)
    logger.info("EV3 daemon listening on udp://%s:%d", host, port)

    running = True

    def _stop_handler(_signum: int, _frame: Any) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop_handler)
    signal.signal(signal.SIGTERM, _stop_handler)

    target_dt = 0.02
    last_step_time = time.monotonic()
    try:
        while running:
            loop_start = time.monotonic()
            actual_dt = clamp(loop_start - last_step_time, 0.005, 0.25)
            last_step_time = loop_start

            while True:
                try:
                    data, addr = sock.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    payload = json.loads(data.decode("utf-8"))
                    reply = controller.handle_packet(payload, now=loop_start)
                    sock.sendto(json.dumps(reply).encode("utf-8"), addr)
                except Exception as exc:
                    logger.warning("Invalid UDP packet: %s", exc)

            controller.step(dt=actual_dt, now=loop_start)
            elapsed = time.monotonic() - loop_start
            remaining = target_dt - elapsed
            if remaining > 0.0:
                try:
                    select.select([sock], [], [], remaining)
                except (OSError, ValueError):
                    break
    finally:
        backend.stop_all()
        sock.close()
        logger.info("EV3 daemon stopped cleanly.")


def main() -> None:
    parser = argparse.ArgumentParser(description="Waste Drone Boat EV3 50 Hz Controller Daemon")
    parser.add_argument("--host", default="0.0.0.0", help="UDP bind host")
    parser.add_argument("--port", type=int, default=5005, help="UDP bind port")
    args = parser.parse_args()
    run_udp_server(args.host, args.port)


if __name__ == "__main__":
    main()
