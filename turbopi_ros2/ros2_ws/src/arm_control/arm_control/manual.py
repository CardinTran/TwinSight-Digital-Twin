"""Real-hardware pulse commissioning over a terminal with no key-up events."""

import argparse
import curses
import json
import math
from pathlib import Path
import select
import signal
import sys
import time

from .calibration import load_calibration
from .lifecycle import load_lifecycle_config
from .manual_calibration import (
    CALIBRATION, CONFIG_FILES, DEFAULT_PULSE_US, LIFECYCLE, PENDING,
    atomic_json, commissioned_config, commissioning_bounds,
)
from .pca9685_driver import BusOwnership, HardwareError, MODE1, PCA9685, PwmTiming

BUS, ADDRESS = 1, 0x40
UPDATE = 0.1
EXPIRY = 0.18
SPEEDS = (("PRECISION", 5), ("SLOW", 10), ("NORMAL", 20))
LABELS = ("Base", "Shoulder", "Elbow", "Wrist Pitch", "Wrist Roll", "Gripper")
MOVEMENT = ("ad", "ws", "qe", "rf", "zc", "tg")
MAX_ROUTE_STEPS = 600


def check_controllers(ownership):
    ownership.check_other_users()
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = path.read_bytes().split(b"\0")
        except (FileNotFoundError, ProcessLookupError):
            continue
        known = {b"arm_controller", b"arm.launch.py", b"servo_jog.py"}
        if any(arg.rsplit(b"/", 1)[-1] in known for arg in args[:5]):
            raise HardwareError(f"Stop the competing arm process (PID {path.parent.name}) first")


def read_number(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Enter a finite number")
    return number


class Session:
    def __init__(self, directory, ownership):
        self.directory, self.ownership = directory, ownership
        self.timing = PwmTiming(50, 25_000_000)
        self.original = {name: (directory / name).read_bytes().decode("utf-8") for name in CONFIG_FILES}
        self.joints = load_calibration(directory / CALIBRATION, self.timing)
        self.lifecycle = load_lifecycle_config(directory / LIFECYCLE, self.joints)
        self.names = list(self.joints)
        if [joint.channel for joint in self.joints.values()] != list(range(6)):
            raise ValueError("Configured joint/channel order differs from the physical TwinSight mapping")
        self.candidates = directory / "manual-candidates.json"
        self.evidence = json.loads(self.candidates.read_text()) if self.candidates.exists() else {}
        evidence = self.evidence.setdefault("joints", {})
        self.records = [evidence.setdefault(name, {}) for name in self.names]
        verified = not self.lifecycle["simulation_only"] and self.lifecycle["physically_verified"]
        self.start = []
        self.limits = []
        for i, joint in enumerate(self.joints.values()):
            pulse = joint.reference_pulse_us if joint.verified else DEFAULT_PULSE_US
            if verified and joint.verified:
                pulse = joint.pulse_for_angle(self.lifecycle["profiles"]["PARK"][i])
            default = commissioning_bounds(joint)
            if not default[0] <= pulse <= default[1]:
                raise ValueError(f"{joint.name}: activation target {pulse:g} us is outside the commissioning range")
            low, high = self.records[i].get("window", default)
            low, high = max(low, default[0]), min(high, default[1])
            if not low <= pulse <= high or low == high:
                low, high = default
            self.timing.count_bounds(low, high)
            self.start.append(pulse)
            self.limits.append((low, high))
        self.targets = list(self.start)
        self.active = set()
        self.pending = {}
        self.speed = self.selected = 0
        self.board = None
        self.fault = None
        self.route = []
        self.teaching = self.validated = False
        self.return_expires = None
        self.hold_until = 0
        self.message = "Read-only probe passed. Select a channel, then X."
        self.saved = False

    def stop(self):
        self.pending.clear()
        self.return_expires = None

    def persist(self):
        atomic_json(self.candidates, self.evidence)

    def write(self, i, pulse):
        self.board.set_pulse_us(i, pulse, *self.limits[i])
        self.targets[i] = pulse

    def output_failed(self, error):
        self.stop()
        self.fault = str(error)

    def activate(self, screen):
        i = self.selected
        if i in self.active:
            raise ValueError("Selected channel already holds PWM")
        if self.lifecycle["power"]["require_voltage"] or self.lifecycle["power"]["require_current"]:
            raise ValueError("Configured power telemetry is required and unavailable in this utility")
        low, high = self.limits[i]
        self.timing.pulse_to_count(self.start[i], low, high)
        lines = [
            f"Activate channel {i} {LABELS[i]} at {self.start[i]:.3f} us.",
            "Chassis immobilized, arm in its supported cradle, joint physically matches the target.",
            "Supply voltage, polarity, capacity and accessible physical cutoff verified.",
            "This PCA board and I²C adapter are dedicated to the arm; other writers have stopped.",
            "Confirm clearance before jogging toward either pulse limit.",
        ]
        if self.board is None:
            lines.append("First activation clears all prior PWM on this board. Support every joint.")
        token = "SUPPORTED"
        if len(self.active) == 5:
            lines.append("Staged assembled activation and the simultaneous six-servo load have been validated.")
            token = "SIX VERIFIED"
        require(screen, lines, token)
        check_controllers(self.ownership)
        if self.board is None:
            self.board = PCA9685(BUS, ADDRESS, self.timing, ownership=self.ownership)
        self.write(i, self.start[i])
        self.active.add(i)
        self.message = f"{LABELS[i]} PWM enabled at {self.start[i]:.3f} us"

    def current(self):
        if self.selected not in self.active:
            raise ValueError("Activate the selected channel first")
        return self.targets[self.selected]

    def park(self, screen):
        if len(self.active) != 6:
            raise ValueError("All six channels must be holding to record a complete PARK candidate")
        require(screen, ["Record the displayed pulses as a PARK candidate.",
                         "Verify the observed pose is physically in the load-bearing cradle."], "CRADLE")
        self.evidence["park"] = list(self.targets)
        self.route.clear()
        self.teaching = self.validated = False
        self.persist()
        self.message = "PARK candidate saved"

    def teach(self, screen):
        if len(self.active) != 6 or self.targets != self.evidence.get("park"):
            raise ValueError("Teaching must begin while all channels hold the recorded PARK pulses")
        require(screen, ["Verify the physical cradle supports the arm at the recorded PARK.",
                         "Jog away in Precision mode, one joint at a time. Press Y at the departure pose."],
                "TEACH")
        self.speed = 0
        self.route = [tuple(self.targets)]
        self.teaching, self.validated = True, False
        self.message = "Recording Precision steps from PARK. Y validates the observed reverse path."

    def approve_route(self, screen):
        if not self.teaching or len(self.route) < 2:
            raise ValueError("Teach a path from PARK with B and Precision jogs first")
        require(screen, ["Validate the exact recorded steps in reverse, including clearance and cradle entry.",
                         "Verify the path is safe with up to ten Precision updates per second.",
                         "H replays the approved path toward PARK while H repeat continues."], "REVERSE CLEAR")
        self.teaching, self.validated = False, True
        self.message = "Reverse path approved for this session. Hold H to return."

    def set_window(self, screen):
        i = self.selected
        joint = self.joints[self.names[i]]
        minimum, maximum = commissioning_bounds(joint)
        text = prompt(screen, [
            f"{LABELS[i]}: enter lower and upper commissioning bounds in us, separated by a space.",
            f"Allowed range: {minimum:g} through {maximum:g} us.",
        ])
        values = text.split()
        if len(values) != 2:
            raise ValueError("Enter exactly two pulse bounds")
        low, high = map(read_number, values)
        if not minimum <= low < high <= maximum:
            raise ValueError("Window must fit inside the allowed pulse range")
        if not all(low <= pulse <= high for pulse in (self.start[i], self.targets[i])):
            raise ValueError("Window must contain both the activation pulse and current target")
        self.timing.count_bounds(low, high)
        require(screen, [f"Physically validate clearance for {LABELS[i]} over {low:g}–{high:g} us."],
                "CLEARANCE")
        self.records[i]["window"] = [low, high]
        self.persist()
        self.limits[i] = low, high
        self.route.clear()
        self.teaching = self.validated = False
        self.message = "Commissioning window saved"

    def record(self, screen, key):
        i = self.selected
        record = self.records[i]
        pulse = self.current()
        if key in "ilm":
            field = {"i": "reference", "l": "minimum", "m": "maximum"}[key]
            record[field] = pulse
            self.message = f"{LABELS[i]} candidate {field} recorded at {pulse:.3f} us"
        elif key == "o":
            direction = prompt(screen, ["As pulse increases, does the observed Unity-model angle increase (+) or decrease (-)?"])
            if direction not in ("+", "-"):
                raise ValueError("Enter + or -")
            record["direction"] = 1 if direction == "+" else -1
            self.message = f"{LABELS[i]} observed direction saved"
        elif key == "j":
            angle = read_number(prompt(screen, [f"{LABELS[i]}: enter the measured Unity-model angle in degrees at {pulse:.3f} us."]))
            record.setdefault("angles", {})[format(pulse, ".17g")] = math.radians(angle)
            self.message = f"{LABELS[i]} measured angle saved"
        else:
            values = prompt(screen, ["Enter physically validated velocity (rad/s) and acceleration (rad/s²), separated by a space."]).split()
            if len(values) != 2:
                raise ValueError("Enter exactly two rates")
            velocity, acceleration = map(read_number, values)
            if min(velocity, acceleration) <= 0:
                raise ValueError("Rates must be positive")
            record.update(velocity=velocity, acceleration=acceleration)
            self.message = f"{LABELS[i]} validated rates saved"
        self.persist()

    def review(self, screen):
        def details():
            for i, item in enumerate(self.records):
                direction = {1: "+", -1: "-"}.get(item.get("direction"), "?")
                yield f"{LABELS[i]} ref/min/max: {item.get('reference', '?')}/{item.get('minimum', '?')}/{item.get('maximum', '?')} us, sign {direction}"
                angles = ", ".join(f"{pulse} us={math.degrees(angle):.4g} deg"
                                   for pulse, angle in item.get("angles", {}).items())
                yield f"  {angles or 'No angles'}"
                yield f"  Rates: {item.get('velocity', '?')} rad/s, {item.get('acceleration', '?')} rad/s²"
        lines = [f"PARK candidate (us): {self.evidence.get('park')}", *details()]
        try:
            documents = commissioned_config(self.joints, self.lifecycle, self.evidence, self.timing)
        except (ValueError, ArithmeticError) as exc:
            acknowledge(screen, lines + [str(exc)])
            return
        import yaml
        for entry in yaml.safe_load(documents[CALIBRATION])["joints"]:
            lines += [f"{entry['name']}: {entry['pulse_us_per_rad']:.5g} us/rad, "
                      f"ref angle {entry['zero_offset_rad']:.5g}, PARK {entry['home_rad']:.5g} rad"]
        if len(self.active) != 6 or self.targets != self.evidence.get("park") or self.fault:
            acknowledge(screen, lines + ["To publish, hold all six channels at the observed supported PARK."])
            return
        if self.saved:
            acknowledge(screen, lines + ["Config already staged for host publication. Exit to apply it."])
            return
        require(screen, lines + [
            "Verify all measured directions, endpoints, rates, assembled activation and supply under load.",
            "Verify physical cradle arrival/support and geometry for ROS/Unity use.",
            "Publish PARK = HOME = TEST. Existing config is backed up.",
        ], "COMMISSIONED")
        atomic_json(self.directory / PENDING, {"before": self.original, "after": documents})
        self.saved = True
        self.message = "Commissioned pair staged. Exit to publish on the Pi host."

    def release(self, screen):
        if not self.active:
            raise ValueError("No channels have been activated in this session")
        require(screen, ["Mechanically support all gravity-loaded joints before removing PWM.",
                         "This releases all PWM and exits. Servo power remains external."], "RELEASE SUPPORTED")
        self.board.disable_all()
        self.active.clear()
        raise SystemExit(0)

    def command(self, screen, key, now):
        if self.saved and key not in (" ", "!", "u"):
            raise ValueError("Commissioned config is staged. Esc publishes and retains PWM, or ! releases at supported PARK.")
        if key in "h" + "".join(MOVEMENT) and now < self.hold_until:
            # Trailing auto-repeat after Space must go quiet before rearming.
            self.hold_until = now + EXPIRY
            return
        if key in "123":
            if self.teaching and key != "1":
                raise ValueError("Path recording uses Precision. Press Y to end recording.")
            self.stop()
            self.speed = int(key) - 1
            return
        if key == "h":
            if not self.validated or tuple(self.targets) != self.route[-1]:
                raise ValueError("H requires an approved taught path and its exact current endpoint")
            if len(self.route) == 1:
                self.message = "PARK command reached. Verify physical cradle support."
                return
            self.pending.clear()
            self.return_expires = now + EXPIRY
            return
        for i, keys in enumerate(MOVEMENT):
            if key in keys:
                if i not in self.active:
                    raise ValueError(f"{LABELS[i]} PWM is off. Select it and press X.")
                if self.validated:
                    self.route.clear()
                    self.validated = False
                self.return_expires = None
                sign = -1 if key == keys[0] else 1
                if self.records[i].get("reverse_keys", False):
                    sign = -sign
                if self.teaching:
                    self.pending.clear()
                self.pending[i] = sign, now + EXPIRY
                return
        self.stop()
        if key == "\t":
            self.selected = (self.selected + 1) % 6
        elif key == " ":
            self.hold_until = now + EXPIRY
            self.message = "Hold: no pending motion"
        elif key == "x":
            self.activate(screen)
        elif key == "p":
            self.park(screen)
        elif key == "b":
            self.teach(screen)
        elif key == "y":
            self.approve_route(screen)
        elif key == "n":
            self.set_window(screen)
        elif key in "ilmojv":
            self.record(screen, key)
        elif key == "k":
            record = self.records[self.selected]
            record["reverse_keys"] = not record.get("reverse_keys", False)
            self.persist()
            self.message = f"{LABELS[self.selected]} key directions reversed"
        elif key == "u":
            self.review(screen)
        elif key == "!":
            self.release(screen)

    def tick(self, now):
        if self.return_expires is not None:
            if now < self.return_expires:
                goal = self.route[-2]
                current = self.route[-1]
                channel, = (i for i in self.active if current[i] != goal[i])
                self.write(channel, goal[channel])
                self.route.pop()
                self.message = "Returning along taught path" if len(self.route) > 1 else "PARK command reached. Verify cradle support."
            self.return_expires = None
        step = SPEEDS[self.speed][1]
        pending, self.pending = self.pending, {}
        for i, (sign, expires) in pending.items():
            if now >= expires:
                continue
            if self.teaching and len(self.route) >= MAX_ROUTE_STEPS:
                self.message = "Path recording full. Press Y to review the reverse path."
                break
            low, high = self.limits[i]
            old = self.targets[i]
            pulse = min(high, max(low, old + sign * step))
            if pulse == old:
                self.message = f"{LABELS[i]} at commissioning limit"
                continue
            self.write(i, pulse)
            if self.teaching:
                self.route.append(tuple(self.targets))
            self.message = f"{LABELS[i]} {pulse - old:+g} us"

    def draw(self, screen):
        speed, step = SPEEDS[self.speed]
        lines = [
            "TWINSIGHT | MANUAL ARM CONTROL",
            "REAL  PCA9685 0x40 / 50 Hz   |   PULSE COMMISSIONING",
            f"{speed} ({step} us/update, max 10 Hz)   PWM: {len(self.active)}/6 active",
            "        JOINT             CH      REF       CMD       MIN       MAX   PWM",
        ]
        for i, joint in enumerate(self.joints.values()):
            low, high = self.limits[i]
            command = f"{self.targets[i]:.2f}" if i in self.active else "—"
            state = "?" if self.fault else "HOLD" if i in self.active else "OFF*" if self.board is None else "OFF"
            lines.append(f" {'>' if self.selected == i else ' '}      {LABELS[i]:15}  {i}  "
                         f"{joint.reference_pulse_us:8.2f}  {command:>8}  {low:8.2f}  {high:8.2f}   {state}")
        lines += [
            "A/D Base   W/S Shoulder   Q/E Elbow   R/F Pitch   Z/C Roll   T/G Gripper",
            "Tab Select   X Activate   1/2/3 Speed   Space Hold   Esc Exit/retain PWM",
            "P PARK   B Teach from PARK   Y Approve reverse   H Hold for return   ! Release",
            "I Ref   L Min   M Max   O Direction   J Angle   V Rates   N Window   K Flip   U Review/save",
            "Commands only. SSH repeats expire; use an accessible physical power cutoff.",
        ]
        if self.board is None and not self.fault:
            lines.append("*Prior PWM may persist. Activation pulse (selected): "
                         f"{self.start[self.selected]:.3f} us")
        elif self.saved:
            lines.append("Config staged. Esc publishes and retains PWM. ! releases with confirmation.")
        lines.append(f"I²C FAULT — outputs uncertain: {self.fault}" if self.fault else self.message)
        render(screen, lines)


def render(screen, lines, offset=0):
    height, width = screen.getmaxyx()
    screen.erase()
    for row, line in enumerate(lines[offset:offset + height - 1]):
        screen.addnstr(row, 0, line, width - 1)
    screen.refresh()


def prompt(screen, lines, *, entry=True):
    """Pause motion on entry and allow scrolling through a long review."""
    curses.flushinp()
    offset, value = 0, ""
    while True:
        hint = "↑/↓ scroll · Enter to submit · Esc exits"
        if not entry:
            hint = "↑/↓ scroll · Enter to close · Esc exits"
        height, width = screen.getmaxyx()
        page = max(1, height - 3)
        rows = []
        for line in lines:
            wrap = max(1, width - 1)
            rows.extend(line[i:i + wrap] for i in range(0, max(len(line), 1), wrap))
        offset = min(offset, max(0, len(rows) - page))
        render(screen, rows[offset:offset + page] + [hint, "> " + value if entry else ""])
        key = read_key(screen)
        if key == 27:
            raise SystemExit(0)
        if key in (10, 13, curses.KEY_ENTER):
            curses.flushinp()
            return value.strip()
        if key in (curses.KEY_DOWN, curses.KEY_NPAGE):
            offset += page if key == curses.KEY_NPAGE else 1
        elif key in (curses.KEY_UP, curses.KEY_PPAGE):
            offset = max(0, offset - (page if key == curses.KEY_PPAGE else 1))
        elif entry and key in (curses.KEY_BACKSPACE, 8, 127):
            value = value[:-1]
        elif entry and 32 <= key <= 126 and len(value) < 90:
            value += chr(key)


def require(screen, lines, token):
    if prompt(screen, [*lines, f"Type {token} to confirm. Enter alone cancels."]) != token:
        raise ValueError("Confirmation canceled")


def acknowledge(screen, lines):
    prompt(screen, lines, entry=False)


def read_key(screen):
    poll = select.poll()
    poll.register(sys.stdin, select.POLLHUP | select.POLLERR)
    if poll.poll(0):
        raise SystemExit(0)
    return screen.getch()


def interact(screen, session):
    curses.set_escdelay(30)
    screen.keypad(True)
    screen.timeout(25)
    deadline = time.monotonic()
    while True:
        session.draw(screen)
        key = read_key(screen)
        for _ in range(64):
            if key == -1:
                break
            if key == 27:
                return
            if not session.fault and 0 <= key < 128:
                try:
                    session.command(screen, chr(key).lower(), time.monotonic())
                except HardwareError as exc:
                    session.output_failed(exc)
                except (ValueError, OSError, ArithmeticError) as exc:
                    session.stop()
                    session.message = str(exc)
            screen.nodelay(True)
            try:
                key = read_key(screen)
            finally:
                screen.timeout(25)
        else:
            session.stop()
            curses.flushinp()
            session.message = "Input backlog discarded; holding targets"
        now = time.monotonic()
        if now >= deadline:
            if not session.fault:
                try:
                    session.tick(now)
                except HardwareError as exc:
                    session.output_failed(exc)
            deadline = time.monotonic() + UPDATE


def interrupted(_signal, _frame):
    raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config-dir", required=True, type=Path)
    options = parser.parse_args()
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise ValueError("An interactive terminal is required; use ssh -t and docker exec -it")
    from smbus2 import SMBus

    for event in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(event, interrupted)
    with BusOwnership(BUS) as ownership:
        check_controllers(ownership)
        if (options.config_dir / PENDING).exists():
            raise ValueError("A saved config is awaiting host publication. Run manual.sh.")
        session = Session(options.config_dir, ownership)
        with SMBus(BUS) as bus:
            bus.read_byte_data(ADDRESS, MODE1)
        try:
            curses.wrapper(interact, session)
        finally:
            if session.board is not None:
                session.board.close()
                if session.fault:
                    print(f"I²C fault: {session.fault}. Output state uncertain.", file=sys.stderr)
                elif session.active:
                    print("Last accepted PWM retained where hardware remains operational. Confirm mechanical support.")


if __name__ == "__main__":
    try:
        main()
    except (HardwareError, ValueError, OSError, ImportError, curses.error) as exc:
        sys.exit(f"Manual arm control: {exc}")
