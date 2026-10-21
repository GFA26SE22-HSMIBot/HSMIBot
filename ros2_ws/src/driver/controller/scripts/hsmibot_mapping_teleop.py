#!/usr/bin/env python3
"""Isolated HSMIBot mapping teleop; no RRC node, servo writes or odom topics.

Explicit maintenance-only bypass of BE for creating the map. DO NOT use for demos.
Software deadman cannot stop motors after SIGKILL, kernel or Pi failure.
A tested, accessible main POWER cutoff is mandatory before --live.
"""

import argparse
import fcntl
import os
from pathlib import Path
import select
import signal
import stat
import subprocess
import sys
import termios
import time
import tty

# The standalone script is inside controller/scripts; source package alongside it.
SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent))
from controller.mapping_guard import PulseGuard, ZERO, validated_wheel_commands

DEVICE = '/dev/ttyACM0'
LOCK_PATH = '/tmp/hsmibot-manual-mapping-motor.lock'
STOP_MOTORS = [[1, 0.0], [2, 0.0], [3, 0.0], [4, 0.0]]


def verify_device():
    p = Path(DEVICE)
    if not p.exists() or not stat.S_ISCHR(p.stat().st_mode):
        raise RuntimeError(f'RRC device not available: {DEVICE}')
    tty_info = Path('/sys/class/tty/ttyACM0/device').resolve()
    usb_id = None
    for parent in (tty_info, *tty_info.parents):
        vendor, model = parent / 'idVendor', parent / 'idProduct'
        if vendor.exists() and model.exists():
            usb_id = (vendor.read_text().strip().lower(), model.read_text().strip().lower())
            break
    if usb_id != ('1a86', '55d4'):
        raise RuntimeError(f'Unverified RRC USB identity: {usb_id!r}')


def verify_no_legacy_motor_process():
    # Reject known competing motor/teleop sources in the same ROS container.
    listing = subprocess.check_output(['ps', '-eo', 'pid=,args='], text=True)
    patterns = ('ros_robot_controller_node', '/lib/ros_robot_controller/ros_robot_controller',
                '/lib/controller/odom_publisher', 'odom_publisher_node.py',
                'teleop_key_control.py', '/lib/peripherals/teleop_key_control',
                'joystick_control.py', '/lib/peripherals/joystick_control')
    for line in listing.splitlines():
        words = line.strip().split(maxsplit=1)
        if len(words) == 2 and int(words[0]) != os.getpid() and any(p in words[1] for p in patterns):
            raise RuntimeError('Competing motor controller/teleop exists: ' + words[1][:180])


def safe_stop(board):
    for _ in range(3):
        try:
            board.set_motor_speed(STOP_MOTORS)
        except Exception:
            pass
        time.sleep(0.035)


def run_live():
    if not sys.stdin.isatty():
        raise RuntimeError('Interactive TTY required')
    if os.environ.get('ROS_DOMAIN_ID') != '78':
        raise RuntimeError('Set ROS_DOMAIN_ID=78 for mapping session')
    verify_device()
    verify_no_legacy_motor_process()
    with open(LOCK_PATH, 'a+') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('A manual mapping teleop process already owns the motor lock')

        # Imports are intentionally after guards. The Board SDK constructor opens serial,
        # but unlike RosRobotController it does not load servo offsets.
        from controller.mecanum import MecanumChassis
        from ros_robot_controller.ros_robot_controller_sdk import Board

        drive = MecanumChassis(wheelbase=0.1368, track_width=0.1446, wheel_diameter=0.080)
        board = None
        old_term = termios.tcgetattr(sys.stdin.fileno())
        guard = PulseGuard()
        last_sent = None
        stop_requested = False

        def signal_stop(signum, frame):
            nonlocal stop_requested
            stop_requested = True

        handlers = {}
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.getsignal(sig)
            signal.signal(sig, signal_stop)
        try:
            board = Board(device=DEVICE, timeout=0.3)
            board.port.write_timeout = 0.3
            safe_stop(board)
            print('MANUAL_MAPPING_ARMED: W/S forward/back, Q/E strafe, A/D rotate, SPACE stop, X quit')
            print('SLOW PULSES ONLY; if movement persists, CUT MAIN POWER IMMEDIATELY')
            tty.setcbreak(sys.stdin.fileno())
            while not stop_requested:
                ready, _, _ = select.select([sys.stdin], [], [], 0.04)
                now = time.monotonic()
                if ready:
                    key = sys.stdin.read(1)
                    if key in ('x', 'X', '\x03', '\x1b'):
                        break
                    desired = guard.key(key, now)
                else:
                    desired = guard.current(now)

                # Re-emit STOP periodically even if no new input; never hold old motion.
                if desired == ZERO:
                    if last_sent != ZERO or now % 0.3 < 0.05:
                        board.set_motor_speed(STOP_MOTORS)
                        last_sent = ZERO
                    continue

                commands = validated_wheel_commands(drive.set_velocity(*desired))
                board.set_motor_speed(commands)
                last_sent = desired
        finally:
            if board is not None:
                safe_stop(board)
                try:
                    board.port.close()
                except Exception:
                    pass
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
            for sig, handler in handlers.items():
                signal.signal(sig, handler)
            print('\nMANUAL_MAPPING_STOP_REQUESTED; verify wheels fully stopped')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true', help='no ROS or hardware')
    parser.add_argument('--live', action='store_true', help='requires explicit hardware approval')
    parser.add_argument('--main-power-cutoff-confirmed', action='store_true')
    opts = parser.parse_args()
    if opts.self_test and not opts.live:
        g = PulseGuard()
        assert g.key('w', 10.0) != ZERO
        assert g.current(10.19) == ZERO
        assert g.key(' ', 11.0) == ZERO
        print('MANUAL_MAPPING_OFFLINE_SELF_TEST=PASS; NO_HARDWARE_TOUCHED')
        return
    if not opts.live or not opts.main_power_cutoff_confirmed:
        parser.error('Refused: --live and verified main-power-cutoff opt-in both required')
    run_live()


if __name__ == '__main__':
    main()
