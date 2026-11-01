"""Processes that belong to the HSMIBot simulation stack.

A match is either a sim-only command line (Gazebo world, sim launch, sim
motor nodes) or a shared ROS executable whose environment says
HSMIBOT_EXECUTION_MODE=simulation. A real Nav2 or FULL Gateway on this
machine does not carry that variable, so stop does not signal it.
"""

import os
import sys

DIRECT = (
    'hsmibot_gz_full.launch.py',
    'hsmibot_gz_nav2.launch.py',
    'hsmibot_gz.launch.py',
    'classroom.sdf',
    'sim_localization_confirm',
    'sim_tf_odom',
    'sim_motor_bridge',
    'sim_rrc',
)

NEEDS_SIM_ENV = (
    'robot_state_publisher',
    'component_container_isolated',
    'parameter_bridge',
    'robot_mqtt_gateway.full_runtime',
    'robot_mqtt_gateway.telemetry',
    'ign gazebo',
    'gz sim',
)

SIM_MODE = b'HSMIBOT_EXECUTION_MODE=simulation'


def is_sim_process(cmdline, environ):
    """Return True when this command belongs to the simulation stack."""
    if 'hsmibot-sim.sh' in cmdline or 'sim_processes.py' in cmdline:
        return False
    if any(token in cmdline for token in DIRECT):
        return True
    if 'ros_gz_sim' in cmdline and 'hsmibot' in cmdline:
        return True
    if SIM_MODE in environ and any(token in cmdline for token in NEEDS_SIM_ENV):
        return True
    return False


def _cmdline(pid):
    try:
        raw = open('/proc/%s/cmdline' % pid, 'rb').read()
    except OSError:
        return ''
    return raw.replace(b'\x00', b' ').decode('utf-8', 'replace').strip()


def _environ(pid):
    try:
        return open('/proc/%s/environ' % pid, 'rb').read()
    except OSError:
        return b''


def _ppid(pid):
    try:
        text = open('/proc/%s/status' % pid, encoding='utf-8', errors='replace').read()
    except OSError:
        return 0
    for line in text.splitlines():
        if line.startswith('PPid:'):
            return int(line.split()[1])
    return 0


def sim_processes(skip=()):
    """Return (pid, cmdline) for the sim stack, including their children."""
    skip = {int(pid) for pid in skip}
    found = {}
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        pid = int(name)
        if pid in skip:
            continue
        command = _cmdline(pid)
        if not command:
            continue
        if is_sim_process(command, _environ(pid)):
            found[pid] = command
    changed = True
    while changed:
        changed = False
        for name in os.listdir('/proc'):
            if not name.isdigit():
                continue
            pid = int(name)
            if pid in skip or pid in found:
                continue
            parent = _ppid(pid)
            if parent in found:
                command = _cmdline(pid)
                if command:
                    found[pid] = command
                    changed = True
    return sorted(found.items())


def main():
    skip = [os.getpid(), os.getppid()]
    for item in sim_processes(skip):
        print('%s\t%s' % item)


if __name__ == '__main__':
    try:
        main()
    except BrokenPipeError:
        sys.exit(0)
