"""ROS-free, monotonic motor gate. Output is injected for offline verification."""

import math
import time


# Same angular ceiling the Gateway admits for Teleop (full_protocol.TELEOP_MAX_ANGULAR_SPEED).
MAX_ANGULAR_SPEED = 0.8
# Execution token prefix of a Teleop press (full_ros.FullRos._renew_teleop).
TELEOP_PREFIX = 'teleop:'


class NavigationGate:
    LEASE_SECONDS = 0.3
    COMMAND_SECONDS = 0.25

    def __init__(self, send, clock=time.monotonic, max_linear_speed=0.2, on_fault=None):
        if (type(max_linear_speed) not in (int, float) or not math.isfinite(max_linear_speed) or
                not 0.05 <= max_linear_speed <= 0.5):
            raise ValueError('max_linear_speed must be finite and in [0.05, 0.5]')
        self.send, self.clock = send, clock
        self.max_linear_speed = float(max_linear_speed)
        self.execution = None
        self.sequence = -1
        self.deadline = self.last_command = 0.0
        self.retired = set()
        self.faulted = False
        self.fault_reason = None
        self.on_fault = on_fault or (lambda _reason: None)
        self.send(0.0, 0.0, 0.0)

    def _latch_fault(self, reason):
        if self.faulted:
            return
        self.faulted = True
        self.fault_reason = reason or 'UNSPECIFIED_FAULT'
        try:
            self.on_fault(self.fault_reason)
        except Exception:
            # Diagnostics must never prevent the zero command below.
            pass

    def clear_fault(self):
        """Re-open admission once idle. Callers must have verified sensor readiness separately."""
        if self.execution is not None:
            return False
        self.faulted = False
        self.fault_reason = None
        return True

    def disarm(self, fault=False, reason=None, send=True):
        if self.execution is not None:
            self.retired.add(self.execution)
        self.execution = None
        if fault:
            self._latch_fault(reason)
        elif len(self.retired) >= 10000:
            self._latch_fault('RETIRED_EXECUTION_LIMIT')
        if send:
            self.send(0.0, 0.0, 0.0)

    def lease(self, value):
        now = self.clock()
        if value == {}:
            self.disarm()
            return
        if (not isinstance(value, dict) or set(value) != {'execution', 'sequence', 'deadline'} or
                not isinstance(value['execution'], str) or not 1 <= len(value['execution']) <= 160 or
                type(value['sequence']) is not int or value['sequence'] < 0 or
                type(value['deadline']) not in (int, float) or
                not now < value['deadline'] <= now + self.LEASE_SECONDS):
            self.disarm(fault=self.execution is not None, reason='INVALID_LEASE')
            return
        # Check expiry BEFORE accepting renewal; delayed traffic cannot rearm.
        if self.execution is not None and now >= self.deadline:
            self.disarm(fault=True, reason='LEASE_TIMEOUT')
        elif self.execution is not None and now - self.last_command >= self.COMMAND_SECONDS:
            self._command_timeout()
        token = value['execution']
        if self.faulted or token in self.retired:
            self.disarm()
            return
        if (self.execution is not None and token != self.execution and
                token.startswith(TELEOP_PREFIX) and self.execution.startswith(TELEOP_PREFIX)):
            # The Gateway only opens a new Teleop epoch after releasing the previous one ('{}'), but a
            # STOP and the next press can reach it back to back and that release can be overtaken.
            self.disarm()
        if self.execution is None:
            self.execution = token
            self.sequence = -1
            self.last_command = now
        if token != self.execution or value['sequence'] <= self.sequence:
            reason = 'LEASE_OWNERSHIP_MISMATCH' if token != self.execution else 'LEASE_SEQUENCE_REPLAY'
            self.disarm(fault=True, reason=reason)
            return
        self.sequence, self.deadline = value['sequence'], value['deadline']

    def velocity(self, x, y, z, unused=(0.0, 0.0, 0.0)):
        if not self.tick():
            return
        values = (x, y, z, *unused)
        if (any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or
                any(v != 0 for v in unused)):
            self.disarm(fault=True, reason='INVALID_VELOCITY_COMMAND')
            return
        speed = math.hypot(x, y)
        if speed > self.max_linear_speed:
            x, y = self.max_linear_speed * (x / speed), self.max_linear_speed * (y / speed)
        z = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, z))
        self.last_command = self.clock()
        self.send(float(x), float(y), float(z))

    def tick(self):
        now = self.clock()
        if self.execution is None:
            self.send(0.0, 0.0, 0.0)
            return False
        if now >= self.deadline:
            self.disarm(fault=True, reason='LEASE_TIMEOUT')
            return False
        if now - self.last_command >= self.COMMAND_SECONDS:
            self._command_timeout()
            return False
        return True

    def _command_timeout(self):
        # Humble's Collision Monitor publishes one zero and then nothing while its stop zone is occupied,
        # so a Teleop press that drives into it times out here.
        self.not_ready('COMMAND_TIMEOUT')

    def not_ready(self, reason):
        """A failed readiness check or command timeout: zero and retire the execution.

        Mission leases still stop immediately. Transient LiDAR/TF freshness blips
        (SCAN_*/ODOM_TF_*) do not permanent-latch: under Nav2 load a single late
        stamp used to FAULT the bridge until relaunch, which FE/BE look like the
        robot went offline and blocked every later Mission. Hard faults (lease /
        ownership / invalid command) still latch. Teleop never latches.
        """
        teleop = self.execution is not None and self.execution.startswith(TELEOP_PREFIX)
        transient = isinstance(reason, str) and reason.startswith(('SCAN_', 'ODOM_TF_'))
        latch = self.execution is not None and not teleop and not transient
        self.disarm(fault=latch, reason=reason)
