"""Wheel mapping shared with the real MecanumChassis (motor1..4).

X configuration, 80 mm wheels. Left motors are sign-flipped because the
physical joints rotate about +Y and the left side is mirrored.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# Joint order matches MotorsState id 1..4 in mecanum.py comments.
JOINTS = (
    'wheel_lf_Joint',
    'wheel_lb_Joint',
    'wheel_rf_Joint',
    'wheel_rb_Joint',
)

# Roller free-slip direction in each wheel link (x forward, z up before spin).
# LF/RB = "\\", RF/LB = "/". This is the MentorPi X layout.
ROLLER_FDIR1 = {
    'wheel_lf_Joint': (0.70710678, 0.0, 0.70710678),
    'wheel_lb_Joint': (0.70710678, 0.0, -0.70710678),
    'wheel_rf_Joint': (0.70710678, 0.0, -0.70710678),
    'wheel_rb_Joint': (0.70710678, 0.0, 0.70710678),
}


@dataclass(frozen=True)
class ChassisGeometry:
    wheelbase: float = 0.1368
    track_width: float = 0.1410
    wheel_diameter: float = 0.080

    @property
    def wheel_radius(self) -> float:
        return self.wheel_diameter / 2.0


def motor_linear_speeds(linear_x: float, linear_y: float, angular_z: float,
                        geometry: ChassisGeometry | None = None) -> tuple[float, float, float, float]:
    """Identical to controller.mecanum.MecanumChassis.set_velocity before RPS conversion."""
    geometry = geometry or ChassisGeometry()
    radius = (geometry.wheelbase + geometry.track_width) / 2
    motor1 = linear_x - linear_y - angular_z * radius
    motor2 = linear_x + linear_y - angular_z * radius
    motor3 = linear_x + linear_y + angular_z * radius
    motor4 = linear_x - linear_y + angular_z * radius
    return motor1, motor2, motor3, motor4


def joint_velocities_rps(linear_x: float, linear_y: float, angular_z: float,
                         geometry: ChassisGeometry | None = None) -> dict[str, float]:
    geometry = geometry or ChassisGeometry()
    scale = 1.0 / (math.pi * geometry.wheel_diameter)
    motor1, motor2, motor3, motor4 = motor_linear_speeds(linear_x, linear_y, angular_z, geometry)
    # Left wheels are inverted in the real chassis conversion.
    return {
        JOINTS[0]: -motor1 * scale,
        JOINTS[1]: -motor2 * scale,
        JOINTS[2]: motor3 * scale,
        JOINTS[3]: motor4 * scale,
    }


def joint_velocities_rad_s(linear_x: float, linear_y: float, angular_z: float,
                           geometry: ChassisGeometry | None = None) -> dict[str, float]:
    return {name: rps * 2.0 * math.pi for name, rps in
            joint_velocities_rps(linear_x, linear_y, angular_z, geometry).items()}
