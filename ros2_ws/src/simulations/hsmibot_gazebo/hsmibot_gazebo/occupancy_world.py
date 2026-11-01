"""Build a Gazebo Fortress world from the official Nav2 occupancy map.

The PGM/YAML remain the Nav2 map. This world is a separate physical extrusion
of occupied cells in the same origin, resolution and frame (map at z=0).
"""

from __future__ import annotations

from pathlib import Path

OFFICIAL_YAML = 'map_classroom_3_20261023.yaml'
WALL_HEIGHT = 2.4
FLOOR_THICKNESS = 0.05


def parse_yaml(text: str) -> dict:
    values = {}
    for raw in text.splitlines():
        if ':' not in raw or raw.lstrip().startswith('#'):
            continue
        key, value = raw.split(':', 1)
        values[key.strip()] = value.strip()
    origin = values['origin'].strip('[]').split(',')
    return {
        'image': values['image'],
        'resolution': float(values['resolution']),
        'origin_x': float(origin[0]),
        'origin_y': float(origin[1]),
        'occupied_thresh': float(values.get('occupied_thresh', '0.65')),
    }


def parse_pgm(path: Path) -> tuple[int, int, bytes]:
    data = path.read_bytes()
    if not data.startswith(b'P5'):
        raise ValueError('official map must be a binary PGM')
    pos = 2
    if data[pos:pos + 1] == b'\n':
        pos += 1

    def line():
        nonlocal pos
        while data[pos:pos + 1] == b'#':
            pos = data.find(b'\n', pos) + 1
        end = data.find(b'\n', pos)
        value = data[pos:end]
        pos = end + 1
        return value

    width, height = (int(part) for part in line().split())
    maxval = int(line())
    if maxval != 255:
        raise ValueError('official map maxval must be 255')
    pixels = data[pos:pos + width * height]
    if len(pixels) != width * height:
        raise ValueError('truncated PGM')
    return width, height, pixels


def occupied_runs(width: int, height: int, pixels: bytes) -> list[tuple[int, int, int]]:
    """Row-major occupied runs as (row, col0, col1) using ROS occupied = dark."""
    runs = []
    for row in range(height):
        col = 0
        offset = row * width
        while col < width:
            if pixels[offset + col] != 0:
                col += 1
                continue
            start = col
            while col < width and pixels[offset + col] == 0:
                col += 1
            runs.append((row, start, col))
    return runs


def wall_pose(row: int, col0: int, col1: int, height: int, resolution: float,
              origin_x: float, origin_y: float) -> tuple[float, float, float, float]:
    size_x = (col1 - col0) * resolution
    size_y = resolution
    x = origin_x + (col0 + col1) * 0.5 * resolution
    y = origin_y + (height - 1 - row + 0.5) * resolution
    return x, y, size_x, size_y


def wall_models(runs, height, resolution, origin_x, origin_y) -> str:
    parts = []
    for index, (row, col0, col1) in enumerate(runs):
        x, y, size_x, size_y = wall_pose(row, col0, col1, height, resolution, origin_x, origin_y)
        parts.append(f'''    <model name="occ_wall_{index}">
      <static>true</static>
      <pose>{x:.5f} {y:.5f} {WALL_HEIGHT / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{size_x:.5f} {size_y:.5f} {WALL_HEIGHT:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{size_x:.5f} {size_y:.5f} {WALL_HEIGHT:.3f}</size></box></geometry>
          <material><ambient>0.35 0.35 0.38 1</ambient><diffuse>0.45 0.45 0.48 1</diffuse></material>
        </visual>
      </link>
    </model>''')
    return '\n'.join(parts)


def world_sdf(map_yaml: Path) -> str:
    spec = parse_yaml(map_yaml.read_text())
    width, height, pixels = parse_pgm(map_yaml.parent / spec['image'])
    runs = occupied_runs(width, height, pixels)
    size_x = width * spec['resolution']
    size_y = height * spec['resolution']
    cx = spec['origin_x'] + size_x / 2
    cy = spec['origin_y'] + size_y / 2
    floor_x = size_x + 1.0
    floor_y = size_y + 1.0
    walls = wall_models(runs, height, spec['resolution'], spec['origin_x'], spec['origin_y'])
    return f'''<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="hsmibot_classroom">
    <gravity>0 0 -9.8</gravity>
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="floor">
      <static>true</static>
      <pose>{cx:.5f} {cy:.5f} {-FLOOR_THICKNESS / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{floor_x:.3f} {floor_y:.3f} {FLOOR_THICKNESS:.3f}</size></box></geometry>
          <surface>
            <friction>
              <ode>
                <mu>0</mu>
                <mu2>0</mu2>
              </ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><box><size>{floor_x:.3f} {floor_y:.3f} {FLOOR_THICKNESS:.3f}</size></box></geometry>
          <material><ambient>0.75 0.75 0.72 1</ambient><diffuse>0.85 0.85 0.82 1</diffuse></material>
        </visual>
      </link>
    </model>
{walls}
  </world>
</sdf>
'''


def write_world(map_yaml: Path, destination: Path) -> Path:
    destination.write_text(world_sdf(map_yaml))
    return destination


def main() -> None:
    maps = Path(__file__).resolve().parents[3] / 'slam' / 'maps'
    destination = Path(__file__).resolve().parents[1] / 'worlds' / 'classroom.sdf'
    destination.parent.mkdir(parents=True, exist_ok=True)
    write_world(maps / OFFICIAL_YAML, destination)
    print(destination)


if __name__ == '__main__':
    main()
