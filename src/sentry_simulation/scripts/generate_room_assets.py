#!/usr/bin/env python3
"""Generate deterministic lightweight-sim, PGM, and Gazebo assets from one YAML."""

import argparse
import math
from pathlib import Path
import sys

import yaml

WORKSPACE = Path(__file__).resolve().parents[2]
DEFAULT_GEOMETRY = WORKSPACE / 'sentry_simulation' / 'config' / 'room_geometry.yaml'
PLANAR_PATH = WORKSPACE / 'sentry_simulation' / 'config' / 'sim_world.yaml'
MAP_PATH = WORKSPACE / 'sentry_navigation' / 'maps' / 'sim_room.pgm'
WORLD_PATH = WORKSPACE / 'sentry_gazebo' / 'worlds' / 'sentry_room.world'


def load_geometry(path):
    with path.open(encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    room = data['room']
    resolution = float(data['map']['resolution'])
    width_m = float(room['max_x']) - float(room['min_x'])
    height_m = float(room['max_y']) - float(room['min_y'])
    width = round(width_m / resolution)
    height = round(height_m / resolution)
    if width <= 0 or height <= 0:
        raise ValueError('room dimensions must be positive')
    if not math.isclose(width * resolution, width_m) or not math.isclose(
        height * resolution, height_m
    ):
        raise ValueError('room dimensions must be exact multiples of resolution')
    for obstacle in data['obstacles']:
        if not (
            room['min_x'] < obstacle['min_x'] < obstacle['max_x'] < room['max_x']
            and room['min_y'] < obstacle['min_y'] < obstacle['max_y'] < room['max_y']
        ):
            raise ValueError('obstacle outside room: {}'.format(obstacle['name']))
    return data, width, height


def generate_pgm(data, width, height):
    room = data['room']
    resolution = float(data['map']['resolution'])
    pixels = bytearray([255]) * (width * height)

    def occupy(min_x, min_y, max_x, max_y):
        col0 = max(0, math.floor((min_x - room['min_x']) / resolution))
        col1 = min(width, math.ceil((max_x - room['min_x']) / resolution))
        world_row0 = max(0, math.floor((min_y - room['min_y']) / resolution))
        world_row1 = min(height, math.ceil((max_y - room['min_y']) / resolution))
        for world_row in range(world_row0, world_row1):
            image_row = height - 1 - world_row
            start = image_row * width + col0
            pixels[start:start + (col1 - col0)] = b'\x00' * (col1 - col0)

    thickness = float(room['wall_thickness'])
    occupy(room['min_x'], room['min_y'], room['max_x'], room['min_y'] + thickness)
    occupy(room['min_x'], room['max_y'] - thickness, room['max_x'], room['max_y'])
    occupy(room['min_x'], room['min_y'], room['min_x'] + thickness, room['max_y'])
    occupy(room['max_x'] - thickness, room['min_y'], room['max_x'], room['max_y'])
    for obstacle in data['obstacles']:
        occupy(
            obstacle['min_x'], obstacle['min_y'],
            obstacle['max_x'], obstacle['max_y'],
        )
    header = 'P5\n# generated from room_geometry.yaml\n{} {}\n255\n'.format(
        width, height
    ).encode('ascii')
    return header + bytes(pixels)


def box_model(name, min_x, min_y, max_x, max_y, height, color):
    width = max_x - min_x
    depth = max_y - min_y
    x = (min_x + max_x) / 2.0
    y = (min_y + max_y) / 2.0
    rgb = ' '.join(str(value) for value in color)
    return f'''    <model name="{name}">
      <static>true</static><pose>{x} {y} {height / 2.0} 0 0 0</pose>
      <link name="body">
        <collision name="collision"><geometry><box><size>{width} {depth} {height}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{width} {depth} {height}</size></box></geometry><material><ambient>{rgb} 1</ambient></material></visual>
      </link>
    </model>'''


def generate_world(data):
    room = data['room']
    thickness = room['wall_thickness']
    height = room['wall_height']
    models = [
        box_model('wall_south', room['min_x'], room['min_y'], room['max_x'], room['min_y'] + thickness, height, [0.75] * 3),
        box_model('wall_north', room['min_x'], room['max_y'] - thickness, room['max_x'], room['max_y'], height, [0.75] * 3),
        box_model('wall_west', room['min_x'], room['min_y'], room['min_x'] + thickness, room['max_y'], height, [0.75] * 3),
        box_model('wall_east', room['max_x'] - thickness, room['min_y'], room['max_x'], room['max_y'], height, [0.75] * 3),
    ]
    for obstacle in data['obstacles']:
        models.append(box_model(
            obstacle['name'], obstacle['min_x'], obstacle['min_y'],
            obstacle['max_x'], obstacle['max_y'], height, obstacle['color'],
        ))
    return '''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="sentry_room">
    <physics name="bounded_ode" type="ode"><max_step_size>0.002</max_step_size><real_time_update_rate>500</real_time_update_rate><real_time_factor>1.0</real_time_factor></physics>
    <scene><ambient>0.45 0.45 0.45 1</ambient><background>0.75 0.80 0.85 1</background></scene>
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.65 0.65 0.65 1</ambient></material>
        </visual>
      </link>
    </model>
{}
    <gui fullscreen="0"><camera name="overview"><pose>7 -9 10 0 0.65 2.25</pose><view_controller>orbit</view_controller></camera></gui>
  </world>
</sdf>
'''.format('\n'.join(models)).encode('utf-8')


def generate_planar(data):
    room = data['room']
    flat = []
    for obstacle in data['obstacles']:
        flat.extend([
            obstacle['min_x'], obstacle['min_y'],
            obstacle['max_x'], obstacle['max_y'],
        ])
    indented = ', '.join(str(value) for value in flat)
    text = f'''planar_sim_node:
  ros__parameters:
    update_rate_hz: 20.0
    lidar_rate_hz: 4.0
    max_linear_speed: 0.35
    max_angular_speed: 0.8
    max_linear_acceleration: 2.0
    max_angular_acceleration: 4.0
    command_timeout_sec: 0.5
    robot_radius: 0.42
    initial_x: 0.0
    initial_y: 0.0
    initial_yaw: 0.0
    room_min_x: {room['min_x']}
    room_min_y: {room['min_y']}
    room_max_x: {room['max_x']}
    room_max_y: {room['max_y']}
    obstacles: [{indented}]
    lidar_horizontal_ray_count: 240
    lidar_vertical_ray_count: 12
    lidar_min_elevation: -0.261799388
    lidar_max_elevation: 0.261799388
    lidar_height: 0.826
    lidar_min_range: 0.20
    lidar_max_range: 12.0
    room_wall_thickness: {room['wall_thickness']}
    room_wall_height: {room['wall_height']}
    obstacle_height: {room['wall_height']}
    max_runtime_sec: 1200.0
'''
    return text.encode('utf-8')


def write_or_check(path, content, check):
    if check:
        if not path.is_file() or path.read_bytes() != content:
            print('out of date: {}'.format(path), file=sys.stderr)
            return False
        return True
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(content)
    print('generated {}'.format(path))
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--geometry', type=Path, default=DEFAULT_GEOMETRY)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    data, width, height = load_geometry(args.geometry)
    results = [
        write_or_check(MAP_PATH, generate_pgm(data, width, height), args.check),
        write_or_check(WORLD_PATH, generate_world(data), args.check),
        write_or_check(PLANAR_PATH, generate_planar(data), args.check),
    ]
    return 0 if all(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
