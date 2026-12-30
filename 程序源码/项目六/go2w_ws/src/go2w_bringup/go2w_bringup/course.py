"""Read the measured course configuration used by the real launch."""

import argparse
import math
from pathlib import Path

import yaml


def validate_map(filename):
    path = Path(filename).expanduser().resolve(strict=True)
    with path.open(encoding='utf-8') as stream:
        metadata = yaml.safe_load(stream)
    if not isinstance(metadata, dict) or not metadata.get('image'):
        raise ValueError(f'{path}: missing image in the map YAML')
    image = (path.parent / metadata['image']).resolve(strict=True)
    if not image.is_file() or not image.stat().st_size:
        raise ValueError(f'{image}: map image is empty or invalid')
    return image


def load_course(filename):
    path = Path(filename).expanduser().resolve(strict=True)
    with path.open(encoding='utf-8') as stream:
        course = yaml.safe_load(stream)

    def number(section, key):
        raw = section[key]
        if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(raw):
            raise ValueError(f'{path}: {key} must be a finite number')
        return float(raw)

    arena = course['arena']
    bounds = tuple(number(arena, 'geofence_' + key) for key in ('x_min', 'x_max', 'y_min', 'y_max'))
    if bounds[0] >= bounds[1] or bounds[2] >= bounds[3]:
        raise ValueError(f'{path}: invalid geofence bounds')
    if any(number(arena, key) <= 0 for key in ('chassis_half_x', 'chassis_half_y')):
        raise ValueError(f'{path}: chassis half extents must be positive')

    for key, zone_name in [('P0_home', 'home_zone'), ('P1_shelf_a', 'pickup_zone_a'),
                           ('P2_shelf_b', 'dropoff_zone_b'), ('P3_return_home', 'home_zone')]:
        pose = course['waypoints'][key]
        x, y, _ = (number(pose, axis) for axis in ('x', 'y', 'yaw'))
        zone = course['zones'][zone_name]
        xmin, xmax, ymin, ymax = (number(zone, edge) for edge in ('x_min', 'x_max', 'y_min', 'y_max'))
        if not (xmin < xmax and ymin < ymax and xmin <= x <= xmax and ymin <= y <= ymax):
            raise ValueError(f'{path}: {key} is outside {zone_name}, or its bounds are invalid')
        if not (bounds[0] <= x <= bounds[1] and bounds[2] <= y <= bounds[3]):
            raise ValueError(f'{path}: {key} is outside the geofence')

    docking = course['docking']
    if any(number(docking, key) <= 0 for key in ('target_distance', 'dist_tol', 'angle_tol_deg')):
        raise ValueError(f'{path}: docking target and tolerances must be positive')
    if number(docking, 'wait_seconds') < 0 or number(course['mission'], 'max_duration_sec') <= 0:
        raise ValueError(f'{path}: invalid task duration')
    return course


def main():
    parser = argparse.ArgumentParser(description='Check the map and measured waypoints before launch')
    parser.add_argument('map_file')
    parser.add_argument('waypoints_file')
    args = parser.parse_args()
    try:
        image = validate_map(args.map_file)
        load_course(args.waypoints_file)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        parser.exit(1, f'{exc}\n')
    print(f'Map image: {image}')
    print(f'Waypoints: {Path(args.waypoints_file).resolve()}')


if __name__ == '__main__':
    main()
