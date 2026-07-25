#!/usr/bin/env python3
"""Safely save one Nav2 occupancy map after validating the destination."""

import argparse
from pathlib import Path
import re
import shutil
import subprocess
import sys

MIN_FREE_BYTES = 10 * 1024**3
VALID_NAME = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')


def parse_arguments():
    parser = argparse.ArgumentParser(
        description='Save a map once using nav2_map_server/map_saver_cli.'
    )
    parser.add_argument(
        'map_name',
        help='File stem (letters, digits, underscore, and hyphen; max 64 chars).',
    )
    parser.add_argument(
        '--output-dir',
        default='.',
        help='Existing writable output directory (default: current directory).',
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=30.0,
        help='Maximum seconds to wait for map_saver_cli (default: 30).',
    )
    parser.add_argument(
        '--map-topic', default='/map', help='OccupancyGrid topic (default: /map).'
    )
    return parser.parse_args()


def fail(message):
    print('safe_save_map: {}'.format(message), file=sys.stderr)
    return 1


def main():
    args = parse_arguments()
    if not VALID_NAME.fullmatch(args.map_name):
        return fail(
            'invalid map name; use 1-64 letters, digits, underscores, or hyphens, '
            'starting with a letter or digit'
        )
    if args.timeout <= 0:
        return fail('--timeout must be greater than zero')
    if not args.map_topic.startswith('/') or any(
        character.isspace() for character in args.map_topic
    ):
        return fail('--map-topic must be an absolute ROS topic without whitespace')

    output_dir = Path(args.output_dir).expanduser()
    if not output_dir.is_absolute():
        output_dir = Path.cwd() / output_dir
    try:
        output_dir = output_dir.resolve(strict=True)
    except (OSError, RuntimeError) as error:
        return fail('invalid output directory: {}'.format(error))
    if not output_dir.is_dir():
        return fail('output path is not a directory: {}'.format(output_dir))

    probe = output_dir / '.sentry_map_write_test'
    try:
        with probe.open('x', encoding='utf-8'):
            pass
        probe.unlink()
    except OSError as error:
        return fail('output directory is not writable: {}'.format(error))

    output_stem = output_dir / args.map_name
    expected = (output_stem.with_suffix('.yaml'), output_stem.with_suffix('.pgm'))
    if any(path.exists() for path in expected):
        return fail(
            'refusing to overwrite existing map file(s): {}'.format(
                ', '.join(str(path) for path in expected if path.exists())
                
            )
        )

    free_bytes = shutil.disk_usage(output_dir).free
    if free_bytes < MIN_FREE_BYTES:
        return fail(
            'at least 10 GiB free space is required; {:.2f} GiB available'.format(
                free_bytes / 1024**3
            )
        )

    command = [
        'ros2',
        'run',
        'nav2_map_server',
        'map_saver_cli',
        '-t',
        args.map_topic,
        '-f',
        str(output_stem),
        '--fmt',
        'pgm',
    ]
    try:
        result = subprocess.run(command, check=False, timeout=args.timeout)
    except FileNotFoundError:
        return fail("'ros2' executable was not found; source the ROS 2 environment")
    except subprocess.TimeoutExpired:
        for path in expected:
            try:
                path.unlink(missing_ok=True)
            except OSError:
                pass
        return fail('map_saver_cli timed out after {:.1f} seconds'.format(args.timeout))

    if result.returncode != 0:
        return fail('map_saver_cli exited with status {}'.format(result.returncode))

    missing_or_empty = [
        path for path in expected if not path.is_file() or path.stat().st_size == 0
    ]
    if missing_or_empty:
        return fail(
            'map saver returned success but did not create valid files: {}'.format(
                ', '.join(str(path) for path in missing_or_empty)
            )
        )

    print('Saved map: {}'.format(expected[0]))
    print('Map image: {}'.format(expected[1]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
