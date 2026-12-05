#!/usr/bin/env python3
"""Block forbidden includes between packages (AGENTS.md repository map, rule 10).

odom_core: no ROS, no px4_msgs, no other package of this repo.
livox_driver: never includes odom_* headers.
Exit 1 and list every violation.
"""
import argparse
import pathlib
import re
import sys

INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]')
SOURCES = ('.hpp', '.h', '.cpp', '.cc')
RULES = {
    'odom_core': re.compile(
        r'^(rclcpp|rcl|rmw|ros|std_msgs|sensor_msgs|geometry_msgs|builtin_interfaces|'
        r'px4_msgs|px4_ros2|livox_driver|odom_ros|odom_tools|odom_sim)[/_]'),
    'livox_driver': re.compile(r'^odom_(core|ros|tools|sim)/'),
}


def violations(root: pathlib.Path):
    for package, forbidden in RULES.items():
        for path in sorted((root / package).rglob('*')):
            if path.suffix not in SOURCES or not path.is_file():
                continue
            for lineno, line in enumerate(path.read_text(errors='replace').splitlines(), 1):
                match = INCLUDE.match(line)
                if match and forbidden.match(match.group(1)):
                    rel = path.relative_to(root)
                    yield f'{rel}:{lineno}: {package} must not include <{match.group(1)}>'


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default='.', type=pathlib.Path)
    found = list(violations(parser.parse_args().root))
    for item in found:
        print(f'::error::{item}')
    print(f'check_boundaries: {len(found)} violation(s)')
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
