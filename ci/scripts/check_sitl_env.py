#!/usr/bin/env python3
"""Stop before a SITL build on a machine that does not match the project platform (AGENTS.md)."""
import re
import subprocess
import sys
from pathlib import Path

UBUNTU = '24.04'
ROS_DISTRO = 'jazzy'
GZ_SIM_MAJOR = '8'  # Gazebo Harmonic, the release paired with ROS 2 Jazzy


def problems(os_release: str, ros_setup_exists: bool, gz_versions: str) -> list[str]:
    found = []
    version = re.search(r'^VERSION_ID="?([^"\n]*)', os_release, re.MULTILINE)
    ubuntu = re.search(r'^ID=ubuntu$', os_release, re.MULTILINE)
    if not ubuntu or not version or version.group(1) != UBUNTU:
        found.append(f'need Ubuntu {UBUNTU}')
    if not ros_setup_exists:
        found.append(f'need ROS 2 {ROS_DISTRO} (/opt/ros/{ROS_DISTRO}/setup.bash)')
    if GZ_SIM_MAJOR not in [line.split('.')[0] for line in gz_versions.split()]:
        found.append(f'need gz-sim {GZ_SIM_MAJOR} (Gazebo Harmonic), found: {gz_versions.strip() or "none"}')
    return found


def main() -> int:
    try:
        gz = subprocess.run(['gz', 'sim', '--versions'], capture_output=True, text=True, timeout=30).stdout
    except (OSError, subprocess.TimeoutExpired):
        gz = ''
    found = problems(Path('/etc/os-release').read_text(), Path(f'/opt/ros/{ROS_DISTRO}/setup.bash').is_file(), gz)
    for line in found:
        print(f'check_sitl_env: {line}', file=sys.stderr)
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
