#!/usr/bin/env python3
"""Static check of real-time hot paths (rule 10).

Code between `// RT_HOT_BEGIN` and `// RT_HOT_END` (T1 and T2 loops) must not allocate, lock,
do I/O, format strings, throw or call ROS. Unbalanced markers are an error.
"""
import argparse
import pathlib
import re
import sys

BANNED = [
    (r'\bnew\b', 'heap allocation (new)'),
    (r'\b(malloc|calloc|realloc|free)\s*\(', 'heap allocation (malloc family)'),
    (r'\bmake_(shared|unique)\b|\bshared_ptr\b', 'smart pointer allocation or handoff'),
    (r'\b(push_back|emplace_back|resize|reserve|insert)\s*\(', 'container growth'),
    (r'\bstd::(string|ostringstream|stringstream)\b|\bto_string\s*\(', 'string formatting'),
    (r'\b(mutex|lock_guard|unique_lock|scoped_lock|condition_variable|shared_mutex)\b',
     'blocking synchronisation'),
    (r'\bstd::(cout|cerr)\b|\b(printf|fprintf|puts|fopen|fwrite|fflush|fsync)\s*\(',
     'console or disk I/O'),
    (r'\bthrow\b|\btry\b', 'exception'),
    (r'\brclcpp::|->publish\s*\(|\.publish\s*\(', 'ROS API call'),
]
PATTERNS = [(re.compile(p), why) for p, why in BANNED]
SOURCES = ('.hpp', '.h', '.cpp', '.cc')


def strip_comment(line: str) -> str:
    return line.split('//', 1)[0]


def check_file(path: pathlib.Path, rel: pathlib.Path):
    inside = False
    for lineno, line in enumerate(path.read_text(errors='replace').splitlines(), 1):
        if 'RT_HOT_BEGIN' in line:
            if inside:
                yield f'{rel}:{lineno}: nested RT_HOT_BEGIN'
            inside = True
            continue
        if 'RT_HOT_END' in line:
            if not inside:
                yield f'{rel}:{lineno}: RT_HOT_END without RT_HOT_BEGIN'
            inside = False
            continue
        if inside:
            code = strip_comment(line)
            for pattern, why in PATTERNS:
                if pattern.search(code):
                    yield f'{rel}:{lineno}: {why} in hot path: {code.strip()}'
    if inside:
        yield f'{rel}: RT_HOT_BEGIN not closed'


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default='.', type=pathlib.Path)
    root = parser.parse_args().root
    found = []
    for package in ('odom_core', 'livox_driver', 'odom_ros'):
        for path in sorted((root / package).rglob('*')):
            if path.suffix in SOURCES and path.is_file():
                found.extend(check_file(path, path.relative_to(root)))
    for item in found:
        print(f'::error::{item}')
    print(f'check_rt_hotloop: {len(found)} violation(s)')
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
