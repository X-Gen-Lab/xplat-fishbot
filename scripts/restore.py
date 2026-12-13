"""Fetch pinned checkouts into a re-usable cache or stage from that cache offline."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import re
import subprocess

BASE = Path(__file__).resolve().parents[1]
LOCK = json.loads((BASE / 'dependencies/repos.lock.json').read_text())


def run(*cmd, **kw):
    subprocess.run(cmd, check=True, **kw)


def fetch(key):
    url, rev = LOCK[key]
    folder = args.cache / ('component' if key == '.' else key)
    if not folder.exists():
        if not args.fetch:
            raise ValueError(f'missing offline cache {folder}')
        folder.mkdir(parents=True)
        run('git', 'init', '-q', folder)
    if args.fetch and subprocess.call(['git', '-C', folder, 'cat-file', '-e', rev],
                                      stderr=subprocess.DEVNULL):
        run('git', '-C', folder, 'fetch', '--depth=1', url, rev)
    run('git', '-C', folder, 'cat-file', '-e', rev + '^{commit}')
    if args.stage:
        dest = (args.stage / 'components/mdns' if args.mdns else
                args.stage / 'components/micro_ros_espidf_component' / key)
        dest.mkdir(parents=True, exist_ok=True)
        with subprocess.Popen(['git', '-C', folder, 'archive',
                               rev + ':components/mdns' if args.mdns else rev], stdout=subprocess.PIPE) as tar:
            run('tar', '-xf', '-', '-C', dest, stdin=tar.stdout)
            if tar.wait():
                raise RuntimeError('git archive failed ' + key)
    print('verified', key, rev, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('cache', type=Path)
    parser.add_argument('--fetch', action='store_true')
    parser.add_argument('--stage', type=Path)
    parser.add_argument('--mdns', action='store_true', help='only the pinned Wi-Fi discovery source')
    args = parser.parse_args()
    if args.mdns:
        LOCK = json.loads((BASE / 'dependencies/mdns.lock.json').read_text())
        url, revision = LOCK['mdns']
        if (set(LOCK) != {'mdns'} or url != 'https://github.com/espressif/esp-protocols'
                or not re.fullmatch(r'[a-f0-9]{40}', revision)):
            raise ValueError('bad mDNS lock')
        if args.stage and (args.stage / 'components/mdns').exists():
            raise ValueError('use a new build directory for mDNS')
        fetch('mdns')
        if args.stage:
            from mobile_assets import mdns_tree
            tag = mdns_tree(args.stage / 'components/mdns')
            (args.stage / 'mdns.sha256').write_text(tag + '\n', encoding='ascii')
        raise SystemExit(0)
    if args.stage:
        component = args.stage / 'components/micro_ros_espidf_component'
        if component.exists():
            raise ValueError('use a new build directory to avoid stale interfaces')
    for key, (url, revision) in LOCK.items():
        if ((key != "." and not re.fullmatch(r"micro_ros_(dev|src)/src/[\w.-]+", key))
                or key.endswith(("/.", "/..")) or not url.startswith("https://")
                or not re.fullmatch(r"[a-f0-9]{40}", revision)):
            raise ValueError(f"bad locked source {key}")
    fetch('.')
    with ThreadPoolExecutor(5) as pool:
        list(pool.map(fetch, sorted(set(LOCK) - {'.'})))
    if args.stage:
        src = component / 'micro_ros_src/src'
        for path in ('rosidl/rosidl_typesupport_introspection_cpp', 'rcl_logging/rcl_logging_log4cxx',
                     'rcl_logging/rcl_logging_spdlog', 'rclc/rclc_examples', 'rcl/rcl_yaml_param_parser'):
            if (src / path).is_dir():
                (src / path / 'COLCON_IGNORE').touch()
        shutil.copytree(args.stage / 'extra_ros_packages', src / 'extra_packages')
