#!/usr/bin/env python3
"""Host-side, one-shot Docker restart requested by the Unity Editor Play button.

The result is written atomically so it survives Unity domain reloads. Never runs
inside the simulation container and never resets the Unity project or git state.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time


def find_docker():
    found = shutil.which('docker')
    if found:
        return found
    for candidate in ('/usr/local/bin/docker', '/opt/homebrew/bin/docker',
                      '/Applications/Docker.app/Contents/Resources/bin/docker'):
        if Path(candidate).is_file():
            return candidate
    raise FileNotFoundError('Docker CLI not found. Start Docker Desktop and try Play again.')


def restart_stack(repo, runner=subprocess.run):
    repo = Path(repo).resolve()
    compose = repo / 'compose.yaml'
    if not compose.is_file():
        raise FileNotFoundError(f'compose.yaml not found in {repo}')
    # Restart the existing service: preserve its image, ports and environment.
    # No shell, container removal, rebuild or repository mutation is involved.
    result = runner([find_docker(), 'compose', '-f', str(compose), 'restart',
                     '--timeout', '5', 'sim'], cwd=str(repo), capture_output=True,
                    text=True, timeout=60)
    if result.returncode:
        raise RuntimeError((result.stderr or result.stdout or 'Docker restart failed').strip()[-2000:])


def write_result(path, result):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix=path.name+'.', suffix='.tmp', delete=False) as file:
            temporary = Path(file.name)
            json.dump(result, file, ensure_ascii=False, indent=2)
            file.write('\n')
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def run_request(repo, result_path, request_id, restart=restart_stack):
    started = time.monotonic()
    result = {'requestId': request_id, 'success': False, 'error': ''}
    try:
        restart(repo)
        result['success'] = True
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        result['error'] = str(error)
    result['durationSeconds'] = round(time.monotonic()-started, 3)
    write_result(result_path, result)
    return 0 if result['success'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, required=True)
    parser.add_argument('--result', type=Path, required=True)
    parser.add_argument('--request-id', required=True)
    args = parser.parse_args()
    return run_request(args.repo, args.result, args.request_id)


if __name__ == '__main__':
    raise SystemExit(main())
