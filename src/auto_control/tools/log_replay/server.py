#!/usr/bin/env python3
"""주행 녹화 재계획 비교 (지금 auto_control 코드). Usage: python3 server.py --logs <녹화 폴더들> [--port 8766] [--open]

replay_planner.cpp를 이 저장소의 auto_control 소스로 빌드한다. 소스가 바뀌면 다음 재계산 때 다시 빌드하므로
도구가 차량 코드와 어긋나지 않는다. 프레임마다 base(지금 차량)와 c(방향 기준: ③ 피하는 쪽 콘에 붙고 안쪽 콘은 넓게) 경로를 함께 돌려 보여 준다.
"""

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import threading
from urllib.parse import parse_qs, urlparse
import webbrowser

TOOL = Path(__file__).resolve().parent
PKG = TOOL.parents[1]                     # src/auto_control
CORE = [
    'src/drive/core/boundary_return.cpp', 'src/drive/core/avoidance_planner.cpp', 'src/drive/core/frenet_planner.cpp',
    'src/drive/core/path_utils.cpp', 'src/drive/core/cone_memory.cpp', 'src/drive/core/types.cpp',
    'src/drive/core/params.cpp', 'src/drive/core/settings.cpp', 'src/drive/copied/control_core.cpp',
]
KEY_CHARS = set('abcdefghijklmnopqrstuvwxyz0123456789_.')


def opencv_flags():
    try:
        out = subprocess.run(['pkg-config', '--cflags', 'opencv4'], capture_output=True, text=True, check=True).stdout
        if out.strip():
            return shlex.split(out)
    except (OSError, subprocess.CalledProcessError):
        pass
    flags = []
    for d in ('/opt/homebrew/include', '/opt/homebrew/include/opencv4', '/usr/local/include/opencv4', '/usr/include/opencv4'):
        if Path(d).is_dir():
            flags.append('-I' + d)
    return flags


def source_stamp():
    files = [PKG / f for f in CORE] + [TOOL / 'replay_planner.cpp']
    files += sorted((PKG / 'include').rglob('*.hpp'))
    return max(f.stat().st_mtime for f in files if f.exists())


class Planner:
    def __init__(self, directory):
        self.exe = Path(directory) / 'replay_planner'
        self.stamp = None
        self.lock = threading.Lock()

    def ensure(self):
        with self.lock:
            stamp = source_stamp()
            if self.stamp == stamp and self.exe.exists():
                return False
            compiler = shlex.split(os.environ.get('CXX', 'c++'))
            cmd = [*compiler, '-std=c++17', '-O2', '-w', '-I', str(PKG / 'include'), '-I', str(PKG / 'third_party'),
                   '-I', str(PKG.parent / 'bev_handoff/include'), *opencv_flags(),
                   str(TOOL / 'replay_planner.cpp'), *(str(PKG / f) for f in CORE), '-o', str(self.exe)]
            print('빌드 중: replay_planner (현재 auto_control 소스)', flush=True)
            result = subprocess.run(cmd, capture_output=True, text=True)
            if result.returncode:
                raise RuntimeError('replay_planner 빌드 실패:\n' + result.stderr[-3000:])
            self.stamp = stamp
            return True


def discover(roots, depth):
    found = {}

    def scan(path, remaining):
        if not path.is_dir():
            return
        if (path / 'frames.csv').is_file():
            found[hashlib.sha256(str(path).encode()).hexdigest()[:16]] = path
            return
        if remaining > 0:
            try:
                for child in sorted(path.iterdir()):
                    if not child.name.startswith('.') and not child.is_symlink():
                        scan(child, remaining - 1)
            except OSError:
                pass

    for root in roots:
        scan(root, depth)
    return found


def clean_params(raw):
    if not isinstance(raw, dict):
        raise ValueError('파라미터 형식이 올바르지 않습니다.')
    out = {}
    for key, value in raw.items():
        if not isinstance(key, str) or not key or set(key) - KEY_CHARS:
            raise ValueError(f'잘못된 파라미터 이름: {key}')
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{key} 값이 숫자가 아닙니다.')
        out[key] = float(value)
    return out


class Server(ThreadingHTTPServer):
    def __init__(self, address, roots, depth, planner):
        super().__init__(address, Handler)
        self.roots, self.depth, self.planner = roots, depth, planner
        self.logs = {}
        self.compute = threading.BoundedSemaphore(2)

    def log(self, log_id):
        if log_id not in self.logs:
            self.logs = discover(self.roots, self.depth)
        if log_id not in self.logs:
            raise ValueError('기록을 찾을 수 없습니다. 목록을 새로고침하세요.')
        return self.logs[log_id]


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, body, mime, status=HTTPStatus.OK):
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, value, status=HTTPStatus.OK):
        self.send(json.dumps(value, ensure_ascii=False).encode(), 'application/json; charset=utf-8', status)

    def local(self):
        port = self.server.server_port
        if self.headers.get('Host') in (f'127.0.0.1:{port}', f'localhost:{port}'):
            return True
        self.send_error(HTTPStatus.FORBIDDEN)
        return False

    def do_GET(self):
        if not self.local():
            return
        req = urlparse(self.path)
        try:
            if req.path == '/':
                self.send((TOOL / 'web/index.html').read_bytes(), 'text/html; charset=utf-8')
            elif req.path == '/api/logs':
                self.server.logs = discover(self.server.roots, self.server.depth)
                self.json({'logs': [{'id': k, 'name': v.name, 'path': str(v)} for k, v in
                                    sorted(self.server.logs.items(), key=lambda kv: kv[1].name, reverse=True)]})
            elif req.path == '/api/params':
                path = self.server.log(parse_qs(req.query).get('id', [''])[0])
                self.server.planner.ensure()
                out = subprocess.run([str(self.server.planner.exe), '--params', str(path)],
                                     capture_output=True, text=True, check=True, timeout=30).stdout
                self.json(json.loads(out))
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except (ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
            self.json({'error': str(exc)}, HTTPStatus.BAD_REQUEST)

    def do_POST(self):
        if not self.local():
            return
        if self.path != '/api/replay':
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        try:
            length = int(self.headers.get('Content-Length', 0))
            if not 0 < length <= 65536:
                raise ValueError('요청 크기가 올바르지 않습니다.')
            body = json.loads(self.rfile.read(length))
            path = self.server.log(body.get('id', ''))
            common, c_only = clean_params(body.get('common', {})), clean_params(body.get('c', {}))
            rebuilt = self.server.planner.ensure()
            args = [str(self.server.planner.exe), str(path)]
            args += [f'{k}={v}' for k, v in common.items()] + [f'c.{k}={v}' for k, v in c_only.items()]
            with self.server.compute:
                result = subprocess.run(args, capture_output=True, text=True, timeout=180)
            if result.returncode:
                raise ValueError(result.stderr.strip() or f'플래너 종료 코드 {result.returncode}')
            frames = [json.loads(line) for line in result.stdout.splitlines()]
            self.json({'frames': frames, 'note': result.stderr.strip(), 'rebuilt': rebuilt})
        except (ValueError, OSError, RuntimeError) as exc:
            self.json({'error': str(exc)}, HTTPStatus.BAD_REQUEST)
        except subprocess.TimeoutExpired:
            self.json({'error': '재계산이 180초를 넘었습니다.'}, HTTPStatus.GATEWAY_TIMEOUT)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--logs', nargs='+', required=True, type=Path, help='녹화가 모인 폴더 또는 개별 녹화 폴더')
    parser.add_argument('--depth', type=int, default=3)
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--open', action='store_true', help='기본 브라우저에서 열기')
    args = parser.parse_args()
    roots = [p.expanduser().resolve() for p in args.logs]
    for root in roots:
        if not root.exists():
            parser.error(f'경로가 없습니다: {root}')
    with tempfile.TemporaryDirectory(prefix='auto-control-replay-') as tmp:
        planner = Planner(tmp)
        planner.ensure()
        with Server(('127.0.0.1', args.port), roots, args.depth, planner) as server:
            url = f'http://127.0.0.1:{server.server_port}'
            print(f'경로 비교 재생  {url}', flush=True)
            if args.open:
                webbrowser.open(url)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass


if __name__ == '__main__':
    main()
