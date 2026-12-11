"""R2 仿真任务可视化编辑器本机回环服务（仅监听 127.0.0.1，零第三方依赖）。

职责：
1. 在本机 http://127.0.0.1:8788 提供 sim_mission_editor.html 页面；
2. 突破浏览器 file:// 安全沙箱，支持前端“一键导出到指定目录”（默认 r2_sim_ws/config/missions，
   可随时切换任意本机目录，写入前调用 mission_runner.load_mission_yaml 校验合法性）；
3. 实时列出指定目录下全部 .yaml/.yml 任务文件，并持久化维护“最近导出 / 最近导入”历史记录
   （~/.cache/r2_mission_editor_history.json），支持一键点击重新导入画布。
"""

from __future__ import annotations

import argparse
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse
import webbrowser

TOOLS_DIR = Path(__file__).resolve().parent
SIM_WS_DIR = TOOLS_DIR.parent
DEFAULT_EXPORT_DIR = SIM_WS_DIR / 'config/missions'
EDITOR_HTML_PATH = TOOLS_DIR / 'sim_mission_editor.html'
DEFAULT_HISTORY_PATH = Path.home() / '.cache/r2_mission_editor_history.json'

if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))


def sanitize_yaml_filename(raw_name: str) -> str:
    """规范化导出文件名，禁止路径分隔符并保证 .yaml/.yml 后缀。"""
    name = Path(str(raw_name or '').strip()).name
    cleaned = ''.join(ch if (ch.isalnum() or ch in '._-') else '_' for ch in name).strip('._')
    if not cleaned:
        cleaned = 'custom_mission.yaml'
    if not cleaned.lower().endswith(('.yaml', '.yml')):
        cleaned += '.yaml'
    return cleaned


def resolve_target_dir(raw_dir: str | None, default_dir: Path = DEFAULT_EXPORT_DIR) -> Path:
    text = str(raw_dir or '').strip()
    if not text:
        return default_dir.expanduser().resolve()
    p = Path(text).expanduser()
    if not p.is_absolute():
        p = SIM_WS_DIR / p
    return p.resolve()


class MissionFileStore:
    """无 HTTP 依赖的任务文件读写与最近导出/导入历史管理器（便于离线单测）。"""

    def __init__(
        self,
        default_dir: Path = DEFAULT_EXPORT_DIR,
        history_path: Path = DEFAULT_HISTORY_PATH,
        max_recent: int = 16,
    ) -> None:
        self.default_dir = Path(default_dir).expanduser().resolve()
        self.history_path = Path(history_path).expanduser()
        self.max_recent = int(max_recent)
        self._lock = threading.Lock()

    def _load_history_unlocked(self) -> dict[str, Any]:
        default_data: dict[str, Any] = {
            'last_dir': str(self.default_dir),
            'recent_dirs': [str(self.default_dir)],
            'recent_files': [],
        }
        if not self.history_path.is_file():
            return default_data
        try:
            data = json.loads(self.history_path.read_text(encoding='utf-8'))
            if not isinstance(data, dict):
                return default_data
            data.setdefault('last_dir', str(self.default_dir))
            data.setdefault('recent_dirs', [str(self.default_dir)])
            data.setdefault('recent_files', [])
            return data
        except Exception:
            return default_data

    def _save_history_unlocked(self, data: dict[str, Any]) -> None:
        self.history_path.parent.mkdir(parents=True, exist_ok=True)
        self.history_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')

    def _record_event_unlocked(
        self,
        action: str,
        file_path: Path,
        mission_name: str = '',
        step_count: int | None = None,
    ) -> dict[str, Any]:
        data = self._load_history_unlocked()
        resolved = file_path.resolve()
        parent_str = str(resolved.parent)
        data['last_dir'] = parent_str

        dirs = [d for d in data.get('recent_dirs', []) if d != parent_str]
        dirs.insert(0, parent_str)
        data['recent_dirs'] = dirs[:8]

        now_str = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        rec = {
            'action': action,  # 'export' | 'import'
            'path': str(resolved),
            'name': resolved.name,
            'dir': parent_str,
            'mission_name': mission_name,
            'step_count': step_count,
            'time': now_str,
        }
        files = [
            f for f in data.get('recent_files', [])
            if not (f.get('path') == rec['path'] and f.get('action') == action)
        ]
        files.insert(0, rec)
        data['recent_files'] = files[:self.max_recent]
        self._save_history_unlocked(data)
        return data

    def get_info(self) -> dict[str, Any]:
        with self._lock:
            hist = self._load_history_unlocked()
        # 过滤掉已不存在的最近文件时仍保留标记 exists，避免界面报错
        recent_out = []
        for item in hist.get('recent_files', []):
            copied = dict(item)
            copied['exists'] = Path(item.get('path', '')).is_file()
            recent_out.append(copied)
        return {
            'ok': True,
            'mode': 'local_server',
            'default_dir': str(self.default_dir),
            'last_dir': hist.get('last_dir', str(self.default_dir)),
            'recent_dirs': hist.get('recent_dirs', [str(self.default_dir)]),
            'recent_files': recent_out,
        }

    def list_dir(self, raw_dir: str | None = None) -> dict[str, Any]:
        target_dir = resolve_target_dir(raw_dir, self.default_dir)
        files = []
        if target_dir.is_dir():
            for p in target_dir.iterdir():
                if p.is_file() and p.suffix.lower() in ('.yaml', '.yml'):
                    st = p.stat()
                    files.append({
                        'name': p.name,
                        'path': str(p.resolve()),
                        'size': st.st_size,
                        'mtime': st.st_mtime,
                        'mtime_str': datetime.fromtimestamp(st.st_mtime).strftime('%Y-%m-%d %H:%M:%S'),
                    })
            files.sort(key=lambda item: item['mtime'], reverse=True)
        return {
            'ok': True,
            'dir': str(target_dir),
            'exists': target_dir.is_dir(),
            'files': files,
        }

    def export_yaml(self, raw_dir: str | None, raw_filename: str, content: str) -> dict[str, Any]:
        if not isinstance(content, str) or not content.strip():
            raise ValueError('YAML 内容不能为空')
        target_dir = resolve_target_dir(raw_dir, self.default_dir)
        filename = sanitize_yaml_filename(raw_filename)
        target_path = (target_dir / filename).resolve()
        if target_path.parent != target_dir:
            raise ValueError('非法文件名：禁止跨目录写入')

        # 使用 mission_runner 对内容做离线合法性校验（防止导出坏 YAML 到上位机）
        mission_name = ''
        step_count = None
        validation_warning = ''
        try:
            import mission_runner
            with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False, encoding='utf-8') as tf:
                tf.write(content.replace('\r\n', '\n'))
                tmp_path = Path(tf.name)
            try:
                parsed = mission_runner.load_mission_yaml(tmp_path)
                mission_name = str(parsed.get('name', ''))
                step_count = len(parsed.get('steps', []))
            finally:
                tmp_path.unlink(missing_ok=True)
        except ImportError:
            validation_warning = '未找到 mission_runner，跳过严格校验'
        except Exception as exc:
            raise ValueError(f'任务 YAML 校验未通过：{exc}') from exc

        target_dir.mkdir(parents=True, exist_ok=True)
        normalized = content.replace('\r\n', '\n')
        if not normalized.endswith('\n'):
            normalized += '\n'
        target_path.write_text(normalized, encoding='utf-8')

        with self._lock:
            self._record_event_unlocked('export', target_path, mission_name=mission_name, step_count=step_count)

        return {
            'ok': True,
            'path': str(target_path),
            'dir': str(target_dir),
            'name': filename,
            'mission_name': mission_name,
            'step_count': step_count,
            'validation_warning': validation_warning,
            'info': self.get_info(),
            'listing': self.list_dir(str(target_dir)),
        }

    def load_yaml(self, raw_path: str) -> dict[str, Any]:
        p = Path(str(raw_path or '').strip()).expanduser()
        if not p.is_absolute():
            p = SIM_WS_DIR / p
        p = p.resolve()
        if p.suffix.lower() not in ('.yaml', '.yml'):
            raise ValueError('仅支持导入 .yaml / .yml 文件')
        if not p.is_file():
            raise FileNotFoundError(f'文件不存在：{p}')
        content = p.read_text(encoding='utf-8')

        mission_name = ''
        step_count = None
        try:
            import mission_runner
            parsed = mission_runner.load_mission_yaml(p)
            mission_name = str(parsed.get('name', ''))
            step_count = len(parsed.get('steps', []))
        except Exception:
            pass

        with self._lock:
            self._record_event_unlocked('import', p, mission_name=mission_name, step_count=step_count)

        return {
            'ok': True,
            'path': str(p),
            'dir': str(p.parent),
            'name': p.name,
            'content': content,
            'info': self.get_info(),
            'listing': self.list_dir(str(p.parent)),
        }


def make_handler(store: MissionFileStore, html_path: Path):
    class MissionEditorHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:
            # 保持终端清爽，仅保留启动提示与错误
            return

        def _send_json(self, payload: dict[str, Any], status: int = HTTPStatus.OK) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> dict[str, Any]:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0 or length > 2 * 1024 * 1024:
                raise ValueError('请求体为空或超出 2 MB 上限')
            raw = self.rfile.read(length).decode('utf-8')
            data = json.loads(raw)
            if not isinstance(data, dict):
                raise ValueError('请求体须为 JSON 对象')
            return data

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path in ('/', '/index.html', '/sim_mission_editor.html'):
                if not html_path.is_file():
                    self.send_error(HTTPStatus.NOT_FOUND, f'未找到编辑器页面：{html_path}')
                    return
                body = html_path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if parsed.path == '/api/info':
                self._send_json(store.get_info())
                return

            if parsed.path == '/api/list':
                qs = parse_qs(parsed.query)
                raw_dir = qs.get('dir', [''])[0]
                self._send_json(store.list_dir(raw_dir))
                return

            self.send_error(HTTPStatus.NOT_FOUND, 'Not Found')

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            try:
                body = self._read_json_body()
                if parsed.path == '/api/export':
                    res = store.export_yaml(
                        raw_dir=body.get('dir'),
                        raw_filename=str(body.get('filename', '')),
                        content=str(body.get('content', '')),
                    )
                    self._send_json(res)
                    return
                if parsed.path == '/api/load':
                    res = store.load_yaml(str(body.get('path', '')))
                    self._send_json(res)
                    return
                self.send_error(HTTPStatus.NOT_FOUND, 'Not Found')
            except FileNotFoundError as exc:
                self._send_json({'ok': False, 'error': str(exc)}, status=HTTPStatus.NOT_FOUND)
            except ValueError as exc:
                self._send_json({'ok': False, 'error': str(exc)}, status=HTTPStatus.BAD_REQUEST)
            except Exception as exc:
                self._send_json({'ok': False, 'error': f'服务内部异常：{exc}'}, status=HTTPStatus.INTERNAL_SERVER_ERROR)

    return MissionEditorHandler


def main() -> None:
    parser = argparse.ArgumentParser(description='R2 仿真任务可视化编辑器本机服务（127.0.0.1）')
    parser.add_argument('--port', type=int, default=8788, help='本机回环监听端口（默认 8788）')
    parser.add_argument('--dir', default=str(DEFAULT_EXPORT_DIR), help='默认任务导出/读取目录')
    parser.add_argument('--no-open', action='store_true', help='仅启动服务，不自动打开浏览器')
    args = parser.parse_args()

    store = MissionFileStore(default_dir=Path(args.dir))
    server = ThreadingHTTPServer(('127.0.0.1', args.port), make_handler(store, EDITOR_HTML_PATH))
    url = f'http://127.0.0.1:{args.port}/'
    print(f'R2 仿真任务可视化工作台已启动：{url}', flush=True)
    print(f'默认导出目录：{store.default_dir}（仅本机 127.0.0.1 可访问，按 Ctrl+C 停止）', flush=True)

    if not args.no_open:
        def _open_browser() -> None:
            time.sleep(0.35)
            try:
                webbrowser.open(url)
            except Exception:
                pass
        threading.Thread(target=_open_browser, daemon=True).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\n工作台服务已退出。', flush=True)
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
