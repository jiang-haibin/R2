"""R2 仿真任务可视化编辑器本机回环服务（仅监听 127.0.0.1，零第三方依赖）。

职责：
1. 在本机 http://127.0.0.1:8788 提供 mission_editor.html 页面；
2. 突破浏览器 file:// 安全沙箱，支持前端“一键导出到指定目录”（默认 r2_sim_ws/config/missions，
   可随时切换任意本机目录，写入前调用 mission_runner.load_mission_yaml 校验合法性）；
3. 提供本机原生文件/目录选择弹窗（/api/pick-file、/api/pick-dir，优先 zenity），
   支持导入任意本地 YAML 时自动记忆真实路径、同步切换导出目录并写入最近记录；
4. 实时列出指定目录下全部 .yaml/.yml 任务文件，并持久化维护“最近导出 / 最近导入”历史记录
   （~/.cache/r2_mission_editor_history.json），支持一键点击重新导入画布。
"""

from __future__ import annotations

import argparse
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse
import webbrowser

SERVER_VERSION = 3
TOOLS_DIR = Path(__file__).resolve().parent
SIM_WS_DIR = TOOLS_DIR.parent
DEFAULT_EXPORT_DIR = SIM_WS_DIR / 'config/missions'
EDITOR_HTML_PATH = TOOLS_DIR / 'mission_editor.html'
DEFAULT_HISTORY_PATH = Path.home() / '.cache/r2_mission_editor_history.json'
_MISSION_RUNNER_MTIME: float | None = None

if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))


def _get_mission_runner():
    """加载 mission_runner；若磁盘源码更新则自动热重载，避免常驻进程沿用旧校验器。"""
    global _MISSION_RUNNER_MTIME
    import mission_runner
    runner_file = Path(getattr(mission_runner, '__file__', TOOLS_DIR / 'mission_runner.py'))
    try:
        mtime = runner_file.stat().st_mtime
    except OSError:
        mtime = None
    if mtime is not None and _MISSION_RUNNER_MTIME is not None and mtime != _MISSION_RUNNER_MTIME:
        mission_runner = importlib.reload(mission_runner)
    if mtime is not None:
        _MISSION_RUNNER_MTIME = mtime
    return mission_runner


def _build_gui_env() -> dict[str, str]:
    """补齐 Linux 桌面会话的图形环境变量，确保从终端或桌面启动器拉起的服务都能弹窗。"""
    env = dict(os.environ)
    if os.name != 'posix':
        return env
    uid = os.getuid() if hasattr(os, 'getuid') else 1000
    if not env.get('DISPLAY') and not env.get('WAYLAND_DISPLAY'):
        if Path('/tmp/.X11-unix/X0').exists():
            env['DISPLAY'] = ':0'
    if env.get('DISPLAY') and not env.get('XAUTHORITY'):
        for cand in (Path(f'/run/user/{uid}/gdm/Xauthority'), Path.home() / '.Xauthority'):
            if cand.is_file():
                env['XAUTHORITY'] = str(cand)
                break
    if not env.get('DBUS_SESSION_BUS_ADDRESS'):
        bus = Path(f'/run/user/{uid}/bus')
        if bus.exists():
            env['DBUS_SESSION_BUS_ADDRESS'] = f'unix:path={bus}'
    return env


def _existing_parent_dir(target_dir: Path) -> Path:
    """向上查找首个存在的目录，作为原生对话框的初始定位目录。"""
    cur = target_dir
    for _ in range(16):
        if cur.is_dir():
            return cur
        if cur.parent == cur:
            break
        cur = cur.parent
    return Path.home()


def has_native_picker() -> bool:
    """快速判断当前主机是否具备原生文件/目录选择对话框能力。"""
    if os.name == 'nt':
        return True
    env = _build_gui_env()
    if not env.get('DISPLAY') and not env.get('WAYLAND_DISPLAY'):
        return False
    return bool(shutil.which('zenity') or shutil.which('kdialog'))


def pick_native_dialog(mode: str, initial_dir: Path, timeout_sec: float = 300.0) -> dict[str, Any]:
    """调用系统原生文件/文件夹选择框（优先 zenity，其次 kdialog，最后独立 tkinter 子进程）。

    mode: 'file'（选择 .yaml/.yml）或 'dir'（选择导出目录）。
    """
    if mode not in ('file', 'dir'):
        raise ValueError(f'无效的弹窗模式：{mode}')
    start_dir = _existing_parent_dir(initial_dir)
    env = _build_gui_env()

    if os.name == 'posix' and not env.get('DISPLAY') and not env.get('WAYLAND_DISPLAY'):
        return {
            'ok': False,
            'unsupported': True,
            'error': '当前未检测到图形桌面会话（DISPLAY 为空），无法弹出系统选择框',
        }

    # 1. Linux GNOME 优先使用 zenity（Ubuntu 22.04 预装，原生支持“最近”侧栏与书签）
    zenity_bin = shutil.which('zenity')
    if zenity_bin:
        filename_arg = str(start_dir).rstrip('/') + '/'
        if mode == 'dir':
            cmd = [
                zenity_bin,
                '--file-selection',
                '--directory',
                '--title=选择 R2 仿真任务导出目录',
                f'--filename={filename_arg}',
            ]
        else:
            cmd = [
                zenity_bin,
                '--file-selection',
                '--title=选择要导入的 R2 仿真任务 YAML',
                f'--filename={filename_arg}',
                '--file-filter=YAML 任务文件 (*.yaml *.yml) | *.yaml *.yml *.YAML *.YML',
                '--file-filter=全部文件 | *',
            ]
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=timeout_sec)
        except subprocess.TimeoutExpired:
            return {'ok': False, 'unsupported': False, 'error': '等待文件选择框超时，请重试'}
        except OSError as exc:
            return {'ok': False, 'unsupported': True, 'error': f'无法启动 zenity：{exc}'}

        stderr_low = (proc.stderr or '').lower()
        if proc.returncode == 0:
            picked = (proc.stdout or '').strip()
            if not picked:
                return {'ok': True, 'cancelled': True}
            return {'ok': True, 'cancelled': False, 'path': picked}
        if any(k in stderr_low for k in ('cannot open display', 'failed to connect', 'no protocol specified', 'cannot open')):
            return {'ok': False, 'unsupported': True, 'error': '无法连接桌面显示服务，请改在桌面终端运行工作台'}
        # zenity 用户点击取消/Esc 返回 1 或 5
        if proc.returncode in (1, 5):
            return {'ok': True, 'cancelled': True}
        return {'ok': False, 'unsupported': False, 'error': f'系统选择框异常退出（rc={proc.returncode}）'}

    # 2. KDE 备选 kdialog
    kdialog_bin = shutil.which('kdialog')
    if kdialog_bin:
        if mode == 'dir':
            cmd = [kdialog_bin, '--getexistingdirectory', str(start_dir), '--title', '选择 R2 仿真任务导出目录']
        else:
            cmd = [kdialog_bin, '--getopenfilename', str(start_dir), '*.yaml *.yml|YAML 任务文件', '--title', '选择要导入的 R2 仿真任务 YAML']
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=timeout_sec)
        except subprocess.TimeoutExpired:
            return {'ok': False, 'unsupported': False, 'error': '等待文件选择框超时，请重试'}
        except OSError as exc:
            return {'ok': False, 'unsupported': True, 'error': f'无法启动 kdialog：{exc}'}
        if proc.returncode == 0:
            picked = (proc.stdout or '').strip()
            return {'ok': True, 'cancelled': not bool(picked), **({'path': picked} if picked else {})}
        return {'ok': True, 'cancelled': True}

    # 3. 跨平台兜底：用独立短命 Python 子进程调用 tkinter.filedialog（避免污染服务端工作线程）
    tk_code = (
        'import sys, tkinter as tk\n'
        'from tkinter import filedialog\n'
        'mode, init_dir = sys.argv[1], sys.argv[2]\n'
        'root = tk.Tk()\n'
        'root.withdraw()\n'
        'try:\n'
        '    root.attributes("-topmost", True)\n'
        'except Exception:\n'
        '    pass\n'
        'if mode == "dir":\n'
        '    res = filedialog.askdirectory(initialdir=init_dir, title="选择 R2 仿真任务导出目录")\n'
        'else:\n'
        '    res = filedialog.askopenfilename(\n'
        '        initialdir=init_dir,\n'
        '        title="选择要导入的 R2 仿真任务 YAML",\n'
        '        filetypes=[("YAML 任务文件", "*.yaml *.yml"), ("全部文件", "*.*")],\n'
        '    )\n'
        'root.destroy()\n'
        'if res:\n'
        '    print(res)\n'
    )
    try:
        proc = subprocess.run(
            [sys.executable, '-c', tk_code, mode, str(start_dir)],
            capture_output=True,
            text=True,
            env=env,
            timeout=timeout_sec,
        )
    except subprocess.TimeoutExpired:
        return {'ok': False, 'unsupported': False, 'error': '等待文件选择框超时，请重试'}
    except OSError as exc:
        return {'ok': False, 'unsupported': True, 'error': f'无法启动系统文件选择框：{exc}'}

    if proc.returncode != 0:
        return {'ok': False, 'unsupported': True, 'error': '当前环境不支持原生文件选择框，请手动输入目录或使用浏览器文件导入'}
    picked = (proc.stdout or '').strip()
    if not picked:
        return {'ok': True, 'cancelled': True}
    return {'ok': True, 'cancelled': False, 'path': picked}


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
            'server_version': SERVER_VERSION,
            'capabilities': {
                'native_picker': has_native_picker(),
            },
            'default_dir': str(self.default_dir),
            'last_dir': hist.get('last_dir', str(self.default_dir)),
            'recent_dirs': hist.get('recent_dirs', [str(self.default_dir)]),
            'recent_files': recent_out,
        }

    def select_dir(self, raw_dir: str | None) -> dict[str, Any]:
        """记住用户切换的目标目录（置顶至最近目录并更新 last_dir），同时返回目录列表。"""
        target_dir = resolve_target_dir(raw_dir, self.default_dir)
        dir_str = str(target_dir)
        with self._lock:
            data = self._load_history_unlocked()
            data['last_dir'] = dir_str
            dirs = [d for d in data.get('recent_dirs', []) if d != dir_str]
            dirs.insert(0, dir_str)
            data['recent_dirs'] = dirs[:8]
            self._save_history_unlocked(data)
        listing = self.list_dir(dir_str)
        return {
            'ok': True,
            'dir': dir_str,
            'exists': listing['exists'],
            'info': self.get_info(),
            'listing': listing,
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
            mission_runner = _get_mission_runner()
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
            mission_runner = _get_mission_runner()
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

    def _summarize_action_file(self, p: Path) -> dict[str, Any]:
        """解析单个动作积木 YAML，提取名称、说明、相对引用路径与具体子步骤列表。"""
        resolved = p.resolve()
        missions_root = (SIM_WS_DIR / 'config/missions').resolve()
        try:
            rel_file = resolved.relative_to(missions_root).as_posix()
        except ValueError:
            rel_file = str(resolved)
        mission_runner = _get_mission_runner()
        parsed = mission_runner.load_mission_yaml(resolved)
        st = resolved.stat()
        return {
            'file': rel_file,
            'filename': resolved.name,
            'path': str(resolved),
            'name': str(parsed.get('name', resolved.stem)),
            'description': str(parsed.get('description', '')),
            'step_count': len(parsed.get('steps', [])),
            'steps': parsed.get('steps', []),
            'blocks': parsed.get('sim', {}).get('blocks', []),
            'spawn': parsed.get('sim', {}).get('spawn', {}),
            'initial_map': parsed.get('sim', {}).get('initial_map', ''),
            'size': st.st_size,
            'mtime_str': datetime.fromtimestamp(st.st_mtime).strftime('%Y-%m-%d %H:%M:%S'),
        }

    def list_actions(self, raw_dir: str | None = None) -> dict[str, Any]:
        """扫描动作积木目录（默认 config/missions/action），返回每个动作的摘要与完整子步骤。"""
        default_action_dir = (SIM_WS_DIR / 'config/missions/action').resolve()
        target_dir = resolve_target_dir(raw_dir, default_action_dir) if str(raw_dir or '').strip() else default_action_dir
        actions: list[dict[str, Any]] = []
        errors: list[dict[str, str]] = []
        if target_dir.is_dir():
            for p in sorted(target_dir.iterdir(), key=lambda item: item.name.lower()):
                if not (p.is_file() and p.suffix.lower() in ('.yaml', '.yml')):
                    continue
                try:
                    actions.append(self._summarize_action_file(p))
                except Exception as exc:
                    errors.append({'filename': p.name, 'error': str(exc)})
        return {
            'ok': True,
            'dir': str(target_dir),
            'exists': target_dir.is_dir(),
            'actions': actions,
            'errors': errors,
        }

    def resolve_action(self, raw_file: str, base_dir: str | None = None) -> dict[str, Any]:
        """按 mission_runner 相同规则解析 include 引用路径并返回具体步骤详情。"""
        mission_runner = _get_mission_runner()
        bdir = resolve_target_dir(base_dir, self.default_dir) if str(base_dir or '').strip() else self.default_dir
        resolved = mission_runner._resolve_include_path(raw_file, bdir)
        info = self._summarize_action_file(resolved)
        return {'ok': True, 'action': info}


def make_handler(
    store: MissionFileStore,
    html_path: Path,
    picker_fn: Callable[[str, Path], dict[str, Any]] = pick_native_dialog,
):
    dialog_lock = threading.Lock()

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

        def _check_same_origin(self) -> bool:
            """拒绝非本机回环同源的跨站 POST 请求，防止外部网页滥用写盘或弹窗接口。"""
            origin = (self.headers.get('Origin') or '').strip()
            if not origin:
                return True
            port = getattr(self.server, 'server_port', 8788)
            allowed = {f'http://127.0.0.1:{port}', f'http://localhost:{port}'}
            return origin in allowed

        def _read_json_body(self, allow_empty: bool = False) -> dict[str, Any]:
            length = int(self.headers.get('Content-Length', '0'))
            if length == 0 and allow_empty:
                return {}
            if length <= 0 or length > 2 * 1024 * 1024:
                raise ValueError('请求体为空或超出 2 MB 上限')
            raw = self.rfile.read(length).decode('utf-8')
            data = json.loads(raw)
            if not isinstance(data, dict):
                raise ValueError('请求体须为 JSON 对象')
            return data

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path in ('/', '/index.html', '/mission_editor.html'):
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

            if parsed.path == '/api/actions':
                qs = parse_qs(parsed.query)
                raw_dir = qs.get('dir', [''])[0]
                self._send_json(store.list_actions(raw_dir))
                return

            if parsed.path == '/api/resolve-action':
                qs = parse_qs(parsed.query)
                raw_file = qs.get('file', [''])[0]
                base_dir = qs.get('base_dir', [''])[0]
                try:
                    self._send_json(store.resolve_action(raw_file, base_dir))
                except FileNotFoundError as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, status=HTTPStatus.NOT_FOUND)
                except ValueError as exc:
                    self._send_json({'ok': False, 'error': str(exc)}, status=HTTPStatus.BAD_REQUEST)
                except Exception as exc:
                    self._send_json({'ok': False, 'error': f'解析动作失败：{exc}'}, status=HTTPStatus.INTERNAL_SERVER_ERROR)
                return

            self.send_error(HTTPStatus.NOT_FOUND, 'Not Found')

        def do_POST(self) -> None:
            parsed = urlparse(self.path)
            if not self._check_same_origin():
                self._send_json({'ok': False, 'error': '拒绝非本机同源请求'}, status=HTTPStatus.FORBIDDEN)
                return
            try:
                if parsed.path == '/api/export':
                    body = self._read_json_body()
                    res = store.export_yaml(
                        raw_dir=body.get('dir'),
                        raw_filename=str(body.get('filename', '')),
                        content=str(body.get('content', '')),
                    )
                    self._send_json(res)
                    return
                if parsed.path == '/api/load':
                    body = self._read_json_body()
                    res = store.load_yaml(str(body.get('path', '')))
                    self._send_json(res)
                    return
                if parsed.path == '/api/select-dir':
                    body = self._read_json_body(allow_empty=True)
                    res = store.select_dir(body.get('dir'))
                    self._send_json(res)
                    return
                if parsed.path in ('/api/pick-file', '/api/pick-dir'):
                    body = self._read_json_body(allow_empty=True)
                    if not dialog_lock.acquire(blocking=False):
                        self._send_json(
                            {'ok': False, 'busy': True, 'error': '系统选择窗口已打开，请先在桌面完成选择或取消'},
                            status=HTTPStatus.CONFLICT,
                        )
                        return
                    try:
                        init_dir = resolve_target_dir(body.get('dir'), store.default_dir)
                        mode = 'file' if parsed.path == '/api/pick-file' else 'dir'
                        picked = picker_fn(mode, init_dir)
                    finally:
                        dialog_lock.release()

                    if not picked.get('ok'):
                        self._send_json(picked)
                        return
                    if picked.get('cancelled'):
                        self._send_json({'ok': True, 'cancelled': True})
                        return

                    chosen_path = str(picked.get('path', ''))
                    if parsed.path == '/api/pick-file':
                        loaded = store.load_yaml(chosen_path)
                        loaded['cancelled'] = False
                        self._send_json(loaded)
                    else:
                        selected = store.select_dir(chosen_path)
                        selected['cancelled'] = False
                        self._send_json(selected)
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
