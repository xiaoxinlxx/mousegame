"""Load motion weights without making the Web UI depend on their availability."""
import os
import threading
from datetime import datetime, timezone, timedelta
from pathlib import Path
import numpy as np
from tracker.motion_ranker import MotionRanker
from tools.public_paths import display_path, public_load_error

ROOT = Path(__file__).resolve().parents[1]


def pick_json_file():
    import tkinter as tk
    from tkinter import filedialog
    root = tk.Tk()
    root.withdraw()
    root.attributes('-topmost', True)
    try:
        return filedialog.askopenfilename(parent=root, title='选择身份评分权重 (.json)',
                                         filetypes=[('身份评分权重 JSON', '*.json')])
    finally:
        root.destroy()


class MissingIdentityModel:
    def predict(self, features):
        raise RuntimeError('身份评分权重不可用，识别已暂停，请在网页查看错误并重新加载。')


class IdentityModelSelection:
    def __init__(self):
        configured = os.environ.get('LIE_IDENTITY_WEIGHTS')
        self.path = Path(configured or ROOT / 'models/identity_motion_v1.json').expanduser().resolve()
        self.source = 'environment' if configured else 'bundled_default'
        self.manually_selected = False
        self.lock = threading.Lock()
        self.model = None
        self.error = ''
        self.busy = False
        self.pending_path = None
        self.phase = 'idle'
        self._selecting_request = False
        self.request_id = 0
        self.completed_request_id = 0
        self.last_result = 'idle'
        self.last_message = ''
        self.last_loaded_at = None
        self.last_completed_at = None
        self.same_weights = None
        try:
            self.commit(self.prepare())
        except Exception as exc:
            self.fail(exc)

    def prepare(self, path=None):
        # Load fresh on explicit retry. A path-only cache could otherwise hide
        # a corrected/replaced file or reuse weights from a previous attempt.
        path = Path(path if path is not None else self.path).expanduser().resolve(strict=True)
        if not path.is_file():
            raise IsADirectoryError('请选择 JSON 文件。')
        if path.suffix.lower() != '.json':
            raise ValueError('身份权重必须是 JSON 文件。')
        model = MotionRanker(path)
        arrays = [model.mean, model.std, *model.weights.values()]
        if not all(np.all(np.isfinite(a)) for a in arrays):
            raise ValueError('身份评分权重包含无效数值。')
        probe = model.predict(np.zeros((1, 36), np.float32))
        if probe.shape != (1,) or not np.all(np.isfinite(probe)):
            raise ValueError('身份评分权重的网络结构或输出无效。')
        return model

    def _start_request(self, phase, selecting=False):
        # Caller holds self.lock. Selection threads only enqueue a file path;
        # the algorithm worker validates and swaps the tracker between frames.
        if self.busy:
            raise RuntimeError('身份权重正在加载，请稍候。')
        self.busy = True
        self.phase = phase
        self._selecting_request = selecting
        self.request_id += 1
        self.error = ''
        self.last_result = 'loading'
        self.last_message = '请选择本机 JSON 文件…' if phase == 'selecting' else '正在读取并校验 JSON…'
        self.same_weights = None
        return self.request_id

    def begin_pick(self, picker=None):
        with self.lock:
            request_id = self._start_request('selecting', selecting=True)

        def choose():
            try:
                path = (picker or pick_json_file)()
                with self.lock:
                    if path:
                        self.pending_path = str(path)
                        self.phase = 'queued'
                    else:
                        self.busy = False
                        self.phase = 'idle'
                        self.completed_request_id = self.request_id
                        self.last_result = 'cancelled'
                        self.last_message = '已取消选择，继续使用原权重。' if self.model is not None else '已取消选择，尚未加载身份权重。'
                        self.last_completed_at = self._now()
            except Exception as exc:
                self.fail(exc)

        threading.Thread(target=choose, name='IdentityFilePicker', daemon=True).start()
        return request_id

    def request_path(self, path):
        if not isinstance(path, str) or not path.strip().strip('"').strip():
            raise ValueError('请输入 JSON 文件完整路径。')
        with self.lock:
            request_id = self._start_request('queued', selecting=True)
            self.pending_path = path.strip().strip('"').strip()
            return request_id

    def request_reload(self):
        with self.lock:
            request_id = self._start_request('queued')
            self.pending_path = str(self.path)
            return request_id

    def take_request(self):
        with self.lock:
            pending = self.pending_path
            self.pending_path = None
            if pending:
                self.phase = 'loading'
            return pending

    @staticmethod
    def _now():
        return datetime.now(timezone(timedelta(hours=8))).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3] + ' BJT'

    def commit(self, model):
        with self.lock:
            self.same_weights = self.model is not None and self.model.sha256 == model.sha256
            self.model = model
            self.path = Path(model.weights_path).resolve()
            if self._selecting_request:
                self.manually_selected = True
            self.error = ''
            self.busy = False
            self.phase = 'idle'
            self.completed_request_id = self.request_id
            self.last_result = 'success'
            self.last_loaded_at = self._now()
            self.last_completed_at = self.last_loaded_at
            self.last_message = ('重新加载成功，文件内容与上次相同。' if self.same_weights else
                                 '重新加载成功。' if self.request_id else '身份评分权重已加载。')

    def fail(self, error):
        with self.lock:
            self.error = public_load_error(error, '身份评分权重')
            self.busy = False
            self.pending_path = None
            self.phase = 'idle'
            self.completed_request_id = self.request_id
            self.last_result = 'error'
            self.last_completed_at = self._now()
            self.last_message = '重新加载失败：' + self.error

    def snapshot(self):
        with self.lock:
            return dict(ready=self.model is not None, path=display_path(self.path),
                        source='user_selected' if self.manually_selected else self.source,
                        manually_selected=self.manually_selected,
                        error=self.error, busy=self.busy, phase=self.phase,
                        request_id=self.request_id, completed_request_id=self.completed_request_id,
                        last_result=self.last_result, last_message=self.last_message,
                        last_loaded_at=self.last_loaded_at, last_completed_at=self.last_completed_at,
                        same_weights=self.same_weights,
                        sha256=self.model.sha256 if self.model is not None else None)
