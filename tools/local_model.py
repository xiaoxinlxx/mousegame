"""Server-local model picker; requests are loaded by the algorithm worker."""
import threading
from dataclasses import replace
from pathlib import Path
import numpy as np
from tracker.yolo_tracker import YoloConfig, YoloShapeDetector, DEFAULT_WEIGHTS
from tracker.temporal_yolo_tracker import DEFAULT_TEMPORAL_WEIGHTS
from tools.public_paths import display_path, public_load_error


def pick_pt_file():
    import tkinter as tk
    from tkinter import filedialog
    root=tk.Tk()
    root.withdraw()
    root.attributes('-topmost',True)
    try:
        return filedialog.askopenfilename(parent=root,title='选择 YOLO 检测模型 (.pt)',
                                          filetypes=[('PyTorch YOLO 模型','*.pt')])
    finally:
        root.destroy()


class MissingModelDetector:
    def detect(self,image):
        raise RuntimeError('尚未加载有效的 PT 模型，请在网页选择本地模型。')


class LocalModelSelection:
    def __init__(self):
        self.lock=threading.Lock()
        self.config=YoloConfig.from_env()
        fallback_default=DEFAULT_TEMPORAL_WEIGHTS if DEFAULT_TEMPORAL_WEIGHTS.is_file() else DEFAULT_WEIGHTS
        self.default_path=Path(self.config.weights or fallback_default).expanduser()
        if not self.default_path.is_absolute():self.default_path=DEFAULT_WEIGHTS.parents[1]/self.default_path
        self.default_path=self.default_path.resolve()
        self.detector=None
        self.manually_selected=False
        self.busy=False
        self.pending_path=None
        self.error=''
        self.phase='idle'
        try:
            self.detector=self.prepare(self.default_path)
        except Exception as exc:
            # A missing/bad bundled model must not prevent opening the model UI.
            self.error=public_load_error(exc, 'PT 模型')

    def prepare(self,path):
        path=Path(path).expanduser().resolve(strict=True)
        if not path.is_file() or path.suffix.lower()!='.pt':raise ValueError('请选择存在的 .pt 模型文件。')
        cfg = replace(self.config, weights=str(path))
        if cfg.imgsz == 0 and 'temporal' in path.name.lower():
            cfg = replace(cfg, imgsz=640)
        detector=YoloShapeDetector(cfg)
        try:
            if getattr(detector.model,'task',None)!='detect':raise ValueError('该 PT 不是 YOLO 目标检测模型。')
            detector.detect(np.zeros((96,96,3),np.uint8))
        except Exception:
            old=self.detector
            if old is None or (old.weights,old.device)!=(detector.weights,detector.device):
                # 缓存键含精度档，直接按 (权重, 设备) 清掉所有档位
                YoloShapeDetector.forget(detector.weights,detector.device)
            raise
        return detector

    def begin_pick(self,picker=pick_pt_file):
        with self.lock:
            if self.busy:raise RuntimeError('已有模型选择或加载正在进行。')
            self.busy=True;self.phase='selecting';self.error=''
        def choose():
            try:
                path=picker()
                with self.lock:
                    if path:self.pending_path=str(path);self.phase='queued'
                    else:self.busy=False;self.phase='idle'
            except Exception as exc:self.fail(exc)
        threading.Thread(target=choose,daemon=True,name='LocalModelPicker').start()

    def request_path(self,path):
        if not isinstance(path,str) or not path.strip():raise ValueError('请填写本机 PT 文件完整路径。')
        with self.lock:
            if self.busy:raise RuntimeError('已有模型选择或加载正在进行。')
            self.pending_path=path.strip().strip('"');self.busy=True;self.phase='queued';self.error=''

    def take_request(self):
        with self.lock:
            path=self.pending_path;self.pending_path=None
            if path:self.phase='loading'
            return path

    def commit(self,detector):
        with self.lock:
            old=self.detector
            self.detector=detector;self.manually_selected=True
            self.busy=False;self.phase='idle';self.error=''
        if old is not None and (old.weights,old.device)!=(detector.weights,detector.device):
            # The running tracker retains its own reference; remove only the
            # obsolete process cache entry so repeated choices do not pin GPUs.
            with YoloShapeDetector._lock:
                YoloShapeDetector._models.pop((str(old.weights.resolve()),old.device),None)

    def fail(self,error):
        with self.lock:self.busy=False;self.phase='idle';self.pending_path=None;self.error=public_load_error(error, 'PT 模型')

    def snapshot(self):
        with self.lock:
            detector=self.detector
            return dict(ready=detector is not None,manually_selected=self.manually_selected,
                        source='user_selected' if self.manually_selected else 'environment' if self.config.weights else 'bundled_default',
                        path=display_path(detector.weights) if detector is not None else None,
                        default_path=display_path(self.default_path),busy=self.busy,phase=self.phase,error=self.error)
