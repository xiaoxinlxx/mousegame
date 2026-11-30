"""Snapshot the instantiated tracker and source files once per server process."""
import hashlib
import json
import os
import uuid
from datetime import datetime, timezone
from pathlib import Path
from tools.public_paths import display_path


def runtime_identity(tracker, requested_algorithm=None):
    root = Path(__file__).resolve().parents[1]
    module = type(tracker).__module__
    actual = getattr(tracker, 'algorithm_version', 'yolo-v1' if module == 'tracker.yolo_tracker' else 'unknown')
    requested = requested_algorithm or os.environ.get('MINIGAME_TRACKER', actual)
    files = sorted((root / 'tracker').glob('*.py')) + [root / 'tools/web_gui_server.py', root / 'tools/yolo_preview.py', root / 'tools/preview_hud.py', root / 'tools/local_model.py', root / 'tools/identity_model.py', root / 'tools/public_paths.py', Path(__file__)]
    hashes = {p.relative_to(root).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    profile = None
    weights = {}
    for kind, path in (('yolo', getattr(getattr(tracker, 'detector', None), 'weights', None)),
                       ('motion_identity', getattr(getattr(tracker, 'identity_model', None), 'weights_path', None))):
        if path is not None:
            path = Path(path)
            loaded_hash = getattr(getattr(tracker, 'identity_model', None), 'sha256', None) if kind == 'motion_identity' else None
            weights[kind] = dict(file=path.name, path=display_path(path), sha256=loaded_hash or hashlib.sha256(path.read_bytes()).hexdigest())
    detector=getattr(tracker, 'detector', None)
    inference = None
    if detector is not None and hasattr(detector, 'inference_status'):
        try:
            inference = detector.inference_status()
        except Exception as exc:  # 诊断字段绝不能让会话起不来
            inference = dict(error=f'{type(exc).__name__}: {exc}')
    execution=dict(device=getattr(detector, 'device', None), imgsz=getattr(detector, 'imgsz', None),
                   half=getattr(detector, 'half', None),
                   inference=inference,
                   background_registration=getattr(tracker, 'registration_version', None),
                   track_profile=os.environ.get('LIE_TRACK_PROFILE', '') == '1',
                   torch_cpu_threads=getattr(detector, 'cpu_threads', None),
                   opencv_threads=getattr(detector, 'opencv_threads', None))
    return dict(algorithm_version=actual, requested_algorithm=requested, startup_version=getattr(tracker, 'startup_version', None), preview_version='all-boxes-20261020',
                execution=execution,
                tracker_class=module + '.' + type(tracker).__qualname__,
                code_sha256=hashlib.sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest(), weights=weights,
                source_file_sha256=hashes, orbit_profile=profile,
                instance_id=uuid.uuid4().hex, process_id=os.getpid(),
                started_at=datetime.now(timezone.utc).isoformat(),
                source_root='.', path_privacy='project-relative-or-filename', hash_scope='tracker/*.py + web_gui_server.py + yolo_preview.py + preview_hud.py + local_model.py + identity_model.py + public_paths.py + runtime_identity.py; snapshot at model load')
