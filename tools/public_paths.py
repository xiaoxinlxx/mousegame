"""Public model labels/errors must not reveal local filesystem locations."""
from pathlib import Path
import json
import os

ROOT = Path(__file__).resolve().parents[1]


def display_path(path):
    if path is None:
        return None
    # Formatting a public label must not touch the filesystem or a UNC share.
    path = Path(os.path.abspath(os.path.expanduser(os.fspath(path))))
    try:
        return path.relative_to(ROOT).as_posix() or '.'
    except ValueError:
        return path.name


def public_load_error(error, resource):
    # Avoid raw exception messages: OS, PyTorch and Tk errors may contain paths
    # with spaces, UNC hosts or usernames, which regex substitution can miss.
    if isinstance(error, FileNotFoundError):
        return f'未找到{resource}文件，请确认文件存在。'
    if isinstance(error, PermissionError):
        return f'无法读取{resource}文件，请检查访问权限。'
    if isinstance(error, IsADirectoryError):
        return f'{resource}需要指定文件，不能选择文件夹。'
    if isinstance(error, json.JSONDecodeError):
        return f'{resource}的 JSON 格式错误（第{error.lineno}行，第{error.colno}列）。'
    if isinstance(error, OSError):
        code = getattr(error, 'winerror', None) or error.errno
        return f'{resource}文件读取失败' + (f'（错误码 {code}）。' if code is not None else '。')
    if isinstance(error, (ValueError, KeyError, TypeError)):
        return f'{resource}格式或结构无效，请确认文件类型与内容正确。'
    if isinstance(error, ImportError):
        return f'{resource}加载所需的组件不可用，请检查运行环境。'
    return f'{resource}加载失败（{type(error).__name__}），请检查文件与运行环境。'
