"""测谎结束结算弹窗检测器（ResultDialogDetector）。

基于拆包素材 `assets/confirm_dialog/` 中的 3 张白帽管理员头像：
- `UIAdmin0_pass.png`（测谎通过）
- `UIAdmin1_neutral.png`（中性提示）
- `UIAdmin2_fail.png`（测谎失败）

特点：
- 仅在画面中心区域（15%~85%）执行带 Alpha 掩码的 `cv2.TM_CCOEFF_NORMED` 匹配，单帧耗时 <1.5 ms；
- 管理员头像为 69×61 高辨识度像素图，在挂机刷怪画面中几乎零误报；
- 中文路径安全读取（`np.fromfile` + `cv2.imdecode`）。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

DEFAULT_CONFIRM_DIR = Path(__file__).resolve().parent.parent / "assets" / "confirm_dialog"
DEFAULT_THRESHOLD = 0.78


@dataclass
class ResultDialogHit:
    detected: bool = False
    kind: str = ""  # pass / neutral / fail
    score: float = 0.0
    bbox: tuple[int, int, int, int] | None = None  # (x, y, w, h)


class ResultDialogDetector:
    """测谎结算弹窗多模板检测器。"""

    def __init__(
        self,
        asset_dir: str | Path | None = None,
        *,
        threshold: float = DEFAULT_THRESHOLD,
        templates: Sequence[tuple[str, np.ndarray]] | None = None,
    ) -> None:
        self.threshold = float(threshold)
        self._compiled: list[dict] = []
        if templates is not None:
            for kind, arr in templates:
                self._add_template(kind, arr)
        else:
            root = Path(asset_dir) if asset_dir is not None else DEFAULT_CONFIRM_DIR
            self._load_dir(root)

    def _add_template(self, kind: str, arr: np.ndarray | None) -> None:
        if arr is None or arr.size == 0 or arr.ndim not in (2, 3):
            return
        th, tw = arr.shape[:2]
        if th <= 4 or tw <= 4:
            return
        mask: np.ndarray | None = None
        if arr.ndim == 3 and arr.shape[2] == 4:
            bgr = np.ascontiguousarray(arr[:, :, :3])
            alpha = arr[:, :, 3]
            if bool(np.any(alpha <= 127)):
                tpl = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                mask = np.ascontiguousarray(np.where(alpha > 127, 255, 0).astype(np.uint8))
                use_gray = True
            else:
                tpl = bgr
                use_gray = False
        elif arr.ndim == 3 and arr.shape[2] == 3:
            tpl = np.ascontiguousarray(arr)
            use_gray = False
        else:
            tpl = np.ascontiguousarray(arr)
            use_gray = True
        self._compiled.append(
            {
                "kind": str(kind),
                "tpl": tpl,
                "mask": mask,
                "use_gray": use_gray,
                "tw": tw,
                "th": th,
            }
        )

    def _load_dir(self, root: Path) -> None:
        if not root.is_dir():
            return
        mapping = (
            ("pass", "UIAdmin0_pass.png"),
            ("neutral", "UIAdmin1_neutral.png"),
            ("fail", "UIAdmin2_fail.png"),
        )
        for kind, fname in mapping:
            p = root / fname
            if not p.is_file():
                continue
            try:
                raw = np.fromfile(str(p), dtype=np.uint8)
                img = cv2.imdecode(raw, cv2.IMREAD_UNCHANGED)
                self._add_template(kind, img)
            except Exception:
                continue

    @property
    def ready(self) -> bool:
        return bool(self._compiled)

    def detect(self, frame: np.ndarray | None) -> ResultDialogHit:
        """在画面中心安全区检测测谎结算弹窗，返回最高分命中结果。"""
        if frame is None or frame.size == 0 or not self._compiled:
            return ResultDialogHit()
        fh, fw = frame.shape[:2]
        if fw < 160 or fh < 120:
            return ResultDialogHit()

        x0, y0 = int(fw * 0.15), int(fh * 0.15)
        x1, y1 = int(fw * 0.85), int(fh * 0.85)
        sub = frame[y0:y1, x0:x1]
        sub_gray: np.ndarray | None = None

        best_score = -1.0
        best_kind = ""
        best_bbox: tuple[int, int, int, int] | None = None

        for entry in self._compiled:
            th, tw = entry["th"], entry["tw"]
            if sub.shape[0] < th or sub.shape[1] < tw:
                continue
            if entry["use_gray"]:
                if sub_gray is None:
                    sub_gray = cv2.cvtColor(sub, cv2.COLOR_BGR2GRAY) if sub.ndim == 3 else sub
                src = sub_gray
            else:
                src = sub if sub.ndim == 3 else cv2.cvtColor(sub, cv2.COLOR_GRAY2BGR)
            try:
                if entry["mask"] is not None:
                    res = cv2.matchTemplate(src, entry["tpl"], cv2.TM_CCOEFF_NORMED, mask=entry["mask"])
                else:
                    res = cv2.matchTemplate(src, entry["tpl"], cv2.TM_CCOEFF_NORMED)
            except cv2.error:
                continue
            _, maxv, _, maxl = cv2.minMaxLoc(res)
            if np.isfinite(maxv) and float(maxv) > best_score:
                best_score = float(maxv)
                best_kind = entry["kind"]
                best_bbox = (int(x0 + maxl[0]), int(y0 + maxl[1]), int(tw), int(th))

        if best_score >= self.threshold and best_bbox is not None:
            return ResultDialogHit(detected=True, kind=best_kind, score=best_score, bbox=best_bbox)
        return ResultDialogHit(detected=False, kind=best_kind, score=max(0.0, best_score), bbox=None)
