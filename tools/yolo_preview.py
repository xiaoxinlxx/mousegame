"""Snapshot SOURCE-pixel YOLO boxes for the web encoder; no target selection."""
import math
import cv2

OTHER_COLOR = (255, 255, 0)  # cyan, BGR
SELECTED_COLOR = (255, 0, 255)  # magenta


def candidate_snapshot(tracker, frame_shape, timestamp=None):
    height, width = frame_shape[:2]
    candidates = []
    for index, candidate in enumerate(getattr(tracker, 'candidates', ()) or ()):
        values = candidate.get('box', ())
        if len(values) != 4 or not all(math.isfinite(float(v)) for v in values):
            continue
        # YoloShapeTracker.candidates already stores original-frame XYXY.
        # Apply neither ROI offsets nor the baseline's canonical scale again.
        left, top, right, bottom = (float(v) for v in values)
        box = [max(0, min(width-1, round(left))), max(0, min(height-1, round(top))),
               max(0, min(width-1, round(right))), max(0, min(height-1, round(bottom)))]
        if box[2] <= box[0] or box[3] <= box[1]:
            continue
        candidates.append(dict(id=index+1, box=box, selected=bool(candidate.get('selected', False)),
                               conf=float(candidate.get('conf', 0.))))
        support=candidate.get('motion_support')
        if support is not None and math.isfinite(float(support)):
            candidates[-1]['motion_support']=float(support)
    last_detection = getattr(tracker, '_last_dets_t', None)
    return dict(coordinate_space='original_video_pixels', candidates=candidates,
                selected_id=next((c['id'] for c in candidates if c['selected']), None),
                box_meaning='yolo_detection_xyxy', confidence=float(getattr(tracker, 'confidence', 0.)),
                mode=str(getattr(tracker, 'mode', '')), timestamp=timestamp,
                cached=bool(candidates and timestamp is not None and last_detection is not None
                            and abs(timestamp-last_detection) > 1e-6))


def draw_yolo_candidates(frame, payload, *, show_boxes=True, show_decoys=True):
    """Draw every detection, then the algorithm-selected box on top.

    Modifies only the supplied display image. A prediction without a selected
    detection does not invent a target box. IDs are per-frame indexes.
    """
    if not show_boxes:
        return frame
    candidates = [c for c in payload.get('candidates', ()) if show_decoys or c['selected']]
    height, width = frame.shape[:2]
    for candidate in sorted(candidates, key=lambda c: c['selected']):
        left, top, right, bottom = candidate['box']
        selected = candidate['selected']
        color = SELECTED_COLOR if selected else OTHER_COLOR
        thickness = 4 if selected else 2
        if selected:
            cv2.rectangle(frame, (left, top), (right, bottom), (0, 0, 0), thickness+3)
        cv2.rectangle(frame, (left, top), (right, bottom), color, thickness)
        text = f"{'TARGET' if selected else 'CAND'} #{candidate['id']} {candidate['conf']:.2f}"
        if 'motion_support' in candidate:
            text = f"{'TARGET' if selected else 'CAND'} #{candidate['id']} D{candidate['conf']:.2f} M{candidate['motion_support']:.2f}"
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, .48, 1)
        tx = max(0, min(left, width-tw-4))
        ty = top-7 if top >= th+8 else min(height-3, top+th+7)
        cv2.putText(frame, text, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(frame, text, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)
    suffix = ' / cached same-image boxes' if payload.get('cached') else ''
    legend = 'CYAN: other candidates  MAGENTA: selected target' if show_decoys else 'MAGENTA: selected target'
    text = f"YOLO boxes: {len(candidates)}  |  {legend}{suffix}"
    y = max(15, height-14)
    cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1, cv2.LINE_AA)
    return frame
