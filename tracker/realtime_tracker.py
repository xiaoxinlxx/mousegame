"""YOLO identity selection with baseline-v2.7 startup admission."""
from .baseline_tracker import TrackerConfig, TrackResult
from .yolo_motion_tracker import YoloMotionTracker as CausalShapeTracker

__all__ = ["CausalShapeTracker", "TrackerConfig", "TrackResult"]
