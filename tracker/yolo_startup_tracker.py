"""Use v2.7 acquisition, then the unchanged YOLO-v1 ACTIVE tracker."""
from copy import deepcopy

from .baseline_tracker import TrackResult
from .yolo_tracker import YoloShapeTracker
from .startup_acquisition import LayoutCore, check_rock_arena, ALGORITHM_VERSION
from .startup_layout import WindowObservation


class YoloStartupTracker(YoloShapeTracker):
    algorithm_version = ALGORITHM_VERSION
    startup_version = 'baseline-v2.7'

    def reset(self):
        super().reset()
        self._acquirer = LayoutCore(self.config)
        self._startup_observation = WindowObservation()
        self.startup_info = {}

    def startup_probe(self, frame, timestamp):
        if not self.acquired:
            self._startup_observation = self._acquirer.startup_probe(frame, timestamp)
            self.startup_info = deepcopy(self._acquirer.startup_info)
        return self._startup_observation

    def update(self, frame, timestamp=None):
        if self.acquired:
            result = super().update(frame, timestamp)
            if self.acquired:
                self.startup_info = dict(self.startup_info, admission='active')
            return result

        # Keep the original YOLO-v1 timestamp and initial _track call order.
        if timestamp is None:
            t = self._logical_t
            self._logical_t += 1.0 / 30.0
        else:
            t = float(timestamp)
        acquirer = self._acquirer
        result = acquirer.update(frame, t)
        self.startup_info = deepcopy(acquirer.startup_info)
        if not result.initialized or result.dialog_roi is None:
            return result
        # This admission check also applies to the direct offline tracker API.
        if not check_rock_arena(frame, result.dialog_roi):
            self._acquirer.reset()
            self.startup_info = dict(self.startup_info, admission='rejected', independent_rock_check=False)
            return TrackResult(0., 0., 0., False)
        self._start(frame, result, t)
        self.startup_info = dict(self.startup_info, admission='independently_verified',
                                 independent_rock_check=True, core_initialized=True)
        return self._track(frame, t)
