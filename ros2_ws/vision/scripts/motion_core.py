"""Deterministic, CPU-light frame-difference motion measurement.

This is scene motion (camera shake, moving displays, changing lights can trigger it),
NOT person tracking, and NOT an identity/security decision.
"""

import cv2
import numpy as np


class FrameMotionDetector:
    def __init__(self, pixel_threshold=25, fraction_threshold=0.025,
                 width=160, height=100):
        if not 1 <= pixel_threshold <= 255:
            raise ValueError('pixel_threshold must be 1..255')
        if not 0 < fraction_threshold <= 1:
            raise ValueError('fraction_threshold must be (0,1]')
        if width < 16 or height < 16:
            raise ValueError('invalid processing dimensions')
        self.pixel_threshold = int(pixel_threshold)
        self.fraction_threshold = float(fraction_threshold)
        self.size = (int(width), int(height))
        self._previous = None

    def measure(self, bgr):
        if not isinstance(bgr, np.ndarray) or bgr.ndim != 3 or bgr.shape[2] != 3:
            raise ValueError('expected BGR frame with three channels')
        if bgr.dtype != np.uint8 or bgr.shape[0] < 2 or bgr.shape[1] < 2:
            raise ValueError('expected nonempty uint8 image')
        small = cv2.resize(bgr, self.size, interpolation=cv2.INTER_AREA)
        gray = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        prior, self._previous = self._previous, gray
        if prior is None:
            return {'analysis_ready': False, 'motion_detected': False,
                    'changed_fraction': 0.0, 'reason': 'WARMING_UP'}
        delta = cv2.absdiff(prior, gray)
        fraction = float(np.count_nonzero(delta >= self.pixel_threshold) / delta.size)
        return {'analysis_ready': True,
                'motion_detected': fraction >= self.fraction_threshold,
                'changed_fraction': round(fraction, 5), 'reason': 'FRAME_DIFFERENCE'}
