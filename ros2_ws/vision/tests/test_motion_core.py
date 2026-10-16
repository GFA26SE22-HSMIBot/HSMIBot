"""Scene motion algorithm: deterministic synthetic input, independent of ROS."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from motion_core import FrameMotionDetector


def scene(x=0):
    image = np.zeros((200, 320, 3), dtype=np.uint8)
    if x:
        image[80:120, x:x+60] = 255
    return image


def test_first_frame_unverified():
    detector=FrameMotionDetector()
    result=detector.measure(scene())
    assert result['analysis_ready'] is False
    assert result['motion_detected'] is False


def test_static_scene():
    detector=FrameMotionDetector()
    detector.measure(scene(20))
    result=detector.measure(scene(20))
    assert result['analysis_ready'] and not result['motion_detected']
    assert result['changed_fraction'] == 0


def test_moving_object():
    detector=FrameMotionDetector()
    detector.measure(scene(30))
    result=detector.measure(scene(150))
    assert result['analysis_ready'] and result['motion_detected']
    assert result['changed_fraction'] > .025


def test_invalid_configuration():
    with pytest.raises(ValueError):
        FrameMotionDetector(fraction_threshold=0)
    with pytest.raises(ValueError):
        FrameMotionDetector(pixel_threshold=0)


def test_bad_frame():
    detector=FrameMotionDetector()
    with pytest.raises(ValueError):
        detector.measure(np.zeros((2,2),dtype=np.uint8))
