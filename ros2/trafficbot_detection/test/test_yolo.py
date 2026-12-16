"""Tests of the ROS-free pre/post-processing (trafficbot_detection/yolo.py)."""

import numpy as np
import pytest

from trafficbot_detection.yolo import (RateLimiter, decode, image_to_output, letterbox, letterbox_geometry,
                                       letterbox_to_image, nms, parse_class_map, to_blob)

NC = 6


def synthetic_output(anchors, n=2100, nc=NC):
    """(1, 4 + nc, n) tensor: background anchors at score 0, plus the given ones.

    anchors: list of (cx, cy, w, h, class id, score).
    """
    out = np.zeros((1, 4 + nc, n), dtype=np.float32)
    out[0, 2:4, :] = 1.0
    for i, (cx, cy, w, h, c, s) in enumerate(anchors):
        out[0, :4, i] = (cx, cy, w, h)
        out[0, 4 + c, i] = s
    return out


def test_letterbox_geometry_camera():
    lb = letterbox_geometry(640, 480, 320)
    assert lb.scale == pytest.approx(0.5)
    assert (lb.new_w, lb.new_h) == (320, 240)
    assert (lb.pad_x, lb.pad_y) == (0, 40)


def test_letterbox_image_bands_and_content():
    img = np.full((480, 640, 3), 200, dtype=np.uint8)
    out, lb = letterbox(img, 320)
    assert out.shape == (320, 320, 3)
    assert (out[:40] == 114).all() and (out[280:] == 114).all()
    assert (out[40:280] == 200).all()
    blob = to_blob(out)
    assert blob.shape == (1, 3, 320, 320) and blob.dtype == np.float32
    assert blob.max() <= 1.0 and blob.min() >= 0.0


def test_letterbox_roundtrip_to_stretch():
    lb = letterbox_geometry(640, 480, 320)
    # a box (100, 120)-(200, 240) in the camera image
    in_lb = np.array([[50, 100, 100, 160]])          # x*0.5, y*0.5 + 40
    img = letterbox_to_image(in_lb, lb, 640, 480)
    np.testing.assert_allclose(img, [[100, 120, 200, 240]])
    out = image_to_output(img, 640, 480, 320, 320, 'stretch')
    np.testing.assert_allclose(out, [[50, 80, 100, 160]])  # x*0.5, y*2/3
    out_lb = image_to_output(img, 640, 480, 320, 320, 'letterbox')
    np.testing.assert_allclose(out_lb, in_lb)


def test_letterbox_to_image_clips_to_image():
    lb = letterbox_geometry(640, 480, 320)
    img = letterbox_to_image([[-5, 10, 330, 300]], lb, 640, 480)
    np.testing.assert_allclose(img, [[0, 0, 640, 480]])


def test_decode_keeps_best_class_above_threshold():
    out = synthetic_output([
        (100, 120, 20, 40, 0, 0.9),     # stop
        (200, 150, 10, 10, 5, 0.2),     # below threshold
        (50, 60, 30, 30, 4, 0.6),       # red light
    ])
    boxes, scores, cls = decode(out, 0.25)
    assert len(boxes) == 2
    np.testing.assert_allclose(boxes[0], [90, 100, 110, 140])
    np.testing.assert_allclose(scores, [0.9, 0.6], rtol=1e-6)
    assert list(cls) == [0, 4]


def test_decode_empty():
    boxes, scores, cls = decode(synthetic_output([]), 0.25)
    assert boxes.shape == (0, 4) and len(scores) == 0 and len(cls) == 0


def test_nms_per_class():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [0, 0, 10, 10], [50, 50, 60, 60]],
                     dtype=np.float32)
    scores = np.array([0.8, 0.9, 0.7, 0.5])
    cls = np.array([0, 0, 1, 0])
    kept = nms(boxes, scores, cls, 0.45)
    # box 1 beats box 0 (same class, IoU 0.68); box 2 is another class; box 3 is apart
    assert list(kept) == [1, 2, 3]


def test_nms_low_overlap_kept():
    boxes = np.array([[0, 0, 10, 10], [8, 0, 18, 10]], dtype=np.float32)   # IoU 0.11
    kept = nms(boxes, np.array([0.9, 0.8]), np.array([0, 0]), 0.45)
    assert list(kept) == [0, 1]


def test_parse_class_map():
    labels = ['stop', 'no_entry', 'no_turn_right', 'no_turn_left', 'red_light', 'green_light']
    names = parse_class_map(labels, ['no_entry:sens_interdit', 'red_light: feu_rouge'])
    assert names == ['stop', 'sens_interdit', 'no_turn_right', 'no_turn_left', 'feu_rouge',
                     'green_light']
    with pytest.raises(ValueError):
        parse_class_map(labels, ['bogus:x'])
    with pytest.raises(ValueError):
        parse_class_map(labels, ['stop'])


def test_rate_limiter_keeps_one_image_in_three():
    lim = RateLimiter(10.0)
    stamps = [k / 30.0 for k in range(31)]                # 30 Hz camera, 1 s
    kept = [t for t in stamps if lim(t)]
    assert len(kept) == 11                               # 0, 0.1, ..., 1.0
    assert all(abs(b - a - 0.1) < 1e-9 for a, b in zip(kept, kept[1:]))


def test_rate_limiter_disabled_and_reset():
    lim = RateLimiter(0)
    assert all(lim(t) for t in (0.0, 0.0, 0.01))
    lim = RateLimiter(10.0)
    assert lim(5.0) and not lim(5.05)
    assert lim(1.0)                                      # simulation reset
