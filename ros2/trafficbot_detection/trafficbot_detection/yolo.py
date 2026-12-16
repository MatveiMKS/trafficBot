"""Pre- and post-processing for the YOLO (Ultralytics) ONNX detector, without ROS.

Model contract (models/README.md of trafficbot-model):
  - input 1x3xSxS float32, RGB in [0, 1], letterboxed (aspect ratio kept, grey
    bands of value 114 as in Ultralytics);
  - output (1, 4 + nc, N): for each of the N anchors, cx, cy, w, h in pixels of
    the SxS letterboxed input, then one score per class (already sigmoid-ed).

The decision and the ground truth detector work in another frame: the camera
image *stretched* to the detector input size (320x320, see
trafficbot_gazebo/scripts/ground_truth_detector.py, input_mode 'stretch').
Boxes are therefore mapped letterbox -> camera image -> stretched frame before
being published.
"""

from dataclasses import dataclass

import numpy as np

PAD_VALUE = 114


@dataclass(frozen=True)
class Letterbox:
    """Geometry of a letterbox: input = image * scale + (pad_x, pad_y)."""
    scale: float
    pad_x: float
    pad_y: float
    new_w: int
    new_h: int
    size: int


def letterbox_geometry(width, height, size):
    """Same rounding as ultralytics.data.augment.LetterBox (center=True)."""
    scale = min(size / width, size / height)
    new_w, new_h = int(round(width * scale)), int(round(height * scale))
    dw, dh = (size - new_w) / 2, (size - new_h) / 2
    left, top = int(round(dw - 0.1)), int(round(dh - 0.1))
    return Letterbox(scale, float(left), float(top), new_w, new_h, size)


def letterbox(image, size):
    """HxWx3 uint8 image -> (SxSx3 uint8 letterboxed image, Letterbox)."""
    import cv2  # local import: the geometry and the tests do not need OpenCV

    h, w = image.shape[:2]
    lb = letterbox_geometry(w, h, size)
    out = np.full((size, size, 3), PAD_VALUE, dtype=np.uint8)
    if (lb.new_w, lb.new_h) != (w, h):
        image = cv2.resize(image, (lb.new_w, lb.new_h), interpolation=cv2.INTER_LINEAR)
    x, y = int(lb.pad_x), int(lb.pad_y)
    out[y:y + lb.new_h, x:x + lb.new_w] = image
    return out, lb


def to_blob(image_sxs, dtype=np.float32):
    """SxSx3 uint8 RGB -> 1x3xSxS in [0, 1]."""
    blob = image_sxs.transpose(2, 0, 1)[np.newaxis].astype(np.float32) / 255.0
    return np.ascontiguousarray(blob, dtype=dtype)


def decode(output, score_min):
    """Ultralytics output (1, 4 + nc, N) -> (boxes xyxy, scores, class ids).

    Boxes are in pixels of the letterboxed input. One candidate per anchor, its
    best class, kept if its score >= score_min.
    """
    pred = np.asarray(output, dtype=np.float32)
    if pred.ndim == 3:
        pred = pred[0]
    pred = pred.T                                # (N, 4 + nc)
    cls_scores = pred[:, 4:]
    class_ids = cls_scores.argmax(axis=1)
    scores = cls_scores[np.arange(len(pred)), class_ids]
    keep = scores >= score_min
    cx, cy, w, h = pred[keep, 0], pred[keep, 1], pred[keep, 2], pred[keep, 3]
    boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], axis=1)
    return boxes.reshape(-1, 4), scores[keep], class_ids[keep]


def iou_one_to_many(box, boxes):
    x0 = np.maximum(box[0], boxes[:, 0])
    y0 = np.maximum(box[1], boxes[:, 1])
    x1 = np.minimum(box[2], boxes[:, 2])
    y1 = np.minimum(box[3], boxes[:, 3])
    inter = np.clip(x1 - x0, 0, None) * np.clip(y1 - y0, 0, None)
    area = (box[2] - box[0]) * (box[3] - box[1])
    areas = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    return inter / np.maximum(area + areas - inter, 1e-9)


def nms(boxes, scores, class_ids, iou_max, max_det=100):
    """Per-class greedy NMS. Returns the kept indices, best score first."""
    order = np.argsort(-scores, kind='stable')
    kept = []
    while order.size and len(kept) < max_det:
        i = order[0]
        kept.append(int(i))
        rest = order[1:]
        same = class_ids[rest] == class_ids[i]
        overlap = iou_one_to_many(boxes[i], boxes[rest]) > iou_max
        order = rest[~(same & overlap)]
    return np.array(kept, dtype=int)


def letterbox_to_image(boxes, lb, width, height):
    """Boxes in the letterboxed input -> boxes in the original image, clipped."""
    out = np.array(boxes, dtype=np.float64).reshape(-1, 4).copy()
    out[:, [0, 2]] = (out[:, [0, 2]] - lb.pad_x) / lb.scale
    out[:, [1, 3]] = (out[:, [1, 3]] - lb.pad_y) / lb.scale
    out[:, [0, 2]] = out[:, [0, 2]].clip(0, width)
    out[:, [1, 3]] = out[:, [1, 3]].clip(0, height)
    return out


def image_to_output(boxes, width, height, out_w, out_h, mode='stretch'):
    """Boxes in the camera image -> boxes in the published frame (out_w x out_h).

    'stretch' as the ground truth detector by default; 'letterbox' adds bands.
    """
    out = np.array(boxes, dtype=np.float64).reshape(-1, 4).copy()
    sx, sy = out_w / width, out_h / height
    ox = oy = 0.0
    if mode == 'letterbox':
        s = min(sx, sy)
        ox, oy = (out_w - width * s) / 2, (out_h - height * s) / 2
        sx = sy = s
    elif mode != 'stretch':
        raise ValueError(f"input_mode must be 'stretch' or 'letterbox', not {mode!r}")
    out[:, [0, 2]] = out[:, [0, 2]] * sx + ox
    out[:, [1, 3]] = out[:, [1, 3]] * sy + oy
    return out


def parse_class_map(labels, entries):
    """labels.txt names + ['src:dst', ...] -> list of published names per class id.

    A label without an entry keeps its own name.
    """
    mapping = {}
    for entry in entries:
        src, sep, dst = entry.partition(':')
        if not sep or not src.strip() or not dst.strip():
            raise ValueError(f"class_map entry {entry!r} must look like 'label:name'")
        mapping[src.strip()] = dst.strip()
    unknown = set(mapping) - set(labels)
    if unknown:
        raise ValueError(f'class_map names unknown labels: {sorted(unknown)} '
                         f'(labels.txt: {labels})')
    return [mapping.get(name, name) for name in labels]


def percentile(values, q):
    return float(np.percentile(np.asarray(values, dtype=np.float64), q)) if len(values) else 0.0


class RateLimiter:
    """Lets through at most max_rate_hz events per second (0 or less: all).

    Times are the image stamps (sim time in Gazebo), so the rate follows the
    simulation clock. A stamp going backwards (simulation reset) is let through.
    """

    def __init__(self, max_rate_hz):
        self.period = 1.0 / max_rate_hz if max_rate_hz > 0 else 0.0
        self.last = None

    def __call__(self, t):
        if self.period <= 0:
            return True
        # 1 % tolerance: a 30 Hz camera limited to 10 Hz keeps exactly 1 image in 3
        if self.last is None or t < self.last or t - self.last >= self.period * 0.99:
            self.last = t
            return True
        return False
