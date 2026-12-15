"""ONNX traffic sign detector: /camera/image_raw -> /traffic/detections.

Loads models/<release>/<precision>.onnx (trafficbot-model, Ultralytics YOLO) with
onnxruntime and publishes, for each camera image, a vision_msgs/Detection2DArray
in the format of the ground truth detector (docs/BEHAVIOR_TREE.md):

  - one Detection2D per sign, header copied from the image;
  - class in results[0].hypothesis.class_id, with the decision's French names
    (class_map), score in results[0].hypothesis.score;
  - box in pixels of the detector input frame seen by the decision: the camera
    image stretched to input_width x input_height (320 x 320), as
    ground_truth_detector.py with input_mode 'stretch';
  - Detection2D.id = model label (English), for debugging.

Pre/post-processing (letterbox, decode, NMS, frame changes) lives in yolo.py.
"""

import os
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from trafficbot_detection import yolo

DEFAULT_CLASS_MAP = [
    'stop:stop',
    'no_entry:sens_interdit',
    'no_turn_right:interdit_droite',
    'no_turn_left:interdit_gauche',
    'red_light:feu_rouge',
    'green_light:feu_vert',
]
COLORS = {  # RGB, for the annotated image
    'stop': (255, 0, 0), 'sens_interdit': (255, 128, 0), 'interdit_gauche': (0, 128, 255),
    'interdit_droite': (128, 0, 255), 'feu_rouge': (255, 0, 128), 'feu_vert': (0, 200, 0),
}


def find_models_dir(start):
    """First models/ directory holding labels.txt, going up from start."""
    for parent in [start, *start.parents]:
        candidate = parent / 'models'
        if (candidate / 'labels.txt').is_file():
            return candidate
    return None


def resolve_models_dir(param):
    if param:
        path = Path(os.path.expanduser(param))
        if not (path / 'labels.txt').is_file():
            raise RuntimeError(f'models_dir={path}: no labels.txt there')
        return path
    # with colcon build --symlink-install, the module is a symlink to the
    # repository: its real path leads to trafficBot/models
    found = find_models_dir(Path(__file__).resolve().parent)
    if found is None:
        raise RuntimeError(
            'models/labels.txt not found above ' + str(Path(__file__).resolve()) +
            ': build with colcon build --symlink-install from the trafficBot repository, '
            'or set the models_dir parameter (e.g. -p models_dir:=~/trafficBot/models)')
    return found


class DetectionNode(Node):

    def __init__(self):
        super().__init__('detection_node')
        p = self.declare_parameter
        p('release', 'v1_yolo11n_320')
        p('precision', 'fp32')                  # fp32 | fp16 | int8
        p('models_dir', '')                     # '' : search upward from this file
        p('score_min', 0.25)
        p('iou', 0.45)
        p('max_det', 20)
        p('providers', ['CPUExecutionProvider'])
        # onnxruntime: by default it uses every core and its threads spin-wait between
        # images (~450 % CPU for a 25 Hz camera), which starves Gazebo, the corridor
        # follower and the decision in simulation. 2 threads without spinning: same
        # latency, ~110 % CPU.
        p('threads', 2)                         # intra-op threads, 0 = onnxruntime default
        p('spin_wait', False)                   # let idle threads spin (lower latency, more CPU)
        p('class_map', DEFAULT_CLASS_MAP)       # 'label:published name'
        # published frame: as the ground truth detector (ground_truth_detector.py)
        p('input_width', 320)
        p('input_height', 320)
        p('input_mode', 'stretch')
        # the decision needs a few detections per second (3 consecutive frames to
        # confirm a sign): no need to run the model on every camera image
        p('max_rate_hz', 10.0)                  # 0 = every image
        p('image_topic', '/camera/image_raw')
        p('detections_topic', '/traffic/detections')
        p('publish_image', False)               # /traffic/detections/image with the boxes
        p('stats_every', 100)                   # frames between two latency logs, 0 = never

        prm = self.prm
        models_dir = resolve_models_dir(prm('models_dir'))
        model_path = models_dir / prm('release') / f"{prm('precision')}.onnx"
        if not model_path.is_file():
            raise RuntimeError(f'model not found: {model_path}')
        if model_path.stat().st_size < 1024:
            raise RuntimeError(f'{model_path} is a Git LFS pointer: run git lfs pull')
        labels = [line.strip() for line in (models_dir / 'labels.txt').read_text().splitlines()
                  if line.strip()]
        self.labels = labels
        self.names = yolo.parse_class_map(labels, prm('class_map'))

        import onnxruntime as ort   # after the checks above, for clearer errors
        options = ort.SessionOptions()
        if prm('threads') > 0:
            options.intra_op_num_threads = prm('threads')
        options.inter_op_num_threads = 1
        options.add_session_config_entry('session.intra_op.allow_spinning',
                                         '1' if prm('spin_wait') else '0')
        self.session = ort.InferenceSession(str(model_path), sess_options=options,
                                            providers=list(prm('providers')))
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        self.input_dtype = np.float16 if inp.type == 'tensor(float16)' else np.float32
        self.imgsz = int(inp.shape[2]) if isinstance(inp.shape[2], int) else 320
        out_shape = self.session.get_outputs()[0].shape
        if isinstance(out_shape[1], int) and out_shape[1] != 4 + len(labels):
            raise RuntimeError(f'model output {out_shape} does not match the {len(labels)} '
                               'classes of labels.txt')

        from cv_bridge import CvBridge
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Detection2DArray, prm('detections_topic'), 10)
        self.pub_image = None
        if prm('publish_image'):
            self.pub_image = self.create_publisher(
                Image, prm('detections_topic') + '/image', 5)   # reliable: rqt_image_view, RViz
        # best effort, depth 1: if inference is
        # slower than the camera, old images are dropped instead of queued
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, prm('image_topic'), self.on_image, qos)

        self.limiter = yolo.RateLimiter(prm('max_rate_hz'))
        self.times = {'pre': [], 'infer': [], 'post': [], 'total': []}
        self.frames = 0
        self.get_logger().info(
            f'detector ready: {model_path} ({self.session.get_providers()[0]}, '
            f'input {self.imgsz}x{self.imgsz} {inp.type}), classes {self.names}')

    def prm(self, name):
        return self.get_parameter(name).value

    def on_image(self, msg):
        if not self.limiter(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9):
            return
        t0 = time.perf_counter()
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        h, w = image.shape[:2]
        sxs, lb = yolo.letterbox(image, self.imgsz)
        blob = yolo.to_blob(sxs, self.input_dtype)
        t1 = time.perf_counter()
        output = self.session.run(None, {self.input_name: blob})[0]
        t2 = time.perf_counter()
        boxes, scores, cls = yolo.decode(output, self.prm('score_min'))
        kept = yolo.nms(boxes, scores, cls, self.prm('iou'), self.prm('max_det'))
        boxes, scores, cls = boxes[kept], scores[kept], cls[kept]
        in_image = yolo.letterbox_to_image(boxes, lb, w, h)
        published = yolo.image_to_output(in_image, w, h, self.prm('input_width'),
                                         self.prm('input_height'), self.prm('input_mode'))

        out = Detection2DArray()
        out.header = msg.header
        for box, score, c in zip(published, scores, cls):
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            det = Detection2D()
            det.header = msg.header
            det.id = self.label(c, english=True)
            det.bbox.center.position.x = float(box[0] + box[2]) / 2
            det.bbox.center.position.y = float(box[1] + box[3]) / 2
            det.bbox.size_x = float(box[2] - box[0])
            det.bbox.size_y = float(box[3] - box[1])
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = self.label(c)
            hyp.hypothesis.score = float(score)
            det.results.append(hyp)
            out.detections.append(det)
        self.pub.publish(out)
        t3 = time.perf_counter()

        if self.pub_image is not None:
            self.publish_annotated(msg, image, in_image, scores, cls)
        self.record(t0, t1, t2, t3)

    def label(self, class_id, english=False):
        names = self.labels if english else self.names
        c = int(class_id)
        return names[c] if c < len(names) else str(c)

    def publish_annotated(self, msg, image, boxes, scores, cls):
        import cv2
        img = image.copy()
        for box, score, c in zip(boxes, scores, cls):
            name = self.label(c)
            color = COLORS.get(name, (255, 255, 0))
            x0, y0, x1, y1 = (int(round(v)) for v in box)
            cv2.rectangle(img, (x0, y0), (x1, y1), color, 2)
            cv2.putText(img, f'{name} {score:.2f}', (x0, max(y0 - 4, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)
        out = self.bridge.cv2_to_imgmsg(img, encoding='rgb8')
        out.header = msg.header
        self.pub_image.publish(out)

    def record(self, t0, t1, t2, t3):
        for key, dt in (('pre', t1 - t0), ('infer', t2 - t1), ('post', t3 - t2),
                        ('total', t3 - t0)):
            self.times[key].append(dt * 1000)
        self.frames += 1
        every = self.prm('stats_every')
        if every > 0 and self.frames % every == 0:
            stats = ', '.join(f'{k} {np.mean(v):.1f}/{yolo.percentile(v, 95):.1f}'
                              for k, v in self.times.items())
            self.get_logger().info(f'{every} frames, ms mean/p95: {stats}')
            self.times = {k: [] for k in self.times}


def main():
    rclpy.init()
    try:
        node = DetectionNode()
    except RuntimeError as e:
        rclpy.logging.get_logger('detection_node').fatal(str(e))
        rclpy.try_shutdown()
        raise SystemExit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
