"""CPU inference for the exported single-class YOLO11n model."""

import cv2
import numpy as np
import onnxruntime as ort


class Yolo11:
    def __init__(self, model_path, threads, confidence, nms_iou):
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.session = ort.InferenceSession(
            str(model_path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        model_input, = self.session.get_inputs()
        _, _, self.height, self.width = model_input.shape
        self.input_name = model_input.name
        self.confidence = confidence
        self.nms_iou = nms_iou

    def detect(self, bgr):
        height, width = bgr.shape[:2]
        scale = min(self.width / width, self.height / height)
        resized_width, resized_height = round(width * scale), round(height * scale)
        left, top = (self.width - resized_width) // 2, (self.height - resized_height) // 2
        image = np.full((self.height, self.width, 3), 114, dtype=np.uint8)
        image[top:top + resized_height, left:left + resized_width] = cv2.resize(
            bgr, (resized_width, resized_height), interpolation=cv2.INTER_LINEAR
        )
        tensor = np.ascontiguousarray(image[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32)
        tensor /= 255.0
        output, = self.session.run(None, {self.input_name: tensor})
        if output.ndim != 3 or output.shape[:2] != (1, 5):
            raise ValueError(f"Expected single-class YOLO11 shape (1, 5, N), got {output.shape}")
        candidates = output[0].T
        candidates = candidates[np.isfinite(candidates).all(axis=1) & (candidates[:, 4] >= self.confidence)]
        if not len(candidates):
            return np.empty((0, 5), dtype=np.float32)

        centers = candidates[:, :2]
        sizes = candidates[:, 2:4]
        top_left = centers - sizes / 2
        indices = cv2.dnn.NMSBoxes(
            np.column_stack((top_left, sizes)).tolist(),
            candidates[:, 4].tolist(), self.confidence, self.nms_iou,
        )
        if not len(indices):
            return np.empty((0, 5), dtype=np.float32)
        indices = np.asarray(indices).ravel()
        xyxy = np.column_stack((top_left[indices], (top_left + sizes)[indices]))
        xyxy[:, 0::2] = ((xyxy[:, 0::2] - left) / scale).clip(0, width)
        xyxy[:, 1::2] = ((xyxy[:, 1::2] - top) / scale).clip(0, height)
        return np.column_stack((xyxy, candidates[indices, 4]))


def select_target_points(points, boxes, minimum):
    """Filter [x, y, z, u, v] by raw-image boxes and keep each point once."""
    if not len(points) or not len(boxes):
        return np.empty((0, 3), dtype=np.float32)
    valid = np.isfinite(points).all(axis=1)
    selected = np.zeros(len(points), dtype=bool)
    u, v = points[:, 3], points[:, 4]
    for left, top, right, bottom, _confidence in boxes:
        inside = valid & (left <= u) & (u < right) & (top <= v) & (v < bottom)
        if np.count_nonzero(inside) >= minimum:
            selected |= inside
    return points[selected, :3]
