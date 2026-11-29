"""OpenCV vision node for detecting a black line on a white surface."""

from dataclasses import dataclass
from typing import Optional

import cv2
from cv_bridge import CvBridge
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64


@dataclass(frozen=True)
class LineDetectionResult:
    """Structured output from single-frame line detection."""

    detected: bool
    normalized_error: float
    centroid_x: Optional[int]
    centroid_y: Optional[int]
    contour_area: float
    debug_bgr: np.ndarray


def detect_line_in_frame(
    frame_bgr: np.ndarray,
    roi_top_ratio: float = 0.50,
    roi_bottom_ratio: float = 0.92,
    dark_threshold: int = 95,
    min_contour_area: float = 250.0,
    draw_debug: bool = True,
) -> LineDetectionResult:
    """Detect the darkest track contour inside a lower-frame ROI and compute lateral error.

    Error convention:
        normalized_error = (cx - width / 2) / (width / 2) in [-1.0, +1.0].
        Negative means the line is left of center (steer left / +angular.z);
        positive means the line is right of center (steer right / -angular.z).
    """
    height, width = frame_bgr.shape[:2]
    y_top = int(np.clip(round(height * roi_top_ratio), 0, height - 2))
    y_bot = int(np.clip(round(height * roi_bottom_ratio), y_top + 1, height))

    roi_bgr = frame_bgr[y_top:y_bot, :]
    gray = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)

    _, mask = cv2.threshold(blurred, int(dark_threshold), 255, cv2.THRESH_BINARY_INV)
    kernel = np.ones((3, 3), dtype=np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best_contour = None
    best_area = 0.0
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if area >= min_contour_area and area > best_area:
            best_area = area
            best_contour = contour

    detected = False
    norm_err = 0.0
    cx_full: Optional[int] = None
    cy_full: Optional[int] = None

    if best_contour is not None:
        moments = cv2.moments(best_contour)
        if moments['m00'] > 1e-6:
            cx_roi = int(round(moments['m10'] / moments['m00']))
            cy_roi = int(round(moments['m01'] / moments['m00']))
            cx_full = cx_roi
            cy_full = y_top + cy_roi
            half_w = width / 2.0
            norm_err = float(np.clip((cx_full - half_w) / half_w, -1.0, 1.0))
            detected = True

    debug_bgr = frame_bgr.copy() if draw_debug else frame_bgr
    if draw_debug:
        _annotate_debug_image(
            debug_bgr,
            y_top=y_top,
            y_bot=y_bot,
            detected=detected,
            norm_err=norm_err,
            cx_full=cx_full,
            cy_full=cy_full,
            best_contour=best_contour,
            best_area=best_area,
        )

    return LineDetectionResult(
        detected=detected,
        normalized_error=norm_err,
        centroid_x=cx_full,
        centroid_y=cy_full,
        contour_area=best_area,
        debug_bgr=debug_bgr,
    )


def _annotate_debug_image(
    canvas: np.ndarray,
    y_top: int,
    y_bot: int,
    detected: bool,
    norm_err: float,
    cx_full: Optional[int],
    cy_full: Optional[int],
    best_contour: Optional[np.ndarray],
    best_area: float,
) -> None:
    """Draw ROI box, detected contour, centroid error vector, and status banner in-place."""
    _, width = canvas.shape[:2]
    center_x = width // 2

    roi_color = (40, 200, 60) if detected else (40, 60, 230)
    cv2.rectangle(canvas, (2, y_top), (width - 3, y_bot - 1), roi_color, 2)
    cv2.line(canvas, (center_x, y_top), (center_x, y_bot - 1), (0, 210, 255), 1)

    if detected and best_contour is not None and cx_full is not None and cy_full is not None:
        shifted = best_contour + np.array([[[0, y_top]]], dtype=best_contour.dtype)
        cv2.drawContours(canvas, [shifted], -1, (0, 230, 120), 2)
        cv2.arrowedLine(canvas, (center_x, cy_full), (cx_full, cy_full), (0, 140, 255), 2, tipLength=0.25)
        cv2.drawMarker(canvas, (cx_full, cy_full), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
        status = f'LINE: OK  err={norm_err:+.3f}  area={int(best_area)}'
        banner_color = (25, 130, 45)
    else:
        status = 'LINE: LOST (GAP / OFF-TRACK)'
        banner_color = (30, 30, 190)

    cv2.rectangle(canvas, (0, 0), (width, 26), banner_color, -1)
    cv2.putText(
        canvas,
        status,
        (8, 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )


class LineDetectorNode(Node):
    """ROS 2 node converting /camera/image_raw frames into /line_error and debug overlays."""

    def __init__(self) -> None:
        super().__init__('line_detector_node')
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('roi_top_ratio', 0.50)
        self.declare_parameter('roi_bottom_ratio', 0.92)
        self.declare_parameter('dark_threshold', 95)
        self.declare_parameter('min_contour_area', 250.0)
        self.declare_parameter('publish_debug_image', True)

        self._read_parameters()
        self.add_on_set_parameters_callback(self._on_parameters_changed)

        self._bridge = CvBridge()
        self._error_pub = self.create_publisher(Float64, '/line_error', 10)
        self._detected_pub = self.create_publisher(Bool, '/line_detected', 10)
        self._debug_pub = self.create_publisher(Image, '/line_detector/debug_image', 10)

        camera_topic = str(self.get_parameter('camera_topic').value)
        self._sub = self.create_subscription(Image, camera_topic, self._image_callback, 10)
        self.get_logger().info(
            f'line_detector_node listening on {camera_topic} '
            f'(ROI={self._roi_top:.2f}..{self._roi_bot:.2f}, thresh={self._dark_thresh})'
        )

    def _read_parameters(self) -> None:
        self._roi_top = float(self.get_parameter('roi_top_ratio').value)
        self._roi_bot = float(self.get_parameter('roi_bottom_ratio').value)
        self._dark_thresh = int(self.get_parameter('dark_threshold').value)
        self._min_area = float(self.get_parameter('min_contour_area').value)
        self._pub_debug = bool(self.get_parameter('publish_debug_image').value)

    def _on_parameters_changed(self, params) -> SetParametersResult:
        for param in params:
            if param.name == 'roi_top_ratio':
                self._roi_top = float(param.value)
            elif param.name == 'roi_bottom_ratio':
                self._roi_bot = float(param.value)
            elif param.name == 'dark_threshold':
                self._dark_thresh = int(param.value)
            elif param.name == 'min_contour_area':
                self._min_area = float(param.value)
            elif param.name == 'publish_debug_image':
                self._pub_debug = bool(param.value)
        return SetParametersResult(successful=True)

    def _image_callback(self, msg: Image) -> None:
        try:
            frame_bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'cv_bridge conversion failed: {exc}')
            return

        result = detect_line_in_frame(
            frame_bgr=frame_bgr,
            roi_top_ratio=self._roi_top,
            roi_bottom_ratio=self._roi_bot,
            dark_threshold=self._dark_thresh,
            min_contour_area=self._min_area,
            draw_debug=self._pub_debug,
        )

        err_msg = Float64()
        err_msg.data = result.normalized_error
        self._error_pub.publish(err_msg)

        det_msg = Bool()
        det_msg.data = result.detected
        self._detected_pub.publish(det_msg)

        if self._pub_debug:
            debug_msg = self._bridge.cv2_to_imgmsg(result.debug_bgr, encoding='bgr8')
            debug_msg.header = msg.header
            self._debug_pub.publish(debug_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LineDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
