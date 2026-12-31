"""YOLO litter detector node: camera in, /vision/target and friends out."""
import json
import os
import queue
import threading
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import requests
from std_msgs.msg import Float32, String
from ultralytics import YOLO

from trash_vision import (
    detection_filter, detection_logic, frame_grabber, ground_projection)


# Detector:
class TrashDetector(Node):
    """Detect litter in camera frames and publish the best target."""

    # Initialization:
    def __init__(self) -> None:
        """Declare parameters, load the model and start the workers."""
        # Initialization:
        super().__init__('detector')

        # Parameters:
        self.declare_parameters(
            # Namespace:
            namespace='',

            # Parameters:
            parameters=[
                # Model:
                (
                    'model_path',
                    '/home/christopherg/cleaning-robot/models/best_ncnn_model',
                ),

                # Camera:
                (
                    'camera_source',
                    'tcp://127.0.0.1:8888',
                ),

                # Confidence:
                ('confidence', 0.40),

                # Processing rate cap in Hz (frames are always the newest):
                ('process_rate_hz', 10.0),

                # Deadband:
                ('deadband', 0.12),

                # Mapping:
                (
                    'mapping_upload_url',
                    'http://192.168.0.102:5000/frame',
                ),

                # Mapping:
                ('mapping_enabled', False),

                # Interval:
                ('mapping_interval_seconds', 2.0),

                # Quality:
                ('mapping_jpeg_quality', 80),

                # GPT-4o fallback (key is read from OPENAI_API_KEY):
                ('gpt_fallback_enabled', False),
                ('gpt_fallback_interval_seconds', 5.0),
                ('gpt_fallback_low_confidence', 0.30),
                ('gpt_model', 'gpt-4o'),

                # Camera pose for ground projection (from CAD V16-18 per
                # STATE.md, not measured; TODO: Bryan to verify):
                ('camera_x_m', 0.248),
                ('camera_y_m', -0.1575),
                ('camera_height_m', 0.627),
                ('camera_pitch_deg', 35.0),
                ('camera_hfov_deg', 66.0),
                ('camera_vfov_deg', 41.0),

                # Detection filtering (item 20):
                ('confirm_frames', 3),
                ('confirm_window', 5),
                ('track_match_radius', 0.10),
                # Flat x1,y1,x2,y2 groups, normalized 0..1; a zero-area
                # group means none. TODO: Bryan to measure the bag hoop/arm.
                ('ignore_regions', [0.0, 0.0, 0.0, 0.0]),
            ],
        )

        # Variables (Assignment):
        # Path:
        model_path: str = str(
            self.get_parameter('model_path').value
        )

        # Camera:
        camera_source: str = str(
            self.get_parameter('camera_source').value
        )

        # Confidence:
        self.confidence: float = float(
            self.get_parameter('confidence').value
        )

        # Detection filter:
        self.detection_filter = detection_filter.DetectionFilter(
            min_confidence=self.confidence,
            confirm_frames=int(
                self.get_parameter('confirm_frames').value),
            window_frames=int(
                self.get_parameter('confirm_window').value),
            match_radius=float(
                self.get_parameter('track_match_radius').value),
            ignore_regions=detection_filter.parse_regions(
                self.get_parameter('ignore_regions').value),
        )

        # Processing rate:
        self.process_rate_hz: float = float(
            self.get_parameter('process_rate_hz').value
        )

        # Deadband:
        self.deadband: float = float(
            self.get_parameter('deadband').value
        )

        # Mapping:
        self.mapping_upload_url: str = str(
            self.get_parameter('mapping_upload_url').value
        )

        # Mapping:
        self.mapping_enabled: bool = bool(
            self.get_parameter('mapping_enabled').value
        )

        # Interval:
        self.mapping_interval_seconds: float = float(
            self.get_parameter(
                'mapping_interval_seconds'
            ).value
        )

        # Quality:
        self.mapping_jpeg_quality: int = int(
            self.get_parameter(
                'mapping_jpeg_quality'
            ).value
        )

        # GPT fallback:
        self.gpt_fallback_enabled: bool = bool(
            self.get_parameter('gpt_fallback_enabled').value
        )
        self.gpt_fallback_interval: float = float(
            self.get_parameter('gpt_fallback_interval_seconds').value
        )
        self.gpt_fallback_low_conf: float = float(
            self.get_parameter('gpt_fallback_low_confidence').value
        )
        self.gpt_model: str = str(self.get_parameter('gpt_model').value)
        self.camera = ground_projection.camera_from_degrees(
            *(float(self.get_parameter(n).value) for n in (
                'camera_x_m', 'camera_y_m', 'camera_height_m',
                'camera_pitch_deg', 'camera_hfov_deg', 'camera_vfov_deg')))
        self.gpt_last_call_time = -1e9
        self.gpt_busy = threading.Event()
        self.gpt_result = None
        self.gpt_result_time = 0.0
        self.gpt_lock = threading.Lock()
        if self.gpt_fallback_enabled and not os.environ.get(
                'OPENAI_API_KEY'):
            self.get_logger().warning(
                'gpt_fallback_enabled but OPENAI_API_KEY is not set; '
                'fallback disabled'
            )
            self.gpt_fallback_enabled = False

        # Publisher:
        self.target_publisher = self.create_publisher(
            # Message:
            String,

            # URL:
            '/vision/target',

            # Frequency:
            10,
        )

        # Measured processing rate:
        self.fps_publisher = self.create_publisher(
            Float32, '/vision/fps', 10
        )

        # Direction:
        self.direction_publisher = self.create_publisher(
            # Message:
            String,

            # URL:
            '/vision/direction',

            # Frequency:
            10,
        )

        # Logging:
        self.get_logger().info(
            f'Loading YOLO model: {model_path}'
        )

        # Variables (Assignment):
        # Model:
        self.model = YOLO(model_path)

        # Logger:
        self.get_logger().info(
            f'Opening camera source: {camera_source}'
        )

        # Camera (self.camera is the ground-projection pose):
        # Opens again by itself when the stream is late or breaks off:
        self.capture = frame_grabber.ReconnectingStream(
            lambda: cv2.VideoCapture(camera_source),
            on_event=lambda text: self.get_logger().warning(
                f'{text}: {camera_source}', throttle_duration_sec=10.0),
        )

        # Variables (Assignment):
        # Frame:
        self.frame_number = 0

        # Count:
        self.fps_frame_count = 0

        # Time:
        self.fps_start_time = time.monotonic()

        # Time:
        self.last_mapping_upload_time = 0.0

        # Queue:
        self.mapping_queue: queue.Queue = queue.Queue(maxsize=1)

        # Event:
        self.mapping_stop_event = threading.Event()

        # Thread:
        self.mapping_thread = threading.Thread(
            # Target:
            target=self.mapping_upload_worker,

            # Name:
            name='lingbot-frame-uploader',

            # Daemon:
            daemon=True,
        )

        # Thread:
        self.mapping_thread.start()

        # Newest-frame reader thread and processing-rate meter:
        self.grabber = frame_grabber.FrameGrabber(self.capture.read)
        self.grabber.start()
        self.rate_meter = frame_grabber.RateMeter(window_s=2.0)
        self.last_fps_publish = 0.0
        self.last_frame_seq = 0

        # Timer:
        self.timer = self.create_timer(
            # Period from process_rate_hz (clamped 0.5..60 Hz):
            frame_grabber.timer_period_s(self.process_rate_hz),

            # Function:
            self.process_frame,
        )

        # Logging:
        self.get_logger().info(
            'Trash detector node started'
        )

        # Mapping:
        if self.mapping_enabled:
            # Logging:
            self.get_logger().info(
                'LingBot frame uploading enabled: '
                f'{self.mapping_upload_url}'
            )
        else:
            # Logging:
            self.get_logger().info(
                'LingBot frame uploading disabled'
            )

    # Methods:
    def process_frame(self) -> None:
        """Process the newest camera frame and publish the result."""
        # Newest frame from the reader thread (None if no new one):
        taken = self.grabber.latest.take()

        # Validation:
        if taken is None:
            # Logger:
            self.get_logger().warning(
                # Message:
                'No new camera frame',

                # Throttle:
                throttle_duration_sec=2.0,
            )

            # Logic:
            return

        # Variables (Assignment):
        frame = taken[0]
        # Monotonic time at which this frame was read from the stream:
        self.frame_time = time.monotonic() - taken[2]

        # Frame:
        self.frame_number += 1

        # Count:
        self.fps_frame_count += 1

        # Queue:
        self.queue_mapping_frame(frame)

        # Height, Width:
        height, width = frame.shape[:2]

        # Results:
        results = self.model.predict(
            # Source:
            source=frame,

            # Size:
            imgsz=640,

            # Confidence:
            conf=self.confidence,

            # Verbose:
            verbose=False,
        )

        # Boxes:
        boxes = results[0].boxes

        # Fallback:
        num_boxes = 0 if boxes is None else len(boxes)
        best_conf = (
            float(boxes.conf.max()) if num_boxes else None
        )
        self.maybe_start_gpt_fallback(frame, num_boxes, best_conf)

        # Validation:
        if num_boxes == 0:
            # An empty frame counts as "not seen". Without this, single false
            # hits many frames apart add up to a confirmed target.
            self.detection_filter.update([])

            # GPT result (fresh only):
            gpt_target = self.take_gpt_target(width, height)
            if gpt_target is not None:
                self.publish_target(gpt_target, gpt_target['direction'])
                self.report_processing_rate(
                    direction=gpt_target['direction'],
                    confidence=gpt_target['confidence'],
                )
                return

            # Publish:
            self.publish_no_target()

            # Report:
            self.report_processing_rate()

            # Logic:
            return

        # Candidates (all boxes, normalized), filtered over frames:
        candidates = []
        all_xyxy = boxes.xyxy.cpu().numpy().tolist()
        all_conf = boxes.conf.cpu().numpy().tolist()
        for bx1, by1, bx2, by2, bconf in (
            (*xyxy, conf) for xyxy, conf in zip(all_xyxy, all_conf)
        ):
            floor_pt = ground_projection.floor_point_to_base(
                (bx1 + bx2) / 2.0 / width, by2 / height, self.camera)
            distance = (
                None if floor_pt is None
                else (floor_pt[0] ** 2 + floor_pt[1] ** 2) ** 0.5
            )
            candidates.append(detection_filter.Candidate(
                bx1 / width, by1 / height, bx2 / width, by2 / height,
                float(bconf), distance, (bx1, by1, bx2, by2, bconf),
            ))
        chosen = self.detection_filter.update(candidates)
        if chosen is None:
            self.publish_no_target()
            self.report_processing_rate()
            return

        # Coordinates:
        x1, y1, x2, y2, _ = chosen.payload

        # Confidence:
        confidence: float = float(chosen.confidence)

        # Calculations:
        center_x_pixels = (x1 + x2) / 2.0
        center_y_pixels = (y1 + y2) / 2.0

        center_x = center_x_pixels / width
        center_y = center_y_pixels / height

        floor_x = center_x_pixels / width
        floor_y = y2 / height

        horizontal_error = center_x - 0.5
        floor_xy = ground_projection.floor_point_to_base(
            floor_x, floor_y, self.camera)

        # Direction:
        direction = self.get_direction(horizontal_error)

        # Target:
        target = {
            # Detected:
            'detected': True,

            # Frame:
            'frame_number': self.frame_number,

            # Confidence:
            'confidence': round(confidence, 4),

            # Pixels:
            'bbox_pixels': {
                # X1:
                'x1': round(x1, 1),

                # Y1:
                'y1': round(y1, 1),

                # X2:
                'x2': round(x2, 1),

                # Y2:
                'y2': round(y2, 1),
            },

            # Center:
            'center_normalized': {
                # X:
                'x': round(center_x, 4),

                # Y:
                'y': round(center_y, 4),
            },

            # FLoor:
            'floor_point_normalized': {
                # X:
                'x': round(floor_x, 4),

                # Y:
                'y': round(floor_y, 4),
            },

            # Error:
            'horizontal_error': round(horizontal_error, 4),

            # Direction:
            'direction': direction,

            # Floor point in base_link metres (None above the horizon):
            'base_x': None if floor_xy is None else round(floor_xy[0], 4),
            'base_y': None if floor_xy is None else round(floor_xy[1], 4),

            # Age of the camera frame when this was published (s). The robot
            # has moved since: behavior looks up where it was back then.
            'frame_age_s': round(time.monotonic() - self.frame_time, 3),
        }

        # Target:
        self.publish_target(target, direction)

        # Rate:
        self.report_processing_rate(
            # Direction:
            direction=direction,

            # Confidence:
            confidence=confidence,
        )

    def get_direction(self, horizontal_error: float) -> str:
        """Map a horizontal error to a direction word."""
        return detection_logic.get_direction(
            horizontal_error, self.deadband
        )

    def maybe_start_gpt_fallback(self, frame, num_boxes, best_conf) -> None:
        """Start the GPT fallback thread when YOLO is unsure."""
        now = time.monotonic()
        if self.gpt_busy.is_set():
            return
        if not detection_logic.should_use_fallback(
                num_boxes, best_conf, now, self.gpt_last_call_time,
                self.gpt_fallback_enabled, self.gpt_fallback_interval,
                self.gpt_fallback_low_conf):
            return
        ok, jpeg = cv2.imencode('.jpg', frame)
        if not ok:
            return
        self.gpt_last_call_time = now
        self.gpt_busy.set()
        threading.Thread(
            target=self.gpt_worker, args=(jpeg.tobytes(),), daemon=True
        ).start()

    def gpt_worker(self, jpeg_bytes: bytes) -> None:
        """Ask the GPT fallback about one frame (runs in a thread)."""
        try:
            payload = detection_logic.build_gpt_payload(
                detection_logic.encode_jpeg_base64(jpeg_bytes),
                self.gpt_model,
            )
            response = requests.post(
                'https://api.openai.com/v1/chat/completions',
                headers={
                    'Authorization':
                        'Bearer ' + os.environ['OPENAI_API_KEY']},
                json=payload,
                timeout=20,
            )
            response.raise_for_status()
            text = response.json()['choices'][0]['message']['content']
            box = detection_logic.parse_gpt_response(text)
            with self.gpt_lock:
                self.gpt_result = box
                self.gpt_result_time = time.monotonic()
        except Exception as error:
            self.get_logger().warning(f'GPT fallback failed: {error}')
        finally:
            self.gpt_busy.clear()

    def take_gpt_target(self, width: int, height: int):
        """Return a recent GPT target scaled to the frame, or None."""
        # A GPT answer is only trusted for a short time after it arrives.
        with self.gpt_lock:
            box = self.gpt_result
            age = time.monotonic() - self.gpt_result_time
        if box is None or age > 2 * self.gpt_fallback_interval:
            return None
        return detection_logic.build_target(
            box['x1'] * width, box['y1'] * height,
            box['x2'] * width, box['y2'] * height,
            width, height, box['confidence'],
            self.frame_number, self.deadband, source='gpt4o',
            camera=self.camera,
        )

    def publish_target(self, target: dict, direction: str) -> None:
        """Publish a detected target as JSON on /vision/target."""
        # Variables (Assignment):
        # Message:
        target_message = String()

        # Data:
        target_message.data = json.dumps(target)

        # Publish:
        self.target_publisher.publish(target_message)

        # Message:
        direction_message = String()

        # > Data:
        direction_message.data = direction

        # Publish:
        self.direction_publisher.publish(direction_message)

    def publish_no_target(self) -> None:
        """Publish a no-target message."""
        # Variables (Assignment);
        # Message:
        target_message = String()

        # > Data:
        target_message.data = json.dumps(
            {
                # Detected:
                'detected': False,

                # Frame:
                'frame_number': self.frame_number,
            }
        )

        # Publish:
        self.target_publisher.publish(target_message)

        # Message:
        direction_message = String()

        # > Data:
        direction_message.data = 'NO_TARGET'

        # Publish:
        self.direction_publisher.publish(direction_message)

    def report_processing_rate(
        self,

        # Direction:
        direction: str | None = None,

        # Confidence:
        confidence: float | None = None,
    ) -> None:
        """Log the processing rate and current target."""
        # Variables (Assignment):
        # Time:
        current_time = time.monotonic()

        # Measured rate over a sliding window, published about once a second:
        self.rate_meter.tick(current_time)
        if current_time - self.last_fps_publish >= 1.0:
            self.last_fps_publish = current_time
            fps_message = Float32()
            fps_message.data = float(self.rate_meter.rate(current_time))
            self.fps_publisher.publish(fps_message)

        # Validation:
        if self.fps_frame_count < 30:
            return

        # Elapsed:
        elapsed_time = (
            current_time - self.fps_start_time
        )

        # Validation:
        if elapsed_time <= 0:
            return

        # Rate:
        processing_rate = (
            self.fps_frame_count / elapsed_time
        )

        # Message:
        message = (
            f'processing_rate={processing_rate:.1f} FPS'
        )

        # Direction:
        if direction is not None:
            # Message:
            message += f' target={direction}'

        # Confidence:
        if confidence is not None:
            # Message:
            message += (
                f' confidence={confidence:.2f}'
            )

        # Logging:
        self.get_logger().info(message)

        # Count:
        self.fps_frame_count = 0

        # Time:
        self.fps_start_time = current_time

    def queue_mapping_frame(self, frame) -> None:
        """Queue a frame for mapping upload."""
        # Validation:
        if not self.mapping_enabled:
            return

        # Variables (Assignment):
        # Time:
        current_time = time.monotonic()

        # Elapsed:
        elapsed_time = (
            current_time
            - self.last_mapping_upload_time
        )

        # Validation:
        if (
            elapsed_time
            < self.mapping_interval_seconds
        ):
            return

        # Upload:
        self.last_mapping_upload_time = current_time

        # Frame:
        frame_copy = frame.copy()

        # Item:
        queued_item = (self.frame_number, time.time(), frame_copy)

        # Logic:
        try:
            # Queue:
            self.mapping_queue.put_nowait(
                queued_item
            )

            # Logic:
            return
        except queue.Full:
            pass

        # Logic:
        try:
            # Queue:
            self.mapping_queue.get_nowait()

            # Task:
            self.mapping_queue.task_done()
        except queue.Empty:
            pass

        # Logic:
        try:
            # Queue:
            self.mapping_queue.put_nowait(
                queued_item
            )
        except queue.Full:
            # Logging:
            self.get_logger().warning(
                # Mapping Queue:
                'Mapping queue remained full; '

                # Frame:
                'dropping frame',

                # Throttle:
                throttle_duration_sec=5.0,
            )

    def mapping_upload_worker(self) -> None:
        """Upload queued mapping frames (runs in a thread)."""
        # Variables (Assignment):
        # Session:
        session = requests.Session()

        # Logic:
        while not self.mapping_stop_event.is_set():
            try:
                # Variables (Assignment):
                # Unpacking:
                (
                    frame_number,
                    timestamp,
                    frame,
                ) = self.mapping_queue.get(
                    timeout=0.5
                )
            except queue.Empty:
                continue

            # Logic:
            try:
                # Variables (Assignment):
                # Success, Frame:
                encode_success, encoded_frame = (
                    cv2.imencode(
                        # Format:
                        '.jpg',

                        # Frame:
                        frame,
                        [
                            # JPG:
                            cv2.IMWRITE_JPEG_QUALITY,

                            # Quality:
                            self.mapping_jpeg_quality,
                        ],
                    )
                )

                # Validation:
                if not encode_success:
                    # Logging:
                    self.get_logger().warning(
                        'Could not encode mapping frame'
                    )

                    # Logic:
                    continue

                # Timestamp:
                timestamp_ms: int = int(
                    timestamp * 1000
                )

                # Filename:
                filename: str = (
                    f'frame_{timestamp_ms}_'
                    f'{frame_number:08d}.jpg'
                )

                # Response:
                response = session.post(
                    # URL:
                    self.mapping_upload_url,

                    # Files:
                    files={
                        # Frame:
                        'frame': (
                            # File:
                            filename,

                            # Bytes:
                            encoded_frame.tobytes(),

                            # Format:
                            'image/jpeg',
                        )
                    },

                    # Data:
                    data={
                        # Filename:
                        'filename': filename,

                        # Number:
                        'frame_number': str(
                            frame_number
                        ),

                        # Timestamp:
                        'timestamp': str(timestamp),
                    },

                    # Timeout:
                    timeout=(2.0, 10.0),
                )

                # Status:
                response.raise_for_status()

                # Logger:
                self.get_logger().info(
                    f'Uploaded mapping frame: '
                    f'{filename}'
                )

            except requests.RequestException as error:
                # LOgging:
                self.get_logger().warning(
                    'Mapping upload failed: '
                    f'{error}',
                    throttle_duration_sec=5.0,
                )

            except Exception as error:
                # Logging:
                self.get_logger().error(
                    'Unexpected mapping uploader '
                    f'error: {error}'
                )

            finally:
                # Task:
                self.mapping_queue.task_done()

        # Session:
        session.close()

    def destroy_node(self) -> None:
        """Stop workers and destroy the node."""
        # Logger:
        self.get_logger().info(
            'Shutting down trash detector'
        )

        # Mapping:
        self.mapping_stop_event.set()

        # Threading:
        if self.mapping_thread.is_alive():
            self.mapping_thread.join(
                timeout=2.0
            )

        # Camera:
        self.grabber.stop()
        self.capture.release()

        # Node:
        super().destroy_node()


def main(arguments=None) -> None:
    """Run the detector node."""
    # Initialization:
    rclpy.init(args=arguments)

    # Variables (Assignment):
    # Node:
    node = None

    # Logic:
    try:
        # Variables (Assignment):
        # Node:
        node = TrashDetector()

        # Spin:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        # Validation:
        if node is not None:
            node.get_logger().fatal(
                f'Fatal node error: {error}'
            )
        else:
            print(
                f'Failed to initialize node: {error}'
            )

        raise
    finally:
        # Destruction:
        if node is not None:
            node.destroy_node()

        # Shutdown:
        if rclpy.ok():
            rclpy.try_shutdown()


# Node:
if __name__ == '__main__':
    main()
