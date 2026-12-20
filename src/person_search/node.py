"""Live ROS 2 perception adapter; refuses missing capture-time map transforms.

Run with the ROS environment sourced and prepend ``src`` to PYTHONPATH.
Publishes detections and registered observations only; cannot arm or fly.
"""
from copy import copy
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from aspire_camera.rgbd_alignment import camera_uses_full_resolution, stamp_ns
from aspire_interfaces import topics
from aspire_interfaces.envelope import MASK_DETECTORS
from .detector_spec import DetectorSpec
from .segmentation import person_mask_packet


@dataclass
class RgbReceipt:
    received_wall_s: float
    processing_started: bool = False
    first_semantic_latency_wall_s: float | None = None

    def publication_timing(self):
        if self.first_semantic_latency_wall_s is None:
            self.first_semantic_latency_wall_s = time.monotonic() - self.received_wall_s
        return dict(
            received_wall_s=self.received_wall_s,
            first_semantic_latency_wall_s=self.first_semantic_latency_wall_s,
        )


def enqueue_rgb(node, ns, image):
    """Called under the input lock, once per accepted RGB stamp."""
    queue = node.queues["rgb"]
    queue[ns] = image
    node.rgb_receipts[ns] = RgbReceipt(time.monotonic())
    if len(queue) > node.input_queue_limit:
        oldest = min(queue)
        del queue[oldest]
        if not node.rgb_receipts.pop(oldest).processing_started:
            node.rgb_ingest_dropped_total += 1


def claim_rgb(node, ns, image):
    """Claim the same buffered image under the input lock before processing it."""
    if node.queues["rgb"].get(ns) is not image:
        raise ValueError("RGB capture replaced or evicted before inference")
    receipt = node.rgb_receipts[ns]
    receipt.processing_started = True
    return receipt


def matrix(transform):
    t = transform.translation
    q = transform.rotation
    xyzw = np.array([q.x, q.y, q.z, q.w])
    xyz = np.array([t.x, t.y, t.z])
    if not np.isclose(np.linalg.norm(xyzw), 1, atol=1e-5) or not np.isfinite(xyz).all():
        raise ValueError("Invalid map TF")
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    result[:3, 3] = xyz
    return result


def rgb_pixels(rgb):
    if rgb.encoding not in ("rgb8", "bgr8"):
        raise ValueError("Expected rgb8 or bgr8")
    data = bytes(rgb.data) if isinstance(rgb.data, list) else rgb.data
    pixels = np.ndarray((rgb.height, rgb.width, 3), np.uint8, data, strides=(rgb.step, 3, 1))
    if rgb.encoding == "bgr8":
        pixels = pixels[:, :, ::-1]
    return pixels.copy()


def capture_age_valid(stamp_ns, now_ns, max_age):
    return max_age <= 0 or -50_000_000 <= now_ns - stamp_ns <= max_age * 1e9


def newest_bracketed_capture(stamps, history, now_ns, max_age):
    fresh = (ns for ns in stamps if capture_age_valid(ns, now_ns, max_age))
    if history is None:
        return max(fresh, default=None)
    return next((ns for ns in sorted(fresh, reverse=True) if history.brackets(ns * 1e-9)), None)


def confirmation_options(mode, old_active_confirmation=False, active_review=False):
    """Only registry and decoupled presence modes are supported."""
    if mode not in ("", "decoupled", "registry"):
        raise ValueError("Unknown confirmation_mode")
    return (mode or "registry"), False, False


def _create_detector(backend, weights, manifest):
    if backend == "yolo11n-seg":
        from .yolo import YoloPersonDetector

        options = {"preserve_mask_candidates": True}
        if manifest:
            spec = DetectorSpec.load(manifest)
            if spec.purpose != "person":
                raise ValueError("Human pipeline requires a person manifest")
            options["spec"] = spec
        return YoloPersonDetector(weights, **options)
    if backend == "rfdetr-seg-nano":
        from .rfdetr import RFDETRPersonDetector

        return RFDETRPersonDetector(weights)
    raise ValueError(f"Unknown detector_backend: {backend}")


def _make_node_class():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Float64MultiArray, String
    from tf2_ros import Buffer, TransformException, TransformListener
    from visualization_msgs.msg import MarkerArray

    from aspire_camera.poses import PoseHistory
    from .bearing import bearing_packet
    from .presence import LocalizationConfig, PresenceBearings, PresenceConfig, PresenceTracker
    from .presence_adapter import (
        capture_world,
        process_presence,
        select_presence_capture,
        snapshot_inputs,
    )
    from .registry_evidence import RegistryEvidence
    from .static_hypothesis import VisibilityConfig

    class PersonSearchNode(Node):
        def __init__(self):
            super().__init__("person_search")
            if not self.has_parameter("use_sim_time"):
                self.declare_parameter("use_sim_time", True)

            self.queues = {k: {} for k in ("rgb", "depth", "ri", "di")}
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.rgb_receipts = {}
            self.last_semantic_receipt = (None, None)
            self.rgb_received_total = 0
            self.rgb_consumed_total = 0
            self.process_calls = 0
            self.latest_rgb_received_ns = -1
            self.last_rgb_consumed_ns = -1
            self.callback_started_wall = None
            self.callback_started_ns = None
            self.previous_callback_wall_gap = None
            self.previous_callback_sim_gap = None
            self.last_callback_wall_s = None
            self.input_lock = threading.RLock()

            self.require_pose = self.declare_parameter("require_estimated_pose", False).value
            self.pose_history = PoseHistory()
            if self.require_pose:
                # Keep odometry arriving during inference; bracket tolerance stays 40 ms.
                odom_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.create_subscription(Odometry, "/drone_0/estimated_odometry", self.odom, odom_qos)

            old_confirmation = self.declare_parameter("active_confirmation", False).value
            mode = self.declare_parameter("confirmation_mode", "").value
            review = self.declare_parameter("active_review", False).value
            self.confirmation_mode, self.active_review, self.require_request_status = (
                confirmation_options(mode, old_confirmation, review)
            )
            self.registry_mode = self.confirmation_mode == "registry"
            self.review_depth_continuity = (
                self.registry_mode and os.environ.get("ASPIRE_REVIEW_SOURCE_RETENTION") == "1"
            )
            self.decoupled = True
            self.active_confirmation = False
            if review:
                self.get_logger().warning("Legacy XYZ review is disabled for " + self.confirmation_mode)

            self.execution = {}
            exec_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(
                String,
                topics.view_execution(0),
                lambda msg: setattr(self, "execution", json.loads(msg.data)),
                exec_qos,
            )

            self.backend = self.declare_parameter("detector_backend", "rfdetr-seg-nano").value
            if self.backend not in MASK_DETECTORS:
                raise ValueError("Unsupported detector_backend: " + self.backend)
            weights = self.declare_parameter("segmentation_weights", "").value
            manifest = self.declare_parameter("detector_manifest", "").value
            self.detector = _create_detector(self.backend, weights, manifest)

            self.semantic_cache = {}
            self.last_semantic_ns = -1
            self.inference_rgb_ns = None
            self.max_age = self.declare_parameter("max_frame_age_s", 1.5).value
            self.rgbd_registration_mode = self.declare_parameter("rgbd_registration_mode", "strict").value
            self.rgbd_image_mode = self.declare_parameter("rgbd_image_mode", "rectified").value
            self.rgbd_max_skew_s = self.declare_parameter("rgbd_max_skew_s", 0.0).value
            self.rgbd_static_scene = self.declare_parameter("rgbd_static_scene", False).value
            self._validate_registration_params()

            self.evidence_dir = None
            self.evidence_log = None
            self._init_evidence_dir(self.declare_parameter("evidence_dir", "").value)

            self.bearing_pub = self.create_publisher(Float64MultiArray, topics.BEARING_EVIDENCE, 30)
            self.bearing_output = self.create_publisher(String, "/search/bearings", 30)
            self.diagnostic_output = self.create_publisher(String, "/search/perception_timing", 10)
            self.presence_events = self.create_publisher(String, "/search/presence_events", 30)
            self.output = self.create_publisher(String, "/search/tracks", 10)
            self.markers = self.create_publisher(MarkerArray, "/search/targets", 10)
            self.mask_output = self.create_publisher(String, topics.PERSON_MASKS, 10)
            self.semantic_output = self.create_publisher(String, "/search/semantic_candidates", 10)
            self.annotated_output = self.create_publisher(Image, "/search/detection_image", 2)

            visual = PresenceConfig(**{
                name: self.declare_parameter("presence_" + name, value).value
                for name, value in asdict(PresenceConfig()).items()
            })
            localization = LocalizationConfig(**{
                name: self.declare_parameter("localization_" + name, value).value
                for name, value in asdict(LocalizationConfig()).items()
            })
            self.tracker = PresenceTracker(visual, localization)
            self.bearings = PresenceBearings(self.tracker)

            self.trace_detector = None
            self.trace_pipeline = None
            if self.registry_mode:
                self._init_registry(VisibilityConfig)

            self.last_ns = -1
            self.processed = 0
            self.rejected = 0
            self.rgb_skipped_total = 0
            self.rgb_ingest_dropped_total = 0

            for key, kind, stream, channel in (
                ("rgb", Image, "rgb", "image"),
                ("depth", Image, "depth", "image"),
                ("ri", CameraInfo, "rgb", "camera_info"),
                ("di", CameraInfo, "depth", "camera_info"),
            ):
                topic = topics.camera_topic(0, stream, channel)
                self.create_subscription(
                    kind,
                    topic,
                    lambda msg, k=key: self.receive(k, msg),
                    qos_profile_sensor_data,
                )

            self.input_event = threading.Event()
            self.worker_stop = threading.Event()
            period = self.declare_parameter("min_rgb_period_s", 0.2).value
            self.input_queue_limit = self.declare_parameter("input_queue_limit", 40).value
            if not np.isfinite(period * 1e9) or period < 0:
                self.get_logger().warning("Invalid RGB sampling period, using the default")
                period = 0.2
            if self.input_queue_limit < 2:
                self.get_logger().warning("Input queue needs at least two samples, using the default")
                self.input_queue_limit = 40
            self.worker = None
            self._pending_work = None
            self.expiry_requested = False
            self.min_rgb_period_ns = round(period * 1e9)
            self.create_timer(0.2, self.wake_process)

        def _validate_registration_params(self):
            if self.rgbd_registration_mode not in ("strict", "reproject"):
                raise ValueError("Invalid RGB-D registration mode")
            if self.rgbd_registration_mode != "reproject":
                return
            if self.rgbd_image_mode not in ("rectified", "raw_pinhole"):
                raise ValueError("Invalid RGB-D image mode for reprojection")
            if not np.isfinite(self.rgbd_max_skew_s) or not 0 <= self.rgbd_max_skew_s <= 0.05:
                self.get_logger().warning(
                    "Invalid RGB-D skew bound, using same-time registration"
                )
                self.rgbd_max_skew_s = 0.0
            elif self.rgbd_max_skew_s and not self.rgbd_static_scene:
                self.get_logger().warning(
                    "Cross-time registration requires a static scene, using same-time registration"
                )
                self.rgbd_max_skew_s = 0.0

        def _init_evidence_dir(self, evidence):
            if not evidence:
                return
            try:
                directory = Path(evidence).resolve()
                source_root = Path(__file__).resolve().parents[2]
                if directory.is_relative_to(source_root):
                    raise ValueError("Perception evidence must be outside source")
                directory.mkdir(parents=True, exist_ok=False)
                self.evidence_log = (directory / "observations.jsonl").open("x", buffering=1)
                self.evidence_dir = directory
            except (OSError, ValueError) as error:
                self.get_logger().warning(f"Perception evidence unavailable: {error}")
            if self.evidence_dir:
                self.record_evidence(
                    dict(kind="detector_runtime", **self.detector.runtime_diagnostics())
                )

        def _init_registry(self, visibility_cls):
            robot = self.declare_parameter("robot", "uav0").value
            frame_version = self.declare_parameter("coordinate_version", "").value
            aligned = self.declare_parameter("shared_coordinates_reliable", False).value
            clock_domain = self.declare_parameter("capture_clock_domain", "mission").value
            self.registry_evidence = RegistryEvidence(
                robot=robot,
                frame_version=frame_version or None,
                shared_aligned=aligned,
                clock_domain=clock_domain,
            )
            trace_manifest = self.declare_parameter("trace_detector_manifest", "").value
            trace_weights = self.declare_parameter("trace_weights", "").value
            if bool(trace_manifest) != bool(trace_weights):
                self.get_logger().warning(
                    "Trace detection disabled because it requires both manifest and weights"
                )
            elif trace_manifest:
                self._init_trace_detector(robot, trace_manifest, trace_weights)

            visibility_json = self.declare_parameter("static_visibility_config", "").value
            self.static_visibility_model = self.declare_parameter(
                "static_visibility_model_id", ""
            ).value
            self.static_visibility_config = None
            if visibility_json:
                try:
                    if not self.static_visibility_model:
                        raise ValueError("Visibility requires an explicit calibration/model identity")
                    self.static_visibility_config = visibility_cls(**json.loads(visibility_json))
                except (TypeError, ValueError) as error:
                    self.get_logger().warning(f"Static visibility disabled: {error}")
            self.pending_visibility = None
            self.registry_pub = self.create_publisher(String, topics.target_observations(robot), 20)

        def _init_trace_detector(self, robot, trace_manifest, trace_weights):
            try:
                from .trace_pipeline import TracePipeline
                from .yolo import YoloPersonDetector

                spec = DetectorSpec.load(trace_manifest)
                if spec.purpose != "trace":
                    raise ValueError("Trace pipeline requires trace manifest")
                self.trace_detector = YoloPersonDetector(trace_weights, spec=spec)
                self.trace_pipeline = TracePipeline(
                    self.registry_evidence.session,
                    self.registry_evidence.frame_version,
                    clock_domain=self.registry_evidence.clock_domain,
                )
                self.trace_pub = self.create_publisher(String, f"/{robot}/search/trace_hints", 10)
            except (ImportError, OSError, TypeError, ValueError, RuntimeError) as error:
                self.trace_detector = None
                self.trace_pipeline = None
                self.get_logger().warning(f"Trace detection disabled: {error}")

        def odom(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            with self.input_lock:
                self.pose_history.add(
                    stamp_ns(msg.header) * 1e-9,
                    [p.x, p.y, p.z],
                    [q.x, q.y, q.z, q.w],
                )
                wake = self.latest_rgb_received_ns > self.last_ns
            if wake:
                self.input_event.set()

        def receive(self, key, msg):
            wake = False
            with self.input_lock:
                ns = stamp_ns(msg.header)
                queue = self.queues[key]
                if key == "rgb":
                    self.rgb_received_total += 1
                    if ns in queue or ns in self.semantic_cache or ns == self.inference_rgb_ns:
                        return
                    enqueue_rgb(self, ns, msg)
                    self.latest_rgb_received_ns = max(self.latest_rgb_received_ns, ns)
                    wake = True
                else:
                    queue[ns] = msg
                    if len(queue) > self.input_queue_limit:
                        del queue[min(queue)]
                    wake = self.rgbd_registration_mode != "strict" or (
                        ns > self.last_ns
                        and ns in self.queues["rgb"]
                        and ns in self.queues["depth"]
                        and ns in self.queues["ri"]
                        and ns in self.queues["di"]
                    )
            if wake:
                self.input_event.set()

        def fresh_capture(self, ns):
            return capture_age_valid(ns, self.get_clock().now().nanoseconds, self.max_age)

        def publish_candidate_report(self, report):
            ns = report["stamp_ns"]
            last_ns, receipt = self.last_semantic_receipt
            if ns != last_ns:
                receipt = self.semantic_cache[ns][2]
                self.last_semantic_receipt = (ns, receipt)
            report.update(receipt.publication_timing())
            self.semantic_output.publish(String(data=json.dumps(report)))
            if self.evidence_dir:
                self.record_evidence(dict(kind="semantic", **report))

        def publish_semantics(self, ns, frame, rows):
            report = dict(
                stamp_ns=ns,
                rgb_frame=frame,
                position_frame="map",
                backend=self.backend,
                candidates=rows,
                inference_wall_s=self.semantic_cache[ns][1],
                published_sim_ns=self.get_clock().now().nanoseconds,
            )
            self.publish_candidate_report(report)
            if not self.annotated_output.get_subscription_count():
                return
            with self.input_lock:
                source = self.queues["rgb"].get(ns)
            if source is None or ns not in self.semantic_cache:
                return
            import cv2

            pixels = rgb_pixels(source)
            for detection, row in zip(self.semantic_cache[ns][0], rows):
                color = np.array(
                    [255, 210, 30] if row["state"] == "unlocalized" else [30, 210, 255]
                )
                pixels[detection.mask] = (pixels[detection.mask] * 0.65 + color * 0.35).astype(
                    np.uint8
                )
                x, y, w, h = map(int, detection.box)
                cv2.rectangle(pixels, (x, y), (x + w, y + h), color.tolist(), 1)
                cv2.putText(
                    pixels,
                    f"person {detection.confidence:.2f} {row['state']}",
                    (max(0, x - 5), max(12, y - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.28,
                    color.tolist(),
                    1,
                )
            image = Image()
            image.header = source.header
            image.height = source.height
            image.width = source.width
            image.encoding = "rgb8"
            image.step = source.width * 3
            image.data = pixels.tobytes()
            self.annotated_output.publish(image)

        def record_evidence(self, row):
            try:
                self.evidence_log.write(json.dumps(row) + "\n")
            except (OSError, ValueError, TypeError) as error:
                self.get_logger().warning(
                    f"Perception evidence write failed: {error}", throttle_duration_sec=5.0
                )

        def save_evidence(self, name, **arrays):
            try:
                np.savez_compressed(self.evidence_dir / name, **arrays)
            except (OSError, ValueError, TypeError) as error:
                self.get_logger().warning(
                    f"Perception snapshot write failed: {error}", throttle_duration_sec=5.0
                )

        def publish_person_masks(self, ns, rgb, detections, associations):
            packet = person_mask_packet(ns, rgb, detections, associations)
            receipt = self.semantic_cache[ns][2]
            self.mask_output.publish(String(data=json.dumps(packet)))
            published = time.monotonic()
            self.timing(
                ns,
                "person_masks_published",
                received_wall_s=receipt.received_wall_s,
                mask_published_wall_s=published,
                mask_publish_latency_wall_s=published - receipt.received_wall_s,
                instance_count=len(packet["instances"]),
            )

        def timing(self, ns, status, reason=None, **details):
            if not self.evidence_dir and not self.diagnostic_output.get_subscription_count():
                return
            now = self.get_clock().now().nanoseconds
            wall = time.monotonic()
            with self.input_lock:
                receipt = self.rgb_receipts.get(ns)
                inference_wall_s = self.semantic_cache.get(ns, (None, None))[1]
                rgb_queue_length = len(self.queues["rgb"])
                queue_latest = {k: max(q, default=None) for k, q in self.queues.items()}
                pose_samples = len(self.pose_history.samples)
                pose_latest = self.pose_history.samples[-1][0] if self.pose_history.samples else None
                bracket_available = self.pose_history.brackets(ns * 1e-9)
                last_bearing_ns = self.bearings.last_ns
            row = dict(
                stamp_ns=ns,
                now_ns=now,
                age_s=(now - ns) * 1e-9,
                received_age_wall_s=wall - receipt.received_wall_s if receipt else 0.0,
                inference_wall_s=inference_wall_s,
                status=status,
                reason=reason,
                processing_wall_monotonic_s=wall,
                confirmation_mode=self.confirmation_mode,
                rgb_received_total=self.rgb_received_total,
                rgb_consumed_total=self.rgb_consumed_total,
                process_calls=self.process_calls,
                latest_rgb_received_stamp_ns=self.latest_rgb_received_ns,
                last_rgb_consumed_stamp_ns=self.last_rgb_consumed_ns,
                rgb_queue_length=rgb_queue_length,
                rgb_skipped_total=self.rgb_skipped_total,
                rgb_ingest_dropped_total=self.rgb_ingest_dropped_total,
                callback_started_sim_ns=self.callback_started_ns,
                callback_started_wall=self.callback_started_wall,
                callback_elapsed_wall_s=(
                    wall - self.callback_started_wall
                    if self.callback_started_wall is not None
                    else None
                ),
                previous_callback_sim_gap_s=self.previous_callback_sim_gap,
                previous_callback_wall_gap_s=self.previous_callback_wall_gap,
                last_callback_wall_s=self.last_callback_wall_s,
                queue_latest_stamps=queue_latest,
                pose_samples=pose_samples,
                pose_latest_s=pose_latest,
                selected_capture_pose_bracket_available=bracket_available,
                last_bearing_capture_ns=last_bearing_ns,
            )
            row.update(details)
            self.diagnostic_output.publish(String(data=json.dumps(row)))
            if self.evidence_dir:
                self.record_evidence(dict(kind="timing", **row))

        def detect_semantics(self, ns, rgb):
            if ns in self.semantic_cache:
                return self.semantic_cache[ns][0]
            with self.input_lock:
                receipt = claim_rgb(self, ns, rgb)
                self.inference_rgb_ns = ns
            try:
                pixels = rgb_pixels(rgb)
                self.timing(ns, "inference_start")
                started = time.perf_counter()
                detections = self.detector.detect(pixels)
                elapsed = time.perf_counter() - started
                with self.input_lock:
                    if len(self.semantic_cache) >= self.input_queue_limit:
                        del self.semantic_cache[min(self.semantic_cache)]
                    self.semantic_cache[ns] = (detections, elapsed, receipt)
            finally:
                with self.input_lock:
                    self.inference_rgb_ns = None
            self.timing(ns, "inference_complete")
            if self.evidence_dir:
                self.save_evidence(
                    f"{ns}-rgb-masks.npz",
                    stamp_ns=ns,
                    rgb=pixels,
                    masks=np.array([d.mask for d in detections], bool),
                    boxes=np.array([d.box for d in detections]),
                    scores=np.array([d.confidence for d in detections]),
                )
            return detections

        def publish_bearings(self, now):
            for report in self.bearings.active(now):
                self.bearing_output.publish(String(data=json.dumps(report)))
                if report["persistent"] and not self.registry_mode:
                    self.bearing_pub.publish(Float64MultiArray(data=bearing_packet(report)))
                if self.evidence_dir:
                    self.record_evidence(dict(kind="bearing", **report))

        def bearing_capture(self, ns, queues, history):
            if ns is None or ns <= self.bearings.last_ns or ns not in self.semantic_cache:
                return
            rgb = queues["rgb"].get(ns)
            info = queues["ri"].get(ns)
            try:
                if rgb is None or info is None:
                    raise ValueError("missing_rgb_intrinsics_at_capture")
                if self.rgbd_registration_mode == "reproject":
                    from aspire_camera.rgbd_registration import camera_info_model

                    model, _ = camera_info_model(info, rgb, self.rgbd_image_mode)
                    intrinsics = model.k
                else:
                    if (
                        info.header.frame_id != rgb.header.frame_id
                        or (info.width, info.height) != (rgb.width, rgb.height)
                    ):
                        raise ValueError("rgb_calibration_frame_or_size")
                    if np.any(np.asarray(info.d) != 0) or not camera_uses_full_resolution(info):
                        raise ValueError("rgb_requires_rectification")
                    intrinsics = info.k
                transform = capture_world(self, rgb.header.frame_id, ns, history, Time)
                now_s = self.get_clock().now().nanoseconds * 1e-9
                self.bearings.update(
                    self.semantic_cache[ns][0],
                    intrinsics,
                    transform,
                    rgb.width,
                    rgb.height,
                    ns,
                    now_s,
                    self.execution,
                )
                self.publish_bearings(now_s)
                self.timing(ns, "bearing_accepted")
            except (ValueError, TransformException) as error:
                now_s = self.get_clock().now().nanoseconds * 1e-9
                self.timing(ns, "bearing_rejected", str(error))
                self.tracker.reject_bearing(ns, now_s, str(error))
                if self.evidence_dir:
                    self.record_evidence(
                        dict(
                            kind="bearing_rejected",
                            capture_time_s=ns * 1e-9,
                            processing_time_s=now_s,
                            reason=str(error),
                            semantic_candidate_retained=True,
                        )
                    )

        def wake_process(self):
            self.expiry_requested = True
            self.input_event.set()

        def pending_capture(self):
            now = self.get_clock().now().nanoseconds
            with self.input_lock:
                selection = select_presence_capture(self, self.queues, self.pose_history, now)
                if selection[0] is None:
                    self._pending_work = None
                    return False
                queues = {k: q.copy() for k, q in self.queues.items()}
                history = copy(self.pose_history)
                history.samples = self.pose_history.samples.copy()
                self._pending_work = (queues, history, selection)
                return True

        def start_worker(self):
            def work():
                while not self.worker_stop.is_set():
                    self.input_event.wait(timeout=0.1)
                    self.input_event.clear()
                    if self.worker_stop.is_set():
                        break
                    force = self.expiry_requested
                    self.expiry_requested = False
                    try:
                        if force or self.pending_capture():
                            self.process()
                    except Exception as error:
                        if not self.worker_stop.is_set() and rclpy.ok():
                            self.get_logger().error(
                                f"Perception work item failed: {error!r}",
                                throttle_duration_sec=5.0,
                            )
                        self.worker_stop.wait(0.1)

            self.worker = threading.Thread(
                target=work, name="perception-inference", daemon=True
            )
            self.worker.start()

        def stop_worker(self):
            if self.worker is None:
                return True
            self.worker_stop.set()
            self.input_event.set()
            self.worker.join(timeout=3.0)
            if self.worker.is_alive():
                self.get_logger().warning("Perception worker still busy at shutdown")
                return False
            return True

        def process(self):
            self.process_calls += 1
            now = time.monotonic()
            sim = self.get_clock().now().nanoseconds
            self.previous_callback_wall_gap = (
                now - self.callback_started_wall
                if self.callback_started_wall is not None
                else None
            )
            self.previous_callback_sim_gap = (
                (sim - self.callback_started_ns) * 1e-9
                if self.callback_started_ns is not None
                else None
            )
            self.callback_started_wall = now
            self.callback_started_ns = sim
            self.timing(self.latest_rgb_received_ns, "process_start")
            try:
                pending = self._pending_work
                self._pending_work = None
                if pending is not None:
                    queues, history, selection = pending
                    process_presence(self, queues, history, selected=selection)
                else:
                    queues, history = snapshot_inputs(self)
                    process_presence(self, queues, history)
            except Exception as error:
                if not self.worker_stop.is_set() and rclpy.ok():
                    self.get_logger().error(
                        f"Perception processing failed: {error!r}", throttle_duration_sec=5.0
                    )
            finally:
                self._pending_work = None
                self.last_callback_wall_s = time.monotonic() - now
                if not self.worker_stop.is_set():
                    stamp = (
                        self.last_rgb_consumed_ns
                        if self.last_rgb_consumed_ns >= 0
                        else self.latest_rgb_received_ns
                    )
                    self.timing(stamp, "callback_complete")

    return PersonSearchNode


def main():
    import rclpy

    rclpy.init()
    node = _make_node_class()()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    node.start_worker()
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        worker_stopped = node.stop_worker()
        executor.shutdown()
        if worker_stopped and node.evidence_log is not None:
            try:
                node.evidence_log.close()
            except OSError as error:
                node.get_logger().warning(f"Perception evidence close failed: {error}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
