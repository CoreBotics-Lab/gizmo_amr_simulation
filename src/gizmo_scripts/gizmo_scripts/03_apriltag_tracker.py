#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo

import cv2
import numpy as np
from cv_bridge import CvBridge
from pupil_apriltags import Detector

class Apriltag_Tracker(Node):
    def __init__(self) -> None:
        super().__init__('apriltag_tracker')
        cv2.namedWindow('apriltag frame', cv2.WINDOW_FREERATIO)
        cv2.resizeWindow('apriltag frame', 1280, 720)

        self.cv_bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.camera_params: tuple[float, float, float, float] | None = None
        self.K: np.ndarray | None = None
        self.D: np.ndarray | None = None
        self.camera_info_sub = self.create_subscription(CameraInfo, '/camera/camera_info', self.camera_info_callback, 10)

        self.TAG_SIZE_M = 0.10
        self.detector = Detector(families="tag36h11", nthreads=2, quad_decimate=1.0)

    def image_callback(self, msg: Image) -> None:
        if msg is None or self.camera_params is None or self.K is None or self.D is None:
            return

        frame = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray_img = np.asarray(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), dtype=np.uint8)
        detections = self.detector.detect(
            gray_img,
            estimate_tag_pose=True,
            camera_params=self.camera_params,
            tag_size=self.TAG_SIZE_M,
        )

        for d in detections:
            if d.pose_t is None or d.pose_R is None:
                continue

            tag_id = d.tag_id
            tag_center = d.center.astype(int)
            corners = d.corners.astype(int)

            # Metric 3D translation [X, Y, Z] in meters (camera optical frame)
            x, y, z = d.pose_t.flatten()
            distance = float(np.linalg.norm(d.pose_t))

            # Rodrigues rotation vector for OpenCV rendering
            rvec, _ = cv2.Rodrigues(d.pose_R)
            tvec = d.pose_t

            # Draw 3D coordinate frame axes on the tag (axis length: 50 mm)
            cv2.drawFrameAxes(frame, self.K, self.D, rvec, tvec, length=0.05, thickness=2)

            # Draw tag boundary and center
            cv2.polylines(frame, [corners], isClosed=True, color=(255, 0, 0), thickness=2)
            cv2.circle(frame, (int(tag_center[0]), int(tag_center[1])), 4, (0, 255, 0), -1)

            # Overlay metric pose HUD
            cv2.putText(
                frame,
                f"ID: {tag_id} | Dist: {distance:.2f}m",
                (int(tag_center[0]) - 60, int(tag_center[1]) - 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 255),
                2,
            )
            cv2.putText(
                frame,
                f"X:{x:+.2f} Y:{y:+.2f} Z:{z:+.2f} m",
                (int(tag_center[0]) - 70, int(tag_center[1]) - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (0, 255, 0),
                1,
            )

        # cv2.imshow('apriltag_gray', gray_img)
        cv2.imshow('apriltag frame', frame)
        cv2.waitKey(1)

    def camera_info_callback(self, msg: CameraInfo) -> None:
        if self.camera_params is not None:
            return

        self.K = np.array(msg.k, dtype=np.float64).reshape((3, 3))
        self.D = np.array(msg.d, dtype=np.float64)
        fx = float(self.K[0, 0])
        fy = float(self.K[1, 1])
        cx = float(self.K[0, 2])
        cy = float(self.K[1, 2])
        self.camera_params = (fx, fy, cx, cy)
        self.get_logger().info(f'Camera intrinsics received: {self.camera_params}')

        # Intrinsics are static; unsubscribe to avoid unnecessary callbacks
        self.destroy_subscription(self.camera_info_sub)

    def clean_up(self):
        cv2.destroyAllWindows()
        self.destroy_node()

def main(args=None):
    rclpy.init(args=args)
    apriltag_tracker = Apriltag_Tracker()
    try:
        rclpy.spin(apriltag_tracker)
    except KeyboardInterrupt:
        pass

    finally:
        try:
            apriltag_tracker.clean_up()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass

if __name__ == '__main__':
    main()
