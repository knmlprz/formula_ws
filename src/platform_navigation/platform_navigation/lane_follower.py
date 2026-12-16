#!/usr/bin/env python3
import time
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge, CvBridgeError


class LaneFollowerNode(Node):
    def __init__(self):
        super().__init__('lane_follower_node')

        # --- 1. DEKLARACJA PARAMETRÓW ---
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_lane')
        self.declare_parameter('debug_image_topic', '/lane_follower/debug_image')

        # Progowanie koloru białego w przestrzeni HLS
        self.declare_parameter('hls_l_min', 190)
        self.declare_parameter('hls_s_max', 60)

        # Region zainteresowania (ROI) w procentach wymiarów obrazu (0.0 - 1.0)
        self.declare_parameter('roi_top_y', 0.55)
        self.declare_parameter('roi_bottom_y', 0.95)
        self.declare_parameter('roi_top_width', 0.45)
        self.declare_parameter('roi_bottom_width', 0.95)

        # Parametry regulatora PD i jazdy
        self.declare_parameter('kp', 0.004)
        self.declare_parameter('kd', 0.0015)
        self.declare_parameter('base_speed', 0.8)
        self.declare_parameter('max_angular_z', 1.5)
        self.declare_parameter('lookahead_y_ratio', 0.75)

        # --- 2. INICJALIZACJA NARZĘDZI ---
        self.bridge = CvBridge()
        self.prev_error = 0.0
        self.prev_time = time.time()

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        image_topic = self.get_parameter('image_topic').value
        cmd_topic = self.get_parameter('cmd_vel_topic').value
        debug_topic = self.get_parameter('debug_image_topic').value

        self.sub_image = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            sensor_qos
        )
        self.pub_cmd = self.create_publisher(Twist, cmd_topic, 10)
        self.pub_debug = self.create_publisher(Image, debug_topic, 10)

        self.get_logger().info(f'LaneFollower uruchomiony. Nasłuchuję na: {image_topic} -> Publikuję: {cmd_topic}')

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'Błąd cv_bridge: {e}')
            return

        height, width, _ = frame.shape
        debug_frame = frame.copy()

        l_min = self.get_parameter('hls_l_min').value
        s_max = self.get_parameter('hls_s_max').value

        # 2. Filtracja jasności w przestrzeni HLS
        blur = cv2.GaussianBlur(frame, (5, 5), 0)
        hls = cv2.cvtColor(blur, cv2.COLOR_BGR2HLS)

        lower_white = np.array([0, l_min, 0], dtype=np.uint8)
        upper_white = np.array([180, 255, s_max], dtype=np.uint8)
        white_mask = cv2.inRange(hls, lower_white, upper_white)

        kernel = np.ones((3, 3), np.uint8)
        white_mask = cv2.morphologyEx(white_mask, cv2.MORPH_OPEN, kernel)

        # 3. Dynamiczny Region Zainteresowania (ROI)
        top_y = int(height * self.get_parameter('roi_top_y').value)
        bot_y = int(height * self.get_parameter('roi_bottom_y').value)
        top_w = int(width * self.get_parameter('roi_top_width').value)
        bot_w = int(width * self.get_parameter('roi_bottom_width').value)

        polygon = np.array([[
            ((width - bot_w) // 2, bot_y),
            ((width + bot_w) // 2, bot_y),
            ((width + top_w) // 2, top_y),
            ((width - top_w) // 2, top_y)
        ]], dtype=np.int32)

        roi_mask = np.zeros_like(white_mask)
        cv2.fillPoly(roi_mask, polygon, 255)
        masked_white = cv2.bitwise_and(white_mask, roi_mask)

        cv2.polylines(debug_frame, polygon, isClosed=True, color=(255, 0, 0), thickness=2)

        # 4. Wykrywanie odcinków metodą Hougha
        lines = cv2.HoughLinesP(
            masked_white,
            rho=2,
            theta=np.pi / 180,
            threshold=25,
            minLineLength=int(height * 0.08),
            maxLineGap=int(height * 0.1)
        )

        left_points = []
        right_points = []
        mid_x = width // 2

        if lines is not None:
            for line in lines:
                x1, y1, x2, y2 = line[0]
                if x2 == x1:
                    continue

                slope = (y2 - y1) / (x2 - x1)
                if abs(slope) < 0.35:
                    continue

                if slope < 0 and x1 < mid_x and x2 < mid_x:
                    left_points.append((x1, y1, x2, y2))
                elif slope > 0 and x1 > mid_x and x2 > mid_x:
                    right_points.append((x1, y1, x2, y2))

        # 5. Aproksymacja linią prostą
        left_line = self._fit_line(left_points, bot_y, top_y)
        right_line = self._fit_line(right_points, bot_y, top_y)

        # 6. Wyznaczenie środka pasa i sterowanie PD
        twist = Twist()
        current_time = time.time()
        dt = current_time - self.prev_time
        if dt <= 0.0:
            dt = 0.033

        if left_line is not None and right_line is not None:
            lx1, ly1, lx2, ly2 = left_line
            rx1, ry1, rx2, ry2 = right_line

            cv2.line(debug_frame, (lx1, ly1), (lx2, ly2), (0, 255, 0), 4)
            cv2.line(debug_frame, (rx1, ry1), (rx2, ry2), (0, 255, 0), 4)

            lookahead_y = int(height * self.get_parameter('lookahead_y_ratio').value)
            left_x_at_target = self._get_x_at_y(left_line, lookahead_y)
            right_x_at_target = self._get_x_at_y(right_line, lookahead_y)

            lane_center_x = (left_x_at_target + right_x_at_target) // 2
            car_center_x = width // 2

            error = float(car_center_x - lane_center_x)

            kp = self.get_parameter('kp').value
            kd = self.get_parameter('kd').value
            derivative = (error - self.prev_error) / dt

            angular_z = (kp * error) + (kd * derivative)
            max_ang = self.get_parameter('max_angular_z').value
            angular_z = float(np.clip(angular_z, -max_ang, max_ang))

            twist.linear.x = float(self.get_parameter('base_speed').value)
            twist.angular.z = angular_z

            self.prev_error = error

            cv2.line(debug_frame, (car_center_x, bot_y), (car_center_x, top_y), (0, 255, 255), 2)
            cv2.circle(debug_frame, (lane_center_x, lookahead_y), 8, (0, 0, 255), -1)
            cv2.putText(debug_frame, f'Err: {error:.1f}px | AngZ: {angular_z:.2f}',
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.prev_error = 0.0
            cv2.putText(debug_frame, 'BRAK OBU LINII!',
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        self.prev_time = current_time

        # 7. Publikacja komendy oraz podglądu debugującego
        self.pub_cmd.publish(twist)

        if self.pub_debug.get_subscription_count() > 0:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding='bgr8')
                debug_msg.header = msg.header
                self.pub_debug.publish(debug_msg)
            except CvBridgeError as e:
                self.get_logger().error(f'Błąd publikacji debug_image: {e}')

    def _fit_line(self, points, y_bottom, y_top):
        if len(points) == 0:
            return None

        x_coords = []
        y_coords = []
        for x1, y1, x2, y2 in points:
            x_coords.extend([x1, x2])
            y_coords.extend([y1, y2])

        poly = np.polyfit(y_coords, x_coords, 1)
        m, b = poly[0], poly[1]

        x_bottom = int(m * y_bottom + b)
        x_top = int(m * y_top + b)
        return (x_bottom, y_bottom, x_top, y_top)

    def _get_x_at_y(self, line, target_y):
        x1, y1, x2, y2 = line
        if y2 == y1:
            return x1
        t = (target_y - y1) / (y2 - y1)
        return int(x1 + t * (x2 - x1))


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Zabezpieczenie dla ROS 2 Jazzy: publikujemy stop tylko jeśli kontekst jeszcze żyje
        if rclpy.ok():
            node.pub_cmd.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()