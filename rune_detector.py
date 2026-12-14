import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from geometry_msgs.msg import Point

class RuneDetector(Node):
    def __init__(self):
        super().__init__('rune_detector')
        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.publisher_ = self.create_publisher(Point, '/rune_target_pixels', 10)
        self.bridge = CvBridge()
        self.get_logger().info("视觉节点已启动！")

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        
        lower_blue = np.array([100, 150, 150])
        upper_blue = np.array([140, 255, 255])
        mask = cv2.inRange(hsv, lower_blue, upper_blue)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        valid_targets = [] 
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if 100 < area < 5000:  
                (cx, cy), (w, h), angle = cv2.minAreaRect(cnt)
                aspect_ratio = max(w, h) / min(w, h) if min(w, h) > 0 else 0
                
                if 1.0 <= aspect_ratio <= 2.5 and max(w, h) < 100:
                    rect_area = w * h
                    if rect_area > 0:
                        extent = area / rect_area
                        if 0.2 < extent < 0.7:
                            valid_targets.append([cx, cy, w, h])

        if len(valid_targets) >= 1:
            cx, cy, w_curr, h_curr = valid_targets[0] 

            target_msg = Point()
            target_msg.x = float(cx)
            target_msg.y = float(cy)
            target_msg.z = 0.0
            self.publisher_.publish(target_msg)
            
            self.get_logger().info(f"发送目标中心: x={cx:.1f}, y={cy:.1f}")

            radius = int(max(w_curr, h_curr) / 2) + 10
            cv2.circle(frame, (int(cx), int(cy)), radius, (0, 255, 0), 3)
            
            cv2.putText(frame, f"({cx:.0f}, {cy:.0f})", (int(cx)+radius, int(cy)), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        cv2.imshow("Real-time Detection", frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = RuneDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
