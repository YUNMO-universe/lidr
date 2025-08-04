#!/usr/bin/env python
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image, LaserScan
from cv_bridge import CvBridge, CvBridgeError

class MultiSensorDisplayNode:
    def __init__(self):
        rospy.init_node('my_python_node', anonymous=True)
        
        # 初始化CV桥
        self.bridge = CvBridge()
        
        # 图像和雷达数据变量
        self.cv_image = None
        self.laser_data = None
        self.image_received = False
        self.laser_received = False
        
        # 订阅摄像头和雷达话题 - 请根据你的实际话题名称修改
        self.image_sub = rospy.Subscriber("/slamware_ros_sdk_server_node/left_image_raw", Image, self.image_callback)
        self.laser_sub = rospy.Subscriber("/slamware_ros_sdk_server_node/scan", LaserScan, self.laser_callback)
        
        # 创建显示窗口
        cv2.namedWindow("Multi-Sensor Display", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Multi-Sensor Display", 1000, 600)
        
        # 设置ROS节点运行频率
        self.rate = rospy.Rate(10)  # 10Hz
        
    def image_callback(self, data):
        try:
            # 将ROS图像消息转换为OpenCV格式
            self.cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
            self.image_received = True
        except CvBridgeError as e:
            rospy.logerr("CvBridge Error: {0}".format(e))
    
    def laser_callback(self, data):
        self.laser_data = data
        self.laser_received = True
    
    def draw_laser_data(self, display_image):
        if self.laser_data is None:
            return display_image
        
        # 创建一个空白图像用于绘制雷达数据
        laser_img = np.zeros((400, 400, 3), dtype=np.uint8)
        center_x, center_y = 200, 200  # 图像中心
        
        # 绘制雷达数据
        if len(self.laser_data.ranges) > 0:
            angle_min = self.laser_data.angle_min
            angle_max = self.laser_data.angle_max
            angle_increment = self.laser_data.angle_increment
            
            for i, distance in enumerate(self.laser_data.ranges):
                # 跳过无效数据
                if distance < self.laser_data.range_min or distance > self.laser_data.range_max:
                    continue
                
                # 计算角度和坐标
                angle = angle_min + i * angle_increment
                x = int(center_x + distance * 30 * np.cos(angle))  # 30是缩放因子
                y = int(center_y + distance * 30 * np.sin(angle))
                
                # 绘制激光点
                cv2.line(laser_img, (center_x, center_y), (x, y), (0, 255, 0), 1)
                cv2.circle(laser_img, (x, y), 2, (0, 0, 255), -1)
        
        # 添加标题
        cv2.putText(laser_img, "LaserScan Data", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        
        # 调整大小以匹配摄像头图像高度
        laser_img = cv2.resize(laser_img, (400, 300))
        
        # 将雷达图像和摄像头图像水平拼接
        if display_image is not None:
            combined = np.hstack((display_image, laser_img))
            return combined
        else:
            return laser_img
    
    def run(self):
        while not rospy.is_shutdown():
            display_image = None
            
            # 如果有摄像头图像，调整大小
            if self.cv_image is not None:
                display_image = cv2.resize(self.cv_image, (600, 300))
                cv2.putText(display_image, "Camera Image", (10, 30), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            
            # 绘制雷达数据并组合图像
            combined_image = self.draw_laser_data(display_image)
            
            # 显示组合图像
            if combined_image is not None:
                cv2.imshow("Multi-Sensor Display", combined_image)
            
            # 检查键盘输入
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == 27:  # 按q或ESC退出
                break
            
            self.rate.sleep()
        
        # 关闭窗口
        cv2.destroyAllWindows()

if __name__ == '__main__':
    try:
        node = MultiSensorDisplayNode()
        node.run()
    except rospy.ROSInterruptException:
        pass