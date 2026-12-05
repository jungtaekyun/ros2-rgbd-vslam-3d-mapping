import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import serial
import math

class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        
        # 1. 시리얼 연결 (아두이노 포트 확인 필수: 보통 /dev/ttyACM0 또는 /dev/ttyUSB0)
        try:
            self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0.1)
            self.get_logger().info('Arduino Connected via Serial!')
        except:
            self.get_logger().error('Failed to connect to Arduino on /dev/ttyACM0')

        # 2. 로봇 파라미터 (⭐ 줄자로 직접 재서 수정 필수 ⭐)
        self.tick_per_meter = 1800.0  # 바퀴가 1m 굴러갈 때 발생하는 엔코더 틱 수
        self.wheel_base = 0.20        # 왼쪽 바퀴와 오른쪽 바퀴 사이의 거리 (m)

        # 3. 위치 상태 변수
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_left_ticks = 0
        self.last_right_ticks = 0
        self.last_cmd = 'x'

        # 4. 퍼블리셔 / 서브스크라이버 설정
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        
        # 5. 주기적으로 엔코더 읽기 (20Hz)
        self.create_timer(0.05, self.update_odometry)

    def cmd_vel_callback(self, msg):
        # cmd_vel 속도 명령을 'w', 'a', 's', 'd', 'x' 문자로 변환
        cmd = 'x'
        if msg.linear.x > 0: cmd = 'w'
        elif msg.linear.x < 0: cmd = 's'
        elif msg.angular.z > 0: cmd = 'a'
        elif msg.angular.z < 0: cmd = 'd'
        
        # 중복 전송 방지
        if cmd != self.last_cmd:
            if hasattr(self, 'ser') and self.ser.is_open:
                self.ser.write(cmd.encode())
            self.last_cmd = cmd

    def update_odometry(self):
        if not hasattr(self, 'ser') or not self.ser.is_open: 
            return
            
        try:
            if self.ser.in_waiting > 0:
                line = self.ser.readline().decode('utf-8').strip()
                parts = line.split(',')
                
                if len(parts) == 2:
                    curr_l = int(parts[0])
                    curr_r = int(parts[1])
                    
                    # 틱 변화량 계산
                    dl = (curr_l - self.last_left_ticks) / self.tick_per_meter
                    dr = (curr_r - self.last_right_ticks) / self.tick_per_meter
                    
                    dc = (dl + dr) / 2.0
                    dth = (dr - dl) / self.wheel_base
                    
                    # 로봇 위치 업데이트 (적분)
                    self.x += dc * math.cos(self.th)
                    self.y += dc * math.sin(self.th)
                    self.th += dth

                    self.last_left_ticks = curr_l
                    self.last_right_ticks = curr_r
                    
                    self.publish_tf_odom()
        except Exception as e:
            pass

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

    def publish_tf_odom(self):
        now = self.get_clock().now().to_msg()
        q = self.euler_to_quaternion(0, 0, self.th)

        # TF 발행 (odom -> base_link)
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        # Odom 토픽 발행
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
