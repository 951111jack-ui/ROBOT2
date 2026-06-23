import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

class MotionGenerator(Node):
    def __init__(self):
        super().__init__('motion_node')
        #建立發布者，廣播到 /joint_states 頻道
        self.publisher_ = self.create_publisher(JointState, '/joint_states', 10)

        #設定計時器，每 0.05 秒執行一次 (也就是講義要求的 50 milliseconds)
        self.timer = self.create_timer(0.05, self.timer_callback)

        #確保這裡的名稱跟你 URDF 裡面的關節名稱一模一樣！
        self.joint_names = [
            'arm_0_joint', 'arm_1_joint', 'arm_2_joint', 
            'gripper_1_joint', 'gripper_2_joint'
        ]

        # 定義 4 個動作節點 (Trajectory nodes)
        self.waypoints = [
            [0.0,  0.0,  0.0,  0.0,   0.0],    # 點 1: 全直立
            [1.0, -0.5,  0.8, -0.02,  0.02],   # 點 2: 往左彎曲 + 夾爪半開
            [0.0, -1.0,  1.5, -0.04,  0.04],   # 點 3: 往前鞠躬 + 夾爪全開
            [-1.0, 0.5, -0.5,  0.0,   0.0]     # 點 4: 往右仰 + 夾爪關閉
        ]

        self.current_wp_idx = 0
        self.next_wp_idx = 1
        self.t = 0.0      # 補間進度條 (0.0 到 1.0)
        self.step = 0.02  # 移動速度 (數字越大動越快)

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names

        current_wp = self.waypoints[self.current_wp_idx]
        next_wp = self.waypoints[self.next_wp_idx]

        msg.position = []
        # 對每一個關節進行平滑補間計算
        for i in range(len(self.joint_names)):
            # 使用 Cosine 函數讓起步和煞車更平滑 (Smooth interpolation)
            t_smooth = (1.0 - math.cos(self.t * math.pi)) / 2.0
            pos = current_wp[i] + t_smooth * (next_wp[i] - current_wp[i])
            msg.position.append(pos)

        self.publisher_.publish(msg)

        # 更新進度條
        self.t += self.step
        if self.t >= 1.0:  # 當到達目標點時
            self.t = 0.0
            self.current_wp_idx = self.next_wp_idx
            # 推進到下一個點，若到底了就循環回到第 0 個點
            self.next_wp_idx = (self.next_wp_idx + 1) % len(self.waypoints)

def main(args=None):
    rclpy.init(args=args)
    node = MotionGenerator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
