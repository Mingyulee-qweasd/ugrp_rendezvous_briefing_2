"""
nodes/coordinator_node.py (decentralized 버전)

역할 축소: INIT_SCAN(초기 360° 스캔) 스핀만 담당.
랑데뷰 타이밍은 각 robot_agent_node 가 자율적으로 결정한다
(RENDEZVOUS_PERIOD/TRAVEL_WINDOW 기반 self-trigger). 따라서 더 이상
/rendezvous_command 를 주기적으로 broadcast 하지 않는다.
"""
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

NUM_ROBOTS = 4   # 활성 로봇 수 토글(3↔4) — launch N_ROBOTS 와 일치
ROBOT_NS = ['tb3_0', 'tb3_1', 'tb3_2', 'tb3_3']
INIT_SCAN_SEC = 8.0


class CoordinatorNode(Node):
    def __init__(self):
        super().__init__('coordinator_node')

        self.init_scan_start = self.get_clock().now()
        self.init_done = False

        self.cmd_pubs = [
            self.create_publisher(Twist, f'/{ns}/cmd_vel', 10)
            for ns in ROBOT_NS]

        self.create_timer(0.5, self._tick)
        self.get_logger().info('Coordinator Node (decentralized, INIT_SCAN 전용) 시작')

    def _tick(self):
        # INIT_SCAN 스핀만 담당. 완료 후엔 아무것도 하지 않음(랑데뷰는 robot_agent 자율).
        if self.init_done:
            return
        now = self.get_clock().now()
        elapsed = (now - self.init_scan_start).nanoseconds / 1e9
        if elapsed < INIT_SCAN_SEC:
            twist = Twist()
            twist.angular.z = 0.5
            for pub in self.cmd_pubs:
                pub.publish(twist)
        else:
            for pub in self.cmd_pubs:
                pub.publish(Twist())  # 정지 1회
            self.init_done = True
            self.get_logger().info('초기 스캔 완료 (랑데뷰 타이밍은 robot_agent 자율)')


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(CoordinatorNode())
    rclpy.shutdown()
