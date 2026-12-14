#!/usr/bin/env python3
"""
안전 게이트 (동적 장애물 대응 마지막 안전장치)

컨트롤러(controller_server)가 낸 속도 /cmd_vel_nav 를 받아서,
지금 조향대로 앞으로 갈 길(호) 위에 라이다 점이 있는지 검사한 뒤 /cmd_vel 로 내보낸다.
  - 가까우면(정지거리 안) → 정지
  - 조금 멀면(감속거리 안) → 거리에 비례해 감속
  - 없으면 → 그대로 통과
정적 장애물은 eband_avoid.py가 미리 우회 경로를 만들어 피하고,
이 노드는 상대 차량처럼 갑자기 앞에 나타나는 물체와의 추돌(후방 추돌 패널티)을 막는다.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import tf2_ros


class SafetyGate(Node):
    def __init__(self):
        super().__init__('safety_gate')
        dp = self.declare_parameter
        dp('front', 0.23)          # base_link에서 차 앞 끝까지 [m] (범퍼 0.17 + 스펀지 0.05 + 여유)
        dp('self_range', 0.15)     # 라이다에서 이 거리 안의 점은 차 자신(스펀지 등)으로 보고 무시 [m]
        dp('half_width', 0.13)     # 차 반폭 + 여유 [m] (이 폭 안의 점만 길 위의 물체로 봄)
        dp('half_width_turn', 0.09) # v5: 코너(핸들 꺾음)에서는 폭을 좁혀 안쪽 벽을 장애물로 안 봄 [m]
        dp('turn_max_angle', 1.0)  # v5: 코너에서 곡선 길을 이 각도[rad]까지만 검사 (반바퀴 전체 X)
        dp('stop_dist', 0.12)      # 앞 끝에서 이 거리 안에 물체 → 정지 [m] (0.25 → 0.12)
        dp('stop_per_speed', 0.3)  # 속도 1 m/s마다 정지거리를 이만큼 늘림 [m] (0.5 → 0.3)
        dp('slow_dist', 0.5)       # 이 거리 안이면 비례 감속 [m] (0.8 → 0.5)
        dp('min_scale', 0.3)       # 감속할 때 최소 속도 비율
        dp('min_points', 3)        # 잡음 무시: 이 개수 이상 점이 모여 있어야 물체로 인정
        dp('scan_timeout', 0.5)    # 라이다가 이 시간 넘게 안 오면 안전하게 정지 [s]
        # ----- v6: 앞이 완전히 막히면 짧게 자동 후진 -----
        dp('back_after', 1.5)      # 앞이 막혀 정지한 채로 이 시간이 지나면 후진 [s]
        dp('back_time', 0.6)       # 한 번 후진하는 시간 [s]
        dp('back_speed', 0.15)     # 후진 속도 [m/s]
        dp('back_turn', 0.6)       # 후진하면서 가려던 쪽으로 머리 돌리기 [rad/s]
        dp('rear', 0.20)           # base_link에서 차 뒤 끝까지 [m]
        dp('rear_clear', 0.20)     # 뒤로 이 거리 안에 물체가 보이면 후진 안 함 [m]
        self.p = lambda n: self.get_parameter(n).value

        self.pts = None            # base_link 기준 라이다 점 (N,2)
        self.scan_wall = 0.0       # 마지막 라이다 수신 시각 (벽시계)
        self.laser_tf = None       # laser_link → base_link 고정 변환 (x, y, yaw)
        self.state = ''
        self.blocked_since = None
        self.back_until = 0.0
        self.back_w = 0.0
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_cmd, 10)
        self.get_logger().info('[GATE] 준비 완료: /cmd_vel_nav → (라이다 검사) → /cmd_vel')

    # ------------------------------------------------ 라이다 점을 base_link 좌표로
    def lookup_laser_tf(self, frame):
        try:
            t = self.tf_buf.lookup_transform('base_link', frame, rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def on_scan(self, msg):
        if self.laser_tf is None:
            self.laser_tf = self.lookup_laser_tf(msg.header.frame_id)
            if self.laser_tf is None:
                return                       # TF가 아직 없으면 이번 스캔은 버림
            self.get_logger().info(f'[GATE] 라이다 위치(base_link 기준): {self.laser_tf}')
        rg = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + msg.angle_increment * np.arange(len(rg))
        ok = np.isfinite(rg) & (rg > max(msg.range_min, self.p('self_range'))) & (rg < 3.0)
        rg, ang = rg[ok], ang[ok]
        lx, ly = rg * np.cos(ang), rg * np.sin(ang)
        tx, ty, tyaw = self.laser_tf
        c, s = math.cos(tyaw), math.sin(tyaw)
        self.pts = np.column_stack([tx + c * lx - s * ly, ty + s * lx + c * ly])
        self.scan_wall = self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------ 앞으로 갈 길(호) 위 첫 물체까지 거리
    def free_distance(self, v, w):
        """조향(곡률 w/v)대로 갈 때 앞범퍼에서 길 위 물체까지의 거리 [m] (없으면 inf)"""
        if self.pts is None or len(self.pts) == 0:
            return math.inf
        x, y = self.pts[:, 0].copy(), self.pts[:, 1].copy()
        k = w / v
        if k < 0:                            # 오른쪽 회전은 좌우를 뒤집어 왼쪽 회전으로 계산
            y, k = -y, -k
        hw, front = self.p('half_width'), self.p('front')
        if k < 1e-3:                         # 거의 직진
            on_path = (x > front) & (np.abs(y) < hw)
            dist = x - front
        else:                                # 반지름 R인 원 위를 감 (원 중심 (0, R))
            hw = self.p('half_width_turn')
            R = 1.0 / k
            dx, dy = x, y - R
            lateral = np.abs(np.hypot(dx, dy) - R)            # 원(길 가운데 선)에서 떨어진 거리
            a = np.mod(np.arctan2(dy, dx) + math.pi / 2, 2 * math.pi)  # 출발점부터 돈 각도
            dist = a * R - front                               # 호 길이 - 앞범퍼 거리
            on_path = (lateral < hw) & (a < self.p('turn_max_angle')) & (dist > 0) & (x > 0)
        d = np.sort(dist[on_path])
        n = int(self.p('min_points'))
        return float(d[n - 1]) if len(d) >= n else math.inf

    # ------------------------------------------------ 뒤쪽이 비었는지
    def rear_clear(self):
        if self.pts is None or len(self.pts) == 0:
            return True
        x, y = self.pts[:, 0], self.pts[:, 1]
        rear, hw = self.p('rear'), self.p('half_width')
        behind = (x < -rear) & (x > -rear - self.p('rear_clear')) & (np.abs(y) < hw)
        return int(np.count_nonzero(behind)) < int(self.p('min_points'))

    # ------------------------------------------------ 속도 검사 후 내보내기
    def on_cmd(self, t):
        v, w = t.linear.x, t.angular.z
        out = Twist()
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self.back_until:             # 후진 중
            out.linear.x, out.angular.z = -self.p('back_speed'), self.back_w
            self.pub.publish(out)
            return
        if v > 0.01:
            if now - self.scan_wall > self.p('scan_timeout'):
                self.set_state('정지 (라이다 끊김)')
                self.pub.publish(out)
                return
            d = self.free_distance(v, w)
            stop = self.p('stop_dist') + self.p('stop_per_speed') * v
            slow = max(self.p('slow_dist'), stop + 0.05)
            if d < stop:
                if self.blocked_since is None:
                    self.blocked_since = now
                if now - self.blocked_since > self.p('back_after') and self.rear_clear():
                    self.back_w = math.copysign(self.p('back_turn'), w if abs(w) > 0.05 else 1.0)
                    self.back_until = now + self.p('back_time')
                    self.blocked_since = None
                    self.set_state('후진 (앞이 막힘)')
                else:
                    self.set_state(f'정지 (앞 {d:.2f} m)')
                self.pub.publish(out)
                return
            self.blocked_since = None
            if d < slow:
                scale = max(self.p('min_scale'), (d - stop) / (slow - stop))
                v, w = v * scale, w * scale   # 곡률(조향)은 그대로, 속도만 줄임
                self.set_state('감속')
            else:
                self.set_state('')
        out.linear.x, out.angular.z = v, w
        self.pub.publish(out)

    def set_state(self, s):
        key = s.split(' ')[0]
        if key != self.state.split(' ')[0]:
            self.get_logger().info(f'[GATE] {s if s else "통과"}')
        self.state = s


def main():
    rclpy.init()
    node = SafetyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
