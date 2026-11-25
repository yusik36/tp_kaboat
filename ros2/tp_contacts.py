#!/usr/bin/env python3
"""tp_contacts.py  가제보 접촉(/vrx/contacts)을 세어 기록하고 횟수를 내보냄 (계측 전용, 제어 아님)

    run_all.sh 가 띄움. 따로 띄울 때:
    export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1; source /opt/ros/humble/setup.bash
    python3 ros2/tp_contacts.py --out logs

남기는 것
    logs/contacts.csv   접촉이 보고된 메시지마다 한 줄: 벽시계 ms, 가제보 시각, 상대 충돌체, 회차 번호
    /tp/contacts        std_msgs/Int32, 지금까지의 접촉 회차 수 (GCS·로그가 받음)

회차를 세는 법
    가제보는 닿아 있는 동안 매 스텝 접촉을 보고함. 같은 상대와 gap 초 안에 다시 보고되면 같은 회차로 묶음
    (채점은 '접촉 1 회당 30 초 벌점'이라 닿은 순간의 수가 아니라 부딪힌 횟수가 필요함)

출처: 강의 저장소 TP_manual/rec_gazebo.py 의 접촉 부분. 그쪽은 같은 토픽을 QoS 두 가지로 두 번 구독해서
      발행 QoS 에 따라 두 번 세일 수 있어 여기서는 BEST_EFFORT 로 한 번만 구독함
"""
import argparse
import os
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from ros_gz_interfaces.msg import Contacts
from std_msgs.msg import Int32


def other_name(c):
    """접촉 두 충돌체 가운데 배(wamv)가 아닌 쪽 이름"""
    a, b = c.collision1.name, c.collision2.name
    return b if 'wamv' in a else a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='logs')
    ap.add_argument('--gap', type=float, default=1.0, help='같은 상대와 이 시간 [s, 가제보] 안이면 같은 회차')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('tp_contacts')
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    pub = node.create_publisher(Int32, '/tp/contacts', 10)
    fc = open(os.path.join(a.out, 'contacts.csv'), 'w')
    fc.write('wall_ms,sim_s,other,episode\n')
    last_seen = {}          # 상대 이름 -> 마지막으로 보고된 가제보 시각
    episodes = [0]

    def on_contacts(m):
        ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for c in m.contacts:
            o = other_name(c)
            if o not in last_seen or ts - last_seen[o] > a.gap:
                episodes[0] += 1
                node.get_logger().info('접촉 %d 회: %s (t = %.1f s)' % (episodes[0], o, ts))
            last_seen[o] = ts
            fc.write('%d,%.3f,%s,%d\n' % (int(time.time() * 1000), ts, o, episodes[0]))
        fc.flush()

    node.create_subscription(Contacts, '/vrx/contacts', on_contacts, qos)

    def tick():
        msg = Int32()
        msg.data = episodes[0]
        pub.publish(msg)

    node.create_timer(0.2, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    fc.close()
    print('접촉 회차 %d' % episodes[0])


if __name__ == '__main__':
    main()
