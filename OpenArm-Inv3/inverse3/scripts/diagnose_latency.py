#!/usr/bin/env python3
"""
OpenArm Teleoperation 지연 진단 스크립트
실시간으로 4개 단계의 연속성과 지연을 모니터링

[Stage 1] Inverse3 tip_pose 수신 주기
[Stage 2] IK 계산 후 q_des 발행 주기  
[Stage 3] position controller 명령 수신 주기
[Stage 4] joint_states 반영 주기 (motor 응답)

사용법:
  pip install rclpy numpy
  ros2 run your_pkg diagnose_latency.py
  또는
  python3 diagnose_latency.py

  종료: Ctrl+C → 최종 통계 출력
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import numpy as np
import time
from collections import deque

from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARM_SIDE = "right"  # "left" or "right"

# 각 단계 토픽
TOPICS = {
    "stage1": f"/rci_inverse3/{ARM_SIDE}/tip_pose",           # Inverse3 원시 데이터
    "stage2": f"/rci_teleop_real/{ARM_SIDE}/target_pose",     # IK 계산 후 target
    "stage3": f"/{ARM_SIDE}_forward_position_controller/commands",  # position cmd
    "stage4": "/joint_states",                                 # motor 반영
}

WINDOW = 200  # 통계 윈도우 크기


class LatencyDiagnostics(Node):

    def __init__(self):
        super().__init__("latency_diagnostics")

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # 각 stage 타임스탬프 기록
        self.stamps = {k: deque(maxlen=WINDOW) for k in TOPICS}
        self.intervals = {k: deque(maxlen=WINDOW) for k in TOPICS}
        self.last_t = {k: None for k in TOPICS}

        # Stage 간 지연 측정
        self.last_stage1_t = None
        self.last_stage3_t = None
        self.s1_to_s3_delays = deque(maxlen=WINDOW)  # stage1→stage3 (IK 포함)
        self.s3_to_s4_delays = deque(maxlen=WINDOW)  # stage3→stage4 (controller)

        # 드롭 감지
        self.drop_counts = {k: 0 for k in TOPICS}
        self.total_counts = {k: 0 for k in TOPICS}

        # 구독
        self.create_subscription(
            Pose, TOPICS["stage1"],
            lambda msg: self.callback("stage1", msg), qos)

        self.create_subscription(
            Float64MultiArray, TOPICS["stage2"],
            lambda msg: self.callback("stage2", msg), qos)

        self.create_subscription(
            Float64MultiArray, TOPICS["stage3"],
            lambda msg: self.callback("stage3", msg), qos)

        self.create_subscription(
            JointState, TOPICS["stage4"],
            lambda msg: self.callback("stage4", msg), qos)

        # 출력 타이머 (2초마다)
        self.create_timer(2.0, self.print_stats)

        self.start_time = time.time()
        self.get_logger().info("Latency diagnostics started. Ctrl+C to stop.")
        self.get_logger().info(f"Monitoring arm: {ARM_SIDE}")
        for k, v in TOPICS.items():
            self.get_logger().info(f"  {k}: {v}")

    def callback(self, stage: str, msg):
        now = time.time()
        self.stamps[stage].append(now)
        self.total_counts[stage] += 1

        if self.last_t[stage] is not None:
            interval = (now - self.last_t[stage]) * 1000  # ms

            # 드롭 감지: 예상 주기의 2.5배 이상이면 드롭으로 간주
            expected_ms = self.get_expected_interval_ms(stage)
            if interval > expected_ms * 2.5:
                self.drop_counts[stage] += 1

            self.intervals[stage].append(interval)

        self.last_t[stage] = now

        # Stage 간 지연 측정
        if stage == "stage1":
            self.last_stage1_t = now
        elif stage == "stage3":
            self.last_stage3_t = now
            if self.last_stage1_t is not None:
                delay = (now - self.last_stage1_t) * 1000
                if delay < 200:  # 200ms 이상은 이상치 제외
                    self.s1_to_s3_delays.append(delay)
        elif stage == "stage4":
            if self.last_stage3_t is not None:
                delay = (now - self.last_stage3_t) * 1000
                if delay < 200:
                    self.s3_to_s4_delays.append(delay)

    def get_expected_interval_ms(self, stage: str) -> float:
        if not self.intervals[stage]:
            defaults = {
                "stage1": 10.0,   # 100Hz
                "stage2": 10.0,   # 100Hz
                "stage3": 10.0,   # 100Hz
                "stage4": 1.33,   # 750Hz
            }
            return defaults.get(stage, 10.0)
        return float(np.median(self.intervals[stage]))

    def print_stats(self):
        elapsed = time.time() - self.start_time
        print(f"\n{'='*72}")
        print(f"  OpenArm Teleoperation 지연 진단  (경과: {elapsed:.0f}s)")
        print(f"{'='*72}")

        stage_names = {
            "stage1": "Stage 1: Inverse3 tip_pose       (Haply → ROS)",
            "stage2": "Stage 2: target_pose             (IK 계산 후)",
            "stage3": "Stage 3: position_controller cmd (명령 발행)",
            "stage4": "Stage 4: joint_states            (motor 반영)",
        }

        for stage, name in stage_names.items():
            ivs = list(self.intervals[stage])
            total = self.total_counts[stage]
            drops = self.drop_counts[stage]
            topic = TOPICS[stage]

            print(f"\n  [{name}]")
            print(f"    topic  : {topic}")

            if len(ivs) < 5:
                print(f"    상태   : ⚠️  데이터 부족 ({total}개)")
                continue

            arr = np.array(ivs)
            hz = 1000.0 / arr.mean() if arr.mean() > 0 else 0

            status = self.get_status(stage, arr)

            print(f"    상태   : {status}")
            print(f"    수신   : {total}개  드롭: {drops}회 "
                  f"({drops/total*100:.1f}%)" if total > 0 else "")
            print(f"    주기   : mean={arr.mean():.2f}ms  "
                  f"std={arr.std():.2f}ms  "
                  f"min={arr.min():.2f}ms  "
                  f"max={arr.max():.2f}ms")
            print(f"    실효Hz : {hz:.1f} Hz  "
                  f"p95={np.percentile(arr,95):.2f}ms  "
                  f"p99={np.percentile(arr,99):.2f}ms")

            # 지터 분석
            jitter = arr.std()
            if jitter > arr.mean() * 0.3:
                print(f"    ⚠️  지터 큼: std={jitter:.2f}ms "
                      f"({jitter/arr.mean()*100:.0f}% of mean)")

        # Stage 간 지연
        print(f"\n{'─'*72}")
        print(f"  파이프라인 지연 분석")
        print(f"{'─'*72}")

        if len(self.s1_to_s3_delays) > 5:
            d = np.array(self.s1_to_s3_delays)
            print(f"\n  Stage1→Stage3 (Haply 수신 → position cmd 발행)")
            print(f"    = Inverse3 polling + ROS pub/sub + IK 계산")
            print(f"    mean={d.mean():.2f}ms  std={d.std():.2f}ms  "
                  f"p95={np.percentile(d,95):.2f}ms  max={d.max():.2f}ms")
            self.diagnose_pipeline(d, "Stage1→3")
        else:
            print(f"\n  Stage1→Stage3: 데이터 부족")

        if len(self.s3_to_s4_delays) > 5:
            d = np.array(self.s3_to_s4_delays)
            print(f"\n  Stage3→Stage4 (position cmd → joint_states 반영)")
            print(f"    = controller_manager 처리 + CAN 통신 + motor 응답")
            print(f"    mean={d.mean():.2f}ms  std={d.std():.2f}ms  "
                  f"p95={np.percentile(d,95):.2f}ms  max={d.max():.2f}ms")
            self.diagnose_pipeline(d, "Stage3→4")
        else:
            print(f"\n  Stage3→Stage4: 데이터 부족")

        # 전체 추정 지연
        if len(self.s1_to_s3_delays) > 5 and len(self.s3_to_s4_delays) > 5:
            total_mean = (np.mean(self.s1_to_s3_delays) +
                         np.mean(self.s3_to_s4_delays))
            print(f"\n  {'─'*50}")
            print(f"  추정 전체 지연 (mean): {total_mean:.2f}ms")
            if total_mean > 50:
                print(f"  ❌ 지연 큼 (>50ms): 즉각 반응 체감 어려움")
            elif total_mean > 20:
                print(f"  ⚠️  지연 보통 (20~50ms): 개선 필요")
            else:
                print(f"  ✅ 지연 양호 (<20ms)")

        print()

    def get_status(self, stage: str, intervals: np.ndarray) -> str:
        mean = intervals.mean()
        std  = intervals.std()
        drop_rate = self.drop_counts[stage] / max(self.total_counts[stage], 1)

        expected = {
            "stage1": (8, 12),    # 100Hz → 10ms ±2
            "stage2": (8, 12),
            "stage3": (8, 12),
            "stage4": (0.5, 2.5), # 750Hz → 1.33ms ±1
        }
        lo, hi = expected.get(stage, (5, 20))

        if drop_rate > 0.05:
            return f"❌ 드롭 빈번 ({drop_rate*100:.1f}%)"
        elif mean < lo or mean > hi * 2:
            return f"⚠️  주기 이상 (mean={mean:.2f}ms, 예상 {lo}~{hi}ms)"
        elif std > mean * 0.3:
            return f"⚠️  지터 있음 (std={std:.2f}ms)"
        else:
            return f"✅ 정상"

    def diagnose_pipeline(self, delays: np.ndarray, name: str):
        mean = delays.mean()
        p99  = np.percentile(delays, 99)

        if p99 > mean * 3:
            print(f"    ⚠️  간헐적 스파이크: p99={p99:.2f}ms "
                  f"(mean의 {p99/mean:.1f}배)")
            print(f"       → USB 간섭, OS 스케줄링, 또는 IK 발산 의심")
        if mean > 30:
            print(f"    ❌ 평균 지연 큼: {mean:.2f}ms")
            print(f"       → callback 직결 미적용 또는 IK 계산 과부하 의심")
        elif mean > 15:
            print(f"    ⚠️  평균 지연 보통: {mean:.2f}ms")


def main():
    rclpy.init()
    node = LatencyDiagnostics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n\n최종 통계:")
        node.print_stats()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()