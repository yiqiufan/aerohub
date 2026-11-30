#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""as2_exec_proxy.py — AirHunt M2 执行桥 v2（ROS2 Humble / rclpy，纯新增适配层）。

通道（与 pos_cmd_relay v2 配对，TCP 28502，本节点为服务端）：
  - relay 的段连接（先发 hello role=segments）→ 本节点收 trajectory_segment JSON 行
    （M2 live 快照帧 + closed 终版帧，字段契约见 relay README）；
  - relay 的 OdomFeed 连接（先发 hello role=odom）→ 本节点向其回流 AS2 实测 odom，
    **原始局部 ENU 值**（不做任何 origin/yaw 换算——world 变换全部由 relay 的
    init_x/init_y/world_origin_z/world_yaw_offset 参数承担）。
    放行门控：仅在起飞完成（SETTLE 起）后开始回流；此前一帧不发，
    relay 端“已连接但真值未到 → 不发布也不回显”，上游 FSM 停在 INIT 等真值。

自举（v2 关键变化）：origin 不再依赖首段（首段要等 FSM 规划，而 FSM 规划要等
真值回流，真值回流要等起飞——链条互锁）。v2 改为纯参数引导：
  origin = (init_x, init_y)（与 relay/launch 同源），takeoff_height 为独立参数。
  首段到达时仅做一致性核对（段首点 xy vs origin，>2m 告警）。

时间基（v3-clock 修正，2026-11-28 实测定案）：本节点内部状态机（relay t_start、
age/STALE、超时、settle）全部墙钟（use_sim_time 强制 False）；但 build_path 出口的
generated_at/valid_from 两枚时间戳必须换 /clock 域——AS2 全栈 use_sim_time=True，
timeline.validate 以 /clock 仿真钟比对这两枚时间戳（首飞 10 连拒根因：墙钟
generated 比 AS2 now 超前 → "future generation timestamp"）。/clock 由
platform_clock_bridge 独家发布（实测单源 50Hz、BEST_EFFORT/VOLATILE，=
AirSim 仿真钟：墙钟量级、单调零回跳、比墙钟慢 ~0.2–0.3%）。样本新鲜度门
2s，断流即停派发并告警（不静默降级）。

AS2 侧对接（全部本仓既有接口，零改动）：
  - /drone0/follow_timed_path（uav_planner_interfaces/FollowTimedPath）+ modify 服务
    follow_timed_path/_behavior/modify（FollowTimedPath_SendGoal，request.goal=Goal）；
  - arm/offboard：/drone0/set_arming_state、/drone0/set_offboard_mode（std_srvs/SetBool）；
  - Takeoff/Land：/drone0/TakeoffBehavior、/drone0/LandBehavior（as2_msgs action）；
  - 状态：/drone0/platform/info；回流源：/drone0/sensor_measurements/odom。

语义映射（DESIGN.md §5 + follow_path_extended/timeline.hpp 实读定论）：
  - trajectory_id → 全局递增 revision（首个 goal=1，此后每次派发 +1）；
  - 末点 flag==TRAJECTORY_STATUS_COMPLETED → is_final；
  - frame_id = <vehicle>/odom（fixed vehicle-local ENU，绝不用移动 TF）；
    AirHunt pos_cmd 是 planner 世界 ENU → 局部 = 世界 − origin（z 偏 world_z_offset）；
  - 重定基（关键）：goal 首点连续性比对的是 AS2 **实际位姿**（continuity 0.15m），
    modify 边界比对的是上一条已发路径在新 start 时刻的采样。因此：
    * 跨段：stop → **立即**派发新 goal（等待只会让首点沿规划曲线远去、
      与实际位姿失配加大；replan_time τ≈0 时首点≈规划真值 ≈ 实际悬停位）；
    * 段内 live 快照 → modify（窗口 start≤previous.end 天然满足）；
  - validate 硬校验：revision>0 严格递增、generated_at≤now 且 ≤valid_from、
    start>now 严格、首点 t==0、点 t 严格递增 → rebase 用 dt>shift 严格选点，
    dt=0 前插精确插值点，rest[0].dt>0。

编排（内置 mission 状态机，复刻本仓 flowpilot_single/mission.py 的 AS2 调用形态）：
  等代理链路 → arm（重试上限）→ offboard → Takeoff → settle → 派发（goal/modify/
  跨段 stop+goal 分流）→ final 段 result → Land → 等 disarm（Land 失败绝不在空中
  解除武装）→ offboard 释放诊断 → 写状态文件退出。
"""
import json
import math
import os
import queue
import socket
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger
from as2_msgs.action import Land, Takeoff
from as2_msgs.msg import PlatformInfo
from uav_planner_interfaces.action import FollowTimedPath
from uav_planner_interfaces.action._follow_timed_path import FollowTimedPath_SendGoal
from uav_planner_interfaces.msg import TimedTrajectoryPoint

LEAD = 0.2            # valid_from 领先 /clock 样本时刻（validate 要求 start>now
                      # 严格；须覆盖样本陈旧(≤24ms)+goal 链路时延(≤50ms)+抖动）
GEN_SAFETY = 0.1      # generated_at 回退余量（validate 要求 generated<=now 严格）
CLOCK_FRESH_S = 2.0   # /clock 样本新鲜度门（超龄视为断流，停派发并告警）
MIN_MODIFY_GAP = 0.4  # 同段两次 modify 最小间隔（live 帧节流）
STALE_AFTER = 2.0     # 段龄超过（段长+该值）视为过期丢弃
FINAL_RESULT_TIMEOUT = 60.0
REJECT_FAIL_LIMIT = 10          # follow goal 连续被拒次数上限
MISSION_TIMEOUT_DEFAULT = 300.0
# 真值回流放行态：起飞成功（SETTLE）后才开始向 relay 回流 odom。
ODOM_RELEASE_STATES = frozenset({
    'SETTLE', 'DISPATCH', 'FLYING', 'WAIT_FINAL',
    'LAND', 'WAIT_DISARM', 'OFFBOARD_RELEASE',
})
PRE_FLIGHT_STATES = ('WAIT_LINK', 'ARM', 'OFFBOARD', 'TAKEOFF', 'SETTLE')
MAX_SEGMENTS_KEPT = 8


def lerp_point(a, b, frac):
    """relay 点对象线性插值（yaw 走最短角）。frac∈[0,1] 从 a 到 b。"""
    out = {}
    for key in ('p', 'v', 'a'):
        out[key] = [a[key][i] + frac * (b[key][i] - a[key][i]) for i in range(3)]
    wrap = math.remainder(b['yaw'] - a['yaw'], 2.0 * math.pi)
    out['yaw'] = a['yaw'] + frac * wrap
    out['yaw_dot'] = a['yaw_dot'] + frac * (b['yaw_dot'] - a['yaw_dot'])
    out['flag'] = b['flag']
    return out


class _FmtLogger:
    """rclpy logger 兼容层：RcutilsLogger 只收单参 message，
    这里支持 printf 风格（msg % args），与 rclcpp 风格调用兼容。"""

    def __init__(self, inner):
        self._inner = inner
        self._thr_at = {}

    def _throttle(self, key, period, emit):
        now = time.monotonic()
        last = self._thr_at.get(key)
        if last is not None and now - last < period:
            return
        self._thr_at[key] = now
        emit()

    def _fmt(self, msg, args):
        if not args:
            return msg
        try:
            return msg % args
        except (TypeError, ValueError):
            return f'{msg} {args}'

    def info(self, msg, *args):
        self._inner.info(self._fmt(msg, args))

    def warn(self, msg, *args):
        self._inner.warn(self._fmt(msg, args))

    def error(self, msg, *args):
        self._inner.error(self._fmt(msg, args))

    def debug(self, msg, *args):
        self._inner.debug(self._fmt(msg, args))

    def info_throttle(self, period, msg, *args):
        self._throttle(('i', msg), period,
                       lambda: self._inner.info(self._fmt(msg, args)))

    def warn_throttle(self, period, msg, *args):
        self._throttle(('w', msg), period,
                       lambda: self._inner.warn(self._fmt(msg, args)))

    def error_throttle(self, period, msg, *args):
        self._throttle(('e', msg), period,
                       lambda: self._inner.error(self._fmt(msg, args)))


class ExecProxy(Node):

    def __init__(self):
        super().__init__('airhunt_as2_exec_proxy')
        self._fmt_logger = _FmtLogger(Node.get_logger(self))
        self.get_logger = lambda: self._fmt_logger  # noqa: E731 — printf 风格兼容
        # 全链墙钟：强制 use_sim_time=False（若 launch/CLI 传了 true 也压回）。
        try:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
        except Exception as error:  # noqa: BLE001 — 参数已被锁定时的兜底
            self.get_logger().warn('use_sim_time pin failed: %s', error)
        p = self.declare_parameters('', [
            ('vehicle', 'drone0'),
            ('tcp_host', '0.0.0.0'),
            ('tcp_port', 28502),
            ('init_x', -1.04),
            ('init_y', 11.68),
            ('world_z_offset', 0.0),
            ('max_speed', 2.0),
            ('takeoff_height', 3.0),
            ('takeoff_speed', 0.5),
            ('land_speed', 0.5),
            ('settle_s', 3.0),
            ('mission_timeout', MISSION_TIMEOUT_DEFAULT),
            ('status_file', '/tmp/airhunt-m2/proxy-status.json'),
            ('odom_send_period', 0.02),
        ])
        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.vehicle = get('vehicle')
        self.tcp_host, self.tcp_port = get('tcp_host'), int(get('tcp_port'))
        self.origin = [float(get('init_x')), float(get('init_y'))]
        self.world_z_offset = float(get('world_z_offset'))
        self.max_speed = float(get('max_speed'))
        self.takeoff_height = float(get('takeoff_height'))
        self.takeoff_speed = float(get('takeoff_speed'))
        self.land_speed = float(get('land_speed'))
        self.settle_s = float(get('settle_s'))
        self.mission_timeout = float(get('mission_timeout'))
        self.status_file = get('status_file')
        self.odom_send_period = float(get('odom_send_period'))

        # ---- 状态机与数据面（惰性字段全部显式初始化）----
        self.state = 'WAIT_LINK'
        self.error = None
        self.boot_at = time.monotonic()
        self.segments = {}            # trajectory_id -> 最新段对象（live 快照整体覆盖）
        self.seg_queue = queue.Queue()
        self.last_modify_at = 0.0
        self.active_tid = None        # 已被行为服务器接受的活动段
        self.dispatched = {}          # trajectory_id -> 已派发的点数
        self.revision = 0             # 全局递增 revision（validate 拒绝 0，首个 goal=1）
        self.final_dispatched = False
        self._final_since = None      # final 派发时刻（monotonic），超时兜底用
        self.action_result = None     # dict(success, reason, revision)
        self.settle_until = 0.0
        self.land_started = False
        self.flight_done = False
        self.reject_streak = 0
        self.switch_target = None     # 跨段切换目标 tid
        self.switch_stop_pending = False
        self.switch_stop_done = False
        self._first_seg_checked = False
        self.arm_attempts = 0
        self.disarm_wait_until = None
        self.offboard_release_done = False
        self.land_error = None
        self.disarmed = False
        self.disarm_skipped = False
        self.stats = dict(segments_seen=0, live_frames=0, dispatches=0, modifies=0,
                          stops=0, rejected=0, odom_sent=0, dropped_segments=[])

        # ---- ROS 接口 ----
        self.platform = None
        self.platform_at = 0.0
        self.odom_msg = None
        self._sim_t = None            # 最新 /clock 样本值（AS2 仿真钟，秒）
        self._sim_rx = 0.0            # 样本到达时刻（monotonic，新鲜度判据）
        self.create_subscription(PlatformInfo, f'/{self.vehicle}/platform/info',
                                 self.on_platform, qos_profile_sensor_data)
        self.create_subscription(Odometry, f'/{self.vehicle}/sensor_measurements/odom',
                                 self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock',
                                 self.on_clock, qos_profile_sensor_data)
        self.arm_client = self.create_client(SetBool, f'/{self.vehicle}/set_arming_state')
        self.offboard_client = self.create_client(SetBool, f'/{self.vehicle}/set_offboard_mode')
        self.stop_client = self.create_client(
            Trigger, f'/{self.vehicle}/follow_timed_path/_behavior/stop')
        self.takeoff_action = ActionClient(self, Takeoff, f'/{self.vehicle}/TakeoffBehavior')
        self.land_action = ActionClient(self, Land, f'/{self.vehicle}/LandBehavior')
        self.follow_action = ActionClient(self, FollowTimedPath,
                                          f'/{self.vehicle}/follow_timed_path')
        self.modify_client = self.create_client(
            FollowTimedPath_SendGoal, f'/{self.vehicle}/follow_timed_path/_behavior/modify')

        self.pending = None           # (名字, future)
        self.goal_handle = None
        self._goal_generation = 0

        # ---- TCP 服务端（28502）----
        self.conns_lock = threading.Lock()
        self.seg_conn = None
        self.odom_conn = None
        self.odom_send_lock = threading.Lock()
        self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_sock.bind((self.tcp_host, self.tcp_port))
        self.server_sock.listen(4)
        threading.Thread(target=self.accept_loop, name='tcp-accept', daemon=True).start()

        # ---- 定时器 ----
        self.tick_timer = self.create_timer(0.05, self.tick)
        self.odom_timer = self.create_timer(self.odom_send_period, self.odom_tick)
        self.status_at = 0.0
        self.write_status()
        self.get_logger().info(
            'as2_exec_proxy v3 up: tcp=%s:%d vehicle=%s origin=%s takeoff_height=%.2f '
            'max_speed=%.2f world_z_offset=%.2f status=%s',
            self.tcp_host, self.tcp_port, self.vehicle, self.origin,
            self.takeoff_height, self.max_speed, self.world_z_offset, self.status_file)

    # ================================================== TCP 数据面
    def accept_loop(self):
        while True:
            try:
                conn, addr = self.server_sock.accept()
            except OSError:
                return
            threading.Thread(target=self.serve_conn, args=(conn, addr),
                             name='tcp-conn', daemon=True).start()

    def _recv_line(self, conn):
        buf = b''
        while not buf.endswith(b'\n'):
            chunk = conn.recv(4096)
            if not chunk:
                return None
            buf += chunk
            if len(buf) > 65536:
                raise ValueError('hello line too long')
        return buf.decode('utf-8', errors='replace').strip()

    def serve_conn(self, conn, addr):
        try:
            conn.settimeout(5.0)
            hello = self._recv_line(conn)
            if hello is None:
                conn.close()
                return
            role = json.loads(hello).get('role')
            conn.settimeout(None)
            if role == 'segments':
                with self.conns_lock:
                    old, self.seg_conn = self.seg_conn, conn
                if old is not None:
                    try:
                        old.close()
                    except OSError:
                        pass
                self.get_logger().info('segments link from %s', addr)
                self.read_segments(conn)
            elif role == 'odom':
                with self.conns_lock:
                    old, self.odom_conn = self.odom_conn, conn
                if old is not None:
                    try:
                        old.close()
                    except OSError:
                        pass
                self.get_logger().info('odom feed link from %s', addr)
                # v2：不再发 origin 行（world 变换全在 relay 参数侧）。
                # 发一条握手确认便于对端日志；relay 的 on_line 只认 type=odom，会忽略。
                self.send_odom_line({'type': 'hello_ack', 'v': 2})
                # 本连接只写不读；挂住等待对端关闭。
                try:
                    while conn.recv(4096):
                        pass
                except OSError:
                    pass
            else:
                self.get_logger().warn('unknown hello role from %s: %r', addr, hello)
                conn.close()
        except Exception as error:  # noqa: BLE001 — 连接线程顶层兜底
            self.get_logger().warn('tcp conn error %s: %s', addr, error)
            try:
                conn.close()
            except OSError:
                pass

    def read_segments(self, conn):
        buf = ''
        try:
            while True:
                data = conn.recv(262144)
                if not data:
                    break
                buf += data.decode('utf-8', errors='replace')
                while '\n' in buf:
                    line, buf = buf.split('\n', 1)
                    if not line.strip():
                        continue
                    try:
                        obj = json.loads(line)
                    except ValueError:
                        self.get_logger().warn('bad segment json dropped')
                        continue
                    if obj.get('type') == 'trajectory_segment':
                        self.seg_queue.put(obj)
        except OSError:
            pass
        with self.conns_lock:
            if self.seg_conn is conn:
                self.seg_conn = None
        self.get_logger().warn('segments link lost')

    def send_odom_line(self, obj):
        with self.conns_lock:
            conn = self.odom_conn
        if conn is None:
            return False
        try:
            with self.odom_send_lock:
                conn.sendall((json.dumps(obj) + '\n').encode('utf-8'))
            return True
        except OSError:
            with self.conns_lock:
                if self.odom_conn is conn:
                    self.odom_conn = None
            return False

    # ================================================== ROS 回调
    def on_platform(self, msg):
        self.platform, self.platform_at = msg, time.monotonic()

    def on_odom(self, msg):
        self.odom_msg = msg

    def odom_tick(self):
        # 放行门控：SETTLE（起飞成功悬停）之前一帧不发——FSM 停在 INIT 等真值。
        if self.state not in ODOM_RELEASE_STATES:
            return
        msg = self.odom_msg
        if msg is None:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        # 原始局部 ENU 值直喂；world 换算（+origin、yaw 预旋转）全在 relay 参数侧。
        obj = {
            'type': 'odom',
            'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
            'p': [p.x, p.y, p.z],
            'q': [q.w, q.x, q.y, q.z],
            'v': [v.x, v.y, v.z],
        }
        if self.send_odom_line(obj):
            self.stats['odom_sent'] += 1

    def fresh_platform(self):
        return self.platform is not None and time.monotonic() - self.platform_at < 1.0

    # ================================================== 派发数学
    def rebase(self, obj, now):
        """重定基：valid_from=now+LEAD，段点平移 −(age+LEAD)，dt=0 精确插值。
        返回 (local 点列表, is_final) 或 None（段已耗尽/点不足）。
        局部 = planner 世界 − origin（z 再减 world_z_offset）。"""
        pts = obj['points']
        t0, t_end = float(obj['t_start']), float(obj['t_end'])
        age = now - t0
        if age > (t_end - t0) + STALE_AFTER or len(pts) < 2:
            return None
        shift = age + LEAD
        idx = None
        for i, pt in enumerate(pts):
            if pt['dt'] > shift:  # 严格大于：保证 rest[0].dt>0（validate 要求严格递增）
                idx = i
                break
        if idx is None:
            return None
        ox, oy = self.origin

        def to_local(pt, dt):
            return dict(dt=round(dt, 6),
                        p=[pt['p'][0] - ox, pt['p'][1] - oy,
                           pt['p'][2] - self.world_z_offset],
                        v=pt['v'], a=pt['a'],
                        yaw=pt['yaw'], yaw_dot=pt['yaw_dot'], flag=pt['flag'])

        if idx == 0:
            head = to_local(pts[0], 0.0)
            rest = [to_local(pt, pt['dt'] - shift) for pt in pts[1:]]
        else:
            prev, nxt = pts[idx - 1], pts[idx]
            frac = (shift - prev['dt']) / max(1e-9, nxt['dt'] - prev['dt'])
            mixed = lerp_point(to_local(prev, prev['dt'] - shift),
                               to_local(nxt, nxt['dt'] - shift), frac)
            head = dict(dt=0.0, **{k: mixed[k] for k in ('p', 'v', 'a', 'yaw', 'yaw_dot', 'flag')})
            rest = [to_local(pt, pt['dt'] - shift) for pt in pts[idx:]]
        if len(rest) < 1:
            return None
        return [head] + rest, bool(obj['complete'])

    def build_path(self, local_points, is_final):
        if not self.as2_clock_ready():
            raise RuntimeError('build_path: /clock sample unavailable or stale')
        path = FollowTimedPath.Goal().path
        path.interface_version = 1
        path.task_id = 'airhunt-m2'
        path.vehicle_id = self.vehicle
        self.revision += 1
        path.revision = self.revision
        path.frame_id = f'{self.vehicle}/odom'
        path.valid_fields = 7
        path.max_speed = self.max_speed
        path.is_final = bool(is_final)
        # generated_at/valid_from 用 /clock 域（AS2 use_sim_time=True，timeline
        # validate 以仿真钟比对；墙钟时间戳会被 "future generation timestamp" 拒）。
        as2_t = self.as2_now()
        generated = as2_t - GEN_SAFETY
        valid_from = as2_t + LEAD
        ns = round(generated * 1e9)
        path.generated_at.sec, path.generated_at.nanosec = divmod(ns, 1000000000)
        ns = round(valid_from * 1e9)
        path.valid_from.sec, path.valid_from.nanosec = divmod(ns, 1000000000)
        for pt in local_points:
            point = TimedTrajectoryPoint()
            ns = round(pt['dt'] * 1e9)
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(ns, 1000000000)
            point.position.x, point.position.y, point.position.z = map(float, pt['p'])
            point.velocity.x, point.velocity.y, point.velocity.z = map(float, pt['v'])
            point.acceleration.x, point.acceleration.y, point.acceleration.z = map(float, pt['a'])
            point.yaw = float(pt['yaw'])
            path.points.append(point)
        return path

    # ================================================== 派发
    def newest_dispatchable(self, now):
        """按 tid 降序找第一条可重定基的段；返回 (tid, (points, final)) 或 None。"""
        for tid in sorted(self.segments, reverse=True):
            rebased = self.rebase(self.segments[tid], now)
            if rebased is not None:
                return tid, rebased
        return None

    def dispatch_goal(self, tid, rebased, now):
        points, is_final = rebased
        # v3 首点重锚定：goal 验收唯一动态门 = 首点 vs actual pose ≤0.15
        # （FPE:68-78，只查位置，v/a/yaw 不参与）。rebase 首点是 relay 全程
        # 帧起点（上游信念），与实测位姿可差到分米级；odom 非 None 时用
        # 当前实测局部 ENU 直写首点位置（其余字段原样；路径内部相邻点距
        # 无检查）。仅 goal——modify 边界连续性查 previous 采样点，锚
        # actual 反而破坏。
        odom = self.odom_msg
        if odom is not None:
            pos = odom.pose.pose.position
            head = dict(points[0])
            head['p'] = [pos.x, pos.y, pos.z]
            points = [head] + points[1:]
        goal = FollowTimedPath.Goal()
        goal.path = self.build_path(points, is_final)
        self.get_logger().info('dispatch goal tid=%s rev=%d points=%d final=%s',
                               tid, self.revision, len(points), is_final)
        self.pending = ('follow_goal', self.follow_action.send_goal_async(goal))
        self._goal_generation += 1
        generation = self._goal_generation
        self.pending[1].add_done_callback(
            lambda future: self.goal_accepted(future, tid, generation))
        self.active_tid = tid
        self.dispatched[tid] = len(points)
        self.stats['dispatches'] += 1
        if is_final:
            self.final_dispatched = True
            self._final_since = time.monotonic()

    def goal_accepted(self, future, tid, generation):
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001
            self.fail(f'follow goal failed: {error}')
            return
        if generation != self._goal_generation:
            return
        if not handle.accepted:
            self.stats['rejected'] += 1
            self.reject_streak += 1
            self.get_logger().warn('follow goal rejected (tid=%s streak=%d)',
                                   tid, self.reject_streak)
            self.active_tid = None
            self.pending = None
            if self.reject_streak >= REJECT_FAIL_LIMIT:
                self.fail('follow goal rejected repeatedly')
            return
        self.reject_streak = 0
        self.goal_handle = handle
        self.pending = None
        if self.state == 'DISPATCH':
            self.state = 'FLYING'
        handle.get_result_async().add_done_callback(self.follow_result)

    def follow_result(self, future):
        try:
            result = future.result().result
            self.action_result = dict(success=bool(result.success),
                                      reason=str(result.reason),
                                      revision=int(result.revision))
        except Exception as error:  # noqa: BLE001
            self.action_result = dict(success=False, reason=f'exception:{error}',
                                      revision=self.revision)
        self.get_logger().info('follow result: %s', self.action_result)

    def dispatch_modify(self, tid, rebased, now):
        points, is_final = rebased
        if tid != self.active_tid:
            return False
        # v3 final-only 门：单帧全程方案下重发帧点数不变，旧"点数增长"门
        # 会把 final 尾段路径（rebase 后仅剩 ~10 点）拒掉；modify 只保留
        # 一个用途——把活跃段翻转为 final。MIN_MODIFY_GAP 保留。
        if not (is_final and not self.final_dispatched):
            return False
        if now - self.last_modify_at < MIN_MODIFY_GAP:
            return False
        request = FollowTimedPath_SendGoal.Request()
        request.goal = FollowTimedPath.Goal()
        request.goal.path = self.build_path(points, is_final)
        self.last_modify_at = now
        self.dispatched[tid] = len(points)
        self.stats['modifies'] += 1
        if is_final:
            self.final_dispatched = True
            self._final_since = time.monotonic()
        self.get_logger().info('dispatch modify tid=%s rev=%d points=%d final=%s',
                               tid, self.revision, len(points), is_final)
        self.pending = ('modify', self.modify_client.call_async(request))
        self.pending[1].add_done_callback(
            lambda future: self.modify_done(future, tid))
        return True

    def modify_done(self, future, tid):
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001
            self.get_logger().warn('modify call failed tid=%s: %s', tid, error)
            if self.pending is not None and self.pending[0] == 'modify':
                self.pending = None
            return
        if self.pending is not None and self.pending[0] == 'modify':
            self.pending = None
        if not response.accepted:
            self.stats['rejected'] += 1
            self.get_logger().warn('modify rejected tid=%s (live snapshot window?)', tid)

    def segment_switch(self, tid):
        """跨段：stop（Trigger）后用新 goal 替换（stop 应答回来才发 goal）。"""
        self.get_logger().info('segment switch %s->%s: stop then new goal',
                               self.active_tid, tid)
        self.switch_stop_pending = True
        self.stats['stops'] += 1
        self.call_when_ready(self.stop_client, Trigger.Request(), 'stop',
                             on_done=self._switch_stop_done_cb)

    def _switch_stop_done_cb(self):
        self.switch_stop_pending = False
        self.switch_stop_done = True

    # ================================================== 服务/动作封装
    def call_when_ready(self, client, request, name, on_done=None):
        if not client.service_is_ready():
            return False
        future = client.call_async(request)
        self.pending = (name, future)
        future.add_done_callback(
            lambda future: self._service_done(future, name, on_done))
        return True

    def _service_done(self, future, name, on_done):
        try:
            response = future.result()
            self.get_logger().info('service %s done: %r', name,
                                   getattr(response, 'success', response))
        except Exception as error:  # noqa: BLE001
            self.get_logger().warn('service %s failed: %s', name, error)
        if self.pending is not None and self.pending[0] == name:
            self.pending = None
        if on_done is not None:
            try:
                on_done()
            except Exception:  # noqa: BLE001
                pass

    def takeoff_request(self):
        goal = Takeoff.Goal()
        goal.takeoff_height = self.takeoff_height
        goal.takeoff_speed = self.takeoff_speed
        self.get_logger().info('takeoff height=%.2f speed=%.2f',
                               self.takeoff_height, self.takeoff_speed)
        self.pending = ('takeoff', self.takeoff_action.send_goal_async(goal))
        self.pending[1].add_done_callback(self.takeoff_accepted)

    def takeoff_accepted(self, future):
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001
            self.fail(f'takeoff goal failed: {error}')
            return
        if not handle.accepted:
            self.fail('takeoff rejected')
            return
        self.pending = ('takeoff_result', handle.get_result_async())
        self.pending[1].add_done_callback(self.takeoff_result)

    def takeoff_result(self, future):
        try:
            result = future.result().result
            if not result.takeoff_success:
                self.fail('takeoff failed')
                return
        except Exception as error:  # noqa: BLE001
            self.fail(f'takeoff result error: {error}')
            return
        self.pending = None
        self.state = 'SETTLE'
        self.settle_until = time.monotonic() + self.settle_s
        self.get_logger().info('takeoff done, settling %.1fs (odom release open)',
                               self.settle_s)

    def land_request(self):
        goal = Land.Goal()
        goal.land_speed = self.land_speed
        self.get_logger().info('land speed=%.2f', self.land_speed)
        self.land_started = True
        self.pending = ('land', self.land_action.send_goal_async(goal))
        self.pending[1].add_done_callback(self.land_accepted)

    def land_accepted(self, future):
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001
            self.land_error = f'land goal failed: {error}'
            self.pending = None
            self.state = 'WAIT_DISARM'
            return
        if not handle.accepted:
            self.land_error = 'land rejected'
            self.pending = None
            self.state = 'WAIT_DISARM'
            return
        self.pending = ('land_result', handle.get_result_async())
        self.pending[1].add_done_callback(self.land_result)

    def land_result(self, future):
        try:
            result = future.result().result
            self.land_error = None if result.land_success else f'land_success={result.land_success}'
        except Exception as error:  # noqa: BLE001
            self.land_error = f'land result error: {error}'
        self.pending = None
        self.state = 'WAIT_DISARM'

    # ================================================== 状态机
    def tick(self):
        now_wall = time.monotonic()
        if (self.error is None and self.state != 'DONE'
                and now_wall - self.boot_at > self.mission_timeout):
            self.fail(f'mission timeout {self.mission_timeout:.0f}s')
        self.pump_segments()
        handler = {
            'WAIT_LINK': self.tick_wait_link,
            'ARM': self.tick_arm,
            'OFFBOARD': self.tick_offboard,
            'TAKEOFF': None,               # 动作回调驱动
            'SETTLE': self.tick_settle,
            'DISPATCH': self.tick_dispatch,
            'FLYING': self.tick_dispatch,
            'WAIT_FINAL': self.tick_wait_final,
            'LAND': self.tick_land,
            'WAIT_DISARM': self.tick_wait_disarm,
            'OFFBOARD_RELEASE': self.tick_offboard_release,
        }.get(self.state)
        if handler is not None:
            try:
                handler(now_wall)
            except Exception as error:  # noqa: BLE001 — tick 异常不得挌死节点
                self.get_logger().error('tick(%s) raised: %s', self.state, error)
                if self.state in ('DISPATCH', 'FLYING', 'WAIT_FINAL', 'SETTLE',
                                  'TAKEOFF') and not self.land_started:
                    self.fail(f'tick error: {error}')
        if now_wall - self.status_at > 1.0:
            self.write_status()

    def pump_segments(self):
        while True:
            try:
                obj = self.seg_queue.get_nowait()
            except queue.Empty:
                return
            tid = obj['trajectory_id']
            if tid not in self.segments:
                self.stats['segments_seen'] += 1
                if not self._first_seg_checked:
                    self._first_seg_checked = True
                    p0 = obj['points'][0]['p']
                    delta = math.hypot(p0[0] - self.origin[0], p0[1] - self.origin[1])
                    if delta > 2.0:
                        self.get_logger().warn(
                            'first segment start (%.2f, %.2f) is %.2fm from origin '
                            '(%.2f, %.2f) — check init_x/init_y',
                            p0[0], p0[1], delta, self.origin[0], self.origin[1])
                    else:
                        self.get_logger().info(
                            'first segment start matches origin (delta=%.2fm)', delta)
            if obj.get('live'):
                self.stats['live_frames'] += 1
            self.segments[tid] = obj
            # 防膨胀：只保留最近 8 个 tid（newest_dispatchable 按 tid 降序，安全）。
            while len(self.segments) > MAX_SEGMENTS_KEPT:
                oldest = min(self.segments)
                self.segments.pop(oldest)
                self.dispatched.pop(oldest, None)

    def tick_wait_link(self, _now_wall):
        with self.conns_lock:
            linked = self.seg_conn is not None
        if linked:
            self.state = 'ARM'
            self.get_logger().info(
                'relay link up (origin=%s takeoff_height=%.2f), arming',
                self.origin, self.takeoff_height)

    def tick_arm(self, _now_wall):
        if not self.fresh_platform():
            return
        if self.platform.armed:
            self.state = 'OFFBOARD'
            return
        if self.arm_attempts >= 30:
            self.fail('arm attempts exhausted')
            return
        if self.pending is None:
            if self.call_when_ready(self.arm_client, SetBool.Request(data=True), 'arm'):
                self.arm_attempts += 1

    def tick_offboard(self, _now_wall):
        if not self.fresh_platform():
            return
        if self.pending is not None:
            return
        if self.platform.offboard:
            self.state = 'TAKEOFF'
            self.takeoff_request()
            return
        self.call_when_ready(self.offboard_client, SetBool.Request(data=True), 'offboard')

    def tick_settle(self, _now_wall):
        if time.monotonic() < self.settle_until:
            return
        self.state = 'DISPATCH'
        self.get_logger().info('settle done, dispatching trajectories')

    def tick_dispatch(self, now_wall):
        if self.pending is not None:
            return
        if not self.as2_clock_ready():
            self.get_logger().warn_throttle(
                5.0, '/clock stale/absent (%s) — hold dispatch',
                'no sample' if self._sim_t is None else
                'age %.1fs' % (time.monotonic() - self._sim_rx))
            return
        now = self.clock_seconds()
        # WAIT_FINAL 入口：final 已派发且仍有活动段 → 等待 action 结果。
        if self.final_dispatched and self.active_tid is not None:
            self.state = 'WAIT_FINAL'
            return
        # 自愈：非 final 段收到 action 结果（如 TRAJECTORY_EXPIRED）→ 行为已回 idle，
        # modify 永拒，必须清态重新 goal。
        if self.action_result is not None:
            self.get_logger().warn('non-final action result %s — re-dispatch',
                                   self.action_result)
            self.goal_handle = None
            self.active_tid = None
            self.action_result = None
            self.final_dispatched = False
            self.last_modify_at = 0.0
            self.switch_target = None
            self.switch_stop_pending = False
            self.switch_stop_done = False
            self.state = 'DISPATCH'
        pick = self.newest_dispatchable(now)
        if pick is None:
            if self.segments:
                self.get_logger().info_throttle(
                    5.0, 'no dispatchable segment yet (stale/exhausted): tids=%s',
                    sorted(self.segments))
            return
        tid, rebased = pick
        if self.active_tid is None:
            self.dispatch_goal(tid, rebased, now)
            return
        if tid != self.active_tid:
            self.tick_switch(tid, now)
            return
        self.dispatch_modify(tid, rebased, now)

    def tick_switch(self, tid, now):
        # 跨段：目标变了且 stop 未发过 → 发 stop；stop 应答未回 → 等待。
        if self.switch_target != tid:
            self.switch_target = tid
            if not self.switch_stop_done and not self.switch_stop_pending:
                self.segment_switch(tid)
                return
        if self.switch_stop_pending or not self.switch_stop_done:
            return
        seg = self.segments.get(tid)
        rebased = self.rebase(seg, now) if seg is not None else None
        if rebased is None:
            # 等待期间目标段耗尽 → 行为已被 stop、清态回主逻辑挑最新段。
            self.switch_target = None
            self.switch_stop_done = False
            self.active_tid = None
            self.goal_handle = None
            return
        self.goal_handle = None
        self.active_tid = None
        self.action_result = None
        self.final_dispatched = False
        self.last_modify_at = 0.0
        self.dispatch_goal(tid, rebased, now)
        self.switch_target = None
        self.switch_stop_done = False

    def tick_wait_final(self, now_wall):
        if self.action_result is not None:
            if not self.action_result['success']:
                self.get_logger().warn('final path result not success: %s — landing anyway',
                                       self.action_result)
            self.state = 'LAND'
            return
        since = self._final_since if self._final_since is not None else now_wall
        if now_wall - since > FINAL_RESULT_TIMEOUT:
            self.get_logger().warn('final path result timeout — landing anyway')
            self.state = 'LAND'
            return
        if (self.pending is None and self.segments
                and self.as2_clock_ready()):
            self.pump_modifies_final(self.clock_seconds())

    def tick_land(self, _now_wall):
        # v3-clock 修复：LAND 此前 handler=None 且 land_request() 全文无调用点，
        # fail-safe 后飞机悬停武装永不落地（land_started=false 根因）。
        if self.pending is not None or self.land_started:
            return
        if not self.fresh_platform():
            return
        if not self.platform.armed:
            self.get_logger().info('LAND: platform already disarmed — skip land')
            self.state = 'WAIT_DISARM'
            return
        self.land_request()

    def pump_modifies_final(self, now):
        """final 已派发后，同段若还有更长的 live 快照（未含 CLOSED 终版），继续 extend。"""
        pick = self.newest_dispatchable(now)
        if pick is None:   # 全段 stale/exhausted（final 短段收尾时常态）——不 extend
            return
        tid, rebased = pick
        if tid == self.active_tid and rebased is not None:
            self.dispatch_modify(tid, rebased, now)

    def tick_wait_disarm(self, _now_wall):
        if self.fresh_platform() and not self.platform.armed:
            self.disarmed = True
            self.state = 'OFFBOARD_RELEASE'
            return
        if self.disarm_wait_until is None:
            self.disarm_wait_until = time.monotonic() + 20.0
        if self.pending is None and self.land_error is None:
            # Land 成功但平台武装位尚未翻转：显式解除武装一次。
            if self.call_when_ready(self.arm_client, SetBool.Request(data=False), 'disarm'):
                return
        if time.monotonic() > self.disarm_wait_until:
            # Land 失败时绝不在空中解除武装——保持 armed 让操作者看到。
            self.disarm_skipped = bool(self.land_error)
            self.state = 'OFFBOARD_RELEASE'

    def tick_offboard_release(self, _now_wall):
        if self.pending is None and not self.offboard_release_done:
            if self.call_when_ready(self.offboard_client, SetBool.Request(data=False),
                                    'offboard_release'):
                self.offboard_release_done = True
                return
            self.offboard_release_done = True  # 服务不在也无妨，诊断性调用
        if self.pending is None:
            self.flight_done = True
            self.write_status()
            self.get_logger().info('mission complete: %s', self.summary())
            self.state = 'DONE'

    # ================================================== 状态文件与退出
    def clock_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_clock(self, msg):
        self._sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9
        self._sim_rx = time.monotonic()

    def as2_now(self):
        """AS2 仿真钟当前估计（/clock 最新样本）。调用方须先过 as2_clock_ready()。"""
        return self._sim_t

    def as2_clock_ready(self):
        return (self._sim_t is not None
                and time.monotonic() - self._sim_rx < CLOCK_FRESH_S)

    def fail(self, message):
        self.error = str(message)
        self.get_logger().error(str(message))
        self.write_status()
        if self.state in ('DISPATCH', 'FLYING', 'WAIT_FINAL', 'SETTLE') and not self.land_started:
            self.state = 'LAND'
        elif (self.state == 'TAKEOFF' and not self.land_started
              and self.fresh_platform() and self.platform.armed):
            self.state = 'LAND'

    def summary(self):
        return dict(state=self.state, error=self.error,
                    origin=self.origin, takeoff_height=self.takeoff_height,
                    active_tid=self.active_tid, revision=self.revision,
                    final_dispatched=self.final_dispatched,
                    action_result=self.action_result,
                    land_started=self.land_started,
                    land_error=self.land_error,
                    sim_clock=dict(
                        t=None if self._sim_t is None else round(self._sim_t, 3),
                        age=(None if self._sim_t is None else
                             round(time.monotonic() - self._sim_rx, 3))),
                    disarmed=self.disarmed,
                    disarm_skipped=self.disarm_skipped,
                    flight_done=self.flight_done,
                    stats=self.stats)

    def write_status(self):
        self.status_at = time.monotonic()
        try:
            parent = os.path.dirname(self.status_file)
            if parent:
                os.makedirs(parent, exist_ok=True)
            tmp = self.status_file + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as handle:
                json.dump(self.summary(), handle, ensure_ascii=False, indent=1)
            os.replace(tmp, self.status_file)
        except OSError as error:
            self.get_logger().warn('write_status failed: %s', error)


def main(args=None):
    rclpy.init(args=args)
    node = ExecProxy()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        while rclpy.ok():
            if node.state == 'DONE':
                break
            if node.error is not None and node.state in PRE_FLIGHT_STATES:
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        node.fail('interrupted (SIGINT)')
    # 错误落入飞行态时给 LAND/DISARM 流程最多 60s 收尾。
    deadline = time.monotonic() + 60.0
    while rclpy.ok() and node.state != 'DONE' and time.monotonic() < deadline:
        if node.error is not None and node.state in PRE_FLIGHT_STATES:
            break
        time.sleep(0.1)
    exit_code = 2 if node.error is not None else 0
    node.write_status()
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception:  # noqa: BLE001 — 关闭期重复 shutdown 的兜底
        pass
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
