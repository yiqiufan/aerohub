#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""pos_cmd_relay.py — AirHunt 执行链适配层核心节点（ROS1 / rospy）。

v3（bspline 时间化出帧，M2 主模式）：
  上游 FSM 每次规划发布一条 bspline/Bspline 到 /planning/bspline（traj_id 严格递增、
  start_time≈发布时刻+replan_time(0.2s)、全形已定）。本模式不再从 pos_cmd 命令流
  切段，而是直接订阅样条，按 non_uniform_bspline.cpp 的精确数学在 Python 端求值，
  以 ~4Hz 定时器对最新轨迹出时间化帧（trajectory_segment JSON 行）发往
  TCP 28502：
    - 单帧全程：样条到达时全形已定，首帧即采样完整轨迹 [0..duration]
      （complete=false；dt 相对样条 start_time、SAMPLE_DT=0.2s，与 traj_server
      的求值域一致），proxy 一次 goal 派发全程、执行期零 modify；每周期重发
      同内容帧（seq 递增）仅为 TCP 丢帧保底，proxy segments[tid] 整体覆盖幂等。
      proxy rebase 的 t0=obj['t_start'] 不随重发刷新，可重组窗口只由点的
      dt 覆盖决定——帧必须一次覆盖全程（增量帧在 age+LEAD 越过已发末点后
      必 rebase None，这正是旧草稿增量出帧被推翻的原因）；
    - /fsm_state（latched）=="FINISH" 锁存 + elapsed>=duration-eps 时发
      complete=true 收尾帧：同一条全轨迹 + 样条精确终点的悬停尾段（末点
      v=a=yaw_dot=0、yaw 保持，HOLD_TAIL=1.2s，t_end 同步延长）——final
      判据不依赖上游恒不发生的 COMPLETED flag；proxy 以 modify 翻转
      is_final（尾段使 rebase 窗口与 p.start<=previous.end() 同时成立，
      eps 默认 0.6 的原因见参数处注释）；modify 漏发/被拒时由 proxy
      TRAJECTORY_EXPIRED 自愈 → final 帧 dispatch_goal 兜底；
    - 每条样条 per-tid 缓存最新 K=3 个（全程帧/final 帧一并裁剪），重规划
      新 tid 到达即切换（proxy 跨段 stop+goal 天然覆盖），同 tid 除 final
      翻转外无中途 modify。
  try-import bspline 失败（无 devel env）或 self_test:=true 时自动退回 v2
  pos_cmd 段缓冲模式（自测回环判据与 M1 完全一致）。

v2（命令流切段，M1 / 降级模式，保留）：
  1) 接管上游 pose_controller 的对外接口：
     - 订阅 /planning/pos_cmd（quadrotor_msgs/PositionCommand）
     - 以相同语义向 /simulator/odom 发布 nav_msgs/Odometry（100Hz，最新命令重发，
       stamp=命令 stamp，姿态由加速度+yaw 构造——逐条复刻 pose_controller.cpp 数学）
     本节点上线即不再启动 pose_controller，上游 FSM/traj_server/waypoint_generator/
     sensor_bridge 感知不到差异。
  2) 采集时间化轨迹段（为 M2 AS2 对接备料）：
     - 按 PositionCommand.trajectory_id 切段（上游每次重规划 id 递增）
     - 段闭合（id 变化或 flag=COMPLETED）后整段序列化为一条 JSON 行
       发往 TCP 127.0.0.1:28502（仓库跨版本代理先例：CAT-ORA 28500 / Swarm 28501）
     - 对端不在线时节流缓存（丢最旧，计数告警），重连后补发
  3) self_test:=true 时内置 TCP 回环服务端做冒烟自测（无需外部对端）。

本文件属适配层新增代码：不 import、不修改上游任何模块；上游只读树零接触。
"""

import json
import math
import socket
import threading
import time
from collections import deque

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import String

try:
    from bspline.msg import Bspline as BsplineMsg
    HAVE_BSPLINE = True
except ImportError:
    BsplineMsg = None
    HAVE_BSPLINE = False

G = 9.81  # 与 pose_controller.cpp 一致的重力常数


# ---------------------------------------------------------------- pose_controller 数学复刻
def odom_quat_from_cmd(ax, ay, az, yaw):
    """复刻 pose_controller.cpp positionCommandCallback 的姿态构造：
    z_body = normalize([ax, ay, az+g])；x_c = [cos yaw, sin yaw, 0]；
    x_body = normalize(x_c - (x_c·z_body)z_body)（退化时用 y_c 兜底）；
    y_body = z_body × x_body；R 列 = [x_body, y_body, z_body]；返回归一化四元数 [w,x,y,z]。
    """
    a_thrust = np.array([ax, ay, az + G], dtype=float)
    z_body = a_thrust / max(np.linalg.norm(a_thrust), 1e-12)
    x_c = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    x_proj = x_c - np.dot(x_c, z_body) * z_body
    if np.linalg.norm(x_proj) < 1e-6:
        y_c = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        x_proj = y_c - np.dot(y_c, z_body) * z_body
        if np.linalg.norm(x_proj) < 1e-6:
            x_body = np.array([1.0, 0.0, 0.0])
        else:
            x_body = x_proj / np.linalg.norm(x_proj)
    else:
        x_body = x_proj / np.linalg.norm(x_proj)
    y_body = np.cross(z_body, x_body)
    y_body = y_body / max(np.linalg.norm(y_body), 1e-12)
    R = np.column_stack([x_body, y_body, z_body])
    return rot_to_quat(R)


def rot_to_quat(R):
    """3x3 旋转矩阵 -> [w,x,y,z]（Shepperd 法，输出归一化）。"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    n = math.sqrt(sum(v * v for v in q))
    return [v / n for v in q]


def yaw_to_quat(yaw):
    return [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]


def quat_mul(a, b):
    """[w,x,y,z] 四元数乘法（M2：局部->world 的 yaw_offset 预旋转）。"""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]


# ---------------------------------------------------------------- NonUniformBspline 精确复刻
class NuBSpline(object):
    """non_uniform_bspline.cpp 的 Python 精确复刻（relay v3 求值端，与
    traj_server 同一数学，保证出帧点与上游命令逐点一致）。
    节点向量同构：n=rows-1、m=n+p+1、u 大小 m+1、u_i=(-p+i)*dt（i<=p）否则
    u_{i-1}+dt；setKnot 直接覆盖（n_/m_ 只依赖 rows/order）；getTimeSum=
    u[m-p]-u[p]；evaluateDeBoorT(t)=evaluateDeBoor(t+u[p])，ub 钳到
    [u[p],u[m-p]]（每样条独立钳，yaw 时长短于 pos 时长时同样适用）。"""

    def __init__(self, pts, order, knot_span):
        self.pts = np.asarray(pts, dtype=float)
        if self.pts.ndim == 1:
            self.pts = self.pts.reshape(-1, 1)
        self.p = int(order)
        rows = self.pts.shape[0]
        self.n = rows - 1
        self.m = self.n + self.p + 1
        self.u = np.zeros(self.m + 1, dtype=float)
        for i in range(self.m + 1):
            if i <= self.p:
                self.u[i] = (-self.p + i) * knot_span
            else:
                self.u[i] = self.u[i - 1] + knot_span
        self._deriv = None

    def set_knot(self, u):
        """C++ setKnot：直接覆盖节点向量；大小必须等于 m+1。"""
        u = np.asarray(u, dtype=float)
        if u.shape[0] != self.m + 1:
            raise ValueError("knot vector size %d != expected %d" % (u.shape[0], self.m + 1))
        self.u = u.copy()

    def time_sum(self):
        """C++ getTimeSum：u[m-p]-u[p]。"""
        return float(self.u[self.m - self.p] - self.u[self.p])

    def eval(self, t):
        """C++ evaluateDeBoorT(t)：ub=clamp(t+u[p], u[p], u[m-p])；
        k 从 p 起 while u[k+1]<ub；d[i]=P.row(k-p+i)，r=1..p、i=p..r 递减
        alpha=(ub-u[i+k-p])/(u[i+1+k-r]-u[i+k-p])，d[i]=(1-alpha)d[i-1]+alpha*d[i]。"""
        ub = float(min(max(t + self.u[self.p], self.u[self.p]), self.u[self.m - self.p]))
        k = self.p
        while k < self.m - self.p and self.u[k + 1] < ub:
            k += 1
        d = self.pts[k - self.p:k - self.p + self.p + 1].copy()
        for r in range(1, self.p + 1):
            for i in range(self.p, r - 1, -1):
                alpha = ((ub - self.u[i + k - self.p]) /
                         (self.u[i + 1 + k - r] - self.u[i + k - self.p]))
                d[i] = (1.0 - alpha) * d[i - 1] + alpha * d[i]
        return d[self.p]

    def derivative(self):
        """C++ getDerivative：ctp[i]=p(P[i+1]-P[i])/(u[i+p+1]-u[i+1])；
        新样条 order=p-1、setKnot(u[1:-1])（knot_span 无实效，构造后被覆盖）。"""
        if self._deriv is None:
            if self.p < 1:
                raise ValueError("cannot differentiate order-0 spline")
            rows, dim = self.pts.shape
            ctp = np.zeros((rows - 1, dim), dtype=float)
            for i in range(rows - 1):
                denom = self.u[i + self.p + 1] - self.u[i + 1]
                ctp[i] = self.p * (self.pts[i + 1] - self.pts[i]) / denom
            child = NuBSpline(ctp, self.p - 1, 1.0)
            child.set_knot(self.u[1:-1])
            self._deriv = child
        return self._deriv


# ---------------------------------------------------------------- TCP 行协议
class TcpSink(object):
    """惰性连接、后台线程发送 JSON 行；断线时队列丢最旧并计数。
    M2：连接建立后先发一行 hello（role=segments），proxy 按角色识别连接用途。
    self_test 回环模式不发 hello（M1 判据按 trajectory_segment 行统计，不受影响）。"""

    def __init__(self, host, port, max_queue, send_hello=False):
        self.host = host
        self.port = port
        self.send_hello = send_hello
        self._q = deque()
        self._lock = threading.Lock()
        self._max = max_queue
        self._closing = False
        self.dropped = 0
        self.sent = 0
        self.connected = False
        self._stop = False
        self._t = threading.Thread(target=self._worker, name="tcp-sink")
        self._t.daemon = True
        self._t.start()

    def send_line(self, obj):
        line = json.dumps(obj, ensure_ascii=False) + "\n"
        with self._lock:
            if len(self._q) >= self._max:
                self._q.popleft()
                self.dropped += 1
                rospy.logwarn_throttle(5.0, "tcp sink queue full, dropped oldest (total dropped=%d)", self.dropped)
            self._q.append(line.encode("utf-8"))

    def _worker(self):
        sock = None
        while not self._stop:
            if sock is None:
                try:
                    sock = socket.create_connection((self.host, self.port), timeout=1.0)
                    sock.settimeout(None)
                    self.connected = True
                    rospy.loginfo("tcp sink connected %s:%d", self.host, self.port)
                    if self.send_hello:
                        sock.sendall((json.dumps({"type": "hello", "role": "segments", "v": 2}) + "\n").encode("utf-8"))
                except Exception:
                    sock = None
                    self.connected = False
                    time.sleep(2.0)
                    continue
            try:
                while True:
                    if self._closing:
                        break  # 关停中：残余行由 close() 主线程同步直发
                    with self._lock:
                        if not self._q:
                            break
                        data = self._q.popleft()
                    sock.sendall(data)
                    self.sent += 1
                time.sleep(0.05)  # 已连接但无数据时让路，避免 CPU 忙等
            except Exception:
                rospy.logwarn("tcp sink lost connection, will reconnect")
                try:
                    sock.close()
                except Exception:
                    pass
                sock = None
                self.connected = False
                time.sleep(2.0)

    def close(self):
        # 同步冲刷：主线程直接发残余行。不依赖 worker——rospy 关停风暴中后台线程
        # 可能被饿死（M1 冒烟实证：最后一段 hold 尾段恰在 2.0s 冲刷窗口内丢失）。
        self._closing = True  # worker 停止取新行；已 pop 未发的行仍由 worker 送达，不会重复
        deadline = time.time() + 2.0
        while time.time() < deadline:
            with self._lock:
                lines = list(self._q)
                self._q.clear()
            if not lines:
                break
            try:
                s = socket.create_connection((self.host, self.port), timeout=1.0)
                for line in lines:
                    s.sendall(line)
                    self.sent += 1
                s.close()
            except Exception:
                self.dropped += len(lines)
                break
            time.sleep(0.02)
        self._stop = True


class OdomFeed(object):
    """M2：真实 odom 回流通道（同端口的第二条连接，hello role=odom）。
    as2_exec_proxy 解锁回流后逐行推 drone0/odom 局部 ENU JSON；本类换算到
    ROS world ENU（+origin 平移、+yaw_offset 预旋转）供 odom_tick 发布。
    断线自动重连；回流到位前 odom 保持 M1 命令回显行为。"""

    def __init__(self, host, port, origin, yaw_offset):
        self.host = host
        self.port = port
        self.origin = origin
        self.yaw_offset = yaw_offset
        self.lock = threading.Lock()
        self.real = None  # dict(p, q, v, stamp)：world ENU
        self.lines = 0
        self.bad = 0
        self._stop = False
        self._t = threading.Thread(target=self._worker, name="odom-feed")
        self._t.daemon = True
        self._t.start()

    def _worker(self):
        while not self._stop:
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
            except Exception:
                rospy.loginfo_throttle(10.0, "odom feed waiting for proxy on %s:%d", self.host, self.port)
                if self._stop:
                    break
                time.sleep(2.0)
                continue
            try:
                sock.settimeout(None)
                sock.sendall((json.dumps({"type": "hello", "role": "odom", "v": 2}) + "\n").encode("utf-8"))
                rospy.loginfo("odom feed connected %s:%d", self.host, self.port)
                buf = ""
                while not self._stop:
                    data = sock.recv(65536)
                    if not data:
                        break
                    buf += data.decode("utf-8", errors="replace")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        if line.strip():
                            self.on_line(line)
            except Exception:
                pass
            finally:
                try:
                    sock.close()
                except Exception:
                    pass
            rospy.logwarn("odom feed lost, will reconnect")
            if self._stop:
                break
            time.sleep(2.0)

    def on_line(self, line):
        try:
            obj = json.loads(line)
        except ValueError:
            self.bad += 1
            return
        if obj.get("type") != "odom":
            return
        q_off = quat_mul(quat_from_yaw(self.yaw_offset), obj["q"])
        with self.lock:
            self.real = {
                "p": [obj["p"][0] + self.origin[0],
                      obj["p"][1] + self.origin[1],
                      obj["p"][2] + self.origin[2]],
                "q": q_off,
                "v": obj["v"],
                "stamp": float(obj["stamp"]),
            }
            self.lines += 1
        rospy.loginfo_throttle(15.0, "real odom flowing (lines=%d)", self.lines)

    def close(self):
        self._stop = True


def quat_from_yaw(yaw):
    """与 yaw_to_quat 相同；独立命名便于 OdomFeed 语义阅读。"""
    return yaw_to_quat(yaw)


class LoopbackServer(object):
    """self_test 用：本地回环服务端，收 JSON 行并统计。"""

    def __init__(self, port):
        self.port = port
        self.lines = 0
        self.segments = 0
        self.points = 0
        self._stop = False
        srv_ready = threading.Event()
        self._t = threading.Thread(target=self._worker, args=(srv_ready,), name="loopback")
        self._t.daemon = True
        self._t.start()
        srv_ready.wait(3.0)

    def _worker(self, srv_ready):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.port))
        srv.listen(8)
        srv.settimeout(0.2)
        srv_ready.set()
        # 每连接一线程：close() 冲刷用新连接直发尾段，必须能与常驻 worker 连接并存
        while not self._stop:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            t = threading.Thread(target=self._serve, args=(conn,), name="loopback-conn")
            t.daemon = True
            t.start()
        srv.close()

    def _serve(self, conn):
        conn.settimeout(0.5)
        buf = ""
        try:
            while not self._stop:
                try:
                    data = conn.recv(65536)
                except socket.timeout:
                    continue
                if not data:
                    break
                buf += data.decode("utf-8", errors="replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    if not line.strip():
                        continue
                    self.lines += 1
                    try:
                        obj = json.loads(line)
                        if obj.get("type") == "trajectory_segment":
                            self.segments += 1
                            self.points += obj.get("n_points", 0)
                            rospy.loginfo(
                                "[loopback] segment seq=%s traj_id=%s points=%d t=[%.3f..%.3f]",
                                obj.get("seq"), obj.get("trajectory_id"),
                                obj.get("n_points", 0), obj.get("t_start", -1), obj.get("t_end", -1))
                    except ValueError:
                        rospy.logwarn("[loopback] non-json line")
        finally:
            try:
                conn.close()
            except Exception:
                pass

    def wait_idle(self, timeout=2.0, quiet=0.3):
        """等连接线程把已收到的行统计完（recv 异步，summary 不能抢跑）。"""
        deadline = time.time() + timeout
        last = -1
        stable_since = time.time()
        while time.time() < deadline:
            if self.lines != last:
                last = self.lines
                stable_since = time.time()
            elif time.time() - stable_since >= quiet:
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self._stop = True


# ---------------------------------------------------------------- 主节点
class PosCmdRelay(object):

    def __init__(self):
        self.init_x = rospy.get_param("~init_x", 0.0)
        self.init_y = rospy.get_param("~init_y", 0.0)
        self.init_z = rospy.get_param("~init_z", 0.0)
        self.init_yaw = rospy.get_param("~init_yaw", 0.0)
        self.odom_topic = rospy.get_param("~odom_topic", "/simulator/odom")
        self.cmd_topic = rospy.get_param("~cmd_topic", "/planning/pos_cmd")
        self.frame_id = rospy.get_param("~frame_id", "world")
        self.odom_period = rospy.get_param("~odom_period", 0.01)  # 100Hz，同 pose_controller
        self.tcp_host = rospy.get_param("~tcp_host", "127.0.0.1")
        self.tcp_port = int(rospy.get_param("~tcp_port", 28502))
        self.tcp_queue = int(rospy.get_param("~tcp_queue", 16))
        self.self_test = bool(rospy.get_param("~self_test", False))
        # --- M2 新参数 ---
        # live 帧周期（v2 段内增量推送）；self_test 恒关，保证 M1 冒烟判据
        # （回环按 trajectory_segment 行统计）不受 live 帧影响。0=关。
        self.live_period = 0.0 if self.self_test else float(rospy.get_param("~live_period", 0.5))
        # 真实 odom 局部->world 换算：origin=起飞点世界坐标（init_x/init_y 即
        # 起点；z 独立配，PX4 局部 z0=地面、世界 hover z 与局部 z 恒等时取 0）。
        self.world_origin_z = float(rospy.get_param("~world_origin_z", 0.0))
        self.world_yaw_offset = float(rospy.get_param("~world_yaw_offset", 0.0))
        enable_feed = (not self.self_test) and bool(rospy.get_param("~odom_feed", True))

        # --- v3 bspline 出帧参数（self_test 恒走 v2 回环判据）---
        self.bspline_topic = rospy.get_param("~bspline_topic", "/planning/bspline")
        self.fsm_topic = rospy.get_param("~fsm_topic", "/fsm_state")
        self.bs_emit_period = float(rospy.get_param("~bspline_emit_period", 0.25))
        self.bs_sample_dt = float(rospy.get_param("~bspline_sample_dt", 0.2))
        self.bs_hold_tail = float(rospy.get_param("~bspline_hold_tail", 1.2))
        # eps 默认 0.6（旧草稿 0.05 的教训）：modify 硬约束新路径
        # p.start ∈ (previous.start, previous.end()]（timeline.hpp TL:59），
        # 而 p.start = proxy 派发时刻 now+LEAD、previous.end = t_start+duration
        # （非 final 全程帧无尾段）。eps=0.05 时 final 帧最早在
        # elapsed≈duration-0.05 才发出，链上再加 emit 周期(0.25s)后
        # p.start≈duration+0.05~0.35 必越过 previous.end() 被拒；
        # eps=0.6 时 p.start≈duration-0.45，留 ~0.55s 裕量。
        self.bs_finish_eps = float(rospy.get_param("~bspline_finish_eps", 0.6))
        self.bs_keep = int(rospy.get_param("~bspline_keep", 3))
        self.use_bspline = HAVE_BSPLINE and (not self.self_test)
        if not HAVE_BSPLINE and not self.self_test:
            rospy.logwarn("bspline.msg import failed -> fallback to v2 pos_cmd segment mode")

        # --- 自测回环 ---
        self.loopback = LoopbackServer(self.tcp_port) if self.self_test else None

        # --- odom 状态（初始=init_state_*，语义同 pose_controller）---
        self.have_cmd = False
        self.last_stamp = rospy.Time.now()
        self.pos = [self.init_x, self.init_y, self.init_z]
        self.vel = [0.0, 0.0, 0.0]
        self.quat = yaw_to_quat(self.init_yaw)
        self.yaw_dot = 0.0

        # --- v2 段缓冲 ---
        self.seg_seq = 0
        self.cur_id = None
        self.seg_t0 = None
        self.seg_points = []

        # --- v3 bspline 派生状态（per-tid，单帧全程）---
        self.bs_cache = {}        # tid -> {order,traj_id,start_time,knots,pos_pts,yaw_pts,yaw_dt}
        self.bs_latest_tid = None
        self.bs_frame_sent = {}   # tid -> 非 final 全程帧缓存（重发用）
        self.bs_final_sent = {}   # tid -> final 收尾帧缓存（重发用）
        self.bs_finish_pending = False
        self.bs_frames_sent = 0

        self.odom_pub = rospy.Publisher(self.odom_topic, Odometry, queue_size=1)
        rospy.Subscriber(self.cmd_topic, PositionCommand, self.cmd_cb, queue_size=50)
        if self.use_bspline:
            rospy.Subscriber(self.bspline_topic, BsplineMsg, self.bspline_cb, queue_size=10)
            rospy.Subscriber(self.fsm_topic, String, self.fsm_cb, queue_size=2)
            rospy.Timer(rospy.Duration(self.bs_emit_period), self.emit_bspline)
        self.sink = TcpSink(self.tcp_host, self.tcp_port, self.tcp_queue,
                            send_hello=not self.self_test)
        self.odom_feed = (OdomFeed(self.tcp_host, self.tcp_port,
                                   (self.init_x, self.init_y, self.world_origin_z),
                                   self.world_yaw_offset)
                          if enable_feed else None)
        self.last_live_t = None
        rospy.Timer(rospy.Duration(self.odom_period), self.odom_tick)
        rospy.loginfo(
            "pos_cmd_relay up: mode=%s odom=%s cmd=%s tcp=%s:%d self_test=%s "
            "live=%.2fs odom_feed=%s init=(%.3f,%.3f,%.3f,yaw=%.3f)"
            + (" bspline=%s fsm=%s emit=%.2fs sample=%.2fs tail=%.2fs" if self.use_bspline else ""),
            "bspline-v3" if self.use_bspline else "poscmd-v2",
            self.odom_topic, self.cmd_topic, self.tcp_host, self.tcp_port,
            self.self_test, self.live_period, self.odom_feed is not None,
            self.init_x, self.init_y, self.init_z, self.init_yaw,
            *((self.bspline_topic, self.fsm_topic, self.bs_emit_period,
               self.bs_sample_dt, self.bs_hold_tail) if self.use_bspline else ()))

    # ---- 命令流 -> odom 状态 +（v2）段缓冲 ----
    def cmd_cb(self, cmd):
        stamp = cmd.header.stamp if cmd.header.stamp else rospy.Time.now()
        # odom 状态更新（pose_controller 语义：位置=命令位置，姿态=加速度+yaw，twist=命令速度）
        self.pos = [cmd.position.x, cmd.position.y, cmd.position.z]
        self.vel = [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z]
        self.quat = odom_quat_from_cmd(cmd.acceleration.x, cmd.acceleration.y,
                                       cmd.acceleration.z, cmd.yaw)
        self.yaw_dot = cmd.yaw_dot
        self.last_stamp = stamp
        if not self.have_cmd:
            self.have_cmd = True
            rospy.loginfo("first position_cmd received, init phase over")
        if self.use_bspline:
            # v3：段缓冲停用，出帧走样条求值（cmd 流只保留 odom 状态语义）
            return

        # 段逻辑：trajectory_id 变化 = 新段（上游每次重规划 id 递增）
        t = stamp.to_sec()
        if self.cur_id is None:
            self.cur_id = cmd.trajectory_id
            self.seg_t0 = t
        elif cmd.trajectory_id != self.cur_id:
            self.close_segment(t_end_prev=self.seg_points[-1]["dt"] if self.seg_points else 0.0)
            self.cur_id = cmd.trajectory_id
            self.seg_t0 = t
        self.seg_points.append({
            "dt": round(t - self.seg_t0, 6),
            "p": [cmd.position.x, cmd.position.y, cmd.position.z],
            "v": [cmd.velocity.x, cmd.velocity.y, cmd.velocity.z],
            "a": [cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z],
            "yaw": round(cmd.yaw, 6),
            "yaw_dot": round(cmd.yaw_dot, 6),
            "flag": int(cmd.trajectory_flag),
        })
        # M2 段内增量帧：proxy 与上游同段并行消费（不等段闭合，消掉整段滞后）。
        if self.live_period > 0.0:
            if self.last_live_t is None or t - self.last_live_t >= self.live_period:
                self.last_live_t = t
                self.emit_segment(t_end_prev=self.seg_points[-1]["dt"], live=True)

    def close_segment(self, t_end_prev):
        self.emit_segment(t_end_prev=t_end_prev, live=False)

    def emit_segment(self, t_end_prev, live):
        if not self.seg_points:
            return
        self.seg_seq += 1
        obj = {
            "type": "trajectory_segment",
            "seq": self.seg_seq,
            "trajectory_id": int(self.cur_id),
            "t_start": round(self.seg_t0, 6),
            "t_end": round(self.seg_t0 + t_end_prev, 6),
            "n_points": len(self.seg_points),
            "complete": bool(self.seg_points[-1]["flag"] == PositionCommand.TRAJECTORY_STATUS_COMPLETED),
            "live": bool(live),
            "points": self.seg_points,
        }
        self.sink.send_line(obj)
        if live:
            rospy.loginfo_throttle(5.0, "segment live seq=%d traj_id=%s points=%d",
                                   self.seg_seq, obj["trajectory_id"], obj["n_points"])
        else:
            rospy.loginfo("segment closed seq=%d traj_id=%s points=%d dur=%.2fs",
                          self.seg_seq, obj["trajectory_id"], obj["n_points"], t_end_prev)
            self.seg_points = []

    # ---- v3：bspline 缓存 / FSM FINISH 锁存 / 定时出帧 ----
    def bspline_cb(self, msg):
        if not self.use_bspline:
            return
        tid = int(msg.traj_id)
        if self.bs_latest_tid is not None and tid <= self.bs_latest_tid:
            return  # 上游 traj_id 严格递增；乱序/重发丢弃（同 traj_server bsplineCallback）
        self.bs_cache[tid] = {
            "order": int(msg.order),
            "traj_id": tid,
            "start_time": msg.start_time.to_sec(),
            "knots": [float(v) for v in msg.knots],
            "pos_pts": [[float(p.x), float(p.y), float(p.z)] for p in msg.pos_pts],
            "yaw_pts": [float(v) for v in msg.yaw_pts],
            "yaw_dt": float(msg.yaw_dt),
        }
        self.bs_latest_tid = tid
        self.bs_frame_sent.pop(tid, None)
        self.bs_final_sent.pop(tid, None)
        # 只留最新 K 个 tid 的缓存与派生状态
        keep = {tid - i for i in range(self.bs_keep)}
        for old in list(self.bs_cache.keys()):
            if old not in keep:
                self.bs_cache.pop(old, None)
                self.bs_frame_sent.pop(old, None)
                self.bs_final_sent.pop(old, None)
        rospy.loginfo("bspline cached tid=%d order=%d pos_pts=%d knots=%d yaw_pts=%d "
                      "yaw_dt=%.3f start=%.3f", tid, msg.order, len(msg.pos_pts),
                      len(msg.knots), len(msg.yaw_pts), msg.yaw_dt, msg.start_time.to_sec())

    def fsm_cb(self, msg):
        if not self.use_bspline:
            return
        if msg.data == "FINISH" and not self.bs_finish_pending:
            self.bs_finish_pending = True  # 锁存（同 recording.py 语义：FINISH 单向）
            rospy.loginfo("fsm FINISH latched (bspline final gate armed)")

    def eval_point(self, pos_s, vel_s, acc_s, yaw_s, yawdot_s, t, duration, yaw_dur):
        """样条时间 t（0 基）处的轨迹点；t>=duration 钳制末点（同 traj_server：
        v=a=yaw_dot=0 持续发），yaw 按 yaw 样条自身时长独立钳。"""
        if t >= duration:
            pos = pos_s.eval(duration)
            vel = np.zeros(3)
            acc = np.zeros(3)
            yaw_dot = 0.0
        else:
            pos = pos_s.eval(t)
            vel = vel_s.eval(t)
            acc = acc_s.eval(t)
            yaw_dot = float(yawdot_s.eval(min(t, yaw_dur))[0])
        yaw = float(yaw_s.eval(min(t, yaw_dur))[0])
        return {
            "dt": round(t, 6),
            "p": [round(float(pos[0]), 6), round(float(pos[1]), 6), round(float(pos[2]), 6)],
            "v": [round(float(vel[0]), 6), round(float(vel[1]), 6), round(float(vel[2]), 6)],
            "a": [round(float(acc[0]), 6), round(float(acc[1]), 6), round(float(acc[2]), 6)],
            "yaw": round(yaw, 6),
            "yaw_dot": round(yaw_dot, 6),
            "flag": 0,
        }

    def sample_span(self, pos_s, vel_s, acc_s, yaw_s, yawdot_s, t_from, t_to,
                    duration, yaw_dur):
        """[t_from, t_to] 按 SAMPLE_DT 格点采样（k 索引对齐，浮点零漂移）。"""
        pts = []
        if t_to < t_from - 1e-9:
            return pts
        k0 = int(round(t_from / self.bs_sample_dt))
        k1 = int(math.floor((t_to + 1e-9) / self.bs_sample_dt))
        for k in range(k0, k1 + 1):
            t = k * self.bs_sample_dt
            if t > t_to + 1e-9:
                break
            pts.append(self.eval_point(pos_s, vel_s, acc_s, yaw_s, yawdot_s,
                                       t, duration, yaw_dur))
        return pts

    def build_segment(self, tid, t_start, t_end, points, complete):
        self.seg_seq += 1
        return {
            "type": "trajectory_segment",
            "seq": self.seg_seq,
            "trajectory_id": int(tid),
            "t_start": round(t_start, 6),
            "t_end": round(t_end, 6),
            "n_points": len(points),
            "complete": bool(complete),
            "live": True,
            "points": points,
        }

    def emit_bspline(self, _event):
        if not self.use_bspline:
            return
        tid = self.bs_latest_tid
        if tid is None:
            return
        cache = self.bs_cache.get(tid)
        if cache is None:
            return

        # final 帧已缓存：每周期重发（seq 递增、内容不变）。proxy
        # segments[tid] 整体覆盖幂等；episode 结束由 proxy LAND 链收尾，
        # 本节点关停才停发。
        if tid in self.bs_final_sent:
            self.send_frame_copy(self.bs_final_sent[tid])
            return

        now_t = rospy.get_rostime().to_sec()
        t_start = cache["start_time"]
        elapsed = now_t - t_start

        try:
            pos_s = NuBSpline(cache["pos_pts"], cache["order"], 0.1)
            pos_s.set_knot(np.asarray(cache["knots"], dtype=float))
            vel_s = pos_s.derivative()
            acc_s = vel_s.derivative()
            yaw_s = NuBSpline(cache["yaw_pts"], 3, cache["yaw_dt"])
            yawdot_s = yaw_s.derivative()
        except Exception as error:  # noqa: BLE001
            rospy.logwarn_throttle(5.0, "bspline build failed tid=%s: %s", tid, error)
            return
        duration = pos_s.time_sum()
        yaw_dur = yaw_s.time_sum()

        if self.bs_finish_pending and elapsed >= duration - self.bs_finish_eps:
            self.emit_bspline_final(tid, t_start, pos_s, vel_s, acc_s, yaw_s,
                                    yawdot_s, duration, yaw_dur)
            return

        # 非 final：单帧全程 [0..duration]（complete=false），缓存后每周期重发。
        # start_time≈未来 0.2s（replan_time）时 elapsed<0 照发：proxy rebase
        # 对 age<0 照样成立（shift=age+LEAD 可能 <0，首点 dt=0 仍是首个
        # dt>shift 的点），goal 先派发、到点即飞。
        frame = self.bs_frame_sent.get(tid)
        if frame is None:
            points = self.sample_span(pos_s, vel_s, acc_s, yaw_s, yawdot_s,
                                      0.0, duration, duration, yaw_dur)
            if len(points) < 2:
                # duration < SAMPLE_DT 的退化样条：validate 需 ≥2 点，防御。
                return
            frame = self.build_segment(tid, t_start, t_start + duration,
                                       points, complete=False)
            self.bs_frame_sent[tid] = frame
            rospy.loginfo("bspline full frame seq=%d tid=%s points=%d dur=%.2fs "
                          "(single-span)", frame["seq"], tid, frame["n_points"],
                          duration)
        self.send_frame_copy(frame)
        rospy.loginfo_throttle(5.0, "bspline live tid=%s points=%d elapsed=%.2f dur=%.2f",
                               tid, frame["n_points"], elapsed, duration)

    def emit_bspline_final(self, tid, t_start, pos_s, vel_s, acc_s, yaw_s,
                           yawdot_s, duration, yaw_dur):
        """final 收尾帧：全轨迹 [0..duration] + 样条精确终点悬停尾段 +
        complete=true。尾段起点必须取 pos_s.eval(duration) 的精确终点而非
        最后格点（duration 常为非格点值，如 7.57s，最后格点 7.4 会留下
        0.34m 跳变）；duration 恰在格点上时原地替换去重（validate 要求
        dt 严格递增）。'segment closed' 日志字样与 v2 对齐（phase E 依赖）。"""
        points = self.sample_span(pos_s, vel_s, acc_s, yaw_s, yawdot_s,
                                  0.0, duration, duration, yaw_dur)
        end_pos = pos_s.eval(duration)
        end_pt = {
            "dt": round(duration, 6),
            "p": [round(float(end_pos[0]), 6), round(float(end_pos[1]), 6),
                  round(float(end_pos[2]), 6)],
            "v": [0.0, 0.0, 0.0],
            "a": [0.0, 0.0, 0.0],
            "yaw": round(float(yaw_s.eval(min(duration, yaw_dur))[0]), 6),
            "yaw_dot": 0.0,
            "flag": 0,
        }
        if abs(points[-1]["dt"] - end_pt["dt"]) < 1e-6:
            points[-1] = end_pt  # duration 恰在格点上：去重（v/a/yaw_dot 置零）
        else:
            points.append(end_pt)
        t_s = duration + self.bs_sample_dt
        while t_s <= duration + self.bs_hold_tail + 1e-9:
            points.append({
                "dt": round(t_s, 6),
                "p": list(end_pt["p"]),
                "v": [0.0, 0.0, 0.0],
                "a": [0.0, 0.0, 0.0],
                "yaw": end_pt["yaw"],
                "yaw_dot": 0.0,
                "flag": 0,
            })
            t_s += self.bs_sample_dt
        frame = self.build_segment(tid, t_start, t_start + duration + self.bs_hold_tail,
                                   points, complete=True)
        self.bs_final_sent[tid] = frame
        self.sink.send_line(frame)
        self.bs_frames_sent += 1
        rospy.loginfo("segment closed (bspline final) seq=%d tid=%s points=%d "
                      "dur=%.2fs tail=%.2fs", frame["seq"], tid, frame["n_points"],
                      duration, self.bs_hold_tail)

    def send_frame_copy(self, frame):
        """缓存帧重发：seq 递增、内容不变。"""
        out = dict(frame)
        self.seg_seq += 1
        out["seq"] = self.seg_seq
        self.sink.send_line(out)
        self.bs_frames_sent += 1

    # ---- odom 定时发布（100Hz；M2 有真实回流用实测位姿，否则 M1 命令回显）----
    def odom_tick(self, _event):
        msg = Odometry()
        real = None
        if self.odom_feed is not None:
            with self.odom_feed.lock:
                real = dict(self.odom_feed.real) if self.odom_feed.real else None
        if real is not None:
            # M2 真实位姿模式：AS2 实测 odom（已换算 world ENU），stamp 用实测戳。
            msg.header.stamp = rospy.Time.from_sec(max(0.0, real["stamp"]))
            pos, quat, vel = real["p"], real["q"], real["v"]
        else:
            if self.odom_feed is not None:
                # M2 门控：proxy 已连接但真值未放行（AS2 起飞完成前不回流）。
                # 此时不发布也不回显命令——FSM 停在 INIT 等第一帧真值，避免
                # 命令回显让 FSM 在飞机离地前就开环起跑（SPIN/PLAN 会从
                # 地面/回显位姿起规划，AS2 首段连续性必拒）。
                return
            # M1 初始模式：初始位姿/命令回显（真实回流到位前的桥接）。
            msg.header.stamp = self.last_stamp
            pos, quat, vel = self.pos, self.quat, self.vel
        msg.header.frame_id = self.frame_id
        msg.pose.pose.position.x = pos[0]
        msg.pose.pose.position.y = pos[1]
        msg.pose.pose.position.z = pos[2]
        msg.pose.pose.orientation.w = quat[0]
        msg.pose.pose.orientation.x = quat[1]
        msg.pose.pose.orientation.y = quat[2]
        msg.pose.pose.orientation.z = quat[3]
        msg.twist.twist.linear.x = vel[0]
        msg.twist.twist.linear.y = vel[1]
        msg.twist.twist.linear.z = vel[2]
        msg.twist.twist.angular.z = self.yaw_dot
        self.odom_pub.publish(msg)

    def shutdown(self):
        # 收尾：闭合当前轨迹/段并输出统计
        try:
            if self.use_bspline:
                tid = self.bs_latest_tid
                if tid is not None and tid not in self.bs_final_sent:
                    frame = self.bs_frame_sent.get(tid)
                    if frame is not None:
                        # 只有全程帧缓存时升级为 complete=true（关停收尾语义）。
                        out = dict(frame)
                        out["complete"] = True
                        self.send_frame_copy(out)
                        rospy.loginfo("segment closed (bspline shutdown fallback) seq=%d tid=%s points=%d",
                                      out["seq"], tid, out["n_points"])
            else:
                self.close_segment(t_end_prev=self.seg_points[-1]["dt"] if self.seg_points else 0.0)
        except Exception:
            pass
        self.sink.close()  # 先冲刷残余段行（≤2s），再打统计
        if self.odom_feed is not None:
            self.odom_feed.close()
            rospy.loginfo("odom feed summary: lines=%d bad=%d real=%s",
                          self.odom_feed.lines, self.odom_feed.bad,
                          self.odom_feed.real is not None)
        if self.use_bspline:
            rospy.loginfo("relay summary: mode=bspline-v3 tids=%d frames=%d tcp_sent=%d "
                          "tcp_dropped=%d connected=%s",
                          len(self.bs_cache), self.bs_frames_sent, self.sink.sent,
                          self.sink.dropped, self.sink.connected)
        else:
            rospy.loginfo("relay summary: segments=%d tcp_sent=%d tcp_dropped=%d connected=%s",
                          self.seg_seq, self.sink.sent, self.sink.dropped, self.sink.connected)
        if self.loopback is not None:
            self.loopback.wait_idle()  # 等末行 recv 完再打统计
            rospy.loginfo("loopback summary: lines=%d segments=%d points=%d",
                          self.loopback.lines, self.loopback.segments, self.loopback.points)
            self.loopback.close()


def main():
    rospy.init_node("pos_cmd_relay")
    relay = PosCmdRelay()
    rospy.on_shutdown(relay.shutdown)
    rospy.spin()


if __name__ == "__main__":
    main()
