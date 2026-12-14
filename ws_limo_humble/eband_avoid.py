#!/usr/bin/env python3
"""
eband_avoid.py  -  Global path(A* + Elastic Band) + 장애물 회피 Local path

eband_planner.py와 같은 폴더에 두고 실행한다 (그 파일의 함수들을 가져다 씀).
Q1(장애물 없음)도 이 파일 하나로 그대로 주행된다. 장애물이 안 보이면 global path만 따라간다.

[전체 흐름]
 1) Global path : eband_planner.py와 동일. 저장된 지도(/map)에서 A*로 한 바퀴 초기 경로 → Elastic Band 최적화.
 2) 장애물 인식 : /scan 점을 map 좌표로 바꾼 뒤, '지도에 있는 벽에서 일정 거리 이상 떨어진 점'만
                 새 장애물로 본다. 여러 스캔에 걸쳐 반복해서 보인 점만 인정해서 노이즈를 거른다.
 3) 충돌 검사   : 지금 따라가는 경로의 앞쪽 check_len[m] 구간이 장애물과 obs_clear[m]보다 가까우면 충돌로 판단.
 4) Local path  : 충돌이 예상되면 로봇~장애물 뒤 rejoin[m] 지점까지만 작은 지도를 잘라서
                    - A*  : 벽 + 장애물을 피하는 우회 경로를 찾고
                    - Elastic Band : 수축력(짧고 부드럽게) + 벽·장애물 반발력(안전거리)으로 다듬는다.
                 우회 경로 뒤에 원래 global path를 이어 붙여 Nav2 controller(Pure Pursuit)에 다시 보낸다.
                 우회 경로가 계속 안전하면 바꾸지 않는다(경로가 흔들리지 않게).
"""
import math
from collections import deque

import numpy as np
import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped, Twist, Point, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import SpeedLimit
from tf2_ros import Buffer, TransformListener

from eband_planner import (wall_distance, astar, snap_to_free, initial_loop,
                           elastic_band, open_from_robot, path_length)


# ============================================================ 공통 도구
def arc_length(p):
    """경로 시작점부터 각 점까지의 누적 거리"""
    if len(p) < 2:
        return np.zeros(len(p))
    return np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])


def resample_open(p, ds):
    """열린 경로를 간격 ds로 균일하게 다시 찍기 (양 끝점 유지)"""
    s = arc_length(p)
    if s[-1] < 1e-6:
        return p.copy()
    n = max(2, int(math.ceil(s[-1] / ds)) + 1)
    t = np.linspace(0.0, s[-1], n)
    return np.column_stack([np.interp(t, s, p[:, 0]), np.interp(t, s, p[:, 1])])


def min_dist_to_points(path, pts):
    """경로의 각 점에서 가장 가까운 장애물 점까지의 거리"""
    if len(pts) == 0 or len(path) == 0:
        return np.full(len(path), np.inf)
    d = np.full(len(path), np.inf)
    for i in range(0, len(pts), 2000):                       # 메모리 아끼려고 나눠서 계산
        chunk = pts[i:i + 2000]
        dd = np.hypot(path[:, None, 0] - chunk[None, :, 0], path[:, None, 1] - chunk[None, :, 1])
        d = np.minimum(d, dd.min(axis=1))
    return d


# ============================================================ 지도 정리
def despeckle(free, max_cells):
    """트랙 안에 떠 있는 작은 점(매핑 잡음)을 지운다: 크기가 max_cells보다 작은 '못 가는 칸' 덩어리 → 갈 수 있는 칸"""
    h, w = free.shape
    occ = ~free
    seen = np.zeros_like(occ)
    out = free.copy()
    occ_l, seen_l = occ.ravel(), seen.ravel()
    for start in np.flatnonzero(occ_l).tolist():
        if seen_l[start]:
            continue
        comp = [start]
        seen_l[start] = True
        q = deque([start])
        big = False
        while q:
            i = q.popleft()
            r, c = divmod(i, w)
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w:
                        j = nr * w + nc
                        if occ_l[j] and not seen_l[j]:
                            seen_l[j] = True
                            q.append(j)
                            if not big:
                                comp.append(j)
                                if len(comp) > max_cells:
                                    big = True
        if not big:
            rr, cc = np.divmod(np.array(comp), w)
            out[rr, cc] = True
    return out


def load_map_file(yaml_path):
    """map_saver로 저장한 .yaml + .pgm 지도 읽기 → (free, res, ox, oy)"""
    import os
    import yaml
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_path = meta['image']
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
    with open(img_path, 'rb') as f:
        raw = f.read()
    # PGM(P5) 헤더 읽기
    toks, pos = [], 0
    while len(toks) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while raw[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        st = pos
        while not raw[pos:pos + 1].isspace():
            pos += 1
        toks.append(raw[st:pos])
    pos += 1
    w, h, maxv = int(toks[1]), int(toks[2]), int(toks[3])
    img = np.frombuffer(raw, dtype=np.uint8 if maxv < 256 else '>u2', count=w * h, offset=pos).reshape(h, w)
    img = img[::-1].astype(np.float32)                     # 이미지 위쪽 = 지도 +y
    p = img / maxv if meta.get('negate', 0) else (maxv - img) / maxv
    free = p < meta.get('free_thresh', 0.25)
    # map_saver는 '모르는 곳(트랙 밖)'을 회색 205로 저장한다. 205는 (255-205)/255=0.196이라
    # free_thresh(0.25)보다 작아서 '갈 수 있는 곳'으로 잘못 읽힘 → 경로가 트랙 밖으로 새거나
    # 갔다가 되돌아오는 모양이 되어 Elastic Band가 0 m로 줄어듦. 그래서 205는 못 가는 곳으로 처리.
    if maxv == 255 and not meta.get('negate', 0):
        free &= img != 205
    return free, float(meta['resolution']), float(meta['origin'][0]), float(meta['origin'][1])


def map_yaml_from_loc(loc_path='maps/loc.yaml'):
    """loc.yaml의 map_file_name(+.yaml) = 위치추정에 쓰는 지도 파일"""
    import os
    if os.path.exists('maps/m.yaml'):                  # 시험용 지도 이름 (항상 이 이름으로 저장)
        return 'maps/m.yaml'
    try:
        for line in open(loc_path):
            if line.strip().startswith('map_file_name:'):
                path = line.split(':', 1)[1].strip().strip('"\'') + '.yaml'
                if os.path.exists(path):
                    return path
    except OSError:
        pass
    for cand in ('maps/m.yaml', 'maps/Track2.yaml'):
        if os.path.exists(cand):
            return cand
    return ''


# ============================================================ Local path 계산 (ROS 없이 테스트 가능)
class LocalAvoider:
    def __init__(self, free, dist_m, res, ox, oy, prm, known_dist=None):
        self.free, self.dist_m, self.res, self.ox, self.oy = free, dist_m, res, ox, oy
        # 장애물 판단용: 잡음 제거 전 원본 지도 기준 거리 (지도에 찍혀 있던 건 장애물로 안 봄)
        self.known_dist = dist_m if known_dist is None else known_dist
        self.h, self.w = free.shape
        self.prm = prm
        self.hits = np.zeros(free.shape, dtype=np.float32)    # 장애물 누적 지도 (스캔마다 감쇠)
        self.path = None
        self.idx = 0
        self.clear_now = prm['obs_clear']
        self.detour_end = None

    # ---------------------------------------------------- 좌표 변환
    def to_rc(self, pts):
        c = np.floor((pts[:, 0] - self.ox) / self.res).astype(int)
        r = np.floor((pts[:, 1] - self.oy) / self.res).astype(int)
        return r, c

    def to_xy(self, r, c):
        return np.column_stack([self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res])

    # ---------------------------------------------------- 2) 장애물 인식
    def add_scan(self, pts, origin=None):
        """pts: 이번 스캔 점들 (map 좌표, (N,2)), origin: 라이다 위치 (x, y)"""
        self.hits *= self.prm['obs_decay']
        if len(pts) == 0:
            return
        r, c = self.to_rc(pts)
        ok = (r >= 0) & (r < self.h) & (c >= 0) & (c < self.w)
        r, c, pts = r[ok], c[ok], pts[ok]
        new = self.free[r, c] & (self.known_dist[r, c] > self.prm['wall_gap'])   # 지도에 없던 점만
        r, c, pts = r[new], c[new], pts[new]
        if not len(r):
            return
        # 장애물은 보이는 앞면 뒤로도 두께가 있다고 가정 (뒷면은 가려서 안 보이므로)
        depth = self.prm.get('obs_depth', 0.0)
        if origin is not None and depth > 0:
            u = pts - np.asarray(origin)[None, :]
            u /= np.maximum(np.linalg.norm(u, axis=1, keepdims=True), 1e-6)
            ext = [pts + u * d for d in np.arange(self.res, depth + 1e-6, self.res)]
            ext = np.vstack(ext)
            er, ec = self.to_rc(ext)
            ok = (er >= 0) & (er < self.h) & (ec >= 0) & (ec < self.w)
            er, ec = er[ok], ec[ok]
            ok = self.free[er, ec] & (self.known_dist[er, ec] > self.prm['wall_gap'])
            r, c = np.concatenate([r, er[ok]]), np.concatenate([c, ec[ok]])
        cell = np.unique(r * self.w + c)
        rr, cc = np.divmod(cell, self.w)
        self.hits[rr, cc] += 1.0

    def obstacles(self):
        """여러 스캔에서 반복해서 보인 칸 → 장애물 점 (map 좌표)"""
        r, c = np.nonzero(self.hits >= self.prm['obs_confirm'])
        return self.to_xy(r, c)

    # ---------------------------------------------------- 경로 / 진행 상황
    def set_path(self, p):
        self.path = np.asarray(p, dtype=float)
        self.idx = 0
        self.detour_end = None
        self.resynced = False

    def update_progress(self, rx, ry):
        """경로에서 로봇이 지금 어디쯤인지 (앞쪽으로만 찾음 → 출발점=도착점이어도 안 헷갈림)"""
        s = arc_length(self.path)
        hi = int(np.searchsorted(s, s[self.idx] + 1.5)) + 1
        seg = self.path[self.idx:hi]
        self.idx += int(np.argmin(np.hypot(seg[:, 0] - rx, seg[:, 1] - ry)))
        self.resynced = False
        if math.hypot(self.path[self.idx, 0] - rx, self.path[self.idx, 1] - ry) > self.prm.get('resync_dist', 0.5):
            self.resync(rx, ry)
        if self.detour_end is not None and self.idx >= self.detour_end:
            self.detour_end = None                            # 우회 구간 통과 → 기준 원래대로
            self.clear_now = self.prm['obs_clear']
        return self.idx

    def resync(self, rx, ry):
        """리모컨으로 옮겼거나 위치를 다시 찍었을 때: 뒤로 2 m ~ 앞으로 한 바퀴 안에서 가장 가까운 경로 점으로 진행 위치를 다시 맞춤"""
        s = arc_length(self.path)
        lo = int(np.searchsorted(s, s[self.idx] - 2.0))
        hi = int(np.searchsorted(s, s[self.idx] + self.prm.get('lap', 1e9))) + 1
        seg = self.path[lo:hi]
        self.idx = lo + int(np.argmin(np.hypot(seg[:, 0] - rx, seg[:, 1] - ry)))
        self.detour_end = None                                # 예전 우회 경로는 버림
        self.clear_now = self.prm['obs_clear']
        self.resynced = True

    def remaining(self):
        return self.path[self.idx:]

    # ---------------------------------------------------- 3) 충돌 검사
    def find_collision(self, obs):
        """앞쪽 check_len 안에서 장애물과 가까운 첫 점의 index (없으면 None)"""
        if len(obs) == 0:
            return None
        s = arc_length(self.path)
        hi = int(np.searchsorted(s, s[self.idx] + self.prm['check_len'])) + 1
        seg = self.path[self.idx:hi]
        near = obs[np.hypot(obs[:, 0] - self.path[self.idx, 0],
                            obs[:, 1] - self.path[self.idx, 1]) < self.prm['check_len'] + 1.0]
        d = min_dist_to_points(seg, near)
        ahead = arc_length(seg) > self.prm['ignore_near']       # 로봇 바로 앞(이미 지나가는 중)은 제외
        thr = self.clear_now
        if self.detour_end is not None:                       # 이미 우회 중이면 정말 파고들 때만 다시 계산
            thr *= self.prm['commit']                          # (경로가 계속 바뀌며 좌우로 흔들리는 것 방지)
        bad = np.flatnonzero((d < thr) & ahead)
        return None if len(bad) == 0 else self.idx + int(bad[0])

    # ---------------------------------------------------- 4) Local path
    def plan(self, rx, ry, ryaw, obs, hit):
        P = self.prm
        p, s = self.path, arc_length(self.path)
        # 장애물 구간의 끝 찾기: hit 이후 1.5m 안에서 마지막으로 충돌하는 점
        hi = int(np.searchsorted(s, s[hit] + 1.5)) + 1
        d = min_dist_to_points(p[hit:hi], obs)
        last = hit + int(np.flatnonzero(d < self.clear_now).max()) if np.any(d < self.clear_now) else hit
        # 다시 원래 경로로 돌아올 지점
        g = int(np.searchsorted(s, s[last] + P['rejoin']))
        g = min(g, len(p) - 1)

        # 작은 지도 잘라내기 (로봇 ~ 합류점 + 여유)
        box = np.vstack([[rx, ry], p[self.idx:g + 1]])
        m = P['margin']
        r0, c0 = self.to_rc(np.array([[box[:, 0].min() - m, box[:, 1].min() - m]]))
        r1, c1 = self.to_rc(np.array([[box[:, 0].max() + m, box[:, 1].max() + m]]))
        r0, c0 = max(0, int(r0[0])), max(0, int(c0[0]))
        r1, c1 = min(self.h - 1, int(r1[0])), min(self.w - 1, int(c1[0]))
        free = self.free[r0:r1 + 1, c0:c1 + 1]
        dw = self.dist_m[r0:r1 + 1, c0:c1 + 1]                 # 지도 벽까지 거리
        h, w = free.shape

        # 장애물까지 실제(유클리드) 거리 - 장애물 점이 적어서 직접 계산
        do = np.full(free.shape, 1e3, np.float32)
        near = obs[np.hypot(obs[:, 0] - rx, obs[:, 1] - ry) < s[g] - s[self.idx] + m + 1.0]
        if len(near):
            yy, xx = np.mgrid[0:h, 0:w]
            cxy = self.to_xy((yy + r0).ravel(), (xx + c0).ravel())
            do = min_dist_to_points(cxy, near).reshape(h, w).astype(np.float32)

        def lrc(x, y):
            return int((y - self.oy) / self.res) - r0, int((x - self.ox) / self.res) - c0

        fx, fy = math.cos(ryaw), math.sin(ryaw)
        cells = None
        # 먼저 충분한 안전거리와 뒤쪽 가상 벽을 사용한다. 좁거나 굽은 구간에서
        # 가상 벽이 통로 자체를 끊는 경우에는 마지막 재시도에서만 가상 벽을 뺀다.
        # obs_inflate는 로봇 반폭(약 0.155 m)보다 작아지면 실제 충돌할 수 있다.
        # 따라서 0.8배 아래로는 줄이지 않고, 통로가 끊기는 경우에만 뒤쪽
        # 가상 벽을 제거해서 같은 안전거리로 다시 탐색한다.
        attempts = ((1.0, True), (0.9, True), (0.8, True),
                    (1.0, False), (0.9, False), (0.8, False))
        for scale, use_back_wall in attempts:
            inf_w, inf_o = P['local_inflate'] * scale, P['obs_inflate'] * scale
            cost = (1.0 + P['wall_weight'] * np.exp(-(dw - inf_w) / P['decay'])
                    + P['obs_weight'] * np.exp(-(do - inf_o) / P['decay']))
            cost[(dw < inf_w) | (do < inf_o) | ~free] = np.inf
            # 로봇 뒤 가상 벽 (정상 시 뒤로 돌아가는 우회 금지)
            if use_back_wall:
                px, py = -fy, fx
                bx, by = rx - 0.3 * fx, ry - 0.3 * fy
                for sign in (1, -1):
                    t = 0.0
                    while t < 3.0:
                        r, c = lrc(bx + sign * t * px, by + sign * t * py)
                        if not (0 <= r < h and 0 <= c < w) or not free[r, c]:
                            break
                        cost[max(0, r - 1):r + 2, max(0, c - 1):c + 2] = np.inf
                        t += self.res * 0.5
            # 출발: 로봇 조금 앞 (Ackermann이라 바로 옆으로 꺾지 못함)
            a = P['start_ahead']
            start = snap_to_free(cost, lrc(rx + a * fx, ry + a * fy), max_r=20)
            goal = snap_to_free(cost, lrc(*p[g]), max_r=20)
            if start is None or goal is None:
                continue
            cells = astar(cost, start, goal)
            if cells is not None:
                break
        if cells is None:
            return None

        rows, cols = np.divmod(np.array(cells), w)
        raw = self.to_xy(rows + r0, cols + c0)
        raw = np.vstack([[rx, ry], raw])
        raw = resample_open(raw, P['ds'])

        # Elastic Band (양 끝 고정): 수축력 + 벽 반발력 + 장애물 반발력
        gwr, gwc = np.gradient(dw)
        gor, goc = np.gradient(do)

        def sample(b):
            c = np.clip(((b[:, 0] - self.ox) / self.res).astype(int) - c0, 0, w - 1)
            r = np.clip(((b[:, 1] - self.oy) / self.res).astype(int) - r0, 0, h - 1)
            gw = np.column_stack([gwc[r, c], gwr[r, c]])
            go = np.column_stack([goc[r, c], gor[r, c]])
            gw /= np.maximum(np.linalg.norm(gw, axis=1, keepdims=True), 1e-9)
            go /= np.maximum(np.linalg.norm(go, axis=1, keepdims=True), 1e-9)
            return dw[r, c], gw, do[r, c], go

        b = raw.copy()
        for k in range(P['eb_iters']):
            f_int = P['eb_alpha'] * (b[:-2] + b[2:] - 2.0 * b[1:-1])
            dwv, gw, dov, go = sample(b[1:-1])
            mw = np.clip((P['eb_rho0'] - dwv) / P['eb_rho0'], 0, 1)[:, None]
            mo = np.clip((P['obs_rho0'] - dov) / P['obs_rho0'], 0, 1)[:, None]
            b[2:-1] += (f_int + P['eb_beta'] * (mw * gw + mo * go))[1:]   # b[0], b[1] (로봇 앞), 끝점 고정
            dwv, gw, dov, go = sample(b[1:-1])
            push = (np.clip(inf_w - dwv, 0, None)[:, None] * gw
                    + np.clip(inf_o - dov, 0, None)[:, None] * go)
            b[2:-1] += push[1:]
            if k % 20 == 19:
                b = resample_open(b, P['ds'])

        # 다듬은 경로가 더 위험해졌으면 A* 경로 그대로 사용
        dwv, _, dov, _ = sample(b)
        if np.any(dwv[2:] < inf_w * 0.8) or np.any(dov[2:] < inf_o * 0.8):
            b = raw
        self.clear_now = min(P['obs_clear'], inf_o * 0.9)
        new = np.vstack([b, p[g + 1:]])
        self.set_path(new)
        self.detour_end = len(b) - 1
        return b


# ============================================================ ROS 노드
class EBandAvoid(Node):
    def __init__(self):
        super().__init__('eband_avoid')
        dp = self.declare_parameter
        dp('base_frame', 'base_link')
        # global path (eband_planner.py와 같음)
        dp('inflate', 0.12); dp('eb_iters', 300); dp('eb_alpha', 0.25); dp('eb_beta', 0.04)
        dp('eb_rho0', 0.45); dp('min_clear', 0.15)
        # 장애물 인식
        dp('scan_range', 4.0)     # 이 거리 안의 스캔 점만 사용 [m]
        dp('self_range', 0.15)    # 라이다에서 이 거리 안의 점은 차 자신(스펀지 범퍼 등)으로 보고 무시 [m]
        dp('wall_gap', 0.20)      # 지도 벽에서 이만큼 떨어진 점만 장애물 [m] (0.15 → 0.20: 위치가 조금 어긋나도 벽을 장애물로 안 봄)
        dp('obs_confirm', 2.0)    # 몇 번 이상 보여야 장애물로 인정
        dp('obs_decay', 0.85)     # 스캔마다 누적값 감쇠
        # 충돌 검사 / local path
        dp('check_len', 2.5)      # 앞쪽 몇 m를 검사할지 (4.0 → 2.5: 너무 멀리서부터 피하지 않게)
        dp('obs_clear', 0.13)     # 경로-장애물 거리가 이보다 작으면 충돌 (0.20 → 0.15)
        dp('obs_inflate', 0.14)   # local A*에서 장애물 주변 못 가는 거리 (0.22 → 0.18)
        dp('local_inflate', 0.17) # local A*에서 벽 주변 못 가는 거리
        dp('rejoin', 1.5)         # 장애물 뒤 몇 m에서 원래 경로로 합류
        dp('obs_depth', 0.30)     # LiDAR에 보이는 앞면 뒤쪽까지 장애물로 채움 [m]
        dp('q1_speed', 0.50)      # Q1 목표 최고속도 [m/s]
        dp('slow_speed', 0.30)    # Q2 장애물 근접 구간 최고속도 [m/s]
        dp('slow_distance', 0.5)  # 장애물과 이 거리 안일 때만 감속 [m] (0.8 → 0.5)
        dp('local_alpha', 0.25)   # local EB 수축력
        dp('local_beta', 0.04)    # local EB 반발력
        dp('local_rho', 0.6)      # local EB 장애물 반발 시작 거리 [m]
        dp('commit', 0.65)        # 우회 중 불필요한 local path 재계산 억제
        dp('drive', True)
        dp('use_saved', -1)       # 1: 저장 경로 사용(Q2), 0: 새로 계산(Q1), -1: 자동
        dp('avoid', -1)           # 1: 회피 켬(Q2), 0: 회피 끔(Q1), -1: 자동
        dp('map_yaml', '')        # 비우면 maps/loc.yaml이 가리키는 지도 파일 사용
        dp('speckle', 0.03)       # 이 면적[m^2]보다 작은 지도 잡음 점은 지움
        dp('finish_extra', 1.1)   # 계측 종료 후에도 결승선을 1 m 넘게 통과
        dp('min_loop', 15.0)      # 한 바퀴 경로가 이보다 짧으면 잘못 계산된 것으로 보고 다시
        # ---- 실차 시험용 옵션 (기본값이면 예전과 똑같이 동작)
        dp('laps', 1)             # 연속으로 돌 바퀴 수 (시험: 6)
        dp('wait_enter', False)   # True: 경로 계산 후 Enter를 눌러야 출발
        dp('resume', False)       # True: 주행이 끊겨도(E-stop 등) 1초 뒤 자동으로 이어서 주행
        dp('chunk_len', 4.0)      # Nav2에 한 번에 보내는 경로 길이 [m] (끝에 가까워지면 다음 구간을 보냄)
        dp('max_speed', 0.0)      # >0: 항상 이 속도로 제한 (장애물 근처는 slow_speed)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.reloc_at = None      # 위치 재설정(2D Pose Estimate) 후 경로를 다시 이을 시각
        self.lap_path = None
        self.sent_end_s = None    # 마지막으로 보낸 구간의 끝 위치 (av.path 기준 누적 거리)
        self.init_pub = self.create_publisher(Path, '/initial_path', 1)
        self.eb_pub = self.create_publisher(Path, '/eband_path', 1)
        self.local_pub = self.create_publisher(Path, '/local_path', 1)
        self.obs_pub = self.create_publisher(Marker, '/obstacles', 1)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.slow = None
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.follow = ActionClient(self, FollowPath, 'follow_path')

        self.map = None
        self.av = None
        self.init_msg = self.eb_msg = None
        self.goal_handle = None
        self.seq = 0
        self.driving = False
        self.safety_stopped = False
        self.last_fb = 0.0
        self.start_time = None
        self.lap_finish_idx = None
        self.lap_elapsed = None
        self.lap_start_xy = None
        self.lap_length = None
        self.travelled = 0.0
        self.prev_xy = None
        self.n_replan = 0
        self.finish_ext = None
        self.lap_count = 0
        self.armed = False
        self.need_resend = False
        self.resend_after = 0.0
        import threading
        self.go_event = threading.Event()
        self.saved = self.decide_saved()
        a = self.p('avoid')
        self.avoid = self.saved if a < 0 else bool(a)
        self.get_logger().info('모드: ' + ('Q2' if self.saved else 'Q1'))
        self.create_timer(0.5, self.setup)
        self.create_timer(0.1, self.loop)
        self.create_timer(1.0, self.republish)
        self.get_logger().info('지도(/map)와 로봇 위치 기다리는 중...')

    def p(self, name):
        return self.get_parameter(name).value

    def decide_saved(self):
        """Q1/Q2 자동 판단: 지도를 만든 뒤에 저장한 경로(eband_path.csv)가 있으면 Q2"""
        import os
        u = self.p('use_saved')
        if isinstance(u, bool):
            return u
        if u >= 0:
            return bool(u)
        m = self.p('map_yaml') or map_yaml_from_loc()
        if not (m and os.path.exists('eband_path.csv') and os.path.exists('initial_path.csv')):
            return False
        return os.path.getmtime('eband_path.csv') > os.path.getmtime(m)

    def on_map(self, msg):
        if self.map is None:
            self.map = msg

    def robot_pose(self):
        try:
            t = self.tf_buf.lookup_transform('map', self.p('base_frame'), rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def to_path_msg(self, pts):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(pts):
            j = min(i + 1, len(pts) - 1)
            k = max(j - 1, 0)
            yaw = math.atan2(pts[j][1] - pts[k][1], pts[j][0] - pts[k][0])
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z = math.sin(yaw / 2)
            ps.pose.orientation.w = math.cos(yaw / 2)
            msg.poses.append(ps)
        return msg

    def republish(self):
        if self.init_msg is not None:
            self.init_pub.publish(self.init_msg)
            self.eb_pub.publish(self.eb_msg)

    # ---------------------------------------------------- 1) global path (처음 한 번)
    def setup(self):
        if self.av is not None:
            return
        if self.map is None and not (self.p('map_yaml') or map_yaml_from_loc()):
            return                                            # 지도 파일도 /map도 없으면 기다림
        pose = self.robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose
        # 지도: 저장된 지도 파일(loc.yaml이 가리키는 Track1)을 우선 사용 → 위치추정 중에 덧그려진 잡음이 없음
        src = self.p('map_yaml') or map_yaml_from_loc()
        if src:
            free, res, ox, oy = load_map_file(src)
            h, w = free.shape
            self.get_logger().info(f'지도 파일 사용: {src}')
        else:
            m = self.map
            h, w, res = m.info.height, m.info.width, m.info.resolution
            ox, oy = m.info.origin.position.x, m.info.origin.position.y
            data = np.array(m.data, dtype=np.int16).reshape(h, w)
            free = (data >= 0) & (data < 25)
            self.get_logger().info('지도 토픽(/map) 사용')
        n_cells = max(1, int(self.p('speckle') / (res * res)))
        known_dist = wall_distance(free) * res                # 원본 지도 기준 (장애물 판단용)
        free = despeckle(free, n_cells)                       # 트랙 안 작은 잡음 점 지우기 (경로 계산용)

        self.get_logger().info(f'로봇 위치 ({rx:.2f}, {ry:.2f}), 경로 계산 시작')
        dist_m = wall_distance(free) * res
        saved = self.saved
        if saved:
            # Q2: Q1에서 만든 global path를 그대로 사용
            try:
                eb = np.loadtxt('eband_path.csv', delimiter=',', skiprows=1)
                init = np.loadtxt('initial_path.csv', delimiter=',', skiprows=1)
            except OSError:
                self.get_logger().error('eband_path.csv가 없음 - Q1을 먼저 실행해야 합니다')
                self.av = False
                return
            self.get_logger().info('저장된 global path 사용 (eband_path.csv)')
        else:
            init = None
            # 한 바퀴가 안 나오면 (1) 가상 벽 각도, (2) 안전거리를 바꿔서 다시.
            # 가운데 벽 끝에서 출발하면 수직 가상 벽이 방 전체를 갈라버려서 각도를 기울여야 함.
            tries = [(inf, ang) for inf in (self.p('inflate'), 0.18, 0.08)
                     for ang in (0, 30, -30, 60, -60)]
            for inf, ang in tries:
                try:
                    cand = initial_loop(free, dist_m, res, ox, oy, rx, ry, ryaw,
                                        inflate=inf, wall_angle=ang, wall_max=3.0)
                except RuntimeError:
                    continue
                if path_length(cand) < self.p('min_loop'):
                    self.get_logger().warn(f'경로가 너무 짧음 ({path_length(cand):.1f} m, '
                                           f'inflate={inf}, 각도={ang}) → 다시 계산')
                    continue
                # 갔다가 되돌아오는 경로는 Elastic Band가 0 m로 줄여버림 → 미리 검사해서 버림
                test = elastic_band(cand, dist_m, res, ox, oy, iters=self.p('eb_iters'),
                                    alpha=self.p('eb_alpha'), beta=self.p('eb_beta'),
                                    rho0=self.p('eb_rho0'), min_clear=self.p('min_clear'))
                if path_length(np.vstack([test, test[:1]])) < 0.7 * self.p('min_loop'):
                    self.get_logger().warn(f'한 바퀴가 아닌 경로 (각도={ang}) → 다시 계산')
                    continue
                init = cand
                break
            if init is None:
                self.get_logger().error('한 바퀴 경로를 찾지 못함 - 로봇 위치(scan이 벽과 겹치는지)를 확인하세요')
                self.av = False
                return
            loop = elastic_band(init, dist_m, res, ox, oy,
                                iters=self.p('eb_iters'), alpha=self.p('eb_alpha'),
                                beta=self.p('eb_beta'), rho0=self.p('eb_rho0'),
                                min_clear=self.p('min_clear'))
            eb = open_from_robot(loop, rx, ry, ryaw)
            # 계획 경로가 로봇 앞에서 시작하지 않도록 실제 출발 위치를 첫 점으로 고정
            eb = np.vstack([[rx, ry], eb])
        # 결승선(=출발점)을 확실히 넘도록 경로 끝에 시작 부분을 finish_extra[m]만큼 이어 붙임
        # (처음부터 붙이면 출발 직후 도착으로 판정되므로, 절반 이상 달린 뒤에 붙임 → loop()에서)
        extra = self.p('finish_extra')
        s_eb = arc_length(eb)
        # 처음에는 출발점 직전까지만 보내 조기 도착 판정을 막고,
        # 절반을 지난 뒤 출발 위치(또는 그보다 extra만큼 앞)를 최종 목표로 붙인다.
        if extra > 0:
            self.finish_ext = eb[s_eb <= extra]
        else:
            self.finish_ext = np.array([[rx, ry]], dtype=float)
        self.get_logger().info(f'초기 경로(A*) {path_length(init):.2f} m -> '
                               f'Elastic Band 최적화 경로 {path_length(eb):.2f} m')
        self.init_msg = self.to_path_msg(init.tolist())
        self.eb_msg = self.to_path_msg(eb.tolist())
        self.republish()
        if not saved:
            np.savetxt('initial_path.csv', init, delimiter=',', header='x,y', comments='', fmt='%.4f')
            np.savetxt('eband_path.csv', eb, delimiter=',', header='x,y', comments='', fmt='%.4f')
        self.get_logger().info('경로 저장: initial_path.csv, eband_path.csv')

        prm = dict(inflate=self.p('inflate'), local_inflate=self.p('local_inflate'),
                   obs_inflate=self.p('obs_inflate'),
                   obs_clear=self.p('obs_clear'), wall_gap=self.p('wall_gap'),
                   obs_confirm=self.p('obs_confirm'), obs_decay=self.p('obs_decay'),
                   check_len=self.p('check_len'), rejoin=self.p('rejoin'), commit=self.p('commit'), obs_depth=self.p('obs_depth'),
                   margin=1.5, start_ahead=0.25, ignore_near=0.4, ds=0.1, decay=0.15,
                   wall_weight=5.0, obs_weight=8.0,
                   eb_iters=80, eb_alpha=self.p('local_alpha'), eb_beta=self.p('local_beta'), eb_rho0=0.45,
                   obs_rho0=self.p('local_rho'))
        self.av = LocalAvoider(free, dist_m, res, ox, oy, prm, known_dist)
        laps = int(self.p('laps'))
        if laps > 1:
            drive = [eb] + [eb[1:]] * (laps - 1)              # 출발/도착 개념 없이 고리를 계속 이어 붙임
            self.finish_ext = None
            self.av.set_path(np.vstack(drive))
            self.get_logger().info(f'{laps}바퀴 연속 주행 경로 준비')
        else:
            self.av.set_path(eb)
        # 연장 경로를 붙이기 전의 마지막 점이 실제 한 바퀴 계측 종료점이다.
        self.lap_finish_idx = len(eb) - 1
        self.lap_elapsed = None
        self.lap_start_xy = None                              # 출발/도착(결승선) 판정 안 함
        self.lap_length = path_length(eb)
        self.lap_path = eb                                    # 한 바퀴 경로 (다 돌면 이어 붙이는 용도)
        self.av.prm['lap'] = self.lap_length
        self.travelled = 0.0
        self.prev_xy = np.array([rx, ry], dtype=float)

        if not self.p('drive'):
            self.get_logger().info('drive:=false -> 경로만 표시 (장애물 회피 경로도 계산은 함)')
            return
        if not self.follow.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('follow_path 액션 서버 없음 (Nav2 켜져 있나요?)')
            return
        if self.p('wait_enter'):
            import threading
            self.armed = True
            self.get_logger().info('========== 준비 완료: Enter를 누르면 출발 ==========')
            threading.Thread(target=lambda: (input(), self.go_event.set()), daemon=True).start()
            return
        self.start_drive()

    def on_initialpose(self, msg):
        """주행 중/정지 후 2D Pose Estimate를 다시 찍으면: AMCL이 자리잡을 1.5초 뒤 현재 위치에서 경로를 이어 감"""
        self.reloc_at = self.get_clock().now().nanoseconds * 1e-9 + 1.5
        self.get_logger().info('위치 재설정 받음 → 1.5초 뒤 현재 위치에서 경로 이어서 주행')

    def relocalize(self, rx, ry):
        av = self.av
        av.hits[:] = 0.0                                      # 예전 위치 기준으로 쌓인 장애물 기억은 버림
        av.resync(rx, ry)
        self.prev_xy = np.array([rx, ry], dtype=float)        # 순간이동은 주행 거리로 안 셈
        self.safety_stopped = False
        if self.start_time is None:                           # 아직 출발 전(Enter 전)이면 위치만 맞춤
            return
        self.seq += 1
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.need_resend = False
        self.driving = True
        self.send(av.remaining())
        self.get_logger().info('위치 재설정 완료 → 경로 이어서 주행')

    def start_drive(self):
        pose = self.robot_pose()
        if pose is not None:
            self.prev_xy = np.array(pose[:2], dtype=float)   # 출발/도착(결승선) 판정 안 함
        self.travelled = 0.0
        self.driving = True
        self.start_time = self.get_clock().now()
        self.slow = None
        self.set_slow(False)
        self.send(self.av.remaining())
        self.get_logger().info('Nav2 controller에 경로 전달, 주행 시작!')

    # ---------------------------------------------------- 2) 장애물 인식
    def on_scan(self, msg):
        if not self.av:
            return
        try:
            t = self.tf_buf.lookup_transform('map', msg.header.frame_id, msg.header.stamp,
                                             timeout=Duration(seconds=0.05))
        except Exception:
            # 이동 중인 스캔을 최신 TF로 변환하면 벽이 가짜 장애물로 쌓인다.
            # 정확한 시각의 TF가 없는 스캔은 사용하지 않는다.
            return
        rg = np.asarray(msg.ranges, dtype=np.float32)
        ang = msg.angle_min + msg.angle_increment * np.arange(len(rg))
        ok = np.isfinite(rg) & (rg > max(msg.range_min, self.p('self_range'))) & (rg < min(msg.range_max, self.p('scan_range')))
        rg, ang = rg[ok], ang[ok]
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        lx, ly = rg * np.cos(ang), rg * np.sin(ang)
        cy, sy = math.cos(yaw), math.sin(yaw)
        pts = np.column_stack([t.transform.translation.x + cy * lx - sy * ly,
                               t.transform.translation.y + sy * lx + cy * ly])
        self.av.add_scan(pts, (t.transform.translation.x, t.transform.translation.y))

    # ---------------------------------------------------- 3), 4) 충돌 검사 + local path
    def loop(self):
        if self.safety_stopped:
            self.cmd_pub.publish(Twist())
            return
        if not self.av:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose
        av = self.av
        if self.armed and self.go_event.is_set():
            self.armed = False
            self.start_drive()
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self.reloc_at is not None and now_s >= self.reloc_at:
            self.reloc_at = None
            self.relocalize(rx, ry)
        if self.need_resend and now_s >= self.resend_after:
            self.need_resend = False
            self.driving = True
            av.update_progress(rx, ry)
            self.send(av.remaining())
            self.get_logger().info('주행 재개 (경로 다시 전송)')
        av.update_progress(rx, ry)
        s_all = arc_length(av.path)
        if (self.driving and self.lap_path is not None and
                s_all[-1] - s_all[av.idx] < 3 * self.p('chunk_len')):  # 경로 끝이 가까움 → 미리 바퀴를 더 붙임
            av.set_path(np.vstack([av.remaining()] + [self.lap_path[1:]] * 5))
            self.send(av.remaining())
            self.get_logger().info('경로 끝이 가까움 → 5바퀴 더 이어 붙임')
        if (self.driving and self.sent_end_s is not None and
                self.sent_end_s - arc_length(av.path)[av.idx] < 2.0):   # 보낸 구간 끝이 2 m 안 → 다음 구간
            self.send(av.remaining())
        if av.resynced and self.driving:                      # 리모컨으로 옮겨져서 경로에서 많이 벗어났음
            av.resynced = False
            self.seq += 1
            self.send(av.remaining())
            self.get_logger().info('경로에서 벗어남(리모컨 이동 등) → 가까운 경로 점부터 다시 주행')
        here = np.array([rx, ry], dtype=float)
        if self.prev_xy is not None:
            step = float(np.linalg.norm(here - self.prev_xy))
            # TF 순간이동/초기 위치 재설정은 주행 거리로 세지 않는다.
            if step < 0.5:
                self.travelled += step
        self.prev_xy = here
        # Nav2는 목표 허용오차 안에서 끝나며 Q2는 우회 때 경로 인덱스가 바뀐다.
        # 따라서 반 바퀴 이상 실제로 주행한 뒤 출발점 근처로 돌아오면 계측을 끝낸다.
        crossed_finish = (self.lap_start_xy is not None and self.lap_length is not None and
                          self.travelled > 0.5 * self.lap_length and
                          float(np.linalg.norm(here - self.lap_start_xy)) < 0.30)
        if self.driving and self.lap_elapsed is None and crossed_finish:
            self.lap_elapsed = ((self.get_clock().now() - self.start_time).nanoseconds * 1e-9
                                if self.start_time is not None else float('nan'))
            self.get_logger().info(
                f'결승선 통과! 한 바퀴 소요 시간: {self.lap_elapsed:.2f}초 '
                f'(계측 종료, {self.p("finish_extra"):.1f} m 연장 주행 계속)')
        if (self.driving and self.lap_length and self.lap_start_xy is not None and
                self.travelled > (self.lap_count + 0.5) * self.lap_length and
                float(np.linalg.norm(here - self.lap_start_xy)) < 0.5):
            self.lap_count += 1
            self.get_logger().info(f'========== {self.lap_count}바퀴 완료 ==========')
        # 한 바퀴의 절반 이상 왔으면 결승선 너머까지 경로 연장
        if self.finish_ext is not None:
            s_all = arc_length(av.path)
            if s_all[av.idx] > 0.5 * s_all[-1]:
                av.path = np.vstack([av.path, self.finish_ext])
                self.finish_ext = None
                self.get_logger().info('절반 통과 → 결승선 너머까지 경로 연장')
                if self.driving:
                    self.send(av.remaining())
        obs = av.obstacles()
        self.pub_obstacles(obs)
        if not self.avoid:                                    # Q1: 장애물 없는 트랙 → 회피 끔
            self.set_slow(False)
            return

        # 장애물은 멀리서 미리 탐지해 local path를 계산하되, 실제 감속은
        # 우회 중이면서 장애물에 가까운 구간에서만 적용한다.
        near_obstacle = (len(obs) > 0 and
                         float(np.min(np.hypot(obs[:, 0] - rx, obs[:, 1] - ry)))
                         < self.p('slow_distance'))
        self.set_slow(av.detour_end is not None and near_obstacle)
        hit = av.find_collision(obs)
        if hit is None:
            return
        local = av.plan(rx, ry, ryaw, obs, hit)
        if local is None and self.p('resume'):
            self.seq += 1
            self.driving = False
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.cmd_pub.publish(Twist())
            self.need_resend = True
            self.resend_after = self.get_clock().now().nanoseconds * 1e-9 + 1.0
            self.get_logger().warn('우회 경로 생성 실패 → 정지 후 1초 뒤 재시도')
            return
        if local is None:
            self.safety_stopped = True
            self.seq += 1
            self.driving = False
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.cmd_pub.publish(Twist())
            self.get_logger().error('우회 경로 생성 실패 → 주행 취소 및 정지. 위치 확인 후 재시작 필요')
            return
        self.n_replan += 1
        self.get_logger().info(f'장애물 감지 → local path #{self.n_replan} ({path_length(local):.2f} m)')
        self.local_pub.publish(self.to_path_msg(local.tolist()))
        self.set_slow(near_obstacle)
        if self.driving:
            self.send(av.remaining())

    def set_slow(self, slow):
        """장애물 우회 구간에서는 Nav2 controller 최고 속도를 낮춤 (정확하게 따라가도록)"""
        if slow == self.slow:
            return
        self.slow = slow
        msg = SpeedLimit()
        msg.percentage = False
        if self.p('max_speed') > 0:
            msg.speed_limit = float(self.p('slow_speed')) if slow else float(self.p('max_speed'))
        elif not self.saved:
            msg.speed_limit = float(self.p('q1_speed'))
        else:
            msg.speed_limit = float(self.p('slow_speed')) if slow else 0.0
        self.limit_pub.publish(msg)
        if not self.saved:
            self.get_logger().info(f'Q1 속도 제한 {msg.speed_limit:.2f} m/s')
        elif slow:
            self.get_logger().info(f'장애물 근접 → 속도 제한 {msg.speed_limit:.2f} m/s')
        else:
            self.get_logger().info('장애물과 거리 확보 → 속도 제한 해제')

    def pub_obstacles(self, obs):
        mk = Marker()
        mk.header.frame_id = 'map'
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = 'obstacles', 0, Marker.POINTS, Marker.ADD
        mk.scale.x = mk.scale.y = 0.06
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.0, 1.0, 1.0
        mk.pose.orientation.w = 1.0
        mk.points = [Point(x=float(x), y=float(y)) for x, y in obs]
        self.obs_pub.publish(mk)

    # ---------------------------------------------------- Nav2로 경로 보내기
    def send(self, pts):
        """새 경로를 보내면 controller가 이전 경로를 버리고 바로 새 경로로 갈아탄다(preempt)

        고리 경로를 통째로 보내면 경로 끝점이 출발 위치 근처라서, 로봇이 그 근처를 지날 때마다
        Nav2가 '도착'으로 판정하고 멈춘다. 그래서 앞쪽 chunk_len[m]만 잘라서 보내고,
        로봇이 그 끝에 가까워지면 loop()에서 다음 구간을 다시 보낸다 (도착 판정이 생길 수 없음).
        """
        pts = np.asarray(pts, dtype=float)
        s_pts = arc_length(pts) if len(pts) > 1 else np.zeros(1)
        pts = pts[s_pts <= self.p('chunk_len')]
        if self.av:
            self.sent_end_s = arc_length(self.av.path)[self.av.idx] + (arc_length(pts)[-1] if len(pts) > 1 else 0.0)
        self.seq += 1
        seq = self.seq
        goal = FollowPath.Goal()
        goal.path = self.to_path_msg(pts.tolist())
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        fut = self.follow.send_goal_async(goal, feedback_callback=self.on_feedback)
        fut.add_done_callback(lambda f: self.on_accept(f, seq))

    def on_accept(self, fut, seq):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().error('controller가 경로를 거부함')
            return
        if seq == self.seq:
            self.goal_handle = gh
        else:
            gh.cancel_goal_async()
        gh.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))

    def on_feedback(self, fb):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_fb > 3.0:
            self.last_fb = now
            self.get_logger().info(f'남은 거리 {fb.feedback.distance_to_goal:.2f} m, '
                                   f'속도 {fb.feedback.speed:.2f} m/s')

    def on_result(self, fut, seq):
        if seq != self.seq:          # 새 경로로 바꾸면서 끝난 이전 경로 → 무시
            return
        status = fut.result().status
        if status == 4 and self.p('resume') and self.av:
            # 경로 끝(=출발선 근처)에 가까이 있으면 Nav2가 '도착'으로 판정해버림 → 멈추지 말고 계속 돎
            rem = path_length(self.av.remaining()) if len(self.av.remaining()) > 1 else 0.0
            if rem < 1.0 and self.lap_path is not None:            # 정말 끝까지 옴 → 바퀴를 더 이어 붙임
                self.av.set_path(np.vstack([self.av.remaining()] + [self.lap_path[1:]] * 5))
                self.get_logger().info('바퀴 다 돎 → 5바퀴 더 이어서 주행')
            else:
                self.get_logger().info(f'도착 판정이 일찍 남 (남은 경로 {rem:.1f} m) → 계속 주행')
            self.driving = False
            self.need_resend = True
            self.resend_after = self.get_clock().now().nanoseconds * 1e-9 + 0.2
            return
        if status == 4:
            self.get_logger().info('연장 주행 완료 (SUCCEEDED)')
        else:
            self.get_logger().warn(f'주행 종료 (status={status})')
            if self.p('resume'):
                self.driving = False
                self.need_resend = True
                self.resend_after = self.get_clock().now().nanoseconds * 1e-9 + 1.0
                self.get_logger().warn('→ 1초 뒤 자동으로 주행 재개')
                return
        self.driving = False
        self.stop()

    def stop(self):
        if not rclpy.ok():
            return
        for _ in range(5):
            self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = EBandAvoid()
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
