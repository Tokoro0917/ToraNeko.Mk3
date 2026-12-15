#!/usr/bin/env python3
"""
track_sim.py
ビューアの「迷路の上の走った線」(viewer.html の addTrack) を確かめるための、仮想の最短走行を作る(2026-12-15)。

■ 何をするか
  手で決めた走る道(直進・ターン・斜め)から、機体が本当に走った位置・向き(正解)を作り、
  そこから、実機と同じ形の走行ログ(_log.txt)と迷路(_maze.txt)を書き出す。正解は _truth.csv に書く。
  ジャイロの倍率のずれ・ジャイロの流れ・タイヤの滑り(エンコーダの倍率)・センサのノイズ・通路のまん中からのずれを、
  わざと入れられるので、ビューアの線が、どのくらい正解に近いかを tools/track_check.js で調べられる。

■ 使い方
  1. ターミナルで(出力先のフォルダは、logs/ ではないところにする。logs/ は実機のデータだけを置く)
       python3 tools/track_sim.py --all 出力先のフォルダ
     で、決めてある場面(下の SCENARIOS)を全部作る。1 つだけなら
       python3 tools/track_sim.py --scenario gyro_102 出力先のフォルダ
     場面の一覧は  python3 tools/track_sim.py --list
  2. 調べるのは
       node tools/track_check.js 出力先のフォルダ
  3. 作ったファイルは、ビューアの「ファイルを開く」でも開ける(_log.txt と _maze.txt をいっしょに選ぶ)

■ 決まりごと(viewer.html の addTrack と同じ)
  座標 [mm]：迷路の左下の角が (0, 0)、東が x、北が y。区画 (cx, cy) のまん中は (90cx+45, 90cy+45)。
  向き [deg]：0 が北、+ が左回り。向き h に 1mm 進むと、(-sin h, cos h) だけ動く。
  スタート：タイヤの軸が (45, 35)(スタート区画の南の辺から 35mm 前)、北向き。

■ 走る道の書き方(SCENARIOS の "path")
  "F 10"     : 10mm まっすぐ進む(スタートから区画のまん中までなど、半端な長さ)
  "S 4"      : 半区画 4 つぶんまっすぐ進む。縦横なら 1 つ 45mm、斜めなら 1 つ 45√2mm(x と y が 45mm ずつ動く)
  "T -90 45" : ここを角にして、-90°(右)に曲がる。角は半径 45mm の円弧でまるめる
               (角の手前と先の直線が、半径 × tan(角度/2) より短いと作れないので、エラーにする)
"""

import argparse
import math
import os
import random
import sys

CELL_MM = 90.0
HALF_MM = 45.0
WALL_HALF_MM = 3.0          # 壁の厚さの半分(区画のまん中から壁の面まで 45 - 3 = 42mm)
CENTER_DIST_MM = 42.0       # 区画のまん中にいるときの、横の壁までの距離
DIST_MIN_MM = 28.0          # 横の距離の表のいちばん近いところ(ctrl/wall_dist.c。これより近くても 28)
DIST_MAX_MM = 64.0          # 横の距離の表のいちばん遠いところ
LEFT_USE_MM = 54.3          # 左の壁を補正に使う距離の上限(左の値 1000 ≒ 54.3mm。ctrl/wall_ctrl.c の LEFT_WALL_CONTROL_MIN)
RIGHT_USE_MM = 55.9         # 右の壁を補正に使う距離の上限(右の値 570 ≒ 55.9mm)
ROW_DT_S = 0.008            # ログの 1 行の時間(div=8)
MAX_ROWS = 1000             # ログに残る行の数の上限
STEP_MM = 0.5               # 道を細かく分ける間隔
TREAD_MM = 35.9

# ---------------------------------------------------------------------------
# 決めてある場面。ここにない値は DEFAULTS の値を使う
# ---------------------------------------------------------------------------

# 道 1：縦横だけ。大回り・小回り・U ターンがまざる、ふつうの最短走行
PATH_BASIC = [
    "F 10", "S 10", "T -90 90", "S 8", "T 90 45", "S 2", "T 90 45", "S 4",
    "T -90 45", "S 6", "T -90 45", "S 2", "T -90 45", "S 2", "T 90 45", "S 6",
    "T 90 90", "S 6", "T -90 45", "S 4",
]
# 道 2：斜めが長い(斜め入り 45°・斜めの直進・V90・斜め出 45°・斜め出 135°)
PATH_DIAG = [
    "F 10", "S 3", "T -45 70", "S 8", "T 90 45", "S 6", "T -45 70", "S 3",
    "T -90 45", "S 3", "T -45 70", "S 10", "T -90 45", "S 4", "T 135 45", "S 5",
]
# 道 3：ターンが続く(小回りのジグザグ。直線は半区画 2 つ)
PATH_ZIGZAG = [
    "F 10", "S 4", "T -90 45", "S 2", "T 90 45", "S 2", "T -90 45", "S 2", "T 90 45",
    "S 2", "T -90 45", "S 2", "T 90 45", "S 2", "T -90 45", "S 2", "T 90 45", "S 2",
    "T -90 45", "S 2", "T 90 45", "S 2", "T 90 45", "S 2", "T -90 45", "S 2", "T 90 45",
    "S 2", "T -90 45", "S 6",
]
# 道 4：直線がとても短い(ターンとターンのあいだが 0〜10mm)
PATH_SHORT = [
    "F 10", "S 6", "T -90 40", "S 2", "T 90 45", "S 2", "T -90 45", "S 2", "T -90 45",
    "S 2", "T 90 45", "S 2", "T 90 45", "S 2", "T -90 40", "S 4",
]
# 道 5：長い道(8 秒で終わらず、ログがいっぱいになる。直線のまん中で切れる)
PATH_LONG = [
    "F 10", "S 20", "T -90 45", "S 2", "T -90 45", "S 20", "T 90 45", "S 2", "T 90 45",
    "S 20", "T -90 45", "S 2", "T -90 45", "S 20", "T 90 45", "S 2", "T 90 45",
    "S 20", "T -90 45", "S 2", "T -90 45", "S 20", "T 90 45", "S 2", "T 90 45",
    "S 20", "T -90 45", "S 2", "T -90 45", "S 20", "T 90 45", "S 2", "T 90 45",
    "S 20", "T -90 45", "S 2", "T -90 45", "S 20", "T 90 45", "S 2", "T 90 45",
    "S 20", "T -90 45", "S 2", "T -90 45", "S 20",
]
# 道 6：長い直線のあとに曲がる(エンコーダの倍率のずれが、曲がったあと横のずれになる)
PATH_LONGSTRAIGHT = [
    "F 10", "S 50", "T -90 45", "S 30", "T -90 45", "S 20",
]

DEFAULTS = {
    "path": PATH_BASIC,
    "maze_size": 32,
    "seed": 1,
    "v_max": 2500.0,          # 直線のいちばん速い速さ [mm/s]
    "v_turn": 1100.0,         # ターンの速さ [mm/s]
    "accel": 10000.0,         # 加速度 [mm/s^2]
    "gyro_scale": 1.0,        # ジャイロの倍率(1.02 なら、本当に 90° 回ったときに 91.8° と出る)
    "gyro_bias_dps": 0.0,     # ジャイロの流れ [deg/s]
    "gyro_noise_deg": 0.03,   # ジャイロの角度の、行ごとのゆれ [deg]
    "enc_scale": 1.0,         # エンコーダの倍率(1.03 なら、本当に 100mm 進んだときに 103mm と出る)
    "enc_turn_scale": 1.0,    # ターンのあいだだけ、さらにかける倍率(ターンで滑る)
    "dist_noise_mm": 0.5,     # 横の距離のゆれ [mm]
    "dist_bias_L_mm": 0.0,    # 左の距離が、本当より遠く出る分 [mm](センサの感度のずれ)
    "dist_bias_R_mm": 0.0,    # 右の距離が、本当より遠く出る分 [mm](実機は右が約 6mm 遠く出る：目標値 1460・815 は 42.5・48.1mm)
    # 横のセンサ(2026-12-15 に実機のログに合わせた。前は sensor_ahead_mm = 10 で、壁を使い始める・やめる行が
    # 境目の 7〜19mm 手前に出ていたが、実機では 30〜50mm 手前。横のセンサは斜め前を見ているため)
    "sensor_ahead_mm": 44.0,  # 横のセンサが距離を測る点の、車軸からの前の距離 [mm](実機で、壁の終わりの距離が 64mm になるのは境目の約 41mm 手前)
    "lead_on_L_mm": 35.0,     # 壁を使い始めるのは、車軸からこれだけ前の点が壁に当たったとき [mm](左。実機で境目の 38mm 手前)
    "lead_on_R_mm": 31.0,     # 同じく右(実機で境目の 34mm 手前)
    "lead_off_L_mm": 45.0,    # 壁を使わなくなるのは、車軸からこれだけ前の点が壁から外れたとき [mm](左。実機で境目の 42mm 手前)
    "lead_off_R_mm": 51.0,    # 同じく右(実機で境目の 47mm 手前)
    "edge_jitter_mm": 3.0,    # 上の 4 つの、柱(壁の端)ごとのばらつき [mm](実機の、同じ側・同じ向きの変わり目のばらつき 4〜6mm に合わせた)
    "sin_amp_mm": 3.0,        # 通路のまん中からのずれ(なみ)の大きさ [mm]。+ が左
    "sin_len_mm": 600.0,      # なみの長さ [mm]
    "slow_amp_mm": 0.0,       # ゆっくりしたずれ(長さ 3000mm のなみ)の大きさ [mm]
    "offset_mm": 0.0,         # いつも寄っている分 [mm]
    "turn_off_sd_mm": 3.0,    # ターンを出たときの横のずれのばらつき [mm](出たあと 100mm くらいで戻る)
    "turn_off_mm": 0.0,       # ターンを出たときに、いつも寄る分 [mm](右ターンなら外側=左を + とする)
    "open_prob": 0.25,        # 走る区画のまわりの壁(使わない区画との壁)を取る割合
    "open_side": "",          # "L" か "R"：縦横の直線で、その側の壁をぜんぶ取る
    "target": "follow",       # 目標の向き angle_target の作り方："follow"(実機と同じく、ジャイロの角度 + 少しのずれ)、
                              # "grid"(本当の迷路の向き。90° のちょうど何倍か)、"none"(列を作らない。古いログ)
    "maze_file": True,        # 迷路のファイルを作るか
    "stop_rows": 12,          # 止まってからのログの行の数
}

SCENARIOS = {
    "perfect": {"gyro_noise_deg": 0.0, "dist_noise_mm": 0.0, "sin_amp_mm": 0.0, "turn_off_sd_mm": 0.0, "target": "grid"},
    "base": {},
    "gyro_102": {"gyro_scale": 1.02},
    "gyro_104": {"gyro_scale": 1.04},
    "gyro_098": {"gyro_scale": 0.98},
    "gyro_bias_05": {"gyro_bias_dps": 0.5},
    "gyro_bias_2": {"gyro_bias_dps": 2.0},
    "enc_097": {"enc_scale": 0.97},
    "enc_103": {"enc_scale": 1.03},
    "turn_slip_095": {"enc_turn_scale": 0.95},
    "no_target": {"target": "none"},
    "no_target_gyro_104": {"target": "none", "gyro_scale": 1.04},
    "target_grid_gyro_104": {"target": "grid", "gyro_scale": 1.04},
    "diag": {"path": PATH_DIAG},
    "diag_gyro_102": {"path": PATH_DIAG, "gyro_scale": 1.02},
    "diag_enc_103": {"path": PATH_DIAG, "enc_scale": 1.03},
    "zigzag": {"path": PATH_ZIGZAG},
    "zigzag_gyro_102": {"path": PATH_ZIGZAG, "gyro_scale": 1.02},
    "one_side_L": {"open_side": "R", "open_prob": 0.0},
    "one_side_R": {"open_side": "L", "open_prob": 0.0},
    "open_many": {"open_prob": 0.7},
    "offset_20": {"sin_amp_mm": 20.0, "sin_len_mm": 900.0},
    "offset_const_15": {"offset_mm": 15.0, "sin_amp_mm": 2.0},
    "wiggle_10": {"sin_amp_mm": 10.0, "sin_len_mm": 400.0},
    "short": {"path": PATH_SHORT},
    "long_truncated": {"path": PATH_LONG, "v_max": 1500.0},
    "longstraight_enc_103": {"path": PATH_LONGSTRAIGHT, "enc_scale": 1.03},
    "longstraight_enc_097": {"path": PATH_LONGSTRAIGHT, "enc_scale": 0.97},
    "no_maze": {"maze_file": False},
    # センサの感度のずれ(左右の距離の和が 84mm にならない)
    "bias_R6": {"dist_bias_R_mm": 6.0},
    "bias_L6": {"dist_bias_L_mm": 6.0},
    "bias_both3": {"dist_bias_L_mm": 3.0, "dist_bias_R_mm": 3.0},
    "bias_R6_right_walls": {"dist_bias_R_mm": 6.0, "open_side": "L", "open_prob": 0.0},
    "bias_L6_right_walls": {"dist_bias_L_mm": 6.0, "open_side": "L", "open_prob": 0.0},
    "bias_L6_left_walls": {"dist_bias_L_mm": 6.0, "open_side": "R", "open_prob": 0.0},
    "bias_R6_gyro_102": {"dist_bias_R_mm": 6.0, "gyro_scale": 1.02},
    "worst": {"gyro_scale": 1.02, "gyro_bias_dps": 0.5, "enc_scale": 1.02, "sin_amp_mm": 6.0, "turn_off_sd_mm": 6.0, "open_prob": 0.5},
}


# ---------------------------------------------------------------------------
# 向きと角度の小さな関数
# ---------------------------------------------------------------------------

def direction(heading_deg):
    """向き heading_deg に 1mm 進んだときの (x, y) の動き"""
    rad = math.radians(heading_deg)
    return (-math.sin(rad), math.cos(rad))


def left_normal(heading_deg):
    """向き heading_deg の左向きの長さ 1 の向き(北向きなら西)"""
    rad = math.radians(heading_deg)
    return (-math.cos(rad), -math.sin(rad))


def is_orthogonal(heading_deg):
    """縦横(90° のちょうど何倍か)の向きなら True"""
    quarter = round(heading_deg / 90.0)
    return abs(heading_deg - quarter * 90.0) < 1e-6


# ---------------------------------------------------------------------------
# 走る道(まだ横のずれのない、計画どおりの線)を作る
# ---------------------------------------------------------------------------

def build_polyline(commands):
    """命令の並びから、角の点の並び(角ごとに曲がる角度と半径)を作る。
    返すのは [(x, y, 曲がる角度, 半径), ...] と、最後の向き。最初と最後の点は角度 0"""
    x = HALF_MM
    y = 35.0
    heading = 0.0
    points = [(x, y, 0.0, 0.0)]
    for command in commands:
        parts = command.split()
        name = parts[0]
        if name == "F":
            dx, dy = direction(heading)
            x = x + float(parts[1]) * dx
            y = y + float(parts[1]) * dy
        elif name == "S":
            count = float(parts[1])
            dx, dy = direction(heading)
            if is_orthogonal(heading):
                step_mm = HALF_MM
            else:
                step_mm = HALF_MM * math.sqrt(2.0)
            x = x + count * step_mm * dx
            y = y + count * step_mm * dy
        elif name == "T":
            points.append((x, y, float(parts[1]), float(parts[2])))
            heading = heading + float(parts[1])
        else:
            raise ValueError("わからない命令: " + command)
    points.append((x, y, 0.0, 0.0))
    return points


def sample_path(points):
    """角の点の並びを、STEP_MM ごとの点に分ける。角は円弧でまるめる。
    1 つの点は dict：x, y, h(向き), kind("orth" 縦横の直線、"diag" 斜めの直線、"arc" ターン), seg(区間の番号)"""
    # 角ごとの、円弧が直線を使う長さ(半径 × tan(角度/2))
    tangent = []
    for (_, _, angle, radius) in points:
        tangent.append(radius * math.tan(math.radians(abs(angle)) / 2.0))
    samples = []
    heading = 0.0
    seg = 0
    for k in range(len(points) - 1):
        x0, y0, _, _ = points[k]
        x1, y1, angle1, radius1 = points[k + 1]
        length = math.hypot(x1 - x0, y1 - y0)
        straight = length - tangent[k] - tangent[k + 1]
        if straight < -1e-6:
            raise ValueError("%d 本目の直線が短すぎて、角をまるめられない(%.1fmm 足りない)" % (k, -straight))
        dx, dy = direction(heading)
        # 直線の部分
        start_x = x0 + tangent[k] * dx
        start_y = y0 + tangent[k] * dy
        kind = "diag"
        if is_orthogonal(heading):
            kind = "orth"
        count = int(straight / STEP_MM)
        for i in range(count + 1):
            d = i * STEP_MM
            if d > straight:
                d = straight
            samples.append({"x": start_x + d * dx, "y": start_y + d * dy, "h": heading, "kind": kind, "seg": seg, "seg_len": straight, "in_seg": d})
        seg = seg + 1
        # 角の円弧
        if k + 1 < len(points) - 1 and angle1 != 0.0:
            ax = x1 - tangent[k + 1] * dx
            ay = y1 - tangent[k + 1] * dy
            nx, ny = left_normal(heading)
            if angle1 < 0:
                nx = -nx
                ny = -ny
            cx = ax + radius1 * nx
            cy = ay + radius1 * ny
            arc_len = radius1 * math.radians(abs(angle1))
            count = max(2, int(arc_len / STEP_MM))
            for i in range(1, count + 1):
                turned = angle1 * i / count
                rad = math.radians(turned)
                # 円の中心から見た、円弧の始まりの点の向きを、turned だけ回す
                rx = ax - cx
                ry = ay - cy
                px = cx + rx * math.cos(rad) - ry * math.sin(rad)
                py = cy + rx * math.sin(rad) + ry * math.cos(rad)
                samples.append({"x": px, "y": py, "h": heading + turned, "kind": "arc", "seg": seg, "seg_len": arc_len, "in_seg": arc_len * i / count})
            heading = heading + angle1
            seg = seg + 1
    return samples


def phase_of(sample):
    """走行ログの phase。ターンは 4、縦横の直線は 1、斜めの直線は 2。
    実機では、斜めの直線の前後(ターンの前距離・後距離)が phase 1 になっているので、斜めの直線の始めと終わりの 15mm と、
    50mm より短い斜めの直線は 1 にする"""
    if sample["kind"] == "arc":
        return 4
    if sample["kind"] == "orth":
        return 1
    if sample["seg_len"] < 50.0:
        return 1
    if sample["in_seg"] < 15.0:
        return 1
    if sample["in_seg"] > sample["seg_len"] - 15.0:
        return 1
    return 2


# ---------------------------------------------------------------------------
# 迷路を作る：はじめは全部の区画を壁で閉じておき、道が通る区画のあいだの壁だけを取る
# ---------------------------------------------------------------------------

def cell_of(x, y):
    return (int(math.floor(x / CELL_MM)), int(math.floor(y / CELL_MM)))


def build_maze(samples, size, open_prob, open_side, rng):
    """壁を作る。hwall[(x, y)] は y 本目の横の線の x 番目の壁(区画 (x, y-1) と (x, y) のあいだ)、
    vwall[(x, y)] は x 本目の縦の線の y 番目の壁(区画 (x-1, y) と (x, y) のあいだ)。True なら壁がある"""
    hwall = {}
    vwall = {}
    for y in range(size + 1):
        for x in range(size):
            hwall[(x, y)] = True
    for x in range(size + 1):
        for y in range(size):
            vwall[(x, y)] = True
    path_cells = []
    last = None
    for s in samples:
        cell = cell_of(s["x"], s["y"])
        if cell[0] < 0 or cell[1] < 0 or cell[0] >= size or cell[1] >= size:
            raise ValueError("道が迷路の外に出た: (%.1f, %.1f)" % (s["x"], s["y"]))
        if cell != last:
            if last is not None:
                remove_wall_between(hwall, vwall, last, cell)
            if cell in path_cells and cell != path_cells[-1]:
                raise ValueError("同じ区画を 2 回通る: " + str(cell))
            if cell not in path_cells:
                path_cells.append(cell)
            last = cell
    path_set = set(path_cells)
    # 道の横の壁を、決めた側だけぜんぶ取る(片側だけ壁がある通路)
    if open_side != "":
        for s in samples:
            if s["kind"] != "orth":
                continue
            nx, ny = left_normal(s["h"])
            if open_side == "R":
                nx = -nx
                ny = -ny
            cell = cell_of(s["x"], s["y"])
            side_cell = (cell[0] + int(round(nx)), cell[1] + int(round(ny)))
            if inside(side_cell, size) and side_cell not in path_set:
                remove_wall_between(hwall, vwall, cell, side_cell)
    # 使わない区画とのあいだの壁を、決めた割合で取る(壁のないところを作る)
    for cell in path_cells:
        for (ox, oy) in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            other = (cell[0] + ox, cell[1] + oy)
            if not inside(other, size) or other in path_set:
                continue
            if rng.random() < open_prob:
                remove_wall_between(hwall, vwall, cell, other)
    return hwall, vwall, path_cells


def inside(cell, size):
    return cell[0] >= 0 and cell[1] >= 0 and cell[0] < size and cell[1] < size


def remove_wall_between(hwall, vwall, a, b):
    """となりあう 2 つの区画 a・b のあいだの壁を取る"""
    if a[0] == b[0] and b[1] == a[1] + 1:
        hwall[(a[0], b[1])] = False
    elif a[0] == b[0] and b[1] == a[1] - 1:
        hwall[(a[0], a[1])] = False
    elif a[1] == b[1] and b[0] == a[0] + 1:
        vwall[(b[0], a[1])] = False
    elif a[1] == b[1] and b[0] == a[0] - 1:
        vwall[(a[0], a[1])] = False
    else:
        raise ValueError("となりでない区画に進んだ(柱の上を通った?): %s → %s" % (a, b))


# ---------------------------------------------------------------------------
# 壁までの距離(光をまっすぐ飛ばして、最初に当たる壁・柱までの距離)
# ---------------------------------------------------------------------------

def boxes_near(hwall, vwall, size, x, y):
    """(x, y) のまわり 2 区画の、壁と柱の長方形 [(x0, y0, x1, y1), ...]"""
    cx, cy = cell_of(x, y)
    boxes = []
    for gx in range(cx - 2, cx + 4):
        for gy in range(cy - 2, cy + 4):
            if gx < 0 or gy < 0 or gx > size or gy > size:
                continue
            # 柱(いつもある)
            boxes.append((gx * CELL_MM - WALL_HALF_MM, gy * CELL_MM - WALL_HALF_MM, gx * CELL_MM + WALL_HALF_MM, gy * CELL_MM + WALL_HALF_MM))
            if hwall.get((gx, gy), False):
                boxes.append((gx * CELL_MM, gy * CELL_MM - WALL_HALF_MM, (gx + 1) * CELL_MM, gy * CELL_MM + WALL_HALF_MM))
            if vwall.get((gx, gy), False):
                boxes.append((gx * CELL_MM - WALL_HALF_MM, gy * CELL_MM, gx * CELL_MM + WALL_HALF_MM, (gy + 1) * CELL_MM))
    return boxes


def ray_distance(boxes, x, y, ux, uy, max_mm):
    """(x, y) から (ux, uy) の向きに光を飛ばし、いちばん近い長方形に当たるまでの距離。当たらなければ max_mm"""
    best = max_mm
    for (x0, y0, x1, y1) in boxes:
        t_near = -1e9
        t_far = 1e9
        hit = True
        for (p, u, lo, hi) in [(x, ux, x0, x1), (y, uy, y0, y1)]:
            if abs(u) < 1e-12:
                if p < lo or p > hi:
                    hit = False
                continue
            ta = (lo - p) / u
            tb = (hi - p) / u
            if ta > tb:
                ta, tb = tb, ta
            if ta > t_near:
                t_near = ta
            if tb < t_far:
                t_far = tb
        if not hit or t_near > t_far or t_far < 0:
            continue
        if t_near >= 0 and t_near < best:
            best = t_near
    return best


# ---------------------------------------------------------------------------
# 本当に走った線(計画の線 + 通路のまん中からの横のずれ)
# ---------------------------------------------------------------------------

def smoothstep(a):
    if a <= 0:
        return 0.0
    if a >= 1:
        return 1.0
    return a * a * (3 - 2 * a)


def lateral_offsets(samples, p, rng):
    """計画の線の点ごとの、横のずれ [mm](+ が左)"""
    # ターンごとに、出たときのずれを決める(ターンのあいだに少しずつ寄り、出たあと 100mm くらいで戻る)
    turns = []
    i = 0
    s_nom = 0.0
    arc_start = None
    for k in range(len(samples)):
        if k > 0:
            s_nom = s_nom + math.hypot(samples[k]["x"] - samples[k - 1]["x"], samples[k]["y"] - samples[k - 1]["y"])
        samples[k]["s_nom"] = s_nom
        if samples[k]["kind"] == "arc" and arc_start is None:
            arc_start = s_nom
        if samples[k]["kind"] != "arc" and arc_start is not None:
            offset = rng.gauss(0.0, p["turn_off_sd_mm"])
            # いつも寄る分は、ターンの外側を + にする(左ターンなら右へ寄る)
            if samples[k]["h"] - samples_heading_before(samples, k, arc_start) > 0:
                offset = offset - p["turn_off_mm"]
            else:
                offset = offset + p["turn_off_mm"]
            turns.append((arc_start, s_nom, offset))
            arc_start = None
        i = i + 1
    total = s_nom
    for s in samples:
        e = p["offset_mm"]
        e = e + p["sin_amp_mm"] * math.sin(2 * math.pi * s["s_nom"] / p["sin_len_mm"])
        e = e + p["slow_amp_mm"] * math.sin(2 * math.pi * s["s_nom"] / 3000.0)
        for (start, end, offset) in turns:
            if s["s_nom"] < start:
                continue
            if s["s_nom"] <= end:
                e = e + offset * smoothstep((s["s_nom"] - start) / max(1.0, end - start))
            else:
                e = e + offset * math.exp(-(s["s_nom"] - end) / 50.0)
        # スタートは区画のまん中に置くので、はじめの 150mm でずれを 0 から増やす
        e = e * smoothstep(s["s_nom"] / 150.0)
        s["e"] = e
    return total


def samples_heading_before(samples, k, arc_start):
    """ターンに入る前の向き(arc_start の手前の点の向き)"""
    j = k - 1
    while j > 0 and samples[j]["s_nom"] >= arc_start:
        j = j - 1
    return samples[j]["h"]


def true_path(samples):
    """横のずれを足した、本当に走った線。点ごとに xt, yt, ht(向き), st(走った長さ) を足す"""
    for s in samples:
        nx, ny = left_normal(s["h"])
        s["xt"] = s["x"] + s["e"] * nx
        s["yt"] = s["y"] + s["e"] * ny
    n = len(samples)
    st = 0.0
    for k in range(n):
        if k > 0:
            st = st + math.hypot(samples[k]["xt"] - samples[k - 1]["xt"], samples[k]["yt"] - samples[k - 1]["yt"])
        samples[k]["st"] = st
        # 向きは、前後の点を結んだ向き(ずれが変わるところでは、機体は少し斜めに向いている)
        a = max(0, k - 1)
        b = min(n - 1, k + 1)
        dx = samples[b]["xt"] - samples[a]["xt"]
        dy = samples[b]["yt"] - samples[a]["yt"]
        h = math.degrees(math.atan2(-dx, dy))
        # 計画の向き(つながった値)にいちばん近くなるように 360° を足し引きする
        while h - s_h(samples[k]) > 180:
            h = h - 360
        while h - s_h(samples[k]) < -180:
            h = h + 360
        samples[k]["ht"] = h
    return st


def s_h(sample):
    return sample["h"]


# ---------------------------------------------------------------------------
# 速さ(直線は速く、ターンは決まった速さ。加速度の上限で、前から・後ろから 2 回なぞる)
# ---------------------------------------------------------------------------

def speed_profile(samples, p):
    n = len(samples)
    limit = []
    for s in samples:
        if s["kind"] == "arc":
            limit.append(p["v_turn"])
        else:
            limit.append(p["v_max"])
    v = [0.0] * n
    for k in range(1, n):
        ds = samples[k]["st"] - samples[k - 1]["st"]
        v[k] = min(limit[k], math.sqrt(v[k - 1] ** 2 + 2 * p["accel"] * ds))
    v[n - 1] = 0.0
    for k in range(n - 2, -1, -1):
        ds = samples[k + 1]["st"] - samples[k]["st"]
        v[k] = min(v[k], math.sqrt(v[k + 1] ** 2 + 2 * p["accel"] * ds))
    t = 0.0
    for k in range(n):
        if k > 0:
            ds = samples[k]["st"] - samples[k - 1]["st"]
            t = t + 2 * ds / max(1e-6, v[k] + v[k - 1])
        samples[k]["t"] = t
        samples[k]["v"] = v[k]


# ---------------------------------------------------------------------------
# ログの行を作る
# ---------------------------------------------------------------------------

def find_index(samples, t, start):
    """時刻 t の点の番号(start から先を探す)"""
    k = start
    while k + 1 < len(samples) and samples[k + 1]["t"] <= t:
        k = k + 1
    return k


def interp(samples, k, t, key):
    """k 番目と k+1 番目の点のあいだを、時刻 t で比例配分した key の値"""
    if k + 1 >= len(samples):
        return samples[k][key]
    t0 = samples[k]["t"]
    t1 = samples[k + 1]["t"]
    a = 0.0
    if t1 > t0:
        a = (t - t0) / (t1 - t0)
    if a > 1:
        a = 1.0
    return samples[k][key] + (samples[k + 1][key] - samples[k][key]) * a


def side_ray(hwall, vwall, size, x, y, h, ahead_mm, side):
    """横のセンサが見る距離。車軸から ahead_mm 前の点から、横(side が +1 なら左、-1 なら右)へ光を飛ばす"""
    dx, dy = direction(h)
    nx, ny = left_normal(h)
    px = x + ahead_mm * dx
    py = y + ahead_mm * dy
    boxes = boxes_near(hwall, vwall, size, px, py)
    return ray_distance(boxes, px, py, side * nx, side * ny, 200.0)


def front_ray(hwall, vwall, size, x, y, h, side):
    """前のセンサ(左前 side=+1、右前 -1)が見る、前の壁までの距離"""
    dx, dy = direction(h)
    nx, ny = left_normal(h)
    px = x + 20.0 * dx + side * 12.0 * nx
    py = y + 20.0 * dy + side * 12.0 * ny
    boxes = boxes_near(hwall, vwall, size, px, py)
    return ray_distance(boxes, px, py, dx, dy, 200.0)


def clamp(value, lo, hi):
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


# 横のセンサの表(ctrl/wall_dist.c)。距離から、センサの値の目安を出す(グラフ用。ビューアの線には使わない)
LEFT_TABLE = [(28, 2560), (34, 2020), (40, 1600), (46, 1270), (52, 1070), (58, 890), (64, 757)]
RIGHT_TABLE = [(28, 1775), (34, 1255), (40, 975), (46, 905), (52, 645), (58, 530), (64, 362)]


def sensor_value(table, dist_mm):
    if dist_mm <= table[0][0]:
        return table[0][1]
    for i in range(len(table) - 1):
        d0, v0 = table[i]
        d1, v1 = table[i + 1]
        if dist_mm <= d1:
            return v0 + (v1 - v0) * (dist_mm - d0) / (d1 - d0)
    return 150


def wall_used(hwall, vwall, size, x, y, h, p, side, use_mm, bias_mm, jitter):
    """横の壁を補正に使うか(実機の ctrl/wall_ctrl.c をまねる)：
    車軸から lead_on 前の点・距離を測る点・lead_off 前の点の 3 つで、距離が use_mm より近いときだけ使う。
    実機の光は広がっていて、値が下がり始めたところで壁の終わりとみなす(壁の終わりの見分け)ので、使わなくなるのは早く(lead_off)、
    値が 7 割まで上がってから使うので、使い始めるのは遅い(lead_on)。
    jitter は、その柱(壁の端)でのばらつき(edge_jitter で決める)。
    実機はセンサの値で決めるので、感度のずれ bias_mm を足した距離でくらべる"""
    if side > 0:
        lead_on = p["lead_on_L_mm"]
        lead_off = p["lead_off_L_mm"]
    else:
        lead_on = p["lead_on_R_mm"]
        lead_off = p["lead_off_R_mm"]
    for ahead in [lead_on + jitter, p["sensor_ahead_mm"], lead_off + jitter]:
        if side_ray(hwall, vwall, size, x, y, h, ahead, side) + bias_mm >= use_mm:
            return False
    return True


def edge_jitter(jitters, jitter_rng, p, x, y, h, side):
    """横のセンサが見ている柱(壁の端)ごとのばらつき [mm]。距離を測る点から横へ半区画の、いちばん近い柱で決め、
    同じ柱では同じ値を使う(行ごとに変えると、壁を使う・使わないが行ごとに入れかわってしまう)"""
    dx, dy = direction(h)
    nx, ny = left_normal(h)
    px = x + p["sensor_ahead_mm"] * dx + side * HALF_MM * nx
    py = y + p["sensor_ahead_mm"] * dy + side * HALF_MM * ny
    key = (int(round(px / CELL_MM)), int(round(py / CELL_MM)))
    if key not in jitters:
        jitters[key] = jitter_rng.gauss(0.0, p["edge_jitter_mm"])
    return jitters[key]


def make_rows(samples, hwall, vwall, p, rng):
    """ログの行と、正解の行を作る"""
    size = p["maze_size"]
    t_end = samples[-1]["t"]
    rows = []
    truth = []
    jitters = {}                                 # 柱ごとのばらつき(edge_jitter)
    jitter_rng = random.Random(p["seed"] + 1000)  # ほかの乱数の順番を変えないように、別に作る
    k = 0
    gyro_walk = 0.0
    h0 = samples[0]["ht"]
    enc = 0.0
    last_st = 0.0
    last_phase = 1
    row_count = int(t_end / ROW_DT_S) + 1 + p["stop_rows"]
    prev = None
    for r in range(row_count):
        t = r * ROW_DT_S
        k = find_index(samples, t, k)
        x = interp(samples, k, t, "xt")
        y = interp(samples, k, t, "yt")
        h = interp(samples, k, t, "ht")
        st = interp(samples, k, t, "st")
        v = interp(samples, k, t, "v")
        if t > t_end:
            v = 0.0
        sample = samples[k]
        phase = phase_of(sample)
        if t > t_end:
            phase = last_phase
        last_phase = phase
        # エンコーダ：本当に進んだ長さ × 倍率(ターンのあいだは、さらにターンの倍率)
        ds = st - last_st
        last_st = st
        scale = p["enc_scale"]
        if phase == 4:
            scale = scale * p["enc_turn_scale"]
        enc = enc + ds * scale
        # ジャイロ：本当に回った角度 × 倍率 + 流れ + ゆれ
        gyro_walk = gyro_walk + rng.gauss(0.0, p["gyro_noise_deg"] * 0.1)
        angle = (h - h0) * p["gyro_scale"] + p["gyro_bias_dps"] * t + gyro_walk + rng.gauss(0.0, p["gyro_noise_deg"])
        # 目標の向き
        if p["target"] == "grid":
            target = interp(samples, k, t, "h")
        else:
            target = angle + rng.gauss(0.0, 0.3)
        # 横のセンサ
        if phase == 2:
            dist_l = clamp(front_ray(hwall, vwall, size, x, y, h, 1) + rng.gauss(0, p["dist_noise_mm"]), 34.0, 109.0)
            dist_r = clamp(front_ray(hwall, vwall, size, x, y, h, -1) + rng.gauss(0, p["dist_noise_mm"]), 34.0, 109.0)
            wall = 0
            if dist_l < 60:
                wall = 1
            if dist_r < 60:
                wall = 2
            sensor_l = 3000 - dist_l * 20
            sensor_r = 3000 - dist_r * 20
        else:
            ray_l = side_ray(hwall, vwall, size, x, y, h, p["sensor_ahead_mm"], 1) + p["dist_bias_L_mm"]
            ray_r = side_ray(hwall, vwall, size, x, y, h, p["sensor_ahead_mm"], -1) + p["dist_bias_R_mm"]
            dist_l = clamp(ray_l + rng.gauss(0, p["dist_noise_mm"]), DIST_MIN_MM, DIST_MAX_MM)
            dist_r = clamp(ray_r + rng.gauss(0, p["dist_noise_mm"]), DIST_MIN_MM, DIST_MAX_MM)
            wall = 0
            jitter_l = edge_jitter(jitters, jitter_rng, p, x, y, h, 1)
            jitter_r = edge_jitter(jitters, jitter_rng, p, x, y, h, -1)
            if wall_used(hwall, vwall, size, x, y, h, p, 1, LEFT_USE_MM, p["dist_bias_L_mm"], jitter_l):
                wall = wall + 1
            if wall_used(hwall, vwall, size, x, y, h, p, -1, RIGHT_USE_MM, p["dist_bias_R_mm"], jitter_r):
                wall = wall + 2
            sensor_l = sensor_value(LEFT_TABLE, ray_l)
            sensor_r = sensor_value(RIGHT_TABLE, ray_r)
        # 速さ・角速度
        w = 0.0
        w_target = 0.0
        acc = 0.0
        if prev is not None:
            w = (angle - prev["angle"]) / ROW_DT_S
            w_target = (target - prev["target"]) / ROW_DT_S
            acc = (v - prev["v"]) / ROW_DT_S
        omega_rad = math.radians(w)
        wall_p = 0.0
        if phase == 4:
            wall_p = v * omega_rad / 1000.0  # turn_acc=1 のログでは、ターンの行の wall_p が横の加速度 [m/s^2]
        v_l = v - omega_rad * TREAD_MM / 2
        v_r = v + omega_rad * TREAD_MM / 2
        volt = 0.3 + v * 0.000845
        row = {
            "t": t, "x": enc, "v": v * p["enc_scale"], "v_target": v, "w": w, "w_target": w_target, "angle": angle,
            "sensor_L": sensor_l, "sensor_R": sensor_r, "dist_L": dist_l, "dist_R": dist_r, "wall": wall,
            "wall_err": 0.0, "wall_p": wall_p, "wall_d": 0.0, "wall_out": wall_p, "volt_L": volt, "volt_R": volt,
            "batt": 7.2, "phase": phase, "acc_y": acc, "target": target, "v_L": v_l, "v_R": v_r,
        }
        rows.append(row)
        prev = row
        truth.append({"t": t, "x_true": x, "y_true": y, "heading_true": h, "s_true": st, "e_true": interp(samples, k, t, "e"),
                      "heading_nominal": interp(samples, k, t, "h"), "phase": phase})
    return rows, truth


# ---------------------------------------------------------------------------
# ファイルに書く
# ---------------------------------------------------------------------------

def write_log(path, rows, p, memo):
    full = 0
    if len(rows) > MAX_ROWS:
        rows = rows[:MAX_ROWS]
        full = 1
    columns = "t,x,v,v_target,w,w_target,angle,sensor_L,sensor_R,dist_L,dist_R,wall,wall_err,wall_p,wall_d,wall_out,volt_L,volt_R,batt,phase,acc_y"
    if p["target"] != "none":
        columns = columns + ",angle_target"
    columns = columns + ",v_L,v_R"
    with open(path, "w", newline="\n") as f:
        f.write("# memo: %s\n" % memo)
        f.write("#BEGIN LOG dt=0.008 n=%d div=8 full=%d turn_acc=1 suction=0.0\n" % (len(rows), full))
        f.write(columns + "\n")
        for r in rows:
            text = "%.3f,%.1f,%d,%d,%.1f,%.1f,%.1f,%d,%d,%.1f,%.1f,%d,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,%.2f,%d,%d" % (
                r["t"], r["x"], round(r["v"]), round(r["v_target"]), r["w"], r["w_target"], r["angle"],
                round(r["sensor_L"]), round(r["sensor_R"]), r["dist_L"], r["dist_R"], r["wall"],
                r["wall_err"], r["wall_p"], r["wall_d"], r["wall_out"], r["volt_L"], r["volt_R"], r["batt"],
                r["phase"], round(r["acc_y"]))
            if p["target"] != "none":
                text = text + ",%.1f" % r["target"]
            text = text + ",%d,%d" % (round(r["v_L"]), round(r["v_R"]))
            f.write(text + "\n")
        f.write("#END LOG\n")
    return len(rows), full


def hex_line(bits):
    """壁のあり・なしの並び(0 番目から)を、16 進の文字に直す(0 番目の壁がいちばん下の桁)"""
    value = 0
    for i in range(len(bits)):
        if bits[i]:
            value = value + 2 ** i
    digits = len(bits) // 4
    return ("%0" + str(digits) + "X") % value


def write_maze(path, hwall, vwall, size, goal):
    lines = ["#BEGIN MAZE size=%d goal_x=%d goal_y=%d" % (size, goal[0], goal[1]), "MAZE_DUMP_BEGIN %d" % size]
    for y in range(size + 1):
        lines.append("ROW %d %s" % (y, hex_line([hwall[(x, y)] for x in range(size)])))
    for x in range(size + 1):
        lines.append("COL %d %s" % (x, hex_line([vwall[(x, y)] for y in range(size)])))
    # 見た壁：全部見たことにする
    for y in range(size + 1):
        lines.append("LROW %d %s" % (y, hex_line([True] * size)))
    for x in range(size + 1):
        lines.append("LCOL %d %s" % (x, hex_line([True] * size)))
    lines.append("MAZE_DUMP_END")
    lines.append("unknown walls: 0")
    lines.append("#END MAZE")
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")


def write_truth(path, truth, rows_written):
    with open(path, "w", newline="\n") as f:
        f.write("t,x_true,y_true,heading_true,s_true,e_true,heading_nominal,phase\n")
        for r in truth[:rows_written]:
            f.write("%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%d\n" % (
                r["t"], r["x_true"], r["y_true"], r["heading_true"], r["s_true"], r["e_true"], r["heading_nominal"], r["phase"]))


def clearance_check(samples, hwall, vwall, size):
    """本当に走った線と、壁・柱のいちばん近い距離 [mm](機体の幅の半分 約 20mm より大きければ当たらない)"""
    best = 1e9
    for k in range(0, len(samples), 4):
        s = samples[k]
        for (x0, y0, x1, y1) in boxes_near(hwall, vwall, size, s["xt"], s["yt"]):
            dx = max(x0 - s["xt"], 0.0, s["xt"] - x1)
            dy = max(y0 - s["yt"], 0.0, s["yt"] - y1)
            d = math.hypot(dx, dy)
            if d < best:
                best = d
    return best


def run_scenario(name, out_dir, index):
    p = dict(DEFAULTS)
    p.update(SCENARIOS[name])
    rng = random.Random(p["seed"])
    points = build_polyline(p["path"])
    samples = sample_path(points)
    hwall, vwall, cells = build_maze(samples, p["maze_size"], p["open_prob"], p["open_side"], rng)
    lateral_offsets(samples, p, rng)
    true_path(samples)
    speed_profile(samples, p)
    rows, truth = make_rows(samples, hwall, vwall, p, rng)
    # ファイル名は、実機と同じ「日時_種類.txt」。迷路はログの 1 秒前(実機と同じ)
    stamp_log = "20261215-12%02d30" % index
    stamp_maze = "20261215-12%02d29" % index
    count, full = write_log(os.path.join(out_dir, stamp_log + "_log.txt"), rows, p, "sim-" + name)
    write_truth(os.path.join(out_dir, stamp_log + "_truth.csv"), truth, count)
    end_cell = cell_of(truth[count - 1]["x_true"], truth[count - 1]["y_true"])
    if p["maze_file"]:
        write_maze(os.path.join(out_dir, stamp_maze + "_maze.txt"), hwall, vwall, p["maze_size"], end_cell)
    gap = clearance_check(samples, hwall, vwall, p["maze_size"])
    print("%-22s %s_log.txt  %4d 行 full=%d  %.2f 秒  走った長さ %.0fmm  終わりの区画 %s  壁とのすきま最小 %.1fmm" % (
        name, stamp_log, count, full, samples[-1]["t"], samples[-1]["st"], end_cell, gap))


def main():
    parser = argparse.ArgumentParser(description="ビューアの走った線を確かめるための、仮想の最短走行を作る")
    parser.add_argument("out_dir", nargs="?", help="出力先のフォルダ(logs/ ではないところ)")
    parser.add_argument("--scenario", action="append", help="作る場面の名前(何回でも書ける)")
    parser.add_argument("--all", action="store_true", help="決めてある場面を全部作る")
    parser.add_argument("--list", action="store_true", help="場面の一覧を出す")
    args = parser.parse_args()
    names = list(SCENARIOS.keys())
    if args.list:
        for name in names:
            print(name, SCENARIOS[name])
        return
    if args.out_dir is None:
        parser.error("出力先のフォルダを書いてください")
    if os.path.basename(os.path.normpath(args.out_dir)) == "logs":
        parser.error("logs/ には実機のデータだけを置くので、別のフォルダにしてください")
    os.makedirs(args.out_dir, exist_ok=True)
    chosen = names
    if not args.all:
        if not args.scenario:
            parser.error("--all か --scenario 名前 を書いてください")
        chosen = args.scenario
    for name in chosen:
        if name not in SCENARIOS:
            sys.exit("そんな場面はない: " + name)
        run_scenario(name, args.out_dir, names.index(name))


if __name__ == "__main__":
    main()
