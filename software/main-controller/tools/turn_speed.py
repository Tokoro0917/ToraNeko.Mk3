#!/usr/bin/env python3
"""
turn_speed.py
走行ログのスラローム（phase 4）の行から、IMU の横の加速度で「床の上の本当の速さ」を求めて、
エンコーダの速さとくらべる（2026-12-14）。

■ なぜ調べるか
  大回り 180° は、速さによらず約 13mm 内側を回る（config/turn_params.h のコメント）。エンコーダの速さとジャイロの角度で
  位置を足していくと、計画どおりの幅（98mm）になるので、ずれはログに出ないところ（タイヤと床のあいだ）で起きている。
  もし曲がっているあいだ、床の上の速さがエンコーダの速さより遅いなら、同じ角速度で小さく回るので、内側を回る。
  それを、エンコーダを使わずに（IMU だけで）確かめる。

■ 使い方
  1. 2026-12-14 より後のファームウェアで、モード3 のターン（大回り 180° など）を走らせ、モード7 No.1 でログを出して logs/ に保存する
     （そのログは #BEGIN LOG の行に turn_acc=1 が付く。付いていない古いログは、wall_p の列が横壁制御の P 項なので計算しない）
  2. ターミナルで
       python tools/turn_speed.py logs/20261215-xxxxxx_log.txt
  3. ターンごとに「床の上の速さ ÷ エンコーダの速さ」が出る。1.00 なら空回りなし。0.87 なら、床の上では 13% 遅い
     （大回り 180° の幅 98mm なら、98 × 0.87 = 85mm になる）

■ 計算
  機体のまん中（左右のタイヤのまん中）が、速さ v [mm/s]・角速度 ω [rad/s] で曲がると、横向き（左が +）の加速度は v × ω。
  なので、ターンのあいだの横の加速度を足したもの ÷（エンコーダの速さ × ω を足したもの）が、床の上の速さの割合になる。
  IMU はまん中にないので、IMU の加速度には次の 2 つが混ざる。引いてから使う：
    - 前後のずれ L（IMU が車軸より前なら +）：角加速度 α × L。ターン全体で足すと L ×（終わりの ω − 始めの ω）になる
    - 左右のずれ d（IMU がまん中より左なら +）：− ω² × d（左に曲がるとき、左にある IMU は回る中心に近いので小さく出る）
  IMU の X が左向きか右向きかはわからないので、エンコーダの v × ω と同じ向きになるほうを選ぶ（向きも表示する）。
  加速度のゼロ点は、走る前にジャイロと一緒に測って引いてある（drv/imu.c）。
"""

import math
import sys
from pathlib import Path

# IMU の位置（基板の TORANEKO.Mk3.kicad_pcb の U1。2026-12-14 に読んだ）
#   IMU (106.2, 78.8)、左右のホイールのまん中 x = 109.9（配置ガイドのホイールの位置から）、車軸 y = 66.05（エンコーダ基板のまん中）
#   KiCad の y は下が +、機体の前は y が小さいほう（前のセンサが y 42 くらい）
IMU_LEFT_MM = 109.9 - 106.2       # 3.7mm 左
IMU_FORWARD_MM = 66.05 - 78.8     # -12.75mm（車軸より後ろ）

LOG_PHASE_TURN = 4   # sys/log.h の LOG_PHASE_TURN（スラロームのターン）
DEG_TO_RAD = math.pi / 180.0


NEEDED_COLUMNS = ("t", "v", "w", "wall_p", "phase")


def read_log(path):
    """走行ログのファイルを読み、(turn_acc=1 の印があるか, 1 行ずつの値（t, v, w, wall_p, phase）のリスト) を返す"""
    rows = []
    columns = None
    has_turn_acc = False
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.startswith("#BEGIN LOG"):
            # 2026-12-14 より後のファームウェアは、この行に turn_acc=1 を付ける（ターンの行の wall_p が横の加速度という印）
            if "turn_acc=1" in line.split():
                has_turn_acc = True
            continue
        if line.startswith("#"):
            continue
        if line.startswith("t,"):
            columns = line.split(",")
            for name in NEEDED_COLUMNS:
                if name not in columns:
                    print("  列 %s がない（走行ログではないか、古い形のログ）" % name)
                    return has_turn_acc, []
            continue
        if columns is None or line.strip() == "":
            continue
        values = line.split(",")
        if len(values) != len(columns):
            continue
        row = {}
        for name in NEEDED_COLUMNS:
            row[name] = float(values[columns.index(name)])
        rows.append(row)
    return has_turn_acc, rows


def split_turns(rows):
    """phase が 4（ターン）の行が続くところを、1 つのターンとして分けて返す"""
    turns = []
    current = []
    for row in rows:
        if int(row["phase"]) == LOG_PHASE_TURN:
            current.append(row)
        else:
            if len(current) >= 5:
                turns.append(current)
            current = []
    if len(current) >= 5:
        turns.append(current)
    return turns


def check_turn(turn):
    """1 つのターンで、床の上の速さ ÷ エンコーダの速さ を求めて表示する"""
    sum_encoder = 0.0   # エンコーダの速さ × ω を足したもの [mm/s² × s]
    sum_imu = 0.0       # IMU の横の加速度（m/s² を mm/s² に直したもの）を足したもの
    sum_omega2 = 0.0    # ω² を足したもの（左右のずれ d の分を引くため）
    turned_deg = 0.0
    for i in range(1, len(turn)):
        dt_s = turn[i]["t"] - turn[i - 1]["t"]
        omega_rad_s = turn[i]["w"] * DEG_TO_RAD
        sum_encoder = sum_encoder + turn[i]["v"] * omega_rad_s * dt_s
        sum_imu = sum_imu + turn[i]["wall_p"] * 1000.0 * dt_s
        sum_omega2 = sum_omega2 + omega_rad_s * omega_rad_s * dt_s
        turned_deg = turned_deg + turn[i]["w"] * dt_s

    # IMU の X の向き：エンコーダの v × ω と同じ向きになるほう
    sign = 1.0
    if sum_imu * sum_encoder < 0.0:
        sign = -1.0
    sum_imu = sum_imu * sign

    # IMU の位置のずれの分を引く（先頭のコメントの「計算」）
    omega_change_rad_s = (turn[-1]["w"] - turn[0]["w"]) * DEG_TO_RAD
    sum_center = sum_imu - IMU_FORWARD_MM * omega_change_rad_s + IMU_LEFT_MM * sum_omega2

    speed_mm_s = 0.0
    for row in turn:
        speed_mm_s = speed_mm_s + row["v"]
    speed_mm_s = speed_mm_s / len(turn)

    if sum_encoder == 0.0:
        print("  t=%.3f s：角速度が 0 なので計算できない" % turn[0]["t"])
        return
    ratio = sum_center / sum_encoder
    ratio_no_offset = sum_imu / sum_encoder
    direction = "+ が左"
    if sign < 0.0:
        direction = "+ が右"
    print("  t=%.3f s  %.0f°  %.0f mm/s  床の上の速さ ÷ エンコーダの速さ = %.3f（IMU の位置を直す前 %.3f。IMU の X は %s）"
          % (turn[0]["t"], turned_deg, speed_mm_s, ratio, ratio_no_offset, direction))


def main():
    if len(sys.argv) < 2:
        print("使い方: python tools/turn_speed.py 走行ログ（*_log*.txt）...")
        return
    for path in sys.argv[1:]:
        print(path)
        has_turn_acc, rows = read_log(path)
        if not has_turn_acc:
            print("  #BEGIN LOG の行に turn_acc=1 がない（2026-12-14 より前のファームウェアのログ）ので、計算しない")
            continue
        turns = split_turns(rows)
        if len(turns) == 0:
            print("  ターン（phase 4）の行がない")
        for turn in turns:
            check_turn(turn)


if __name__ == "__main__":
    main()
