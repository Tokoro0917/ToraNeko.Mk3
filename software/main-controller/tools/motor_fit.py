#!/usr/bin/env python3
"""
motor_fit.py
走行ログから、前に進む分のフィードフォワードの係数（config/ctrl_gains.h）を求める（2026-12-15）。

  モーターにかけた電圧 = 速さ × FF_SPEED_V_PER_MM_S + 加速度 × FF_ACCEL_V_PER_MM_S2 + 摩擦

の 3 つ（FF_SPEED・FF_ACCEL・摩擦）を、走行ログの行から最小二乗法で求め、今の値とくらべる。

■ 使い方
  1. モード4 No.14（吸引なし）と No.15（吸引あり）を走らせる。置き方は加速度テストと同じ
     （スタート区画に、お尻を後ろの壁に付ける。4 区画まっすぐの通路）。決めた電圧をかけたまま 150mm 進んで止まる
  2. モード7 No.1 でログを出して、logs/ に保存する（ビューアで「ファイルに保存」）
  3. ターミナルで、保存した走行ログ（*_log.txt）を渡す。何個でもよい
       python tools/motor_fit.py logs/20261215-200000_log.txt logs/20261215-200100_log.txt

■ どの行を使うか
  - モード4 No.14・15 のログ：電圧を決めたまま進んだ行（phase が 0）だけを使う。制御が入っていないので、
    モーターと機体そのものの性質が、いちばんきれいに出る
  - それより前のログ（加速度テスト・直進のテストなど。phase が 0 の行がない）：まっすぐ走った行（phase が 1）を使う。
    制御が入っていても、「かけた電圧」と「本当の速さ・加速度」の関係は同じなので、係数は出せる。
    ただし、加速度が一定の区間が多いと、FF_SPEED と FF_ACCEL を分けにくい（下の「分けにくさ」を見る）
  - 遅すぎる行（MIN_SPEED_MM_S より遅い）は使わない。止まっているときは、摩擦の向きが決まらないため
  - 電圧が急に変わったところ（走り始め、2 段目に上げたところ、制御に戻したところ）の前後 ACC_WINDOW_S は使わない。
    加速度は前後 ACC_WINDOW_S の行から出すので、急に変わったところをまたぐと、加速度がならされてずれるため

■ 加速度の出し方
  エンコーダの速さ（v の列）の、前後 ACC_WINDOW_S の行に、直線を当てはめた傾き（ビューアの「直進の加速度」と同じ考え方。
  ビューアは前後 10ms、ここは 25ms）。
  IMU の前後の加速度（acc_y の列）を使った答えも、くらべるために出す（吸引ファンの揺れが入るので、ばらつきは大きい）

■ 摩擦の分け方（ctrl/control.c の forward_friction_v()）
  吸引しないときは FF_FRICTION_V、吸引するときは FF_FRICTION_V + FF_SUCTION_FRICTION_V を足している。
  吸引なし（No.14）の摩擦が FF_FRICTION_V、吸引あり（No.15）の摩擦 − FF_FRICTION_V が FF_SUCTION_FRICTION_V になる。
  吸引しているかは、ログの #BEGIN LOG の行の suction=（吸引の電圧のいちばん大きい値）で見分ける
"""

import math
import re
import sys
from pathlib import Path

MIN_SPEED_MM_S = 20.0    # これより遅い行は使わない [mm/s]
ACC_WINDOW_S = 0.025     # 加速度を出すときに、前後に見る時間 [s]（速さのはね〈1 行 約 9mm/s〉で加速度がばらつかないように、少し長め）
JUMP_V = 0.05            # 1 行で、左右の電圧の平均がこれ以上変わったら「急に変わった」とする [V]
MIN_ROWS = 30            # 少なくともこれだけの行がないと、求めない

CTRL_GAINS_PATH = Path(__file__).resolve().parent.parent / "TORANEKO.Mk3" / "App" / "config" / "ctrl_gains.h"
GAIN_NAMES = ("FF_SPEED_V_PER_MM_S", "FF_ACCEL_V_PER_MM_S2", "FF_FRICTION_V", "FF_SUCTION_FRICTION_V")
NEEDED_COLUMNS = ("t", "v", "volt_L", "volt_R", "phase")


def read_gains():
    """config/ctrl_gains.h から、今の係数を読む。読めなかったものは None"""
    gains = {}
    for name in GAIN_NAMES:
        gains[name] = None
    if not CTRL_GAINS_PATH.exists():
        return gains
    text = CTRL_GAINS_PATH.read_text(encoding="utf-8")
    for name in GAIN_NAMES:
        match = re.search(r"#define\s+" + name + r"\s+([0-9.eE+-]+)f?", text)
        if match:
            gains[name] = float(match.group(1))
    return gains


def read_log(path):
    """走行ログを読む。(suction_v, 行の list, 問題) を返す。行は列の名前 → 値 の辞書。
    読めないときは、行を空にして、問題にわけを入れる"""
    suction_v = None
    header = None
    rows = []
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.strip()
        if line.startswith("#BEGIN LOG"):
            if header is not None:
                return suction_v, [], "走行ログが 2 つ以上入っている（1 つずつのファイルにして渡す）"
            match = re.search(r"suction=([0-9.]+)", line)
            if match:
                suction_v = float(match.group(1))
            continue
        if line.startswith("#") or not line:
            continue
        if line.startswith("t,"):
            header = line.split(",")
            continue
        if header is None:
            continue
        parts = line.split(",")
        if len(parts) != len(header):
            continue  # 送る途中で文字が欠けた行
        try:
            values = [float(p) for p in parts]
        except ValueError:
            continue
        rows.append(dict(zip(header, values)))
    if header is None:
        return suction_v, [], "走行ログ（t, で始まる行）がない"
    for name in NEEDED_COLUMNS:
        if name not in header:
            return suction_v, [], name + " の列がない（古い形のログ）"
    return suction_v, rows, None


def add_accel(rows):
    """行ごとに、エンコーダの速さの傾き（加速度）を acc_enc に入れる（前後 ACC_WINDOW_S の行に直線を当てはめる）"""
    count = len(rows)
    low = 0
    high = 0
    for i in range(count):
        t_now = rows[i]["t"]
        while rows[low]["t"] < t_now - ACC_WINDOW_S:
            low = low + 1
        while high + 1 < count and rows[high + 1]["t"] <= t_now + ACC_WINDOW_S:
            high = high + 1
        window = rows[low:high + 1]
        mean_t = sum(r["t"] for r in window) / len(window)
        mean_v = sum(r["v"] for r in window) / len(window)
        top = 0.0
        bottom = 0.0
        for r in window:
            top = top + (r["t"] - mean_t) * (r["v"] - mean_v)
            bottom = bottom + (r["t"] - mean_t) * (r["t"] - mean_t)
        if bottom > 0.0:
            rows[i]["acc_enc"] = top / bottom
        else:
            rows[i]["acc_enc"] = 0.0


def jump_times(rows, use_phase):
    """電圧や動きが急に変わった時刻の list を返す（走り始め、電圧が JUMP_V 以上変わった行、phase が変わった行）"""
    times = [rows[0]["t"]]
    for i in range(1, len(rows)):
        volt = (rows[i]["volt_L"] + rows[i]["volt_R"]) / 2
        last_volt = (rows[i - 1]["volt_L"] + rows[i - 1]["volt_R"]) / 2
        if use_phase == 0 and abs(volt - last_volt) >= JUMP_V:
            times.append(rows[i]["t"])
        if rows[i]["phase"] != rows[i - 1]["phase"]:
            times.append(rows[i]["t"])
    return times


def near_jump(t, times):
    """時刻 t が、急に変わった時刻のどれかの前後 ACC_WINDOW_S に入っているか"""
    for jump_t in times:
        if abs(t - jump_t) <= ACC_WINDOW_S:
            return True
    return False


def pick_rows(rows):
    """係数を求めるのに使う行を選ぶ。(行の list, 使った phase) を返す"""
    use_phase = 0
    if not any(r["phase"] == 0 for r in rows):
        use_phase = 1  # phase 0 の行がない（No.14・15 より前のログ）：まっすぐ走った行を使う
    times = jump_times(rows, use_phase)
    picked = []
    for r in rows:
        if r["phase"] != use_phase:
            continue
        if r["v"] < MIN_SPEED_MM_S:
            continue
        if near_jump(r["t"], times):
            continue
        picked.append(r)
    return picked, use_phase


def det3(m):
    """3 × 3 の行列式"""
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def fit(rows, accel_name):
    """電圧 = k_speed × 速さ + k_accel × 加速度 + friction を最小二乗法で解く。
    (k_speed, k_accel, friction, 残りのばらつき [V], 分けにくさ) を返す。解けなければ None。
    3 つの式（正規方程式）を、クラメルの公式（行列式の割り算）で解く"""
    # 1 行ずつの (速さ, 加速度, 1) と 電圧 から、正規方程式の左辺 matrix と右辺 right を作る
    matrix = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    right = [0.0, 0.0, 0.0]
    for r in rows:
        x = [r["v"], r[accel_name], 1.0]
        volt = (r["volt_L"] + r["volt_R"]) / 2
        for a in range(3):
            for b in range(3):
                matrix[a][b] = matrix[a][b] + x[a] * x[b]
            right[a] = right[a] + x[a] * volt
    whole = det3(matrix)
    if whole == 0.0:
        return None
    answers = []
    for column in range(3):
        replaced = [row[:] for row in matrix]
        for a in range(3):
            replaced[a][column] = right[a]
        answers.append(det3(replaced) / whole)
    k_speed, k_accel, friction = answers
    squares = 0.0
    for r in rows:
        volt = (r["volt_L"] + r["volt_R"]) / 2
        guess = k_speed * r["v"] + k_accel * r[accel_name] + friction
        squares = squares + (volt - guess) ** 2
    spread_v = math.sqrt(squares / len(rows))
    # 分けにくさ：速さと加速度の相関の大きさ（1 に近いほど、FF_SPEED と FF_ACCEL を分けにくい）
    mean_v = sum(r["v"] for r in rows) / len(rows)
    mean_a = sum(r[accel_name] for r in rows) / len(rows)
    sv = sum((r["v"] - mean_v) ** 2 for r in rows)
    sa = sum((r[accel_name] - mean_a) ** 2 for r in rows)
    sva = sum((r["v"] - mean_v) * (r[accel_name] - mean_a) for r in rows)
    tangle = 0.0
    if sv > 0.0 and sa > 0.0:
        tangle = abs(sva) / math.sqrt(sv * sa)
    return k_speed, k_accel, friction, spread_v, tangle


def show(label, result):
    """求めた係数を 1 行で出す"""
    if result is None:
        print(f"    {label}: 解けない（行がそろっていない）")
        return
    k_speed, k_accel, friction, spread_v, tangle = result
    print(f"    {label}: FF_SPEED {k_speed:.6f} V/(mm/s)  FF_ACCEL {k_accel:.6f} V/(mm/s²)  摩擦 {friction:.3f} V"
          f"  （残りのばらつき {spread_v:.3f} V、分けにくさ {tangle:.2f}）")


def main():
    paths = sys.argv[1:]
    if not paths:
        print(__doc__)
        return 1
    gains = read_gains()
    print("今の値（config/ctrl_gains.h）:")
    for name in GAIN_NAMES:
        print(f"  {name} = {gains[name]}")
    print()

    no_suction_friction = []
    suction_friction = []
    for path in paths:
        suction_v, rows, problem = read_log(path)
        print(Path(path).name)
        if problem is not None:
            print(f"  読めない：{problem}")
            continue
        add_accel(rows)
        picked, use_phase = pick_rows(rows)
        if use_phase == 0:
            kind = "電圧を決めたまま進んだ行（モード4 No.14・15）"
        else:
            kind = "まっすぐ走った行（制御あり）"
        if suction_v is None:
            suction_text = "吸引 不明（suction= がない）"
        elif suction_v > 0.0:
            suction_text = f"吸引 {suction_v:.1f}V"
        else:
            suction_text = "吸引なし"
        print(f"  {kind} を {len(picked)} 行使う。{suction_text}")
        if len(picked) < MIN_ROWS:
            print(f"  行が {MIN_ROWS} より少ないので、求めない")
            continue
        result = fit(picked, "acc_enc")
        show("エンコーダの加速度で", result)
        if all("acc_y" in r for r in picked):
            show("IMU の加速度で    ", fit(picked, "acc_y"))
        if result is not None and result[4] > 0.9:
            print("    ※ 分けにくさが 0.9 より大きい：FF_SPEED と FF_ACCEL の答えは、あまり信じられない")
        if result is not None and suction_v is not None:
            if suction_v > 0.0:
                suction_friction.append(result[2])
            else:
                no_suction_friction.append(result[2])

    print()
    if no_suction_friction:
        mean = sum(no_suction_friction) / len(no_suction_friction)
        print(f"吸引なしの摩擦の平均 {mean:.3f} V → FF_FRICTION_V の候補（今は {gains['FF_FRICTION_V']}）")
    if suction_friction and gains["FF_FRICTION_V"] is not None:
        mean = sum(suction_friction) / len(suction_friction)
        print(f"吸引ありの摩擦の平均 {mean:.3f} V → FF_SUCTION_FRICTION_V の候補は {mean - gains['FF_FRICTION_V']:.3f} V"
              f"（吸引ありの摩擦 − FF_FRICTION_V。今は {gains['FF_SUCTION_FRICTION_V']}）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
