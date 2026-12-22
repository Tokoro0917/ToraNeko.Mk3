#!/usr/bin/env python3
"""
turn_fit.py
ターンの滑りの式の係数を、モード3 の走行ログと、定規で測った止まった位置のずれから求め、
組 1 の 7 つのターンの「実機で足す前距離・後距離」（計算の値 *_CALC_PRE_MM・*_CALC_POST_MM に足す分）を計算する。
2026-12-20 から、走る値は config/turn_tuning.h に、足したあとの値で書く（計算の値 ＋ 出た足す分 を書く）。
（2026-12-08。akiaki96 さんの Qiita の記事「スラロームの調整」のやり方に、ToraNeko の空回りの式を足したもの。MODES.md のモード3）

■ 使い方
  1. モード3 の No.1・2（決めた速さ）、No.10〜12（遅い速さ）を走らせる。置き方は、スタート区画に北向き、お尻を後ろの壁に付ける
  2. 止まったら、タイヤの軸のまん中が、止まれば合っている区画のまん中から、東西・南北に何 mm ずれたかを定規で測る
       大回り 90°（No.1・10・11） ：(-2, 2) の区画のまん中
       大回り 180°（No.2・12）    ：(-1, 0) の区画のまん中
  3. ビューアの「メモ」に `x=-3 y=5` の形で書いてから、モード7 No.1 でログを出して logs/ に保存する
     （x は東が +、y は北が +。単位 mm。上の例は「西に 3mm、北に 5mm ずれて止まった」）
  4. ターミナルで、保存した走行ログ（*_log.txt）をまとめて渡す
       python tools/turn_fit.py logs/20261208-210000_log.txt logs/20261208-210100_log.txt ...

■ 滑りの式（曲がっているあいだだけ効く。まっすぐのときは何もしない）
  (1) 滑る角度 β [rad]：機体の向き（ジャイロ）と、本当に進む向きのずれ（記事の式）
        β = 曲がり具合 ×（c + d ×（速さ / 1000）^2）     曲がり具合 = 角速度 / 速さ [rad/mm]
      c [mm]：速さによらない分。d [mm]：1000mm/s のときに足される分（遠心力に比例する分）
      + なら外側へ、- なら内側へずれる
  (2) 空回り s [%]：床の上で本当に進む距離が、エンコーダの距離より短くなる割合（ToraNeko の test_turn --slip の式）
        床の上の距離 = エンコーダの距離 ×（1 - s / 100 × 横向きの加速度 / 1000）   横向きの加速度 = 速さ × 角速度 [mm/s^2]
      2026-11-04 に合わせた値（前距離・後距離とも + を足していた）は、s = 1.04 でよく説明できた
  位置は、走行ログのエンコーダの距離（x の列）とジャイロの角度（angle の列）を 1 行ずつ足していって求める。
  設計の値ではなく、本当に回った角度で計算するので、角度の追従の小さなずれが滑りに混ざらない（記事と同じ）。
  速さの違う走行（たとえば 800mm/s と 300mm/s）が入っていないと、c と d を分けられない（そのときは d を 0 にする）。

■ 前距離・後距離に足す分の求め方
  ターンを、決めた速さで「前距離 → スラローム → 後距離」と計算で走らせ、滑りなしで止まる位置と、
  滑りの式で止まる位置の差を求める。前距離・後距離の直進では滑らない（曲がっていない）ので、
  足す分を Δ前・Δ後 とすると、止まる位置は「Δ前 × 始めの向き ＋ Δ後 × 終わりの向き」だけ動く。
  この 2 元の連立方程式を解いて、差が 0 になる Δ前・Δ後 を出す。
  大回り 180° は、始めと終わりの向きが平行なので前後しか直せない（Δ前 だけ出す）。左右の幅のずれは表示だけする。
"""

import math
import re
import sys
from pathlib import Path

# ---- 置き方と、止まれば合っている位置（sys/turn_test.c の先頭のコメント。単位 mm、(0, 0) の区画のまん中を原点。東が x の +、北が y の +）
START_X_MM = 0.0
START_Y_MM = -10.0           # タイヤの軸は区画のまん中より 10mm 後ろ（config/run_params.h の START_OFFSET_MM）
CELL_MM = 90.0
END_BIG90 = (-2 * CELL_MM, 2 * CELL_MM)    # (-2, 2) のまん中
END_BIG180 = (-1 * CELL_MM, 0.0)           # (-1, 0) のまん中

# 大回り 90°（No.1・10・11）で走る距離は約 336mm（12-08 のログ）。V90°（No.7）は約 238mm で、同じく 90° 曲がって止まるので、
# 距離でも見分ける（前距離・後距離に足す分を ±20mm 変えても、大回り 90° はこれより長い）
BIG90_MIN_DISTANCE_MM = 290.0

MIN_SPEED_FOR_SLIP_MM_S = 50.0   # これより遅いときは、この速さとして β を計算する（止まる直前に 0 で割らないため）

TURN_PARAMS_PATH = Path(__file__).resolve().parent.parent / "TORANEKO.Mk3" / "App" / "config" / "turn_params.h"
TURN_TUNING_PATH = Path(__file__).resolve().parent.parent / "TORANEKO.Mk3" / "App" / "config" / "turn_tuning.h"

# 組 1 の 7 つのターン（名前、曲がる角度 [deg]）
TURNS = [
    ("BIG90", 90.0),
    ("BIG180", 180.0),
    ("IN45", 45.0),
    ("IN135", 135.0),
    ("OUT45", 45.0),
    ("OUT135", 135.0),
    ("V90", 90.0),
]
TURN_NAMES_JA = {
    "BIG90": "大回り 90°",
    "BIG180": "大回り 180°",
    "IN45": "斜め入り 45°",
    "IN135": "斜め入り 135°",
    "OUT45": "斜め出 45°",
    "OUT135": "斜め出 135°",
    "V90": "V90°",
}

# 滑りの式の係数の名前と、説明
COEFF_TEXT = {
    "c": "c（滑る角度。速さによらない分）[mm]",
    "d": "d（滑る角度。1000mm/s で足される分）[mm]",
    "s": "s（空回り。横向き 1000mm/s^2 あたり）[%]",
}


# ======================================================================
# 走行ログを読む
# ======================================================================

NEEDED_COLUMNS = ("t", "x", "v", "w", "angle")  # 走行ログから使う列


def read_log(path):
    """走行ログのファイルを読み、メモと、1 行ずつの値（t, x, v, w, angle）のリストと、使えないわけを返す。
    使えないわけは、使えるときは空の文字列。
    列の数が見出しと合わない行（送っている途中で切れた行など）は飛ばし、その数を返す（2026-12-15。
    前は、そういう行があると止まったり、ずれた列の値を黙って使ったりしていた）"""
    memo = ""
    rows = []
    columns = None
    skipped = 0
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.startswith("# memo:"):
            memo = line[len("# memo:"):].strip()
            continue
        if line.startswith("#"):
            continue
        if line.startswith("t,"):
            if columns is not None:
                # 見出しが 2 回目：走行ログが 2 つ以上入っていると、2 つの走りの行がつながってしまう
                return memo, [], 0, "走行ログが 2 つ以上入っている（1 つずつのファイルにする）"
            columns = line.split(",")
            for name in NEEDED_COLUMNS:
                if name not in columns:
                    return memo, [], 0, f"見出しに {name} の列がない（走行ログではないか、形が違う）"
            continue
        if columns is None or line.strip() == "":
            continue
        values = line.split(",")
        if len(values) != len(columns):
            skipped = skipped + 1
            continue
        row = {}
        for name in NEEDED_COLUMNS:
            row[name] = float(values[columns.index(name)])
        rows.append(row)
    if columns is None:
        return memo, [], 0, "見出しの行（t,x,v,…）がない"
    return memo, rows, skipped, ""


def read_measured_offset(memo):
    """メモの `x=-3 y=5` から、止まった位置のずれ [mm] を読む。なければ None"""
    # 日本語入力で打ちやすい「−」「－」も、マイナスとして読む（2026-12-14 のレビューで足した）
    memo = memo.replace("−", "-").replace("－", "-")
    # 「max=」「dx=」などの中の x= は読まない（前が英字でない x= だけ）
    match_x = re.search(r"(?<![A-Za-z])x\s*=\s*([+-]?\d+(?:\.\d+)?)", memo)
    match_y = re.search(r"(?<![A-Za-z])y\s*=\s*([+-]?\d+(?:\.\d+)?)", memo)
    if match_x is None or match_y is None:
        return None
    return float(match_x.group(1)), float(match_y.group(1))


def turn_speed_mm_s(rows):
    """ターンのあいだ（角速度が大きいところ）の速さの平均 [mm/s]"""
    speeds = []
    for row in rows:
        if abs(row["w"]) > 100.0:
            speeds.append(row["v"])
    if len(speeds) == 0:
        return 0.0
    return sum(speeds) / len(speeds)


# ======================================================================
# 滑りの式で、1 歩ぶん進める
# ======================================================================

def slip_angle_rad(omega_rad_s, speed_mm_s, coeffs):
    """滑る角度 β [rad] = 曲がり具合 ×（c + d ×（速さ / 1000）^2）"""
    if speed_mm_s < MIN_SPEED_FOR_SLIP_MM_S:
        speed_mm_s = MIN_SPEED_FOR_SLIP_MM_S
    curvature_per_mm = omega_rad_s / speed_mm_s
    speed_m_s = speed_mm_s / 1000.0
    return curvature_per_mm * (coeffs["c"] + coeffs["d"] * speed_m_s * speed_m_s)


def floor_ratio(omega_rad_s, speed_mm_s, coeffs):
    """床の上で本当に進む距離 ÷ エンコーダの距離 = 1 - s / 100 × 横向きの加速度 / 1000"""
    lateral_accel_mm_s2 = abs(speed_mm_s * omega_rad_s)
    return 1.0 - coeffs["s"] / 100.0 * lateral_accel_mm_s2 / 1000.0


def step(pos_x, pos_y, heading_deg, step_mm, omega_deg_s, speed_mm_s, coeffs):
    """向き heading_deg（北が 0°、左回りが +）の機体が、エンコーダで step_mm 進んだあとの位置 (x, y) を返す"""
    omega_rad_s = math.radians(omega_deg_s)
    beta = slip_angle_rad(omega_rad_s, speed_mm_s, coeffs)
    floor_mm = step_mm * floor_ratio(omega_rad_s, speed_mm_s, coeffs)
    move_rad = math.radians(heading_deg) - beta
    # 北を 0°、左回りを + としているので、東へは -sin、北へは cos
    new_x = pos_x - math.sin(move_rad) * floor_mm
    new_y = pos_y + math.cos(move_rad) * floor_mm
    return new_x, new_y


def stop_position_from_log(rows, coeffs):
    """走行ログの距離と角度を 1 行ずつ足して、止まった位置 (x, y) [mm] を返す"""
    pos_x = START_X_MM
    pos_y = START_Y_MM
    for i in range(1, len(rows)):
        step_mm = rows[i]["x"] - rows[i - 1]["x"]
        heading_deg = (rows[i]["angle"] + rows[i - 1]["angle"]) / 2.0  # この 1 行のあいだの向きは、前後の行のまん中
        pos_x, pos_y = step(pos_x, pos_y, heading_deg, step_mm, rows[i]["w"], abs(rows[i]["v"]), coeffs)
    return pos_x, pos_y


# ======================================================================
# 係数を求める（最小二乗。ガウス・ニュートン法を数回）
# ======================================================================

def solve_linear(matrix, vector):
    """連立方程式 matrix × 答え = vector を、掃き出し法で解いて答えのリストを返す。解けなければ None"""
    size = len(vector)
    # 書きかえるので写しを作る
    a = []
    for i in range(size):
        a.append(list(matrix[i]) + [vector[i]])
    for col in range(size):
        # この列でいちばん大きい行を上に持ってくる（割る数が小さすぎないように）
        best = col
        for row in range(col + 1, size):
            if abs(a[row][col]) > abs(a[best][col]):
                best = row
        if abs(a[best][col]) < 1e-12:
            return None
        a[col], a[best] = a[best], a[col]
        # ほかの行から、この列を消す
        for row in range(size):
            if row == col:
                continue
            factor = a[row][col] / a[col][col]
            for k in range(col, size + 1):
                a[row][k] = a[row][k] - factor * a[col][k]
    answer = []
    for i in range(size):
        answer.append(a[i][size] / a[i][i])
    return answer


def residuals(runs, coeffs):
    """走行ごとの (計算の位置 - 測った位置) の x・y を、1 つのリストに並べて返す"""
    result = []
    for run in runs:
        calc_x, calc_y = stop_position_from_log(run["rows"], coeffs)
        result.append(calc_x - run["measured"][0])
        result.append(calc_y - run["measured"][1])
    return result


def rms(values):
    """二乗平均の平方根（ずれの大きさの目安）"""
    if len(values) == 0:
        return 0.0
    total = 0.0
    for value in values:
        total = total + value * value
    return math.sqrt(total / len(values))


def fit(runs, names):
    """係数 names（"c"・"d"・"s" のどれか）を、ずれの二乗の合計がいちばん小さくなるように求める。
    止まる位置は係数にほぼ比例して動くので、係数を少しずつ動かして傾きを求め、直線とみなして解く。これを 5 回くり返す"""
    coeffs = {"c": 0.0, "d": 0.0, "s": 0.0}
    nudge = 0.1  # 傾きを求めるときに、係数を動かす量
    for _ in range(5):
        base = residuals(runs, coeffs)
        # 係数ごとの傾き（係数を nudge 動かしたときの、ずれの変わり方）
        slopes = []
        for name in names:
            moved = dict(coeffs)
            moved[name] = moved[name] + nudge
            moved_res = residuals(runs, moved)
            slope = []
            for i in range(len(base)):
                slope.append((moved_res[i] - base[i]) / nudge)
            slopes.append(slope)
        # 正規方程式（傾きの表 A について AᵀA Δ = -Aᵀ base）を作って解く
        matrix = []
        vector = []
        for j in range(len(names)):
            line = []
            for k in range(len(names)):
                total = 0.0
                for i in range(len(base)):
                    total = total + slopes[j][i] * slopes[k][i]
                line.append(total)
            matrix.append(line)
            total = 0.0
            for i in range(len(base)):
                total = total - slopes[j][i] * base[i]
            vector.append(total)
        answer = solve_linear(matrix, vector)
        if answer is None:
            return None
        for j in range(len(names)):
            coeffs[names[j]] = coeffs[names[j]] + answer[j]
    return coeffs


# ======================================================================
# ターンを計算で走らせる（前距離 → スラローム → 後距離）
# ======================================================================

def read_turn_params():
    """config/turn_params.h と config/turn_tuning.h の #define NAME 値 を読んで、名前 → 数の表を返す"""
    params = {}
    text = TURN_PARAMS_PATH.read_text(encoding="utf-8") + "\n" + TURN_TUNING_PATH.read_text(encoding="utf-8")
    # 数のあとは、f か、空白・コメント・行の終わりだけ（1.0e4f や (1.8f + 0.5f) のような書き方を、まちがって読まないように）
    for match in re.finditer(r"^#define\s+(\w+)\s+([+-]?\d+(?:\.\d+)?)f?[ \t]*(?:/\*.*)?$", text, re.MULTILINE):
        params[match.group(1)] = float(match.group(2))
    return params


def slalom_omega_list(angle_deg, omega_max_deg_s, alpha_deg_s2, dt_s):
    """スラロームの角速度 [deg/s] を、dt_s ごとに並べて返す（台形。最高角速度まで上がらなければ三角形）。
    ctrl/trajectory.c の trajectory_start_slalom() と同じ形"""
    ramp_angle_deg = omega_max_deg_s * omega_max_deg_s / alpha_deg_s2  # 上げると下げるで使う角度の合計
    if ramp_angle_deg > angle_deg:
        omega_max_deg_s = math.sqrt(angle_deg * alpha_deg_s2)
        ramp_angle_deg = angle_deg
    ramp_time_s = omega_max_deg_s / alpha_deg_s2
    hold_time_s = (angle_deg - ramp_angle_deg) / omega_max_deg_s
    total_time_s = 2.0 * ramp_time_s + hold_time_s
    result = []
    t = dt_s / 2.0
    while t < total_time_s:
        if t < ramp_time_s:
            omega = alpha_deg_s2 * t
        elif t < ramp_time_s + hold_time_s:
            omega = omega_max_deg_s
        else:
            omega = alpha_deg_s2 * (total_time_s - t)
        result.append(omega)
        t = t + dt_s
    return result


def simulate_turn(angle_deg, speed_mm_s, omega_max_deg_s, alpha_deg_s2, pre_mm, post_mm, coeffs):
    """北向き・(0, 0) から、左に曲がるターンを計算で走らせて、止まる位置 (x, y) [mm] を返す"""
    dt_s = 0.0001
    # 前距離（北へまっすぐ）
    pos_x = 0.0
    pos_y = pre_mm
    heading_deg = 0.0
    omegas = slalom_omega_list(angle_deg, omega_max_deg_s, alpha_deg_s2, dt_s)
    # 回った角度が angle_deg にちょうどなるように合わせる（dt で切ったときの小さな誤差を消す）
    total = 0.0
    for omega in omegas:
        total = total + omega * dt_s
    scale = angle_deg / total
    for omega in omegas:
        omega = omega * scale
        mid_heading_deg = heading_deg + omega * dt_s / 2.0
        pos_x, pos_y = step(pos_x, pos_y, mid_heading_deg, speed_mm_s * dt_s, omega, speed_mm_s, coeffs)
        heading_deg = heading_deg + omega * dt_s
    # 後距離（終わりの向きへまっすぐ）
    pos_x = pos_x - math.sin(math.radians(heading_deg)) * post_mm
    pos_y = pos_y + math.cos(math.radians(heading_deg)) * post_mm
    return pos_x, pos_y


def adjust_for_turn(params, name, angle_deg, speed_mm_s, coeffs):
    """ターン name の、前距離・後距離に足す分 (Δ前, Δ後, 左右の幅のずれ) [mm] を返す（先頭のコメントの「求め方」）"""
    omega_max = params[name + "_CALC_OMEGA_DEG_S"]
    alpha = params[name + "_ALPHA_DEG_S2"]
    design_speed = params[name + "_SPEED_MM_S"]
    pre_mm = params[name + "_CALC_PRE_MM"]
    post_mm = params[name + "_CALC_POST_MM"]
    # 決めた速さより遅いときは、最高角速度を k 倍、角加速度を k^2 倍にして同じ形で曲がる（ctrl/run.c の fast_turn()）
    ratio = speed_mm_s / design_speed
    omega_max = omega_max * ratio
    alpha = alpha * ratio * ratio
    no_slip = {"c": 0.0, "d": 0.0, "s": 0.0}
    ideal = simulate_turn(angle_deg, speed_mm_s, omega_max, alpha, pre_mm, post_mm, no_slip)
    slipped = simulate_turn(angle_deg, speed_mm_s, omega_max, alpha, pre_mm, post_mm, coeffs)
    need_x = ideal[0] - slipped[0]
    need_y = ideal[1] - slipped[1]
    if name == "BIG180":
        # 平行なので前後だけ：北への足りない分を前距離に入れる。
        # 東西のずれは幅のずれとして出す（西へ曲がるので、need_x が + なら、滑りで西へ行きすぎた＝幅が広がった）
        return need_y, 0.0, need_x
    # 始めの向き（北）と、終わりの向き
    out_x = -math.sin(math.radians(angle_deg))
    out_y = math.cos(math.radians(angle_deg))
    # Δ前 ×（0, 1）＋ Δ後 ×（out_x, out_y）＝（need_x, need_y）
    answer = solve_linear([[0.0, out_x], [1.0, out_y]], [need_x, need_y])
    return answer[0], answer[1], 0.0


# ======================================================================
# まとめ
# ======================================================================

def load_runs(paths):
    """走行ログを読み、使えるものを返す（使えないものは、わけを表示する）"""
    runs = []
    print("■ 読んだ走行ログ")
    for path in paths:
        memo, rows, skipped, problem = read_log(path)
        if problem != "":
            print(f"  {path}: {problem}ので使わない")
            continue
        if skipped > 0:
            print(f"  {path}: 列の数が見出しと合わない行が {skipped} 行あったので、その行は飛ばした")
        measured_offset = read_measured_offset(memo)
        if measured_offset is None:
            print(f"  {path}: メモに x=… y=… がないので使わない（メモ: {memo!r}）")
            continue
        if len(rows) < 10 or abs(rows[-1]["v"]) > 30.0:
            print(f"  {path}: 止まるまで残っていないので使わない")
            continue
        end_angle = rows[-1]["angle"]
        if abs(end_angle - 90.0) < 20.0 and rows[-1]["x"] < BIG90_MIN_DISTANCE_MM:
            # V90°（モード3 No.7）も 90° 曲がって止まるが、斜めから始まるので走る距離が短い（約 238mm）
            print(f"  {path}: 90° 曲がったが、走った距離が {rows[-1]['x']:.0f}mm で短い（V90° など）ので使わない")
            continue
        if abs(end_angle - 90.0) < 20.0:
            kind = "大回り 90°"
            target = END_BIG90
        elif abs(end_angle - 180.0) < 20.0:
            kind = "大回り 180°"
            target = END_BIG180
        else:
            print(f"  {path}: 終わりの向きが {end_angle:.1f}° で、大回り 90°・180° ではないので使わない")
            continue
        speed = turn_speed_mm_s(rows)
        measured = (target[0] + measured_offset[0], target[1] + measured_offset[1])
        runs.append({"path": path, "rows": rows, "measured": measured, "kind": kind, "speed": speed})
        print(f"  {Path(path).name}: {kind}、ターンの速さ {speed:.0f}mm/s、"
              f"測ったずれ x {measured_offset[0]:+.1f} y {measured_offset[1]:+.1f}mm")
    return runs


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1

    runs = load_runs(sys.argv[1:])
    if len(runs) == 0:
        print("使える走行ログがない")
        return 1

    # 速さが 150mm/s 以上違う走行があれば、c と d を分けて求める。なければ d は 0 のまま
    speeds = []
    for run in runs:
        speeds.append(run["speed"])
    names = ["c", "s"]
    if max(speeds) - min(speeds) >= 150.0:
        names = ["c", "d", "s"]
    else:
        print("  速さの違う走行がないので、d は 0 にする")
    if len(runs) * 2 <= len(names):
        print(f"  走行が少なすぎる（係数 {len(names)} つに、ずれ {len(runs) * 2} つ）。もっと走らせてから使う")
        return 1

    print()
    print("■ 滑りの式の係数")
    coeffs = fit(runs, names)
    if coeffs is None:
        print("  係数を求められなかった（走行の種類が足りない）。大回り 90° と 180° の両方を、速さを変えて走らせる")
        return 1
    for name in names:
        print(f"  {COEFF_TEXT[name]} = {coeffs[name]:+.2f}")
    no_slip = {"c": 0.0, "d": 0.0, "s": 0.0}
    before = residuals(runs, no_slip)
    after = residuals(runs, coeffs)
    print(f"  止まる位置のずれ（計算 - 測った位置）の大きさ：滑りなし {rms(before):.1f}mm → 滑りの式 {rms(after):.1f}mm")
    print("  （滑りの式のほうが、定規で測るばらつき（2〜3mm）くらいまで小さくなっていれば、式が合っている）")
    for i in range(len(runs)):
        run = runs[i]
        print(f"    {Path(run['path']).name}  {run['kind']} {run['speed']:4.0f}mm/s："
              f"滑りなし x {before[2 * i]:+5.1f} y {before[2 * i + 1]:+5.1f}  →  "
              f"滑りの式 x {after[2 * i]:+5.1f} y {after[2 * i + 1]:+5.1f} mm")

    print()
    print("■ 組 1 の前距離・後距離に、計算の値から足す分（config/turn_tuning.h には、計算の値 ＋ この分 を書く）")
    print("  （組 1 の速さと値で計算する。モード3 を TURN_TEST_TURN_SET 2・3 で走らせたログでは、組 2・3 の値にはならない）")
    params = read_turn_params()
    print("  ターン          決めた速さ   前距離に足す分  後距離に足す分   （600mm/s で曲がるとき）   今の値")
    for name, angle_deg in TURNS:
        design_speed = params[name + "_SPEED_MM_S"]
        pre_add, post_add, width_error = adjust_for_turn(params, name, angle_deg, design_speed, coeffs)
        slow_pre, slow_post, _ = adjust_for_turn(params, name, angle_deg, 600.0, coeffs)
        # 今の足す分 ＝ config/turn_tuning.h の値 − 計算の値
        now_pre = params[name + "_PRE_MM"] - params[name + "_CALC_PRE_MM"]
        now_post = params[name + "_POST_MM"] - params[name + "_CALC_POST_MM"]
        print(f"  {TURN_NAMES_JA[name]:<12}  {design_speed:5.0f}mm/s   {pre_add:+6.1f}mm        {post_add:+6.1f}mm"
              f"        （{slow_pre:+5.1f} / {slow_post:+5.1f}）        {now_pre:+.1f} / {now_post:+.1f}")
        if name == "BIG180":
            print("    大回り 180° は、止まる位置には「前距離に足す分 - 後距離に足す分」だけが効く（上の値はその差）。"
                  "両方に同じだけ足すと、止まる位置は変えずに、曲がるところ全体を北へずらせる（11-04 は +20 / +20）")
            print(f"    左右の幅は {width_error:+.1f}mm ずれる"
                  "（+ なら広がる。直すときは BIG180_WIDTH_ADJUST_MM と test_turn --calc で最高角速度を変える）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
