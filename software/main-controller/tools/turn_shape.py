#!/usr/bin/env python3
"""
turn_shape.py
最短走行のターン(大回り・斜め)が、決めた速さで滑らずに曲がれるか、モーターの電圧が足りるかを計算し、
ターンごとに、曲がれるいちばん速い速さを出す(2026-12-14。KOGUMA MK4 の docs/calc/t24_turn_shape.py を、
ToraNeko のハーフの迷路と、ToraNeko で測った値に作り直したもの)。ファームウェアは変えない。

■ 使い方(software/main-controller で)
    python3 tools/turn_shape.py                 今の組 1〜3 を調べ、ターンごとのいちばん速い速さを出す
    python3 tools/turn_shape.py --use 0.6       滑り始めの 6 割まで(滑りを気にしない目安)で調べる
    python3 tools/turn_shape.py --ff-accel 0.000096   FF_ACCEL_V_PER_MM_S2 を測り直した値にして調べる
    python3 tools/turn_shape.py --tread 36       トレッド幅を 36mm にして調べる(配置図のホイールの位置からは約 35.9mm。
                                                  robot_params.h の TREAD_MM のコメント。外側の電圧が約 15% 上がる)
    python3 tools/turn_shape.py --alpha-scale 2  角加速度を今の決まりの 2 倍にした形で調べる(曲がり始めが短くなり、
                                                最高角速度と横の加速度が下がる。そのぶん曲がり始めの電圧が増える)

■ ターンの形(test/test_turn.c --calc、ctrl/trajectory.c のスラロームと同じ)
  前距離(まっすぐ)→ スラローム(前に進む速さは一定、角速度は台形: 角加速度 α で上げ、最高角速度で回り、α で下げる)→ 後距離。
  終わりの位置・向きは迷路の形で決まる(test/test_turn.c の TURNS の表)。最高角速度は、前距離・後距離の短いほうが 3mm に
  なるように決める(大回り 180° は、幅 98mm〈90 + BIG180_WIDTH_ADJUST_MM〉に収まるように。前距離・後距離は 3mm)。
  角加速度は、今の組と同じ決まり(10000 ×(速さ ÷ 500)²)× --alpha-scale(ふだんは 1)にする。同じ形なので、
  前距離・後距離は速さによらない。
  test_turn --calc の値(ファームウェアの 2kHz の動きで計算)と比べると、最高角速度は 0〜3% 大きく出る(横の加速度も
  そのぶん大きく出るので、安全な側)。例: 組 1 の大回り 90° 590.9(--calc 587.2)、V90° 800.1(788.7)deg/s

■ 調べること
  (1) 滑らないか: 横向きの加速度(速さ × 角速度)が、滑り始める加速度 × --use に収まるか。
      滑り始める加速度 = 3600mm/s²(吸引なしで測った値)×(26g + 吸引の力)÷ 26g
      (README.md「機体の速さと電流の見込み」。吸引の力は 2026-11-10 に測った 5V 130g、6V 150g、7V 170g。
       大会〈2026-11-22〉で、きついターンを滑り始めの見込みの 96〜105% で走ったら、大回り 180° で外に約 14mm ふくらんだ)
  (2) 電圧が足りるか: 曲がり始めの終わり(角加速度も角速度もいちばん大きい所)で、外側のモーターにかける電圧
        = タイヤの速さ × FF_SPEED_V_PER_MM_S + タイヤの加速度 × FF_ACCEL_V_PER_MM_S2
          + 摩擦の分(FF_FRICTION_V + FF_SUCTION_FRICTION_V)+ 角速度 × FF_SUCTION_SLALOM_V_PER_DEG_S
      (ctrl/control.c の向きの分のフィードフォワードと同じ式)が、ACCEL_LIMIT_VOLTAGE_V(4.8V。上限 6.0V の 8 割)に収まるか
  電流は、(電圧 − 逆起電力)÷ モーターの抵抗 4.6Ω(README.md の見積もり)で出す。MP6551 の 5A には遠い。
"""
import argparse
import math

D2R = math.pi / 180
SQ2 = math.sqrt(2)

# ---- ハーフの迷路とターンの形(test/test_turn.c、config/turn_params.h) ----
CELL_MM = 90.0
HALF_MM = 45.0
MARGIN_MM = 3.0                 # TURN_MARGIN_MM(斜め出 45° の OUT45_STRAIGHT_MIN_MM も 3.0)
BIG180_WIDTH_MM = 90.0 + 8.0    # 90 + BIG180_WIDTH_ADJUST_MM
BIG180_STRAIGHT_MM = 3.0        # BIG180_PRE_MM・BIG180_POST_MM

# ---- 機体の値(config/robot_params.h、config/ctrl_gains.h、drv/motor.c) ----
TREAD_MM = 25.0                 # 配置図のホイールの位置からは約 35.9mm(robot_params.h のコメント。測ってから直す)
FF_SPEED_V_PER_MM_S = 0.000845
FF_ACCEL_V_PER_MM_S2 = 0.00007            # 見積もりの値(ログからは約 0.000096。README.md「やりたいこと」)
FF_FRICTION_V = 0.15
FF_SUCTION_FRICTION_V = 0.3
FF_SUCTION_SLALOM_V_PER_DEG_S = 0.000175
ACCEL_LIMIT_VOLTAGE_V = 4.8
MOTOR_R_OHM = 4.6                          # README.md「機体の速さと電流の見込み」の見積もり

# ---- 滑り(README.md「機体の速さと電流の見込み」) ----
ROBOT_MASS_G = 26.0
SLIP_NO_SUCTION_MM_S2 = 3600.0
SUCTION_G = {0.0: 0.0, 5.0: 130.0, 6.0: 150.0, 7.0: 170.0}   # 吸引の電圧 [V] → 吸引の力 [g](2026-11-10 に測った)

# 名前、曲がる角度、終わりの位置(左へ、前へ)[mm]
TURNS = [
    ('大回り 90°',    90,  CELL_MM, CELL_MM),
    ('大回り 180°',   180, BIG180_WIDTH_MM, 0.0),
    ('斜め入り 45°',  45,  HALF_MM, CELL_MM),
    ('斜め入り 135°', 135, CELL_MM, HALF_MM),
    ('斜め出 45°',    45,  HALF_MM / SQ2, 3 * HALF_MM / SQ2),
    ('斜め出 135°',   135, 3 * HALF_MM / SQ2, HALF_MM / SQ2),
    ('V90°',          90,  CELL_MM / SQ2, CELL_MM / SQ2),
]

# 今の組(config/turn_params.h の先頭のコメント。2026-12-14 に 3 組に作り直した)。
# 名前、ターンごとの速さ [mm/s](上の TURNS と同じ順: 大回り 90°、大回り 180°、斜め入り 45°、斜め入り 135°、斜め出 45°、
# 斜め出 135°、V90°)、吸引の電圧 [V]
SETS = [
    ('組 1(最短 No.4・5)',  [800, 600, 800, 600, 800, 600, 600], 5.0),
    ('組 2(最短 No.6・7)',  [1150, 900, 1150, 850, 1150, 850, 850], 5.0),
    ('組 3(最短 No.8〜10)', [1275, 1000, 1300, 950, 1300, 950, 950], 7.0),
]


def alpha_same_shape(speed_mm_s):
    """今の組と同じ決まりの角加速度 [deg/s²]: 10000 ×(速さ ÷ 500)²"""
    return 10000.0 * (speed_mm_s / 500.0) ** 2


def slip_accel(suction_v):
    """滑り始める横向きの加速度 [mm/s²]"""
    suction_g = SUCTION_G[suction_v]
    return SLIP_NO_SUCTION_MM_S2 * (ROBOT_MASS_G + suction_g) / ROBOT_MASS_G


def slalom(angle_deg, speed_mm_s, omega_deg_s, alpha_deg_s2, dt=5e-5):
    """スラロームで進む位置(前へ、左へ)[mm]。角速度は台形(角加速度で最高角速度まで上げ、回り、同じ角加速度で下げる)"""
    angle_end = angle_deg * D2R
    omega_max = omega_deg_s * D2R
    alpha = alpha_deg_s2 * D2R
    t_ramp = omega_max / alpha
    angle_ramp = omega_max * t_ramp / 2
    t_hold = (angle_end - 2 * angle_ramp) / omega_max
    t_all = 2 * t_ramp + t_hold
    fwd = 0.0
    left = 0.0
    angle = 0.0
    t = 0.0
    while t < t_all:
        if t < t_ramp:
            omega = alpha * t
        elif t < t_ramp + t_hold:
            omega = omega_max
        else:
            omega = omega_max - alpha * (t - t_ramp - t_hold)
        angle = angle + omega * dt
        fwd = fwd + speed_mm_s * math.cos(angle) * dt
        left = left + speed_mm_s * math.sin(angle) * dt
        t = t + dt
    return fwd, left


def straights(angle_deg, left_mm, fwd_mm, slalom_fwd, slalom_left):
    """終わりの位置に合う前距離・後距離 [mm](前距離は始めの向き、後距離は曲がったあとの向き)"""
    angle = angle_deg * D2R
    # 前距離 × (1, 0) + 後距離 × (cos, sin) = (前へ − スラロームの前へ, 左へ − スラロームの左へ)
    post = (left_mm - slalom_left) / math.sin(angle)
    pre = fwd_mm - slalom_fwd - post * math.cos(angle)
    return pre, post


def solve_shape(angle_deg, left_mm, fwd_mm, speed_mm_s, alpha_deg_s2):
    """終わりの位置に収まる最高角速度 [deg/s]・前距離・後距離 [mm]。収まらなければ None"""
    omega_top = math.sqrt(alpha_deg_s2 * angle_deg)   # これより上げると台形にならない(三角形)
    if angle_deg == 180:
        # 幅がちょうど left_mm になる最高角速度を探す(角速度が大きいほど幅は狭い)
        low = 1.0
        high = omega_top
        for _ in range(30):
            mid = (low + high) / 2
            slalom_fwd, slalom_left = slalom(angle_deg, speed_mm_s, mid, alpha_deg_s2)
            if slalom_left > left_mm:
                low = mid
            else:
                high = mid
        slalom_fwd, slalom_left = slalom(angle_deg, speed_mm_s, high, alpha_deg_s2)
        if abs(slalom_left - left_mm) > 0.5:
            return None
        return high, BIG180_STRAIGHT_MM, BIG180_STRAIGHT_MM
    # 前距離・後距離の短いほうが MARGIN_MM になる最高角速度を探す(角速度が大きいほど小さく回り、まっすぐが長い)
    low = 1.0
    high = omega_top
    slalom_fwd, slalom_left = slalom(angle_deg, speed_mm_s, high, alpha_deg_s2)
    pre, post = straights(angle_deg, left_mm, fwd_mm, slalom_fwd, slalom_left)
    if min(pre, post) < MARGIN_MM:
        return None      # いちばん小さく回っても収まらない
    for _ in range(30):
        mid = (low + high) / 2
        slalom_fwd, slalom_left = slalom(angle_deg, speed_mm_s, mid, alpha_deg_s2)
        pre, post = straights(angle_deg, left_mm, fwd_mm, slalom_fwd, slalom_left)
        if min(pre, post) < MARGIN_MM:
            low = mid
        else:
            high = mid
    slalom_fwd, slalom_left = slalom(angle_deg, speed_mm_s, high, alpha_deg_s2)
    pre, post = straights(angle_deg, left_mm, fwd_mm, slalom_fwd, slalom_left)
    return high, pre, post


def outer_motor(speed_mm_s, omega_deg_s, alpha_deg_s2, suction_v, ff_accel):
    """曲がり始めの終わりで、外側のモーターにかける電圧 [V] と、流れる電流 [A]"""
    wheel_speed_mm_s = speed_mm_s + omega_deg_s * D2R * TREAD_MM / 2
    wheel_accel_mm_s2 = alpha_deg_s2 * D2R * TREAD_MM / 2
    friction_v = FF_FRICTION_V
    slalom_v = 0.0
    if suction_v > 0:
        friction_v = friction_v + FF_SUCTION_FRICTION_V
        slalom_v = omega_deg_s * FF_SUCTION_SLALOM_V_PER_DEG_S
    back_emf_v = wheel_speed_mm_s * FF_SPEED_V_PER_MM_S
    voltage_v = back_emf_v + wheel_accel_mm_s2 * ff_accel + friction_v + slalom_v
    current_a = (voltage_v - back_emf_v) / MOTOR_R_OHM
    return voltage_v, current_a


def check(turn, speed_mm_s, suction_v, use, ff_accel, alpha_scale):
    """速さ speed_mm_s で曲がるときの形と、決まりに収まるか。形が作れなければ None"""
    name, angle_deg, left_mm, fwd_mm = turn
    alpha = alpha_same_shape(speed_mm_s) * alpha_scale
    shape = solve_shape(angle_deg, left_mm, fwd_mm, speed_mm_s, alpha)
    if shape is None:
        return None
    omega, pre, post = shape
    lateral = speed_mm_s * omega * D2R
    slip = slip_accel(suction_v)
    voltage, current = outer_motor(speed_mm_s, omega, alpha, suction_v, ff_accel)
    result = 'OK'
    if lateral > slip * use:
        result = '× 滑る'
    if voltage > ACCEL_LIMIT_VOLTAGE_V:
        if result == 'OK':
            result = '× 電圧'
        else:
            result = '× 滑る・電圧'
    return dict(alpha=alpha, omega=omega, pre=pre, post=post, lateral=lateral,
                slip_percent=lateral / slip * 100, voltage=voltage, current=current, result=result)


def max_speed(turn, suction_v, use, ff_accel, alpha_scale):
    """決まりに収まって曲がれるいちばん速い速さ [mm/s](25mm/s 刻み)と、そのときの形"""
    speed = 300.0
    last = None
    while speed < 4000.0:
        row = check(turn, speed, suction_v, use, ff_accel, alpha_scale)
        if row is None or row['result'] != 'OK':
            break
        last = (speed, row)
        speed = speed + 25.0
    return last


def print_row(name, speed, row):
    """表の 1 行を出す"""
    if row is None:
        print(f'{name} | {speed:.0f} | 形が作れない')
        return
    print(f'{name} | {speed:.0f} | {row["alpha"]:.0f} | {row["omega"]:.1f} | {row["pre"]:.1f} / {row["post"]:.1f} | '
          f'{row["lateral"]:.0f}({row["slip_percent"]:.0f}%) | {row["voltage"]:.2f}V | {row["current"]:.2f}A | {row["result"]}')


HEAD = ('ターン | 速さ mm/s | 角加速度 deg/s² | 最高角速度 deg/s | 前距離 / 後距離 mm | '
        '横の加速度 mm/s²(滑り始めの何 %) | 外側の電圧 | 外側の電流 | 判定')

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--use', type=float, default=0.8, help='滑り始める加速度のうち、使ってよい割合(0.8 = 上限の目安、0.6 = 気にしない目安)')
    parser.add_argument('--alpha-scale', type=float, default=1.0, help='角加速度を、今の決まりの何倍にするか')
    parser.add_argument('--ff-accel', type=float, default=FF_ACCEL_V_PER_MM_S2, help='FF_ACCEL_V_PER_MM_S2 [V/(mm/s²)]')
    parser.add_argument('--tread', type=float, default=TREAD_MM, help='トレッド幅 [mm](外側のタイヤの速さ・加速度に使う)')
    args = parser.parse_args()
    TREAD_MM = args.tread  # outer_motor() が使う値を、--tread で置きかえる(ここはファイルの一番外なので、そのまま置きかわる)

    print(f'使ってよい横の加速度: 滑り始めの {args.use * 100:.0f}%(吸引 5V で {slip_accel(5.0) * args.use:.0f}、'
          f'7V で {slip_accel(7.0) * args.use:.0f} mm/s²)。外側の電圧は {ACCEL_LIMIT_VOLTAGE_V}V まで。'
          f'FF_ACCEL_V_PER_MM_S2 = {args.ff_accel}、角加速度は今の決まりの {args.alpha_scale} 倍、トレッド幅 {TREAD_MM}mm')

    for set_name, speeds, suction_v in SETS:
        print()
        print(f'■ {set_name}: 吸引 {suction_v:.0f}V')
        print(HEAD)
        for i in range(len(TURNS)):
            turn = TURNS[i]
            speed = speeds[i]
            print_row(turn[0], speed, check(turn, speed, suction_v, args.use, args.ff_accel, args.alpha_scale))

    for suction_v in (5.0, 7.0):
        print()
        print(f'■ ターンごとの、曲がれるいちばん速い速さ(吸引 {suction_v:.0f}V、滑り始めの {args.use * 100:.0f}% まで)')
        print(HEAD)
        for turn in TURNS:
            found = max_speed(turn, suction_v, args.use, args.ff_accel, args.alpha_scale)
            if found is None:
                print(f'{turn[0]} | 300mm/s でも収まらない')
                continue
            speed, row = found
            print_row(turn[0], speed, row)
