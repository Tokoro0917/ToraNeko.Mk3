"""Mk4 の走るモーターの減速比を決めるための計算。

使い方:  python3 gear_ratio.py   （matplotlib が必要）
出力:    ターミナルに、歯車の組み合わせごとの「入るか」（タイヤ・ピニオンの軸・エンコーダ・DMM の高精細アクリルで歯が作れるか）と
         「最高速・出せる加速度・電流」の表
         gear_ratio.png … 速さと、モーターで出せる加速度のグラフ（減速比ごと）

【もとにした値】Mk3 の実機で測った値（docs/next-machine.md の「参考：Mk3 の足回りで出せる上限」）
  - 1V でタイヤが 26.9 回転/秒（減速比 41/11、タイヤを浮かせて回して測った）
    → モーターは 1V で 26.9 × 41/11 ＝ 約 100 回転/秒。モーターそのものの値なので、減速比が変わっても同じ
  - 加速に要る電圧 0.000096V/(mm/s²)（2026-11-03 の加速度テストのログ。26g、減速比 41/11、タイヤ φ14.3）
  - 摩擦の分 0.45V（吸引しているとき）
  NFP-D0812 のデータシートの値（中の抵抗・ローターの慣性）は手に入っていないので、
  加速に要る電圧のうち「ローターを回す分」がどれだけかはわからない。そこで、ローターの慣性を 0 と仮定した場合と、
  大きめに仮定した場合の 2 通りで計算して、答えがどれだけ変わるかを見る。

【考え方】モーターにかける電圧 ＝ 摩擦の分 ＋ 速さの分 ＋ 加速の分
  速さの分 ＝ 速さ ÷（1V あたりの速さ）。1V あたりの速さは、減速比に反比例し、タイヤの直径に比例する
  加速の分 ＝ 中の抵抗 × 電流。電流は「機体を押す力 × タイヤの半径 ÷ 減速比 ÷ トルク定数」
            減速比を上げると、同じ加速に要る電流は減る。ただし、ローターを速く回す分（減速比の 2 乗で増える）が増える
"""
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent

# ---- Mk3 で測った値 ----------------------------------------------------------
MK3_RATIO = 41 / 11              # Mk3 の減速比
MK3_TIRE_D_MM = 14.3             # Mk3 のタイヤの直径（走らせて合わせた値。吸引でつぶれた分を含む）
MK3_TIRE_RPS_PER_V = 26.9        # 1V でタイヤが何回転/秒
MK3_MASS_G = 26.0                # Mk3 の重さ
MK3_ACCEL_V_PER_MM_S2 = 0.000096 # 加速に要る電圧 [V/(mm/s²)]
FRICTION_V = 0.45                # 摩擦の分（吸引しているとき）[V]

# ---- Mk4 の値 ----------------------------------------------------------------
MK4_MASS_G = 25.0                # 目標の重さ（6 つ目）
MK4_TIRE_NOMINAL_D_MM = 15.5     # タイヤの直径（2026-12-11 に作者が決めた）
# Mk3 のタイヤ（RT の 30 度を φ11.5 にはめたもの）は、はめたままの外径が 約 14.7（drive.py の stretched_tire() で計算。
# Mk3 の STEP の形 φ15.15 は実物とちがっていた。2026-12-11 に直した）。走らせて合わせた直径は 14.3（吸引でつぶれる）。
# Mk4 も同じ割合でつぶれるとする
MK3_TIRE_FREE_D_MM = 14.7
MK4_TIRE_D_MM = MK4_TIRE_NOMINAL_D_MM * MK3_TIRE_D_MM / MK3_TIRE_FREE_D_MM
VOLTAGES = [4.8, 6.0]            # 加速に使ってよい電圧（今のコード）と、モーターの電圧の上限 [V]
# グリップの上限（滑り始めの 8 割。25g のとき）。吸引 170g（今の 7V）と 250g（目標くらい）
GRIP_LIMITS = [(170, 0.8 * 3600 * (25 + 170) / 25), (250, 0.8 * 3600 * (25 + 250) / 25)]

# ローターの慣性の仮定 [g·cm²]。0 と、φ8 のコアレスモーターとしては大きめの値
ROTOR_INERTIAS_G_CM2 = [0.0, 0.05]

# ---- 歯車の組み合わせの候補 ----------------------------------------------------
# (モジュール, ピニオンの歯数, 大きい歯車の歯数, 説明)
CANDIDATES = [
    (0.3, 11, 41, "Mk3 と同じ"),
    (0.3, 11, 42, ""),
    (0.3, 11, 43, "Mk4 に決めた（41T の穴 φ10.4 だと歯の根元までが 0.57mm と薄いので、歯数を増やした）"),
    (0.3, 9, 41, "RT のピニオン 9T ＋ Mk3 の 41T"),
    (0.3, 9, 36, "RT のピニオン 9T"),
    (0.3, 9, 34, "RT のピニオン 9T"),
    (0.35, 10, 36, ""),
    (0.4, 9, 31, ""),
    (0.4, 10, 31, ""),
    (0.25, 11, 49, ""),
    (0.25, 10, 50, ""),
    (0.2, 13, 51, "m0.2 で Mk3 に近い減速比（これより小さいとモーターがエンコーダに当たる）"),
    (0.2, 13, 62, "玄3 のピニオン"),
    (0.2, 11, 62, ""),
    (0.2, 10, 62, ""),
    (0.2, 13, 79, "玄3 と同じ（φ17 のタイヤ）"),
]
MOTOR_SHAFT_D = 1.0              # ピニオンの穴の直径（Mk3 の STEP。ピニオンは Mk3 と同じものを使う）
                                 # （RT の「精密切削ピニオンギヤ(m0.3 T9 2mm)」は φ0.8。使うなら 0.8 にする）
PINION_MIN_WALL = 0.3            # ピニオンの歯の根元から軸の穴までに残したい厚さ [mm]
TIRE_TO_GEAR_TIP = 0.9           # タイヤの外の半径と、大きい歯車の歯先の半径の差（Mk3 の実物：7.35 − 6.45 ＝ 0.9）
MOTOR_R = 4.05                   # 走るモーターの半径（Mk3 の STEP）
ENCODER_IC_HALF = 2.0            # 車軸のまわりの、エンコーダの IC の大きさの半分（Mk3 と同じ置き方）
MIN_GAP = 0.3                    # 部品どうしに残したいすき間 [mm]
# 大きい歯車を、ホイールと一体にして DMM.make「高精細アクリル｜MJT｜3500HDMax」で印刷するか。
# 2026-12-11 に作者が「一体型はやめる。歯車は m0.2、むりなら m0.3」と決めたので False（歯車は買う）。
# True にすると、デザインガイドライン（REV010）の「浮き彫りのディティールの最小値 0.5mm（幅と高さの両方共）」と歯を比べる
PRINTED_GEAR = False
PRINT_DETAIL_MIN = 0.5


def motor_rad_s_per_v():
    """モーターの、1V あたりの回転の速さ [rad/s]（Mk3 で測った値から。減速比が変わっても同じ）。"""
    motor_rps = MK3_TIRE_RPS_PER_V * MK3_RATIO
    return motor_rps * 2 * math.pi


def torque_constant():
    """トルク定数 [Nm/A]。回っている分の電圧の係数 [V/(rad/s)] と同じ値になる。"""
    return 1.0 / motor_rad_s_per_v()


def rotor_mass_g(rotor_inertia_g_cm2, ratio, tire_d_mm):
    """ローターを回す分を、機体の重さに直した値 [g]（モーター 2 つぶん）。
    ローターの慣性 × 減速比² ÷ タイヤの半径²。減速比の 2 乗で増える"""
    inertia_kg_m2 = rotor_inertia_g_cm2 * 1e-7          # 1 g·cm² ＝ 1e-7 kg·m²
    radius_m = tire_d_mm / 2 / 1000
    one_motor_kg = inertia_kg_m2 * ratio * ratio / (radius_m * radius_m)
    return 2 * one_motor_kg * 1000


def resistance_ohm(rotor_inertia_g_cm2):
    """中の抵抗 [Ω] を、Mk3 の「加速に要る電圧」から逆に求める。
    加速に要る電圧 ＝ 抵抗 × タイヤの半径 ×（重さ ＋ ローターの分）÷（2 × トルク定数 × 減速比）"""
    radius_m = MK3_TIRE_D_MM / 2 / 1000
    mass_kg = (MK3_MASS_G + rotor_mass_g(rotor_inertia_g_cm2, MK3_RATIO, MK3_TIRE_D_MM)) / 1000
    volt_per_m_s2 = MK3_ACCEL_V_PER_MM_S2 * 1000
    return volt_per_m_s2 * 2 * torque_constant() * MK3_RATIO / (radius_m * mass_kg)


def speed_mm_s_per_v(ratio):
    """1V あたりの、機体の速さ [mm/s]。"""
    tire_rps = motor_rad_s_per_v() / (2 * math.pi) / ratio
    return tire_rps * math.pi * MK4_TIRE_D_MM


def accel_v_per_mm_s2(ratio, rotor_inertia_g_cm2):
    """Mk4 で、1mm/s² 加速するのに要る電圧 [V/(mm/s²)]。"""
    radius_m = MK4_TIRE_D_MM / 2 / 1000
    mass_kg = (MK4_MASS_G + rotor_mass_g(rotor_inertia_g_cm2, ratio, MK4_TIRE_D_MM)) / 1000
    volt_per_m_s2 = resistance_ohm(rotor_inertia_g_cm2) * radius_m * mass_kg / (2 * torque_constant() * ratio)
    return volt_per_m_s2 / 1000


def max_accel_mm_s2(ratio, voltage_v, speed_mm_s, rotor_inertia_g_cm2):
    """その速さで、モーターで出せる加速度 [mm/s²]。マイナスなら、その速さは出せない。"""
    left_v = voltage_v - FRICTION_V - speed_mm_s / speed_mm_s_per_v(ratio)
    return left_v / accel_v_per_mm_s2(ratio, rotor_inertia_g_cm2)


def top_speed_mm_s(ratio, voltage_v):
    """加速度が 0 になる速さ（最高速）[mm/s]。"""
    return (voltage_v - FRICTION_V) * speed_mm_s_per_v(ratio)


def speed_where_motor_limits(ratio, voltage_v, grip_mm_s2, rotor_inertia_g_cm2):
    """モーターで出せる加速度が、グリップの上限より小さくなる速さ [mm/s]。
    0 なら、止まっているときからモーターのほうが弱い"""
    accel_v = accel_v_per_mm_s2(ratio, rotor_inertia_g_cm2)
    left_v = voltage_v - FRICTION_V - grip_mm_s2 * accel_v
    if left_v < 0:
        return 0.0
    return left_v * speed_mm_s_per_v(ratio)


def current_a(ratio, accel_mm_s2, rotor_inertia_g_cm2):
    """その加速度を出すときの、モーター 1 つの電流 [A]（摩擦の分は除く）。"""
    volt = accel_mm_s2 * accel_v_per_mm_s2(ratio, rotor_inertia_g_cm2)
    return volt / resistance_ohm(rotor_inertia_g_cm2)


def check_fit(module, pinion, gear):
    """歯車の組み合わせが、タイヤ・モーター・軸に入るかを確かめて、文の一覧で返す（空なら入る）。"""
    problems = []
    tip_r = module * (gear + 2) / 2
    tip_limit = MK4_TIRE_NOMINAL_D_MM / 2 - TIRE_TO_GEAR_TIP
    if tip_r > tip_limit:
        problems.append(f"歯先の半径 {tip_r:.2f} がタイヤから出る（{tip_limit:.2f} まで）")
    root_d = module * (pinion - 2.5)
    if root_d < MOTOR_SHAFT_D + 2 * PINION_MIN_WALL:
        problems.append(f"ピニオンの歯の根元 φ{root_d:.2f} が細い（軸 φ{MOTOR_SHAFT_D}）")
    tooth_height = 2.25 * module                  # 歯の高さ（歯先から根元まで）
    tooth_thickness = math.pi * module / 2        # 歯の厚さ（真ん中の高さ＝ピッチ円の所で）
    if PRINTED_GEAR and (tooth_height < PRINT_DETAIL_MIN or tooth_thickness < PRINT_DETAIL_MIN):
        problems.append(f"歯（高さ {tooth_height:.2f}・厚さ {tooth_thickness:.2f}）が DMM の目安 {PRINT_DETAIL_MIN} より細い")
    center = module * (pinion + gear) / 2
    need = MOTOR_R + ENCODER_IC_HALF + MIN_GAP
    if center < need:
        problems.append(f"軸のあいだ {center:.2f} が短く、モーターがエンコーダに当たる（{need:.2f} 以上）")
    return problems


def print_tables():
    print(f"Mk4：{MK4_MASS_G}g、タイヤ φ{MK4_TIRE_NOMINAL_D_MM}（走るときの直径 約 {MK4_TIRE_D_MM:.2f}）")
    for inertia in ROTOR_INERTIAS_G_CM2:
        print(f"  ローターの慣性 {inertia} g·cm² と仮定 → 中の抵抗 {resistance_ohm(inertia):.2f}Ω")
    print()
    print("歯車の組み合わせ（入るか）")
    for module, pinion, gear, note in CANDIDATES:
        ratio = gear / pinion
        center = module * (pinion + gear) / 2
        problems = check_fit(module, pinion, gear)
        if len(problems) == 0:
            fit = "入る"
        else:
            fit = "× " + "、".join(problems)
        print(f"  m{module} {pinion}:{gear}  減速比 {ratio:.2f}  軸のあいだ {center:.2f}mm  {note}  … {fit}")
    print()
    for inertia in ROTOR_INERTIAS_G_CM2:
        print(f"性能（ローターの慣性 {inertia} g·cm² と仮定）")
        print("  減速比 | 最高速 4.8V / 6.0V [mm/s] | 加速度 4.8V で 0・2000・3000・4000mm/s [mm/s²]"
              " | グリップ上限を下回る速さ 4.8V（170g・250g） | 0mm/s で 22500mm/s² の電流")
        for module, pinion, gear, note in CANDIDATES:
            ratio = gear / pinion
            tops = f"{top_speed_mm_s(ratio, 4.8):5.0f} / {top_speed_mm_s(ratio, 6.0):5.0f}"
            accels = ""
            for speed in [0, 2000, 3000, 4000]:
                accel = max_accel_mm_s2(ratio, 4.8, speed, inertia)
                accels += f"{accel:7.0f}"
            limits = ""
            for _suction, grip in GRIP_LIMITS:
                limits += f"{speed_where_motor_limits(ratio, 4.8, grip, inertia):6.0f}"
            amp = current_a(ratio, 22500, inertia)
            print(f"  {ratio:5.2f}  | {tops} | {accels} | {limits} | {amp:.2f}A  (m{module} {pinion}:{gear})")
        print()


def draw_graph():
    """速さと、4.8V で出せる加速度のグラフ。ローターの慣性は大きめの仮定で描く（慎重なほう）。"""
    inertia = ROTOR_INERTIAS_G_CM2[-1]
    fig, ax = plt.subplots(figsize=(8, 5), dpi=150)
    for module, pinion, gear, note in CANDIDATES:
        ratio = gear / pinion
        speeds = []
        accels = []
        speed = 0.0
        while speed <= 6000:
            accel = max_accel_mm_s2(ratio, 4.8, speed, inertia)
            if accel < 0:
                break
            speeds.append(speed)
            accels.append(accel)
            speed += 50
        label = f"減速比 {ratio:.2f}（m{module} {pinion}:{gear}）"
        if len(check_fit(module, pinion, gear)) > 0:
            ax.plot(speeds, accels, linestyle=":", label=label + " 入らない")
        else:
            ax.plot(speeds, accels, label=label)
    for suction, grip in GRIP_LIMITS:
        ax.axhline(grip, color="gray", linewidth=0.8, linestyle="--")
        ax.text(6000, grip, f" グリップの上限（吸引 {suction}g）", va="center", fontsize=7)
    ax.set_xlim(0, 7500)
    ax.set_ylim(0, 60000)
    ax.set_xlabel("速さ [mm/s]")
    ax.set_ylabel("4.8V でモーターが出せる加速度 [mm/s²]")
    ax.set_title(f"Mk4（{MK4_MASS_G:.0f}g・タイヤ φ{MK4_TIRE_NOMINAL_D_MM}）の減速比ごとの加速度"
                 f"（ローターの慣性 {inertia} g·cm² と仮定）", fontsize=9)
    ax.legend(fontsize=7, loc="upper right", bbox_to_anchor=(0.8, 1.0))
    ax.grid(linewidth=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "gear_ratio.png")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    print_tables()
    draw_graph()
