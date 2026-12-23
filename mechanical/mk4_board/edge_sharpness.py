"""
横の壁センサで、壁切れがどれくらい「くっきり」見えるかを見積もる。

壁が終わっても横のセンサの値はすぐには落ちず、なだらかに下がる（Mk3 の実機で 16〜19mm かかる）。
これは、LED の光が壁に当たる点（光の点）に大きさがあり、壁の端がその点を横切るあいだ、少しずつ値が下がるため。
光の点が小さいほど、値はくっきり落ち、柱（幅 6mm）の山も高くなる。

上から見た平面で考える：
  - LED と受光は同じ所にあり（Mk4 は受光が LED の真裏）、同じ向きを向いている
  - 壁は、センサから横へ wall_distance_mm 離れた直線。光の向きは、壁に垂直な向きから前へ tilt_deg 傾いている
  - LED の明るさ・受光の感じ方は、光軸からの角度で「半分の角度で 0.5 になる釣り鐘の形」とする
  - 壁はつやのない白（どの向きにも同じように光を返す）とする
壁の上の 1 点から返る光の強さを、壁に沿って足し合わせ、
「壁の端がどこにあれば、値が 90% → 10% に下がるか」を求める。

使い方：python3 edge_sharpness.py
"""
import math

STEP_MM = 0.05        # 壁に沿って足し合わせるときの刻み
RANGE_MM = 200.0      # 足し合わせる範囲（センサの前後それぞれ）
PILLAR_WIDTH_MM = 6.0  # 柱の幅（ハーフサイズの壁の厚さ）


def bell(angle_deg, half_angle_deg):
    """光軸から angle_deg ずれた所の明るさ（光軸で 1、半分の角度で 0.5）"""
    ratio = angle_deg / half_angle_deg
    return math.exp(-math.log(2) * ratio * ratio)


def returned_light(along_mm, wall_distance_mm, tilt_deg, led_half_deg, receiver_half_deg):
    """壁の上で、センサの真横から along_mm 前の 1 点から、受光に返ってくる光の強さ（大きさは比べるだけに使う）"""
    angle_deg = math.degrees(math.atan2(along_mm, wall_distance_mm)) - tilt_deg
    length_mm = math.hypot(wall_distance_mm, along_mm)
    cos_wall = wall_distance_mm / length_mm
    # 行きと帰りで距離の 2 乗ずつ弱くなり、壁に斜めに当たるぶん（cos）が 2 回かかる。
    # 光の点は遠いほど縦にも大きくなるので、そのぶん（距離）を 1 回かける
    strength = cos_wall * cos_wall / (length_mm ** 3)
    return bell(angle_deg, led_half_deg) * bell(angle_deg, receiver_half_deg) * strength


def edge_numbers(wall_distance_mm, tilt_deg, led_half_deg, receiver_half_deg):
    """値が 90% → 10% に下がるまでに走る距離、50% の所、柱の山の高さ（壁があるときを 1）を返す"""
    points_mm = []
    values = []
    along_mm = -RANGE_MM
    while along_mm < RANGE_MM:
        points_mm.append(along_mm)
        values.append(returned_light(along_mm, wall_distance_mm, tilt_deg, led_half_deg, receiver_half_deg))
        along_mm = along_mm + STEP_MM
    total = sum(values)

    # 壁の端より後ろだけに壁がある。端が前へ動くと、値は 0 から total まで増える
    # （機体が前へ進むのは、端が後ろへ動くのと同じ。下がるときの幅も同じになる）
    end_10_mm = None
    end_50_mm = None
    end_90_mm = None
    running = 0.0
    for i in range(len(values)):
        running = running + values[i]
        if end_10_mm is None and running >= 0.1 * total:
            end_10_mm = points_mm[i]
        if end_50_mm is None and running >= 0.5 * total:
            end_50_mm = points_mm[i]
        if end_90_mm is None and running >= 0.9 * total:
            end_90_mm = points_mm[i]

    # 柱：幅 6mm だけ壁がある。いちばん高くなる置き場所での値
    pillar_steps = int(PILLAR_WIDTH_MM / STEP_MM)
    pillar_best = 0.0
    window = sum(values[0:pillar_steps])
    for i in range(pillar_steps, len(values)):
        window = window + values[i] - values[i - pillar_steps]
        if window > pillar_best:
            pillar_best = window

    return end_90_mm - end_10_mm, end_50_mm, pillar_best / total


# 見積もる組み合わせ：名前、壁までの横の距離 [mm]、前への傾き [deg]、LED の半分の角度、受光の半分の角度
#   Mk3・Mk4 の横の壁センサは、前の角から反対側の壁を見る（交差）。横の距離は約 50mm（左の角 x 5.5 → 右の壁 x 55.4）
#   Mk3 の受光 LTR-209 の角度はデータシートをまだ見ていないので、10° と 15° の 2 通り
CASES = [
    ("Mk3（OSI5FU3A11C 7.5°・受光 10° と仮定）", 50, 20, 7.5, 10),
    ("Mk3（OSI5FU3A11C 7.5°・受光 15° と仮定）", 50, 20, 7.5, 15),
    ("Mk4 の今の案（SFH 4045N 9°・HST9-B400 20°）", 50, 20, 9, 20),
    ("  同じ部品で、前へ傾けない（0°）", 50, 0, 9, 20),
    ("  同じ部品で、前へ 45° 傾ける", 50, 45, 9, 20),
    ("  同じ部品で、近い側の壁を見る（横 25mm）", 25, 20, 9, 20),
    ("  同じ部品で、近い側の壁を見る（横 25mm）・前へ 30°", 25, 30, 9, 20),
    # 受光が 4° になったとしたときの値。ただし、基板の縁に置ける小さい窓では、ここまで細くならない（docs/next-machine.md）
    ("  受光の前に細い窓（受光が 4° になったとして）", 50, 20, 9, 4),
    ("発光を SFH 4545（5°）・受光 HST9-B400", 50, 20, 5, 20),
    ("発光を SFH 4550（3°）・受光 HST9-B400", 50, 20, 3, 20),
    ("発光を OPV322（レーザー。広がり 6° なので半分の角度 3°）・受光 HST9-B400", 50, 20, 3, 20),
]


def main():
    for name, distance_mm, tilt_deg, led_deg, receiver_deg in CASES:
        width_mm, half_point_mm, pillar_ratio = edge_numbers(distance_mm, tilt_deg, led_deg, receiver_deg)
        print(f"{name}：90→10% {width_mm:.1f}mm、50% の所はセンサの {half_point_mm:.1f}mm 前、柱の山 {pillar_ratio:.2f}")


if __name__ == "__main__":
    main()
