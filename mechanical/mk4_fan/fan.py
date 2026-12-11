"""Mk4 の羽根と、ファンの台を生成する。

使い方:  python3 fan.py   （cadquery と matplotlib が必要: pip install cadquery matplotlib）
         先に ../mk4_frame/lower_frame.py を動かして、下フレームの STEP を作っておく（ぶつかりの確かめに使う）
出力:    同じディレクトリに
         impeller.step / impeller.stl     … 羽根（光造形で印刷する）
         fan_stand.step / fan_stand.stl   … ファンの台（止まった輪 ＋ 腕 ＋ モーターを差すハブ ＋ 前の耳 ＋ 後ろの足 2 つ）
         preview.png                      … 横から切った断面図と、上から見た図
         ターミナルには、部品どうしのすき間・ぶつかりの確かめと、重さを出す

【座標】下フレーム（../mk4_frame/lower_frame.py）と同じ。
  上から見て +x が機体の右、+y が機体の後ろ（前は -y）。z は床からの高さ。ファンの中心は (13.4, -8.0)

【形】KOGUMA Mk4 の「C 案」にならう（2026-12-01 に作者が決めた。docs/next-machine.md の 3 つ目）。
  羽根：φ18・9 枚・まっすぐ（2026-12-11 に φ20 から小さくした）。羽の先に、羽根と一緒に回る外の壁。上に板。下（吸い込みの穴の側）は開いている
  ファンの台：回る外の壁の 0.9mm 外に、止まった輪。輪から斜めの 4 本の腕で、真ん中のハブ（モーターを差す）を持つ。
             輪の下の端から耳を 3 つ出し、下フレームにねじで留める（2026-12-03 に作者が決めた）
             → 2026-12-11 に、左右の耳をやめた（作者：「モータマウントを使用して，吸引ファンを固定すれば，下板に穴を開けなくて済む」）。
               左右は、輪の後ろから出した足の「舌」を、モーターマウントの前の端の横穴に、前から差しこむ。
               横穴の上と下の面で、台が浮かないように押さえる。前の耳だけ、下フレームにねじで留める（羽根の下でフレームがしならないように）
  空気の流れ：下フレームの穴 → 羽根の真ん中 → 羽の間を外へ → 回る外の壁の下（フレームとのすき間 0.5mm）
             → 回る外の壁と止まった輪のあいだ（0.9mm）を上へ出る
"""
import math
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

OUT = Path(__file__).resolve().parent
FRAME_STEP = OUT.parent / "mk4_frame" / "lower_frame.step"

# ---- 調整用パラメータ ------------------------------------------------------
FAN_X = 13.4           # ファンの中心（下フレームの吸い込みの穴の中心と同じ）
FAN_Y = -8.0
FRAME_TOP_Z = 2.96     # 下フレームの上の面の、床からの高さ

# ファンのモーター（CL-0614）。Mk3 の STEP（MK06-45）から読んだ値（作者が正しいと答えた。2026-12-11）
MOTOR_D = 6.0          # 本体の直径
MOTOR_L = 12.0         # 本体の長さ
MOTOR_BOSS_D = 1.7     # 本体の下の、軸受けの出っ張りの直径
MOTOR_BOSS_H = 0.5     # 出っ張りの高さ
SHAFT_D = 0.8          # 軸の直径
SHAFT_L = 3.0          # 軸の長さ（出っ張りの下の面から先まで）

# 羽根
IMPELLER_GAP = 0.5     # 羽根の下の端と、下フレームの上の面のすき間
BLADE_R = 9.0          # 羽の先の半径（羽根 φ18。2026-12-11 に φ20 から小さくした：作者「ファン台でかすぎない？もっと小さくていい」）
BLADE_COUNT = 9        # 羽の数
BLADE_T = 0.6          # 羽の厚さ（KOGUMA Mk4 と同じ。光造形で割れにくい厚さ）
BLADE_H = 2.0          # 羽の高さ（2026-12-11 に 3.0 から低くした：作者「もっとファンの高さ下げて，壁も低く」）
WALL_T = 0.6           # 羽根と一緒に回る外の壁の厚さ
PLATE_T = 0.6          # 上の板の厚さ
HUB_R = 1.6            # 羽根の真ん中のハブ（軸をさす所）の半径
HUB_ABOVE_PLATE = 0.3  # ハブが上の板より上に出る高さ
SHAFT_HOLE_D = 0.78    # 軸をさす穴（軸 φ0.8 に少しきつく。Mk3 の羽根と同じ）
BOSS_GAP = 0.2         # ハブの上の端と、モーターの出っ張りの下の面のすき間（Mk3 と同じ）

# ファンの台
RING_GAP = 0.5         # 回る外の壁と、止まった輪のすき間（2026-12-11 に 0.9 から詰めた）
RING_T = 0.8           # 止まった輪の厚さ
SPOKE_ANGLES = [45, 135, 225, 315]   # 腕の向き（上から見た角度。0° が +x＝右、90° が +y＝後ろ）
SPOKE_W = 1.6          # 腕の幅
SPOKE_GAP = 0.44       # 羽根の上の板の上の面と、腕の下の面のすき間
SPOKE_H = 1.2          # 腕の高さ。腕は止まった輪の上の端に載せる（2026-12-11 に、輪を腕の下までにして低くした）
SOCKET_CLEAR = 0.05    # モーターを差す穴と、モーターの本体のすき間（半径で）
SOCKET_WALL = 0.95     # モーターを差す穴の壁の厚さ
SOCKET_FLOOR_T = 0.3   # モーターの下の床の厚さ（Mk3 の吸引ファンモータマウントと同じ）
SOCKET_FLOOR_HOLE_D = 3.0  # 床の真ん中の穴（モーターの出っ張りと軸を通す。Mk3 と同じ）
SOCKET_DEPTH = 3.2     # モーターを差す深さ（Mk3 は 3.0）
PLATE_TO_FLOOR = 0.4   # ハブの上の端と、床の下の面のすき間

EAR_ANGLES = [270]     # 耳の向き（下フレームの耳のねじの穴と同じ）。前の 1 つだけ（左右の 20°・160° は 2026-12-11 にやめた）
EAR_SCREW_R = 12.9     # 耳のねじの、ファンの中心からの距離（輪を小さくしたので 14.0 から寄せた。ねじを受ける円柱が、輪の 0.5mm 外）
EAR_W = 3.0            # 耳の幅
EAR_T = 1.0            # 耳の板の厚さ
EAR_BOSS_D = 3.0       # ねじを受ける円柱の直径
EAR_BOSS_H = 2.5       # ねじを受ける円柱の高さ（下フレームの上の面から）
EAR_TAP_D = 1.1        # M1.4 のねじを、樹脂に直接ねじ込む下穴

# 後ろの足（左）。右は機体の中心線 x = FAN_X で折り返す。
# モーターマウント（../mk4_drive/drive.py）の前の端は y -0.5、壁は x 0〜3。
# 前の端に、横穴 x 0.6〜1.4・z 6.4〜8.0・奥 y 0.1 を彫ってある（前のねじの下穴の、下からの穴と上からの穴のあいだの高さ）
MOUNT_FRONT_Y = -0.5   # モーターマウントの前の端
FOOT_X = (0.6, 4.0)    # 足の x の範囲（マウントの壁の前から、輪に届くまで）
FOOT_FRONT_Y = -6.0    # 足の前の端（ここから後ろの、輪の外の所を埋める）
FOOT_BOTTOM_Z = 5.0    # 足の下の端。足は下フレームまで下ろさず、輪とマウントのあいだの橋にする（軽くするため）
FOOT_TOP_Z = 8.0       # 足の上の端（舌の上の端 ＋ 0.1）
FOOT_GAP = 0.1         # 足と、マウントの前の面のすき間
TONGUE_X = (0.65, 1.35)   # 横穴に差しこむ舌（横穴 x 0.6〜1.4 に、左右 0.05mm のすき間）
TONGUE_Z = (6.5, 7.9)     # 舌の高さ（横穴 z 6.4〜8.0 に、上下 0.1mm のすき間）
TONGUE_BACK_Y = 0.05   # 舌の後ろの端（横穴の奥 y 0.1 に 0.05mm のすき間）

RESIN_DENSITY = 1.15   # 光造形の樹脂の密度 [g/cm³]（重さの見積もりに使う）


# ---- 高さ（上のパラメータから決まる。床から [mm]）-------------------------------
IMPELLER_BOTTOM_Z = FRAME_TOP_Z + IMPELLER_GAP          # 羽の下の端 3.46
BLADE_TOP_Z = IMPELLER_BOTTOM_Z + BLADE_H               # 羽の上の端 ＝ 上の板の下の面 5.46
PLATE_TOP_Z = BLADE_TOP_Z + PLATE_T                     # 上の板の上の面 6.06
HUB_TOP_Z = PLATE_TOP_Z + HUB_ABOVE_PLATE               # ハブの上の端 6.36
FLOOR_BOTTOM_Z = HUB_TOP_Z + PLATE_TO_FLOOR             # モーターの下の床の下の面 6.76
MOTOR_BOTTOM_Z = FLOOR_BOTTOM_Z + SOCKET_FLOOR_T        # モーターの本体の下の面 7.06
BOSS_BOTTOM_Z = MOTOR_BOTTOM_Z - MOTOR_BOSS_H           # 出っ張りの下の面 6.56
SHAFT_TIP_Z = BOSS_BOTTOM_Z - SHAFT_L                   # 軸の先 3.56
MOTOR_TOP_Z = MOTOR_BOTTOM_Z + MOTOR_L                  # モーターの上の端 19.06
RING_TOP_Z = PLATE_TOP_Z + SPOKE_GAP                    # 止まった輪の上の端 ＝ 腕の下の面 6.50
SPOKE_TOP_Z = RING_TOP_Z + SPOKE_H                      # 腕の上の端 7.70
SOCKET_TOP_Z = MOTOR_BOTTOM_Z + SOCKET_DEPTH            # モーターを差す穴の上の端
RING_IN_R = BLADE_R + WALL_T + RING_GAP                 # 止まった輪の内の半径 10.1
RING_OUT_R = RING_IN_R + RING_T                         # 止まった輪の外の半径 10.9
SOCKET_IN_R = MOTOR_D / 2 + SOCKET_CLEAR                # モーターを差す穴の半径
SOCKET_OUT_R = SOCKET_IN_R + SOCKET_WALL


def cylinder(radius, z0, z1):
    """ファンの中心に立つ円柱（高さ z0〜z1）。"""
    return (cq.Workplane("XY", origin=(FAN_X, FAN_Y, z0))
            .circle(radius).extrude(z1 - z0))


def ring(inner_r, outer_r, z0, z1):
    """ファンの中心の輪（高さ z0〜z1）。"""
    return cylinder(outer_r, z0, z1).cut(cylinder(inner_r, z0 - 1, z1 + 1))


def radial_bar(angle_deg, r0, r1, width, z0, z1):
    """ファンの中心から angle_deg の向きに伸びる棒（中心から r0〜r1、幅 width、高さ z0〜z1）。"""
    bar = (cq.Workplane("XY", origin=(0, 0, z0))
           .center((r0 + r1) / 2, 0).rect(r1 - r0, width).extrude(z1 - z0))
    bar = bar.rotate((0, 0, 0), (0, 0, 1), angle_deg)   # 原点のまわりに回してから
    return bar.translate((FAN_X, FAN_Y, 0))              # ファンの中心へ動かす


def impeller():
    """羽根：羽 9 枚 ＋ 回る外の壁 ＋ 上の板 ＋ ハブ。軸の穴は下まで抜ける。"""
    body = cylinder(BLADE_R + WALL_T, BLADE_TOP_Z, PLATE_TOP_Z)                     # 上の板
    body = body.union(ring(BLADE_R, BLADE_R + WALL_T, IMPELLER_BOTTOM_Z, BLADE_TOP_Z))  # 回る外の壁
    body = body.union(cylinder(HUB_R, IMPELLER_BOTTOM_Z, HUB_TOP_Z))                 # ハブ
    for i in range(BLADE_COUNT):
        angle = 360.0 / BLADE_COUNT * i
        # 羽はハブの中から外の壁の中まで伸ばして、つなぎ目をしっかりつける
        body = body.union(radial_bar(angle, HUB_R - 0.3, BLADE_R + 0.3, BLADE_T, IMPELLER_BOTTOM_Z, BLADE_TOP_Z))
    body = body.cut(cylinder(SHAFT_HOLE_D / 2, IMPELLER_BOTTOM_Z - 1, HUB_TOP_Z + 1))  # 軸の穴
    return body


def fan_stand():
    """ファンの台：止まった輪 ＋ 腕 4 本 ＋ モーターを差すハブ（床付き）＋ 前の耳 ＋ 後ろの足 2 つ。"""
    body = ring(RING_IN_R, RING_OUT_R, FRAME_TOP_Z, RING_TOP_Z)                     # 止まった輪
    for angle in SPOKE_ANGLES:
        body = body.union(radial_bar(angle, SOCKET_OUT_R - 0.3, RING_OUT_R, SPOKE_W,
                                     RING_TOP_Z, SPOKE_TOP_Z))                      # 腕（輪の上の端に載せる）
    body = body.union(cylinder(SOCKET_OUT_R, FLOOR_BOTTOM_Z, SOCKET_TOP_Z))         # モーターを差すハブ
    body = body.cut(cylinder(SOCKET_IN_R, MOTOR_BOTTOM_Z, SOCKET_TOP_Z + 1))         # モーターを差す穴
    body = body.cut(cylinder(SOCKET_FLOOR_HOLE_D / 2, FLOOR_BOTTOM_Z - 1, MOTOR_BOTTOM_Z + 0.1))  # 床の穴
    for angle in EAR_ANGLES:
        body = body.union(radial_bar(angle, RING_OUT_R - 0.3, EAR_SCREW_R + EAR_W / 2, EAR_W,
                                     FRAME_TOP_Z, FRAME_TOP_Z + EAR_T))             # 耳の板
        boss = ear_point(angle)
        body = body.union(cq.Workplane("XY", origin=(boss[0], boss[1], FRAME_TOP_Z))
                          .circle(EAR_BOSS_D / 2).extrude(EAR_BOSS_H))              # ねじを受ける円柱
        body = body.cut(cq.Workplane("XY", origin=(boss[0], boss[1], FRAME_TOP_Z - 1))
                        .circle(EAR_TAP_D / 2).extrude(EAR_BOSS_H + 2))             # ねじの下穴
    left_foot = rear_foot()
    body = body.union(left_foot)
    body = body.union(left_foot.mirror("YZ", (FAN_X, 0, 0)))                        # 右の足（折り返し）
    return body


def box(x0, x1, y0, y1, z0, z1):
    """x0〜x1、y0〜y1、z0〜z1 の箱。"""
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(x1 - x0, y1 - y0, z1 - z0, centered=False)


def rear_foot():
    """後ろの足（左）：輪の後ろの外から、モーターマウントの前の面まで埋めた足 ＋ マウントの溝に差しこむ舌。
    足は z 5.0〜8.0 の橋（下フレームまでは下ろさない。輪とは z 5.0〜6.5 でつながる）。舌は、台を後ろへずらして横穴に差しこむ（上下は横穴の面で押さえる）。
    足は、羽根が回る所（輪の内）にはみ出さないよう、輪の内の円で切る"""
    foot = box(FOOT_X[0], FOOT_X[1], FOOT_FRONT_Y, MOUNT_FRONT_Y - FOOT_GAP, FOOT_BOTTOM_Z, FOOT_TOP_Z)
    foot = foot.cut(cylinder(RING_IN_R, FRAME_TOP_Z - 1, FOOT_TOP_Z + 1))
    tongue = box(TONGUE_X[0], TONGUE_X[1], MOUNT_FRONT_Y - FOOT_GAP - 0.1, TONGUE_BACK_Y,
                 TONGUE_Z[0], TONGUE_Z[1])
    return foot.union(tongue)


def ear_point(angle_deg):
    """耳のねじの位置 (x, y)。"""
    angle = math.radians(angle_deg)
    return (FAN_X + EAR_SCREW_R * math.cos(angle), FAN_Y + EAR_SCREW_R * math.sin(angle))


def motor():
    """確かめ用のファンのモーター（本体 ＋ 出っ張り ＋ 軸）。"""
    body = cylinder(MOTOR_D / 2, MOTOR_BOTTOM_Z, MOTOR_TOP_Z)
    body = body.union(cylinder(MOTOR_BOSS_D / 2, BOSS_BOTTOM_Z, MOTOR_BOTTOM_Z))
    body = body.union(cylinder(SHAFT_D / 2, SHAFT_TIP_Z, BOSS_BOTTOM_Z))
    return body


def overlap_volume(a, b):
    """2 つの部品の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check_parts(imp, stand):
    """部品どうしがぶつかっていないか、すき間はいくつかを出す。"""
    print("高さ（床から）")
    print(f"  下フレームの上 {FRAME_TOP_Z:.2f} → 羽の下 {IMPELLER_BOTTOM_Z:.2f} → 上の板の上 {PLATE_TOP_Z:.2f}"
          f" → ハブの上 {HUB_TOP_Z:.2f} → 台の床 {FLOOR_BOTTOM_Z:.2f}〜{MOTOR_BOTTOM_Z:.2f}")
    print(f"  モーター {MOTOR_BOTTOM_Z:.2f}〜{MOTOR_TOP_Z:.2f}、軸の先 {SHAFT_TIP_Z:.2f}"
          f"（ハブにかかる長さ {HUB_TOP_Z - SHAFT_TIP_Z:.2f}mm）")
    print(f"  止まった輪 半径 {RING_IN_R:.2f}〜{RING_OUT_R:.2f}、高さ {FRAME_TOP_Z:.2f}〜{RING_TOP_Z:.2f}。"
          f"腕 {RING_TOP_Z:.2f}〜{SPOKE_TOP_Z:.2f}、モーターを差すハブの上 {SOCKET_TOP_Z:.2f}")
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    motor_without_shaft = cylinder(MOTOR_D / 2, MOTOR_BOTTOM_Z, MOTOR_TOP_Z).union(
        cylinder(MOTOR_BOSS_D / 2, BOSS_BOTTOM_Z, MOTOR_BOTTOM_Z))
    print(f"  羽根 と ファンの台: {overlap_volume(imp, stand):.3f}mm³")
    print(f"  羽根 と モーター（軸を除く）: {overlap_volume(imp, motor_without_shaft):.3f}mm³")
    print(f"  ファンの台 と モーター（軸を除く）: {overlap_volume(stand, motor_without_shaft):.3f}mm³")
    if FRAME_STEP.exists():
        frame = cq.importers.importStep(str(FRAME_STEP))
        print(f"  羽根 と 下フレーム: {overlap_volume(imp, frame):.3f}mm³")
        print(f"  ファンの台 と 下フレーム: {overlap_volume(stand, frame):.3f}mm³")
    else:
        print(f"  （{FRAME_STEP} がないので、下フレームとは確かめていない）")


def print_weight(name, part):
    """体積と樹脂の密度から、重さの見積もりを出す。"""
    volume_mm3 = part.val().Volume()
    weight_g = volume_mm3 / 1000.0 * RESIN_DENSITY   # 1cm³ = 1000mm³
    print(f"  {name}：体積 {volume_mm3:.0f}mm³ → 約 {weight_g:.2f}g（樹脂 {RESIN_DENSITY}g/cm³）")


def draw_preview():
    """左：ファンの中心を通る、横から切った断面（左右の向き）。右：上から見た図。"""
    fig, (side, top) = plt.subplots(1, 2, figsize=(11, 5), dpi=150, gridspec_kw={"width_ratios": [1.4, 1]})
    # 断面：x はファンの中心からの距離。左右対称なので、両側を描く
    for sign in [-1, 1]:
        def rect(r0, r1, z0, z1, color):
            x0 = sign * r0
            x1 = sign * r1
            side.add_patch(Rectangle((min(x0, x1), z0), abs(x1 - x0), z1 - z0, facecolor=color, edgecolor="black", linewidth=0.4))
        rect(5.0, 16.0, FRAME_TOP_Z - 0.6, FRAME_TOP_Z, "#2b2e33")                           # 下フレーム（穴 φ10 の外）
        rect(BLADE_R, BLADE_R + WALL_T, IMPELLER_BOTTOM_Z, BLADE_TOP_Z, "#8fd0f0")            # 回る外の壁
        rect(SHAFT_HOLE_D / 2, BLADE_R + WALL_T, BLADE_TOP_Z, PLATE_TOP_Z, "#8fd0f0")         # 上の板
        rect(SHAFT_HOLE_D / 2, HUB_R, IMPELLER_BOTTOM_Z, HUB_TOP_Z, "#8fd0f0")                # ハブ
        rect(HUB_R, BLADE_R, IMPELLER_BOTTOM_Z, BLADE_TOP_Z, "#cdeaf7")                       # 羽（切り口の奥に見える）
        rect(RING_IN_R, RING_OUT_R, FRAME_TOP_Z, RING_TOP_Z, "#8d93a3")                       # 止まった輪
        rect(SOCKET_OUT_R, RING_OUT_R, RING_TOP_Z, SPOKE_TOP_Z, "#b9bdc7")                    # 腕（奥に見える。輪の上に載る）
        rect(SOCKET_IN_R, SOCKET_OUT_R, FLOOR_BOTTOM_Z, SOCKET_TOP_Z, "#8d93a3")              # モーターを差すハブ
        rect(SOCKET_FLOOR_HOLE_D / 2, SOCKET_IN_R, FLOOR_BOTTOM_Z, MOTOR_BOTTOM_Z, "#8d93a3")  # 床
        rect(RING_OUT_R - 0.3, EAR_SCREW_R + EAR_W / 2, FRAME_TOP_Z, FRAME_TOP_Z + EAR_T, "#b9bdc7")  # 耳（奥に見える）
    side.add_patch(Rectangle((-MOTOR_D / 2, MOTOR_BOTTOM_Z), MOTOR_D, MOTOR_TOP_Z - MOTOR_BOTTOM_Z, facecolor="#e3e6ea", edgecolor="black", linewidth=0.5))
    side.add_patch(Rectangle((-MOTOR_BOSS_D / 2, BOSS_BOTTOM_Z), MOTOR_BOSS_D, MOTOR_BOSS_H, facecolor="#e3e6ea", edgecolor="black", linewidth=0.5))
    side.add_patch(Rectangle((-SHAFT_D / 2, SHAFT_TIP_Z), SHAFT_D, BOSS_BOTTOM_Z - SHAFT_TIP_Z, facecolor="#9aa0a8", edgecolor="black", linewidth=0.5))
    side.annotate("", xy=(0, FRAME_TOP_Z - 0.3), xytext=(0, 0.6), arrowprops=dict(arrowstyle="->", color="#d1495b"))
    side.text(0.4, 0.8, "空気", color="#d1495b", fontsize=8)
    side.set_xlim(-17, 17)
    side.set_ylim(0, 21)
    side.set_aspect("equal")
    side.set_xlabel("ファンの中心から [mm]")
    side.set_ylabel("床からの高さ [mm]")
    side.set_title("横から切った断面（水色：羽根　灰色：ファンの台　白：モーター）", fontsize=9)
    # 上から見た図
    # 後ろの足（左右のモーターマウントの溝に差す）。輪の下に隠れる所も、先に四角で描いておく
    for foot_x0, foot_x1 in [(FOOT_X[0], FOOT_X[1]), (2 * FAN_X - FOOT_X[1], 2 * FAN_X - FOOT_X[0])]:
        top.add_patch(Rectangle((foot_x0 - FAN_X, FOOT_FRONT_Y - FAN_Y), foot_x1 - foot_x0,
                                MOUNT_FRONT_Y - FOOT_GAP - FOOT_FRONT_Y, facecolor="#8d93a3", edgecolor="black", linewidth=0.5))
    for tongue_x0, tongue_x1 in [(TONGUE_X[0], TONGUE_X[1]), (2 * FAN_X - TONGUE_X[1], 2 * FAN_X - TONGUE_X[0])]:
        top.add_patch(Rectangle((tongue_x0 - FAN_X, MOUNT_FRONT_Y - FOOT_GAP - FAN_Y), tongue_x1 - tongue_x0,
                                TONGUE_BACK_Y - (MOUNT_FRONT_Y - FOOT_GAP), facecolor="#5b616e", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), RING_OUT_R, facecolor="#8d93a3", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), RING_IN_R, facecolor="white", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), BLADE_R + WALL_T, facecolor="#8fd0f0", edgecolor="black", linewidth=0.5))
    for i in range(BLADE_COUNT):
        angle = math.radians(360.0 / BLADE_COUNT * i)
        top.plot([HUB_R * math.cos(angle), BLADE_R * math.cos(angle)],
                 [HUB_R * math.sin(angle), BLADE_R * math.sin(angle)], color="#3a7ca5", linewidth=1.0, linestyle="--")
    for angle_deg in SPOKE_ANGLES:
        angle = math.radians(angle_deg)
        top.plot([SOCKET_OUT_R * math.cos(angle), RING_IN_R * math.cos(angle)],
                 [SOCKET_OUT_R * math.sin(angle), RING_IN_R * math.sin(angle)], color="#5b616e", linewidth=4)
    for angle_deg in EAR_ANGLES:
        x, y = ear_point(angle_deg)
        top.add_patch(Circle((x - FAN_X, y - FAN_Y), EAR_BOSS_D / 2, facecolor="#8d93a3", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), SOCKET_OUT_R, facecolor="#8d93a3", edgecolor="black", linewidth=0.5))
    top.add_patch(Circle((0, 0), MOTOR_D / 2, facecolor="#e3e6ea", edgecolor="black", linewidth=0.5))
    top.set_xlim(-17, 17)
    top.set_ylim(17, -17)   # 前（-y）を上にする
    top.set_aspect("equal")
    top.set_title("上から見た図（上が前。点線は羽、太い線は腕）", fontsize=9)
    top.set_xlabel("x [mm]（+ が機体の右）")
    fig.tight_layout()
    fig.savefig(OUT / "preview.png")


def export(part, name, print_bottom_z):
    """STEP は機体の座標のまま、STL は印刷しやすい高さ（いちばん下を 0）にずらして出す。"""
    cq.exporters.export(part, str(OUT / f"{name}.step"))
    moved = part.translate((0, 0, -print_bottom_z))
    cq.exporters.export(moved, str(OUT / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    imp = impeller()
    stand = fan_stand()
    export(imp, "impeller", IMPELLER_BOTTOM_Z)
    export(stand, "fan_stand", FRAME_TOP_Z)
    draw_preview()
    check_parts(imp, stand)
    print("重さの見積もり")
    print_weight("羽根", imp)
    print_weight("ファンの台", stand)
    print(f"出力: {OUT}")
