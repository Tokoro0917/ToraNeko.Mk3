"""Mk4 のメイン基板（4 層・0.8mm）の外形と穴を生成する。

使い方:  python3 main_board.py   （cadquery・matplotlib・shapely が必要）
         先に ../mk4_frame/lower_frame.py・../mk4_fan/fan.py・../mk4_drive/drive.py を動かしておく（ぶつかりの確かめに使う）
出力:    同じディレクトリに
         main_board.dxf   … 外形と穴の線。KiCad の Edge.Cuts に読みこむ
         main_board.step  … Fusion 360 で重ねて見る 3D（床からの高さに置いてある）
         preview.png      … 上から見た確認図（下フレーム・タイヤ・マウント・ファン・電池などを重ねて描く）
         ターミナルには、下フレームの縁からの距離・穴の縁の距離・ほかの部品とのぶつかり・重さを出す

【座標】下フレーム（../mk4_frame/lower_frame.py）と同じ。+x が機体の右、+y が後ろ（前は -y）。
  Mk3 の配置ガイド DXF と同じ向きで、KiCad の座標の向き（下へ行くほど y が大きい）とも同じ。
  KiCad の Mk3 の基板では、DXF の座標に (96.5, 61.05) を足した所にある（向きはそのまま）。

【形】KOGUMA Mk4 の基板の形にならう（2026-12-01 に作者が決めた。docs/next-machine.md の 3 つ目）。
  - 縦 56mm（y −24〜32）、前の幅 38mm、後ろの幅 34mm（2026-12-11 に作者が「もっと小さくしたい」で、62mm から短くした。
    下フレームは 64mm のまま：「下のフレームは変えないで，基板だけ」。前の支柱のねじの穴は、2026-12-11 に作者が「消して」で消した）
  - 壁にぶつかったとき下フレームが先に当たるように、上から見て下フレームの縁より 1mm 以上内側
  - 前と後ろの真ん中を、円でえぐる。タイヤの所を切り欠く（切り欠きの縁はモーターマウントの外の面 x = 0 にそろえる）
  形は、暫定の 3D（docs/mk4/mk4_concept.html）のメイン基板と同じになるように、数で作り直した。
"""
import math
from pathlib import Path
import sys

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon
from shapely.geometry import Point, box
from shapely.geometry import Polygon as ShapelyPolygon

OUT = Path(__file__).resolve().parent
sys.path.append(str(OUT.parent / "mk4_frame"))
import lower_frame   # 下フレームの外形とねじの位置を、同じ値で使う

# ---- 調整用パラメータ ------------------------------------------------------
CENTER_X = 13.4          # 機体の中心線
AXLE_Y = 5.0             # タイヤの軸の y
BOARD_BOTTOM_Z = 11.44   # 基板の下の面（モーターマウントの上の面）。車高を 2.36 → 1.5 にしたので、12.3 から 0.86 下げた
BOARD_T = 0.8            # 基板の厚さ（JLCPCB の 4 層でいちばん薄い。2026-12-10 に作者が決めた）

FRONT_Y = -24.0          # 前の端（下フレームの前の端 −27 より 3mm 内側）
REAR_Y = 32.0            # 後ろの端（下フレームの後ろの端 37 より 5mm 内側）
FRONT_WIDTH = 38.0       # 前の幅（タイヤより前の所）
REAR_WIDTH = 34.0        # 後ろの幅（タイヤより後ろの所）
FRAME_MARGIN = 1.0       # 下フレームの縁から内へ、これだけ下げる

# タイヤの所の切り欠き。切り欠きの縁は、モーターマウントの外の面（左は x = 0、右は x = 26.8）にそろえる
CUT_X_LEFT = 0.0
CUT_X_RIGHT = 26.8
CUT_FRONT_Y = -3.0       # 切り欠きの前（基板の下の面の高さで、タイヤの前の端 −1.82 から 1.2mm）。
                         # 車高を下げて基板がタイヤに近づいたので、−2.5 から前へ広げた
CUT_REAR_Y = 12.0        # 切り欠きの後ろの、マウントの縁の所。ここから斜めに、後ろの幅へ広がる
FLARE_REAR_Y = 14.0      # 斜めの辺が、後ろの幅になる所

# 前と後ろの真ん中をえぐる円（中心は中心線の上）。暫定の 3D と同じ大きさ：前は幅 18.8mm・深さ 7mm、後ろは幅 14mm・深さ 5mm。
# 端を短くしたので、円も端といっしょに動かす（端から円の中心までの距離は変えない）
FRONT_SCOOP_CENTER_Y = FRONT_Y - 2.81
FRONT_SCOOP_R = 9.81
REAR_SCOOP_CENTER_Y = REAR_Y + 2.4
REAR_SCOOP_R = 7.4

CORNER_R = 1.0           # 角の丸み（下フレームと同じ。えぐりの端・切り欠きの奥も同じ）

# 穴
SCREW_HOLE_D = 1.7       # M1.4 のねじを通す穴（下フレームと同じ）
FAN_X = 13.4             # ファンのモーターの中心（../mk4_fan/fan.py と同じ）
FAN_Y = -8.0
FAN_MOTOR_D = 6.0        # ファンのモーター（CL-0614）の直径
FAN_HOLE_D = 6.8         # ファンのモーターを通す穴（まわりに 0.4mm のすき間。暫定の 3D と同じ）
FAN_MOTOR_Z = (6.20, 18.20)   # ファンのモーターの下と上の高さ（../mk4_fan/fan.py の値）

EDGE_MIN = 1.0           # 穴の縁から基板の縁まで、これより近いと知らせる [mm]
PCB_DENSITY = 1.87       # 基板の密度 [g/cm³]（ガラスエポキシ ＋ 銅。Mk3 の 0.6mm の基板の重さから。docs/next-machine.md の 7 つ目）

# 確かめ用（重ねて描くだけ）
TIRE_R = 7.75
TIRE_X = [(-6.3, -2.8), (29.6, 33.1)]
GEAR_X = [(-2.8, -0.8), (27.6, 29.6)]
GEAR_TIP_R = 6.75       # 43T の歯先の半径（m0.3 × 45 ÷ 2。2026-12-11 に 41T から 43T にした）
BATTERIES = [(1.4, 13.2, -2.78, 22.22), (13.6, 25.4, -2.78, 22.22)]   # 電池 x0, x1, y0, y1（暫定の 3D と同じ。基板の上）
ENCODER_BOARDS = [(0.0, 0.6, 2.0, 8.0), (26.2, 26.8, 2.0, 8.0)]      # エンコーダの基板（../mk4_drive/drive.py。基板の裏に立てる）
# 壁センサの LED（SFH 4045N。横向きに光る）の、光が出る点と光の向き
#   向き：真っすぐ前を 0° として、機体の右へ回すとプラス [deg]
#   Mk3 と同じ並び方（Mk3 の STEP の LED の位置と向きから。2026-12-11 に確かめ直した）
#   - 前の壁を見る 2 つ：縁（左は x −3.6、右は x 30.4、y −10.9）に置き、前へ向けて 10° 外へ開く
#   - 横の壁を見る 2 つ：前の角（えぐりの縁）に置き、反対側の壁へ向けて前へ 20° 傾ける（内へ 70°）。
#     左右の光は、機体の前（中心線の上で y 約 −25）で交差する
WALL_SENSORS = [
    (-3.6, -10.9, -10.0, "左前向き（前の壁）"),
    (30.4, -10.9, 10.0, "右前向き（前の壁）"),
    (5.5, -20.5, 70.0, "右向き（右の壁。左の角に付ける）"),
    (21.3, -20.5, -70.0, "左向き（左の壁。右の角に付ける）"),
]
LED_HALF_ANGLE_DEG = 9.0   # SFH 4045N の光の広がり（明るさが半分になる角度）
SIDE_SENSOR_COUNT = 2      # WALL_SENSORS の最後の 2 つ（横の壁を見るもの）は、発光が OPV322（下）

# 横の壁を見る 2 つの発光：OPV322（レンズ付きのレーザー。2026-12-23 に作者が決めた：「OPV322を使おう」）
#   壁切れをくっきり見るため（docs/next-machine.md の「壁切れがくっきり見えない」）。前の 2 つは SFH 4045N のまま
#   ピル形（円柱）で、光は円柱の軸の向きに出る。OPV322 だけを載せた小さな基板（OPV 基板）の穴に差し、
#   つばを OPV 基板の前の面（壁の側）に当てて、はんだ付けする。OPV 基板は、メイン基板の上の面に直角に立てて、
#   エンコーダの基板と同じく、下の縁をはんだ付けする（2026-12-23 に作者が決めた：「最低限のOPV用の基板を作ってそれをエンコーダのように立てる」）。
#   光の向き（前へ 20°）は、OPV 基板の向きで決まる
OPV_HALF_ANGLE_DEG = 3.0   # OPV322 の光の広がり 6° の半分
OPV_BODY_D = 1.57          # 本体の直径（データシートの大きいほう）
OPV_BODY_L = 2.26          # うしろの端から、つばのうしろの面まで（データシートの大きいほう）
OPV_FLANGE_D = 2.34        # つば（耳を入れた幅）
OPV_FLANGE_T = 0.25        # つばの厚さ
OPV_LENS_D = 1.4           # レンズ（ドーム）の直径（図から読んだ、だいたいの値）
OPV_LENS_L = 0.94          # つばの前の面から、レンズの先まで（全体の長さ 3.45 − 2.26 − 0.25）
OPV_BOARD = (3.6, 3.6, 1.6)   # OPV 基板の幅（光軸に直角・横）・高さ・厚さ。
                              # 厚さ 1.6mm は、本体のうしろの端（カソード）が、OPV 基板のうしろの面から 0.66mm だけ出るようにするため
                              # （そこに、うしろの面のパッドから、はんだを盛ってつなぐ）
                              # 4 層基板にする（2026-12-23 に作者が決めた：「基板は４層基板を使うことにする」）。JLCPCB の 4 層は 1.6mm も作れる。
                              # メイン基板と同じ注文（0.8mm）にまとめると、うしろの端が約 1.5mm 出て、カソードのつなぎ方を考え直すことになる
OPV_AXIS_ABOVE = 1.8       # 光軸の高さ：メイン基板の上の面から（OPV 基板の穴の中心。つばの半分 1.17mm ＋ 0.63mm）

# 壁センサの受光（HST9-B400。横向き）の、レンズの先の点と向き。LED と同じ向きに向ける（2026-12-11 に置いた）
#   基板の上の面に付ける部品なので、レンズの前に基板があると、光（見る範囲）の下半分が基板に当たる。
#   そこで、LED も受光も、レンズの先を基板の縁に置く
#   受光は基板の裏に付けるので、それぞれの LED の真裏に置く（2026-12-11 に作者が決めた：「真裏でいいのでは？」）。
#   LED の光が当たる所と、受光の見る所が、近くでも遠くでも重なる。LED と受光のあいだは基板が仕切る
#   （はじめは受光も基板の上の面だったので、LED の光にかからないように横へずらしていた）
WALL_RECEIVERS = [
    (-3.6, -10.9, -10.0, "左前向きの受光（前の壁）"),
    (30.4, -10.9, 10.0, "右前向きの受光（前の壁）"),
    (5.5, -20.5, 70.0, "右向きの受光（右の壁）"),
    (21.3, -20.5, -70.0, "左向きの受光（左の壁）"),
]
RECEIVER_HALF_ANGLE_DEG = 20.0   # HST9-B400 の見る範囲（感度が半分になる角度）。前の 2 つ
PD_HALF_ANGLE_DEG = 35.0         # VEMD2023SLX01 の見る範囲。横の 2 つ（2026-12-23 に作者が決めた：「横2つだけPD」）
RECEIVERS_ON_BOTTOM = True       # 受光を基板の裏（下の面）に付ける。上からの照明の光を、基板がさえぎる
                                 # （2026-12-11 に作者が考えた：「フォトダイオードは裏面にすれば，照明光が入らなくなる」）

# 横向きの部品の大きさ（データシートの図から）。本体の箱の前に、レンズが出っ張っている。
#   幅（光軸に直角）、本体の奥行き、レンズの幅、レンズの出っ張り、高さ、レンズの中心の基板からの高さ
LED_SIZE = (3.1, 1.2, 1.6, 1.55, 1.2, 0.6)          # SFH 4045N（全体の奥行き 2.75mm）
RECEIVER_SIZE = (3.2, 1.0, 1.62, 1.55, 1.6, 0.8)    # HST9-B400（全体の奥行き 2.55mm）。前の 2 つの受光
PD_SIZE = (2.3, 1.6, 1.8, 0.85, 2.3, 1.15)          # VEMD2023SLX01（全体の奥行き 2.55mm。足を入れた幅は 3.8mm）。横の 2 つの受光
                                                    # フォトダイオード。光が細い OPV322 の値を、オペアンプで大きくする（docs/next-machine.md）

# ToF（VL53L4CD）：小さな基板を、前のえぐりの奥（中心線の上）に立てて、前へ向ける（docs/next-machine.md の 4 つ目）。
# 小さな基板は、メイン基板の裏から下へつり下げる（2026-12-11 に作者が決めた：「レーザセンサは裏側」）
TOF_BOARD = (7.0, 5.0, 0.6)    # 小さな基板の幅（x）・高さ（z）・厚さ（y）
TOF_CHIP = (4.4, 2.4, 1.0)     # VL53L4CD の幅（x）・高さ（z）・厚さ（y）
TOF_CENTER_Z = 10.04           # センサの中心の、床からの高さ（基板の下の面から 1.4mm 下。上の面に立てていたときは 13.64）
TOF_BOARD_FRONT_Y = -16.6      # 小さな基板の前の面の y（メイン基板の縁は、中心線の上で y −17.0）
TOF_HALF_ANGLE_DEG = 9.0       # VL53L4CD の視野 18° の半分
BEAM_LENGTH = 40.0             # 光のぶつかりを確かめる長さ [mm]

FRAME_STEP = OUT.parent / "mk4_frame" / "lower_frame.step"
OTHER_STEPS = [
    (OUT.parent / "mk4_drive" / "wheel.step", "ホイール（左）", True),
    (OUT.parent / "mk4_drive" / "drive_parts.step", "足回りの部品（タイヤ・43T・モーターなど）", False),
    (OUT.parent / "mk4_drive" / "motor_mount_left.step", "モーターマウント（左）", False),
    (OUT.parent / "mk4_drive" / "motor_mount_right.step", "モーターマウント（右）", False),
    (OUT.parent / "mk4_fan" / "fan_stand.step", "ファンの台", False),
    (OUT.parent / "mk4_fan" / "impeller.step", "羽根", False),
]


def frame_outline_without_cut():
    """下フレームの外形から、タイヤの切り欠きを除いた形（切り欠きの点を飛ばす）。
    基板の外の縁は、この形から FRAME_MARGIN だけ内側にする"""
    points = []
    for x, y in lower_frame.outline_points():
        inside_cut = x > lower_frame.CENTER_X - lower_frame.WIDTH / 2 + 0.01 and x < lower_frame.CENTER_X + lower_frame.WIDTH / 2 - 0.01
        on_cut_line = y > AXLE_Y - lower_frame.CUT_LENGTH / 2 - 0.01 and y < AXLE_Y + lower_frame.CUT_LENGTH / 2 + 0.01
        if inside_cut and on_cut_line:
            continue   # 切り欠きの奥の点は飛ばす
        points.append((x, y))
    return ShapelyPolygon(points)


def board_outline_points():
    """基板の外形の角の点（えぐりと丸みを入れる前）。次の順で作る（shapely で上から見た 2D の形を重ねる）。
    1) 下フレームの外形（切り欠きなし）を、内へ FRAME_MARGIN 縮める
    2) 前・真ん中（タイヤの所）・後ろの 3 つの帯を足したものと、共通の所だけ残す（前の端・後ろの端・前の幅・後ろの幅・タイヤの切り欠き）
    buffer(d) は「形のまわりを d だけ太らせる（d がマイナスならやせさせる）」shapely の機能"""
    base = frame_outline_without_cut().buffer(-FRAME_MARGIN, join_style=2)   # join_style=2：角をとがらせたまま縮める
    front_band = box(CENTER_X - FRONT_WIDTH / 2, FRONT_Y, CENTER_X + FRONT_WIDTH / 2, CUT_FRONT_Y)
    middle_band = box(CUT_X_LEFT, CUT_FRONT_Y - 1, CUT_X_RIGHT, CUT_REAR_Y + 1)
    left = CENTER_X - REAR_WIDTH / 2
    right = CENTER_X + REAR_WIDTH / 2
    rear_band = ShapelyPolygon([(CUT_X_LEFT, CUT_REAR_Y), (left, FLARE_REAR_Y), (left, REAR_Y),
                                (right, REAR_Y), (right, FLARE_REAR_Y), (CUT_X_RIGHT, CUT_REAR_Y)])
    shape = base.intersection(front_band.union(middle_band).union(rear_band))
    shape = shape.simplify(0.001)   # 一直線に並んだ余分な点を除く
    return list(shape.exterior.coords)[:-1]   # 最後の点は最初の点と同じなので除く


def all_holes():
    """穴の一覧 (x, y, 直径, 何の穴か)。モーターマウントのねじは下フレームと同じ位置（ファンの台の耳は、基板にはかからない）。
    前の支柱はなくした（2026-12-11 に作者が決めた。下フレームの支柱のねじの穴も消した）"""
    holes = []
    for x, y, name in lower_frame.MOUNT_SCREWS:
        holes.append((x, y, SCREW_HOLE_D, name))
    holes.append((FAN_X, FAN_Y, FAN_HOLE_D, "ファンのモーターを通す穴"))
    return holes


def board_solid():
    """基板の 3D：外形の板 → 前と後ろの真ん中を円でえぐる → 縦の角を丸める → 穴をあける。
    えぐりと丸みは本当の円弧になる（DXF でも円弧の線で出る）"""
    plate = cq.Workplane("XY", origin=(0, 0, BOARD_BOTTOM_Z)).polyline(board_outline_points()).close().extrude(BOARD_T)
    for center_y, radius in [(FRONT_SCOOP_CENTER_Y, FRONT_SCOOP_R), (REAR_SCOOP_CENTER_Y, REAR_SCOOP_R)]:
        scoop = cq.Workplane("XY", origin=(CENTER_X, center_y, BOARD_BOTTOM_Z - 1)).circle(radius).extrude(BOARD_T + 2)
        plate = plate.cut(scoop)
    plate = plate.edges("|Z").fillet(CORNER_R)   # 縦の辺（上から見た角）を丸める。穴より先に丸める（穴の縁は丸めない）
    for x, y, diameter, _name in all_holes():
        hole = cq.Workplane("XY", origin=(x, y, BOARD_BOTTOM_Z - 1)).circle(diameter / 2).extrude(BOARD_T + 2)
        plate = plate.cut(hole)
    return plate


def board_shape(board):
    """3D の基板の下の面の外の輪郭を、細かい点の並びにして、shapely の多角形にする（確かめと図に使う）。"""
    face = board.faces("<Z").val()
    points = []
    for point in face.outerWire().positions([i / 2000 for i in range(2000)]):
        points.append((point.x, point.y))
    return ShapelyPolygon(points)


def check_frame_margin(shape):
    """基板の縁が、下フレームの縁から何 mm 内側にあるか（いちばん近い所）。"""
    frame = frame_outline_without_cut()
    nearest = frame.exterior.distance(shape)
    print(f"下フレームの縁（切り欠きを除く）から、基板の縁まで：いちばん近い所で {nearest:.2f}mm（{FRAME_MARGIN}mm 以上ならよい）")
    print(f"基板の大きさ：x {shape.bounds[0]:.2f}〜{shape.bounds[2]:.2f}、y {shape.bounds[1]:.2f}〜{shape.bounds[3]:.2f}")


def check_hole_edges(shape):
    """穴の縁から、基板の縁までの距離を出す。"""
    print("穴の縁から、基板の縁までの距離")
    for x, y, diameter, name in all_holes():
        edge = shape.exterior.distance(Point(x, y)) - diameter / 2
        mark = ""
        if edge < EDGE_MIN:
            mark = f"  ← 近い（{EDGE_MIN}mm より近い）"
        print(f"  {name}（{x:.2f}, {y:.2f}、φ{diameter}）: {edge:.2f}mm{mark}")


def tire_at_board_height(x0, x1):
    """基板の下の面の高さで、タイヤが占める所（上から見た長方形）。"""
    below = BOARD_BOTTOM_Z - TIRE_R
    half = math.sqrt(TIRE_R ** 2 - below ** 2)
    return box(x0, AXLE_Y - half, x1, AXLE_Y + half)


def gear_at_board_height(x0, x1):
    """基板の下の面の高さで、43T の歯先が占める所。"""
    below = BOARD_BOTTOM_Z - (TIRE_R)
    half = math.sqrt(GEAR_TIP_R ** 2 - below ** 2)
    return box(x0, AXLE_Y - half, x1, AXLE_Y + half)


def check_clearance(shape):
    """上から見て、タイヤ・43T と基板のすき間を出す（基板の下の面の高さで）。"""
    print("基板の下の面の高さで、上から見たすき間")
    for x0, x1 in TIRE_X:
        print(f"  タイヤ（x {x0}〜{x1}）と基板：{shape.distance(tire_at_board_height(x0, x1)):.2f}mm")
    for x0, x1 in GEAR_X:
        print(f"  43T（x {x0}〜{x1}）と基板：{shape.distance(gear_at_board_height(x0, x1)):.2f}mm")


def light_direction(angle_deg):
    """壁センサの光の向き（前が 0°、右へ回すとプラス）を、x・y の向きの長さ 1 の矢印にする。"""
    angle_rad = math.radians(angle_deg)
    return math.sin(angle_rad), -math.cos(angle_rad)   # 前は -y なので、y にマイナスを付ける


def side_looker(tip_x, tip_y, angle_deg, size, on_bottom):
    """横向きの部品（LED・受光）の形：レンズの箱 ＋ 後ろの本体の箱。(tip_x, tip_y) はレンズの先の点。
    まず、前（-y）を向いた形を原点に作り、向きの角度だけ回して（上から見て左回りがプラス）、レンズの先へ動かす。
    on_bottom が True なら基板の裏（下の面にぶら下がる）、False なら基板の上の面に置く"""
    width, body_depth, lens_width, lens_depth, height, _lens_z = size
    # centered=(True, False, False)：x は真ん中を 0 に、y と z は 0 から始める箱
    lens = cq.Workplane("XY").box(lens_width, lens_depth + 0.01, height, centered=(True, False, False))
    body = cq.Workplane("XY").box(width, body_depth, height, centered=(True, False, False)).translate((0, lens_depth, 0))
    part = lens.union(body)
    part = part.rotate((0, 0, 0), (0, 0, 1), angle_deg)
    if on_bottom:
        return part.translate((tip_x, tip_y, BOARD_BOTTOM_Z - height))
    return part.translate((tip_x, tip_y, BOARD_BOTTOM_Z + BOARD_T))


def lens_height(size, on_bottom):
    """レンズの中心の、床からの高さ。"""
    lens_z = size[5]
    if on_bottom:
        return BOARD_BOTTOM_Z - lens_z
    return BOARD_BOTTOM_Z + BOARD_T + lens_z


def light_cone(tip_x, tip_y, tip_z, angle_deg, half_angle_deg):
    """光（受光と ToF なら、見る範囲）を、レンズの先から広がる円すいにする（ぶつかりの確かめに使う）。
    自分のレンズと重ならないように、レンズの先の 0.05mm 前から始める"""
    dir_x, dir_y = light_direction(angle_deg)
    start = cq.Vector(tip_x + dir_x * 0.05, tip_y + dir_y * 0.05, tip_z)
    radius = BEAM_LENGTH * math.tan(math.radians(half_angle_deg))
    cone = cq.Solid.makeCone(0, radius, BEAM_LENGTH, start, cq.Vector(dir_x, dir_y, 0))
    return cq.Workplane("XY").add(cone)


def opv_axis_z():
    """OPV322 の光軸の、床からの高さ。"""
    return BOARD_BOTTOM_Z + BOARD_T + OPV_AXIS_ABOVE


def opv_shape(tip_x, tip_y, angle_deg):
    """OPV322 と OPV 基板の形。(tip_x, tip_y) はレンズの先の点。
    side_looker() と同じく、前（-y）を向いた形を原点に作り、向きの角度だけ回して、レンズの先へ動かす。
    前から順に：レンズ（y 0〜0.94）→ つば → OPV 基板（厚さ 1.6）→ うしろへ出る本体の端"""
    board_w, board_h, board_t = OPV_BOARD
    axis_z = OPV_AXIS_ABOVE
    flange_y = OPV_LENS_L                       # つばの前の面
    board_front_y = OPV_LENS_L + OPV_FLANGE_T    # OPV 基板の前の面（つばのうしろの面）
    # 円柱は、XZ 面に円を描いて +y の向きにのばす（cadquery の XZ 面は、のばす向きが -y なので、長さにマイナスを付ける）
    lens = cq.Workplane("XZ", origin=(0, 0, axis_z)).circle(OPV_LENS_D / 2).extrude(-OPV_LENS_L - 0.01)
    flange = cq.Workplane("XZ", origin=(0, flange_y, axis_z)).circle(OPV_FLANGE_D / 2).extrude(-OPV_FLANGE_T)
    body = cq.Workplane("XZ", origin=(0, board_front_y, axis_z)).circle(OPV_BODY_D / 2).extrude(-OPV_BODY_L)
    small_board = cq.Workplane("XY").box(board_w, board_t, board_h, centered=(True, False, False)).translate((0, board_front_y, 0))
    part = lens.union(flange).union(body).union(small_board)
    part = part.rotate((0, 0, 0), (0, 0, 1), angle_deg)
    return part.translate((tip_x, tip_y, BOARD_BOTTOM_Z + BOARD_T))


def opv_footprint(tip_x, tip_y, angle_deg):
    """OPV 基板がメイン基板に乗る所（上から見た長方形）を、shapely の形にする（メイン基板からはみ出さないかを見る）。"""
    board_w, _board_h, board_t = OPV_BOARD
    front_y = OPV_LENS_L + OPV_FLANGE_T
    corners = [(-board_w / 2, front_y), (board_w / 2, front_y), (board_w / 2, front_y + board_t), (-board_w / 2, front_y + board_t)]
    angle_rad = math.radians(angle_deg)
    points = []
    for x, y in corners:
        # 上から見て左回りに angle_deg 回す（cadquery の rotate と同じ向き）
        turned_x = x * math.cos(angle_rad) - y * math.sin(angle_rad)
        turned_y = x * math.sin(angle_rad) + y * math.cos(angle_rad)
        points.append((tip_x + turned_x, tip_y + turned_y))
    return ShapelyPolygon(points)


def is_side_sensor(index):
    """WALL_SENSORS の index 番目が、横の壁を見るもの（発光が OPV322）か。"""
    return index >= len(WALL_SENSORS) - SIDE_SENSOR_COUNT


def receiver_size(index):
    """WALL_RECEIVERS の index 番目の受光の大きさ。横の 2 つはフォトダイオード、前の 2 つはフォトトランジスタ。"""
    if is_side_sensor(index):
        return PD_SIZE
    return RECEIVER_SIZE


def receiver_part_name(index):
    """WALL_RECEIVERS の index 番目の受光の部品の名前。"""
    if is_side_sensor(index):
        return "VEMD2023SLX01"
    return "HST9-B400"


def emitter_half_angle(index):
    """WALL_SENSORS の index 番目の発光の、光の広がりの半分の角度。"""
    if is_side_sensor(index):
        return OPV_HALF_ANGLE_DEG
    return LED_HALF_ANGLE_DEG


def check_opv_boards(shape):
    """OPV 基板が、メイン基板の上からはみ出さないかを出す。"""
    print("OPV 基板（OPV322 を立てる小さな基板）がメイン基板に乗る所")
    for index in range(len(WALL_SENSORS)):
        if not is_side_sensor(index):
            continue
        x, y, angle_deg, name = WALL_SENSORS[index]
        footprint = opv_footprint(x, y, angle_deg)
        outside = footprint.difference(shape).area
        inside_margin = shape.exterior.distance(footprint)
        print(f"  {name}：はみ出し {outside:.3f}mm²（0 ならよい）、メイン基板の縁まで {inside_margin:.2f}mm、光軸の高さ 床から {opv_axis_z():.2f}mm")


def tof_shape():
    """ToF の小さな基板（メイン基板の裏からつり下げる）と、その前の面に付けた VL53L4CD。"""
    board_w, board_h, board_t = TOF_BOARD
    chip_w, chip_h, chip_t = TOF_CHIP
    small_board = cq.Workplane("XY").box(board_w, board_t, board_h, centered=(True, False, False))
    small_board = small_board.translate((CENTER_X, TOF_BOARD_FRONT_Y, BOARD_BOTTOM_Z - board_h))
    chip = cq.Workplane("XY").box(chip_w, chip_t, chip_h, centered=(True, False, True))
    chip = chip.translate((CENTER_X, TOF_BOARD_FRONT_Y - chip_t, TOF_CENTER_Z))
    return small_board.union(chip)


def sensor_parts():
    """壁センサ（発光 4・受光 4）と ToF の、名前・形・光の円すいの一覧。発光は、前の 2 つが SFH 4045N、横の 2 つが OPV322（OPV 基板ごと）。
    受光の円すいは ±20° ではなく LED と同じ ±9° にする（受光が見たいのは、壁の上の LED の光が当たる所なので）"""
    parts = []
    for index in range(len(WALL_SENSORS)):
        x, y, angle_deg, name = WALL_SENSORS[index]
        if is_side_sensor(index):
            shape = opv_shape(x, y, angle_deg)
            beam = light_cone(x, y, opv_axis_z(), angle_deg, OPV_HALF_ANGLE_DEG)
            parts.append((f"OPV322 {name}", shape, beam))
        else:
            shape = side_looker(x, y, angle_deg, LED_SIZE, False)
            beam = light_cone(x, y, lens_height(LED_SIZE, False), angle_deg, LED_HALF_ANGLE_DEG)
            parts.append((f"LED {name}", shape, beam))
    for index in range(len(WALL_RECEIVERS)):
        x, y, angle_deg, name = WALL_RECEIVERS[index]
        size = receiver_size(index)
        shape = side_looker(x, y, angle_deg, size, RECEIVERS_ON_BOTTOM)
        beam = light_cone(x, y, lens_height(size, RECEIVERS_ON_BOTTOM), angle_deg, LED_HALF_ANGLE_DEG)
        parts.append((f"{name}（{receiver_part_name(index)}）", shape, beam))
    tof_front_y = TOF_BOARD_FRONT_Y - TOF_CHIP[2]
    beam = light_cone(CENTER_X, tof_front_y, TOF_CENTER_Z, 0.0, TOF_HALF_ANGLE_DEG)
    parts.append(("ToF", tof_shape(), beam))
    return parts


def check_light_and_fan():
    """壁センサの光が、ファンのモーターにかからないかを、角度のすき間で出す。"""
    print("壁センサの光と、ファンのモーター（上から見て）")
    for index in range(len(WALL_SENSORS)):
        x, y, angle_deg, name = WALL_SENSORS[index]
        dir_x, dir_y = light_direction(angle_deg)
        to_fan_x = FAN_X - x
        to_fan_y = FAN_Y - y
        distance = math.hypot(to_fan_x, to_fan_y)
        # 光軸とモーターの中心の向きのあいだの角度
        cos_between = (dir_x * to_fan_x + dir_y * to_fan_y) / distance
        between_deg = math.degrees(math.acos(cos_between))
        # 光の点から見た、モーターの半分の幅の角度
        motor_half_deg = math.degrees(math.asin((FAN_MOTOR_D / 2) / distance))
        light_gap_deg = between_deg - motor_half_deg - emitter_half_angle(index)
        print(f"  {name}（{x}, {y}、向き {angle_deg}°）：すき間 {light_gap_deg:.1f}°。マイナスは光がかかる")


def print_cross_point():
    """横の壁を見る 2 つの光軸が、機体の中心線と交わる y を出す。"""
    x, y, angle_deg, name = WALL_SENSORS[2]
    dir_x, dir_y = light_direction(angle_deg)
    cross_y = y + (CENTER_X - x) / dir_x * dir_y
    print(f"横の壁を見る光は、中心線の上の y {cross_y:.1f} で交差する（基板の前の端は y {FRONT_Y}）")


def overlap_volume(a, b):
    """2 つの部品の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check_overlaps(board):
    """ほかの部品の STEP を読みこんで、基板と重ならないかを出す。"""
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    for step_path, name, mirror in OTHER_STEPS:
        if not step_path.exists():
            print(f"  （{step_path} がないので、{name}とは確かめていない）")
            continue
        other = cq.importers.importStep(str(step_path))
        print(f"  基板 と {name}: {overlap_volume(board, other):.3f}mm³")
        if mirror:
            right = other.mirror("YZ", (CENTER_X, 0, 0))
            print(f"  基板 と {name.replace('左', '右')}: {overlap_volume(board, right):.3f}mm³")
    fan_motor = cq.Workplane("XY", origin=(FAN_X, FAN_Y, FAN_MOTOR_Z[0])).circle(FAN_MOTOR_D / 2).extrude(FAN_MOTOR_Z[1] - FAN_MOTOR_Z[0])
    print(f"  基板 と ファンのモーター: {overlap_volume(board, fan_motor):.3f}mm³（穴とのすき間は {(FAN_HOLE_D - FAN_MOTOR_D) / 2:.2f}mm）")


def print_weight(board, shape):
    volume_mm3 = board.val().Volume()
    weight_g = volume_mm3 / 1000.0 * PCB_DENSITY
    print(f"面積 {shape.area:.0f}mm²（穴を引く前）、重さの見積もり：体積 {volume_mm3:.0f}mm³ × {PCB_DENSITY}g/cm³ ＝ 約 {weight_g:.2f}g（部品を除く）")


def export_dxf(board):
    """上から見た外形と穴の線を DXF に出す（基板の下の面の線を、高さ 0 に下ろして）。"""
    bottom = board.translate((0, 0, -BOARD_BOTTOM_Z)).faces("<Z").wires().toPending()
    section = cq.Workplane("XY").add(bottom.vals())
    cq.exporters.export(section, str(OUT / "main_board.dxf"), "DXF")


def draw_preview(shape):
    """上から見た確認図。前（-y）を上に描く。"""
    fig, ax = plt.subplots(figsize=(6, 8), dpi=150)
    frame_points = lower_frame.outline_points()
    ax.add_patch(Polygon(frame_points, closed=True, facecolor="#2b2e33", edgecolor="black", alpha=0.35))
    ax.add_patch(Polygon(list(shape.exterior.coords), closed=True, facecolor="#1f6f4a", edgecolor="black", alpha=0.85))
    for x, y, diameter, _name in all_holes():
        ax.add_patch(Circle((x, y), diameter / 2, facecolor="white", edgecolor="black", linewidth=0.6))
    for x0, x1 in TIRE_X:
        ax.add_patch(Rectangle((x0, AXLE_Y - TIRE_R), x1 - x0, 2 * TIRE_R, fill=False, edgecolor="#d1495b", linewidth=1.2))
    for x0, x1 in GEAR_X:
        ax.add_patch(Rectangle((x0, AXLE_Y - GEAR_TIP_R), x1 - x0, 2 * GEAR_TIP_R, fill=False, edgecolor="#c8a55a", linewidth=1.0))
    for x0, x1, y0, y1 in lower_frame.MOTOR_WALLS[:2]:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="#b6e3c6", linewidth=1.2, linestyle=":"))
    for x0, x1, y0, y1 in BATTERIES:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="#d9a33a", linewidth=1.0, linestyle="--"))
    for x0, x1, y0, y1 in ENCODER_BOARDS:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor="#f4b6c2", edgecolor="black", linewidth=0.5))
    for index in range(len(WALL_SENSORS)):
        x, y, angle_deg, _name = WALL_SENSORS[index]
        ax.plot([x], [y], marker="x", color="#ff6a3d", markersize=6)
        # 光軸（実線）と、明るさが半分になる広がり（点線）を 40mm 先まで描く
        dir_x, dir_y = light_direction(angle_deg)
        ax.plot([x, x + 40 * dir_x], [y, y + 40 * dir_y], color="#ff6a3d", linewidth=0.8)
        for spread_deg in (-emitter_half_angle(index), emitter_half_angle(index)):
            dir_x, dir_y = light_direction(angle_deg + spread_deg)
            ax.plot([x, x + 40 * dir_x], [y, y + 40 * dir_y], color="#ff6a3d", linewidth=0.6, linestyle=":")
    for x, y, angle_deg, _name in WALL_RECEIVERS:
        ax.plot([x], [y], marker="o", color="#3c78d8", markersize=4)
        dir_x, dir_y = light_direction(angle_deg)
        ax.plot([x, x + 40 * dir_x], [y, y + 40 * dir_y], color="#3c78d8", linewidth=0.6, linestyle="--")
    # 部品の形を上から見た輪郭（下の面の外の線）で描く。基板の裏の部品を先に、上の部品をあとに描く（上の部品が見えるように）
    bottom_outlines = []
    top_outlines = []
    for name, shape, _beam in sensor_parts():
        face = shape.faces("<Z").val()
        outline = []
        for point in face.outerWire().positions([i / 200 for i in range(200)]):
            outline.append((point.x, point.y))
        on_bottom = False
        if "受光" in name and RECEIVERS_ON_BOTTOM:
            on_bottom = True
        if name == "ToF":
            on_bottom = True
        if on_bottom:
            bottom_outlines.append(outline)
        else:
            top_outlines.append(outline)
    for outline in bottom_outlines:
        # 基板の裏に付ける部品（受光・ToF）は、白っぽく塗って点線で囲む
        ax.add_patch(Polygon(outline, closed=True, facecolor="#f5f5ff", edgecolor="#3c78d8", linewidth=0.7, linestyle=":"))
    for outline in top_outlines:
        # 基板の上の部品（LED・OPV 基板）は桃色。OPV 基板は、下の面（メイン基板に乗る所）の長方形で描く
        ax.add_patch(Polygon(outline, closed=True, facecolor="#ffd6e7", edgecolor="#b0306a", linewidth=0.5))
    ax.add_patch(Circle((FAN_X, FAN_Y), FAN_MOTOR_D / 2, facecolor="#555555", edgecolor="black", linewidth=0.6))
    ax.add_patch(Circle((FAN_X, FAN_Y), lower_frame.FAN_RING_R, fill=False, edgecolor="#f0a202", linewidth=1.0))
    ax.plot([CENTER_X, CENTER_X], [AXLE_Y - 34, AXLE_Y + 34], color="#888888", linewidth=0.5, linestyle="-.")
    ax.text(CENTER_X, AXLE_Y - 35.5, "前", ha="center", fontsize=10)
    ax.set_xlim(-12, 39)
    ax.set_ylim(AXLE_Y + 38, AXLE_Y - 38)   # 前（-y）を上にする
    ax.set_aspect("equal")
    ax.set_xlabel("x [mm]（+ が機体の右）")
    ax.set_ylabel("y [mm]（- が前）")
    ax.set_title("Mk4 メイン基板（4 層・0.8mm）の外形", fontsize=11)
    note = ("緑：メイン基板　薄い黒：下フレーム　白：穴　赤：タイヤ　金：43T　緑の点線：モーターマウント\n"
            "黄の破線：電池（基板の上）　桃：エンコーダの基板（裏に立てる）　灰の丸：ファンのモーター　橙：ファンの台の輪\n"
            "×と線：壁センサの発光と光（実線が光軸、点線が明るさ半分の広がり。40mm 先まで）\n"
            "　前の 2 つは LED（±9°）、横の 2 つは OPV322（±3°）　青の点と破線：受光（基板の裏。前の 2 つは HST9-B400、横の 2 つは VEMD2023SLX01）と、その向き\n"
            "桃の形：LED・OPV 基板（基板の上）　白い点線の形：受光・ToF（基板の裏）")
    fig.text(0.5, 0.01, note, ha="center", fontsize=7)
    fig.tight_layout(rect=(0, 0.09, 1, 1))
    fig.savefig(OUT / "preview.png")


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    board = board_solid()
    shape = board_shape(board)
    cq.exporters.export(board, str(OUT / "main_board.step"))
    export_dxf(board)
    draw_preview(shape)
    check_frame_margin(shape)
    check_hole_edges(shape)
    check_clearance(shape)
    check_light_and_fan()
    check_opv_boards(shape)
    print_cross_point()
    check_overlaps(board)
    print_weight(board, shape)
    print(f"出力: {OUT}")
