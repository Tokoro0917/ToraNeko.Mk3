"""Mk4 の足回り（車軸なし。さくらねずみ玄3 と同じ作り）の、ホイールとモーターマウントを生成する。

使い方:  python3 drive.py   （cadquery と matplotlib が必要）
         先に ../mk4_frame/lower_frame.py と ../mk4_fan/fan.py を動かしておく（ぶつかりの確かめに使う）
出力:    同じディレクトリに
         wheel.step / wheel.stl                     … ホイール（DMM.make の高精細アクリル）。左右で同じ部品
         motor_mount_left.step / motor_mount_right.step / motor_mount.stl … モーターマウント（軸受を入れるカップつき）
         drive_parts.step                           … 確かめ用の部品（タイヤ・歯車・軸受・モーター・磁石・エンコーダ。左右）
         preview.png                                … ホイールの中心を通る断面
         ターミナルには、部品どうしのぶつかりと、重さを出す

【座標】下フレーム（../mk4_frame/lower_frame.py）と同じ。+x が機体の右、+y が後ろ、z は床からの高さ。
  左の足回りで作り、右は機体の中心線 x = 13.4 で折り返す。

【形】さくらねずみ玄3 と同じ作り（2026-12-11 に作者が決めた：「さくらねずみのようなものにするんだよ」）。
  - モーターマウントの壁から外（タイヤの側）へ「カップ」が出て、その中に軸受を 2 個入れる（外輪をマウントが持つ）。
    軸受は玄3 と同じ 内径 6・外径 8・厚さ 2（作者が決めた：「ベアリングもさくらねずみに」）
  - ホイールの真ん中から内へ「ハブ」（φ6 の棒）が伸び、軸受の内輪に入る。ハブとホイールは 1 つの部品
  - ハブの先の穴に、φ4 の磁石を入れる（玄3 と同じ φ4。作者が決めた：「磁石はΦ４つかう」）。
    エンコーダの IC は、マウントの壁の中のすき間（上から差しこむ）にあり、すぐ後ろから磁石に向く
  - カップはホイールの中に入りこむ。大きい歯車はホイールの出っ張り（カップのまわり）にはめるので、穴を φ10.4 にする
    （作者が選んだ：「ホイールの出っ張りにはめる」）。Mk3 と同じ 41T だと歯の根元まで真鍮が 0.57mm しか残らないので、
    43T にして 0.88mm にした（2026-12-11 に作者が選んだ）
  - 歯車は m0.3 11:43（ピニオンは Mk3 と同じ 11T。玄3 のような歯車と一体のホイールにはしない）。タイヤは φ15.5
  - 軸受は、外輪をカップに、内輪をハブに接着する（玄3 と同じ。分解はできなくなる）
"""
import math
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = Path(__file__).resolve().parent
FRAME_STEP = OUT.parent / "mk4_frame" / "lower_frame.step"
FAN_STAND_STEP = OUT.parent / "mk4_fan" / "fan_stand.step"

# ---- 調整用パラメータ（左の足回り）----------------------------------------------
CENTER_X = 13.4          # 機体の中心線
AXLE_Y = 5.0             # ホイールの中心の y
FRAME_TOP_Z = 2.96       # 下フレームの上の面
BOARD_BOTTOM_Z = 12.3    # メイン基板の下の面（マウントの上の面）

# タイヤ（2026-12-11 に作者が決めた φ15.5）。RT のマイクロマウス用タイヤ 30 度（Mk3 と同じ。2026-12-11 に作者が決めた）
# 買ったときの大きさ（アールティのお店の値）：外径 12.2・内径 8.6・幅 3.8・厚さ 1.8
TIRE_FREE_ID = 8.6
TIRE_FREE_T = 1.8
TIRE_FREE_W = 3.8
TIRE_D = 15.5            # はめたあとの外径（目標）
TIRE_INNER_D = 12.4      # ホイールのタイヤを付ける所の直径。RT のタイヤ（内径 8.6）を、ここまで伸ばしてはめる。
                         # 伸ばすと厚さと幅が細くなり、外径は約 15.5 になる（stretched_tire() で計算した。
                         # 同じ計算で Mk3 の 11.5 は 14.7 になり、Mk3 で走って合わせた 14.65 とほぼ同じ）
TIRE_OUTER_X = -6.3      # タイヤの外の面（Mk3 と同じ。下フレームの幅 41mm はこれから決めた）
TIRE_W = 3.5             # タイヤを付ける所（ホイールの輪）の幅。Mk3 と同じ。伸ばしたタイヤの幅は約 3.3
AXLE_Z = TIRE_D / 2      # ホイールの中心の高さ（タイヤの半径）

# 歯車（m0.3。ピニオンは Mk3 と同じ 11T、大きい歯車は 43T。2026-12-11 に作者が決めた）
MODULE = 0.3
GEAR_TEETH = 43          # 2026-12-11 に作者が決めた。41T（Mk3 と同じ）だと、穴 φ10.4 から歯の根元まで 0.57mm と薄いので、2 枚増やした（0.88mm）
PINION_TEETH = 11
GEAR_W = 2.0             # 43T の厚さ（Mk3 の STEP）
GEAR_INNER_X = -0.8      # 43T の内側の面（Mk3 と同じ）
GEAR_BORE = 10.4         # 43T の穴（Mk3 の 41T は φ8）。カップ φ9 ＋ すき間 0.2 ＋ ホイールの出っ張りの壁 0.5 が入る大きさ
PINION_W = 2.0
PINION_INNER_X = -0.4    # ピニオンの内側の面（Mk3 と同じ）
CENTER_DISTANCE = 8.16   # 歯車の軸のあいだ。かみ合いの 8.10 より 0.06mm 広くして、あそびをつける（Mk3 の STEP も 7.80 に対して 7.86）

# 軸受（2 個並べる）。玄3 と同じ 内径 6・外径 8・厚さ 2（2026-12-11 に作者が決めた）
BEARING_ID = 6.0
BEARING_OD = 8.0
BEARING_W = 2.0
BEARING_COUNT = 2

# 走るモーター（NFP-D0812。Mk3 の STEP の値）
MOTOR_D = 8.1            # 本体の直径
MOTOR_FACE_X = 0.4       # 本体の前の面（Mk3 と同じ）
MOTOR_L = 12.5           # 本体の長さ
MOTOR_BOSS_D = 2.0       # 前の出っ張り（軸受）の直径
MOTOR_SHAFT_D = 1.0
MOTOR_Z = 7.26           # モーターの軸の高さ（暫定の 3D と同じ。モーターの下は下フレームの 0.25mm 上）

# モーターマウント
WALL_X0 = 0.0            # 壁の外の面
WALL_X1 = 3.0            # 壁の内の面
WALL_Y0 = -0.5
WALL_Y1 = 20.0           # 壁の後ろの端。後ろのねじの下穴（y 18.75、φ1.1）の縁から 0.7mm（軽くするため 20.5 から縮めた）
CUP_WALL = 0.5           # カップの壁の厚さ（DMM の「支えられた壁」0.5mm）
CUP_GAP = 0.2            # カップの外の面と、ホイールの出っ張りの内の面のすき間（DMM のすき間は 0.1mm 以上）
CUP_STEP_D = 7.0         # カップの奥の段の穴（外輪だけを止める。内輪にはさわらない。内輪の外径は 6.6 くらい、外輪の内径は 7.4 くらい）
CUP_STEP_T = 0.5         # 段の厚さ
SLOT_CLEARANCE = 0.2     # エンコーダの基板と、すき間の後ろの面のあいだ
ENCODER_SLOT_W = 6.4     # エンコーダの基板を差しこむすき間の幅（y の向き。高さの向きも同じだけ下まで）
MOTOR_LIP_HOLE_D = 4.5   # モーターの前の出っ張りを通す穴（Mk3 と同じ）
MOTOR_BORE_D = 8.1       # モーターを差す穴（Mk3 と同じ。きつめ）
MOTOR_SLOT_W = 6.0       # モーターの穴の下を、この幅で下まで抜く（下フレームとのあいだが 0.25mm しかないため）
FINGER_X1 = 5.0          # モーターを上から押さえる爪の内側の端（Mk3 と同じ）
FINGER_T = 1.0           # 爪の厚さ（半径の向き）
FINGER_ANGLES = [(30, 70), (110, 150), (-35, -5), (185, 215)]   # 爪の範囲 [度]（モーターの中心から見て、0° が後ろ、90° が上）
                         # 上の 2 本と、横の下寄りの 2 本で 4 本（Mk3 と同じ本数）。下の 2 本は、真下寄りにすると
                         # 下フレームに当たるので、横寄り（水平から 5〜35° 下）にした。爪のいちばん低い所は床から 4.36mm
TAP_D = 1.1              # M1.4 のねじを樹脂に直接ねじ込む下穴（ファンの台と同じ）
TAP_DEPTH = 3.0
SCREWS = [(2.1, 0.8), (1.5, 18.75)]      # ねじの位置 (x, y)。下フレームの裏からと、メイン基板の上から、同じ位置に入れる
                                         # 前は Mk3 の (1.5, 1.25) だと下フレームの切り欠きの縁から 0.65mm しかないので、内へ寄せた
SCREW_BOSS = (3.0, 3.8, 0.2, 1.8)        # 前のねじのまわりを厚くする出っ張り x0, x1, y0, y1（下から 3.5mm の高さまで）
# カップの付け根を太くする輪（2026-12-11 に作者が選んだ「カップのつながり」）。
# カップの上は、エンコーダのすき間で切れているので、付け根（壁の外の面のすぐ外）を大きな輪にして、横と下を太くする。
# 43T の内側の面（x -0.8）から 0.2mm あけた所から、壁までを埋める。半径はピニオンの歯先（ホイールの中心から 6.21mm）に当たらない大きさ
CUP_ROOT_R = 5.5
CUP_ROOT_X0 = -0.6
# 軽くするくぼみ（2026-12-11 に作者が選んだ「軽くする」）。壁の内側の面から掘る。エンコーダのすき間の後ろ
POCKET = (1.6, 2.2, 7.6, 3.6, 10.2)      # x0（ここから壁の内の面まで掘る）, y0, y1, z0, z1
# ファンの台の足を差しこむ横穴（2026-12-11。作者：「モータマウントを使用して，吸引ファンを固定すれば，下板に穴を開けなくて済む」）。
# 前の端の面から後ろへ彫る。ファンの台（../mk4_fan/fan.py）の舌を、前から差しこむ。上と下の面で、台が浮かないように押さえる。
# 高さは、前のねじの下穴（下から z 5.96 まで、上から z 9.30 から）のあいだにして、下穴の横の壁を薄くしない
FAN_SLOT = (0.6, 1.4, 0.1, 6.4, 8.6)     # x0, x1, 奥（y）, z0, z1
# エンコーダの基板とメイン基板を、直角にはんだ付けする所（Mk3 と同じやり方。2026-12-11 に作者が決めた）。
# メイン基板の縁は x = 0 で終わるので、パッドは 6 個とも、エンコーダの基板の内側の面（IC のない面）に並べる。
# メイン基板の裏のパッドは、エンコーダの基板の面から内へ 1.0mm。そこにはんだが盛れるように、マウントの壁の上の端をくぼませる
SOLDER_RELIEF_W = 1.2    # くぼみの幅（すき間の内側の面から、内へ）。パッドの 1.0mm ＋ 0.2mm
SOLDER_RELIEF_H = 1.5    # くぼみの深さ（メイン基板の裏から下へ）。エンコーダの基板のパッドは上の端から 0.2〜1.2mm

# ホイール
RIM_T = 0.6              # タイヤを付ける輪の厚さ（DMM の「支えられていない壁」0.6mm）
DISC_T = 0.6             # 外の面の板の厚さ
DISC_GAP = 0.2           # 外の面の板と、カップの口のすき間
HUB_HOLE_D = 4.0         # ハブを外の面から中空にする穴（軽くするため。玄3 もハブは中空）。ハブの壁は 1mm
MAGNET_FLOOR_T = 0.6     # 中空の穴と磁石の穴のあいだに残す床の厚さ
MAGNET_D = 4.0           # 磁石 φ4（玄3 と同じ。2026-12-11 に作者が決めた）。ハブの先の穴に接着する（ハブの壁は 1mm 残る）
MAGNET_L = 1.0           # 磁石の厚さ（仮。買う磁石が決まったら直す）
ENCODER_GAP = 0.5        # 磁石とエンコーダの IC のすき間（Mk3 と同じ）
ACRYLIC_DENSITY = 1.18   # DMM の高精細アクリルの密度 [g/cm³]（ページに値がないので、アクリル系の樹脂のふつうの値。仮）

# エンコーダ（確かめ用。AS5047P、TSSOP14 くらいの大きさ）
ENCODER_IC = (1.0, 4.0, 5.0)   # IC の厚さ（x）・幅（y）・高さ（z）
ENCODER_BOARD_T = 0.6
ENCODER_BOARD_W = 6.0          # 基板の幅（y）。下の端は、ホイールの中心から 3mm 下


# ---- ここから下は、上の値から決まる -------------------------------------------
GEAR_TIP_R = MODULE * (GEAR_TEETH + 2) / 2
GEAR_ROOT_R = MODULE * (GEAR_TEETH - 2.5) / 2
GEAR_PITCH_R = MODULE * GEAR_TEETH / 2
PINION_PITCH_R = MODULE * PINION_TEETH / 2
GEAR_OUTER_X = GEAR_INNER_X - GEAR_W                         # 43T の外側の面 -2.8
TIRE_INNER_X = TIRE_OUTER_X + TIRE_W                         # タイヤの内側の面 -2.8
DISC_INNER_X = TIRE_OUTER_X + DISC_T                         # ホイールの外の板の内側の面 -5.7
CUP_MOUTH_X = DISC_INNER_X + DISC_GAP                        # カップの口（外の端）-5.5
CUP_OUT_R = BEARING_OD / 2 + CUP_WALL                        # カップの外の半径 4.5
BOSS_IN_R = CUP_OUT_R + CUP_GAP                              # ホイールの出っ張りの内の半径 4.7
BEARINGS_INNER_X = CUP_MOUTH_X + BEARING_W * BEARING_COUNT   # 軸受の奥の面 -1.5
# 磁石は軸受の中に入れる（玄3 と同じ。2026-12-11 に作者が決めた：「磁石はベアリングの中に」）。
# ハブの先を内側の軸受の奥の面にそろえ、磁石はその先の穴に入れる。IC は段のすぐ内側で磁石に向く
HUB_END_X = BEARINGS_INNER_X                                 # ハブの先（磁石の内側の面）-1.5
MAGNET_X1 = HUB_END_X
MAGNET_X0 = HUB_END_X - MAGNET_L
SLOT_X0 = BEARINGS_INNER_X + CUP_STEP_T                      # エンコーダを差しこむすき間の外側の面 -1.0
ENCODER_X0 = MAGNET_X1 + ENCODER_GAP                         # IC の磁石側の面（すき間の外側の面と同じ）
SLOT_X1 = ENCODER_X0 + ENCODER_IC[0] + ENCODER_BOARD_T + SLOT_CLEARANCE   # すき間の内側の面
# モーターの軸の位置：ホイールの中心から CENTER_DISTANCE はなれた所で、高さが MOTOR_Z
MOTOR_Y = AXLE_Y + math.sqrt(CENTER_DISTANCE ** 2 - (AXLE_Z - MOTOR_Z) ** 2)


def stretched_tire(seat_d):
    """RT のタイヤを、直径 seat_d の所にはめたときの、外径・厚さ・幅を出す。
    ゴムは体積が変わらないとして、まわりの向きに「伸び」倍に伸びると、厚さと幅はどちらも 1/√伸び 倍になるとした。
    伸びは厚さで変わる（厚さの真ん中の直径で決める）ので、10 回くり返して合わせる"""
    free_mean_d = TIRE_FREE_ID + TIRE_FREE_T     # 買ったときの、厚さの真ん中の直径
    thickness = TIRE_FREE_T
    stretch = 1.0
    for i in range(10):
        stretch = (seat_d + thickness) / free_mean_d
        thickness = TIRE_FREE_T / math.sqrt(stretch)
    width = TIRE_FREE_W / math.sqrt(stretch)
    outer_d = seat_d + 2 * thickness
    return outer_d, thickness, width


def cyl_x(radius, x0, x1, y=AXLE_Y, z=AXLE_Z):
    """x の向きの円柱（x0〜x1）。中心は (y, z)。"""
    return cq.Workplane("YZ", origin=(x0, y, z)).circle(radius).extrude(x1 - x0)


def tube_x(inner_r, outer_r, x0, x1, y=AXLE_Y, z=AXLE_Z):
    """x の向きの筒（x0〜x1）。"""
    return cyl_x(outer_r, x0, x1, y, z).cut(cyl_x(inner_r, x0 - 1, x1 + 1, y, z))


def box(x0, x1, y0, y1, z0, z1):
    """x0〜x1、y0〜y1、z0〜z1 の箱。"""
    return cq.Workplane("XY", origin=(x0, y0, z0)).box(x1 - x0, y1 - y0, z1 - z0, centered=False)


def sector_x(inner_r, outer_r, deg0, deg1, x0, x1, y, z):
    """x の向きの、扇形の板（モーターの爪）。角度は 0° が +y（後ろ）、90° が +z（上）。
    円弧は細かい直線でつなぐ（4° ずつ）"""
    points = []
    steps = int((deg1 - deg0) / 4) + 1
    for i in range(steps + 1):
        angle = math.radians(deg0 + (deg1 - deg0) * i / steps)
        points.append((y + outer_r * math.cos(angle), z + outer_r * math.sin(angle)))
    for i in range(steps + 1):
        angle = math.radians(deg1 - (deg1 - deg0) * i / steps)
        points.append((y + inner_r * math.cos(angle), z + inner_r * math.sin(angle)))
    # "YZ" の作業面では、面の上の横が y、縦が z になる
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0)


def wheel():
    """ホイール：外の面の板 ＋ タイヤを付ける輪 ＋ 43T をはめる出っ張り ＋ 真ん中のハブ（先に磁石の穴）。
    部品どうしは 0.1mm 重ねてから足す（ぴったり接するだけだと、1 つの形にならないことがあるため）"""
    seat_r = TIRE_INNER_D / 2
    body = cyl_x(seat_r, TIRE_OUTER_X, DISC_INNER_X)                                       # 外の面の板
    body = body.union(tube_x(seat_r - RIM_T, seat_r, DISC_INNER_X - 0.1, TIRE_INNER_X))     # タイヤを付ける輪
    body = body.union(tube_x(BOSS_IN_R, GEAR_BORE / 2, DISC_INNER_X - 0.1, GEAR_INNER_X))  # 43T をはめる出っ張り
    body = body.union(cyl_x(BEARING_ID / 2, DISC_INNER_X - 0.1, HUB_END_X))                # ハブ（軸受の内輪に入る）
    body = body.cut(cyl_x(MAGNET_D / 2, MAGNET_X0, HUB_END_X + 1))                         # 磁石を入れる穴
    body = body.cut(cyl_x(HUB_HOLE_D / 2, TIRE_OUTER_X - 1, MAGNET_X0 - MAGNET_FLOOR_T))  # ハブの中空（外の面から）
    return body


def motor_mount():
    """モーターマウント（左）：壁 ＋ 軸受を入れるカップ ＋ エンコーダを差しこむすき間 ＋ はんだを盛るくぼみ ＋ モーターを差す穴 ＋ 爪 ＋ ねじの下穴。"""
    body = box(WALL_X0, WALL_X1, WALL_Y0, WALL_Y1, FRAME_TOP_Z, BOARD_BOTTOM_Z)
    body = body.union(box(SCREW_BOSS[0], SCREW_BOSS[1], SCREW_BOSS[2], SCREW_BOSS[3], FRAME_TOP_Z, FRAME_TOP_Z + 3.5))
    # カップ：壁から外へ出す。中に軸受を 2 個入れ、奥の段で外輪を止める
    body = body.union(cyl_x(CUP_OUT_R, CUP_MOUTH_X, WALL_X0 + 0.1))
    # カップの付け根の輪（下は下フレームの上の面、上はメイン基板の下の面で切る）
    root = cyl_x(CUP_ROOT_R, CUP_ROOT_X0, WALL_X0 + 0.1).intersect(box(CUP_ROOT_X0 - 1, WALL_X0 + 1, -10, 30, FRAME_TOP_Z, BOARD_BOTTOM_Z))
    body = body.union(root)
    body = body.cut(cyl_x(BEARING_OD / 2, CUP_MOUTH_X - 1, BEARINGS_INNER_X))
    body = body.cut(cyl_x(CUP_STEP_D / 2, BEARINGS_INNER_X - 0.1, SLOT_X0 + 0.1))     # 段の穴（ハブと磁石が通る）
    # エンコーダの基板を上から差しこむすき間（カップの奥。IC が磁石のすぐ後ろに来る）。
    # カップの上の部分は、このすき間で切れる。カップは、下と横の残りと、段の輪で壁につながる
    body = body.cut(box(SLOT_X0, SLOT_X1, AXLE_Y - ENCODER_SLOT_W / 2, AXLE_Y + ENCODER_SLOT_W / 2,
                        AXLE_Z - ENCODER_SLOT_W / 2, BOARD_BOTTOM_Z + 1))
    # はんだを盛るくぼみ（すき間の内側の面から内へ、上の端を下げる）。y はエンコーダの基板の幅だけ
    body = body.cut(box(SLOT_X1 - 0.1, SLOT_X1 + SOLDER_RELIEF_W, AXLE_Y - ENCODER_BOARD_W / 2, AXLE_Y + ENCODER_BOARD_W / 2,
                        BOARD_BOTTOM_Z - SOLDER_RELIEF_H, BOARD_BOTTOM_Z + 1))
    # モーター：前の出っ張りの穴
    body = body.cut(cyl_x(MOTOR_LIP_HOLE_D / 2, WALL_X0 - 1, MOTOR_FACE_X + 0.01, MOTOR_Y, MOTOR_Z))
    # 上からモーターを押さえる爪（下の 2 本は、下フレームにぶつかるので付けない）。
    # 爪の内側の円弧は細かい直線なので、少し内へはみ出す。あとでモーターの穴を爪ごと抜いて、きれいな円にする
    for deg0, deg1 in FINGER_ANGLES:
        body = body.union(sector_x(MOTOR_BORE_D / 2 - 0.1, MOTOR_BORE_D / 2 + FINGER_T, deg0, deg1,
                                   WALL_X1 - 0.1, FINGER_X1, MOTOR_Y, MOTOR_Z))
    body = body.cut(cyl_x(MOTOR_BORE_D / 2, MOTOR_FACE_X, FINGER_X1 + 1, MOTOR_Y, MOTOR_Z))
    body = body.cut(box(MOTOR_FACE_X, WALL_X1 + 1, MOTOR_Y - MOTOR_SLOT_W / 2, MOTOR_Y + MOTOR_SLOT_W / 2,
                        FRAME_TOP_Z - 1, MOTOR_Z))
    # 軽くするくぼみ（壁の内の面から掘る）
    pocket_x0, pocket_y0, pocket_y1, pocket_z0, pocket_z1 = POCKET
    body = body.cut(box(pocket_x0, WALL_X1 + 1, pocket_y0, pocket_y1, pocket_z0, pocket_z1))
    # ファンの台の足を差しこむ横穴（前の端の面から奥へ）
    slot_x0, slot_x1, slot_back_y, slot_z0, slot_z1 = FAN_SLOT
    body = body.cut(box(slot_x0, slot_x1, WALL_Y0 - 1, slot_back_y, slot_z0, slot_z1))
    # ねじの下穴（下から・上から）
    for x, y in SCREWS:
        body = body.cut(cq.Workplane("XY", origin=(x, y, FRAME_TOP_Z - 1)).circle(TAP_D / 2).extrude(TAP_DEPTH + 1))
        body = body.cut(cq.Workplane("XY", origin=(x, y, BOARD_BOTTOM_Z - TAP_DEPTH)).circle(TAP_D / 2).extrude(TAP_DEPTH + 1))
    return body


def drive_parts():
    """確かめ用の部品。名前と形の一覧を返す（歯車は歯を描かず、ピッチ円の円柱にする）。"""
    parts = {}
    _outer_d, _thickness, tire_width = stretched_tire(TIRE_INNER_D)
    parts["タイヤ"] = tube_x(TIRE_INNER_D / 2, TIRE_D / 2, TIRE_OUTER_X, TIRE_OUTER_X + tire_width)
    parts["43T"] = tube_x(GEAR_BORE / 2, GEAR_PITCH_R, GEAR_OUTER_X, GEAR_INNER_X)
    for i in range(BEARING_COUNT):
        x0 = CUP_MOUTH_X + BEARING_W * i
        parts[f"軸受 {i + 1}"] = tube_x(BEARING_ID / 2, BEARING_OD / 2, x0, x0 + BEARING_W)
    parts["磁石"] = cyl_x(MAGNET_D / 2, MAGNET_X0, MAGNET_X1)
    pinion = cyl_x(PINION_PITCH_R, PINION_INNER_X - PINION_W, PINION_INNER_X, MOTOR_Y, MOTOR_Z)
    parts["ピニオン"] = pinion.cut(cyl_x(MOTOR_SHAFT_D / 2, -10, 10, MOTOR_Y, MOTOR_Z))
    motor = cyl_x(MOTOR_D / 2, MOTOR_FACE_X, MOTOR_FACE_X + MOTOR_L, MOTOR_Y, MOTOR_Z)
    motor = motor.union(cyl_x(MOTOR_BOSS_D / 2, MOTOR_FACE_X - 0.5, MOTOR_FACE_X, MOTOR_Y, MOTOR_Z))
    parts["モーター"] = motor.union(cyl_x(MOTOR_SHAFT_D / 2, PINION_INNER_X - PINION_W - 0.3, MOTOR_FACE_X - 0.5, MOTOR_Y, MOTOR_Z))
    ic_t, ic_w, ic_h = ENCODER_IC
    parts["エンコーダの IC"] = box(ENCODER_X0, ENCODER_X0 + ic_t, AXLE_Y - ic_w / 2, AXLE_Y + ic_w / 2,
                                   AXLE_Z - ic_h / 2, AXLE_Z + ic_h / 2)
    board_x0 = ENCODER_X0 + ic_t
    parts["エンコーダの基板"] = box(board_x0, board_x0 + ENCODER_BOARD_T,
                                    AXLE_Y - ENCODER_BOARD_W / 2, AXLE_Y + ENCODER_BOARD_W / 2,
                                    AXLE_Z - 3.0, BOARD_BOTTOM_Z)
    return parts


def overlap_volume(a, b):
    """2 つの部品の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check(wheel_shape, mount, parts):
    """ホイール・マウントと、ほかの部品がぶつかっていないかを出す。"""
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    for part_name, part in parts.items():
        print(f"  ホイール と {part_name}: {overlap_volume(wheel_shape, part):.3f}mm³")
    for part_name, part in parts.items():
        print(f"  マウント と {part_name}: {overlap_volume(mount, part):.3f}mm³")
    print(f"  ホイール と マウント: {overlap_volume(wheel_shape, mount):.3f}mm³")
    right_mount = mount.mirror("YZ", (CENTER_X, 0, 0))
    right_wheel = wheel_shape.mirror("YZ", (CENTER_X, 0, 0))
    for step_path, name in [(FRAME_STEP, "下フレーム"), (FAN_STAND_STEP, "ファンの台")]:
        if step_path.exists():
            other = cq.importers.importStep(str(step_path))
            volume = 0.0
            for shape in [mount, right_mount, wheel_shape, right_wheel]:
                volume = volume + overlap_volume(shape, other)
            print(f"  マウント・ホイール（左右） と {name}: {volume:.3f}mm³")
        else:
            print(f"  （{step_path} がないので、{name}とは確かめていない）")


def print_numbers():
    """高さ・すき間など、確かめたい数を出す。"""
    print(f"ホイールの中心の高さ {AXLE_Z:.2f}、モーターの軸 (y {MOTOR_Y:.2f}, z {MOTOR_Z:.2f})、"
          f"歯車の軸のあいだ {CENTER_DISTANCE}（かみ合いは {GEAR_PITCH_R + PINION_PITCH_R:.2f}）")
    print(f"43T：穴 φ{GEAR_BORE}、歯の根元 φ{2 * GEAR_ROOT_R:.2f}（あいだに残る真鍮 {GEAR_ROOT_R - GEAR_BORE / 2:.2f}mm）、"
          f"歯先と床 {AXLE_Z - GEAR_TIP_R:.2f}mm")
    print(f"カップ：外 φ{2 * CUP_OUT_R:.1f}、x {CUP_MOUTH_X:.2f}〜{WALL_X0:.2f}。"
          f"軸受 {BEARING_COUNT} 個 x {CUP_MOUTH_X:.2f}〜{BEARINGS_INNER_X:.2f}")
    print(f"モーターの下と下フレーム：{MOTOR_Z - MOTOR_D / 2 - FRAME_TOP_Z:.2f}mm、"
          f"カップの下と下フレーム：{AXLE_Z - CUP_OUT_R - FRAME_TOP_Z:.2f}mm")
    slot_to_motor = (MOTOR_Y - MOTOR_BORE_D / 2) - (AXLE_Y + ENCODER_SLOT_W / 2)
    print(f"エンコーダのすき間と、モーターの穴のあいだの壁：{slot_to_motor:.2f}mm")
    pinion_tip_r = MODULE * (PINION_TEETH + 2) / 2
    print(f"カップの付け根の輪：φ{2 * CUP_ROOT_R:.1f}、x {CUP_ROOT_X0}〜{WALL_X0}。"
          f"ピニオンの歯先まで {CENTER_DISTANCE - pinion_tip_r - CUP_ROOT_R:.2f}mm、43T の内の面まで {CUP_ROOT_X0 - GEAR_INNER_X:.2f}mm")
    lowest_finger_z = MOTOR_Z
    for deg0, deg1 in FINGER_ANGLES:
        for deg in [deg0, deg1]:
            z = MOTOR_Z + (MOTOR_BORE_D / 2 + FINGER_T) * math.sin(math.radians(deg))
            if z < lowest_finger_z:
                lowest_finger_z = z
    print(f"モーターの爪 {len(FINGER_ANGLES)} 本、x {WALL_X1}〜{FINGER_X1}。いちばん低い所は床から {lowest_finger_z:.2f}mm"
          f"（下フレームの上の面から {lowest_finger_z - FRAME_TOP_Z:.2f}mm）")
    pocket_x0, pocket_y0, pocket_y1, pocket_z0, pocket_z1 = POCKET
    pocket_to_bore = (MOTOR_Y - MOTOR_BORE_D / 2) - pocket_y1
    pocket_to_screw = pocket_y0 - (SCREWS[0][1] + TAP_D / 2)
    print(f"くぼみ：x {pocket_x0}〜{WALL_X1}・y {pocket_y0}〜{pocket_y1}・z {pocket_z0}〜{pocket_z1}。"
          f"すき間の後ろの面まで {pocket_x0 - SLOT_X1:.2f}mm、モーターの穴まで {pocket_to_bore:.2f}mm、"
          f"前のねじの下穴まで {pocket_to_screw:.2f}mm、はんだのくぼみの下まで {BOARD_BOTTOM_Z - SOLDER_RELIEF_H - pocket_z1:.2f}mm、"
          f"下の面まで {pocket_z0 - FRAME_TOP_Z:.2f}mm")
    slot_x0, slot_x1, slot_back_y, slot_z0, slot_z1 = FAN_SLOT
    front_screw_x, front_screw_y = SCREWS[0]
    slot_to_tap_xy = math.hypot(front_screw_x - slot_x1, front_screw_y - slot_back_y) - TAP_D / 2
    lower_tap_top_z = FRAME_TOP_Z + TAP_DEPTH
    upper_tap_bottom_z = BOARD_BOTTOM_Z - TAP_DEPTH
    print(f"ファンの台の横穴：x {slot_x0}〜{slot_x1}・y {WALL_Y0}〜{slot_back_y}・z {slot_z0}〜{slot_z1}。"
          f"前のねじの下穴まで 横 {slot_to_tap_xy:.2f}mm、"
          f"下からの下穴の上（z {lower_tap_top_z:.2f}）まで {slot_z0 - lower_tap_top_z:.2f}mm、"
          f"上からの下穴の下（z {upper_tap_bottom_z:.2f}）まで {upper_tap_bottom_z - slot_z1:.2f}mm、"
          f"壁の外の面まで {slot_x0 - WALL_X0:.2f}mm")
    print(f"壁の後ろの端と、後ろのねじの下穴：{WALL_Y1 - SCREWS[1][1] - TAP_D / 2:.2f}mm")
    outer_d, thickness, width = stretched_tire(TIRE_INNER_D)
    mk3_outer_d, _mk3_thickness, _mk3_width = stretched_tire(11.5)
    print(f"タイヤ：φ{TIRE_INNER_D} の所にはめると、外径 {outer_d:.2f}・厚さ {thickness:.2f}・幅 {width:.2f}mm"
          f"（内径 8.6 を {TIRE_INNER_D / TIRE_FREE_ID:.2f} 倍に伸ばす）。"
          f"同じ計算で Mk3 の φ11.5 は {mk3_outer_d:.2f}（Mk3 で合わせた値 14.65）")
    half = math.sqrt((TIRE_D / 2) ** 2 - (AXLE_Z - FRAME_TOP_Z) ** 2)
    print(f"タイヤ：下フレームの上の面の高さで、前後 ±{half:.2f}mm（下フレームの切り欠きは ±6.50mm）")
    print(f"磁石 x {MAGNET_X0:.2f}〜{MAGNET_X1:.2f}、エンコーダの IC は x {ENCODER_X0:.2f} から（すき間 {ENCODER_GAP}mm）")
    # はんだを盛るくぼみの角と、前のねじの下穴の縁のあいだ（壁がどれだけ残るか）
    front_screw_x, front_screw_y = SCREWS[0]
    relief_corner_x = SLOT_X1 + SOLDER_RELIEF_W
    relief_corner_y = AXLE_Y - ENCODER_BOARD_W / 2
    corner_to_hole = math.hypot(relief_corner_x - front_screw_x, relief_corner_y - front_screw_y) - TAP_D / 2
    print(f"はんだのくぼみ：x {SLOT_X1:.2f}〜{relief_corner_x:.2f}、上から {SOLDER_RELIEF_H}mm。"
          f"前のねじの下穴とのあいだの壁 {corner_to_hole:.2f}mm、壁の内の面まで {WALL_X1 - relief_corner_x:.2f}mm")


def print_weight(name, part):
    volume_mm3 = part.val().Volume()
    print(f"  {name}：体積 {volume_mm3:.0f}mm³ → 約 {volume_mm3 / 1000.0 * ACRYLIC_DENSITY:.2f}g（{ACRYLIC_DENSITY}g/cm³ として）")


def draw_section(ax, wheel_shape, mount, parts):
    """ホイールの中心を通る y の面（y = AXLE_Y）で切った断面を描く。
    部品を薄い板と重ねて（intersect）、切り口の面の輪郭を、点の並びにして塗る"""
    colors = {"タイヤ": "#1b1c1e", "43T": "#c8a55a", "軸受 1": "#d9a0e8", "軸受 2": "#d9a0e8", "磁石": "#9b7fd4",
              "ピニオン": "#c8a55a", "モーター": "#e3e6ea", "エンコーダの IC": "#f4b6c2", "エンコーダの基板": "#2a8a5f"}
    shapes = [("ホイール", wheel_shape, "#f5d488"), ("マウント", mount, "#b6e3c6")]
    for part_name, part in parts.items():
        shapes.append((part_name, part, colors[part_name]))
    slab = box(-20, 40, AXLE_Y - 0.005, AXLE_Y + 0.005, -5, 30)
    for _part_name, shape, color in shapes:
        cut = shape.intersect(slab)
        for face in cut.faces().vals():
            if abs(face.normalAt().y) < 0.9:   # 板の横の面は使わない（切り口の面だけ）
                continue
            points = []
            for point in face.outerWire().positions([i / 3000 for i in range(3001)]):
                points.append((point.x, point.z))
            ax.fill([p[0] for p in points], [p[1] for p in points], color=color, edgecolor="black", linewidth=0.4)
    ax.add_patch(Rectangle((-8, FRAME_TOP_Z - 0.6), 30, 0.6, facecolor="none", edgecolor="#555555", linestyle=":"))
    ax.axhline(0, color="#888888", linewidth=0.6)
    ax.set_xlim(-7.5, 6.0)
    ax.set_ylim(-0.5, 16.5)
    ax.set_aspect("equal")
    ax.set_xlabel("x [mm]（左が機体の外）")
    ax.set_ylabel("床からの高さ [mm]")


def draw_preview(wheel_shape, mount, parts):
    fig, ax = plt.subplots(figsize=(7, 8), dpi=150)
    draw_section(ax, wheel_shape, mount, parts)
    ax.set_title("Mk4 の足回り（左）：ホイールの中心を通る断面（さくらねずみ玄3 と同じ作り）", fontsize=9)
    labels = [(-6.0, 14.4, "タイヤ"), (-2.6, 13.2, "43T"), (-6.1, 12.9, "ホイール"), (-5.0, 10.3, "軸受 ×2"),
              (-2.45, 8.6, "磁石"), (0.9, 11.6, "マウント"), (1.0, 4.0, "エンコーダ")]
    for x, z, text in labels:
        ax.text(x, z, text, fontsize=7, bbox={"facecolor": "white", "edgecolor": "none", "pad": 1})
    note = ("黄：ホイール（DMM の高精細アクリル）　緑：モーターマウント　金：43T　紫：軸受・磁石\n"
            "桃：エンコーダの IC　深緑：エンコーダの基板　点線：下フレーム（ここは切り欠き）\n"
            f"モーターとピニオンは y = {MOTOR_Y:.1f} にあるので、この断面には出ない")
    fig.text(0.5, 0.01, note, ha="center", fontsize=6.5)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(OUT / "preview.png")


def export_stl(part, name):
    """STL は、いちばん下が 0 になるようにずらして出す。"""
    bounds = part.val().BoundingBox()
    moved = part.translate((-bounds.xmin, -bounds.ymin, -bounds.zmin))
    cq.exporters.export(moved, str(OUT / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)


def export_parts(parts):
    """確かめ用の部品を、左右まとめて 1 つの STEP にする（Fusion 360 で重ねて見るため）。"""
    assembly = cq.Assembly()
    for part_name, part in parts.items():
        assembly.add(part, name=f"左 {part_name}")
        assembly.add(part.mirror("YZ", (CENTER_X, 0, 0)), name=f"右 {part_name}")
    assembly.save(str(OUT / "drive_parts.step"))


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    wheel_shape = wheel()
    mount = motor_mount()
    parts = drive_parts()
    cq.exporters.export(wheel_shape, str(OUT / "wheel.step"))
    cq.exporters.export(mount, str(OUT / "motor_mount_left.step"))
    cq.exporters.export(mount.mirror("YZ", (CENTER_X, 0, 0)), str(OUT / "motor_mount_right.step"))
    export_stl(wheel_shape, "wheel")
    export_stl(mount, "motor_mount")
    export_parts(parts)
    draw_preview(wheel_shape, mount, parts)
    print_numbers()
    check(wheel_shape, mount, parts)
    print("重さの見積もり（1 つぶん）")
    print_weight("ホイール", wheel_shape)
    print_weight("モーターマウント", mount)
    print(f"出力: {OUT}")
