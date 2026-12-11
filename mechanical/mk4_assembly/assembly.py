"""Mk4 の機体全体を組み立てて、重さと重心を見積もる。

使い方:  python3 assembly.py   （cadquery と matplotlib が必要）
         先に ../mk4_frame/lower_frame.py・../mk4_fan/fan.py・../mk4_drive/drive.py・../mk4_board/main_board.py を
         動かして、それぞれの STEP を作っておく
出力:    同じディレクトリに
         assembly.step  … 全部の部品を組み上がった位置に置いた STEP（Fusion 360 で開いて見る）
         preview.png    … 上から見た図と、横から見た図（重心の位置も描く）
         ターミナルには、部品ごとの重さの表・合計（25g の目標とくらべる）・重心・部品どうしのぶつかりを出す

【座標】下フレーム（../mk4_frame/lower_frame.py）と同じ。+x が機体の右、+y が後ろ（前は -y）。z は床からの高さ。

【重さの出し方】部品ごとに、次の 3 つのどれかで出す。表の「出し方」の列に書く。
  CAD    … CAD の体積 × 材料の密度。形が決まっているので、ほぼこのとおりになる
  CAD仮  … CAD の体積 × 仮の密度（材料が決まっていない・中が空いているなど）。少しずれる
  データシート … 買う部品で、メーカーが重さを出しているもの
  仮     … 買う部品で、重さがわからないもの。似た部品から決めた仮の値。Mk3 の部品を測ったら（W1）直す
"""
from pathlib import Path
import sys

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

OUT = Path(__file__).resolve().parent
MECH = OUT.parent

# ほかのディレクトリのスクリプトの関数（足回りの部品の形・ファンのモーターの形）を、同じ値で使う。
# sys.path は「import するファイルを探す場所の一覧」。そこにディレクトリを足すと、その中の .py を import できる
sys.path.append(str(MECH / "mk4_drive"))
sys.path.append(str(MECH / "mk4_fan"))
sys.path.append(str(MECH / "mk4_board"))
import drive   # noqa: E402  （上で探す場所を足してから import するため、ファイルの先頭に置けない）
import fan     # noqa: E402
import main_board   # noqa: E402  （壁センサと ToF の位置と形）

# ---- 調整用パラメータ ------------------------------------------------------
TARGET_G = 25.0          # 目標の重さ（docs/next-machine.md の 6 つ目）
CENTER_X = 13.4          # 機体の中心線
AXLE_Y = 5.0             # タイヤの軸の y

# 材料の密度 [g/cm³]
CARBON_DENSITY = 1.55    # カーボン板（../mk4_frame/lower_frame.py と同じ）
PCB_DENSITY = 1.87       # 基板（../mk4_board/main_board.py と同じ）
ACRYLIC_DENSITY = 1.18   # DMM の高精細アクリル（../mk4_drive/drive.py と同じ。仮）
RESIN_DENSITY = 1.15     # 光造形の樹脂（../mk4_fan/fan.py と同じ）
PLA_DENSITY = 1.24       # FDM の PLA（スカートの枠）
BRASS_DENSITY = 8.5      # 真鍮（43T・ピニオン）
STEEL_DENSITY = 7.8      # 鉄（軸受）
MAGNET_DENSITY = 7.5     # ネオジム磁石
TIRE_DENSITY = 1.15      # タイヤ（ウレタン・シリコーンのふつうの値。仮）
BEARING_FILL = 0.6       # 軸受は、内輪と外輪のあいだに玉と空きがあるので、管の体積の 6 割を鉄とする（仮）

# 買う部品の重さ [g]（データシートの値と、仮の値。Mk3 の部品を測ったら直す。docs/next-machine.md の W1）
MOTOR_G = 2.3            # 走るモーター NFP-D0812（φ8.1・長さ 12.5）。メーカー（NFP）のデータシートの表の値
                         # （nfpshop.com の NFP-D0812 のページ。2026-12-11 に調べた）
FAN_MOTOR_G = 1.63       # ファンのモーター CL-0614。メーカー（Chaoli）の CL-0614 のページの値（約 1.63g。2026-12-11）
BATTERY_G = 2.8          # 電池 1 本（ヤシの木 100mAh、12 × 25 × 6mm）。この電池の重さは見つからなかったので、
                         # ほぼ同じ大きさ（22.7 × 14.3 × 6mm）の 1 セル 100mAh の値 2.78g から（仮。S4 で測る）。
                         # はかりで測った 1 セル 100mAh の例は 2.41〜3.45g（2026-12-11 に調べた）
ENCODER_BOARD_G = 0.2    # エンコーダの基板 1 枚（AS5047P・コンデンサ・線を含む）
BOARD_PARTS_G = 1.9      # メイン基板に載せる部品（マイコン・ジャイロ・モーターのドライバ・ファンの昇圧・
                         # コネクタ・はんだ）。壁センサは下の SENSORS_G に分けた
SENSORS_G = 0.1          # 壁センサ 8 個。LED（SFH 4045N）はデータシートで 1 個 14mg、受光（HST9-B400）は載っていないので同じくらいとした
TOF_G = 0.3              # ToF（VL53L4CD）の小さな基板と線
SCREW_G = 0.07           # M1.4 × 3 のねじ 1 本（鉄。体積 約 9.5mm³ × 7.8）
SCREW_COUNT = 9          # モーターマウント 8（下から 4・上から 4）＋ ファンの台の耳 1（左右の耳は 2026-12-11 にやめた）
WIRES_G = 0.4            # 線（モーター・エンコーダ・電池）
OTHERS_G = 0.2           # 両面テープ・スカートの袋・接着剤

# 電池（../mk4_board/main_board.py の BATTERIES と同じ。メイン基板の上に直に置く）
BATTERIES = [(1.4, 13.2, -2.78, 22.22), (13.6, 25.4, -2.78, 22.22)]   # x0, x1, y0, y1
BATTERY_T = 6.0
BOARD_TOP_Z = 13.1       # メイン基板の上の面

# スカートの枠：Mk3 の長方形の枠（../skirt_slider/skirt_frame_rect.step）を、Mk4 の座標へずらして使う。
# Mk3 の STEP は基板の下の面が z = 0。Mk4 は下フレームの下の面（床から 2.36）がそこに当たる
SKIRT_MOVE = (26.8, 10.8, 2.36)

# ぶつかりの確かめで、これより小さい重なりは、ぴったり接している所の計算のずれとみなす [mm³]
OVERLAP_IGNORE_MM3 = 0.01
# わざと重ねてある組（部品の名前 2 つと、そのわけ）。ぶつかりの確かめでは「わざと」と書いて出す
EXPECTED_OVERLAPS = [
    ("羽根", "ファンのモーター", "軸 φ0.8 を、羽根の φ0.78 の穴に少しきつくさす"),
]

# 図の色（部品のなかま）
COLORS = {
    "フレーム": "#3a3a3a",
    "基板": "#2e7d4f",
    "足回り": "#c98a2b",
    "モーター": "#8a8f96",
    "ファン": "#3c78b4",
    "電池": "#b44a3c",
    "センサ": "#d81b78",
}


# ---- 部品の一覧 ----------------------------------------------------------------
# 1 つの部品は、次の 6 つの値を持つ辞書にする
#   name   … 名前
#   group  … 図の色を決めるなかま（COLORS のどれか）
#   shape  … 形（cq.Workplane）。形がない部品は None
#   weight … 重さ [g]
#   how    … 重さの出し方（CAD・CAD仮・仮）と、その根拠
#   point  … 形がない部品の、だいたいの位置 (x, y, z)。重心の計算に使う。形がある部品は None


def load_step(folder, file_name):
    """STEP を読んで、形を返す。"""
    return cq.importers.importStep(str(MECH / folder / file_name))


def volume_mm3(shape):
    """形の体積 [mm³]。"""
    return shape.val().Volume()


def weight_from_volume(shape, density):
    """体積と密度から重さ [g] を出す。1cm³ = 1000mm³。"""
    return volume_mm3(shape) / 1000.0 * density


def mirror_to_right(shape):
    """左の部品を、機体の中心線で鏡に映して、右の部品にする。"""
    return shape.mirror("YZ", (CENTER_X, 0, 0))


def cad_part(name, group, shape, density, how):
    """CAD の形と密度から重さを出す部品。"""
    weight = weight_from_volume(shape, density)
    return {"name": name, "group": group, "shape": shape, "weight": weight, "how": how, "point": None}


def fixed_part(name, group, shape, weight, how, point=None):
    """重さを決めた値で置く部品（買う部品など）。形がなければ point にだいたいの位置を入れる。"""
    return {"name": name, "group": group, "shape": shape, "weight": weight, "how": how, "point": point}


def battery_shape(x0, x1, y0, y1):
    """電池の形（箱）。メイン基板の上に置く。"""
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, BATTERY_T, centered=False).translate((x0, y0, BOARD_TOP_Z))


def frame_and_board_parts():
    """下フレーム・メイン基板・スカートの枠・電池。"""
    parts = []
    parts.append(cad_part("下フレーム", "フレーム", load_step("mk4_frame", "lower_frame.step"),
                          CARBON_DENSITY, f"CAD（カーボン {CARBON_DENSITY}）"))
    parts.append(cad_part("メイン基板（板だけ）", "基板", load_step("mk4_board", "main_board.step"),
                          PCB_DENSITY, f"CAD（基板 {PCB_DENSITY}）"))
    skirt = load_step("skirt_slider", "skirt_frame_rect.step").translate(SKIRT_MOVE)
    parts.append(cad_part("スカートの枠（Mk3 の長方形の枠）", "フレーム", skirt,
                          PLA_DENSITY, f"CAD（PLA {PLA_DENSITY}）"))
    parts.append(fixed_part("電池（左）", "電池", battery_shape(*BATTERIES[0]), BATTERY_G, "仮（似た電池の値）"))
    parts.append(fixed_part("電池（右）", "電池", battery_shape(*BATTERIES[1]), BATTERY_G, "仮（似た電池の値）"))
    return parts


def drive_parts_one_side(side_name, wheel_shape, mount, drive_shapes):
    """片側の足回り（ホイール・マウント・タイヤ・歯車・軸受・磁石・モーター・エンコーダ）。"""
    parts = []
    parts.append(cad_part(f"ホイール（{side_name}）", "足回り", wheel_shape,
                          ACRYLIC_DENSITY, f"CAD（アクリル {ACRYLIC_DENSITY}）"))
    parts.append(cad_part(f"モーターマウント（{side_name}）", "足回り", mount,
                          ACRYLIC_DENSITY, f"CAD（アクリル {ACRYLIC_DENSITY}）"))
    parts.append(cad_part(f"タイヤ（{side_name}）", "足回り", drive_shapes["タイヤ"],
                          TIRE_DENSITY, f"CAD仮（{TIRE_DENSITY} と置いた）"))
    parts.append(cad_part(f"43T（{side_name}）", "足回り", drive_shapes["43T"],
                          BRASS_DENSITY, f"CAD仮（真鍮 {BRASS_DENSITY}。歯の代わりにピッチ円）"))
    parts.append(cad_part(f"ピニオン（{side_name}）", "足回り", drive_shapes["ピニオン"],
                          BRASS_DENSITY, f"CAD仮（真鍮 {BRASS_DENSITY}。歯の代わりにピッチ円）"))
    for bearing_name in ["軸受 1", "軸受 2"]:
        parts.append(cad_part(f"{bearing_name}（{side_name}）", "足回り", drive_shapes[bearing_name],
                              STEEL_DENSITY * BEARING_FILL, f"CAD仮（鉄 {STEEL_DENSITY} の {BEARING_FILL} 倍）"))
    parts.append(cad_part(f"磁石（{side_name}）", "足回り", drive_shapes["磁石"],
                          MAGNET_DENSITY, f"CAD（ネオジム {MAGNET_DENSITY}）"))
    parts.append(fixed_part(f"モーター（{side_name}）", "モーター", drive_shapes["モーター"],
                            MOTOR_G, "データシート（NFP）"))
    # エンコーダは IC と基板を 1 つの形にまとめる（重さは 1 枚ぶんで決めた値）
    encoder = drive_shapes["エンコーダの IC"].union(drive_shapes["エンコーダの基板"])
    parts.append(fixed_part(f"エンコーダの基板（{side_name}）", "基板", encoder,
                            ENCODER_BOARD_G, "仮（部品・線を含む）"))
    return parts


def drive_parts_both_sides():
    """左右の足回り。左の形を作り、右は鏡に映して作る。"""
    wheel_left = load_step("mk4_drive", "wheel.step")
    mount_left = load_step("mk4_drive", "motor_mount_left.step")
    mount_right = load_step("mk4_drive", "motor_mount_right.step")
    shapes_left = drive.drive_parts()   # 名前 → 形 の辞書（左）
    shapes_right = {}
    for part_name, shape in shapes_left.items():
        shapes_right[part_name] = mirror_to_right(shape)
    parts = drive_parts_one_side("左", wheel_left, mount_left, shapes_left)
    parts = parts + drive_parts_one_side("右", mirror_to_right(wheel_left), mount_right, shapes_right)
    return parts


def fan_parts():
    """羽根・ファンの台・ファンのモーター。"""
    parts = []
    parts.append(cad_part("羽根", "ファン", load_step("mk4_fan", "impeller.step"),
                          RESIN_DENSITY, f"CAD（樹脂 {RESIN_DENSITY}）"))
    parts.append(cad_part("ファンの台", "ファン", load_step("mk4_fan", "fan_stand.step"),
                          RESIN_DENSITY, f"CAD（樹脂 {RESIN_DENSITY}）"))
    parts.append(fixed_part("ファンのモーター", "モーター", fan.motor(), FAN_MOTOR_G, "データシート（Chaoli）"))
    return parts


def parts_without_shape():
    """形を作っていない部品。重心の計算のために、だいたいの位置を入れる。"""
    parts = []
    parts.append(fixed_part("メイン基板の部品", "基板", None, BOARD_PARTS_G,
                            "仮（マイコン・ジャイロ・ドライバ・昇圧・壁センサなど）", (CENTER_X, 4.0, 13.6)))
    parts.append(fixed_part(f"ねじ M1.4 × {SCREW_COUNT}", "フレーム", None, SCREW_G * SCREW_COUNT,
                            f"仮（1 本 {SCREW_G}g）", (CENTER_X, 4.0, 7.0)))
    parts.append(fixed_part("線", "基板", None, WIRES_G, "仮", (CENTER_X, 10.0, 12.0)))
    parts.append(fixed_part("両面テープ・スカートの袋など", "フレーム", None, OTHERS_G, "仮", (CENTER_X, 8.0, 6.0)))
    return parts


def sensor_parts():
    """壁センサ（LED 4・受光 4）と ToF。位置と形は ../mk4_board/main_board.py で決めている。
    壁センサの 8 個は、表が長くならないように、1 つの部品にまとめる"""
    wall_sensors = None
    tof = None
    for name, shape, _beam in main_board.sensor_parts():
        if name == "ToF":
            tof = shape
            continue
        if wall_sensors is None:
            wall_sensors = shape
        else:
            wall_sensors = wall_sensors.union(shape)
    parts = []
    parts.append(fixed_part("壁センサ（LED 4・受光 4）", "センサ", wall_sensors, SENSORS_G, "データシート・仮"))
    parts.append(fixed_part("ToF の基板", "センサ", tof, TOF_G, "仮（小さな基板と線）"))
    return parts


def all_parts():
    """機体の部品を全部集める。"""
    parts = frame_and_board_parts()
    parts = parts + sensor_parts()
    parts = parts + drive_parts_both_sides()
    parts = parts + fan_parts()
    parts = parts + parts_without_shape()
    return parts


# ---- 重さと重心 ----------------------------------------------------------------


def part_center(part):
    """部品の重心の位置 (x, y, z)。形があれば形の重心（中身が詰まっているとして）、なければ point。"""
    if part["shape"] is None:
        return part["point"]
    center = cq.Shape.centerOfMass(part["shape"].val())
    return (center.x, center.y, center.z)


def print_weight_table(parts):
    """部品ごとの重さの表と、出し方ごとの小計・合計を出す。"""
    print("重さの見積もり")
    print(f"  {'部品':<28}{'重さ':>7}   出し方")
    total_g = 0.0
    cad_g = 0.0
    for part in parts:
        print(f"  {part['name']:<28}{part['weight']:>6.2f}g   {part['how']}")
        total_g = total_g + part["weight"]
        if part["how"].startswith("仮"):
            continue
        cad_g = cad_g + part["weight"]
    print(f"  CAD・CAD仮・データシートの合計 {cad_g:.2f}g、仮の値の合計 {total_g - cad_g:.2f}g")
    print(f"  合計 {total_g:.2f}g（目標 {TARGET_G:.0f}g との差 {total_g - TARGET_G:+.2f}g）")
    return total_g


def print_group_weights(parts):
    """なかまごとの重さ（どこが重いかを見るため）。"""
    print("なかまごとの重さ")
    for group in COLORS:
        group_g = 0.0
        for part in parts:
            if part["group"] == group:
                group_g = group_g + part["weight"]
        print(f"  {group}：{group_g:.2f}g")


def center_of_gravity(parts):
    """機体全体の重心 (x, y, z)。部品ごとの（重さ × 位置）を足して、重さの合計で割る。"""
    total_g = 0.0
    sum_x = 0.0
    sum_y = 0.0
    sum_z = 0.0
    for part in parts:
        x, y, z = part_center(part)
        total_g = total_g + part["weight"]
        sum_x = sum_x + part["weight"] * x
        sum_y = sum_y + part["weight"] * y
        sum_z = sum_z + part["weight"] * z
    return (sum_x / total_g, sum_y / total_g, sum_z / total_g)


def print_center_of_gravity(cog):
    x, y, z = cog
    print("重心（床から）")
    print(f"  x {x:.2f}（中心線 {CENTER_X} から {x - CENTER_X:+.2f}mm）")
    print(f"  y {y:.2f}（タイヤの軸 {AXLE_Y} から {y - AXLE_Y:+.2f}mm。＋は後ろ）")
    print(f"  z {z:.2f}mm")


# ---- ぶつかりの確かめ ----------------------------------------------------------


def boxes_touch(shape_a, shape_b):
    """2 つの形を囲む箱が重なるか（重ならなければ、形もぶつからないので、重い計算を飛ばせる）。"""
    a = shape_a.val().BoundingBox()
    b = shape_b.val().BoundingBox()
    if a.xmax < b.xmin or b.xmax < a.xmin:
        return False
    if a.ymax < b.ymin or b.ymax < a.ymin:
        return False
    if a.zmax < b.zmin or b.zmax < a.zmin:
        return False
    return True


def overlap_volume(shape_a, shape_b):
    """2 つの形の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = shape_a.intersect(shape_b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def expected_reason(name_a, name_b):
    """わざと重ねてある組なら、そのわけを返す。そうでなければ空の文字を返す。"""
    for first, second, reason in EXPECTED_OVERLAPS:
        if name_a == first and name_b == second:
            return reason
        if name_a == second and name_b == first:
            return reason
    return ""


def check_overlaps(parts):
    """形のある部品を 2 つずつ全部の組で調べ、重なっている組を出す。"""
    print(f"ぶつかりの確かめ（重なった体積が {OVERLAP_IGNORE_MM3}mm³ より大きい組）")
    found = 0
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            a = parts[i]
            b = parts[j]
            if a["shape"] is None or b["shape"] is None:
                continue
            if not boxes_touch(a["shape"], b["shape"]):
                continue
            volume = overlap_volume(a["shape"], b["shape"])
            if volume <= OVERLAP_IGNORE_MM3:
                continue
            reason = expected_reason(a["name"], b["name"])
            if reason != "":
                print(f"  {a['name']} と {b['name']}：{volume:.3f}mm³（わざと：{reason}）")
                continue
            print(f"  {a['name']} と {b['name']}：{volume:.3f}mm³")
            found = found + 1
    if found == 0:
        print("  わざと重ねた所のほかは、なし")


def check_beams(parts):
    """壁センサと ToF の光（見る範囲）の円すいが、ほかの部品に当たらないかを出す。
    円すいは ../mk4_board/main_board.py の sensor_parts() で作る（長さ 40mm、LED の明るさ半分の広がり ±9°）"""
    print("光の通り道の確かめ（光の円すいと重なった体積。なければよい）")
    sensors = main_board.sensor_parts()
    found = 0
    for name, _shape, beam in sensors:
        hits = []
        # 機体の部品（壁センサと ToF は、下で 1 つずつ確かめるので除く）
        for part in parts:
            if part["shape"] is None or part["group"] == "センサ":
                continue
            volume = overlap_volume(beam, part["shape"])
            if volume > OVERLAP_IGNORE_MM3:
                hits.append(f"{part['name']} {volume:.2f}mm³")
        # ほかの壁センサと ToF（自分は除く）
        for other_name, other_shape, _other_beam in sensors:
            if other_name == name:
                continue
            volume = overlap_volume(beam, other_shape)
            if volume > OVERLAP_IGNORE_MM3:
                hits.append(f"{other_name} {volume:.2f}mm³")
        if len(hits) > 0:
            print(f"  {name}：{'、'.join(hits)}")
            found = found + 1
    if found == 0:
        print("  どの光も、部品・基板・フレームに当たらない")


# ---- 出力 ----------------------------------------------------------------------


def export_step(parts):
    """形のある部品を、名前と色を付けて 1 つの STEP にまとめる（Fusion 360 で部品ごとに分かれて見える）。"""
    assembly = cq.Assembly()
    for part in parts:
        if part["shape"] is None:
            continue
        color = cq.Color(COLORS[part["group"]])
        assembly.add(part["shape"], name=part["name"], color=color)
    assembly.save(str(OUT / "assembly.step"))


def triangles_2d(shape, axis_h, axis_v):
    """形を細かい三角形に分け（tessellate）、2 つの座標（axis_h, axis_v。0=x・1=y・2=z）だけを取った三角形の一覧を返す。
    上から見るなら (x, y)、横から見るなら (y, z) を取る"""
    result = []
    for solid in shape.solids().vals():
        vertices, triangles = solid.tessellate(0.05, 0.3)
        for a, b, c in triangles:
            triangle = []
            for index in [a, b, c]:
                point = vertices[index].toTuple()
                triangle.append((point[axis_h], point[axis_v]))
            result.append(triangle)
    return result


def draw_view(ax, parts, axis_h, axis_v, depth_axis):
    """部品を、奥のものから順に塗って描く（手前の部品が、奥の部品の上に重なる）。
    depth_axis はこちらへ向かう座標（上から見るなら z、右から見るなら x）"""
    shaped = []
    for part in parts:
        if part["shape"] is not None:
            shaped.append(part)

    def nearest(part):
        """部品のいちばん手前の座標（並べる順に使う）。"""
        bounds = part["shape"].val().BoundingBox()
        if depth_axis == 0:
            return bounds.xmax
        return bounds.zmax

    shaped.sort(key=nearest)
    for part in shaped:
        color = COLORS[part["group"]]
        triangles = triangles_2d(part["shape"], axis_h, axis_v)
        ax.add_collection(PolyCollection(triangles, facecolors=color, edgecolors=color, linewidths=0.3))


def draw_preview(parts, cog):
    """左：上から見た図。右：右から見た図（前が左）。重心に印を付ける。"""
    fig, (ax_top, ax_side) = plt.subplots(1, 2, figsize=(13, 7.5), gridspec_kw={"width_ratios": [1, 1.35]})

    draw_view(ax_top, parts, 0, 1, 2)
    ax_top.plot(cog[0], cog[1], marker="+", markersize=18, markeredgewidth=2.5, color="#ffd400")
    ax_top.set_xlim(-10, 37)
    ax_top.set_ylim(40, -30)   # 前（-y）を上にする
    ax_top.set_title("上から見た図（前が上）")
    ax_top.set_xlabel("x [mm]（＋が右）")
    ax_top.set_ylabel("y [mm]（−が前）")

    draw_view(ax_side, parts, 1, 2, 0)
    ax_side.axhline(0.0, color="#555555", linewidth=1)   # 床
    ax_side.plot(cog[1], cog[2], marker="+", markersize=18, markeredgewidth=2.5, color="#ffd400")
    ax_side.set_xlim(-30, 40)
    ax_side.set_ylim(-2, 24)
    ax_side.set_title("右から見た図（前が左）")
    ax_side.set_xlabel("y [mm]（−が前）")
    ax_side.set_ylabel("z [mm]（床から）")

    for ax in [ax_top, ax_side]:
        ax.set_aspect("equal")
        ax.grid(True, linewidth=0.3)

    # 色の説明
    handles = []
    for group, color in COLORS.items():
        handles.append(plt.Rectangle((0, 0), 1, 1, color=color, label=group))
    handles.append(plt.Line2D([], [], marker="+", markersize=12, markeredgewidth=2.5, color="#ffd400",
                              linestyle="none", label="重心"))
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), frameon=False)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(OUT / "preview.png", dpi=130)


if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    parts = all_parts()
    total_g = print_weight_table(parts)
    print_group_weights(parts)
    cog = center_of_gravity(parts)
    print_center_of_gravity(cog)
    check_overlaps(parts)
    check_beams(parts)
    export_step(parts)
    draw_preview(parts, cog)
    print(f"出力: {OUT}")
