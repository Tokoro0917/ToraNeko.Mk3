"""Mk4 の OPV 基板はんだ付け治具を生成する。

OPV 基板（OPV322 だけを載せた小さな基板。3.6 × 3.6 × 1.6mm）を、メイン基板の上の面に直角に立てて
はんだ付けするときに、2 枚の OPV 基板を、決めた位置・向き（横の壁へ、前へ 20°）にまっすぐ立てておく治具。
OPV322 は光の広がりが ±3° と細いので、OPV 基板が傾くと、そのまま光の向きがずれる。

使い方:  python3 opv_solder_jig.py   （cadquery・shapely・matplotlib が必要）
出力:    同じディレクトリに
         opv_solder_jig.stl  … 印刷用（光造形。上の面を下にして置く）
         opv_solder_jig.step … Fusion 360 で、メイン基板の STEP と重ねて見る（同じ座標。z は床からの高さ）
         preview.png         … 上から見た図と、OPV 基板のまわりの断面
         ターミナルには、メイン基板・OPV 基板・ほかのセンサとのぶつかりと、OPV 基板を上から入れる道を確かめた結果を出す

【座標】メイン基板（../../mk4_board/main_board.py）と同じ。+x が機体の右、+y が後ろ（前は -y）、z は床からの高さ。

【治具の留め方】エンコーダの治具と同じく、ねじは使わない。メイン基板の形で位置を決める。
  - 下へ出た丸い凸（ボス）を、ファンのモーターを通す穴（φ6.8）に入れる → 左右（x）の位置が決まる
  - 前の 2 つの「当て」を、メイン基板の前の端（y −24 の真っすぐな縁。左と右の 2 か所）に、うしろへ押し当てる
    → 前後（y）の位置と、上から見た向きが決まる（2 か所が約 22mm 離れているので、向きがずれにくい）
  - ボスは穴より 0.1mm 細い。前後は当てで決めるので、ボスは穴に当たらない（2 つで同じ向きを決めようとして、こじれないように）
【OPV 基板の持ち方】
  - 治具には、OPV 基板（OPV322 を付けたまま）を上から差しこむ穴がある。穴の形は、上から見た OPV 基板と OPV322 の形（すき間 0.05mm）
  - OPV 基板の左右の端（幅 3.6mm の両端の 0.5mm）を、上から下まで溝で持つ → 傾かない
  - 溝の下の端は、メイン基板の上の面から 0.3mm 上（メイン基板に当てない）。OPV 基板はメイン基板の上の面まで下ろす
  - OPV 基板のうしろの面（壁と反対の側）の下は、こてを入れるために、メイン基板の上の面から 3mm の高さまであけてある
"""
import math
from pathlib import Path
import sys

import cadquery as cq
import matplotlib
matplotlib.use("Agg")   # 画面を出さずに、画像のファイルだけ作る
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
from shapely.geometry import LineString
from shapely.geometry import Polygon as ShapelyPolygon

OUT = Path(__file__).resolve().parent
sys.path.append(str(OUT.parent.parent / "mk4_board"))
import main_board   # メイン基板の形と、OPV 基板の位置・大きさを、同じ値で使う

# ---- 調整用パラメータ ------------------------------------------------------
SLOT_C = 0.05            # OPV 基板・OPV322 と、差しこむ穴のすき間（片側）。きつい・ゆるいときに変える
GROOVE_DEPTH = 0.5       # OPV 基板の左右の端を持つ溝の深さ（OPV 基板の面にかかる幅）。つば（φ2.34）にかからないこと
WALL_T = 0.8             # OPV 基板のまわりの壁の厚さ
HOLDER_LOW = 0.3         # 溝の下の端の高さ（メイン基板の上の面から）
SOLDER_OPEN_H = 3.0      # OPV 基板の前とうしろの面の下を、ここまであける（こてを入れる。前は OPV322 のレンズの逃げ）
TOP_H = 8.0              # 治具の上の面の高さ（メイン基板の上の面から）
BAR_T = 2.0              # 上の板の厚さ
BAR_W = 3.0              # ボスから前へのびる腕の幅
BOSS_C = 0.1             # ボスと、ファンのモーターを通す穴のすき間（半径で）
BOSS_DEPTH = 0.7         # ボスを穴に入れる深さ（メイン基板の厚さ 0.8 より少し浅く。下へ出ない）
COLLAR_R = 4.5           # ボスの上の肩（メイン基板の上の面に乗る輪）の半径
STOP_DEPTH = 2.0         # 前の当ての、前後の厚さ
STOP_END_TRIM = 0.4      # 当てを、前の端の真っすぐな所の両端から、これだけ内側で止める（角の丸みにかけない）
CROSS_REAR_Y = -21.0     # 前の当てどうしをつなぐ板の、うしろの縁の y

# ---- メイン基板から持ってくる値 ------------------------------------------------
BOARD_TOP_Z = main_board.BOARD_BOTTOM_Z + main_board.BOARD_T   # メイン基板の上の面（床から）
FRONT_Y = main_board.FRONT_Y                                   # メイン基板の前の端
FAN_X = main_board.FAN_X
FAN_Y = main_board.FAN_Y
FAN_HOLE_R = main_board.FAN_HOLE_D / 2
OPV_BOARD_W, OPV_BOARD_H, OPV_BOARD_T = main_board.OPV_BOARD
OPV_FRONT = main_board.OPV_LENS_L + main_board.OPV_FLANGE_T   # レンズの先から、OPV 基板の前の面まで
OPV_BACK = OPV_FRONT + OPV_BOARD_T                             # レンズの先から、OPV 基板のうしろの面まで
OPV_END = OPV_FRONT + main_board.OPV_BODY_L                    # レンズの先から、本体のうしろの端まで


def side_sensors():
    """横の壁を見る 2 つ（OPV322）の、レンズの先の点と向きの一覧。"""
    sensors = []
    for index in range(len(main_board.WALL_SENSORS)):
        if main_board.is_side_sensor(index):
            x, y, angle_deg, name = main_board.WALL_SENSORS[index]
            sensors.append((x, y, angle_deg, name))
    return sensors


def to_board_xy(tip_x, tip_y, angle_deg, across, back):
    """OPV322 の向きに合わせた座標（across：光軸に直角の横、back：レンズの先からうしろへ）を、メイン基板の x, y にする。
    main_board.opv_shape() と同じく、前（-y）を向いた形を angle_deg だけ回す（上から見て左回りがプラス）"""
    angle_rad = math.radians(angle_deg)
    turned_x = across * math.cos(angle_rad) - back * math.sin(angle_rad)
    turned_y = across * math.sin(angle_rad) + back * math.cos(angle_rad)
    return tip_x + turned_x, tip_y + turned_y


def local_rect(tip_x, tip_y, angle_deg, across_half, back0, back1):
    """OPV322 の向きの座標で、横 ±across_half・うしろ back0〜back1 の長方形の、4 つの角（メイン基板の x, y）。"""
    corners = [(-across_half, back0), (across_half, back0), (across_half, back1), (-across_half, back1)]
    points = []
    for across, back in corners:
        points.append(to_board_xy(tip_x, tip_y, angle_deg, across, back))
    return points


def prism(points, z0, z1):
    """上から見た多角形を、高さ z0〜z1 の柱にする。"""
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(points).close().extrude(z1 - z0)


def slot_cut(tip_x, tip_y, angle_deg):
    """OPV 基板を上から差しこむ穴（上から下まで抜ける）。上から見た OPV 基板・つば・レンズ・うしろへ出る本体の形に、すき間を足したもの。"""
    z0 = BOARD_TOP_Z - 1.0
    z1 = BOARD_TOP_Z + TOP_H + 1.0
    board = local_rect(tip_x, tip_y, angle_deg, OPV_BOARD_W / 2 + SLOT_C, OPV_FRONT - SLOT_C, OPV_BACK + SLOT_C)
    front = local_rect(tip_x, tip_y, angle_deg, main_board.OPV_FLANGE_D / 2 + SLOT_C, -0.2, OPV_FRONT)
    back = local_rect(tip_x, tip_y, angle_deg, main_board.OPV_BODY_D / 2 + SLOT_C, OPV_BACK, OPV_END + 0.2)
    return prism(board, z0, z1).union(prism(front, z0, z1)).union(prism(back, z0, z1))


def holder(tip_x, tip_y, angle_deg):
    """OPV 基板 1 枚を持つ所：OPV 基板のまわりの箱から、下の前とうしろをあけたもの（左右の溝の所だけが下まで残る）。"""
    outer_half = OPV_BOARD_W / 2 + WALL_T
    back0 = OPV_FRONT - WALL_T
    back1 = OPV_BACK + WALL_T
    block = prism(local_rect(tip_x, tip_y, angle_deg, outer_half, back0, back1),
                  BOARD_TOP_Z + HOLDER_LOW, BOARD_TOP_Z + TOP_H)
    # 下の前とうしろをあける：OPV 基板の左右の端の GROOVE_DEPTH より内側を、前からうしろまで、SOLDER_OPEN_H の高さまで抜く
    open_half = OPV_BOARD_W / 2 - GROOVE_DEPTH
    opening = prism(local_rect(tip_x, tip_y, angle_deg, open_half, back0 - 0.2, back1 + 0.2),
                    BOARD_TOP_Z + HOLDER_LOW - 0.1, BOARD_TOP_Z + SOLDER_OPEN_H)
    return block.cut(opening)


def front_edge_segments(shape):
    """メイン基板の前の端（y = FRONT_Y）の、真っすぐな所の x の範囲の一覧（えぐりで左右に分かれる）。"""
    line = LineString([(-50, FRONT_Y + 0.001), (80, FRONT_Y + 0.001)])
    common = shape.intersection(line)
    pieces = []
    if common.geom_type == "LineString":
        pieces.append(common)
    else:
        for piece in common.geoms:
            pieces.append(piece)
    segments = []
    for piece in pieces:
        xs = [point[0] for point in piece.coords]
        segments.append((min(xs), max(xs)))
    segments.sort()
    return segments


def stops(segments):
    """前の当て（メイン基板の前の端に、前からうしろへ押し当てる所）。前の端の真っすぐな所ごとに 1 つ。
    当てる面は y = FRONT_Y。メイン基板の上の面から下の面まで、縁の厚さ全部に当たる"""
    result = None
    for x0, x1 in segments:
        points = [(x0 + STOP_END_TRIM, FRONT_Y - STOP_DEPTH), (x1 - STOP_END_TRIM, FRONT_Y - STOP_DEPTH),
                  (x1 - STOP_END_TRIM, FRONT_Y), (x0 + STOP_END_TRIM, FRONT_Y)]
        block = prism(points, main_board.BOARD_BOTTOM_Z, BOARD_TOP_Z + TOP_H)
        if result is None:
            result = block
        else:
            result = result.union(block)
    return result


def boss_and_collar():
    """ファンのモーターを通す穴に入れるボスと、その上の肩（メイン基板の上の面に乗る）。"""
    boss = cq.Workplane("XY", origin=(FAN_X, FAN_Y, BOARD_TOP_Z - BOSS_DEPTH)).circle(FAN_HOLE_R - BOSS_C).extrude(BOSS_DEPTH)
    collar = cq.Workplane("XY", origin=(FAN_X, FAN_Y, BOARD_TOP_Z)).circle(COLLAR_R).extrude(TOP_H)
    return boss.union(collar)


def top_plates(segments):
    """上の板：ボスから前へのびる腕と、前の当てどうしをつなぐ板（どちらもメイン基板の上の面から TOP_H − BAR_T 〜 TOP_H）。"""
    z0 = BOARD_TOP_Z + TOP_H - BAR_T
    z1 = BOARD_TOP_Z + TOP_H
    arm = prism([(FAN_X - BAR_W / 2, FAN_Y), (FAN_X + BAR_W / 2, FAN_Y),
                 (FAN_X + BAR_W / 2, CROSS_REAR_Y), (FAN_X - BAR_W / 2, CROSS_REAR_Y)], z0, z1)
    left_x = segments[0][0] + STOP_END_TRIM
    right_x = segments[-1][1] - STOP_END_TRIM
    cross = prism([(left_x, FRONT_Y - STOP_DEPTH), (right_x, FRONT_Y - STOP_DEPTH),
                   (right_x, CROSS_REAR_Y), (left_x, CROSS_REAR_Y)], z0, z1)
    return arm.union(cross)


def build_jig(shape):
    """治具の全体：ボスと肩 ＋ 上の板 ＋ 前の当て ＋ OPV 基板を持つ所 − 差しこむ穴。"""
    segments = front_edge_segments(shape)
    jig = boss_and_collar().union(top_plates(segments)).union(stops(segments))
    for tip_x, tip_y, angle_deg, _name in side_sensors():
        jig = jig.union(holder(tip_x, tip_y, angle_deg))
    for tip_x, tip_y, angle_deg, _name in side_sensors():
        jig = jig.cut(slot_cut(tip_x, tip_y, angle_deg))
    return jig, segments


def overlap_volume(a, b):
    """2 つの形の重なった体積 [mm³]。0 ならぶつかっていない。"""
    common = a.intersect(b)
    if len(common.vals()) == 0:
        return 0.0
    return common.val().Volume()


def check(jig, board):
    """メイン基板・OPV 基板・ほかのセンサとのぶつかりと、OPV 基板を上から入れる道を確かめる。"""
    print("ぶつかりの確かめ（重なった体積。0 ならよい）")
    print(f"  治具 と メイン基板：{overlap_volume(jig, board):.3f}mm³")
    for name, shape, _beam in main_board.sensor_parts():
        print(f"  治具 と {name}：{overlap_volume(jig, shape):.3f}mm³")
    print("OPV 基板を上から差しこむ道（付けた位置から上へ動かしたときの、治具との重なり。0 ならよい）")
    for tip_x, tip_y, angle_deg, name in side_sensors():
        worst = 0.0
        for lift_mm in [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]:
            moved = main_board.opv_shape(tip_x, tip_y, angle_deg).translate((0, 0, lift_mm))
            worst = max(worst, overlap_volume(jig, moved))
        print(f"  {name}：いちばん大きい重なり {worst:.3f}mm³")
    print(f"ボスと穴のすき間（半径で）：{BOSS_C}mm。前の当ては、前の端の x {', '.join(f'{x0 + STOP_END_TRIM:.2f}〜{x1 - STOP_END_TRIM:.2f}' for x0, x1 in front_edge_segments_cache)}")


def cut_faces(solid, origin, normal):
    """solid を、origin を通り normal に直角な面で切った切り口の面の一覧。
    うすい板（厚さ 0.02mm）と重ねて、その板の normal の向きの面だけを取り出す"""
    plane = cq.Plane(origin=origin, normal=normal)
    slab = cq.Workplane(plane).rect(200, 200).extrude(0.02)
    common = solid.intersect(slab)
    faces = []
    for face in common.faces().vals():
        face_normal = face.normalAt()
        if face_normal.dot(cq.Vector(normal)) > 0.99:
            faces.append(face)
    return faces


def face_outline(face):
    """面の外の輪郭を、点の並びにする。"""
    points = []
    for point in face.outerWire().positions([i / 400 for i in range(400)]):
        points.append(point)
    return points


def draw_preview(jig, shape, segments):
    """上から見た図（左）と、左の OPV 基板を光軸に沿って切った断面（右）。"""
    fig, (ax_top, ax_cut) = plt.subplots(1, 2, figsize=(11, 6), dpi=150, gridspec_kw={"width_ratios": [1.3, 1]})
    # 上から見た図
    ax_top.add_patch(Polygon(list(shape.exterior.coords), closed=True, facecolor="#f4f4f0", edgecolor="black", linewidth=0.8))
    ax_top.add_patch(Circle((FAN_X, FAN_Y), FAN_HOLE_R, facecolor="white", edgecolor="black", linewidth=0.6))
    for face in cut_faces(jig, (0, 0, BOARD_TOP_Z + TOP_H - 0.5), (0, 0, 1)):   # 上の板の高さで切った形
        outline = [(point.x, point.y) for point in face_outline(face)]
        ax_top.add_patch(Polygon(outline, closed=True, facecolor="#7aa6d8", edgecolor="#2d5f9a", linewidth=0.6, alpha=0.75))
    for face in cut_faces(jig, (0, 0, BOARD_TOP_Z + 1.0), (0, 0, 1)):   # OPV 基板の下のほうで切った形（溝の所）
        outline = [(point.x, point.y) for point in face_outline(face)]
        ax_top.add_patch(Polygon(outline, closed=True, facecolor="#2d5f9a", edgecolor="#1b3d66", linewidth=0.5))
    for tip_x, tip_y, angle_deg, _name in side_sensors():
        footprint = main_board.opv_footprint(tip_x, tip_y, angle_deg)
        ax_top.add_patch(Polygon(list(footprint.exterior.coords), closed=True, facecolor="#ffd6e7", edgecolor="#b0306a", linewidth=0.6))
        dir_x, dir_y = main_board.light_direction(angle_deg)
        ax_top.plot([tip_x, tip_x + 12 * dir_x], [tip_y, tip_y + 12 * dir_y], color="#ff6a3d", linewidth=0.8)
        # こてを入れる向き（OPV 基板のうしろの面の側）
        back_x, back_y = to_board_xy(tip_x, tip_y, angle_deg, 0, OPV_BACK + 4)
        ax_top.annotate("こて", xy=to_board_xy(tip_x, tip_y, angle_deg, 0, OPV_BACK), xytext=(back_x, back_y),
                        fontsize=7, ha="center", arrowprops={"arrowstyle": "->", "color": "#444444", "linewidth": 0.6})
    ax_top.set_xlim(-8, 35)
    ax_top.set_ylim(0, -30)   # 前（-y）を上にする
    ax_top.set_aspect("equal")
    ax_top.set_title("上から見た図（前が上）", fontsize=9)
    ax_top.set_xlabel("x [mm]")
    ax_top.set_ylabel("y [mm]（- が前）")
    # 断面：左の OPV 基板の光軸に沿って切る（横は「レンズの先からうしろへの距離」、縦はメイン基板の上の面からの高さ）
    tip_x, tip_y, angle_deg, _name = side_sensors()[0]
    dir_x, dir_y = main_board.light_direction(angle_deg)
    normal = (-dir_y, dir_x, 0)   # 光軸と上の向きの両方に直角（切る面の向き）
    origin = (tip_x, tip_y, 0)
    solids = [(cq.Workplane("XY").add(main_board.board_solid().val()), "#cfd8c8"), (jig, "#7aa6d8"),
              (main_board.opv_shape(tip_x, tip_y, angle_deg), "#ffd6e7")]
    for solid, color in solids:
        for face in cut_faces(solid, origin, normal):
            outline = []
            for point in face_outline(face):
                back = (point.x - tip_x) * (-dir_x) + (point.y - tip_y) * (-dir_y)
                outline.append((back, point.z - BOARD_TOP_Z))
            ax_cut.add_patch(Polygon(outline, closed=True, facecolor=color, edgecolor="#333333", linewidth=0.5))
    # 溝の所（OPV 基板の左右の端から 0.25mm 内側）で切った断面も、点線で重ねる
    groove_across = OPV_BOARD_W / 2 - GROOVE_DEPTH / 2
    groove_origin = (tip_x + groove_across * normal[0], tip_y + groove_across * normal[1], 0)
    for face in cut_faces(jig, groove_origin, normal):
        outline = []
        for point in face_outline(face):
            back = (point.x - tip_x) * (-dir_x) + (point.y - tip_y) * (-dir_y)
            outline.append((back, point.z - BOARD_TOP_Z))
        ax_cut.add_patch(Polygon(outline, closed=True, fill=False, edgecolor="#1b3d66", linewidth=0.8, linestyle=":"))
    ax_cut.set_xlim(-6, 10)
    ax_cut.set_ylim(-2, TOP_H + 1)
    ax_cut.set_aspect("equal")
    ax_cut.set_title("左の OPV 基板を光軸で切った断面\n（左が壁の側。高さはメイン基板の上の面から）", fontsize=9)
    ax_cut.set_xlabel("レンズの先からうしろへ [mm]")
    ax_cut.set_ylabel("高さ [mm]")
    note = ("白：メイン基板　桃：OPV 基板（OPV322 付き）　薄い青：治具（上の板の高さで切った形）　濃い青：治具（OPV 基板の下のほうの高さ 1mm で切った形）\n"
            "断面：灰緑＝メイン基板、桃＝OPV 基板と OPV322、薄い青＝治具（光軸で切った所）、点線＝治具（溝の所で切った形。OPV 基板の左右の端をここで持つ）")
    fig.text(0.5, 0.01, note, ha="center", fontsize=7)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(OUT / "preview.png")


front_edge_segments_cache = []

if __name__ == "__main__":
    plt.rcParams["font.family"] = ["IPAGothic"]   # 日本語の字が出るフォント
    board = main_board.board_solid()
    shape = main_board.board_shape(board)
    jig, segments = build_jig(shape)
    front_edge_segments_cache.extend(segments)
    cq.exporters.export(jig, str(OUT / "opv_solder_jig.step"))
    cq.exporters.export(jig, str(OUT / "opv_solder_jig.stl"), tolerance=0.01, angularTolerance=0.1)
    check(jig, board)
    volume_mm3 = jig.val().Volume()
    print(f"治具の体積 {volume_mm3:.0f}mm³（光造形の樹脂 1.15g/cm³ で 約 {volume_mm3 / 1000 * 1.15:.2f}g）")
    draw_preview(jig, shape, segments)
    print(f"出力: {OUT}")
