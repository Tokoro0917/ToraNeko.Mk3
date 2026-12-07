#!/usr/bin/env python3
"""
camera_track.py
上から撮った動画から、機体の電池の上に貼ったマーカー（tools/camera_marker.svg）を探して、
機体の本当の位置と向き（軌跡）を出す。新しい機体のメモ（docs/next-machine.md）の「5.」の検証 C1 用。

準備（PC に 1 回だけ）:
    python -m pip install opencv-python numpy

使い方（software/main-controller/ で。Windows なら python3 を python に）:
  1. 合わせ（カメラの写真の点 → 迷路の mm の変換を作る）
       python3 tools/camera_track.py calib 動画/calib_*.mp4
     ・calib_*.mp4 は「calib_ で始まる動画ぜんぶ」（Windows でも使えるように、このプログラムの中で探す）
     ・動画の名前は calib_X_Y（X・Y は機体を置いた区画。撮る範囲の左下の区画を 0_0 にしてよい。Y が増える向きが北）
     ・それぞれの動画は「区画のまん中に置いた機体が、止まっている → その場で 180° 回る（モード2 No.3）→ 止まっている」
     ・1 つめの動画と同じフォルダに camera_calib.json ができる
  2. 走りを撮った動画から軌跡を出す
       python3 tools/camera_track.py track 動画/run1.mp4
     ・動画と同じフォルダの camera_calib.json を使う
     ・run1_track.csv（コマごとの 時刻・位置・向き）と run1_track.png（上から見た軌跡の図）ができる

オプション（どちらにも付けられる）:
    --fps 240     動画のフレームレートを決める（スマホのスローは、ファイルに 30 と書かれていることがある）
    --thresh 150  白い丸とみなす明るさ（0〜255）。丸が見つからないときは下げ、ほかの物を拾うときは上げる

■ 座標と向き
  x は東（右）、y は北（上）へ [mm]。区画 (X, Y) のまん中は (X × 90 + 45, Y × 90 + 45)。
  向きは北が 0°、左回りが +（走行ログの angle と同じ回り方）。

■ しくみ
  ・マーカーの見つけ方：明るい所（白い丸）を取り出し、丸く、大きさの比と間の距離がマーカーに合う 2 つの組を選ぶ。
    大きいほうが前。2 つの丸の中点がマーカーのまん中
  ・視差（マーカーが床から約 19mm 高いので、カメラの真下から離れるほど外へずれて写る）は、
    合わせのときに機体そのもの（マーカーの高さ）で変換を作るので入らない
  ・回る中心（車軸のまん中）は、その場で 180° 回る前と後のマーカーのまん中の、ちょうど真ん中。
    マーカーが回る中心からどれだけずれて貼ってあるかも、合わせのときに求めて、走りのときに引く
  ・カメラを動かしたり、ズーム・撮るモード（ふつう／スロー）を変えたりしたら、合わせをやり直す
"""
import glob
import json
import math
import os
import re
import sys

try:
    import cv2
    import numpy
except ImportError:
    print("OpenCV が入っていません。先に  python -m pip install opencv-python numpy  を実行してください。", file=sys.stderr)
    sys.exit(1)

CELL_MM = 90.0                     # 1 区画の大きさ [mm]

# マーカーの形（camera_marker.svg と合わせる）
FRONT_DOT_MM = 6.5                 # 前の丸の直径 [mm]
REAR_DOT_MM = 4.5                  # 後ろの丸の直径 [mm]
DOT_SPACING_MM = 15.0              # 2 つの丸の中心の間 [mm]

# 丸とみなす明るい所の大きさ [画素の数]。小さすぎる点（ノイズ）と、大きすぎる所（壁など）を外す
MIN_DOT_AREA_PX = 6
MAX_DOT_AREA_PX = 4000

DEFAULT_THRESH = 150               # 白い丸とみなす明るさ（0〜255）
CALIB_ANGLE_RANGE_DEG = 20.0       # 合わせのとき、「回る前」「回った後」とみなす向きの幅 [deg]


# ---------------------------------------------------------------------------
# マーカーを探す
# ---------------------------------------------------------------------------

def find_bright_dots(gray, thresh):
    """明るい所のかたまりのうち、丸に近いものを [(x, y, 面積), ...] で返す（x, y は画素）"""
    _, bright = cv2.threshold(gray, thresh, 255, cv2.THRESH_BINARY)
    count, _labels, stats, centroids = cv2.connectedComponentsWithStats(bright)
    dots = []
    for i in range(1, count):          # 0 番は暗い所（背景）なので飛ばす
        area = stats[i, cv2.CC_STAT_AREA]
        width = stats[i, cv2.CC_STAT_WIDTH]
        height = stats[i, cv2.CC_STAT_HEIGHT]
        if area < MIN_DOT_AREA_PX or area > MAX_DOT_AREA_PX:
            continue
        # 細長いもの（壁の縁など）を外す。走っていると丸が少し伸びるので、3 倍までは許す
        long_side = max(width, height)
        short_side = min(width, height)
        if long_side > short_side * 3:
            continue
        # 囲む四角の中がすかすかなもの（線や枠）を外す。丸は四角の約 8 割を占める
        if area < width * height * 0.45:
            continue
        dots.append((centroids[i][0], centroids[i][1], area))
    return dots


def pair_score(big, small, gray, thresh):
    """2 つの丸（大・小）がマーカーの組らしいほど小さい数を返す。組でなければ None"""
    area_ratio = big[2] / small[2]
    expected_area_ratio = (FRONT_DOT_MM / REAR_DOT_MM) ** 2
    if area_ratio < expected_area_ratio * 0.6 or area_ratio > expected_area_ratio * 2.0:
        return None
    # 間の距離を、大きい丸の直径でくらべる（カメラの高さによらずに比べられる）
    big_diameter_px = 2.0 * math.sqrt(big[2] / math.pi)
    spacing_px = math.hypot(big[0] - small[0], big[1] - small[1])
    spacing_ratio = spacing_px / big_diameter_px
    expected_spacing_ratio = DOT_SPACING_MM / FRONT_DOT_MM
    if spacing_ratio < expected_spacing_ratio * 0.75 or spacing_ratio > expected_spacing_ratio * 1.4:
        return None
    # 2 つの丸のまん中は、マーカーの黒い所のはず
    middle_x = int(round((big[0] + small[0]) / 2.0))
    middle_y = int(round((big[1] + small[1]) / 2.0))
    if gray[middle_y, middle_x] >= thresh:
        return None
    score = abs(math.log(area_ratio / expected_area_ratio)) + abs(math.log(spacing_ratio / expected_spacing_ratio))
    return score


def find_marker(frame, thresh):
    """1 コマの写真からマーカーを探す。見つかれば (前の丸の x, y, 後ろの丸の x, y)［画素］、なければ None"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    dots = find_bright_dots(gray, thresh)
    if len(dots) > 300:
        return None                    # 明るい所が多すぎる（しきい値が低すぎる）
    best = None
    best_score = None
    for big in dots:
        for small in dots:
            if big[2] <= small[2]:
                continue               # big のほうが大きい組だけを見る
            score = pair_score(big, small, gray, thresh)
            if score is None:
                continue
            if best_score is None or score < best_score:
                best_score = score
                best = (big[0], big[1], small[0], small[1])
    return best


def read_video_markers(path, thresh, fps_override):
    """動画の全部のコマでマーカーを探す。([(コマの番号, 前x, 前y, 後x, 後y), ...], フレームレート, 1 コマめの写真) を返す"""
    video = cv2.VideoCapture(path)
    if not video.isOpened():
        print(f"動画が開けません: {path}", file=sys.stderr)
        sys.exit(1)
    fps = video.get(cv2.CAP_PROP_FPS)
    if fps_override is not None:
        fps = fps_override
    found = []
    first_frame = None
    frame_index = 0
    while True:
        ok, frame = video.read()
        if not ok:
            break
        if first_frame is None:
            first_frame = frame.copy()
        marker = find_marker(frame, thresh)
        if marker is not None:
            found.append((frame_index, marker[0], marker[1], marker[2], marker[3]))
        frame_index += 1
    video.release()
    print(f"{os.path.basename(path)}: {frame_index} コマ中 {len(found)} コマでマーカーが見つかった（{fps:.1f}fps）")
    return found, fps, first_frame


def save_check_image(path, frame, markers):
    """1 コマめの写真に、見つけたマーカーの位置（前は赤、後ろは青）を描いて保存する。うまく見つけているかを目で確かめる用"""
    if frame is None:
        return
    image = frame.copy()
    for item in markers:
        cv2.circle(image, (int(item[1]), int(item[2])), 2, (0, 0, 255), -1)
        cv2.circle(image, (int(item[3]), int(item[4])), 2, (255, 0, 0), -1)
    cv2.imwrite(path, image)
    print(f"  確かめ用の写真: {path}（赤＝前の丸、青＝後ろの丸の、見つけた位置をぜんぶ重ねたもの）")


# ---------------------------------------------------------------------------
# 写真の点 → 迷路の mm
# ---------------------------------------------------------------------------

def to_mm(homography, px_x, px_y):
    """写真の点（画素）を、変換（ホモグラフィ。3 × 3 の表）で迷路の mm に直す"""
    h = homography
    bottom = h[2][0] * px_x + h[2][1] * px_y + h[2][2]
    x_mm = (h[0][0] * px_x + h[0][1] * px_y + h[0][2]) / bottom
    y_mm = (h[1][0] * px_x + h[1][1] * px_y + h[1][2]) / bottom
    return x_mm, y_mm


def heading_deg(front_x, front_y, rear_x, rear_y):
    """後ろの丸から前の丸への向き [deg]。北（+y）が 0°、左回りが +（mm の座標で使う）"""
    return math.degrees(math.atan2(-(front_x - rear_x), front_y - rear_y))


def marker_in_mm(homography, item):
    """見つけたマーカー（画素）を mm に直し、(まん中の x, まん中の y, 向き[deg]) を返す"""
    front_x, front_y = to_mm(homography, item[1], item[2])
    rear_x, rear_y = to_mm(homography, item[3], item[4])
    center_x = (front_x + rear_x) / 2.0
    center_y = (front_y + rear_y) / 2.0
    return center_x, center_y, heading_deg(front_x, front_y, rear_x, rear_y)


def angle_difference_deg(a_deg, b_deg):
    """a − b を −180〜+180° にして返す"""
    diff = a_deg - b_deg
    while diff > 180.0:
        diff -= 360.0
    while diff < -180.0:
        diff += 360.0
    return diff


# ---------------------------------------------------------------------------
# 合わせ（calib）
# ---------------------------------------------------------------------------

def cell_from_name(path):
    """動画の名前 calib_X_Y から、区画 (X, Y) を読む"""
    name = os.path.basename(path)
    match = re.match(r"calib_(-?[0-9]+)_(-?[0-9]+)", name)
    if match is None:
        print(f"動画の名前が calib_X_Y の形ではありません: {name}", file=sys.stderr)
        sys.exit(1)
    return int(match.group(1)), int(match.group(2))


def median_of(values):
    """数の並びのまん中の値"""
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def median_marker(items):
    """マーカーの並びの、前の丸・後ろの丸それぞれの位置のまん中の値（1 つ 1 つのぶれや手の映りこみに強い）"""
    front_x = median_of([item[1] for item in items])
    front_y = median_of([item[2] for item in items])
    rear_x = median_of([item[3] for item in items])
    rear_y = median_of([item[4] for item in items])
    return (0, front_x, front_y, rear_x, rear_y)


def split_before_after(found):
    """その場で 180° 回る動画のマーカーを、「回る前」と「回った後」に分ける。
    向き（写真の上で）が、最初の向きに近いものが回る前、その反対に近いものが回った後。回っている途中のコマは使わない"""
    first = found[0]
    first_heading = heading_deg(first[1], first[2], first[3], first[4])
    before = []
    after = []
    for item in found:
        heading = heading_deg(item[1], item[2], item[3], item[4])
        if abs(angle_difference_deg(heading, first_heading)) < CALIB_ANGLE_RANGE_DEG:
            before.append(item)
        if abs(angle_difference_deg(heading, first_heading + 180.0)) < CALIB_ANGLE_RANGE_DEG:
            after.append(item)
    return before, after


def calib_one_video(path, thresh, fps_override):
    """合わせの動画 1 つから、(区画, 回る前のマーカー, 回った後のマーカー) を返す"""
    cell = cell_from_name(path)
    found, _fps, first_frame = read_video_markers(path, thresh, fps_override)
    base = os.path.splitext(path)[0]
    save_check_image(base + "_check.png", first_frame, found)
    if len(found) < 10:
        print(f"  マーカーがほとんど見つかりません。--thresh を変えるか、確かめ用の写真を見てください", file=sys.stderr)
        sys.exit(1)
    before, after = split_before_after(found)
    print(f"  区画 ({cell[0]}, {cell[1]})：回る前 {len(before)} コマ、回った後 {len(after)} コマ")
    if len(before) < 5 or len(after) < 5:
        print("  回る前か回った後のコマが足りません。モード2 No.3 で 180° 回る前後を、1 秒以上ずつ撮ってください", file=sys.stderr)
        sys.exit(1)
    return cell, median_marker(before), median_marker(after)


def make_homography(results):
    """どの区画でも「回る中心（写真の点）＝区画のまん中（mm）」として、写真の点 → mm の変換を作る"""
    picture_points = []
    maze_points = []
    for cell, before, after in results:
        # 回る中心は、回る前と後のマーカーのまん中の、ちょうど真ん中
        center_px_x = (before[1] + before[3] + after[1] + after[3]) / 4.0
        center_px_y = (before[2] + before[4] + after[2] + after[4]) / 4.0
        picture_points.append([center_px_x, center_px_y])
        maze_points.append([cell[0] * CELL_MM + CELL_MM / 2.0, cell[1] * CELL_MM + CELL_MM / 2.0])
    homography, _mask = cv2.findHomography(numpy.array(picture_points), numpy.array(maze_points), 0)
    return homography.tolist(), picture_points, maze_points


def marker_offset(homography, results):
    """マーカーのまん中が、回る中心から（機体の向きで）前へ・左へ何 mm ずれて貼ってあるかを求める"""
    forward_sum = 0.0
    left_sum = 0.0
    count = 0
    for _cell, before, after in results:
        before_mm = marker_in_mm(homography, before)
        after_mm = marker_in_mm(homography, after)
        center_x = (before_mm[0] + after_mm[0]) / 2.0
        center_y = (before_mm[1] + after_mm[1]) / 2.0
        for marker in (before_mm, after_mm):
            angle_rad = math.radians(marker[2])
            front_x = -math.sin(angle_rad)     # 機体の前の向き（北が 0°、左回りが +）
            front_y = math.cos(angle_rad)
            left_x = -front_y                  # 機体の左の向き（前を左へ 90° 回したもの）
            left_y = front_x
            dx = marker[0] - center_x
            dy = marker[1] - center_y
            forward_sum += dx * front_x + dy * front_y
            left_sum += dx * left_x + dy * left_y
            count += 1
    return forward_sum / count, left_sum / count


def print_calib_check(homography, picture_points, maze_points):
    """作った変換で、それぞれの区画の回る中心を mm に直し、区画のまん中とのずれを出す（5 区画以上で意味がある）"""
    print("区画ごとのずれ（回る中心と、区画のまん中）:")
    for i in range(len(picture_points)):
        x_mm, y_mm = to_mm(homography, picture_points[i][0], picture_points[i][1])
        error = math.hypot(x_mm - maze_points[i][0], y_mm - maze_points[i][1])
        print(f"  ({maze_points[i][0]:.0f}, {maze_points[i][1]:.0f}) mm：ずれ {error:.1f}mm")
    if len(picture_points) == 4:
        print("  （4 区画だと必ず 0 になります。確かめるには 5 区画以上で合わせてください）")


def run_calib(paths, thresh, fps_override):
    """合わせの動画から変換を作り、camera_calib.json に保存する"""
    if len(paths) < 4:
        print("合わせの動画は 4 つ以上いります（区画の 4 すみ ＋ まん中の 5 つがおすすめ）", file=sys.stderr)
        sys.exit(1)
    results = []
    for path in paths:
        results.append(calib_one_video(path, thresh, fps_override))
    homography, picture_points, maze_points = make_homography(results)
    forward_mm, left_mm = marker_offset(homography, results)
    print_calib_check(homography, picture_points, maze_points)
    print(f"マーカーのまん中は、回る中心から 前へ {forward_mm:+.1f}mm・左へ {left_mm:+.1f}mm")
    calib = {
        "homography": homography,
        "marker_forward_mm": forward_mm,
        "marker_left_mm": left_mm,
        "thresh": thresh,
        "videos": [os.path.basename(path) for path in paths],
    }
    out_path = os.path.join(os.path.dirname(paths[0]), "camera_calib.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(calib, f, ensure_ascii=False, indent=2)
    print(f"保存した: {out_path}")


# ---------------------------------------------------------------------------
# 軌跡（track）
# ---------------------------------------------------------------------------

def robot_pose(calib, item):
    """見つけたマーカーから、機体（回る中心）の (x, y, 向き) を出す"""
    marker_x, marker_y, angle = marker_in_mm(calib["homography"], item)
    angle_rad = math.radians(angle)
    front_x = -math.sin(angle_rad)
    front_y = math.cos(angle_rad)
    left_x = -front_y
    left_y = front_x
    # マーカーのずれ（機体の向きで前へ・左へ）を、迷路の向きに直して引く
    x_mm = marker_x - calib["marker_forward_mm"] * front_x - calib["marker_left_mm"] * left_x
    y_mm = marker_y - calib["marker_forward_mm"] * front_y - calib["marker_left_mm"] * left_y
    return x_mm, y_mm, angle


def make_track(calib, found, fps):
    """コマごとの (コマの番号, 時刻[s], x, y, 向き) の並びを作る。向きは 1 周しても切れないようにつなぐ"""
    track = []
    last_angle = None
    for item in found:
        x_mm, y_mm, angle = robot_pose(calib, item)
        if last_angle is not None:
            # 前のコマから −180〜+180° の範囲で変わったとして、つなぐ（走行ログの angle と同じく、何回回っても続く）
            angle = last_angle + angle_difference_deg(angle, last_angle)
        last_angle = angle
        track.append((item[0], item[0] / fps, x_mm, y_mm, angle))
    return track


def save_track_csv(path, track):
    """軌跡を CSV に保存する"""
    with open(path, "w", encoding="utf-8") as f:
        f.write("frame,t_s,x_mm,y_mm,angle_deg\n")
        for frame_index, t_s, x_mm, y_mm, angle in track:
            f.write(f"{frame_index},{t_s:.4f},{x_mm:.2f},{y_mm:.2f},{angle:.2f}\n")
    print(f"保存した: {path}")


def save_track_image(path, track):
    """上から見た軌跡の図を保存する。灰色の線が区画の境目、黒い線が軌跡、赤い点と短い線が 10 コマおきの位置と機体の向き"""
    xs = [row[2] for row in track]
    ys = [row[3] for row in track]
    # 軌跡が入る区画の範囲（まわりに 1 区画ずつ足す）
    left_mm = (math.floor(min(xs) / CELL_MM) - 1) * CELL_MM
    right_mm = (math.floor(max(xs) / CELL_MM) + 2) * CELL_MM
    bottom_mm = (math.floor(min(ys) / CELL_MM) - 1) * CELL_MM
    top_mm = (math.floor(max(ys) / CELL_MM) + 2) * CELL_MM
    scale = 1000.0 / max(right_mm - left_mm, top_mm - bottom_mm)    # 1mm が何画素か（長いほうを 1000 画素に）
    width = int((right_mm - left_mm) * scale)
    height = int((top_mm - bottom_mm) * scale)
    image = numpy.full((height, width, 3), 255, dtype=numpy.uint8)

    def to_px(x_mm, y_mm):
        """mm を図の画素に直す（図は上が北）"""
        return int((x_mm - left_mm) * scale), int((top_mm - y_mm) * scale)

    grid_x = left_mm
    while grid_x <= right_mm:
        cv2.line(image, to_px(grid_x, bottom_mm), to_px(grid_x, top_mm), (200, 200, 200), 1)
        grid_x += CELL_MM
    grid_y = bottom_mm
    while grid_y <= top_mm:
        cv2.line(image, to_px(left_mm, grid_y), to_px(right_mm, grid_y), (200, 200, 200), 1)
        grid_y += CELL_MM
    for i in range(1, len(track)):
        cv2.line(image, to_px(track[i - 1][2], track[i - 1][3]), to_px(track[i][2], track[i][3]), (0, 0, 0), 2)
    for i in range(0, len(track), 10):
        x_mm, y_mm, angle = track[i][2], track[i][3], track[i][4]
        tip_x = x_mm - 15.0 * math.sin(math.radians(angle))
        tip_y = y_mm + 15.0 * math.cos(math.radians(angle))
        cv2.circle(image, to_px(x_mm, y_mm), 3, (0, 0, 220), -1)
        cv2.line(image, to_px(x_mm, y_mm), to_px(tip_x, tip_y), (0, 0, 220), 2)
    cv2.circle(image, to_px(track[0][2], track[0][3]), 4, (0, 160, 0), -1)
    cv2.imwrite(path, image)
    print(f"保存した: {path}（緑の点が最初）")


def print_track_summary(track):
    """走った距離・いちばん速い所・向きの変わった量を出す"""
    distance_mm = 0.0
    top_speed = 0.0
    for i in range(1, len(track)):
        step_mm = math.hypot(track[i][2] - track[i - 1][2], track[i][3] - track[i - 1][3])
        distance_mm += step_mm
        dt = track[i][1] - track[i - 1][1]
        if dt > 0:
            top_speed = max(top_speed, step_mm / dt)
    print(f"始め ({track[0][2]:.1f}, {track[0][3]:.1f})mm {track[0][4]:.1f}°  →  "
          f"終わり ({track[-1][2]:.1f}, {track[-1][3]:.1f})mm {track[-1][4]:.1f}°")
    print(f"走った距離 {distance_mm:.0f}mm、いちばん速い所 約 {top_speed:.0f}mm/s（コマの間の値。ぶれを含む）")


def run_track(path, thresh_option, fps_override):
    """走りの動画から軌跡を出して、CSV と図に保存する"""
    calib_path = os.path.join(os.path.dirname(path), "camera_calib.json")
    if not os.path.exists(calib_path):
        print(f"合わせのファイルがありません: {calib_path}（先に calib をしてください）", file=sys.stderr)
        sys.exit(1)
    with open(calib_path, encoding="utf-8") as f:
        calib = json.load(f)
    thresh = calib["thresh"]
    if thresh_option is not None:
        thresh = thresh_option
    found, fps, first_frame = read_video_markers(path, thresh, fps_override)
    base = os.path.splitext(path)[0]
    save_check_image(base + "_check.png", first_frame, found)
    if len(found) < 2:
        print("マーカーがほとんど見つかりません。--thresh を変えるか、確かめ用の写真を見てください", file=sys.stderr)
        sys.exit(1)
    track = make_track(calib, found, fps)
    save_track_csv(base + "_track.csv", track)
    save_track_image(base + "_track.png", track)
    print_track_summary(track)


# ---------------------------------------------------------------------------
# はじめ
# ---------------------------------------------------------------------------

def read_options(args):
    """--fps と --thresh を取り出す。(残りの引数, fps, しきい値) を返す（なければ None）"""
    rest = []
    fps = None
    thresh = None
    i = 0
    while i < len(args):
        if args[i] == "--fps" and i + 1 < len(args):
            fps = float(args[i + 1])
            i += 2
        elif args[i] == "--thresh" and i + 1 < len(args):
            thresh = int(args[i + 1])
            i += 2
        else:
            rest.append(args[i])
            i += 1
    return rest, fps, thresh


def expand_names(names):
    """* を含む名前（calib_*.mp4 など）を、当てはまるファイルの名前に広げる（Windows のコマンドプロンプトは広げてくれないので）"""
    paths = []
    for name in names:
        if "*" in name:
            paths.extend(sorted(glob.glob(name)))
        else:
            paths.append(name)
    return paths


def main():
    args, fps, thresh = read_options(sys.argv[1:])
    if len(args) >= 2 and args[0] == "calib":
        if thresh is None:
            thresh = DEFAULT_THRESH
        run_calib(expand_names(args[1:]), thresh, fps)
    elif len(args) == 2 and args[0] == "track":
        run_track(args[1], thresh, fps)
    else:
        print("使い方:\n"
              "  python3 tools/camera_track.py calib 動画/calib_*.mp4（4 つ以上）\n"
              "  python3 tools/camera_track.py track 動画/run1.mp4\n"
              "  オプション: --fps 240  --thresh 150", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
