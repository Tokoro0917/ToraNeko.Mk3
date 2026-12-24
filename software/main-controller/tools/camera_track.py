#!/usr/bin/env python3
"""
camera_track.py
カメラで撮った動画から、機体の電池の上に貼ったマーカー（tools/camera_marker.svg）を探して、
機体の本当の位置と向き（軌跡）を出す。新しい機体のメモ（docs/next-machine.md）の「5.」の検証 C1 用。

機体のマーカーは 2 種類あり、どちらを貼ってもよい（camera_marker.svg の上の段と下の段）。
  ・ARマーカー（10 番）：見まちがいがなく、向きも正確。ただし小さいので、迷路を画面いっぱいに近く写し、
    シャッターを速く（1/1000 秒より速く。スロー撮影で部屋を明るくする）しないと読めない
  ・白い丸 2 つ：ぶれや、小さく写っても見つけやすい
  ARマーカーが見つかったコマはそちらを使い、見つからないコマだけ白い丸 2 つを探す。

迷路の四すみに ARマーカー（tools/camera_aruco.svg）を置いておくと、1 コマごとに
「カメラが迷路のどこにあって、どちらを向いているか」がわかる。だから、真上からでなく斜めからでも撮れるし、
三脚が少し動いても大丈夫。レンズのゆがみは、チェッカーボード（tools/camera_checker.svg）で 1 回だけ測って直す。

準備（PC に 1 回だけ）:
    python -m pip install opencv-python numpy

使い方（software/main-controller/ で。Windows なら python3 を python に）。動画は全部 1 つのフォルダに入れる。
  1. レンズ（スマホと撮るモードごとに 1 回だけ）：チェッカーボードをいろいろな向きから撮った動画で、レンズのゆがみを測る
       python3 tools/camera_track.py lens 動画/lens.mp4
     → 同じフォルダに camera_lens.json ができる
  2. マーカーのずれ（マーカーを貼り直したら 1 回）：迷路の中で、機体がその場で 180° 回る（モード2 No.3）動画
       python3 tools/camera_track.py offset 動画/spin.mp4
     → 同じフォルダに camera_offset.json ができる
  3. 走りを撮った動画から軌跡を出す
       python3 tools/camera_track.py track 動画/run1.mp4
     → run1_track.csv（コマごとの 時刻・位置・向き）、run1_track.png（上から見た軌跡の図）、
       run1_check.png（1 コマめに、迷路の区画の線と見つけた物を重ねた写真。合っているかを目で見る）

オプション（どれにも付けられる）:
    --fps 240     動画のフレームレートを決める（スマホのスローは、ファイルに 30 と書かれていることがある）
    --thresh 150  白い丸とみなす明るさ（0〜255）。丸が見つからないときは下げ、ほかの物を拾うときは上げる

■ 座標と向き
  x は東（右）、y は北（上）へ [mm]。原点は迷路の南西の柱のまん中。区画 (X, Y) のまん中は (X × 90 + 45, Y × 90 + 45)。
  向きは北が 0°、左回りが +（走行ログの angle と同じ回り方）。

■ しくみ
  ・レンズ：チェッカーボードの角（大きさがわかっている格子の点）がどう写るかから、焦点距離とゆがみを求める（OpenCV の calibrateCamera）
  ・カメラの位置と向き：四すみの ARマーカーの角（迷路の上の場所がわかっている 16 点）がどう写るかから求める（OpenCV の solvePnP）
  ・機体のマーカー：ARマーカー（10 番）の 4 つの角か、白い丸 2 つの組を探す。写真の点からカメラを通る線を引き、
    マーカーの高さ（ROBOT_MARKER_HEIGHT_MM）の面と交わる所を位置とする。だから、斜めから撮っても、マーカーが床から浮いているぶんのずれ（視差）は入らない
  ・マーカーは回る中心（車軸のまん中）からずれて貼ってある。その場で 180° 回る前と後のマーカーのまん中の、
    ちょうど真ん中が回る中心なので、そこからずれを求めて（offset）、走りのときに引く
"""
import glob
import json
import math
import os
import sys

try:
    import cv2
    import numpy
except ImportError:
    print("OpenCV が入っていません。先に  python -m pip install opencv-python numpy  を実行してください。", file=sys.stderr)
    sys.exit(1)

# ---------------------------------------------------------------------------
# 設定（迷路や機体に合わせて書きかえる）
# ---------------------------------------------------------------------------

CELL_MM = 90.0                     # 1 区画の大きさ [mm]
MAZE_CELLS = 4                     # 迷路の区画の数（4 × 4）
WALL_HALF_MM = 3.0                 # 壁の厚さの半分 [mm]（壁は 6mm）

# 機体のマーカーの、床からの高さ [mm]（電池の上の面。定規で測って書く）。
# 斜めから撮るほど、この値のずれがそのまま位置のずれになる（45° から撮ると、1mm のずれで約 1mm）
ROBOT_MARKER_HEIGHT_MM = 19.0

# 四すみの ARマーカー（camera_aruco.svg）。番号: (マーカーのまん中の x, y, z) [mm]
# カードの赤い三角の角を、迷路の外側の壁の角（外の面どうしの角）に当てたときの値。
# 外の面は −3mm と 363mm。カードは 80mm 角で、マーカーのまん中は赤い三角の角から縦横 55mm 外。
# （マーカーを壁から離してあるのは、斜めから撮ったとき、外の壁の向こうに隠れないようにするため）
# z は迷路の床と同じ面に置いたとき 0。台の外に置いて床より低いときは、その差をマイナスで書く
ARUCO_SIZE_MM = 40.0               # ARマーカーの黒い四角の 1 辺 [mm]
MAZE_ARUCO = {
    0: (-58.0, -58.0, 0.0),        # 南西
    1: (418.0, -58.0, 0.0),        # 南東
    2: (-58.0, 418.0, 0.0),        # 北西
    3: (418.0, 418.0, 0.0),        # 北東
}

# 機体のマーカーの形（camera_marker.svg と合わせる）
ROBOT_ARUCO_ID = 10                # 機体の ARマーカーの番号（上の辺が機体の前）
FRONT_DOT_MM = 6.5                 # 前の丸の直径 [mm]
REAR_DOT_MM = 4.5                  # 後ろの丸の直径 [mm]
DOT_SPACING_MM = 15.0              # 2 つの丸の中心の間 [mm]

# チェッカーボード（camera_checker.svg と合わせる）
CHECKER_CORNERS = (8, 6)           # 内側の角の数（横, 縦）
CHECKER_SQUARE_MM = 20.0           # 正方形 1 つの大きさ [mm]
LENS_FRAMES = 40                   # レンズ合わせに使うコマの数（動画から等しい間隔で取る）

# 丸とみなす明るい所の大きさ [画素の数]。小さすぎる点（ノイズ）と、大きすぎる所を外す
MIN_DOT_AREA_PX = 4
MAX_DOT_AREA_PX = 4000

DEFAULT_THRESH = 150               # 白い丸とみなす明るさ（0〜255）
SPIN_ANGLE_RANGE_DEG = 20.0        # offset のとき、「回る前」「回った後」とみなす向きの幅 [deg]

# 飛んだコマ（壁に隠れて丸を見まちがえた、など）を捨てるための上限。前のコマからこれより速く動いたら捨てる
MAX_SPEED_MM_S = 5000.0            # 機体がこれより速く動くことはない [mm/s]
MAX_TURN_DEG_S = 3000.0            # 機体がこれより速く回ることはない [deg/s]
MAX_SKIP_FRAMES = 10               # 続けてこれだけ捨てたら、前のコマのほうがまちがいだったとして、やり直す
MIN_ARUCO_FOR_POSE = 3             # カメラの位置を求めるのに要る ARマーカーの数（4 つのうち）


# ---------------------------------------------------------------------------
# ファイルの読み書き
# ---------------------------------------------------------------------------

def folder_file(video_path, name):
    """動画と同じフォルダの、name という名前のファイルの場所"""
    return os.path.join(os.path.dirname(video_path), name)


def save_json(path, data):
    """data を JSON で保存する"""
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    print(f"保存した: {path}")


def load_json(path, what):
    """JSON を読む。なければ、先に何をすればよいかを出して止まる"""
    if not os.path.exists(path):
        print(f"{path} がありません（先に {what} をしてください）", file=sys.stderr)
        sys.exit(1)
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def open_video(path, fps_override):
    """動画を開き、(動画, フレームレート) を返す"""
    video = cv2.VideoCapture(path)
    if not video.isOpened():
        print(f"動画が開けません: {path}", file=sys.stderr)
        sys.exit(1)
    fps = video.get(cv2.CAP_PROP_FPS)
    if fps_override is not None:
        fps = fps_override
    return video, fps


# ---------------------------------------------------------------------------
# 1. レンズ（lens）
# ---------------------------------------------------------------------------

def checker_points_mm():
    """チェッカーボードの内側の角の、板の上の位置 [mm]（z は 0）の並び"""
    points = []
    for row in range(CHECKER_CORNERS[1]):
        for col in range(CHECKER_CORNERS[0]):
            points.append([col * CHECKER_SQUARE_MM, row * CHECKER_SQUARE_MM, 0.0])
    return numpy.array(points, dtype=numpy.float32)


def find_checker(gray):
    """写真からチェッカーボードの角を探す。見つかれば角の並び（画素）、なければ None"""
    found, corners = cv2.findChessboardCorners(gray, CHECKER_CORNERS)
    if not found:
        return None
    # 角の位置を、画素より細かく合わせる（11 × 11 画素の範囲で、30 回か 0.01 画素まで）
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    return cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)


def run_lens(path, fps_override):
    """チェッカーボードの動画から、レンズの焦点距離とゆがみを求めて camera_lens.json に保存する"""
    video, _fps = open_video(path, fps_override)
    frame_count = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    step = max(1, frame_count // LENS_FRAMES)       # 何コマおきに使うか
    board = checker_points_mm()
    board_list = []
    image_list = []
    image_size = None
    frame_index = 0
    next_use = 0
    while True:
        ok, frame = video.read()
        if not ok:
            break
        if frame_index == next_use:
            next_use += step
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            image_size = (gray.shape[1], gray.shape[0])
            corners = find_checker(gray)
            if corners is not None:
                board_list.append(board)
                image_list.append(corners)
        frame_index += 1
    video.release()
    print(f"{os.path.basename(path)}: {len(image_list)} コマでチェッカーボードが見つかった")
    if len(image_list) < 10:
        print("見つかったコマが少なすぎます（10 コマ以上いる）。板全体が写るように、いろいろな向きから撮ってください", file=sys.stderr)
        sys.exit(1)
    error_px, camera_matrix, distortion, _rvecs, _tvecs = cv2.calibrateCamera(board_list, image_list, image_size, None, None)
    print(f"合わせのずれ {error_px:.2f} 画素（1 より小さければよい）")
    print(f"焦点距離 {camera_matrix[0][0]:.0f} 画素、写真の大きさ {image_size[0]} × {image_size[1]}")
    lens = {
        "camera_matrix": camera_matrix.tolist(),
        "distortion": distortion.tolist(),
        "width": image_size[0],
        "height": image_size[1],
        "error_px": error_px,
    }
    save_json(folder_file(path, "camera_lens.json"), lens)


# ---------------------------------------------------------------------------
# カメラの位置と向き（四すみの ARマーカーから）
# ---------------------------------------------------------------------------

def make_aruco_detector():
    """ARマーカー（DICT_4X4_50）を探す道具を作る。角の位置は画素より細かく合わせる"""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # 機体の ARマーカーは小さく写るので、まわりの長さが写真の幅の 1% のものまで探す（ふつうは 3%）
    parameters.minMarkerPerimeterRate = 0.01
    return cv2.aruco.ArucoDetector(dictionary, parameters)


def detect_aruco(gray, detector):
    """写真の ARマーカーを全部探す。{番号: [(x, y) の角 4 つ], ...}（画素。絵の 左上 → 右上 → 右下 → 左下 の順）を返す"""
    corners_list, ids, _rejected = detector.detectMarkers(gray)
    markers = {}
    if ids is None:
        return markers
    # 番号の並び。OpenCV の版によって [[0], [3], ...] と [0, 3, ...] の形があるので、1 列にそろえる
    numbers = ids.flatten()
    for i in range(len(numbers)):
        corners = []
        for corner in corners_list[i][0]:
            corners.append((float(corner[0]), float(corner[1])))
        markers[int(numbers[i])] = corners
    return markers


def aruco_corners_mm(center):
    """ARマーカーの 4 つの角の、迷路の上の位置 [mm]。
    OpenCV は、マーカーの絵の 左上 → 右上 → 右下 → 左下 の順に角を返す。絵の上を北に向けて置くので、
    左上は北西、右上は北東、右下は南東、左下は南西の角"""
    half = ARUCO_SIZE_MM / 2.0
    x, y, z = center
    return [
        [x - half, y + half, z],
        [x + half, y + half, z],
        [x + half, y - half, z],
        [x - half, y - half, z],
    ]


def find_camera_pose(markers, lens):
    """四すみの ARマーカーから、カメラの位置と向きを求める。
    見つかれば {"rvec", "tvec", "count"}（count は使ったマーカーの数）、足りなければ None"""
    maze_points = []
    image_points = []
    count = 0
    for number in markers:
        if number not in MAZE_ARUCO:
            continue
        count += 1
        maze_points.extend(aruco_corners_mm(MAZE_ARUCO[number]))
        for corner in markers[number]:
            image_points.append([corner[0], corner[1]])
    if count < MIN_ARUCO_FOR_POSE:
        return None
    ok, rvec, tvec = cv2.solvePnP(numpy.array(maze_points, dtype=numpy.float64),
                                  numpy.array(image_points, dtype=numpy.float64),
                                  lens["matrix"], lens["dist"])
    if not ok:
        return None
    return {"rvec": rvec, "tvec": tvec, "count": count}


def read_lens(video_path):
    """camera_lens.json を読み、OpenCV で使える形（numpy の表）にする"""
    data = load_json(folder_file(video_path, "camera_lens.json"), "lens")
    return {
        "matrix": numpy.array(data["camera_matrix"], dtype=numpy.float64),
        "dist": numpy.array(data["distortion"], dtype=numpy.float64),
        "width": data["width"],
        "height": data["height"],
    }


def picture_to_maze(lens, pose, px_x, px_y, height_mm):
    """写真の点（画素）を、迷路の上の高さ height_mm の面の点 (x, y) [mm] に直す。
    1. レンズのゆがみを取り、カメラから見た向き（線の向き）にする
    2. カメラの位置と、その線の向きを、迷路の座標に直す
    3. 線が高さ height_mm の面と交わる所を求める"""
    point = numpy.array([[[px_x, px_y]]], dtype=numpy.float64)
    undistorted = cv2.undistortPoints(point, lens["matrix"], lens["dist"])
    ray_camera = numpy.array([undistorted[0][0][0], undistorted[0][0][1], 1.0])
    rotation, _jacobian = cv2.Rodrigues(pose["rvec"])         # 迷路 → カメラ の回転の表
    rotation_back = rotation.T                                # カメラ → 迷路 の回転の表
    camera_position = -rotation_back.dot(pose["tvec"].reshape(3))
    ray_maze = rotation_back.dot(ray_camera)
    distance = (height_mm - camera_position[2]) / ray_maze[2]
    x_mm = camera_position[0] + distance * ray_maze[0]
    y_mm = camera_position[1] + distance * ray_maze[1]
    return x_mm, y_mm


def maze_to_picture(lens, pose, points_mm):
    """迷路の上の点 [(x, y, z), ...] [mm] が、写真のどこに写るか（画素）の並び"""
    array = numpy.array(points_mm, dtype=numpy.float64)
    pixels, _jacobian = cv2.projectPoints(array, pose["rvec"], pose["tvec"], lens["matrix"], lens["dist"])
    result = []
    for pixel in pixels:
        result.append((pixel[0][0], pixel[0][1]))
    return result


def maze_area_polygon(lens, pose):
    """マーカーの高さの面で、迷路の内側（外の壁の内側）が写真のどこに写るかの四角（画素）。
    この外にある明るい物（ARマーカーのカードなど）は、機体のマーカーとして拾わない"""
    inner_low = WALL_HALF_MM
    inner_high = MAZE_CELLS * CELL_MM - WALL_HALF_MM
    corners = [
        (inner_low, inner_low, ROBOT_MARKER_HEIGHT_MM),
        (inner_high, inner_low, ROBOT_MARKER_HEIGHT_MM),
        (inner_high, inner_high, ROBOT_MARKER_HEIGHT_MM),
        (inner_low, inner_high, ROBOT_MARKER_HEIGHT_MM),
    ]
    pixels = maze_to_picture(lens, pose, corners)
    polygon = []
    for pixel in pixels:
        polygon.append([int(round(pixel[0])), int(round(pixel[1]))])
    return numpy.array(polygon, dtype=numpy.int32)


# ---------------------------------------------------------------------------
# 機体のマーカー（白い丸 2 つ）を探す
# ---------------------------------------------------------------------------

def find_bright_dots(gray, thresh, area_polygon):
    """明るい所のかたまりのうち、丸に近く、迷路の内側にあるものを [(x, y, 面積), ...] で返す（x, y は画素）"""
    _, bright = cv2.threshold(gray, thresh, 255, cv2.THRESH_BINARY)
    # 迷路の内側だけを残す（外は黒く塗る）
    inside = numpy.zeros(gray.shape, dtype=numpy.uint8)
    cv2.fillConvexPoly(inside, area_polygon, 255)
    bright = cv2.bitwise_and(bright, inside)
    count, _labels, stats, centroids = cv2.connectedComponentsWithStats(bright)
    dots = []
    for i in range(1, count):          # 0 番は暗い所（背景）なので飛ばす
        area = stats[i, cv2.CC_STAT_AREA]
        width = stats[i, cv2.CC_STAT_WIDTH]
        height = stats[i, cv2.CC_STAT_HEIGHT]
        if area < MIN_DOT_AREA_PX or area > MAX_DOT_AREA_PX:
            continue
        # 細長いもの（壁の縁など）を外す。斜めから撮ると丸はつぶれ、走ると伸びるので、3 倍までは許す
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
    # 間の距離を、大きい丸の直径でくらべる（カメラからの距離によらずに比べられる）
    big_diameter_px = 2.0 * math.sqrt(big[2] / math.pi)
    spacing_px = math.hypot(big[0] - small[0], big[1] - small[1])
    spacing_ratio = spacing_px / big_diameter_px
    expected_spacing_ratio = DOT_SPACING_MM / FRONT_DOT_MM
    if spacing_ratio < expected_spacing_ratio * 0.6 or spacing_ratio > expected_spacing_ratio * 1.6:
        return None
    # 2 つの丸のまん中は、マーカーの黒い所のはず
    middle_x = int(round((big[0] + small[0]) / 2.0))
    middle_y = int(round((big[1] + small[1]) / 2.0))
    if gray[middle_y, middle_x] >= thresh:
        return None
    score = abs(math.log(area_ratio / expected_area_ratio)) + abs(math.log(spacing_ratio / expected_spacing_ratio))
    return score


def find_robot_marker(gray, thresh, area_polygon):
    """機体のマーカーを探す。見つかれば (前の丸の x, y, 後ろの丸の x, y)［画素］、なければ None"""
    dots = find_bright_dots(gray, thresh, area_polygon)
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


def heading_deg(front_x, front_y, rear_x, rear_y):
    """後ろの丸から前の丸への向き [deg]。北（+y）が 0°、左回りが +"""
    return math.degrees(math.atan2(-(front_x - rear_x), front_y - rear_y))


def angle_difference_deg(a_deg, b_deg):
    """a − b を −180〜+180° にして返す"""
    diff = a_deg - b_deg
    while diff > 180.0:
        diff -= 360.0
    while diff < -180.0:
        diff += 360.0
    return diff


# ---------------------------------------------------------------------------
# 動画を 1 コマずつ読む（offset と track で同じ）
# ---------------------------------------------------------------------------

def read_video_markers(path, thresh, fps_override):
    """動画の全部のコマで、カメラの位置と機体のマーカーを探す。
    ([(コマの番号, マーカーのまん中の x, y [mm], 向き [deg]), ...], フレームレート) を返す。
    機体の ARマーカーが 1 コマでも見つかったら、機体に貼ってあるのは ARマーカーなので、白い丸 2 つの結果は使わない
    （ARマーカーがぶれて読めないコマで、ARマーカーの白いマスを白い丸と見まちがえるため）。
    1 コマめの確かめ用の写真も保存する"""
    lens = read_lens(path)
    detector = make_aruco_detector()
    video, fps = open_video(path, fps_override)
    aruco_found = []                   # 機体の ARマーカーで求めた位置
    dots_found = []                    # 白い丸 2 つで求めた位置
    pose = None                        # いちばん新しいカメラの位置（ARマーカーが隠れたコマでは、前のを使う）
    frame_index = 0
    pose_count = 0
    aruco_count = 0
    dots_count = 0
    while True:
        ok, frame = video.read()
        if not ok:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        check_size(lens, gray, path)
        markers = detect_aruco(gray, detector)
        new_pose = find_camera_pose(markers, lens)
        if new_pose is not None:
            pose = new_pose
            pose_count += 1
        if frame_index == 0:
            save_check_image(path, frame, lens, pose, markers, thresh)
        if pose is not None:
            # 機体の ARマーカーがあれば、それを使う。なければ白い丸 2 つを探す
            if ROBOT_ARUCO_ID in markers:
                aruco_found.append(robot_aruco_to_maze(frame_index, lens, pose, markers[ROBOT_ARUCO_ID]))
                aruco_count += 1
            else:
                dots = find_robot_marker(gray, thresh, maze_area_polygon(lens, pose))
                if dots is not None:
                    dots_found.append(marker_to_maze(frame_index, lens, pose, dots))
                    dots_count += 1
        frame_index += 1
    video.release()
    print(f"{os.path.basename(path)}: {frame_index} コマ中、迷路の ARマーカーが {pose_count} コマで見つかった（{fps:.1f}fps）")
    print(f"  機体のマーカー：ARマーカーで {aruco_count} コマ、白い丸 2 つで {dots_count} コマ")
    if pose_count == 0:
        print("  迷路の ARマーカーが 1 つも見つかりません。四すみのうち 3 つ以上が写るように撮ってください", file=sys.stderr)
        sys.exit(1)
    if aruco_count > 0:
        if dots_count > 0:
            print(f"  機体に ARマーカーが貼ってあるので、白い丸 2 つの {dots_count} コマは使わない")
        return aruco_found, fps
    return dots_found, fps


def check_size(lens, gray, path):
    """動画の大きさが、レンズ合わせの動画と同じかを確かめる（違うと、レンズの値が合わない）"""
    if gray.shape[1] != lens["width"] or gray.shape[0] != lens["height"]:
        print(f"{os.path.basename(path)} の大きさ {gray.shape[1]} × {gray.shape[0]} が、レンズ合わせの動画"
              f"（{lens['width']} × {lens['height']}）と違います。同じ撮るモードで撮ってください", file=sys.stderr)
        sys.exit(1)


def marker_to_maze(frame_index, lens, pose, marker):
    """見つけたマーカー（画素）を、マーカーの高さの面の mm に直す。(コマの番号, まん中の x, y, 向き) を返す"""
    front_x, front_y = picture_to_maze(lens, pose, marker[0], marker[1], ROBOT_MARKER_HEIGHT_MM)
    rear_x, rear_y = picture_to_maze(lens, pose, marker[2], marker[3], ROBOT_MARKER_HEIGHT_MM)
    center_x = (front_x + rear_x) / 2.0
    center_y = (front_y + rear_y) / 2.0
    return (frame_index, center_x, center_y, heading_deg(front_x, front_y, rear_x, rear_y))


def robot_aruco_to_maze(frame_index, lens, pose, corners):
    """機体の ARマーカーの 4 つの角（画素）を、マーカーの高さの面の mm に直す。(コマの番号, まん中の x, y, 向き) を返す。
    マーカーの絵の上の辺が機体の前。向きは「下の辺 → 上の辺」と「左の辺 → 右の辺」の 2 とおりで求めて合わせる"""
    points = []
    for corner in corners:
        points.append(picture_to_maze(lens, pose, corner[0], corner[1], ROBOT_MARKER_HEIGHT_MM))
    top_left, top_right, bottom_right, bottom_left = points
    front_x = (top_left[0] + top_right[0]) / 2.0
    front_y = (top_left[1] + top_right[1]) / 2.0
    rear_x = (bottom_left[0] + bottom_right[0]) / 2.0
    rear_y = (bottom_left[1] + bottom_right[1]) / 2.0
    center_x = (front_x + rear_x) / 2.0
    center_y = (front_y + rear_y) / 2.0
    # 向きは 2 とおりで求めて、足し合わせる（角の位置の小さなずれが打ち消し合う。
    # 下の辺 → 上の辺だけで求めると、にせの動画で機体の向きによって 1° くらいずれた）
    # 1) 下の辺のまん中 → 上の辺のまん中（前向き）
    forward_x = front_x - rear_x
    forward_y = front_y - rear_y
    # 2) 左の辺のまん中 → 右の辺のまん中（右向き）を、左に 90° 回して前向きにする。
    #    (右向きの x, y) を左に 90° 回すと (−y, x) になる
    left_x = (top_left[0] + bottom_left[0]) / 2.0
    left_y = (top_left[1] + bottom_left[1]) / 2.0
    right_x = (top_right[0] + bottom_right[0]) / 2.0
    right_y = (top_right[1] + bottom_right[1]) / 2.0
    forward_x = forward_x - (right_y - left_y)
    forward_y = forward_y + (right_x - left_x)
    return (frame_index, center_x, center_y, heading_deg(center_x + forward_x, center_y + forward_y, center_x, center_y))


def save_check_image(path, frame, lens, pose, markers, thresh):
    """1 コマめに、迷路の区画の線（床の高さ。緑）と、機体のマーカーを探す範囲（青）と、
    見つけたもの（ARマーカーはむらさきの枠。白い丸は前が赤、後ろが水色）を描いて保存する。
    線が床の線と重なっていれば、レンズとカメラの位置が合っている"""
    image = frame.copy()
    check_path = os.path.splitext(path)[0] + "_check.png"
    if pose is None:
        cv2.imwrite(check_path, image)
        print(f"  確かめ用の写真: {check_path}（1 コマめに迷路の ARマーカーが写っていないので、線は描いていない）")
        return
    size_mm = MAZE_CELLS * CELL_MM
    for i in range(MAZE_CELLS + 1):
        line_mm = i * CELL_MM
        draw_maze_line(image, lens, pose, (line_mm, 0.0, 0.0), (line_mm, size_mm, 0.0))
        draw_maze_line(image, lens, pose, (0.0, line_mm, 0.0), (size_mm, line_mm, 0.0))
    polygon = maze_area_polygon(lens, pose)
    cv2.polylines(image, [polygon], True, (255, 120, 0), 1)
    if ROBOT_ARUCO_ID in markers:
        outline = numpy.array(markers[ROBOT_ARUCO_ID], dtype=numpy.int32)
        cv2.polylines(image, [outline], True, (255, 0, 255), 2)
    else:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        dots = find_robot_marker(gray, thresh, polygon)
        if dots is not None:
            cv2.circle(image, (int(dots[0]), int(dots[1])), 6, (0, 0, 255), 2)
            cv2.circle(image, (int(dots[2]), int(dots[3])), 6, (255, 255, 0), 2)
    cv2.imwrite(check_path, image)
    print(f"  確かめ用の写真: {check_path}（緑＝区画の線、青＝探す範囲、むらさきの枠＝機体の ARマーカー、"
          f"赤・水色の丸＝白い丸の前・後ろ）")


def draw_maze_line(image, lens, pose, start_mm, end_mm):
    """迷路の上の線を、写真に描く（レンズのゆがみで曲がるので、10 個に分けて描く）"""
    points = []
    for i in range(11):
        ratio = i / 10.0
        points.append((start_mm[0] + (end_mm[0] - start_mm[0]) * ratio,
                       start_mm[1] + (end_mm[1] - start_mm[1]) * ratio,
                       start_mm[2] + (end_mm[2] - start_mm[2]) * ratio))
    pixels = maze_to_picture(lens, pose, points)
    for i in range(1, len(pixels)):
        start = (int(pixels[i - 1][0]), int(pixels[i - 1][1]))
        end = (int(pixels[i][0]), int(pixels[i][1]))
        cv2.line(image, start, end, (0, 200, 0), 1)


# ---------------------------------------------------------------------------
# 2. マーカーのずれ（offset）
# ---------------------------------------------------------------------------

def median_of(values):
    """数の並びのまん中の値（1 つ 1 つのぶれや手の映りこみに強い）"""
    ordered = sorted(values)
    return ordered[len(ordered) // 2]


def split_before_after(found):
    """その場で 180° 回る動画のマーカーを、「回る前」と「回った後」に分ける。
    最初の向きに近いものが回る前、その反対に近いものが回った後。回っている途中のコマは使わない"""
    first_heading = found[0][3]
    before = []
    after = []
    for item in found:
        if abs(angle_difference_deg(item[3], first_heading)) < SPIN_ANGLE_RANGE_DEG:
            before.append(item)
        if abs(angle_difference_deg(item[3], first_heading + 180.0)) < SPIN_ANGLE_RANGE_DEG:
            after.append(item)
    return before, after


def median_position(items):
    """マーカーの並びの、(まん中の x, y, 向き) のまん中の値"""
    x_mm = median_of([item[1] for item in items])
    y_mm = median_of([item[2] for item in items])
    heading = items[0][3] + median_of([angle_difference_deg(item[3], items[0][3]) for item in items])
    return x_mm, y_mm, heading


def offset_in_robot(marker, center_x, center_y):
    """マーカーのまん中が、回る中心から、機体の向きで (前へ, 左へ) 何 mm ずれているか"""
    angle_rad = math.radians(marker[2])
    front_x = -math.sin(angle_rad)     # 機体の前の向き（北が 0°、左回りが +）
    front_y = math.cos(angle_rad)
    left_x = -front_y                  # 機体の左の向き（前を左へ 90° 回したもの）
    left_y = front_x
    dx = marker[0] - center_x
    dy = marker[1] - center_y
    return dx * front_x + dy * front_y, dx * left_x + dy * left_y


def run_offset(path, thresh, fps_override):
    """その場で 180° 回る動画から、マーカーの貼りずれを求めて camera_offset.json に保存する"""
    found, _fps = read_video_markers(path, thresh, fps_override)
    if len(found) < 10:
        print("機体のマーカーがほとんど見つかりません。--thresh を変えるか、確かめ用の写真を見てください", file=sys.stderr)
        sys.exit(1)
    before, after = split_before_after(found)
    print(f"  回る前 {len(before)} コマ、回った後 {len(after)} コマ")
    if len(before) < 5 or len(after) < 5:
        print("  回る前か回った後のコマが足りません。モード2 No.3 で 180° 回る前後を、1 秒以上ずつ撮ってください", file=sys.stderr)
        sys.exit(1)
    before_marker = median_position(before)
    after_marker = median_position(after)
    center_x = (before_marker[0] + after_marker[0]) / 2.0
    center_y = (before_marker[1] + after_marker[1]) / 2.0
    forward_1, left_1 = offset_in_robot(before_marker, center_x, center_y)
    forward_2, left_2 = offset_in_robot(after_marker, center_x, center_y)
    forward_mm = (forward_1 + forward_2) / 2.0
    left_mm = (left_1 + left_2) / 2.0
    turned = angle_difference_deg(after_marker[2], before_marker[2])
    print(f"回る中心 ({center_x:.1f}, {center_y:.1f})mm、回った角度 {turned:+.1f}°")
    print_nearest_cell(center_x, center_y)
    print(f"マーカーのまん中は、回る中心から 前へ {forward_mm:+.1f}mm・左へ {left_mm:+.1f}mm")
    save_json(folder_file(path, "camera_offset.json"), {"marker_forward_mm": forward_mm, "marker_left_mm": left_mm})


def print_nearest_cell(x_mm, y_mm):
    """いちばん近い区画のまん中と、そこからのずれを出す（区画のまん中に置いたなら、合っているかの目安になる）"""
    cell_x = int(math.floor(x_mm / CELL_MM))
    cell_y = int(math.floor(y_mm / CELL_MM))
    center_x = cell_x * CELL_MM + CELL_MM / 2.0
    center_y = cell_y * CELL_MM + CELL_MM / 2.0
    print(f"  区画 ({cell_x}, {cell_y}) のまん中から 東へ {x_mm - center_x:+.1f}mm・北へ {y_mm - center_y:+.1f}mm"
          f"（区画のまん中に置いたなら、置き方のずれと、測りのずれの合計）")


# ---------------------------------------------------------------------------
# 3. 軌跡（track）
# ---------------------------------------------------------------------------

def robot_pose(offset, item):
    """マーカーの位置と向きから、機体（回る中心）の (x, y, 向き) を出す"""
    _frame, marker_x, marker_y, angle = item
    angle_rad = math.radians(angle)
    front_x = -math.sin(angle_rad)
    front_y = math.cos(angle_rad)
    left_x = -front_y
    left_y = front_x
    # マーカーのずれ（機体の向きで前へ・左へ）を、迷路の向きに直して引く
    x_mm = marker_x - offset["marker_forward_mm"] * front_x - offset["marker_left_mm"] * left_x
    y_mm = marker_y - offset["marker_forward_mm"] * front_y - offset["marker_left_mm"] * left_y
    return x_mm, y_mm, angle


def is_jump(last, frame_index, x_mm, y_mm, angle, fps):
    """前に使ったコマ last から、ありえない速さで動いた・回ったなら True（見まちがえたコマ）"""
    dt = (frame_index - last[0]) / fps
    move_mm = math.hypot(x_mm - last[2], y_mm - last[3])
    turn_deg = abs(angle_difference_deg(angle, last[4]))
    if move_mm > MAX_SPEED_MM_S * dt + 5.0:
        return True
    if turn_deg > MAX_TURN_DEG_S * dt + 15.0:
        return True
    return False


def make_track(offset, found, fps):
    """コマごとの (コマの番号, 時刻[s], x, y, 向き) の並びを作る。
    向きは 1 周しても切れないようにつなぐ。ありえない動きをしたコマ（見まちがい）は捨てる"""
    track = []
    skipped_in_row = 0
    skipped_total = 0
    for item in found:
        x_mm, y_mm, angle = robot_pose(offset, item)
        if len(track) > 0:
            last = track[-1]
            if is_jump(last, item[0], x_mm, y_mm, angle, fps) and skipped_in_row < MAX_SKIP_FRAMES:
                skipped_in_row += 1
                skipped_total += 1
                continue
            # 前のコマから −180〜+180° の範囲で変わったとして、つなぐ（走行ログの angle と同じく、何回回っても続く）
            angle = last[4] + angle_difference_deg(angle, last[4])
        skipped_in_row = 0
        track.append((item[0], item[0] / fps, x_mm, y_mm, angle))
    if skipped_total > 0:
        print(f"  ありえない動きをしたコマを {skipped_total} コマ捨てた（壁に隠れた、ほかの物を拾った、など）")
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
    margin_mm = CELL_MM / 2.0
    left_mm = -margin_mm
    bottom_mm = -margin_mm
    size_mm = MAZE_CELLS * CELL_MM + 2.0 * margin_mm
    scale = 1000.0 / size_mm                                    # 1mm が何画素か
    pixels = int(size_mm * scale)
    image = numpy.full((pixels, pixels, 3), 255, dtype=numpy.uint8)

    def to_px(x_mm, y_mm):
        """mm を図の画素に直す（図は上が北）"""
        return int((x_mm - left_mm) * scale), int((bottom_mm + size_mm - y_mm) * scale)

    for i in range(MAZE_CELLS + 1):
        line_mm = i * CELL_MM
        cv2.line(image, to_px(line_mm, 0.0), to_px(line_mm, MAZE_CELLS * CELL_MM), (200, 200, 200), 1)
        cv2.line(image, to_px(0.0, line_mm), to_px(MAZE_CELLS * CELL_MM, line_mm), (200, 200, 200), 1)
    for i in range(1, len(track)):
        cv2.line(image, to_px(track[i - 1][2], track[i - 1][3]), to_px(track[i][2], track[i][3]), (0, 0, 0), 2)
    for i in range(0, len(track), 10):
        x_mm, y_mm, angle = track[i][2], track[i][3], track[i][4]
        tip_x = x_mm - 15.0 * math.sin(math.radians(angle))
        tip_y = y_mm + 15.0 * math.cos(math.radians(angle))
        cv2.circle(image, to_px(x_mm, y_mm), 3, (0, 0, 220), -1)
        cv2.line(image, to_px(x_mm, y_mm), to_px(tip_x, tip_y), (0, 0, 220), 2)
    cv2.circle(image, to_px(track[0][2], track[0][3]), 5, (0, 160, 0), -1)
    cv2.imwrite(path, image)
    print(f"保存した: {path}（緑の点が最初）")


def print_track_summary(track):
    """始めと終わりの位置・向き、走った距離、いちばん速い所を出す"""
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


def run_track(path, thresh, fps_override):
    """走りの動画から軌跡を出して、CSV と図に保存する"""
    offset_path = folder_file(path, "camera_offset.json")
    if os.path.exists(offset_path):
        offset = load_json(offset_path, "offset")
    else:
        print("camera_offset.json がないので、マーカーのずれを 0 とします（先に offset をすると、回る中心の軌跡になる）")
        offset = {"marker_forward_mm": 0.0, "marker_left_mm": 0.0}
    found, fps = read_video_markers(path, thresh, fps_override)
    if len(found) < 2:
        print("機体のマーカーがほとんど見つかりません。--thresh を変えるか、確かめ用の写真を見てください", file=sys.stderr)
        sys.exit(1)
    track = make_track(offset, found, fps)
    base = os.path.splitext(path)[0]
    save_track_csv(base + "_track.csv", track)
    save_track_image(base + "_track.png", track)
    print_track_summary(track)


# ---------------------------------------------------------------------------
# はじめ
# ---------------------------------------------------------------------------

def read_options(args):
    """--fps と --thresh を取り出す。(残りの引数, fps, しきい値) を返す（なければ None・ふつうの値）"""
    rest = []
    fps = None
    thresh = DEFAULT_THRESH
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


def expand_name(name):
    """* を含む名前を、当てはまる最初のファイルの名前にする（Windows のコマンドプロンプトは広げてくれないので）"""
    if "*" not in name:
        return name
    matches = sorted(glob.glob(name))
    if len(matches) == 0:
        print(f"当てはまるファイルがありません: {name}", file=sys.stderr)
        sys.exit(1)
    return matches[0]


def main():
    args, fps, thresh = read_options(sys.argv[1:])
    if len(args) == 2 and args[0] == "lens":
        run_lens(expand_name(args[1]), fps)
    elif len(args) == 2 and args[0] == "offset":
        run_offset(expand_name(args[1]), thresh, fps)
    elif len(args) == 2 and args[0] == "track":
        run_track(expand_name(args[1]), thresh, fps)
    else:
        print("使い方:\n"
              "  python3 tools/camera_track.py lens   動画/lens.mp4    （レンズ。スマホと撮るモードごとに 1 回）\n"
              "  python3 tools/camera_track.py offset 動画/spin.mp4    （マーカーのずれ。その場 180° 旋回）\n"
              "  python3 tools/camera_track.py track  動画/run1.mp4    （軌跡）\n"
              "  オプション: --fps 240  --thresh 150", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
