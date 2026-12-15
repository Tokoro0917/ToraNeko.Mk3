#!/usr/bin/env python3
"""
track_sim_real.py (track_sim.py の拡張。2026-12-15)
実機の迷路(logs/ の _maze.txt)と、その最短の動きの並び(DIJK_PATH)から、仮想の最短走行を作る。

  python3 tools/track_sim_real.py 出力先 [場面の名前 …]     (名前を書かなければ全部。乱数の種は環境変数 SEED で変える)
  python3 tools/track_sim_real.py --list
  できたフォルダを node tools/track_check.js 出力先/ で調べる

センサ・ログの作り方は track_sim.py のまま(make_rows・write_log など、関数をそのまま使う)。
変えたのは：
  ・道：DIJK_PATH を、1 区画ずつの動き(半区画の直進 H・小回りの L・R)に戻して、区画の辺のまん中・区画のまん中の点をたどり、
        動きごとの直線どうしの交わる点を角にする(大回り 180° は 90° の角 2 つ)。角の半径は、となりの角と重ならないように縮める
  ・迷路：実機の _maze.txt の壁(見ていない壁は、ダイクストラと同じく壁ありにする)
  ・速さ：縦横の直線 v_max、斜めの直線 v_diag、ターンは min(v_turn, √(横の加速度 × 半径))
"""
import math
import os
import random
import sys

# 同じフォルダの track_sim.py を読めるようにする
TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOLS_DIR)
import track_sim as ts  # noqa: E402

LOGS = os.path.join(TOOLS_DIR, "..", "logs")

MAZES = {
    "A": "20261208-212201_maze.txt",   # goal (7,7) 斜め・V90 が多い(15 動き)
    "B": "20261110-210410_maze.txt",   # goal (7,7) 24 動き
    "C": "20261122-114636_maze.txt",   # goal (9,9) 長い斜め(斜め直進 8)・大回り 180°
}

SPEEDS = {
    "mid": {"v_max": 1500.0, "v_diag": 1200.0, "v_turn": 1000.0, "a_lat": 16000.0, "accel": 6000.0},
    "fast": {"v_max": 2000.0, "v_diag": 1500.0, "v_turn": 1250.0, "a_lat": 20000.0, "accel": 8000.0},
    "slow": {"v_max": 1000.0, "v_diag": 800.0, "v_turn": 800.0, "a_lat": 8000.0, "accel": 5000.0},
}

ERRORS = {
    "none": {},
    "perfect": {"gyro_noise_deg": 0.0, "dist_noise_mm": 0.0, "sin_amp_mm": 0.0, "turn_off_sd_mm": 0.0, "target": "grid"},
    "gyro101": {"gyro_scale": 1.01},
    "gyro102": {"gyro_scale": 1.02},
    "enc099": {"enc_scale": 0.99},
    "enc101": {"enc_scale": 1.01},
    "enc102": {"enc_scale": 1.02},
    "gb05": {"gyro_bias_dps": 0.5},
    "gbm1": {"gyro_bias_dps": -1.0},
    "R6": {"dist_bias_R_mm": 6.0},
    "mix1": {"gyro_scale": 1.02, "enc_scale": 1.02, "dist_bias_R_mm": 6.0},
    "mix2": {"gyro_scale": 1.01, "enc_scale": 0.99, "gyro_bias_dps": 0.5, "dist_bias_R_mm": 6.0},
    "mix3": {"gyro_scale": 1.02, "enc_scale": 0.99, "gyro_bias_dps": -1.0},
    "mix4": {"gyro_scale": 1.01, "enc_scale": 1.02, "gyro_bias_dps": 0.5, "dist_bias_R_mm": 6.0},
}


def scenario_list():
    names = []
    for maze in MAZES:
        for err in ERRORS:
            names.append((maze, "mid", err))
        for speed in ["fast", "slow"]:
            for err in ["none", "mix1", "mix2"]:
                names.append((maze, speed, err))
    return names


# ---------------------------------------------------------------------------
# 迷路を読む
# ---------------------------------------------------------------------------

def read_maze(path):
    size = 16
    goal = None
    rows = {}
    cols = {}
    lrows = {}
    lcols = {}
    dijk = None
    for line in open(path, encoding="utf8"):
        line = line.strip()
        if line.startswith("#BEGIN MAZE"):
            parts = dict(p.split("=") for p in line.split()[2:])
            size = int(parts.get("size", 16))
            goal = (int(parts.get("goal_x", size // 2 - 1)), int(parts.get("goal_y", size // 2 - 1)))
        fields = line.split()
        if len(fields) == 3 and fields[0] in ("ROW", "COL", "LROW", "LCOL"):
            table = {"ROW": rows, "COL": cols, "LROW": lrows, "LCOL": lcols}[fields[0]]
            table[int(fields[1])] = int(fields[2], 16)
        if line.startswith("DIJK_PATH:"):
            dijk = line[len("DIJK_PATH:"):].split()
    hwall = {}
    vwall = {}
    for y in range(size + 1):
        for x in range(size):
            wall = (rows.get(y, 0) >> x) & 1
            seen = (lrows.get(y, 0) >> x) & 1
            hwall[(x, y)] = bool(wall) or not seen   # 見ていない壁は、ダイクストラと同じく壁あり
    for x in range(size + 1):
        for y in range(size):
            wall = (cols.get(x, 0) >> y) & 1
            seen = (lcols.get(x, 0) >> y) & 1
            vwall[(x, y)] = bool(wall) or not seen
    return size, goal, hwall, vwall, dijk


# ---------------------------------------------------------------------------
# DIJK_PATH → 1 区画ずつの動き(H・L・R)
# ---------------------------------------------------------------------------

def opposite(turn):
    if turn == "L":
        return "R"
    return "L"


def to_raw(tokens):
    """動きの並び → [(名前, 真の向きの変わり, [H/L/R …]), …]"""
    out = []
    last = None
    for tok in tokens:
        side = None
        if "左" in tok:
            side = "L"
        if "右" in tok:
            side = "R"
        sign = 1
        if side == "R":
            sign = -1
        if tok.startswith("直進"):
            n = int(tok[2:])
            out.append((tok, 0, ["H"] * n))
        elif tok.startswith("斜め直進"):
            n = int(tok[4:])
            raw = []
            for _ in range(n):
                last = opposite(last)
                raw.append(last)
            out.append((tok, 0, raw))
        elif tok.startswith("大回り") and tok.endswith("180"):
            out.append((tok, 180 * sign, ["H", side, side, "H"]))
        elif tok.startswith("大回り"):
            out.append((tok, 90 * sign, ["H", side, "H"]))
        elif tok.startswith("斜め入り") and tok.endswith("135"):
            out.append((tok, 135 * sign, ["H", side, side]))
            last = side
        elif tok.startswith("斜め入り"):
            out.append((tok, 45 * sign, ["H", side]))
            last = side
        elif tok.startswith("V90"):
            assert side == opposite(last), tok
            out.append((tok, 90 * sign, [side, side]))
            last = side
        elif tok.startswith("斜め出") and tok.endswith("135"):
            assert side == opposite(last), tok
            out.append((tok, 135 * sign, [side, side, "H"]))
        elif tok.startswith("斜め出"):
            assert side == opposite(last), tok
            out.append((tok, 45 * sign, [side, "H"]))
        else:
            raise ValueError(tok)
    return out


DIRS = [(0, 1), (-1, 0), (0, -1), (1, 0)]   # 0 北・1 西・2 南・3 東(左回りに +1)


def walk_raw(raw):
    """(45, 0) 北向きから、H・L・R をたどった点の並びと、通った区画"""
    x = 45.0
    y = 0.0
    d = 0
    pts = [(x, y)]
    cells = [(0, 0)]
    for r in raw:
        fx, fy = DIRS[d]
        if r == "H":
            x = x + 45 * fx
            y = y + 45 * fy
        else:
            if r == "L":
                nd = (d + 1) % 4
            else:
                nd = (d + 3) % 4
            sx, sy = DIRS[nd]
            x = x + 45 * fx + 45 * sx
            y = y + 45 * fy + 45 * sy
            d = nd
        pts.append((x, y))
        # 辺のまん中にいるときは、向きの先の区画に入るところ
        cx = int(math.floor((x + 0.5 * DIRS[d][0]) / 90))
        cy = int(math.floor((y + 0.5 * DIRS[d][1]) / 90))
        if (cx, cy) != cells[-1]:
            cells.append((cx, cy))
    return pts, cells


def intersect(p, h, q, g):
    """点 p・向き h の直線と、点 q・向き g の直線の交わる点"""
    dx1, dy1 = ts.direction(h)
    dx2, dy2 = ts.direction(g)
    den = dx1 * dy2 - dy1 * dx2
    if abs(den) < 1e-9:
        raise ValueError("平行")
    t = ((q[0] - p[0]) * dy2 - (q[1] - p[1]) * dx2) / den
    return (p[0] + t * dx1, p[1] + t * dy1)


def build_points(tokens):
    motions = to_raw(tokens)
    raw = []
    ends = []
    for (_, _, r) in motions:
        raw = raw + r
        ends.append(len(raw))
    pts, cells = walk_raw(raw)
    # 直線(点と向き)を並べる
    lines = [((45.0, 35.0), 0.0)]
    corners = []   # (点, 角度, 好みの半径)
    heading = 0.0
    k_start = 0
    for (tok, dh, r), k_end in zip(motions, ends):
        if dh != 0:
            if abs(dh) == 180:
                side = r[1]
                mid = pts[k_start + 2]   # 1 つ目のターンを出た辺のまん中
                half = dh / 2
                line_mid = (mid, heading + half)
                corners.append((intersect(lines[-1][0], lines[-1][1], mid, heading + half), half, 45.0))
                heading = heading + dh
                line_out = (pts[k_end], heading)
                corners.append((intersect(mid, line_mid[1], pts[k_end], heading), half, 45.0))
                lines.append(line_mid)
                lines.append(line_out)
            else:
                new_heading = heading + dh
                c = intersect(lines[-1][0], lines[-1][1], pts[k_end], new_heading)
                if abs(dh) == 45:
                    radius = 90.0
                elif abs(dh) == 90 and tok.startswith("大回り"):
                    radius = 90.0
                elif abs(dh) == 90:
                    radius = 50.0   # V90
                else:
                    radius = 40.0   # 135
                corners.append((c, dh, radius))
                heading = new_heading
                lines.append((pts[k_end], heading))
        k_start = k_end
    end = pts[-1]
    # 角の手前・先の直線の長さ(接線の長さ)を、重ならないように縮める
    chain = [lines[0][0]] + [c[0] for c in corners] + [end]
    tangent = [0.0]
    for (c, a, rad) in corners:
        tangent.append(rad * math.tan(math.radians(abs(a)) / 2))
    tangent.append(0.0)
    for _ in range(50):
        changed = False
        for k in range(len(chain) - 1):
            seg = math.hypot(chain[k + 1][0] - chain[k][0], chain[k + 1][1] - chain[k][1])
            if tangent[k] + tangent[k + 1] > seg * 0.999:
                f = seg * 0.998 / (tangent[k] + tangent[k + 1])
                tangent[k] = tangent[k] * f
                tangent[k + 1] = tangent[k + 1] * f
                changed = True
        if not changed:
            break
    points = [(lines[0][0][0], lines[0][0][1], 0.0, 0.0)]
    for i, (c, a, rad) in enumerate(corners):
        r_use = tangent[i + 1] / math.tan(math.radians(abs(a)) / 2)
        points.append((c[0], c[1], float(a), r_use))
    points.append((end[0], end[1], 0.0, 0.0))
    return points, cells, heading


def sample_path_r(points):
    """track_sim.sample_path と同じ。円弧の点に、その角の半径 r と角度 ang を足す"""
    samples = ts.sample_path(points)
    corner_list = [(a, r) for (_, _, a, r) in points[1:-1] if a != 0.0]
    arc_index = -1
    last_seg = None
    for s in samples:
        if s["kind"] == "arc":
            if s["seg"] != last_seg:
                arc_index = arc_index + 1
                last_seg = s["seg"]
            s["r"] = corner_list[arc_index][1]
            s["ang"] = corner_list[arc_index][0]
    return samples


def speed_profile2(samples, p):
    n = len(samples)
    limit = []
    for s in samples:
        if s["kind"] == "arc":
            limit.append(min(p["v_turn"], math.sqrt(p["a_lat"] * s["r"])))
        elif s["kind"] == "diag":
            limit.append(p["v_diag"])
        else:
            limit.append(p["v_max"])
    v = [0.0] * n
    for k in range(1, n):
        ds = samples[k]["st"] - samples[k - 1]["st"]
        v[k] = min(limit[k], math.sqrt(v[k - 1] ** 2 + 2 * p["accel"] * ds))
    v[n - 1] = 0.0
    for k in range(n - 2, -1, -1):
        ds = samples[k + 1]["st"] - samples[k]["st"]
        v[k] = min(v[k], math.sqrt(v[k + 1] ** 2 + 2 * p["accel"] * ds))
    t = 0.0
    for k in range(n):
        if k > 0:
            ds = samples[k]["st"] - samples[k - 1]["st"]
            t = t + 2 * ds / max(1e-6, v[k] + v[k - 1])
        samples[k]["t"] = t
        samples[k]["v"] = v[k]


def check_walls(samples, hwall, vwall, size):
    """計画の線が壁を横切らないか"""
    last = None
    for s in samples:
        cell = ts.cell_of(s["x"], s["y"])
        if last is not None and cell != last:
            a = last
            b = cell
            blocked = None
            if a[0] == b[0] and b[1] == a[1] + 1:
                blocked = hwall[(a[0], b[1])]
            elif a[0] == b[0] and b[1] == a[1] - 1:
                blocked = hwall[(a[0], a[1])]
            elif a[1] == b[1] and b[0] == a[0] + 1:
                blocked = vwall[(b[0], a[1])]
            elif a[1] == b[1] and b[0] == a[0] - 1:
                blocked = vwall[(a[0], a[1])]
            else:
                raise ValueError("柱の上を通った %s → %s" % (a, b))
            if blocked:
                raise ValueError("壁を横切った %s → %s" % (a, b))
        last = cell


def run(maze_key, speed_key, err_key, out_dir, index):
    name = "%s_%s_%s" % (maze_key, speed_key, err_key)
    size, goal, hwall, vwall, dijk = read_maze(os.path.join(LOGS, MAZES[maze_key]))
    p = dict(ts.DEFAULTS)
    p.update(SPEEDS[speed_key])
    p.update(ERRORS[err_key])
    p["maze_size"] = size
    p["seed"] = int(os.environ.get("SEED", "1"))
    rng = random.Random(p["seed"])
    points, cells, _ = build_points(dijk)
    samples = sample_path_r(points)
    check_walls(samples, hwall, vwall, size)
    ts.lateral_offsets(samples, p, rng)
    ts.true_path(samples)
    speed_profile2(samples, p)
    rows, truth = ts.make_rows(samples, hwall, vwall, p, rng)
    hh = 10 + index // 60
    mm = index % 60
    stamp_log = "20261216-%02d%02d30" % (hh, mm)
    stamp_maze = "20261216-%02d%02d29" % (hh, mm)
    count, full = ts.write_log(os.path.join(out_dir, stamp_log + "_log.txt"), rows, p, "sim-" + name)
    ts.write_truth(os.path.join(out_dir, stamp_log + "_truth.csv"), truth, count)
    ts.write_maze(os.path.join(out_dir, stamp_maze + "_maze.txt"), hwall, vwall, size, goal)
    gap = ts.clearance_check(samples, hwall, vwall, size)
    end_cell = ts.cell_of(truth[count - 1]["x_true"], truth[count - 1]["y_true"])
    vmax = max(r["v_target"] for r in rows)
    print("%-16s %s  %4d 行 full=%d %.2f 秒 長さ %.0fmm 最高 %.0fmm/s 終わり %s (ゴール %s) 壁とのすきま最小 %.1fmm" % (
        name, stamp_log, count, full, samples[-1]["t"], samples[-1]["st"], vmax, end_cell, goal, gap))


def main():
    names = scenario_list()
    if sys.argv[1] == "--list":
        for i, n in enumerate(names):
            print(i, "_".join(n))
        return
    out_dir = sys.argv[1]
    os.makedirs(out_dir, exist_ok=True)
    wanted = sys.argv[2:]
    for i, n in enumerate(names):
        if wanted and "_".join(n) not in wanted:
            continue
        run(n[0], n[1], n[2], out_dir, i)


if __name__ == "__main__":
    main()
