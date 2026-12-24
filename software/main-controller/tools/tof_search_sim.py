"""tools/tof_search_sim.py（使い方：python3 tof_search_sim.py 60   … 迷路の数。60 個で数分かかる）
前だけ見る ToF があると、探索（足立法）がどれだけ速くなるかを試算する（区画ごとにまねする）。

まねするもの（ToraNeko.Mk3 の App/maze/search.c・App/config/run_params.h に合わせた）
  - 足立法：まだ見ていない壁は「ない」とみなして歩数マップを作り、前 → 左 → 右 → 後ろ の順で歩数の小さい方へ
  - 壁の見え方：区画に入ると、その区画の前・左・右の壁がわかる（壁センサ）
  - ToF：前の壁に加えて、まっすぐ前の区画の境目を R 個目まで見る（壁があればそこまで）
  - 時間：探索 300mm/s（1 区画 0.3 秒、スラロームも 0.3 秒とする）、
          U ターン：止まる 0.3 + 待つ 0.1 + 前壁合わせ 0.5（前に壁があるとき）+ その場 180° 0.35 + 動き出す 0.3 秒
          速く走る所：300 → 600mm/s、2000mm/s²（既知区間加速と同じ）。2 区画以上まっすぐで、境目が全部わかっているとき
  - 速く走っている途中で、予想と違って曲がることになったら、止まって曲がり直すとして 1.2 秒足す
"""
import random, sys, math
from collections import deque

SIZE = 32
N, E, S, W = 0, 1, 2, 3
DX = [0, 1, 0, -1]
DY = [1, 0, -1, 0]

# ---------------- 迷路を作る（gen_maze.py と同じ穴掘り法。straight で、まっすぐ続きやすくする） ----------------
def make_maze(seed, goal, loop_ratio=0.10, straight=0.0):
    rnd = random.Random(seed)
    gx, gy, gw, gh = goal
    wall = {}   # (x, y, d) -> True/False（区画の中から見た d の向きの壁）
    def setw(x, y, d, v):
        wall[(x, y, d)] = v
        nx, ny = x + DX[d], y + DY[d]
        if 0 <= nx < SIZE and 0 <= ny < SIZE:
            wall[(nx, ny, (d + 2) % 4)] = v
    for x in range(SIZE):
        for y in range(SIZE):
            for d in range(4):
                wall[(x, y, d)] = True
    visited = [[False] * SIZE for _ in range(SIZE)]
    stack = [(0, 0, N)]
    visited[0][0] = True
    while stack:
        x, y, last = stack[-1]
        cand = [d for d in range(4) if 0 <= x + DX[d] < SIZE and 0 <= y + DY[d] < SIZE and not visited[x + DX[d]][y + DY[d]]]
        if not cand:
            stack.pop(); continue
        if last in cand and rnd.random() < straight:
            d = last
        else:
            d = rnd.choice(cand)
        setw(x, y, d, False)
        nx, ny = x + DX[d], y + DY[d]
        visited[nx][ny] = True
        stack.append((nx, ny, d))
    for x in range(SIZE):
        for y in range(SIZE):
            for d in (N, E):
                nx, ny = x + DX[d], y + DY[d]
                if 0 <= nx < SIZE and 0 <= ny < SIZE and wall[(x, y, d)] and rnd.random() < loop_ratio:
                    setw(x, y, d, False)
    for x in range(gx, gx + gw):
        for y in range(gy, gy + gh):
            for d in (N, E):
                nx, ny = x + DX[d], y + DY[d]
                if gx <= nx < gx + gw and gy <= ny < gy + gh:
                    setw(x, y, d, False)
    setw(0, 0, E, True)
    setw(0, 0, N, False)
    return wall

# ---------------- 探索のまね ----------------
class Explorer:
    def __init__(self, true_wall, goal, tof_r=0, accel='none', vmax=600.0, amax=2000.0):
        self.tw = true_wall
        self.goal = goal
        self.tof_r = tof_r          # ToF で見える境目の数（0 なら ToF なし）。前の壁（1 個目）も数える
        self.accel = accel          # 'none'：速く走らない、'known'：通った区画だけ、'tof'：境目がわかっていれば
        self.known = {}             # (x, y, d) -> True/False（わかった壁）
        self.visited = set()
        for i in range(SIZE):       # 外周の壁はわかっている
            self.setk(i, 0, S, True); self.setk(i, SIZE - 1, N, True)
            self.setk(0, i, W, True); self.setk(SIZE - 1, i, E, True)
        self.vmax = vmax; self.amax = amax
        self.time = 0.0
        self.moves = 0
        self.emergency = 0

    def setk(self, x, y, d, v):
        self.known[(x, y, d)] = v
        nx, ny = x + DX[d], y + DY[d]
        if 0 <= nx < SIZE and 0 <= ny < SIZE:
            self.known[(nx, ny, (d + 2) % 4)] = v

    def sense(self, x, y, h):
        self.visited.add((x, y))
        for d in (h, (h + 1) % 4, (h + 3) % 4):
            self.setk(x, y, d, self.tw[(x, y, d)])
        if self.tof_r > 0:
            cx, cy = x, y
            for k in range(self.tof_r):
                w = self.tw[(cx, cy, h)]
                self.setk(cx, cy, h, w)
                if w:
                    break
                cx, cy = cx + DX[h], cy + DY[h]
                if not (0 <= cx < SIZE and 0 <= cy < SIZE):
                    break

    def step_map(self, targets):
        INF = 10 ** 6
        st = [[INF] * SIZE for _ in range(SIZE)]
        q = deque()
        for (x, y) in targets:
            st[x][y] = 0; q.append((x, y))
        while q:
            x, y = q.popleft()
            for d in range(4):
                if self.known.get((x, y, d), False):
                    continue
                nx, ny = x + DX[d], y + DY[d]
                if 0 <= nx < SIZE and 0 <= ny < SIZE and st[nx][ny] > st[x][y] + 1:
                    st[nx][ny] = st[x][y] + 1; q.append((nx, ny))
        return st

    def decide(self, st, x, y, h):
        INF = 10 ** 6
        def toward(d):
            if self.known.get((x, y, d), False):
                return INF
            nx, ny = x + DX[d], y + DY[d]
            if not (0 <= nx < SIZE and 0 <= ny < SIZE):
                return INF
            return st[nx][ny]
        order = [h, (h + 3) % 4, (h + 1) % 4, (h + 2) % 4]   # 前 → 左 → 右 → 後ろ
        vals = [toward(d) for d in order]
        m = min(vals)
        if m >= INF:
            return None
        return order[vals.index(m)]

    def boundary_known_open(self, x, y, h):
        return self.known.get((x, y, h)) is False

    def straight_run_time(self, n):
        """300mm/s で入り、600 まで上げて 300 に戻す n 区画のまっすぐの時間"""
        L = 90.0 * n; v0, v1, a = 300.0, self.vmax, self.amax
        d_acc = (v1 * v1 - v0 * v0) / (2 * a)
        if L >= 2 * d_acc:
            return 2 * (v1 - v0) / a + (L - 2 * d_acc) / v1
        vp = math.sqrt(v0 * v0 + a * L)
        return 2 * (vp - v0) / a

    def run_to(self, start, h, targets):
        x, y = start
        tset = set(targets)
        while True:
            self.sense(x, y, h)
            if (x, y) in tset:
                return (x, y), h
            if self.moves > 3000:
                raise RuntimeError('動きすぎ')
            st = self.step_map(targets)
            d = self.decide(st, x, y, h)
            if d is None:
                raise RuntimeError('道がない')
            if d == h:
                # まっすぐ。今わかっていることで、この先もまっすぐ行くと予想できる区画の数
                k = self.predict_straight(st, x, y, h, tset)
                if self.accel != 'none' and k >= 2:
                    x, y, h = self.fast_straight(x, y, h, k, targets, tset)
                    continue
                self.time += 0.3
            elif d == (h + 2) % 4:
                front_wall = self.known.get((x, y, h), False)
                self.time += 0.3 + 0.1 + (0.5 if front_wall else 0.0) + 0.35 + 0.3
            else:
                self.time += 0.3
            h = d
            x, y = x + DX[h], y + DY[h]
            self.moves += 1

    def predict_straight(self, st, x, y, h, tset):
        k = 0
        cx, cy = x, y
        while True:
            if not self.boundary_known_open(cx, cy, h):
                break
            nx, ny = cx + DX[h], cy + DY[h]
            if self.accel == 'known' and (nx, ny) not in self.visited:
                break
            k += 1
            cx, cy = nx, ny
            if (cx, cy) in tset:
                break
            if self.decide(st, cx, cy, h) != h:
                break
        return k

    def fast_straight(self, x, y, h, k, targets, tset):
        """k 区画を速く走る。途中で予想と違う動きになったら、そこで止まって曲がり直す"""
        for i in range(1, k + 1):
            x, y = x + DX[h], y + DY[h]
            self.moves += 1
            if i == k:
                break
            self.sense(x, y, h)
            if (x, y) in tset:
                self.time += self.straight_run_time(i)
                return x, y, h
            st = self.step_map(targets)
            if self.decide(st, x, y, h) != h:
                self.time += self.straight_run_time(i) + 1.2
                self.emergency += 1
                return x, y, h
        self.time += self.straight_run_time(k)
        return x, y, h


def explore(true_wall, goal, tof_r, accel, vmax=600.0, amax=2000.0):
    gx, gy, gw, gh = goal
    gcells = [(x, y) for x in range(gx, gx + gw) for y in range(gy, gy + gh)]
    ex = Explorer(true_wall, goal, tof_r, accel, vmax, amax)
    pos, h = ex.run_to((0, 0), N, gcells)
    t_go = ex.time
    ex.run_to(pos, h, [(0, 0)])
    return t_go, ex.time, ex.moves, ex.emergency


if __name__ == '__main__':
    goal = (15, 15, 2, 2)  # 32×32 のまん中の 2×2（全日本などと同じ置き方の例）
    configs = [
        ('ToF なし・速く走らない（モード0 No.1）', 0, 'none'),
        ('ToF なし・既知区間加速', 0, 'known'),
        ('ToF 2 境目・地図に入れるだけ', 2, 'none'),
        ('ToF 3 境目・地図に入れるだけ', 3, 'none'),
        ('ToF 2 境目・わかった所は速く', 2, 'tof'),
        ('ToF 3 境目・わかった所は速く', 3, 'tof'),
        ('ToF 4 境目・わかった所は速く', 4, 'tof'),
        ('ToF 3 境目・速く（1000mm/s・4000）', 3, 'tof', 1000.0, 4000.0),
        ('ToF なし・既知区間加速（1000・4000）', 0, 'known', 1000.0, 4000.0),
    ]
    kinds = [('曲がりくねった迷路（穴掘り法）', 0.0), ('まっすぐが長めの迷路', 0.6)]
    n_maze = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    for kname, straight in kinds:
        print(f'== {kname}（{n_maze} 個、32×32、ゴール 2×2 まん中、往復） ==')
        base = None
        rows = []
        for cfg in configs:
            name, r, acc = cfg[0], cfg[1], cfg[2]
            vm, am = (cfg[3], cfg[4]) if len(cfg) > 3 else (600.0, 2000.0)
            go = rt = mv = em = 0.0
            for seed in range(n_maze):
                w = make_maze(1000 + seed, goal, 0.10, straight)
                a, b, c, e = explore(w, goal, r, acc, vm, am)
                go += a; rt += b; mv += c; em += e
            go /= n_maze; rt /= n_maze; mv /= n_maze; em /= n_maze
            if base is None:
                base = rt
            rows.append((name, go, rt, mv, em, rt / base))
        for name, go, rt, mv, em, ratio in rows:
            print(f'  {name:28s} 行き {go:6.1f}s  往復 {rt:6.1f}s（{ratio*100:5.1f}%）  動いた区画 {mv:6.0f}  急に曲がった {em:4.1f} 回')
