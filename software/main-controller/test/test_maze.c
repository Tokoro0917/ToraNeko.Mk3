/*
 * test_maze.c
 * 迷路（App/maze/）と探索走行（App/sys/explore.c）の PC 上でのテスト。実機がなくても動く
 *
 * ビルドと実行（このフォルダで）:  make
 *
 * テストの内容（番号は表示の [ ] の番号。実行する順番は main() のとおり）:
 *   1. 壁の地図（maze_map）の基本動作。フェイルセーフで止まったときに、最後の 5 区画ぶんを戻せるか
 *   2. 歩数マップ（search）の基本動作
 *   3. 既知区間の経路（path_make_known）：小さな迷路で、正しい動きの並びになるか
 *   4. 探索のシミュレーション：テスト用の迷路（mazes フォルダの .txt）を、壁を知らない状態から
 *      足立法で スタート → ゴール → スタート と走り、ちゃんと帰ってこられるかを調べる。
 *      既知区間の経路を使って走っても、1 区画ずつ走ったときと同じところに着くかも調べる
 *   5. 最短経路（path_make_shortest）：何もない迷路と、探索したあとの迷路で、
 *      大回り・斜めを使った経路が壁を通らずにゴールに着くか
 *   6. 未知壁探索（KOGUMA のモード0 No.6・No.7 の考え方）：ゴールに着いたあと最短経路の上の見ていない壁を見に行く。
 *      見に行く壁がなくなった時点の最短経路が、全部の壁を知っているときと同じ速さになるか。
 *      ここでは search.c の関数を使って流れをまねる（既知区間の経路を使って走るので、explore.c とは走り方が違う。
 *      explore.c そのものは 9 で調べる）
 *   7. ランダムな迷路（たくさん）：全部の壁を知っているときの最短経路が、どれも壁を通らずにゴールに着くか
 *   8. ダイクストラの答えが本当の最短か：時間はかかるが確実な方法（総当たりに近い計算）で求めたコストと比べる。
 *      比べる計算は dijkstra.c の「動きの決まり」（どの向きに進めるか）をそのまま使うので、調べられるのは
 *      「探し方が最短か」だけ（動きの決まりが正しいかは 7 で調べる）
 *   9. 探索走行（sys/explore.c）：本当の迷路の上を動く「仮の機体」で、往復・片道・未知壁探索を走らせる。
 *      止まる場所（往復・片道は U ターンと最後だけ。未知壁探索は止まった回数を、前に確かめた回数と比べる）・
 *      Flash に保存する場所と中身・最後の位置・記録した壁が正しいか、未知壁探索のあとの最短経路が
 *      全部の壁を知っているときと同じ速さか、フェイルセーフで止まったときに最後の 5 区画ぶんを戻して保存し、
 *      続きから探索できるか（止まる途中でぶつかったとき、前の走行で記録した区画を戻さないことも）を調べる
 *  10. 最短走行の大回り・斜め（sys/shortest.c の No.4・5）を仮の機体で走らせる
 *  11. ターンごとの時間のコスト（dijkstra_set_time_cost_diagonal。KOGUMA の #100）：
 *      見つけた道を動きにしたときの時間の見積もりが、報告したコストと同じか。ほかのコストで選んだ道より遅くないか。
 *      小さな迷路（6×6・7×6）で道を全部数え上げて、一番速い道と同じコストか。ダイクストラ 1 回の時間（PC）も表示する
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "maze/dijkstra.h"
#include "maze/maze_map.h"
#include "maze/path.h"
#include "maze/search.h"
#include "ctrl/run.h"
#include "ctrl/trajectory.h"
#include "ctrl/wall_ctrl.h"
#include "drv/timebase.h"
#include "sys/explore.h"
#include "sys/failsafe.h"
#include "sys/flash.h"
#include "sys/goal.h"
#include "sys/shortest.h"
#include "config/run_params.h"
#include "config/turn_params.h"

/* ダイクストラの中だけで使う関数（move_from など）を、8 のテストで使うため、dijkstra.c をファイルごと取り込む。
 * そのため Makefile では dijkstra.c を別にコンパイルしない */
#include "maze/dijkstra.c"
#include "drv/irq.h"

/* 割り込みを止める・戻す（drv/irq.h）。PC では割り込みがないので、何もしない */
void irq_disable(void)
{
}

void irq_enable(void)
{
}

/* ---------------------------------------------------------------------------
 * テスト結果の数え方
 * ------------------------------------------------------------------------- */

static int s_fail_count = 0;

/* ok が false なら失敗として数え、message を表示する */
static void check(bool ok, const char *message)
{
  if (!ok) {
    s_fail_count = s_fail_count + 1;
    printf("  失敗: %s\n", message);
  }
}

/* ---------------------------------------------------------------------------
 * 本当の迷路（テストの答え）
 * mazes フォルダの .txt を読み込んで、どこに壁があるかを覚えておく
 * ------------------------------------------------------------------------- */

static bool s_true_wall[MAZE_SIZE][MAZE_SIZE][4];  /* [x][y][向き] 壁があれば true */
static int s_goal_x;       /* ゴールの左下の x */
static int s_goal_y;       /* ゴールの左下の y */
static int s_goal_width;   /* ゴールの幅 [区画] */
static int s_goal_height;  /* ゴールの高さ [区画] */

/* テキストの迷路ファイルを読み込む。読めたら true */
static bool load_maze_file(const char *path)
{
  /* ファイルの 1 行は 「o---」が MAZE_SIZE 個 + 「o」= 4 * MAZE_SIZE + 1 文字 */
  static char lines[2 * MAZE_SIZE + 1][4 * MAZE_SIZE + 8];

  FILE *file = fopen(path, "r");
  if (file == NULL) {
    printf("  ファイルが開けない: %s\n", path);
    return false;
  }
  for (int row = 0; row < 2 * MAZE_SIZE + 1; row++) {
    if (fgets(lines[row], sizeof(lines[row]), file) == NULL) {
      printf("  ファイルの行が足りない: %s\n", path);
      fclose(file);
      return false;
    }
  }
  fclose(file);

  int goal_min_x = MAZE_SIZE;
  int goal_min_y = MAZE_SIZE;
  int goal_max_x = -1;
  int goal_max_y = -1;

  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      /* ファイルの上の行ほど y が大きい。区画 (x, y) の中身がある行と列 */
      int cell_row = 2 * (MAZE_SIZE - 1 - y) + 1;
      int cell_col = 4 * x + 2;

      s_true_wall[x][y][DIR_NORTH] = (lines[cell_row - 1][cell_col] == '-');
      s_true_wall[x][y][DIR_SOUTH] = (lines[cell_row + 1][cell_col] == '-');
      s_true_wall[x][y][DIR_WEST] = (lines[cell_row][cell_col - 2] == '|');
      s_true_wall[x][y][DIR_EAST] = (lines[cell_row][cell_col + 2] == '|');

      if (lines[cell_row][cell_col] == 'G') {
        if (x < goal_min_x) {
          goal_min_x = x;
        }
        if (y < goal_min_y) {
          goal_min_y = y;
        }
        if (x > goal_max_x) {
          goal_max_x = x;
        }
        if (y > goal_max_y) {
          goal_max_y = y;
        }
      }
    }
  }

  if (goal_max_x < 0) {
    printf("  ゴール（G）が見つからない: %s\n", path);
    return false;
  }
  s_goal_x = goal_min_x;
  s_goal_y = goal_min_y;
  s_goal_width = goal_max_x - goal_min_x + 1;
  s_goal_height = goal_max_y - goal_min_y + 1;
  return true;
}

/* ---------------------------------------------------------------------------
 * 1. 壁の地図のテスト
 * ------------------------------------------------------------------------- */

static void test_maze_map(void)
{
  printf("[1] 壁の地図\n");
  maze_map_init();

  check(maze_map_get_wall(0, 0, DIR_EAST) == WALL_EXIST, "スタートの東は壁");
  check(maze_map_get_wall(0, 0, DIR_NORTH) == WALL_NONE, "スタートの北は開いている");
  check(maze_map_get_wall(0, 0, DIR_SOUTH) == WALL_EXIST, "スタートの南（外周）は壁");
  check(maze_map_get_wall(5, MAZE_SIZE - 1, DIR_NORTH) == WALL_EXIST, "北の外周は壁");
  check(maze_map_get_wall(5, 5, DIR_NORTH) == WALL_UNKNOWN, "中の壁は最初は「まだ見ていない」");
  check(maze_map_is_visited(0, 0), "スタートは見たことにする");
  check(!maze_map_is_visited(5, 5), "ほかの区画はまだ見ていない");

  /* 片側から書くと、隣の区画から見ても同じになる */
  maze_map_set_wall(5, 5, DIR_NORTH, WALL_EXIST);
  check(maze_map_get_wall(5, 6, DIR_SOUTH) == WALL_EXIST, "(5,5) の北 = (5,6) の南");
  maze_map_set_wall(5, 5, DIR_WEST, WALL_NONE);
  check(maze_map_get_wall(4, 5, DIR_EAST) == WALL_NONE, "(5,5) の西 = (4,5) の東");

  /* 外周の壁は消せない */
  maze_map_set_wall(0, 0, DIR_WEST, WALL_NONE);
  check(maze_map_get_wall(0, 0, DIR_WEST) == WALL_EXIST, "外周の壁は消えない");

  /* スタート区画の東の壁（規則で必ずある）も消せない */
  maze_map_set_wall(0, 0, DIR_EAST, WALL_NONE);
  check(maze_map_get_wall(0, 0, DIR_EAST) == WALL_EXIST, "スタートの東の壁は消えない");
  check(maze_map_get_wall(1, 0, DIR_WEST) == WALL_EXIST, "(1,0) から見たスタートの東の壁も消えない");

  /* センサで見た壁は足すだけで、1 回「見えなかった」だけでは消えない（KOGUMA と同じ） */
  maze_map_record_walls(3, 3, DIR_NORTH, true, false, false);
  check(maze_map_get_wall(3, 3, DIR_NORTH) == WALL_EXIST, "見えた前の壁は「あり」");
  check(maze_map_get_wall(3, 3, DIR_WEST) == WALL_NONE, "見えなかった左の壁は「なし」");
  maze_map_record_walls(3, 3, DIR_NORTH, false, true, false);
  check(maze_map_get_wall(3, 3, DIR_NORTH) == WALL_EXIST, "一度見えた壁は、あとで見えなくても消えない");
  check(maze_map_get_wall(3, 3, DIR_WEST) == WALL_EXIST, "「なし」だった壁も、あとで見えたら「あり」になる");

  /* 向きを変える */
  check(maze_turn_left(DIR_NORTH) == DIR_WEST, "北の左は西");
  check(maze_turn_right(DIR_WEST) == DIR_NORTH, "西の右は北");
  check(maze_turn_back(DIR_EAST) == DIR_WEST, "東の後ろは西");
}

/* 最後に壁を記録した 5 区画ぶんを戻す（フェイルセーフで止まったとき） */
static void test_undo_recent_cells(void)
{
  printf("[1] 壁の地図：最後の %d 区画ぶんを戻す\n", MAZE_UNDO_CELL_COUNT);

  /* 1. スタートから北へ 7 区画進んだとする。左（西）は外周、右（東）は壁なし、前も壁なし */
  maze_map_init();
  for (int y = 1; y <= 7; y++) {
    maze_map_record_walls(0, y, DIR_NORTH, false, true, false);
  }
  maze_map_undo_recent_cells();
  /* 古い 2 区画 (0,1)・(0,2) は残り、新しい 5 区画 (0,3)〜(0,7) は記録する前に戻る */
  check(maze_map_is_visited(0, 1) && maze_map_is_visited(0, 2), "古い 2 区画は入ったことのあるまま");
  check(maze_map_get_wall(0, 2, DIR_EAST) == WALL_NONE, "古い区画の壁は残る");
  check(maze_map_get_wall(0, 2, DIR_NORTH) == WALL_NONE, "古い区画 (0,2) で見た前の壁（= (0,3) の南）は残る");
  check(!maze_map_is_visited(0, 3) && !maze_map_is_visited(0, 7), "新しい 5 区画は入ったことのない区画に戻る");
  check(maze_map_get_wall(0, 3, DIR_EAST) == WALL_UNKNOWN, "新しい区画の壁は「まだ見ていない」に戻る");
  check(maze_map_get_wall(1, 5, DIR_WEST) == WALL_UNKNOWN, "隣の区画から見た同じ壁も戻る");
  check(maze_map_get_wall(0, 7, DIR_NORTH) == WALL_UNKNOWN, "いちばん新しい区画の前の壁も戻る");
  check(maze_map_get_wall(0, 5, DIR_WEST) == WALL_EXIST, "外周の壁は「あり」のまま");

  /* 2. 続けてもう一度戻しても、何も変わらない（覚えている区画はもうない） */
  maze_map_undo_recent_cells();
  check(maze_map_is_visited(0, 2), "2 回目は何も戻さない");

  /* 3. 同じ区画を 2 回記録した（2 回目で前の壁が見えた）ときは、1 回目の前の状態まで戻る */
  maze_map_init();
  maze_map_record_walls(5, 5, DIR_NORTH, false, false, false);
  maze_map_record_walls(5, 5, DIR_NORTH, true, false, false);
  check(maze_map_get_wall(5, 5, DIR_NORTH) == WALL_EXIST, "2 回目の記録で前の壁が「あり」");
  maze_map_undo_recent_cells();
  check(maze_map_get_wall(5, 5, DIR_NORTH) == WALL_UNKNOWN, "2 回とも戻り、「まだ見ていない」になる");
  check(maze_map_get_wall(5, 6, DIR_SOUTH) == WALL_UNKNOWN, "(5,6) から見た同じ壁も戻る");
  check(!maze_map_is_visited(5, 5), "入ったことのない区画に戻る");

  /* 4. 探索を始めるときに忘れた区画は、戻さない */
  maze_map_init();
  maze_map_record_walls(0, 1, DIR_NORTH, false, true, true);
  maze_map_clear_recent_cells();
  maze_map_record_walls(0, 2, DIR_NORTH, true, true, false);
  maze_map_undo_recent_cells();
  check(maze_map_get_wall(0, 1, DIR_EAST) == WALL_EXIST, "忘れる前に記録した区画は戻さない");
  check(maze_map_is_visited(0, 1), "忘れる前に記録した区画は入ったことのあるまま");
  check(maze_map_get_wall(0, 2, DIR_NORTH) == WALL_UNKNOWN, "忘れたあとに記録した区画は戻す");
}

/* ---------------------------------------------------------------------------
 * 2. 歩数マップのテスト
 * ------------------------------------------------------------------------- */


/* スタート区画と、その北の (0,1) を壁で囲む（閉じ込められたときのテスト用。スタート区画の北の壁は規則で必ず開いているので、
 * (0,1) の北と東をふさいで、2 区画から出られないようにする。西は外周） */
static void close_start_area(void)
{
  maze_map_set_wall(0, 1, DIR_NORTH, WALL_EXIST);
  maze_map_set_wall(0, 1, DIR_EAST, WALL_EXIST);
}

/* 全面探索で、3 方向が壁の区画（行き止まり）を塞ぐ。塞いだ区画のとなりも 3 方向が壁になれば塞ぐ（連鎖） */
static void test_dead_ends(void)
{
  printf("[2] 歩数マップ：全面探索で、行き止まりを塞ぐ（連鎖する）\n");
  maze_map_init();
  /* (5, 5)〜(5, 7) の、北へのびる行き止まりの通路を作る。入口は (5, 4) との境目（まだ見ていない）。
   * 通路の東西は壁、いちばん奥の (5, 7) の北も壁。通路の中の南北の境目は、まだ見ていない */
  for (int y = 5; y <= 7; y++) {
    maze_map_set_wall(5, y, DIR_EAST, WALL_EXIST);
    maze_map_set_wall(5, y, DIR_WEST, WALL_EXIST);
  }
  maze_map_set_wall(5, 7, DIR_NORTH, WALL_EXIST);
  /* ゴール (10, 10) も、3 方向を壁にしておく（ゴールは塞がない） */
  maze_map_set_wall(10, 10, DIR_EAST, WALL_EXIST);
  maze_map_set_wall(10, 10, DIR_WEST, WALL_EXIST);
  maze_map_set_wall(10, 10, DIR_NORTH, WALL_EXIST);
  /* 外周の角 (31, 0) は、外周の 2 枚と、北に 1 枚で行き止まり */
  maze_map_set_wall(MAZE_SIZE - 1, 0, DIR_NORTH, WALL_EXIST);

  search_set_target_unknown_cells(10, 10, 1, 1);
  search_update_step_map();  /* 全面探索のときは、歩数マップを作るときに塞ぎ直す */
  check(search_is_dead_end(5, 7), "いちばん奥の (5,7) は、3 方向が壁なので塞ぐ");
  check(search_is_dead_end(5, 6), "(5,6) は、2 方向が壁で、奥の (5,7) を塞いだので、連鎖して塞ぐ");
  check(search_is_dead_end(5, 5), "(5,5) も、連鎖して塞ぐ");
  check(!search_is_dead_end(5, 4), "通路の入口の手前 (5,4) は、塞いだ側が 1 つだけなので塞がない");
  check(!search_is_in_target(5, 6), "塞いだ区画は、まだ見ていない壁があっても目的地にしない");
  check(search_is_in_target(5, 4), "塞いでいない区画は、まだ見ていない壁があれば目的地");
  check(search_is_dead_end(MAZE_SIZE - 1, 0), "外周の壁も数える（角の (31,0) は、外周の 2 枚と北の 1 枚で塞ぐ）");
  check(!search_is_dead_end(10, 10), "ゴールは、3 方向が壁でも塞がない");
  check(!search_is_dead_end(0, 0), "スタートは、3 方向が壁でも塞がない");
  check(search_get_step(5, 7) != STEP_MAX, "塞いだ区画も歩数マップでは通れるままにする（中にいても出てこられる）");

  /* 通路の入口に壁があるとわかったら、(5,4) 側からは入れない。(5,4) の南と東も壁なら、(5,4) も連鎖して塞ぐ */
  maze_map_set_wall(5, 4, DIR_SOUTH, WALL_EXIST);
  maze_map_set_wall(5, 4, DIR_EAST, WALL_EXIST);
  search_update_step_map();
  check(search_is_dead_end(5, 4), "(5,4) は、南・東の壁と、北の塞いだ (5,5) で 3 方向になるので塞ぐ");
  check(!search_is_dead_end(4, 4), "その先の (4,4) は塞がない");

  /* 全面探索でないとき（目的地が長方形）は、塞ぎ直さない（塞いだ区画も目的地になりうる） */
  search_set_target(5, 6, 1, 1);
  check(search_is_in_target(5, 6), "全面探索でないときは、塞いだ区画も目的地にできる");
}

static void test_step_map(void)
{
  printf("[2] 歩数マップ\n");
  maze_map_init();

  /* 壁を何も見ていない迷路で、目的地 (3, 2) までの歩数は、縦横の距離の合計になる。
   * ただしスタートの東は壁なので、(0,0) からは北に回る必要がある（それでも距離は同じ） */
  search_set_target(3, 2, 1, 1);
  search_update_step_map();
  check(search_get_step(3, 2) == 0, "目的地は 0");
  check(search_get_step(0, 0) == 5, "(0,0) から (3,2) は 5 区画");
  check(search_get_step(3, 5) == 3, "(3,5) から (3,2) は 3 区画");

  /* 目的地の真下の道に壁を置くと、回り道の分だけ増える */
  maze_map_set_wall(3, 2, DIR_SOUTH, WALL_EXIST);
  search_update_step_map();
  check(search_get_step(3, 1) == 3, "(3,1) は真上に壁があるので、横から回って 3 区画");

  /* 歩数が小さい方へ進む。同じなら 前 → 左 → 右 の順 */
  check(search_decide_action(3, 0, DIR_NORTH) == ACTION_FORWARD, "前・左・右の歩数が同じなら、直進を選ぶ（前 → 左 → 右 → 後ろの順）");
  check(search_decide_action(0, 2, DIR_NORTH) == ACTION_TURN_RIGHT, "右が近ければ右");

  /* スタート区画の北の壁は、規則で必ず開いているので、「あり」を書き込んでも「なし」のまま（2026-12-13） */
  maze_map_init();
  maze_map_set_wall(0, 0, DIR_NORTH, WALL_EXIST);
  check(maze_map_get_wall(0, 0, DIR_NORTH) == WALL_NONE, "スタート区画の北の壁は、あり を書き込んでも なし のまま");
  maze_map_set_wall(0, 1, DIR_SOUTH, WALL_EXIST);
  check(maze_map_get_wall(0, 0, DIR_NORTH) == WALL_NONE, "(0,1) の南から書き込んでも なし のまま");

  /* 未知壁探索の経路を計算していないときは「全部見た」ではなく「経路がない」 */
  int cell_x;
  int cell_y;
  direction_t wall_dir;
  maze_map_init();
  close_start_area();
  check(!search_plan_unknown_walls(10, 10, 1, 1), "閉じ込められていたら未知壁探索の経路は計算できない");
  check(search_check_unknown_walls(&cell_x, &cell_y, &wall_dir) == UNKNOWN_WALL_NO_PLAN,
        "経路が計算できなかったら UNKNOWN_WALL_NO_PLAN（「全部見た」と区別する）");

  /* 囲まれていてたどり着けないときは止まる */
  maze_map_init();
  close_start_area();
  search_set_target(10, 10, 1, 1);
  search_update_step_map();
  check(search_decide_action(0, 0, DIR_NORTH) == ACTION_STOP, "閉じ込められたら ACTION_STOP");
}

/* ---------------------------------------------------------------------------
 * 経路を読みやすく表示する（テストの結果を人が見るため）
 * ------------------------------------------------------------------------- */

static void print_path(const path_t *path)
{
  printf("  経路:");
  for (int i = 0; i < path->count; i++) {
    switch (path->steps[i].motion) {
    case MOTION_STRAIGHT:
      printf(" 直進%d", path->steps[i].half_count);
      break;
    case MOTION_TURN_LEFT:
      printf(" 左");
      break;
    case MOTION_TURN_RIGHT:
      printf(" 右");
      break;
    case MOTION_UTURN:
      printf(" Uターン");
      break;
    case MOTION_BIG_TURN_LEFT_90:
      printf(" 大回り左90");
      break;
    case MOTION_BIG_TURN_RIGHT_90:
      printf(" 大回り右90");
      break;
    case MOTION_BIG_TURN_LEFT_180:
      printf(" 大回り左180");
      break;
    case MOTION_BIG_TURN_RIGHT_180:
      printf(" 大回り右180");
      break;
    case MOTION_DIAG_IN45_LEFT:
      printf(" 斜め入り左45");
      break;
    case MOTION_DIAG_IN45_RIGHT:
      printf(" 斜め入り右45");
      break;
    case MOTION_DIAG_IN135_LEFT:
      printf(" 斜め入り左135");
      break;
    case MOTION_DIAG_IN135_RIGHT:
      printf(" 斜め入り右135");
      break;
    case MOTION_DIAG_STRAIGHT:
      printf(" 斜め直進%d", path->steps[i].half_count);
      break;
    case MOTION_DIAG_V90_LEFT:
      printf(" V90左");
      break;
    case MOTION_DIAG_V90_RIGHT:
      printf(" V90右");
      break;
    case MOTION_DIAG_OUT45_LEFT:
      printf(" 斜め出左45");
      break;
    case MOTION_DIAG_OUT45_RIGHT:
      printf(" 斜め出右45");
      break;
    case MOTION_DIAG_OUT135_LEFT:
      printf(" 斜め出左135");
      break;
    case MOTION_DIAG_OUT135_RIGHT:
      printf(" 斜め出右135");
      break;
    }
  }
  printf("\n");
}

/* 経路の i 番目が、motion で長さ half_count の動きか */
static bool step_is(const path_t *path, int i, motion_t motion, int half_count)
{
  if (i >= path->count) {
    return false;
  }
  if (path->steps[i].motion != motion) {
    return false;
  }
  if (path->steps[i].half_count != half_count) {
    return false;
  }
  return true;
}

/* ---------------------------------------------------------------------------
 * 3. 既知区間の経路のテスト
 * ------------------------------------------------------------------------- */

static void test_known_path(void)
{
  printf("[3] 既知区間の経路\n");
  path_t path;

  /* 例 1：北に 2 区画進んで右に曲がり、東に 2 区画で目的地
   *   (0,2)→(1,2)→(2,2)→(3,2)=目的地
   *     ↑
   *   (0,1)
   *     ↑
   *   (0,0)=スタート
   * 既知区間では大回りにしないので「直進4 → 右 → 直進4」 */
  maze_map_init();
  maze_map_record_walls(0, 0, DIR_NORTH, false, true, true);
  maze_map_record_walls(0, 1, DIR_NORTH, false, true, true);
  maze_map_record_walls(0, 2, DIR_NORTH, true, true, false);
  maze_map_record_walls(1, 2, DIR_EAST, false, true, true);
  maze_map_record_walls(2, 2, DIR_EAST, false, true, true);
  maze_map_record_walls(3, 2, DIR_EAST, true, true, true);
  search_set_target(3, 2, 1, 1);
  search_update_step_map();
  path_make_known(0, 0, DIR_NORTH, &path);
  print_path(&path);
  check(path.count == 3, "例1：動きは 3 つ");
  check(step_is(&path, 0, MOTION_STRAIGHT, 4), "例1：最初は直進 4 半区画");
  check(step_is(&path, 1, MOTION_TURN_RIGHT, 0), "例1：次は右（小回り）");
  check(step_is(&path, 2, MOTION_STRAIGHT, 4), "例1：最後は直進 4 半区画");
  check(path.end_x == 3 && path.end_y == 2 && path.end_dir == DIR_EAST, "例1：(3,2) で東向きに終わる");

  /* 例 2：北に 2 区画、右、右で折り返して南に 1 区画で目的地
   *   (0,2)→(1,2)
   *     ↑     ↓
   *   (0,1) (1,1)
   *     ↑     ↓
   *   (0,0) (1,0)=目的地
   * 「直進4 → 右 → 右 → 直進2」 */
  maze_map_init();
  maze_map_record_walls(0, 0, DIR_NORTH, false, true, true);
  maze_map_record_walls(0, 1, DIR_NORTH, false, true, true);
  maze_map_record_walls(0, 2, DIR_NORTH, true, true, false);
  maze_map_record_walls(1, 2, DIR_EAST, true, true, false);
  maze_map_record_walls(1, 1, DIR_SOUTH, false, true, true);
  maze_map_record_walls(1, 0, DIR_SOUTH, true, true, true);
  search_set_target(1, 0, 1, 1);
  search_update_step_map();
  path_make_known(0, 0, DIR_NORTH, &path);
  print_path(&path);
  check(path.count == 4, "例2：動きは 4 つ");
  check(step_is(&path, 0, MOTION_STRAIGHT, 4), "例2：最初は直進 4 半区画");
  check(step_is(&path, 1, MOTION_TURN_RIGHT, 0), "例2：次は右");
  check(step_is(&path, 2, MOTION_TURN_RIGHT, 0), "例2：もう一度右");
  check(step_is(&path, 3, MOTION_STRAIGHT, 2), "例2：最後は直進 2 半区画");
  check(path.end_x == 1 && path.end_y == 0 && path.end_dir == DIR_SOUTH, "例2：(1,0) で南向きに終わる");

  /* 例 3：目的地が今いる区画 (0,0) なら、動かないので経路は空 */
  maze_map_init();
  maze_map_record_walls(0, 0, DIR_NORTH, false, true, true);
  search_set_target(0, 0, 1, 1);  /* 目的地が今いる区画なら、経路は空 */
  search_update_step_map();
  path_make_known(0, 0, DIR_NORTH, &path);
  check(path.count == 0, "例3：目的地にいるなら経路は空");

  /* 例 4：まだ見ていない区画に入るところで止まる */
  maze_map_init();
  maze_map_record_walls(0, 0, DIR_NORTH, false, true, true);
  search_set_target(0, 5, 1, 1);
  search_update_step_map();
  path_make_known(0, 0, DIR_NORTH, &path);
  check(path.count == 1 && step_is(&path, 0, MOTION_STRAIGHT, 2), "例4：見た区画 (0,0) だけ直進する");
  check(path.end_x == 0 && path.end_y == 1, "例4：まだ見ていない (0,1) の入口で止まる");
}

/* ---------------------------------------------------------------------------
 * 4. 探索のシミュレーション
 * ------------------------------------------------------------------------- */

#define MOVE_LIMIT 5000  /* これだけ動いても着かなければ失敗とする */

/* 経路を、1 区画ずつの動き（直進・左・右・Uターン）に戻しながら本当の迷路の上で走らせ、
 * 壁を通り抜けずに経路の終わりの位置まで行けるか調べる。行ければ true。
 *
 * 大回りは「半区画の直進 + ターン + 半区画の直進」に戻せる。直進の半区画を貯めておき、
 * ターンの手前で 2 半区画ずつ 1 区画の直進にする（半区画が余ったら経路がおかしい） */
static int s_pending_half = 0;     /* まだ走らせていない直進 [半区画] */
static int s_replayed_cells = 0;  /* 経路を走らせて進んだ区画数（シミュレーションの集計用） */

/* 1 区画ぶん走らせる。壁にぶつかったら false */
static bool replay_one_cell(int *x, int *y, direction_t *dir, action_t action)
{
  if (action == ACTION_TURN_LEFT) {
    *dir = maze_turn_left(*dir);
  } else if (action == ACTION_TURN_RIGHT) {
    *dir = maze_turn_right(*dir);
  } else if (action == ACTION_UTURN) {
    *dir = maze_turn_back(*dir);
  }
  if (s_true_wall[*x][*y][*dir]) {
    return false;
  }
  *x = maze_next_x(*x, *dir);
  *y = maze_next_y(*y, *dir);
  s_replayed_cells = s_replayed_cells + 1;
  return true;
}

/* 貯めていた直進を走らせる。半区画が余ったり壁にぶつかったら false */
static bool replay_pending_straight(int *x, int *y, direction_t *dir)
{
  if (s_pending_half % 2 != 0) {
    return false;  /* 奇数（2 で割り切れない）なら、半区画が余っている */
  }
  while (s_pending_half > 0) {
    if (!replay_one_cell(x, y, dir, ACTION_FORWARD)) {
      return false;
    }
    s_pending_half = s_pending_half - 2;
  }
  return true;
}

/* ターンを 1 つ走らせる（その前に貯めていた直進を走らせる） */
static bool replay_turn(int *x, int *y, direction_t *dir, action_t action)
{
  if (!replay_pending_straight(x, y, dir)) {
    return false;
  }
  return replay_one_cell(x, y, dir, action);
}

/* 動きが左向きのものか */
static bool is_left_motion(motion_t motion)
{
  switch (motion) {
  case MOTION_TURN_LEFT:
  case MOTION_BIG_TURN_LEFT_90:
  case MOTION_BIG_TURN_LEFT_180:
  case MOTION_DIAG_IN45_LEFT:
  case MOTION_DIAG_IN135_LEFT:
  case MOTION_DIAG_V90_LEFT:
  case MOTION_DIAG_OUT45_LEFT:
  case MOTION_DIAG_OUT135_LEFT:
    return true;
  default:
    return false;
  }
}

/* 経路を本当の迷路の上で走らせる。壁を通らずに経路の終わりの位置まで行ければ true。
 * ends_at_cell_center：最短経路のように、最後に区画の真ん中まで半区画進んで終わる経路か
 *
 * 各動きを、1 区画ずつの動き（直進・左・右・Uターン）に戻して走らせる。
 *   大回り 90°      = 半区画 + ターン + 半区画
 *   大回り 180°     = 半区画 + ターン + 同じターン + 半区画
 *   斜め入り 45°    = 半区画 + ターン（このあと斜めの中は、左右が交互のターンが続く）
 *   斜め入り 135°   = 半区画 + ターン + 同じターン
 *   斜めの直進 n    = 左右交互のターン n 個（前のターンの反対から始まる）
 *   V90             = ターン + 同じターン
 *   斜め出 45°      = ターン + 半区画
 *   斜め出 135°     = ターン + 同じターン + 半区画 */
static bool replay_path(const path_t *path, int x, int y, direction_t dir, bool ends_at_cell_center)
{
  bool ok = true;
  bool last_turn_left = false;  /* 最後のターンが左だったか（斜めの直進で交互にするため） */
  s_pending_half = 0;

  for (int i = 0; i < path->count && ok; i++) {
    motion_t motion = path->steps[i].motion;
    action_t turn = ACTION_TURN_RIGHT;
    if (is_left_motion(motion)) {
      turn = ACTION_TURN_LEFT;
    }

    switch (motion) {
    case MOTION_STRAIGHT:
      s_pending_half = s_pending_half + path->steps[i].half_count;
      break;
    case MOTION_TURN_LEFT:
    case MOTION_TURN_RIGHT:
      ok = replay_turn(&x, &y, &dir, turn);
      break;
    case MOTION_UTURN:
      ok = replay_turn(&x, &y, &dir, ACTION_UTURN);
      break;
    case MOTION_BIG_TURN_LEFT_90:
    case MOTION_BIG_TURN_RIGHT_90:
      s_pending_half = s_pending_half + 1;
      ok = replay_turn(&x, &y, &dir, turn);
      s_pending_half = 1;
      break;
    case MOTION_BIG_TURN_LEFT_180:
    case MOTION_BIG_TURN_RIGHT_180:
      s_pending_half = s_pending_half + 1;
      ok = replay_turn(&x, &y, &dir, turn);
      if (ok) {
        ok = replay_turn(&x, &y, &dir, turn);
      }
      s_pending_half = 1;
      break;
    case MOTION_DIAG_IN45_LEFT:
    case MOTION_DIAG_IN45_RIGHT:
      s_pending_half = s_pending_half + 1;
      ok = replay_turn(&x, &y, &dir, turn);
      break;
    case MOTION_DIAG_IN135_LEFT:
    case MOTION_DIAG_IN135_RIGHT:
    case MOTION_DIAG_V90_LEFT:
    case MOTION_DIAG_V90_RIGHT:
      if (motion == MOTION_DIAG_IN135_LEFT || motion == MOTION_DIAG_IN135_RIGHT) {
        s_pending_half = s_pending_half + 1;
      }
      ok = replay_turn(&x, &y, &dir, turn);
      if (ok) {
        ok = replay_turn(&x, &y, &dir, turn);
      }
      break;
    case MOTION_DIAG_STRAIGHT:
      for (int turn_count = 0; turn_count < path->steps[i].half_count && ok; turn_count++) {
        if (last_turn_left) {
          ok = replay_turn(&x, &y, &dir, ACTION_TURN_RIGHT);
          last_turn_left = false;
        } else {
          ok = replay_turn(&x, &y, &dir, ACTION_TURN_LEFT);
          last_turn_left = true;
        }
      }
      break;
    case MOTION_DIAG_OUT45_LEFT:
    case MOTION_DIAG_OUT45_RIGHT:
      ok = replay_turn(&x, &y, &dir, turn);
      s_pending_half = 1;
      break;
    case MOTION_DIAG_OUT135_LEFT:
    case MOTION_DIAG_OUT135_RIGHT:
      ok = replay_turn(&x, &y, &dir, turn);
      if (ok) {
        ok = replay_turn(&x, &y, &dir, turn);
      }
      s_pending_half = 1;
      break;
    }

    if (motion != MOTION_STRAIGHT && motion != MOTION_DIAG_STRAIGHT && motion != MOTION_UTURN) {
      last_turn_left = is_left_motion(motion);
    }
  }

  /* 最後に区画の真ん中まで進む経路なら、半区画が 1 つ余るのが正しい */
  if (ok && ends_at_cell_center) {
    if (s_pending_half % 2 == 1) {  /* 2 で割った余りが 1 = 奇数なら、半区画が 1 つ余っている */
      s_pending_half = s_pending_half - 1;
    } else {
      ok = false;
    }
  }
  if (ok) {
    ok = replay_pending_straight(&x, &y, &dir);
  }
  if (!ok) {
    return false;
  }
  if (x != path->end_x || y != path->end_y || dir != path->end_dir) {
    return false;
  }
  return true;
}

/* シミュレーションで数えるもの */
static int s_known_path_count = 0;       /* 既知区間の経路でまとめて走った回数 */
static int s_big_turn_count = 0;         /* そのうち大回りの数 */
static int s_known_path_error_count = 0; /* 経路を走らせたら壁にぶつかった、または位置が合わなかった回数 */

/* 経路の中の大回りを数える */
static int count_big_turns(const path_t *path)
{
  int count = 0;
  for (int i = 0; i < path->count; i++) {
    motion_t motion = path->steps[i].motion;
    if (motion == MOTION_BIG_TURN_LEFT_90 || motion == MOTION_BIG_TURN_RIGHT_90
        || motion == MOTION_BIG_TURN_LEFT_180 || motion == MOTION_BIG_TURN_RIGHT_180) {
      count = count + 1;
    }
  }
  return count;
}

/* 未知壁探索で見に行く壁。s_watch_enabled が true なら、run_to_target() はこの壁を見た時点でも止まる */
static bool s_watch_enabled = false;
static int s_watch_x = 0;
static int s_watch_y = 0;
static direction_t s_watch_dir = DIR_NORTH;

/* s_stop_on_uturn が true なら、run_to_target() は U ターンする手前で止まり、s_stopped_for_uturn を true にする
 * （未知壁探索では、U ターンで止まるついでにダイクストラを計算し直すため）。
 * 走り出してすぐの U ターン（止まって計算したあとの最初の動き）では止まらない */
static bool s_stop_on_uturn = false;
static bool s_stopped_for_uturn = false;

/* 今いる (x, y, dir) から、目的地に着くまで足立法で走る。
 * use_known_path が true なら、見たことのある区画が続くところは既知区間の経路でまとめて走る。
 * 進んだ区画数を返す（既知区間の経路でまとめて走った分は数えない）。着けなかったら -1。
 * 走り終わった位置と向きは x, y, dir に入る */
static int run_to_target(int *x, int *y, direction_t *dir, bool use_known_path)
{
  static path_t s_path;
  int move_count = 0;

  while (move_count < MOVE_LIMIT) {
    /* センサで前・左・右の壁を見る（本当の迷路から読む） */
    bool wall_front = s_true_wall[*x][*y][*dir];
    bool wall_left = s_true_wall[*x][*y][maze_turn_left(*dir)];
    bool wall_right = s_true_wall[*x][*y][maze_turn_right(*dir)];
    maze_map_record_walls(*x, *y, *dir, wall_front, wall_left, wall_right);

    if (search_is_in_target(*x, *y)) {
      return move_count;
    }
    if (s_watch_enabled && maze_map_get_wall(s_watch_x, s_watch_y, s_watch_dir) != WALL_UNKNOWN) {
      return move_count;  /* 見に行く壁を見た */
    }

    search_update_step_map();

    if (use_known_path) {
      path_make_known(*x, *y, *dir, &s_path);
      /* 2 区画以上まとめて走れるときだけ使う（1 区画なら普通の探索と同じ） */
      bool is_long = true;
      if (s_path.count == 0) {
        is_long = false;
      }
      if (s_path.count == 1 && s_path.steps[0].motion == MOTION_STRAIGHT && s_path.steps[0].half_count <= 2) {
        is_long = false;
      }
      if (s_path.count == 1 && s_path.steps[0].motion != MOTION_STRAIGHT) {
        is_long = false;
      }
      if (is_long) {
        if (!replay_path(&s_path, *x, *y, *dir, false)) {
          s_known_path_error_count = s_known_path_error_count + 1;
        }
        s_known_path_count = s_known_path_count + 1;
        s_big_turn_count = s_big_turn_count + count_big_turns(&s_path);
        *x = s_path.end_x;
        *y = s_path.end_y;
        *dir = s_path.end_dir;
        continue;
      }
    }

    action_t action = search_decide_action(*x, *y, *dir);

    if (s_stop_on_uturn && action == ACTION_UTURN && move_count > 0) {
      s_stopped_for_uturn = true;
      return move_count;  /* U ターンの前に止まる */
    }

    if (action == ACTION_STOP) {
      printf("  (%d,%d) で進めなくなった\n", *x, *y);
      return -1;
    } else if (action == ACTION_TURN_LEFT) {
      *dir = maze_turn_left(*dir);
    } else if (action == ACTION_TURN_RIGHT) {
      *dir = maze_turn_right(*dir);
    } else if (action == ACTION_UTURN) {
      *dir = maze_turn_back(*dir);
    }

    /* 進む先に本当に壁があったら、探索が壁を無視したことになる */
    if (s_true_wall[*x][*y][*dir]) {
      printf("  (%d,%d) で壁に突っ込んだ\n", *x, *y);
      return -1;
    }
    *x = maze_next_x(*x, *dir);
    *y = maze_next_y(*y, *dir);
    move_count = move_count + 1;
  }

  printf("  %d 区画動いても着かなかった\n", MOVE_LIMIT);
  return -1;
}

/* 記録した壁が、本当の迷路と食い違っていないか調べる。食い違いの数を返す */
static int count_wrong_walls(void)
{
  int wrong_count = 0;
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      for (int i = 0; i < 4; i++) {
        direction_t dir = (direction_t)i;
        wall_state_t recorded = maze_map_get_wall(x, y, dir);
        if (recorded == WALL_EXIST && !s_true_wall[x][y][dir]) {
          wrong_count = wrong_count + 1;
        }
        if (recorded == WALL_NONE && s_true_wall[x][y][dir]) {
          wrong_count = wrong_count + 1;
        }
      }
    }
  }
  return wrong_count;
}

/* スタート → ゴール → スタート を走る。進んだ区画数を moves_to_goal, moves_to_start に入れる */
static void explore_round_trip(bool use_known_path, int *moves_to_goal, int *moves_to_start)
{
  maze_map_init();
  int x = 0;
  int y = 0;
  direction_t dir = DIR_NORTH;

  /* 行き：スタート → ゴール */
  search_set_target(s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  *moves_to_goal = run_to_target(&x, &y, &dir, use_known_path);
  check(*moves_to_goal >= 0, "ゴールに着く");

  /* 帰り：ゴール → スタート */
  search_set_target(0, 0, 1, 1);
  *moves_to_start = run_to_target(&x, &y, &dir, use_known_path);
  check(*moves_to_start >= 0, "スタートに戻る");
  check(x == 0 && y == 0, "最後はスタートにいる");

  check(count_wrong_walls() == 0, "記録した壁が本当の迷路と同じ");
}

/* 迷路ファイルの迷路を、1 区画ずつ探索した場合と、既知区間をまとめて走った場合で比べる */
static void test_explore(const char *file_path)
{
  printf("[4] 探索のシミュレーション: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  printf("  ゴール: (%d,%d) から %dx%d 区画\n", s_goal_x, s_goal_y, s_goal_width, s_goal_height);

  /* 1 区画ずつ探索する */
  int goal_moves = 0;
  int start_moves = 0;
  explore_round_trip(false, &goal_moves, &start_moves);
  printf("  1 区画ずつ:       行き %d 区画、帰り %d 区画\n", goal_moves, start_moves);

  /* 既知区間の経路を使って探索する */
  s_known_path_count = 0;
  s_big_turn_count = 0;
  s_known_path_error_count = 0;
  s_replayed_cells = 0;
  int goal_moves_known = 0;
  int start_moves_known = 0;
  explore_round_trip(true, &goal_moves_known, &start_moves_known);
  printf("  既知区間を使う:   行き %d 区画、帰り %d 区画（このほかに既知区間を %d 回まとめて走った）\n",
         goal_moves_known, start_moves_known, s_known_path_count);
  check(s_big_turn_count == 0, "既知区間の経路には大回りが入らない");

  check(s_known_path_error_count == 0, "既知区間の経路が壁を通らず、経路の終わりの位置に着く");
  check(s_known_path_count > 0, "既知区間の経路が使われている");

  /* 見たことのある区画では新しい情報が増えないので、まとめて走っても 1 区画ずつ走っても
   * 通る道は同じはず。進んだ区画数の合計が同じかで確かめる */
  int total_one_by_one = goal_moves + start_moves;
  int total_known = goal_moves_known + start_moves_known + s_replayed_cells;
  printf("  進んだ区画数の合計: 1 区画ずつ %d、既知区間を使う %d\n", total_one_by_one, total_known);
  check(total_one_by_one == total_known, "既知区間を使っても、1 区画ずつと同じ道を通る");
}

/* ---------------------------------------------------------------------------
 * 5. 最短経路のテスト
 * ------------------------------------------------------------------------- */

/* 経路の中に motion があるか */
static bool path_has(const path_t *path, motion_t motion)
{
  for (int i = 0; i < path->count; i++) {
    if (path->steps[i].motion == motion) {
      return true;
    }
  }
  return false;
}

/* 経路の中に斜めの動きがあるか */
static bool path_has_diagonal(const path_t *path)
{
  if (path_has(path, MOTION_DIAG_IN45_LEFT) || path_has(path, MOTION_DIAG_IN45_RIGHT)) {
    return true;
  }
  if (path_has(path, MOTION_DIAG_IN135_LEFT) || path_has(path, MOTION_DIAG_IN135_RIGHT)) {
    return true;
  }
  return false;
}

/* 区画 (x, y) がゴールの中か */
static bool is_in_goal(int x, int y)
{
  if (x < s_goal_x || x >= s_goal_x + s_goal_width) {
    return false;
  }
  if (y < s_goal_y || y >= s_goal_y + s_goal_height) {
    return false;
  }
  return true;
}

/* 本当の迷路の壁を、全部「見た」ことにして地図に写す */
static void copy_true_maze_to_map(void)
{
  maze_map_init();
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      for (int i = 0; i < 4; i++) {
        direction_t dir = (direction_t)i;
        if (s_true_wall[x][y][dir]) {
          maze_map_set_wall(x, y, dir, WALL_EXIST);
        } else {
          maze_map_set_wall(x, y, dir, WALL_NONE);
        }
      }
    }
  }
}

/* 中に壁が 1 枚もない迷路（スタートの東の壁だけある）を、本当の迷路にする */
static void make_open_true_maze(void)
{
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      s_true_wall[x][y][DIR_NORTH] = (y == MAZE_SIZE - 1);
      s_true_wall[x][y][DIR_SOUTH] = (y == 0);
      s_true_wall[x][y][DIR_EAST] = (x == MAZE_SIZE - 1);
      s_true_wall[x][y][DIR_WEST] = (x == 0);
    }
  }
  s_true_wall[0][0][DIR_EAST] = true;
  s_true_wall[1][0][DIR_WEST] = true;
}

/* 最短経路を作って、本当の迷路の上で走らせて確かめる */
static void check_shortest(const char *name)
{
  static path_t s_path;
  bool found = path_make_shortest(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path);
  check(found, "最短経路が見つかる");
  if (!found) {
    return;
  }
  printf("  %s: 区画 %d 個を通る、動き %d 個\n", name, dijkstra_get_route_length(), s_path.count);
  print_path(&s_path);
  check(replay_path(&s_path, 0, 0, DIR_NORTH, true), "最短経路が壁を通らず、経路の終わりの位置に着く");
  check(is_in_goal(s_path.end_x, s_path.end_y), "最短経路の終わりはゴールの中");

  /* 小回りだけの最短経路（モード1 で今使うもの）も、同じ区画を通ってゴールに着く */
  static path_t s_small;
  int end_x = s_path.end_x;
  int end_y = s_path.end_y;
  check(path_make_shortest_small_turn(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_small),
        "小回りだけの最短経路も見つかる");
  check(replay_path(&s_small, 0, 0, DIR_NORTH, true), "小回りだけの最短経路が壁を通らず、経路の終わりの位置に着く");
  check(s_small.end_x == end_x && s_small.end_y == end_y, "小回りだけの最短経路の終わりも同じ区画");
  check(!path_has_diagonal(&s_small) && !path_has(&s_small, MOTION_BIG_TURN_LEFT_90)
        && !path_has(&s_small, MOTION_BIG_TURN_RIGHT_90) && !path_has(&s_small, MOTION_BIG_TURN_LEFT_180)
        && !path_has(&s_small, MOTION_BIG_TURN_RIGHT_180) && !path_has(&s_small, MOTION_UTURN),
        "小回りだけの最短経路には、大回り・斜め・U ターンがない");
}

/* 中に壁がない迷路で、最短経路が斜めを使うかを調べる */
static void test_shortest_open(void)
{
  printf("[5] 最短経路：中に壁がない迷路で、(0,0) → (6,6)\n");
  make_open_true_maze();
  copy_true_maze_to_map();
  s_goal_x = 6;
  s_goal_y = 6;
  s_goal_width = 1;
  s_goal_height = 1;
  check_shortest("壁なし");

  static path_t s_path;
  path_make_shortest(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path);
  check(path_has_diagonal(&s_path), "壁がなければ斜めに走る");
  check(path_has(&s_path, MOTION_DIAG_STRAIGHT), "斜めの直進がある");

  /* まだ見ていない壁は「ある」とみなすので、何も見ていなければ道はない */
  maze_map_init();
  check(!path_make_shortest(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path),
        "何も見ていない迷路では最短経路は見つからない");
}

/* 迷路ファイルの迷路で、探索のあとと、全部の壁を知っているときの最短経路を調べる */
static void test_shortest_maze(const char *file_path)
{
  printf("[5] 最短経路: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }

  /* 探索（行き・帰り）で見た壁だけを使う */
  int goal_moves = 0;
  int start_moves = 0;
  explore_round_trip(true, &goal_moves, &start_moves);
  check_shortest("探索のあと");

  /* 迷路の壁を全部知っているとき */
  copy_true_maze_to_map();
  check_shortest("全部の壁を知っているとき");
}

/* ---------------------------------------------------------------------------
 * 6. 未知壁探索のテスト
 * ------------------------------------------------------------------------- */

/* 今の本当の迷路で、未知壁探索の流れ（行き → 見ていない壁を見に行く → 帰り）を走らせる。
 * 最後の最短経路が、全部の壁を知っているときと同じ速さなら true。verbose が true なら途中経過を表示する */
static bool run_unknown_wall_flow(bool verbose)
{
  /* 全部の壁を知っているときの最短経路のコスト（これが目標） */
  copy_true_maze_to_map();
  bool found_best = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
  check(found_best, "全部の壁を知っているとき、ゴールへの道がある");
  int best_cost = dijkstra_get_route_cost();

  /* 1. 行き：スタート → ゴール */
  maze_map_init();
  int x = 0;
  int y = 0;
  direction_t dir = DIR_NORTH;
  search_set_target(s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  int moves_to_goal = run_to_target(&x, &y, &dir, true);
  check(moves_to_goal >= 0, "ゴールに着く");

  bool found_after_goal = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
  check(found_after_goal, "ゴールに着いた時点で、見た壁だけでゴールへの道がある");
  int cost_after_goal = dijkstra_get_route_cost();

  /* 2. ゴールで止まって、未知壁探索の経路を計算する（ダイクストラは止まっているときだけ） */
  int plan_count = 1;     /* 止まってダイクストラを計算した回数 */
  int blocked_count = 0;  /* そのうち、経路がふさがれたため */
  int uturn_count = 0;    /* そのうち、U ターンのついで */
  check(search_plan_unknown_walls(s_goal_x, s_goal_y, s_goal_width, s_goal_height), "ゴールで未知壁探索の経路を計算できる");

  /* 3. 経路の上の見ていない壁を、なくなるまで見に行く */
  int wall_count = 0;
  int moves_for_walls = 0;
  while (true) {
    if (wall_count >= 300) {
      check(false, "見に行く壁が 300 枚を超えた（終わらない）");
      break;
    }

    int cell_x;
    int cell_y;
    direction_t wall_dir;
    unknown_wall_result_t result = search_check_unknown_walls(&cell_x, &cell_y, &wall_dir);
    if (result == UNKNOWN_WALL_NONE) {
      break;  /* 経路の壁を全部見た */
    }
    if (result == UNKNOWN_WALL_NO_PLAN) {
      check(false, "未知壁探索の経路がない");
      break;
    }
    if (result == UNKNOWN_WALL_BLOCKED) {
      /* 経路がふさがれた：止まって計算し直す */
      plan_count = plan_count + 1;
      blocked_count = blocked_count + 1;
      search_plan_unknown_walls(s_goal_x, s_goal_y, s_goal_width, s_goal_height);
      continue;
    }

    /* 見ていない壁の手前の区画へ、止まらずに走る */
    wall_count = wall_count + 1;
    s_watch_enabled = true;
    s_watch_x = cell_x;
    s_watch_y = cell_y;
    s_watch_dir = wall_dir;
    s_stop_on_uturn = true;
    s_stopped_for_uturn = false;
    search_set_target(cell_x, cell_y, 1, 1);
    int moves = run_to_target(&x, &y, &dir, true);
    s_watch_enabled = false;
    s_stop_on_uturn = false;

    check(moves >= 0, "見に行く壁の手前の区画に着く");
    if (moves < 0) {
      break;
    }
    moves_for_walls = moves_for_walls + moves;

    if (s_stopped_for_uturn) {
      /* U ターンで止まったついでに計算し直す */
      plan_count = plan_count + 1;
      uturn_count = uturn_count + 1;
      search_plan_unknown_walls(s_goal_x, s_goal_y, s_goal_width, s_goal_height);
    }
  }

  /* 4. 見に行く壁がなくなった。実機は止まらずに帰りに入る。
   *    テストでは、この時点の最短経路を計算して、もう全部の壁を知っているときと同じになっているかを確かめる */
  if (verbose) {
    printf("  見に行く壁がなくなった：(%d,%d)\n", x, y);
  }
  static path_t s_shortest;
  bool found = path_make_shortest(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_shortest);
  check(found, "見に行く壁がなくなった時点で、最短経路を計算できる");
  int cost_final = dijkstra_get_route_cost();

  /* 5. 帰り：スタートへ（最短走行はスタートから始まるので） */
  search_set_target(0, 0, 1, 1);
  int moves_to_start = run_to_target(&x, &y, &dir, true);
  check(moves_to_start >= 0, "スタートに戻る");
  check(count_wrong_walls() == 0, "記録した壁が本当の迷路と同じ");

  /* 結果：見に行く壁がなくなった時点の最短経路が、全部の壁を知っているときと同じ速さか。
   * 帰りに新しい壁を見ても、最短経路は変わらない（もう一度計算して確かめる） */
  bool found_after_return = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
  check(found_after_return, "帰ったあとも、ゴールへの道がある");
  check(dijkstra_get_route_cost() == cost_final, "帰りに壁を見ても、見に行く壁がなくなった時点の最短経路は変わらない");
  if (verbose) {
    printf("  ゴールに着いた時点の最短経路のコスト %d → 見に行く壁がなくなった時点 %d（全部の壁を知っているとき %d）\n",
           cost_after_goal, cost_final, best_cost);
  }
  if (verbose) {
    printf("  見に行った壁 %d 枚、そのために進んだ区画 %d（既知区間でまとめて走った分を除く）\n",
           wall_count, moves_for_walls);
  }
  if (verbose) {
    printf("  止まってダイクストラを計算した回数 %d（ゴール 1、経路がふさがれた %d、U ターンのついで %d）\n",
           plan_count, blocked_count, uturn_count);
  }
  return cost_final == best_cost;
}

/* 迷路ファイルの迷路で、未知壁探索の流れを調べる */
static void test_unknown_wall_explore(const char *file_path)
{
  printf("[6] 未知壁探索: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  check(run_unknown_wall_flow(true), "未知壁探索のあとの最短経路は、全部の壁を知っているときと同じ速さ");
}

/* ---------------------------------------------------------------------------
 * 7. ランダムな迷路のテスト
 * ------------------------------------------------------------------------- */

/* 決まった順に乱数を出す（毎回同じ迷路になるように、自分で作る） */
static unsigned int s_random_seed = 1;

/* 0〜(limit - 1) のでたらめな数（いつも同じ並びになるように、自分で計算する）。
 * limit で割った余りは 0〜(limit - 1) になる（% は一周させるためではなく、範囲を決めるために使う） */
static int random_below(int limit)
{
  s_random_seed = s_random_seed * 1103515245u + 12345u;
  return (int)((s_random_seed / 65536u) % (unsigned int)limit);
}

/* 本当の迷路の、(x, y) の dir 側の壁を取る（隣の区画の側も） */
static void open_true_wall(int x, int y, direction_t dir)
{
  s_true_wall[x][y][dir] = false;
  s_true_wall[maze_next_x(x, dir)][maze_next_y(y, dir)][maze_turn_back(dir)] = false;
}

/* ランダムな迷路を作って、本当の迷路にする（gen_maze.py と同じ作り方）。
 * ゴールは 2x2〜3x3 で、場所もランダム */
static void make_random_true_maze(void)
{
  static bool s_visited_cell[MAZE_SIZE][MAZE_SIZE];
  static int s_stack_x[MAZE_SIZE * MAZE_SIZE];
  static int s_stack_y[MAZE_SIZE * MAZE_SIZE];

  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      for (int i = 0; i < 4; i++) {
        s_true_wall[x][y][i] = true;
      }
      s_visited_cell[x][y] = false;
    }
  }

  /* 1. 穴掘り法で、全部の区画をつなぐ */
  int stack_count = 1;
  s_stack_x[0] = 0;
  s_stack_y[0] = 0;
  s_visited_cell[0][0] = true;
  while (stack_count > 0) {
    int x = s_stack_x[stack_count - 1];
    int y = s_stack_y[stack_count - 1];
    direction_t candidates[4];
    int candidate_count = 0;
    for (int i = 0; i < 4; i++) {
      direction_t dir = (direction_t)i;
      int next_x = maze_next_x(x, dir);
      int next_y = maze_next_y(y, dir);
      if (maze_is_inside(next_x, next_y) && !s_visited_cell[next_x][next_y]) {
        candidates[candidate_count] = dir;
        candidate_count = candidate_count + 1;
      }
    }
    if (candidate_count == 0) {
      stack_count = stack_count - 1;
      continue;
    }
    direction_t dir = candidates[random_below(candidate_count)];
    open_true_wall(x, y, dir);
    int next_x = maze_next_x(x, dir);
    int next_y = maze_next_y(y, dir);
    s_visited_cell[next_x][next_y] = true;
    s_stack_x[stack_count] = next_x;
    s_stack_y[stack_count] = next_y;
    stack_count = stack_count + 1;
  }

  /* 2. 壁を 15% くらい壊して、道が何通りもある迷路にする */
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      if (y + 1 < MAZE_SIZE && random_below(100) < 15) {
        open_true_wall(x, y, DIR_NORTH);
      }
      if (x + 1 < MAZE_SIZE && random_below(100) < 15) {
        open_true_wall(x, y, DIR_EAST);
      }
    }
  }

  /* 3. ゴール（中の壁はなし） */
  s_goal_width = 2 + random_below(2);
  s_goal_height = s_goal_width;
  s_goal_x = 4 + random_below(MAZE_SIZE - 8);
  s_goal_y = 4 + random_below(MAZE_SIZE - 8);
  for (int x = s_goal_x; x < s_goal_x + s_goal_width; x++) {
    for (int y = s_goal_y; y < s_goal_y + s_goal_height; y++) {
      if (y + 1 < s_goal_y + s_goal_height) {
        open_true_wall(x, y, DIR_NORTH);
      }
      if (x + 1 < s_goal_x + s_goal_width) {
        open_true_wall(x, y, DIR_EAST);
      }
    }
  }

  /* 4. スタートの東は必ず壁、北は必ず開いている（規則。東を閉じても閉じ込められないように北を開ける） */
  s_true_wall[0][0][DIR_EAST] = true;
  s_true_wall[1][0][DIR_WEST] = true;
  open_true_wall(0, 0, DIR_NORTH);
}

/* ランダムな迷路 maze_count 個で、全部の壁を知っているときの最短経路が走れるかを調べる */
static void test_random_mazes(int maze_count)
{
  printf("[7] ランダムな迷路 %d 個で、全部の壁を知っているときの最短経路\n", maze_count);
  static path_t s_path;
  int fail_count = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 1);
    make_random_true_maze();
    copy_true_maze_to_map();
    bool found = path_make_shortest(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path);
    bool ok = found;
    if (ok) {
      ok = replay_path(&s_path, 0, 0, DIR_NORTH, true);
    }
    if (ok) {
      ok = is_in_goal(s_path.end_x, s_path.end_y);
    }
    if (!ok) {
      fail_count = fail_count + 1;
      if (fail_count <= 3) {
        printf("  迷路 %d 番（乱数の種 %d）で失敗\n", maze_index, maze_index + 1);
      }
    }
  }
  printf("  失敗した迷路: %d 個\n", fail_count);
  check(fail_count == 0, "ランダムな迷路の最短経路が、どれも壁を通らずにゴールに着く");
}

/* ランダムな迷路 maze_count 個で、未知壁探索のあとの最短経路が、全部の壁を知っているときと同じ速さかを調べる */
static void test_unknown_wall_random(int maze_count)
{
  printf("[6] 未知壁探索：ランダムな迷路 %d 個\n", maze_count);
  int fail_count = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 10001);
    make_random_true_maze();
    if (!run_unknown_wall_flow(false)) {
      fail_count = fail_count + 1;
    }
  }
  printf("  全部の壁を知っているときより遅い最短経路になった迷路: %d 個\n", fail_count);
  check(fail_count == 0, "ランダムな迷路でも、未知壁探索のあとの最短経路は全部の壁を知っているときと同じ速さ");
}

/* ---------------------------------------------------------------------------
 * 8. ダイクストラの答えが本当の最短かのテスト
 * ------------------------------------------------------------------------- */

#define REF_COST_MAX 1000000  /* まだたどり着いていない */

/* 確認用の計算で使う、状態「点 + その点に来た向き（8 方向）」ごとのコスト [横の壁か][x][y][向き] */
static int s_ref_cost[2][MAZE_SIZE + 1][MAZE_SIZE + 1][8];

/* 確認用：ダイクストラとは別のやり方で、本当の最短のコストを求める。
 * 状態に「来た向き」まで含め、コストが変わらなくなるまで全部の状態を何度も見直す（遅いが確実）。
 * まだ見ていない壁は「ある」とみなす。道がなければ REF_COST_MAX */
static int calc_reference_cost(int goal_x, int goal_y, int goal_width, int goal_height)
{
  for (int row = 0; row < 2; row++) {
    for (int x = 0; x <= MAZE_SIZE; x++) {
      for (int y = 0; y <= MAZE_SIZE; y++) {
        for (int i = 0; i < 8; i++) {
          s_ref_cost[row][x][y][i] = REF_COST_MAX;
        }
      }
    }
  }

  /* ゴールの入口を、ゴールから外へ向かう向きでコスト 0 にする（dijkstra.c の add_goal_entrance と同じ） */
  for (int x = goal_x; x < goal_x + goal_width; x++) {
    for (int y = goal_y; y < goal_y + goal_height; y++) {
      for (int i = 0; i < 4; i++) {
        direction_t dir = (direction_t)i;
        if (maze_is_in_area(maze_next_x(x, dir), maze_next_y(y, dir), goal_x, goal_y, goal_width, goal_height)) {
          continue;
        }
        edge_t edge;
        dir8_t outward;
        if (dir == DIR_NORTH) {
          edge = make_edge(true, x, y + 1);
          outward = DIR8_NORTH;
        } else if (dir == DIR_SOUTH) {
          edge = make_edge(true, x, y);
          outward = DIR8_SOUTH;
        } else if (dir == DIR_EAST) {
          edge = make_edge(false, x + 1, y);
          outward = DIR8_EAST;
        } else {
          edge = make_edge(false, x, y);
          outward = DIR8_WEST;
        }
        if (is_open(edge, true)) {
          s_ref_cost[edge.is_row][edge.x][edge.y][outward] = 0;
        }
      }
    }
  }

  /* コストが変わらなくなるまで見直す */
  bool changed = true;
  while (changed) {
    changed = false;
    for (int row = 0; row < 2; row++) {
      for (int x = 0; x <= MAZE_SIZE; x++) {
        for (int y = 0; y <= MAZE_SIZE; y++) {
          for (int i = 0; i < 8; i++) {
            int cost = s_ref_cost[row][x][y][i];
            if (cost == REF_COST_MAX) {
              continue;
            }
            dir8_t came_dir = (dir8_t)i;
            edge_t from = make_edge(row == 1, x, y);
            direction_t crossing = crossing_after(from, came_dir);
            for (int dir_index = 0; dir_index < 8; dir_index++) {
              dir8_t dir = (dir8_t)dir_index;
              if (!is_forward_move(crossing, dir)) {
                continue;
              }
              edge_t to;
              int cell_x;
              int cell_y;
              if (!move_from(from, dir, &to, &cell_x, &cell_y)) {
                continue;
              }
              if (!maze_is_inside(cell_x, cell_y) || !is_open(to, true)) {
                continue;
              }
              int step_cost;
              if (dir == came_dir) {
                step_cost = COST_CONTINUE;
              } else if (is_orthogonal(dir)) {
                step_cost = COST_STRAIGHT;
              } else {
                step_cost = COST_DIAGONAL;
              }
              if (cost + step_cost < s_ref_cost[to.is_row][to.x][to.y][dir]) {
                s_ref_cost[to.is_row][to.x][to.y][dir] = cost + step_cost;
                changed = true;
              }
            }
          }
        }
      }
    }
  }

  /* スタートの区画の北の壁を、ゴール側から見て南向き（南・南東・南西）に通る状態のうち、いちばん安いもの */
  int best = s_ref_cost[1][0][1][DIR8_SOUTH];
  if (s_ref_cost[1][0][1][DIR8_SOUTH_EAST] < best) {
    best = s_ref_cost[1][0][1][DIR8_SOUTH_EAST];
  }
  if (s_ref_cost[1][0][1][DIR8_SOUTH_WEST] < best) {
    best = s_ref_cost[1][0][1][DIR8_SOUTH_WEST];
  }
  return best;
}

/* 区画に向き heading_in で入り、向き heading_out で出るときの、点から点への向き（8 方向）。
 * 同じなら縦横の向き、違えば 2 つを合わせた斜めの向き（例：北から入って東へ出るなら北東） */
static dir8_t hop_direction(direction_t heading_in, direction_t heading_out)
{
  bool north = (heading_in == DIR_NORTH || heading_out == DIR_NORTH);
  bool south = (heading_in == DIR_SOUTH || heading_out == DIR_SOUTH);
  bool east = (heading_in == DIR_EAST || heading_out == DIR_EAST);
  bool west = (heading_in == DIR_WEST || heading_out == DIR_WEST);
  if (north && east) {
    return DIR8_NORTH_EAST;
  }
  if (north && west) {
    return DIR8_NORTH_WEST;
  }
  if (south && east) {
    return DIR8_SOUTH_EAST;
  }
  if (south && west) {
    return DIR8_SOUTH_WEST;
  }
  if (north) {
    return DIR8_NORTH;
  }
  if (south) {
    return DIR8_SOUTH;
  }
  if (east) {
    return DIR8_EAST;
  }
  return DIR8_WEST;
}

/* dijkstra_find_route() が返した区画の並びを実際にたどったときのコストを、区画の並びから数え直す。
 * コストはゴール側から数える（ゴールに入る向きにそのまま進むところは COST_CONTINUE） */
static int count_route_cost(void)
{
  int length = dijkstra_get_route_length();
  int last = length - 1;  /* ゴールの区画の番号 */
  direction_t into_goal = maze_direction_between(dijkstra_get_route_x(last - 1), dijkstra_get_route_y(last - 1),
                                                 dijkstra_get_route_x(last), dijkstra_get_route_y(last));
  dir8_t previous = hop_direction(into_goal, into_goal);
  int cost = 0;
  /* スタートの区画（0 番）とゴールの区画（last 番）の間の区画を、ゴール側から順に */
  for (int i = last - 1; i >= 1; i--) {
    direction_t heading_in = maze_direction_between(dijkstra_get_route_x(i - 1), dijkstra_get_route_y(i - 1),
                                                    dijkstra_get_route_x(i), dijkstra_get_route_y(i));
    direction_t heading_out = maze_direction_between(dijkstra_get_route_x(i), dijkstra_get_route_y(i),
                                                     dijkstra_get_route_x(i + 1), dijkstra_get_route_y(i + 1));
    dir8_t hop = reverse_dir8(hop_direction(heading_in, heading_out));  /* ゴール側から見た向き */
    if (hop == reverse_dir8(previous)) {
      cost = cost + COST_CONTINUE;
    } else if (is_orthogonal(hop)) {
      cost = cost + COST_STRAIGHT;
    } else {
      cost = cost + COST_DIAGONAL;
    }
    previous = reverse_dir8(hop);
  }
  return cost;
}

/* ランダムな迷路 maze_count 個で、ダイクストラの答えのコストが本当の最短と同じか、
 * 返した区画の並びのコストが報告したコストと同じかを調べる */
static void test_dijkstra_exact(int maze_count)
{
  printf("[8] ダイクストラの答えが本当の最短か：ランダムな迷路 %d 個\n", maze_count);
  int not_shortest_count = 0;
  int wrong_cost_count = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 20001);
    make_random_true_maze();
    copy_true_maze_to_map();
    if (!dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true)) {
      not_shortest_count = not_shortest_count + 1;
      continue;
    }
    if (dijkstra_get_route_cost() != calc_reference_cost(s_goal_x, s_goal_y, s_goal_width, s_goal_height)) {
      not_shortest_count = not_shortest_count + 1;
    }
    if (dijkstra_get_route_cost() != count_route_cost()) {
      wrong_cost_count = wrong_cost_count + 1;
    }
  }
  printf("  本当の最短でなかった迷路: %d 個、返した道のコストと報告したコストが違った迷路: %d 個\n",
         not_shortest_count, wrong_cost_count);
  check(not_shortest_count == 0, "ダイクストラの答えは本当の最短");
  check(wrong_cost_count == 0, "返した道のコストと、報告したコストが同じ");
}

/* ---------------------------------------------------------------------------
 * 8b. 走行時間のコスト（dijkstra_set_time_cost_small_turn）のテスト
 * ------------------------------------------------------------------------- */

/* 確認用の計算で使う、状態「点 + 来た向き + その向きに続けて来た歩数」ごとのコスト */
static int s_ref_time_cost[2][MAZE_SIZE + 1][MAZE_SIZE + 1][8][DIJKSTRA_TABLE_LENGTH];

/* 走行時間のコストで、向き dir の区間の step 歩目のコスト（表より長い区間は表の最後の値） */
static int time_step_cost(dir8_t dir, int step)
{
  if (is_orthogonal(dir)) {
    return dijkstra_get_orth_step_cost(step);
  }
  return dijkstra_get_diag_step_cost(step);
}

/* 確認用：走行時間のコストで、本当の最短のコストを求める（calc_reference_cost の走行時間版）。
 * 状態に「来た向き」と「その向きに続けて来た歩数」まで含め、コストが変わらなくなるまで何度も見直す。
 * 歩数は表の長さ − 1 で止める（それより先は 1 歩のコストが同じなので、止めても答えは変わらない） */
static int calc_reference_time_cost(int goal_x, int goal_y, int goal_width, int goal_height)
{
  int last_step = DIJKSTRA_TABLE_LENGTH - 1;
  for (int row = 0; row < 2; row++) {
    for (int x = 0; x <= MAZE_SIZE; x++) {
      for (int y = 0; y <= MAZE_SIZE; y++) {
        for (int i = 0; i < 8; i++) {
          for (int k = 0; k <= last_step; k++) {
            s_ref_time_cost[row][x][y][i][k] = REF_COST_MAX;
          }
        }
      }
    }
  }

  /* ゴールの入口は、ゴールから外へ向かう向きで、歩数 0・コスト 0 */
  for (int x = goal_x; x < goal_x + goal_width; x++) {
    for (int y = goal_y; y < goal_y + goal_height; y++) {
      for (int i = 0; i < 4; i++) {
        direction_t dir = (direction_t)i;
        if (maze_is_in_area(maze_next_x(x, dir), maze_next_y(y, dir), goal_x, goal_y, goal_width, goal_height)) {
          continue;
        }
        edge_t edge;
        dir8_t outward;
        if (dir == DIR_NORTH) {
          edge = make_edge(true, x, y + 1);
          outward = DIR8_NORTH;
        } else if (dir == DIR_SOUTH) {
          edge = make_edge(true, x, y);
          outward = DIR8_SOUTH;
        } else if (dir == DIR_EAST) {
          edge = make_edge(false, x + 1, y);
          outward = DIR8_EAST;
        } else {
          edge = make_edge(false, x, y);
          outward = DIR8_WEST;
        }
        if (is_open(edge, true)) {
          s_ref_time_cost[edge.is_row][edge.x][edge.y][outward][0] = 0;
        }
      }
    }
  }

  bool changed = true;
  while (changed) {
    changed = false;
    for (int row = 0; row < 2; row++) {
      for (int x = 0; x <= MAZE_SIZE; x++) {
        for (int y = 0; y <= MAZE_SIZE; y++) {
          for (int i = 0; i < 8; i++) {
            for (int k = 0; k <= last_step; k++) {
              int cost = s_ref_time_cost[row][x][y][i][k];
              if (cost == REF_COST_MAX) {
                continue;
              }
              dir8_t came_dir = (dir8_t)i;
              edge_t from = make_edge(row == 1, x, y);
              direction_t crossing = crossing_after(from, came_dir);
              for (int dir_index = 0; dir_index < 8; dir_index++) {
                dir8_t dir = (dir8_t)dir_index;
                if (!is_forward_move(crossing, dir)) {
                  continue;
                }
                edge_t to;
                int cell_x;
                int cell_y;
                if (!move_from(from, dir, &to, &cell_x, &cell_y)) {
                  continue;
                }
                if (!maze_is_inside(cell_x, cell_y) || !is_open(to, true)) {
                  continue;
                }
                int next_k = 1;
                if (dir == came_dir) {
                  next_k = k + 1;  /* 同じ向きに続ける（ゴールの入口の歩数 0 からなら 1 歩目） */
                }
                int next_cost = cost + time_step_cost(dir, next_k);
                if (next_k > last_step) {
                  next_k = last_step;
                }
                if (next_cost < s_ref_time_cost[to.is_row][to.x][to.y][dir][next_k]) {
                  s_ref_time_cost[to.is_row][to.x][to.y][dir][next_k] = next_cost;
                  changed = true;
                }
              }
            }
          }
        }
      }
    }
  }

  /* スタートの区画の北の壁を、ゴール側から見て南向き（南・南東・南西）に通る状態のうち、いちばん安いもの */
  int best = REF_COST_MAX;
  for (int k = 0; k <= last_step; k++) {
    if (s_ref_time_cost[1][0][1][DIR8_SOUTH][k] < best) {
      best = s_ref_time_cost[1][0][1][DIR8_SOUTH][k];
    }
    if (s_ref_time_cost[1][0][1][DIR8_SOUTH_EAST][k] < best) {
      best = s_ref_time_cost[1][0][1][DIR8_SOUTH_EAST][k];
    }
    if (s_ref_time_cost[1][0][1][DIR8_SOUTH_WEST][k] < best) {
      best = s_ref_time_cost[1][0][1][DIR8_SOUTH_WEST][k];
    }
  }
  return best;
}

/* dijkstra_find_route() が返した区画の並びのコストを、走行時間のコストで数え直す（ゴール側から） */
static int count_route_time_cost(void)
{
  int length = dijkstra_get_route_length();
  int last = length - 1;
  dir8_t previous = DIR8_NONE;  /* ゴールの入口からは、どの向きでも 1 歩目から数える */
  int run_length = 0;
  int cost = 0;
  for (int i = last - 1; i >= 1; i--) {
    direction_t heading_in = maze_direction_between(dijkstra_get_route_x(i - 1), dijkstra_get_route_y(i - 1),
                                                    dijkstra_get_route_x(i), dijkstra_get_route_y(i));
    direction_t heading_out = maze_direction_between(dijkstra_get_route_x(i), dijkstra_get_route_y(i),
                                                     dijkstra_get_route_x(i + 1), dijkstra_get_route_y(i + 1));
    dir8_t hop = reverse_dir8(hop_direction(heading_in, heading_out));  /* ゴール側から見た向き */
    if (hop == previous) {
      run_length = run_length + 1;
    } else {
      run_length = 1;
    }
    cost = cost + time_step_cost(hop, run_length);
    previous = hop;
  }
  return cost;
}

/* 表の形：1 歩目からだんだん安くなり（増えない）、どれも 1 以上。速さを上げないときは 1 歩のコストが同じ */
static void test_time_cost_table(void)
{
  printf("[8b] 走行時間のコストの表\n");
  dijkstra_set_time_cost_small_turn(300.0f, 300.0f, 1000.0f);
  check(dijkstra_get_orth_step_cost(1) == 60, "300mm/s のまま 90mm は 0.3 秒 = コスト 60（5ms 単位）");
  check(dijkstra_get_orth_step_cost(10) == 60, "最高速が 300 なら、何歩目でも 60");
  check(dijkstra_get_diag_step_cost(1) == 60, "斜め（小回りのジグザグ）の 1 歩も 60");

  dijkstra_set_time_cost_small_turn(300.0f, 1000.0f, 3000.0f);
  bool ok = true;
  for (int k = 1; k < DIJKSTRA_TABLE_LENGTH; k++) {
    if (dijkstra_get_orth_step_cost(k) < 1 || dijkstra_get_diag_step_cost(k) < 1) {
      ok = false;
    }
    if (k > 1 && dijkstra_get_orth_step_cost(k) > dijkstra_get_orth_step_cost(k - 1)) {
      ok = false;
    }
  }
  check(ok, "表はどれも 1 以上で、k 歩目は k−1 歩目より大きくない");
  check(dijkstra_get_orth_step_cost(30) < dijkstra_get_orth_step_cost(1), "長い直線ほど 1 歩が安い（速度が乗る）");
  check(dijkstra_get_orth_step_cost(30) == 18, "1000mm/s に乗ったら 1 歩 90mm は 0.09 秒 = コスト 18");
  dijkstra_set_step_cost();
  check(!dijkstra_is_time_cost(), "dijkstra_set_step_cost() で 3 つの数のコストに戻る");
}

/* ランダムな迷路で、走行時間のコストでも、ダイクストラの答えが本当の最短か */
static void test_dijkstra_exact_time(int maze_count, float max_speed_mm_s, float accel_mm_s2)
{
  printf("[8b] 走行時間のコスト（最高速 %.0fmm/s）で本当の最短か：ランダムな迷路 %d 個\n", max_speed_mm_s, maze_count);
  int not_shortest_count = 0;
  int wrong_cost_count = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 30001);
    make_random_true_maze();
    copy_true_maze_to_map();
    dijkstra_set_time_cost_small_turn(300.0f, max_speed_mm_s, accel_mm_s2);
    bool found = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
    if (!found) {
      not_shortest_count = not_shortest_count + 1;
    } else {
      if (dijkstra_get_route_cost() != calc_reference_time_cost(s_goal_x, s_goal_y, s_goal_width, s_goal_height)) {
        not_shortest_count = not_shortest_count + 1;
      }
      if (dijkstra_get_route_cost() != count_route_time_cost()) {
        wrong_cost_count = wrong_cost_count + 1;
      }
    }
    dijkstra_set_step_cost();
  }
  printf("  本当の最短でなかった迷路: %d 個、返した道のコストと報告したコストが違った迷路: %d 個\n",
         not_shortest_count, wrong_cost_count);
  check(not_shortest_count == 0, "走行時間のコストでも、ダイクストラの答えは本当の最短");
  check(wrong_cost_count == 0, "走行時間のコストでも、返した道のコストと報告したコストが同じ");
}

/* 経路の中の、探索用の左右のターンの数 */
static int count_small_turns(const path_t *path)
{
  int turns = 0;
  for (int i = 0; i < path->count; i++) {
    if (path->steps[i].motion == MOTION_TURN_LEFT || path->steps[i].motion == MOTION_TURN_RIGHT) {
      turns = turns + 1;
    }
  }
  return turns;
}

/* 中に壁がない迷路で (7,7) へ：3 つの数のコストではジグザグ（斜め）になり、
 * 走行時間のコスト（小回り、直進 1000mm/s）では曲がる回数が少なくなる */
static void test_time_cost_no_zigzag(void)
{
  printf("[8b] 走行時間のコストでは、小回りのジグザグを選ばない\n");
  make_open_true_maze();
  copy_true_maze_to_map();
  s_goal_x = 7;
  s_goal_y = 7;
  s_goal_width = 2;
  s_goal_height = 2;
  static path_t s_path;

  dijkstra_set_step_cost();
  path_make_shortest_small_turn(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path);
  int turns_step_cost = count_small_turns(&s_path);

  dijkstra_set_time_cost_small_turn(300.0f, 1000.0f, 3000.0f);
  bool found = path_make_shortest_small_turn(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path);
  int turns_time_cost = count_small_turns(&s_path);
  dijkstra_set_step_cost();

  printf("  ターンの数：3 つの数のコスト %d 回、走行時間のコスト %d 回\n", turns_step_cost, turns_time_cost);
  check(found, "道が見つかる");
  check(turns_time_cost <= 2, "走行時間のコストでは、曲がるのは 2 回まで（直進 → 曲がる → 直進）");
  check(replay_path(&s_path, 0, 0, DIR_NORTH, true), "その経路は壁を通らず、ゴールに着く");
}

/* ---------------------------------------------------------------------------
 * 9. 探索走行（sys/explore.c）のテスト
 *
 * explore.c が使う「機体を動かす」（ctrl/run.h）、「壁を見る」（ctrl/wall_ctrl.h）、
 * 「フェイルセーフ」（sys/failsafe.h）、「Flash に保存」（sys/flash.h）の関数を、ここで仮に作る（仮の機体）。
 * 仮の機体は、本当の迷路（s_true_wall）の上を 1 区画ずつ動き、おかしな使い方をされたら数える。
 *   - 壁に突っ込んだ
 *   - 走っているのに「発進」した、止まっているのに「直進」した など、状態に合わない動きを頼まれた
 *   - 止まっているのに壁を見た（壁は区画の入口の辺で見る）
 *   - 走っているあいだに Flash に保存した（保存中は CPU が止まるので、止まっているときだけ）
 * ------------------------------------------------------------------------- */

static int s_sim_x = 0;                /* 仮の機体の位置と向き */
static int s_sim_y = 0;
static direction_t s_sim_dir = DIR_NORTH;
static bool s_sim_stopped = true;      /* 区画の真ん中で止まっているか */
static bool s_sim_at_start = false;    /* スタート区画に置かれて、まだ走り出していないか */
static int s_sim_motion_count = 0;     /* 動きを頼まれた回数 */
static uint32_t s_sim_time_ms = 0;          /* 仮の時計 [ms]（timebase_get_ms() が返す。探索の時間の上限のテストで使う） */
static uint32_t s_sim_ms_per_motion = 0;    /* 動き 1 つで進める仮の時計 [ms]（ふだんは 0：時計は進まず、時間で帰らない） */
static int s_sim_failsafe_at = -1;     /* この回数目の動きでフェイルセーフを起こす（-1 なら起こさない） */
static bool s_sim_failsafe = false;    /* フェイルセーフで止まっているか */
static bool s_sim_all_walls = false;   /* true なら、センサがいつも「前・左・右とも壁あり」と答える（読み間違いの試験） */
static int s_sim_miss_front_every = 0; /* 前に壁がある区画に入ったとき、この回数に 1 回だけ前の壁を見落とす（0 なら見落とさない） */
static int s_sim_miss_front_wait = 0;  /* 次に見落とすまでの回数 */
static bool s_sim_front_missed = false;  /* 今いる区画の入口で、前の壁を見落としたか（次の直進で読み直して見つける） */
static int s_sim_recheck_count = 0;    /* 直進で前の壁を読み直して、まん中で止まった回数 */
#define SIM_RECHECK_MAX 64
static int s_sim_recheck_x[SIM_RECHECK_MAX];  /* 読み直して止まった区画と、そのときの向き（最初の SIM_RECHECK_MAX 回） */
static int s_sim_recheck_y[SIM_RECHECK_MAX];
static direction_t s_sim_recheck_dir[SIM_RECHECK_MAX];
static int s_sim_error_count = 0;      /* おかしな使い方をされた回数 */
static int s_sim_stop_count = 0;       /* 止まった回数（U ターンと、未知壁探索で計算するときなど） */
static int s_sim_known_count = 0;      /* 既知区間加速（run_search_known_straight）で走った回数 */
static int s_sim_known_cells = 0;      /* 既知区間加速で走った区画の数の合計 */
static int s_sim_too_close_every = 0;  /* 横の壁が近すぎると答える間隔（壁のある側を見た回数で数える。0 なら答えない） */
static int s_sim_too_close_wait = 0;   /* 次に「近すぎる」と答えるまでの回数 */
static int s_sim_side_align_count = 0; /* 横壁合わせ（run_search_align_to_side）をした回数 */
static int s_sim_save_count = 0;       /* Flash に保存した回数 */
static int s_sim_after_failsafe_count = 0;  /* フェイルセーフで止まったあとに、動きを頼まれた回数（run.h の約束では 0 のはず） */
static bool s_sim_uturn_only = false;  /* true なら、止まったあとの発進は U ターンだけのはず（往復・片道は、U ターンと最後のほかで止まらない） */

/* 迷路の地図の写し（フェイルセーフで戻した結果と比べるため） */
typedef struct {
  wall_state_t walls[MAZE_SIZE][MAZE_SIZE][4];
  bool visited[MAZE_SIZE][MAZE_SIZE];
} map_copy_t;

/* 壁を記録する直前の地図の写し。新しい MAZE_UNDO_CELL_COUNT 回ぶん（[0] がいちばん古い） */
static map_copy_t s_sim_before_record[MAZE_UNDO_CELL_COUNT];
static int s_sim_before_record_count = 0;
static map_copy_t s_sim_at_place;  /* スタートに置いたときの地図 */
static map_copy_t s_sim_flash;     /* 最後に Flash に保存した地図 */

/* 今の地図を写す */
static void copy_map(map_copy_t *copy)
{
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      for (int i = 0; i < 4; i++) {
        copy->walls[x][y][i] = maze_map_get_wall(x, y, (direction_t)i);
      }
      copy->visited[x][y] = maze_map_is_visited(x, y);
    }
  }
}

/* 2 つの地図の写しが同じか */
static bool same_map(const map_copy_t *first, const map_copy_t *second)
{
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      for (int i = 0; i < 4; i++) {
        if (first->walls[x][y][i] != second->walls[x][y][i]) {
          return false;
        }
      }
      if (first->visited[x][y] != second->visited[x][y]) {
        return false;
      }
    }
  }
  return true;
}

/* おかしな使い方をされたことを数える。最初の数回だけ表示する */
static void sim_error(const char *message)
{
  if (s_sim_error_count < 5) {
    printf("  仮の機体: %s（(%d,%d) 向き %d）\n", message, s_sim_x, s_sim_y, s_sim_dir);
  }
  s_sim_error_count = s_sim_error_count + 1;
}

/* 機体をスタート区画に北向きに置く（走らせる前に呼ぶ）。数えたものも 0 に戻す */
static void sim_place_at_start(int failsafe_at)
{
  s_sim_x = 0;
  s_sim_y = 0;
  s_sim_dir = DIR_NORTH;
  s_sim_stopped = true;
  s_sim_at_start = true;
  s_sim_motion_count = 0;
  s_sim_failsafe_at = failsafe_at;
  s_sim_failsafe = false;
  s_sim_error_count = 0;
  s_sim_stop_count = 0;
  s_sim_known_count = 0;
  s_sim_known_cells = 0;
  s_sim_too_close_wait = s_sim_too_close_every;
  s_sim_side_align_count = 0;
  s_sim_save_count = 0;
  s_sim_after_failsafe_count = 0;
  s_sim_before_record_count = 0;
  s_sim_miss_front_wait = s_sim_miss_front_every;
  s_sim_front_missed = false;
  s_sim_recheck_count = 0;
  copy_map(&s_sim_at_place);
}

/* 仮の大会の迷路の大きさ（sys/goal.c の代わり。sys/explore.c の「時間で帰る」が、時間の上限を選ぶのに読む） */
static int s_sim_contest_size = CONTEST_SIZE_16;

int goal_get_contest_size(void)
{
  return s_sim_contest_size;
}

/* 仮の時計（sys/explore.c の「時間で帰る」が読む） */
uint32_t timebase_get_ms(void)
{
  return s_sim_time_ms;
}

/* 動きを 1 つ頼まれた。フェイルセーフを起こす回数になったら起こす。
 * フェイルセーフで止まっていれば false（動かない。本物の機体も、モーターが止まっているので動かない） */
static bool sim_begin_motion(void)
{
  if (s_sim_failsafe) {
    s_sim_after_failsafe_count = s_sim_after_failsafe_count + 1;
    return false;
  }
  s_sim_motion_count = s_sim_motion_count + 1;
  s_sim_time_ms = s_sim_time_ms + s_sim_ms_per_motion;
  if (s_sim_motion_count == s_sim_failsafe_at) {
    s_sim_failsafe = true;
    s_sim_stopped = true;
    return false;
  }
  return true;
}

/* 向き dir に 1 区画進み、次の区画の入口の辺へ行く。壁があれば突っ込んだとして数える */
static void sim_go(direction_t dir)
{
  s_sim_dir = dir;
  if (s_true_wall[s_sim_x][s_sim_y][dir]) {
    sim_error("壁に突っ込んだ");
    return;
  }
  s_sim_x = maze_next_x(s_sim_x, dir);
  s_sim_y = maze_next_y(s_sim_y, dir);
  s_sim_stopped = false;
}

/* 走っているときにだけ頼んでよい動きか調べる */
static void sim_must_be_moving(const char *name)
{
  if (s_sim_stopped) {
    sim_error(name);
  }
}

/* スタート区画から走り出し、北隣の区画 (0, 1) の入口の辺へ行く */
void run_search_start(void)
{
  if (!sim_begin_motion()) {
    return;
  }
  if (!s_sim_at_start) {
    sim_error("スタートに置いていないのに走り出した");
  }
  s_sim_at_start = false;
  sim_go(DIR_NORTH);
}

/* 走っている → 1 区画まっすぐ進む。入口で前の壁を見落としていたら、本物と同じく進み始めてすぐに読み直して見つけ、
 * 今の区画の真ん中で止まって true を返す（ctrl/run.c の go_straight_one_cell()） */
bool run_search_straight(void)
{
  if (!sim_begin_motion()) {
    return false;
  }
  sim_must_be_moving("止まっているのに直進した");
  if (s_sim_front_missed && s_true_wall[s_sim_x][s_sim_y][s_sim_dir]) {
    s_sim_front_missed = false;
    s_sim_stopped = true;
    s_sim_stop_count = s_sim_stop_count + 1;
    if (s_sim_recheck_count < SIM_RECHECK_MAX) {
      s_sim_recheck_x[s_sim_recheck_count] = s_sim_x;
      s_sim_recheck_y[s_sim_recheck_count] = s_sim_y;
      s_sim_recheck_dir[s_sim_recheck_count] = s_sim_dir;
    }
    s_sim_recheck_count = s_sim_recheck_count + 1;
    return true;
  }
  sim_go(s_sim_dir);
  return false;
}

/* 走っている → 見たことのある区画を cells 区画まっすぐ進む（既知区間加速）。
 * 通る区画（今の区画から、着く区画の手前まで）が、どれも壁を記録した区画かも調べる */
void run_search_known_straight(int cells)
{
  if (!sim_begin_motion()) {
    return;
  }
  sim_must_be_moving("止まっているのに既知区間加速で走った");
  s_sim_known_count = s_sim_known_count + 1;
  s_sim_known_cells = s_sim_known_cells + cells;
  for (int i = 0; i < cells; i++) {
    if (!maze_map_is_visited(s_sim_x, s_sim_y)) {
      sim_error("見たことのない区画を、既知区間加速で走った");
    }
    sim_go(s_sim_dir);
  }
}

/* 走っている → 左の区画へ曲がる */
void run_search_turn_left(void)
{
  if (!sim_begin_motion()) {
    return;
  }
  sim_must_be_moving("止まっているのにスラロームした");
  sim_go(maze_turn_left(s_sim_dir));
}

/* 走っている → 右の区画へ曲がる */
void run_search_turn_right(void)
{
  if (!sim_begin_motion()) {
    return;
  }
  sim_must_be_moving("止まっているのにスラロームした");
  sim_go(maze_turn_right(s_sim_dir));
}

/* 走っている → 今の区画の真ん中で止まる。止まった回数を数える */
void run_search_stop_at_center(void)
{
  if (!sim_begin_motion()) {
    return;
  }
  sim_must_be_moving("止まっているのに、また止まった");
  s_sim_stopped = true;
  s_sim_stop_count = s_sim_stop_count + 1;
}

/* 最短走行の仮の機体（その 2。下の 10.）の位置と向き。最短走行がゴールで止まったあと、壁を見たり、
 * 反対を向いたりするときに使うので、ここで先に作っておく */
static bool s_fast_mode = false;        /* true なら、最短走行を走らせている（壁の答えと、反対を向く動きは、その 2 が受ける） */
static float s_fast_x_mm = 0.0f;       /* 仮の機体 その 2 の位置（区画 (0,0) の左下の角が原点）と向き（北が 90°） */
static float s_fast_y_mm = 0.0f;
static float s_fast_heading_deg = 90.0f;
static int s_fast_turn_back_count = 0; /* ゴールで止まったあと、反対を向いた回数 */
static int s_fast_error_count = 0;     /* おかしな頼まれ方をした回数 */
static bool s_fast_stopped = false;    /* 最後に止まったか */
static void fast_error(const char *message);

/* 仮の機体 その 2 の向きを、迷路の向き（北・東・南・西）にする */
static direction_t fast_direction(void)
{
  float heading_deg = fmodf(s_fast_heading_deg + 3600.0f, 360.0f);
  if (fabsf(heading_deg - 90.0f) < 1.0f) {
    return DIR_NORTH;
  }
  if (fabsf(heading_deg - 180.0f) < 1.0f) {
    return DIR_WEST;
  }
  if (fabsf(heading_deg - 270.0f) < 1.0f) {
    return DIR_SOUTH;
  }
  return DIR_EAST;
}

/* 仮の機体 その 2 がいる区画 */
static int fast_cell_x(void)
{
  return (int)floorf(s_fast_x_mm / CELL_MM);
}

static int fast_cell_y(void)
{
  return (int)floorf(s_fast_y_mm / CELL_MM);
}

/* 止まっている → 向きを変えて発進し、次の区画の入口の辺へ行く */
void run_search_go_from_center(run_turn_t turn)
{
  if (!sim_begin_motion()) {
    return;
  }
  if (!s_sim_stopped) {
    sim_error("走っているのに、止まったところからの発進をした");
  }
  if (s_sim_uturn_only && turn != RUN_TURN_BACK) {
    sim_error("往復・片道で、U ターンのほかで止まった");
  }
  direction_t dir = s_sim_dir;
  if (turn == RUN_TURN_LEFT) {
    dir = maze_turn_left(dir);
  } else if (turn == RUN_TURN_RIGHT) {
    dir = maze_turn_right(dir);
  } else if (turn == RUN_TURN_BACK) {
    dir = maze_turn_back(dir);
  }
  sim_go(dir);
}

/* 止まっている → その場で反対を向いて止まる（スタート区画に戻ったとき） */
static int s_sim_turn_back_count = 0;  /* 呼ばれた回数 */
void run_search_turn_back_at_center(void)
{
  if (s_fast_mode) {
    /* 最短走行がゴールで止まったあと：止まっていて、区画のまん中にいるかを調べてから、反対を向く */
    if (!s_fast_stopped) {
      fast_error("最短走行で、走っているのに、その場で反対を向いた");
    }
    s_fast_heading_deg = s_fast_heading_deg + 180.0f;
    s_fast_turn_back_count = s_fast_turn_back_count + 1;
    return;
  }
  if (!sim_begin_motion()) {
    return;
  }
  if (!s_sim_stopped) {
    sim_error("走っているのに、その場で反対を向いた");
  }
  if (s_sim_x != 0 || s_sim_y != 0) {
    sim_error("スタート区画のほかで、その場で反対を向いた");
  }
  s_sim_dir = maze_turn_back(s_sim_dir);
  s_sim_turn_back_count = s_sim_turn_back_count + 1;
}

/* 止まっている → お尻を後ろの壁に当てる（スタート区画で北を向いたあと） */
static int s_sim_back_to_wall_count = 0;  /* 呼ばれた回数 */
void run_search_back_to_wall(void)
{
  if (!s_sim_stopped) {
    sim_error("走っているのに、後ろへ下がった");
  }
  if (s_sim_x != 0 || s_sim_y != 0 || s_sim_dir != DIR_NORTH) {
    sim_error("スタート区画で北を向いていないのに、後ろへ下がった");
  }
  s_sim_back_to_wall_count = s_sim_back_to_wall_count + 1;
}

/* 区画のまん中で止まっているときの前の壁（sys/shortest.c のゴール）。シミュレーションでは、入口で見るときと同じにする */
/* 区画のまん中で止まっているときに、前に壁があるか。最短走行がゴールで止まったときは、その 2 の位置で答える。
 * 探索では、止まっていてまっすぐ発進する前に見直すとき（sys/explore.c の front_wall_seen_at_center()）に呼ばれる。
 * まん中からは前の壁が近いので、見落とさずに本当の迷路のとおり答える */
bool wall_ctrl_has_wall_front_at_center(void)
{
  if (s_fast_mode) {
    return wall_ctrl_has_wall_front();
  }
  if (!s_sim_stopped) {
    sim_error("走っているのに、まん中用の前の壁を見た");
  }
  return s_true_wall[s_sim_x][s_sim_y][s_sim_dir];
}

/* 壁を見る。explore.c は前・左・右の順に見てから記録するので、前を見たときに「記録する直前の地図」を写しておく */
bool wall_ctrl_has_wall_front(void)
{
  if (s_fast_mode) {
    return s_true_wall[fast_cell_x()][fast_cell_y()][fast_direction()];  /* 最短走行がゴールで止まったとき */
  }
  if (s_sim_stopped) {
    sim_error("止まっているのに壁を見た");
  }
  if (s_sim_before_record_count == MAZE_UNDO_CELL_COUNT) {
    for (int i = 0; i + 1 < MAZE_UNDO_CELL_COUNT; i++) {
      s_sim_before_record[i] = s_sim_before_record[i + 1];
    }
    s_sim_before_record_count = MAZE_UNDO_CELL_COUNT - 1;
  }
  copy_map(&s_sim_before_record[s_sim_before_record_count]);
  s_sim_before_record_count = s_sim_before_record_count + 1;

  if (s_sim_all_walls) {
    return true;
  }
  s_sim_front_missed = false;
  bool has_wall = s_true_wall[s_sim_x][s_sim_y][s_sim_dir];
  if (has_wall && s_sim_miss_front_every > 0) {
    /* 前の壁を見落とす試験：前に壁があるとき、決めた回数に 1 回だけ「壁なし」と答える */
    s_sim_miss_front_wait = s_sim_miss_front_wait - 1;
    if (s_sim_miss_front_wait <= 0) {
      s_sim_miss_front_wait = s_sim_miss_front_every;
      s_sim_front_missed = true;
      return false;
    }
  }
  return has_wall;
}

/* 左の壁があるか（本当の迷路を見て答える） */
bool wall_ctrl_has_wall_left(void)
{
  if (s_fast_mode) {
    return s_true_wall[fast_cell_x()][fast_cell_y()][maze_turn_left(fast_direction())];
  }
  if (s_sim_all_walls) {
    return true;
  }
  return s_true_wall[s_sim_x][s_sim_y][maze_turn_left(s_sim_dir)];
}

/* 右の壁があるか（本当の迷路を見て答える） */
bool wall_ctrl_has_wall_right(void)
{
  if (s_fast_mode) {
    return s_true_wall[fast_cell_x()][fast_cell_y()][maze_turn_right(fast_direction())];
  }
  if (s_sim_all_walls) {
    return true;
  }
  return s_true_wall[s_sim_x][s_sim_y][maze_turn_right(s_sim_dir)];
}

/* 横の壁が近すぎるか（仮）：その側に壁があるとき、s_sim_too_close_every 回に 1 回だけ「近すぎる」と答える */
static bool sim_too_close(bool has_wall)
{
  if (s_sim_too_close_every == 0 || !has_wall) {
    return false;
  }
  if (s_sim_stopped) {
    sim_error("止まっているのに、横の壁が近すぎるかを見た");
  }
  s_sim_too_close_wait = s_sim_too_close_wait - 1;
  if (s_sim_too_close_wait > 0) {
    return false;
  }
  s_sim_too_close_wait = s_sim_too_close_every;
  return true;
}

bool wall_ctrl_is_left_too_close(void)
{
  return sim_too_close(wall_ctrl_has_wall_left());
}

bool wall_ctrl_is_right_too_close(void)
{
  return sim_too_close(wall_ctrl_has_wall_right());
}

/* 横壁合わせ：止まっているときだけ頼んでよい。その側に壁がなければおかしい。位置と向きは変わらない */
void run_search_align_to_side(bool is_left)
{
  if (!sim_begin_motion()) {
    return;
  }
  if (!s_sim_stopped) {
    sim_error("走っているのに、横壁合わせをした");
  }
  direction_t side = maze_turn_right(s_sim_dir);
  if (is_left) {
    side = maze_turn_left(s_sim_dir);
  }
  if (!s_true_wall[s_sim_x][s_sim_y][side]) {
    sim_error("壁のない側で、横壁合わせをした");
  }
  s_sim_side_align_count = s_sim_side_align_count + 1;
}

/* フェイルセーフで止まっているか */
bool failsafe_is_stopped(void)
{
  return s_sim_failsafe;
}

/* 迷路の保存：止まっているかを調べ、保存した回数を数えて、地図を写しておく。いつもうまくいく（true） */
bool flash_save_maze(void)
{
  if (!s_sim_stopped) {
    sim_error("走っているあいだに Flash に保存した");
  }
  s_sim_save_count = s_sim_save_count + 1;
  copy_map(&s_sim_flash);
  return true;
}

/* 全部の壁を知っているときの最短経路のコスト（未知壁探索の目標） */
static int best_route_cost(void)
{
  copy_true_maze_to_map();
  if (!dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true)) {
    return -1;
  }
  return dijkstra_get_route_cost();
}

/* 今の地図（探索で見た壁）での最短経路のコスト */
static int recorded_route_cost(void)
{
  if (!dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true)) {
    return -1;
  }
  return dijkstra_get_route_cost();
}

/* 走り方の名前（表示用） */
static const char *explore_type_name(explore_type_t type)
{
  if (type == EXPLORE_ONE_WAY) {
    return "片道";
  }
  if (type == EXPLORE_UNKNOWN_WALLS) {
    return "未知壁探索";
  }
  if (type == EXPLORE_UNKNOWN_WALLS_KNOWN) {
    return "未知壁探索＋既知区間加速";
  }
  if (type == EXPLORE_FULL) {
    return "全面探索";
  }
  if (type == EXPLORE_FULL_KNOWN) {
    return "全面探索＋既知区間加速";
  }
  return "往復";
}

/* 未知壁探索（既知区間加速ありも）か */
static bool is_unknown_walls_type(explore_type_t type)
{
  if (type == EXPLORE_UNKNOWN_WALLS || type == EXPLORE_UNKNOWN_WALLS_KNOWN) {
    return true;
  }
  return false;
}

/* 全面探索（既知区間加速ありも）か */
static bool is_full_type(explore_type_t type)
{
  if (type == EXPLORE_FULL || type == EXPLORE_FULL_KNOWN) {
    return true;
  }
  return false;
}

/* 行ける区画（スタートから本当の迷路でたどり着ける区画）に、まだ見ていない壁が残っている数。
 * skip_dead_ends なら、行き止まりとして塞いだ区画（search_is_dead_end()）は数えない */
static int count_reachable_unknown_cells(bool skip_dead_ends)
{
  static bool reached[MAZE_SIZE][MAZE_SIZE];
  static int queue_x[MAZE_SIZE * MAZE_SIZE];
  static int queue_y[MAZE_SIZE * MAZE_SIZE];
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      reached[x][y] = false;
    }
  }
  int read = 0;
  int write = 0;
  reached[0][0] = true;
  queue_x[write] = 0;
  queue_y[write] = 0;
  write = write + 1;
  int count = 0;
  while (read < write) {
    int x = queue_x[read];
    int y = queue_y[read];
    read = read + 1;
    bool unknown = false;
    for (int i = 0; i < 4; i++) {
      direction_t dir = (direction_t)i;
      if (maze_map_get_wall(x, y, dir) == WALL_UNKNOWN) {
        unknown = true;
      }
      if (s_true_wall[x][y][dir]) {
        continue;
      }
      int next_x = maze_next_x(x, dir);
      int next_y = maze_next_y(y, dir);
      if (!maze_is_inside(next_x, next_y) || reached[next_x][next_y]) {
        continue;
      }
      reached[next_x][next_y] = true;
      queue_x[write] = next_x;
      queue_y[write] = next_y;
      write = write + 1;
    }
    if (skip_dead_ends && search_is_dead_end(x, y)) {
      unknown = false;
    }
    if (unknown) {
      count = count + 1;
    }
  }
  return count;
}

/* 空の迷路から、走り方 type で探索させる。最後まで走り、終わりの場所・保存・壁が正しければ true。
 * 未知壁探索なら、最短経路が全部の壁を知っているときと同じ速さかも調べる。verbose なら結果を表示する */
static bool explore_and_check(explore_type_t type, bool verbose)
{
  int best_cost = best_route_cost();

  maze_map_init();
  sim_place_at_start(-1);
  s_sim_turn_back_count = 0;
  s_sim_back_to_wall_count = 0;
  if (!is_unknown_walls_type(type)) {
    s_sim_uturn_only = true;  /* 往復・片道・全面探索は計算のために止まらない */
  }
  explore_result_t result = explore_run(type, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  s_sim_uturn_only = false;

  bool ok = true;
  if (result != EXPLORE_RESULT_DONE) {
    ok = false;
  }
  if (s_sim_error_count != 0) {
    ok = false;
  }
  if (!s_sim_stopped) {
    ok = false;  /* 最後は止まっている */
  }
  map_copy_t now;
  copy_map(&now);
  if (s_sim_save_count != 1 || !same_map(&s_sim_flash, &now)) {
    ok = false;  /* 最後に 1 回だけ、最後の迷路を保存する */
  }
  if (count_wrong_walls() != 0) {
    ok = false;
  }
  if (type == EXPLORE_ONE_WAY) {
    if (!is_in_goal(s_sim_x, s_sim_y)) {
      ok = false;
    }
  } else {
    if (s_sim_x != 0 || s_sim_y != 0) {
      ok = false;
    }
    /* スタートに戻ったら、北を向いて止まる（2026-11-10） */
    if (s_sim_dir != DIR_NORTH || s_sim_turn_back_count != 1 || s_sim_back_to_wall_count != 1) {
      ok = false;  /* 北を向いて、お尻を後ろの壁に当てて終わる */
    }
  }
  if (type == EXPLORE_ONE_WAY && s_sim_turn_back_count != 0) {
    ok = false;  /* 片道はゴールで止まるだけ */
  }
  int cost = recorded_route_cost();
  if (is_unknown_walls_type(type) && cost != best_cost) {
    ok = false;
  }
  /* 全面探索：行ける区画は、行き止まりとして塞いだ区画のほかは全部見て（時間で帰ったときのほか）、最短経路も同じ。
   * 塞いだ区画は、最後の壁で数え直してから数える */
  if (is_full_type(type)) {
    search_update_dead_ends();
  }
  if (is_full_type(type) && !explore_was_time_up()) {
    if (count_reachable_unknown_cells(true) != 0 || cost != best_cost) {
      ok = false;
    }
  }

  if (verbose) {
    printf("  %s: 動き %d 回（うち既知区間加速 %d 回・%d 区画）、止まった %d 回、最後の位置 (%d,%d)、最短経路のコスト %d（全部の壁を知っているとき %d）\n",
           explore_type_name(type), s_sim_motion_count, s_sim_known_count, s_sim_known_cells, s_sim_stop_count, s_sim_x, s_sim_y, cost, best_cost);
  }
  if (verbose && is_full_type(type)) {
    printf("    行ける区画で、見ていない壁が残った区画 %d 個（そのうち、行き止まりとして塞いでいない区画 %d 個）\n",
           count_reachable_unknown_cells(false), count_reachable_unknown_cells(true));
  }
  return ok;
}

/* 迷路ファイルの迷路で、3 つの走り方を試す。
 * unknown_walls_stop_count は、未知壁探索で止まるはずの回数（前に確かめた値）。
 * 「見に行く壁がなくなったら、止まらずに帰る」などの止まり方が変わっていないかを見る。
 * explore.c の止まり方を変えたときは、変わった理由を確かめてから、この数を直す */
static void test_explore_types(const char *file_path, int unknown_walls_stop_count)
{
  printf("[9] 探索走行（explore.c）: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  check(explore_and_check(EXPLORE_ROUND_TRIP, true), "往復：スタートに戻って止まり、保存する");
  check(explore_and_check(EXPLORE_ONE_WAY, true), "片道：ゴールで止まり、保存する");
  check(explore_and_check(EXPLORE_UNKNOWN_WALLS, true), "未知壁探索：スタートに戻り、最短経路が全部の壁を知っているときと同じ");
  check(s_sim_stop_count == unknown_walls_stop_count, "未知壁探索で止まった回数が、前に確かめた回数と同じ");
  int motions_without_known = s_sim_motion_count;
  check(explore_and_check(EXPLORE_UNKNOWN_WALLS_KNOWN, true), "未知壁探索＋既知区間加速：No.3 と同じく、スタートに戻り、最短経路が同じ");
  check(s_sim_stop_count == unknown_walls_stop_count, "既知区間加速でも、止まる回数は No.3 と同じ（同じ道を通る）");
  check(s_sim_known_count > 0 && s_sim_motion_count < motions_without_known, "既知区間加速を使い、動きの回数が No.3 より少ない");
  check(explore_and_check(EXPLORE_FULL, true), "全面探索：行ける区画の壁を全部見て、スタートに戻り、最短経路が全部の壁を知っているときと同じ");
  check(explore_and_check(EXPLORE_FULL_KNOWN, true), "全面探索＋既知区間加速：同じく、全部見てスタートに戻る");
  check(s_sim_known_count > 0, "全面探索＋既知区間加速で、既知区間加速を使う");
}

/* 横壁合わせ：ときどき「横の壁が近すぎる」と答えても、どの走り方も正しく終わり、未知壁探索の最短経路が変わらないか */
static void test_explore_side_align(const char *file_path)
{
  printf("[9] 探索走行：横の壁が近すぎたら、まん中で止まって横壁合わせ: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  s_sim_too_close_every = 7;
  int best_cost = best_route_cost();
  explore_type_t types[4] = {EXPLORE_ROUND_TRIP, EXPLORE_ONE_WAY, EXPLORE_UNKNOWN_WALLS, EXPLORE_UNKNOWN_WALLS_KNOWN};
  bool ok = true;
  int align_total = 0;
  for (int i = 0; i < 4; i++) {
    maze_map_init();
    sim_place_at_start(-1);
    explore_result_t result = explore_run(types[i], s_goal_x, s_goal_y, s_goal_width, s_goal_height);
    align_total = align_total + s_sim_side_align_count;
    if (result != EXPLORE_RESULT_DONE || s_sim_error_count != 0 || count_wrong_walls() != 0 || !s_sim_stopped) {
      ok = false;
    }
    if (is_unknown_walls_type(types[i]) && recorded_route_cost() != best_cost) {
      ok = false;
    }
  }
  s_sim_too_close_every = 0;
  printf("  横壁合わせをした回数（4 つの走り方の合計）%d 回\n", align_total);
  check(ok, "横壁合わせをしても、4 つの走り方が正しく終わり、未知壁探索の最短経路は同じ");
  check(align_total > 0, "横壁合わせを、ちゃんと使った");
}

/* 前の壁の読み直し（ctrl/run.c の go_straight_one_cell()、sys/explore.c の「前の壁を読み直して止まる」）：
 * 区画の入口でときどき前の壁を見落としても、まっすぐ進もうとしたときに読み直して真ん中で止まり、壁に突っ込まずに
 * 探索が終わるか。見落としたあと、まっすぐ進まずに曲がったときは、その壁は「壁なし」のまま残ることがあるので、
 * 地図が本当の迷路と同じかは調べない（止まって直した壁が「あり」になっているかは調べる） */
static void test_explore_front_recheck(const char *file_path)
{
  printf("[9] 探索走行：入口で前の壁を見落としても、直進で読み直して真ん中で止まる: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  s_sim_miss_front_every = 5;
  explore_type_t types[3] = {EXPLORE_ROUND_TRIP, EXPLORE_ONE_WAY, EXPLORE_UNKNOWN_WALLS};
  bool ok = true;
  bool wall_fixed = true;
  int recheck_total = 0;
  for (int i = 0; i < 3; i++) {
    maze_map_init();
    sim_place_at_start(-1);
    explore_result_t result = explore_run(types[i], s_goal_x, s_goal_y, s_goal_width, s_goal_height);
    recheck_total = recheck_total + s_sim_recheck_count;
    if (result != EXPLORE_RESULT_DONE || s_sim_error_count != 0 || !s_sim_stopped) {
      printf("  走り方 %d: 結果 %d、おかしな動き %d 回\n", types[i], result, s_sim_error_count);
      ok = false;
    }
    /* 読み直して止まったところの前の壁は、地図で「あり」に直っているはず */
    for (int index = 0; index < s_sim_recheck_count && index < SIM_RECHECK_MAX; index++) {
      if (maze_map_get_wall(s_sim_recheck_x[index], s_sim_recheck_y[index], s_sim_recheck_dir[index]) != WALL_EXIST) {
        wall_fixed = false;
      }
    }
  }
  s_sim_miss_front_every = 0;
  printf("  読み直して止まった回数（3 つの走り方の合計）%d 回\n", recheck_total);
  check(ok, "前の壁を見落としても、壁に突っ込まずに 3 つの走り方が終わる");
  check(recheck_total > 0, "読み直して止まるところを、ちゃんと通った");
  check(wall_fixed, "読み直して止まったところの前の壁が、地図で「あり」になっている");
  s_sim_front_missed = false;
}

/* 走り方 type で、failsafe_at 回目の動きでフェイルセーフを起こす。
 * 最後の 5 区画ぶんが戻って保存されるか、そのあとスタートに置き直して続きから探索できるかを調べる */
static bool failsafe_and_continue(explore_type_t type, int failsafe_at)
{
  int best_cost = best_route_cost();
  bool ok = true;

  /* 1. 空の迷路から走らせて、途中でフェイルセーフを起こす */
  maze_map_init();
  sim_place_at_start(failsafe_at);
  explore_result_t result = explore_run(type, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  if (result != EXPLORE_RESULT_FAILSAFE) {
    /* フェイルセーフを起こす前に走り終わった（この回数では試せない）なら true。
     * フェイルセーフが起きたのに、ほかの結果を答えたなら false */
    return !s_sim_failsafe;
  }

  /* 2. 最後に壁を記録した 5 区画ぶんが、記録する前に戻っているか（1 回も記録していなければ、置いたときのまま） */
  map_copy_t now;
  copy_map(&now);
  if (s_sim_before_record_count > 0) {
    if (!same_map(&now, &s_sim_before_record[0])) {
      ok = false;
    }
  } else {
    if (!same_map(&now, &s_sim_at_place)) {
      ok = false;
    }
  }
  if (s_sim_save_count != 1 || !same_map(&s_sim_flash, &now)) {
    ok = false;  /* 戻したあとの迷路を 1 回保存する */
  }
  if (s_sim_error_count != 0 || s_sim_after_failsafe_count != 0) {
    ok = false;  /* おかしな動き、フェイルセーフのあとの動きを頼まない */
  }

  /* 3. スタートに置き直して、続きから同じ走り方で探索する */
  sim_place_at_start(-1);
  result = explore_run(type, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  if (result != EXPLORE_RESULT_DONE || s_sim_error_count != 0 || count_wrong_walls() != 0) {
    ok = false;
  }
  if (is_unknown_walls_type(type) && recorded_route_cost() != best_cost) {
    ok = false;
  }
  return ok;
}

/* フェイルセーフで止まったときのテスト（迷路ファイルの迷路で、起こす時刻をいろいろ変える） */
static void test_explore_failsafe(const char *file_path)
{
  printf("[9] 探索走行：フェイルセーフで止まったとき: %s\n", file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  int fail_count = 0;
  int tried_count = 0;
  for (int failsafe_at = 1; failsafe_at <= 400; failsafe_at = failsafe_at + 7) {
    if (!failsafe_and_continue(EXPLORE_ROUND_TRIP, failsafe_at)) {
      fail_count = fail_count + 1;
    }
    if (!failsafe_and_continue(EXPLORE_ONE_WAY, failsafe_at)) {
      fail_count = fail_count + 1;
    }
    if (!failsafe_and_continue(EXPLORE_UNKNOWN_WALLS, failsafe_at)) {
      fail_count = fail_count + 1;
    }
    tried_count = tried_count + 3;
  }
  printf("  試した回数 %d、うまくいかなかった回数 %d\n", tried_count, fail_count);
  check(fail_count == 0, "最後の 5 区画ぶんを戻して保存し、続きから探索できる");
}

/* 走り方 type で、動き 1 つに ms_per_motion [ms] かかるとして探索させる。スタートに戻って北を向いて止まり、1 回保存し、
 * 壁を読み間違えずに終われば true。片道でも、時間で帰ったときはスタートに戻る */
static bool explore_with_clock(explore_type_t type, uint32_t ms_per_motion)
{
  maze_map_init();
  sim_place_at_start(-1);
  s_sim_turn_back_count = 0;
  s_sim_back_to_wall_count = 0;
  s_sim_time_ms = 0;
  s_sim_ms_per_motion = ms_per_motion;
  if (!is_unknown_walls_type(type)) {
    s_sim_uturn_only = true;  /* 往復・片道・全面探索は、時間で帰るときも止まらない */
  }
  explore_result_t result = explore_run(type, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  s_sim_uturn_only = false;
  s_sim_ms_per_motion = 0;

  bool ok = true;
  if (result != EXPLORE_RESULT_DONE || s_sim_error_count != 0 || !s_sim_stopped || count_wrong_walls() != 0) {
    ok = false;
  }
  if (s_sim_save_count != 1) {
    ok = false;
  }
  bool should_be_at_start = true;
  if (type == EXPLORE_ONE_WAY && !explore_was_time_up()) {
    should_be_at_start = false;  /* 片道で、時間の前にゴールに着いた */
  }
  if (should_be_at_start) {
    if (s_sim_x != 0 || s_sim_y != 0 || s_sim_dir != DIR_NORTH || s_sim_turn_back_count != 1 || s_sim_back_to_wall_count != 1) {
      ok = false;
    }
  } else {
    if (!is_in_goal(s_sim_x, s_sim_y)) {
      ok = false;
    }
  }
  return ok;
}

/* 探索の時間の上限（sys/explore.c の「時間で帰る」）：上限をこえたら、行き・未知壁探索・全面探索のどこからでも、
 * スタートだけを目的地にして帰ってくる */
static void test_explore_time_limit(const char *file_path)
{
  printf("[9] 探索走行：時間の上限（16×16 の大会）%d 秒をこえたら、スタートへ帰る: %s\n", EXPLORE_TIME_LIMIT_16_MS / 1000, file_path);
  if (!load_maze_file(file_path)) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  explore_type_t types[6] = {EXPLORE_ROUND_TRIP, EXPLORE_ONE_WAY, EXPLORE_UNKNOWN_WALLS, EXPLORE_UNKNOWN_WALLS_KNOWN,
                             EXPLORE_FULL, EXPLORE_FULL_KNOWN};
  bool ok = true;
  bool early_all_time_up = true;
  bool fewer_motions = true;
  bool untimed_not_time_up = true;
  for (int i = 0; i < 6; i++) {
    /* 時計が進まないとき（ふつうのテスト）は、時間では帰らない */
    if (!explore_with_clock(types[i], 0)) {
      ok = false;
    }
    if (explore_was_time_up()) {
      untimed_not_time_up = false;
    }
    int untimed_motions = s_sim_motion_count;

    /* 時間の上限が、20・100・250 回目の動きのあたりで来るようにする */
    int limit_motions[3] = {20, 100, 250};
    int timed_motions[3] = {0, 0, 0};
    for (int limit_index = 0; limit_index < 3; limit_index++) {
      uint32_t ms_per_motion = EXPLORE_TIME_LIMIT_16_MS / limit_motions[limit_index] + 1;
      if (!explore_with_clock(types[i], ms_per_motion)) {
        ok = false;
      }
      if (limit_index == 0 && !explore_was_time_up()) {
        early_all_time_up = false;  /* 20 回目では、どの走り方もまだ終わらないので、時間で帰るはず */
      }
      if (explore_was_time_up() && s_sim_motion_count >= untimed_motions) {
        fewer_motions = false;
      }
      timed_motions[limit_index] = s_sim_motion_count;
    }
    printf("  %s：動く回数（帰り道も入れる）は、時間なし %d 回、上限が 20・100・250 回目のあたりなら %d・%d・%d 回\n",
           explore_type_name(types[i]), untimed_motions, timed_motions[0], timed_motions[1], timed_motions[2]);
  }
  check(ok, "時間で帰っても、どの走り方もスタートに戻って北を向いて止まり、1 回保存する（片道も、時間で帰ったらスタートに戻る）");
  check(untimed_not_time_up, "時計が進まなければ、時間では帰らない");
  check(early_all_time_up, "上限が 20 回目の動きのあたりで来れば、どの走り方も時間で帰る（ゴールに着く前でも）");
  check(fewer_motions, "時間で帰ったときは、時間なしより動く回数が少ない");

  /* 32×32 の大会（モード7 No.13）を選んであれば、長いほうの上限を使う。
   * 16×16 の上限が 20 回目の動きのあたりで来る時計の速さで、32×32 では 40 回目のあたりで来る */
  check(explore_time_limit_ms() == EXPLORE_TIME_LIMIT_16_MS, "16×16 の大会では、16×16 の時間の上限を使う");
  uint32_t ms_per_motion_20 = EXPLORE_TIME_LIMIT_16_MS / 20 + 1;
  bool ok_16 = explore_with_clock(EXPLORE_ROUND_TRIP, ms_per_motion_20);
  bool time_up_16 = explore_was_time_up();
  int motions_16 = s_sim_motion_count;
  s_sim_contest_size = CONTEST_SIZE_32;
  check(explore_time_limit_ms() == EXPLORE_TIME_LIMIT_32_MS, "32×32 の大会では、32×32 の時間の上限を使う");
  bool ok_32 = explore_with_clock(EXPLORE_ROUND_TRIP, ms_per_motion_20);
  bool time_up_32 = explore_was_time_up();
  int motions_32 = s_sim_motion_count;
  s_sim_contest_size = CONTEST_SIZE_16;
  printf("  往復：同じ時計の速さで、16×16 の大会なら %d 回、32×32 の大会なら %d 回動いて帰った\n", motions_16, motions_32);
  check(ok_16 && ok_32 && time_up_16 && time_up_32, "どちらの大会でも、時間で帰ってスタートに戻る");
  check(motions_32 > motions_16, "32×32 の大会のほうが、帰るまでが長い（上限が長い）");
}

/* センサが読み間違えて、ゴールへの道がなくなったとき */
static void test_explore_no_route(void)
{
  printf("[9] 探索走行：壁を読み間違えて、ゴールへの道がなくなったとき\n");
  if (!load_maze_file("mazes/maze32_center2x2.txt")) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  maze_map_init();
  sim_place_at_start(-1);
  s_sim_all_walls = true;  /* どこを見ても「壁あり」と答える */
  explore_result_t result = explore_run(EXPLORE_ROUND_TRIP, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  s_sim_all_walls = false;
  check(result == EXPLORE_RESULT_NO_ROUTE, "道がなくなったと答える");
  check(s_sim_stopped, "その場で止まっている");
  check(s_sim_save_count == 0, "保存しない");
  check(s_sim_error_count == 0, "おかしな動きをしない");
  check(!maze_map_is_visited(0, 1), "最後に記録した区画 (0,1) を、RAM の迷路でも記録する前に戻す");

  /* 道がなくなって止まる途中（2 回目の動き）でぶつかったときは、フェイルセーフとして扱う */
  maze_map_init();
  sim_place_at_start(2);
  s_sim_all_walls = true;
  result = explore_run(EXPLORE_ROUND_TRIP, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  s_sim_all_walls = false;
  check(result == EXPLORE_RESULT_FAILSAFE, "道がなくなって止まる途中でぶつかったら、フェイルセーフと答える");
  check(s_sim_save_count == 1, "そのときは、戻してから 1 回保存する");
  check(!maze_map_is_visited(0, 1), "そのときは、最後に記録した区画 (0,1) を、記録する前に戻す");
}

/* 探索を始めるときに、前の走行で記録した区画を忘れる（フェイルセーフで戻すのは、この走行で記録した区画だけ） */
static void test_explore_forgets_previous_records(void)
{
  printf("[9] 探索走行：前の走行で記録した区画は戻さない\n");
  if (!load_maze_file("mazes/maze32_center2x2.txt")) {
    check(false, "迷路ファイルが読めない");
    return;
  }
  maze_map_init();
  /* 前の走行で、(20,20)〜(24,20) の 5 区画の壁を記録したことにする */
  for (int x = 20; x <= 24; x++) {
    maze_map_record_walls(x, 20, DIR_EAST, false, true, true);
  }
  map_copy_t before;
  copy_map(&before);

  /* 最初の動き（スタート区画から走り出す）でぶつかる：この走行では、まだ何も記録していない */
  sim_place_at_start(1);
  explore_result_t result = explore_run(EXPLORE_ROUND_TRIP, s_goal_x, s_goal_y, s_goal_width, s_goal_height);
  map_copy_t after;
  copy_map(&after);
  check(result == EXPLORE_RESULT_FAILSAFE, "最初の動きでぶつかると、フェイルセーフと答える");
  check(same_map(&before, &after), "前の走行で記録した 5 区画は、戻さずに残っている");
}

/* ランダムな迷路で、3 つの走り方と、フェイルセーフのあとの続きを試す */
static void test_explore_random(int maze_count)
{
  printf("[9] 探索走行：ランダムな迷路 %d 個\n", maze_count);
  int fail_count = 0;
  int failsafe_fail_count = 0;
  int unknown_walls_stop_total = 0;  /* 未知壁探索で止まった回数の合計 */
  int known_stop_diff_count = 0;     /* 既知区間加速ありで、止まった回数が No.3 と違った迷路の数 */
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 20001);
    make_random_true_maze();
    if (!explore_and_check(EXPLORE_ROUND_TRIP, false)) {
      fail_count = fail_count + 1;
    }
    if (!explore_and_check(EXPLORE_ONE_WAY, false)) {
      fail_count = fail_count + 1;
    }
    if (!explore_and_check(EXPLORE_UNKNOWN_WALLS, false)) {
      fail_count = fail_count + 1;
    }
    unknown_walls_stop_total = unknown_walls_stop_total + s_sim_stop_count;
    int stops_without_known = s_sim_stop_count;
    if (!explore_and_check(EXPLORE_UNKNOWN_WALLS_KNOWN, false)) {
      fail_count = fail_count + 1;
    }
    if (s_sim_stop_count != stops_without_known) {
      known_stop_diff_count = known_stop_diff_count + 1;
    }
    if (!explore_and_check(EXPLORE_FULL, false)) {
      fail_count = fail_count + 1;
    }
    if (!explore_and_check(EXPLORE_FULL_KNOWN, false)) {
      fail_count = fail_count + 1;
    }
    int failsafe_at = 1 + random_below(300);
    if (!failsafe_and_continue(EXPLORE_UNKNOWN_WALLS, failsafe_at)) {
      failsafe_fail_count = failsafe_fail_count + 1;
    }
    if (!failsafe_and_continue(EXPLORE_UNKNOWN_WALLS_KNOWN, failsafe_at)) {
      failsafe_fail_count = failsafe_fail_count + 1;
    }
  }
  printf("  うまくいかなかった走行 %d 回、フェイルセーフのあとうまくいかなかった %d 回\n", fail_count, failsafe_fail_count);
  printf("  未知壁探索で止まった回数の合計 %d 回\n", unknown_walls_stop_total);
  /* 前に確かめた合計（2026-10-15）。「見に行く壁がなくなったら、止まらずに帰る」をやめると増える（10692 回になる）。
   * explore.c の止まり方を変えたときは、変わった理由を確かめてから、この数を直す */
  check(unknown_walls_stop_total == 10361, "未知壁探索で止まった回数の合計が、前に確かめた回数と同じ");
  check(fail_count == 0, "ランダムな迷路でも、6 つの走り方（往復・片道・未知壁探索・全面探索と、その既知区間加速）が正しく終わる");
  check(known_stop_diff_count == 0, "既知区間加速ありでも、止まる回数は No.3 と同じ（同じ道を通る）");
  check(failsafe_fail_count == 0, "ランダムな迷路でも、フェイルセーフのあと続きから探索できる");
}

/* ---------------------------------------------------------------------------
 * 10. 最短走行（sys/shortest.c）の大回り・斜め（No.4・5）のテスト
 *
 * shortest.c が使う「最短走行の動き」（ctrl/run.h の run_fast_*）を、ここで仮に作る（仮の機体 その 2）。
 * 仮の機体は、位置 [mm] と向き [deg] と速さを覚え、次のことを調べる。
 *   - 直進・斜めの直進：頼まれた終わりの速さが、その距離で上げられる速さ以下で、最高速以下か。
 *     始めの速さから、その距離で遅くしきれるか。縦横の直進では、始める位置（区画の境目から何 mm 先か。壁切れに使う）が合っているか
 *   - ターン：今の速さで曲がるように頼まれたか（0 より大きく、そのターンの速さ（config/turn_params.h）以下）。始める位置が、迷路の形どおり
 *     （大回り・斜め入りは区画のまん中、斜め出・V90 は壁の辺のまん中）か
 *   - 止まる：その距離で止まれるか
 * ターンで進む位置は、test_turn.c と同じ「終わりの位置」の表（左へ・前へ [mm]）で進める。
 * ------------------------------------------------------------------------- */

static float s_fast_speed_mm_s = 0.0f;
/* 正面から入るターンの前距離で見る目印（sys/shortest.c が run_fast_turn() の前に渡す。2026-12-25） */
static bool s_fast_landmarks_set = false;            /* 渡されたか（ターンで使ったら false に戻す） */
static run_landmark_t s_fast_landmark_left = RUN_LANDMARK_NONE;
static run_landmark_t s_fast_landmark_right = RUN_LANDMARK_NONE;
static int s_fast_landmark_checked = 0;              /* 本当の迷路とくらべたターンの数 */
static int s_fast_landmark_pillar_count = 0;         /* そのうち、柱だけの目印の数（左右の合計） */
static int s_fast_landmark_wall_end_count = 0;       /* そのうち、壁の終わりの目印の数（左右の合計） */

static int s_fast_slow_turn_count = 0; /* そのターンの速さより遅く曲がった回数（スタートの直後、ターンが続くときなど） */
static int s_fast_full_turn_count = 0; /* そのターンの速さで曲がった回数 */
static int s_fast_post_up_count = 0;   /* ターンの後距離で速くした回数（ターンが続くとき。2026-12-20） */
static int s_fast_post_down_count = 0; /* ターンの後距離で遅くした回数 */

/* 仮の機体 その 2 の、おかしな頼まれ方を数える（最初の数回だけ表示する） */
static void fast_error(const char *message)
{
  if (s_fast_error_count < 5) {
    printf("  仮の機体（最短）: %s（位置 %.1f, %.1f、向き %.0f°）\n", message, s_fast_x_mm, s_fast_y_mm, s_fast_heading_deg);
  }
  s_fast_error_count = s_fast_error_count + 1;
}

/* 今の向きに distance_mm 進む */
static void fast_move(float distance_mm)
{
  float heading_rad = s_fast_heading_deg * 3.14159265f / 180.0f;
  s_fast_x_mm = s_fast_x_mm + distance_mm * cosf(heading_rad);
  s_fast_y_mm = s_fast_y_mm + distance_mm * sinf(heading_rad);
}

#define SPEED_NO_LIMIT_FOR_TEST_MM_S 100000.0f  /* 上げられる速さを出すときの、最高速の頭打ちなし */

/* 直進の終わりの速さが、距離で上げられる速さ以下で、最高速以下か、始めの速さから遅くしきれるかを調べ、進む */
static void fast_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2)
{
  float start_mm2_s2 = s_fast_speed_mm_s * s_fast_speed_mm_s;
  float end_mm2_s2 = end_speed_mm_s * end_speed_mm_s;
  /* 上げられる速さは、本物と同じく、速いところでモーターの加速度が小さくなる分も入れる（ctrl/trajectory.c。2026-11-11） */
  float reachable = trajectory_reachable_speed_mm_s(s_fast_speed_mm_s, distance_mm, accel_mm_s2, SPEED_NO_LIMIT_FOR_TEST_MM_S);
  if (end_speed_mm_s > reachable + 0.01f) {
    fast_error("直進の終わりの速さが、その距離では上げきれない");
  }
  if (end_speed_mm_s > max_speed_mm_s + 0.01f) {
    fast_error("直進の終わりの速さが、最高速より速い");
  }
  if (start_mm2_s2 - end_mm2_s2 > 2.0f * accel_mm_s2 * distance_mm + 1.0f) {
    fast_error("直進の始めの速さから、その距離では遅くしきれない");
  }
  fast_move(distance_mm);
  s_fast_speed_mm_s = end_speed_mm_s;
}

/* 今の位置が、うしろの区画の境目から何 mm 先か（今の向きで。縦横を向いているときだけ使う。0 以上 90 未満） */
static float position_in_cell_mm(void)
{
  float heading_deg = fmodf(s_fast_heading_deg + 3600.0f, 360.0f);
  float in_cell_mm = 0.0f;
  if (fabsf(heading_deg - 90.0f) < 1.0f) {
    in_cell_mm = fmodf(s_fast_y_mm + 9000.0f, CELL_MM);           /* 北向き */
  } else if (fabsf(heading_deg - 270.0f) < 1.0f) {
    in_cell_mm = CELL_MM - fmodf(s_fast_y_mm + 9000.0f, CELL_MM);  /* 南向き */
  } else if (heading_deg < 1.0f || heading_deg > 359.0f) {
    in_cell_mm = fmodf(s_fast_x_mm + 9000.0f, CELL_MM);           /* 東向き */
  } else {
    in_cell_mm = CELL_MM - fmodf(s_fast_x_mm + 9000.0f, CELL_MM);  /* 西向き */
  }
  if (in_cell_mm > CELL_MM - 0.5f) {
    in_cell_mm = in_cell_mm - CELL_MM;  /* 境目のすぐ手前（89.9mm など）は、境目の上（0mm）とみなす */
  }
  return in_cell_mm;
}

/* 直進を始める位置として教えられた値（うしろの区画の境目から何 mm 先か）が、仮の機体の位置と合っているか（±0.5mm） */
static void check_start_in_cell(float start_in_cell_mm)
{
  if (fabsf(position_in_cell_mm() - start_in_cell_mm) > 0.5f) {
    fast_error("直進を始める位置（区画の境目から）が、教えられた値と違う");
  }
}

void run_fast_start(void)
{
  s_fast_x_mm = HALF_CELL_MM;
  s_fast_y_mm = HALF_CELL_MM - START_OFFSET_MM;  /* お尻を後ろの壁に付けて置く */
  s_fast_heading_deg = 90.0f;
  s_fast_speed_mm_s = 0.0f;
  s_fast_stopped = false;
  s_fast_landmarks_set = false;
}

void run_fast_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2,
                       float start_in_cell_mm)
{
  /* 始める位置が、うしろの区画の境目から何 mm 先か（壁切れに使う）。仮の機体の位置と合っているかを調べる */
  check_start_in_cell(start_in_cell_mm);
  fast_straight(distance_mm, max_speed_mm_s, end_speed_mm_s, accel_mm_s2);
}

void run_fast_diag_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2)
{
  fast_straight(distance_mm, max_speed_mm_s, end_speed_mm_s, accel_mm_s2);
}

/* フェイルセーフをゆるくする（ctrl/control.c）。このテストでは使わないので、何もしない */
void control_set_failsafe_relaxed(bool on)
{
  (void)on;
}

/* ターンごとの速さ（ctrl/run.c と同じく、config/turn_params.h の *_SPEED_MM_S） */
/* ターンの値の組（ctrl/run.c と同じ。1：800・600mm/s、2：吸引 5V で滑り始めの 8 割まで、3：吸引 7V で滑り始めの 8 割まで） */
static int s_fast_turn_set = 1;
void run_fast_set_turn_set(int set)
{
  if (set == 2) {
    s_fast_turn_set = 2;
  } else if (set == 3) {
    s_fast_turn_set = 3;
  } else {
    s_fast_turn_set = 1;
  }
}

/* 組 2 のターンの速さ（config/turn_params.h の SET2_…_SPEED_MM_S） */
static float turn_speed_set2_mm_s(run_fast_turn_t turn)
{
  if (turn == RUN_FAST_TURN_BIG90) {
    return SET2_BIG90_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return SET2_BIG180_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return SET2_IN45_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_IN135) {
    return SET2_IN135_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_OUT45) {
    return SET2_OUT45_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return SET2_OUT135_SPEED_MM_S;
  }
  return SET2_V90_SPEED_MM_S;
}

/* 組 3 のターンの速さ（config/turn_params.h の SET3_…_SPEED_MM_S） */
static float turn_speed_set3_mm_s(run_fast_turn_t turn)
{
  if (turn == RUN_FAST_TURN_BIG90) {
    return SET3_BIG90_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return SET3_BIG180_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return SET3_IN45_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_IN135) {
    return SET3_IN135_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_OUT45) {
    return SET3_OUT45_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return SET3_OUT135_SPEED_MM_S;
  }
  return SET3_V90_SPEED_MM_S;
}

float run_fast_turn_speed_mm_s(run_fast_turn_t turn)
{
  if (s_fast_turn_set == 2) {
    return turn_speed_set2_mm_s(turn);
  }
  if (s_fast_turn_set == 3) {
    return turn_speed_set3_mm_s(turn);
  }
  if (turn == RUN_FAST_TURN_BIG90) {
    return BIG90_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return BIG180_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return IN45_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_IN135) {
    return IN135_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_OUT45) {
    return OUT45_SPEED_MM_S;
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return OUT135_SPEED_MM_S;
  }
  return V90_SPEED_MM_S;
}

/* 最短走行 No.4・5 の吸引（sys/suction.c・drv/fan.c）と待ち時間（sys/ui.c）。PC では何もしない */
void suction_ramp_up_to(float voltage_v)
{
  (void)voltage_v;  /* 使わない引数（(void) を付けると、使っていないという警告が出ない） */
}

void suction_ramp_up(void)
{
}

void fan_stop(void)
{
}

void ui_wait_ms(uint32_t wait_ms)
{
  (void)wait_ms;
}

void run_fast_turn_left(void)
{
  fast_error("No.4・5 で小回り（左）を頼まれた");
}

void run_fast_turn_right(void)
{
  fast_error("No.4・5 で小回り（右）を頼まれた");
}

/* 位置 value_mm が、90mm ごとの格子で offset_mm のところか（±0.5mm） */
static bool on_grid(float value_mm, float offset_mm)
{
  float rest_mm = fmodf(value_mm - offset_mm + 9000.0f, CELL_MM);
  if (rest_mm < 0.5f || rest_mm > CELL_MM - 0.5f) {
    return true;
  }
  return false;
}

/* 今の位置が区画のまん中か */
static bool at_cell_center(void)
{
  return on_grid(s_fast_x_mm, HALF_CELL_MM) && on_grid(s_fast_y_mm, HALF_CELL_MM);
}

/* 今の位置が壁の辺のまん中か（片方が区画のまん中の線、もう片方が区画の境目の線） */
static bool at_edge_middle(void)
{
  if (on_grid(s_fast_x_mm, HALF_CELL_MM) && on_grid(s_fast_y_mm, 0.0f)) {
    return true;
  }
  if (on_grid(s_fast_x_mm, 0.0f) && on_grid(s_fast_y_mm, HALF_CELL_MM)) {
    return true;
  }
  return false;
}

/* 組 2 の後距離（config/turn_tuning.h の SET2_…_POST_MM） */
static float turn_post_set2_mm(run_fast_turn_t turn)
{
  if (turn == RUN_FAST_TURN_BIG90) {
    return SET2_BIG90_POST_MM;
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return SET2_BIG180_POST_MM;
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return SET2_IN45_POST_MM;
  }
  if (turn == RUN_FAST_TURN_IN135) {
    return SET2_IN135_POST_MM;
  }
  if (turn == RUN_FAST_TURN_OUT45) {
    return SET2_OUT45_POST_MM;
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return SET2_OUT135_POST_MM;
  }
  return SET2_V90_POST_MM;
}

/* 組 3 の後距離（config/turn_tuning.h の SET3_…_POST_MM） */
static float turn_post_set3_mm(run_fast_turn_t turn)
{
  if (turn == RUN_FAST_TURN_BIG90) {
    return SET3_BIG90_POST_MM;
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return SET3_BIG180_POST_MM;
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return SET3_IN45_POST_MM;
  }
  if (turn == RUN_FAST_TURN_IN135) {
    return SET3_IN135_POST_MM;
  }
  if (turn == RUN_FAST_TURN_OUT45) {
    return SET3_OUT45_POST_MM;
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return SET3_OUT135_POST_MM;
  }
  return SET3_V90_POST_MM;
}

/* 今の組の後距離（ctrl/run.c と同じく、config/turn_tuning.h の *_POST_MM） */
float run_fast_turn_post_mm(run_fast_turn_t turn)
{
  if (s_fast_turn_set == 2) {
    return turn_post_set2_mm(turn);
  }
  if (s_fast_turn_set == 3) {
    return turn_post_set3_mm(turn);
  }
  if (turn == RUN_FAST_TURN_BIG90) {
    return BIG90_POST_MM;
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return BIG180_POST_MM;
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return IN45_POST_MM;
  }
  if (turn == RUN_FAST_TURN_IN135) {
    return IN135_POST_MM;
  }
  if (turn == RUN_FAST_TURN_OUT45) {
    return OUT45_POST_MM;
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return OUT135_POST_MM;
  }
  return V90_POST_MM;
}

/* ターンの後距離で、速さを speed_mm_s から end_speed_mm_s に変えるのに無理がないかを調べて、数える（2026-12-20）。
 * 後距離 post_mm の中で、加速度 accel_mm_s2 で変えられる分（速さの 2 乗で 2 × 加速度 × 距離）を超えていたら、まちがい */
static void check_post_speed_change(float speed_mm_s, float end_speed_mm_s, float accel_mm_s2, float post_mm)
{
  if (end_speed_mm_s <= 0.0f || accel_mm_s2 <= 0.0f) {
    fast_error("後距離の終わりの速さか加速度が 0 以下");
    return;
  }
  float change_mm2_s2 = fabsf(end_speed_mm_s * end_speed_mm_s - speed_mm_s * speed_mm_s);
  if (change_mm2_s2 > 2.0f * accel_mm_s2 * post_mm + 1.0f) {
    fast_error("後距離の中で変えきれない速さを頼まれた");
  }
  if (end_speed_mm_s > speed_mm_s + 0.01f) {
    s_fast_post_up_count = s_fast_post_up_count + 1;
  }
  if (end_speed_mm_s < speed_mm_s - 0.01f) {
    s_fast_post_down_count = s_fast_post_down_count + 1;
  }
}

void run_fast_set_turn_landmarks(run_landmark_t left, run_landmark_t right)
{
  s_fast_landmarks_set = true;
  s_fast_landmark_left = left;
  s_fast_landmark_right = right;
}

/* 本当の迷路で、区画 A（a_x, a_y）と前の区画 B（b_x, b_y）の side_dir 側の壁から決まる目印（sys/shortest.c の landmark_of_side() と同じ決まり） */
static run_landmark_t true_landmark(int a_x, int a_y, int b_x, int b_y, direction_t side_dir)
{
  bool wall_a = s_true_wall[a_x][a_y][side_dir];
  bool wall_b = s_true_wall[b_x][b_y][side_dir];
  if (wall_a && !wall_b) {
    return RUN_LANDMARK_WALL_END;
  }
  if (!wall_a && !wall_b) {
    return RUN_LANDMARK_PILLAR;
  }
  return RUN_LANDMARK_NONE;
}

/* 正面から入るターンを、区画のまん中（仮の機体の今の位置）から始めるときに、渡された目印が、本当の迷路の
 * 今の区画とその前の区画の壁と合っているかを調べる（迷路の壁は全部わかっている。copy_true_maze_to_map()） */
static void check_turn_landmarks(void)
{
  int a_x = fast_cell_x();
  int a_y = fast_cell_y();
  direction_t dir = fast_direction();
  int b_x = maze_next_x(a_x, dir);
  int b_y = maze_next_y(a_y, dir);
  if (!s_fast_landmarks_set) {
    fast_error("正面から入るターンの前に、目印を渡していない");
    return;
  }
  if (!maze_is_inside(b_x, b_y)) {
    fast_error("正面から入るターンの、前の区画が迷路の外");
    return;
  }
  run_landmark_t left = true_landmark(a_x, a_y, b_x, b_y, maze_turn_left(dir));
  run_landmark_t right = true_landmark(a_x, a_y, b_x, b_y, maze_turn_right(dir));
  if (left != s_fast_landmark_left || right != s_fast_landmark_right) {
    fast_error("正面から入るターンの目印が、迷路の壁と合わない");
  }
  s_fast_landmark_checked = s_fast_landmark_checked + 1;
  if (left == RUN_LANDMARK_PILLAR) {
    s_fast_landmark_pillar_count = s_fast_landmark_pillar_count + 1;
  }
  if (right == RUN_LANDMARK_PILLAR) {
    s_fast_landmark_pillar_count = s_fast_landmark_pillar_count + 1;
  }
  if (left == RUN_LANDMARK_WALL_END) {
    s_fast_landmark_wall_end_count = s_fast_landmark_wall_end_count + 1;
  }
  if (right == RUN_LANDMARK_WALL_END) {
    s_fast_landmark_wall_end_count = s_fast_landmark_wall_end_count + 1;
  }
}

void run_fast_turn(run_fast_turn_t turn, bool is_left, float speed_mm_s, float end_speed_mm_s, float post_accel_mm_s2)
{
  float sqrt2 = 1.41421356f;
  float angle_deg = 90.0f;
  float left_mm = 90.0f;
  float forward_mm = 90.0f;
  bool starts_at_center = true;
  if (turn == RUN_FAST_TURN_BIG180) {
    angle_deg = 180.0f;
    left_mm = 90.0f;
    forward_mm = 0.0f;
  } else if (turn == RUN_FAST_TURN_IN45) {
    angle_deg = 45.0f;
    left_mm = 45.0f;
    forward_mm = 90.0f;
  } else if (turn == RUN_FAST_TURN_IN135) {
    angle_deg = 135.0f;
    left_mm = 90.0f;
    forward_mm = 45.0f;
  } else if (turn == RUN_FAST_TURN_OUT45) {
    angle_deg = 45.0f;
    left_mm = 45.0f / sqrt2;
    forward_mm = 135.0f / sqrt2;
    starts_at_center = false;
  } else if (turn == RUN_FAST_TURN_OUT135) {
    angle_deg = 135.0f;
    left_mm = 135.0f / sqrt2;
    forward_mm = 45.0f / sqrt2;
    starts_at_center = false;
  } else if (turn == RUN_FAST_TURN_V90) {
    angle_deg = 90.0f;
    left_mm = 90.0f / sqrt2;
    forward_mm = 90.0f / sqrt2;
    starts_at_center = false;
  }

  if (starts_at_center && !at_cell_center()) {
    fast_error("大回り・斜め入りを、区画のまん中でないところから始めた");
  }
  if (!starts_at_center && !at_edge_middle()) {
    fast_error("斜め出・V90 を、壁の辺のまん中でないところから始めた");
  }
  if (starts_at_center) {
    check_turn_landmarks();
  } else if (s_fast_landmarks_set) {
    fast_error("斜めから入るターンの前に、目印を渡した（正面から入るターンだけで使う）");
  }
  s_fast_landmarks_set = false;  /* ctrl/run.c と同じく、使ったら消す */
  float turn_speed_mm_s = run_fast_turn_speed_mm_s(turn);
  if (speed_mm_s <= 0.0f || speed_mm_s > turn_speed_mm_s + 0.01f) {
    fast_error("ターンの速さがおかしい（0 以下か、そのターンの速さより速い）");
  }
  if (fabsf(speed_mm_s - s_fast_speed_mm_s) > 0.01f) {
    fast_error("今の速さと違う速さで曲がるように頼まれた");
  }
  if (speed_mm_s < turn_speed_mm_s - 0.01f) {
    s_fast_slow_turn_count = s_fast_slow_turn_count + 1;
  } else {
    s_fast_full_turn_count = s_fast_full_turn_count + 1;
  }
  check_post_speed_change(speed_mm_s, end_speed_mm_s, post_accel_mm_s2, run_fast_turn_post_mm(turn));
  s_fast_speed_mm_s = end_speed_mm_s;  /* 後距離の終わりの速さで、次の動きに入る */

  if (!is_left) {
    left_mm = -left_mm;
    angle_deg = -angle_deg;
  }
  float heading_rad = s_fast_heading_deg * 3.14159265f / 180.0f;
  /* 前は今の向き、左はそれを左に 90° 回した向き */
  s_fast_x_mm = s_fast_x_mm + forward_mm * cosf(heading_rad) - left_mm * sinf(heading_rad);
  s_fast_y_mm = s_fast_y_mm + forward_mm * sinf(heading_rad) + left_mm * cosf(heading_rad);
  s_fast_heading_deg = s_fast_heading_deg + angle_deg;
}

void run_fast_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
  (void)max_speed_mm_s;
  if (s_fast_speed_mm_s * s_fast_speed_mm_s > 2.0f * accel_mm_s2 * distance_mm + 0.01f) {
    fast_error("止まる距離が足りない");
  }
  fast_move(distance_mm);
  s_fast_speed_mm_s = 0.0f;
  s_fast_stopped = true;
}

void run_fast_diag_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
  run_fast_stop(distance_mm, max_speed_mm_s, accel_mm_s2);
}

/* 最短走行（No.number）を走らせ、仮の機体 その 2 がおかしな頼まれ方をせず、ゴールの区画の中で止まれば true */
static bool run_shortest_and_check(int number)
{
  s_fast_error_count = 0;
  s_fast_turn_back_count = 0;
  s_sim_failsafe = false;
  s_fast_mode = true;
  shortest_result_t result = shortest_run(number, s_goal_x, s_goal_y);
  s_fast_mode = false;
  if (result != SHORTEST_RESULT_DONE) {
    printf("  No.%d：走り終わらなかった（結果 %d）\n", number, result);
    return false;
  }
  if (!s_fast_stopped) {
    fast_error("最後に止まっていない");
  }
  int cell_x = (int)floorf(s_fast_x_mm / CELL_MM);
  int cell_y = (int)floorf(s_fast_y_mm / CELL_MM);
  if (!is_in_goal(cell_x, cell_y)) {
    fast_error("ゴールの区画の外で止まった");
  }
  /* 2026-11-10：ゴールに入ってからもう 1 区画進んで、その区画のまん中で止まる。
   * 止まった区画のまん中にいて、うしろ（来た向きの反対）の区画もゴールなら、ゴールの 2 つ目の区画で止まっている */
  float in_cell_x_mm = s_fast_x_mm - cell_x * CELL_MM;
  float in_cell_y_mm = s_fast_y_mm - cell_y * CELL_MM;
  if (fabsf(in_cell_x_mm - HALF_CELL_MM) > 1.0f || fabsf(in_cell_y_mm - HALF_CELL_MM) > 1.0f) {
    fast_error("区画のまん中で止まっていない");
  }
  /* 2026-11-11：止まったら、入ってきた向きを向く（反対を向く）。いま向いている先が、入ってきた区画（ゴールの最初の区画） */
  if (s_fast_turn_back_count != 1) {
    fast_error("ゴールで止まったあと、反対を向いていない");
  }
  int behind_x = maze_next_x(cell_x, fast_direction());
  int behind_y = maze_next_y(cell_y, fast_direction());
  if (!is_in_goal(behind_x, behind_y)) {
    fast_error("ゴールの最初の区画で止まった（もう 1 区画進んでいない）");
  }
  /* 止まった区画・入ってきた向き・そこで見た壁を覚えている */
  shortest_end_pose_t pose = shortest_get_end_pose();
  direction_t arrive_dir = maze_turn_back(fast_direction());
  if (!pose.is_set || pose.x != cell_x || pose.y != cell_y || pose.arrive_dir != arrive_dir) {
    fast_error("ゴールで止まった区画と、入ってきた向きを覚えていない");
  } else if (pose.wall_front != s_true_wall[cell_x][cell_y][arrive_dir]
             || pose.wall_left != s_true_wall[cell_x][cell_y][maze_turn_left(arrive_dir)]
             || pose.wall_right != s_true_wall[cell_x][cell_y][maze_turn_right(arrive_dir)]) {
    fast_error("ゴールで止まった区画で見た壁が、本当の壁と違う");
  }
  return s_fast_error_count == 0;
}

/* ランダムな迷路（ゴールが 2×2 のもの）と、壁のない迷路で、No.4〜10 を走らせる */
static void test_shortest_diagonal(int maze_count)
{
  printf("[10] 最短走行の大回り・斜め（No.4〜10）：ランダムな迷路 %d 個\n", maze_count);
  int tried = 0;
  int fail_count = 0;
  s_fast_slow_turn_count = 0;
  s_fast_full_turn_count = 0;
  s_fast_landmark_checked = 0;
  s_fast_landmark_pillar_count = 0;
  s_fast_landmark_wall_end_count = 0;
  s_fast_post_up_count = 0;
  s_fast_post_down_count = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 50001);
    make_random_true_maze();
    if (s_goal_width != GOAL_WIDTH || s_goal_height != GOAL_HEIGHT) {
      continue;  /* shortest.c はゴールの大きさを GOAL_WIDTH × GOAL_HEIGHT に決めている */
    }
    copy_true_maze_to_map();
    tried = tried + 1;
    if (!run_shortest_and_check(4)) {
      fail_count = fail_count + 1;
    }
    if (!run_shortest_and_check(5)) {
      fail_count = fail_count + 1;
    }
    if (!run_shortest_and_check(6)) {
      fail_count = fail_count + 1;
    }
    if (!run_shortest_and_check(7)) {
      fail_count = fail_count + 1;
    }
    if (!run_shortest_and_check(8)) {
      fail_count = fail_count + 1;
    }
    if (!run_shortest_and_check(9)) {
      fail_count = fail_count + 1;
    }
    if (!run_shortest_and_check(10)) {
      fail_count = fail_count + 1;
    }
    if (s_fast_turn_set != 1) {
      fast_error("走り終わったのに、ターンの組が 1 に戻っていない");
      fail_count = fail_count + 1;
    }
  }
  printf("  走らせた迷路 %d 個、うまくいかなかった走行 %d 回\n", tried, fail_count);
  printf("  そのターンの速さで曲がったターン %d 回、遅く曲がったターン %d 回（スタートの直後・ターンが続くとき・ゴールで止まるとき）\n",
         s_fast_full_turn_count, s_fast_slow_turn_count);
  printf("  ターンが続くとき、後距離で速くした %d 回、遅くした %d 回\n", s_fast_post_up_count, s_fast_post_down_count);
  printf("  正面から入るターンの目印を迷路の壁とくらべた %d 回（柱だけ %d 個、壁の終わり %d 個）\n", s_fast_landmark_checked,
         s_fast_landmark_pillar_count, s_fast_landmark_wall_end_count);
  check(s_fast_landmark_checked > 0 && s_fast_landmark_pillar_count > 0 && s_fast_landmark_wall_end_count > 0,
        "正面から入るターンの前距離で見る目印（柱だけ・壁の終わり）を、地図から正しく決めて渡す（2026-12-25）");
  check(s_fast_post_up_count > 0 && s_fast_post_down_count > 0,
        "ターンが続くときは、後距離で次のターンの速さに近づけるように、速くも遅くもする（2026-12-20）");
  check(tried > 0 && fail_count == 0, "No.4〜10 で、ターンが迷路の形どおりに始まり、速さに無理がなく、ゴールの区画で止まる。走り終わると組 1 に戻る");

  make_open_true_maze();
  copy_true_maze_to_map();
  s_goal_x = 7;
  s_goal_y = 7;
  s_goal_width = 2;
  s_goal_height = 2;
  check(run_shortest_and_check(4) && run_shortest_and_check(5) && run_shortest_and_check(6) && run_shortest_and_check(7)
        && run_shortest_and_check(8) && run_shortest_and_check(9) && run_shortest_and_check(10),
        "壁のない迷路で (7,7) へ、No.4〜10 が正しく走る");

  /* ない No.（No.0・No.11）は、道があっても走らない（2026-12-14 に No.11・12 をなくした） */
  s_fast_mode = true;
  shortest_result_t result_0 = shortest_run(0, s_goal_x, s_goal_y);
  shortest_result_t result_11 = shortest_run(SHORTEST_NUMBER_MAX + 1, s_goal_x, s_goal_y);
  s_fast_mode = false;
  check(result_0 == SHORTEST_RESULT_NO_ROUTE && result_11 == SHORTEST_RESULT_NO_ROUTE,
        "ない No.（No.0・No.11）は「道がない」と同じにして走らない");
}

/* ---------------------------------------------------------------------------
 * main
 * ------------------------------------------------------------------------- */

/* ---------------------------------------------------------------------------
 * 11. ターンごとの時間のコスト（dijkstra_set_time_cost_diagonal。KOGUMA の #100）のテスト
 * ------------------------------------------------------------------------- */

/* 大回り・斜めの最短走行のモード1 No.number（4 か 5）と同じ値で、ターンごとの時間のコストにする */
static void set_turn_cost(int number)
{
  if (number == 4) {
    dijkstra_set_time_cost_diagonal(FAST_TURN_SPEED_MM_S, SHORTEST4_MAX_SPEED_MM_S, SHORTEST4_ACCEL_MM_S2,
                                    SHORTEST4_DIAG_MAX_SPEED_MM_S, SHORTEST4_DIAG_ACCEL_MM_S2);
  } else {
    dijkstra_set_time_cost_diagonal(FAST_TURN_SPEED_MM_S, SHORTEST5_MAX_SPEED_MM_S, SHORTEST5_ACCEL_MM_S2,
                                    SHORTEST5_DIAG_MAX_SPEED_MM_S, SHORTEST5_DIAG_ACCEL_MM_S2);
  }
}

/* 今の道（dijkstra.c の s_route_x/y）を大回り・斜めの動きにして、ターンごとの時間のコストで数える。
 * 大回り・斜めで走れない道（小回りが残る）なら -1。数えるときだけ、ターンごとの時間のコストにする */
static int count_route_turn_cost(int number)
{
  static path_t s_count_path;
  cost_model_t saved_model = s_cost_model;
  set_turn_cost(number);
  int cost = -1;
  if (path_make_shortest_from_route(&s_count_path)) {
    cost = dijkstra_count_path_cost(&s_count_path);
  }
  s_cost_model = saved_model;
  return cost;
}

/* ランダムな迷路で、ターンごとの時間のコストの道を調べる（No.number の値）。
 *   - 見つけた道を動きにすると、小回りが残らず、壁を通らずにゴールに着く
 *   - その動きの時間の見積もり（dijkstra_count_path_cost）が、ダイクストラが報告したコストと同じ
 *   - 3 つの数のコスト・小回りの走行時間の表で選んだ道より遅くない（同じ見積もりで比べる） */
static void test_turn_cost_random(int maze_count, int number)
{
  printf("[11] ターンごとの時間のコスト（No.%d の値）：ランダムな迷路 %d 個\n", number, maze_count);
  static path_t s_path;
  int fail_count = 0;
  int wrong_cost_count = 0;
  int slower_count = 0;
  int faster_than_step_count = 0;
  long gain_step_total = 0;
  long gain_small_total = 0;
  int compared_count = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 40001);
    make_random_true_maze();
    copy_true_maze_to_map();

    /* 比べるための道：3 つの数のコスト、小回りの走行時間の表 */
    dijkstra_set_step_cost();
    bool found_step = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
    int step_route_cost = count_route_turn_cost(number);
    dijkstra_set_time_cost_small_turn(SEARCH_SPEED_MM_S, SHORTEST3_MAX_SPEED_MM_S, SHORTEST3_ACCEL_MM_S2);
    bool found_small = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
    int small_route_cost = count_route_turn_cost(number);

    set_turn_cost(number);
    bool found = path_make_shortest(s_goal_x, s_goal_y, s_goal_width, s_goal_height, &s_path);
    bool ok = found && found_step && found_small;
    if (ok) {
      ok = (count_small_turns(&s_path) == 0) && replay_path(&s_path, 0, 0, DIR_NORTH, true)
           && is_in_goal(s_path.end_x, s_path.end_y);
    }
    if (!ok) {
      fail_count = fail_count + 1;
      dijkstra_set_step_cost();
      continue;
    }
    int best = dijkstra_get_route_cost();
    if (dijkstra_count_path_cost(&s_path) != best) {
      wrong_cost_count = wrong_cost_count + 1;
      if (wrong_cost_count <= 3) {
        printf("  迷路 %d 番：報告したコスト %d、動きの見積もり %d\n", maze_index, best, dijkstra_count_path_cost(&s_path));
      }
    }
    if ((step_route_cost >= 0 && step_route_cost < best) || (small_route_cost >= 0 && small_route_cost < best)) {
      slower_count = slower_count + 1;
    }
    if (step_route_cost >= 0 && small_route_cost >= 0) {
      compared_count = compared_count + 1;
      gain_step_total = gain_step_total + (step_route_cost - best);
      gain_small_total = gain_small_total + (small_route_cost - best);
      if (step_route_cost > best) {
        faster_than_step_count = faster_than_step_count + 1;
      }
    }
    dijkstra_set_step_cost();
  }
  printf("  うまくいかなかった迷路 %d 個、コストが見積もりと違った迷路 %d 個、ほかのコストの道より遅かった迷路 %d 個\n",
         fail_count, wrong_cost_count, slower_count);
  if (compared_count > 0) {
    printf("  見積もりで比べた %d 個の平均：3 つの数のコストの道より %.1fms、小回りの表の道より %.1fms 速い"
           "（3 つの数のコストの道より速くなった迷路 %d 個）\n",
           compared_count, 2.0 * gain_step_total / compared_count, 2.0 * gain_small_total / compared_count,
           faster_than_step_count);
  }
  check(fail_count == 0, "ターンごとの時間のコストの道は、大回り・斜めで走れて、壁を通らずにゴールに着く");
  check(wrong_cost_count == 0, "報告したコストが、動きにしたときの走る時間の見積もりと同じ");
  check(slower_count == 0, "ほかのコストで選んだ道より遅くない");
}

/* ターンごとの時間のコストの値を、手で計算した値と比べる（ターン 500mm/s、直線 600mm/s・2000mm/s²、斜め 500mm/s・2000mm/s²。
 * 手で計算しやすいように、モード1 No.4 の値ではなく、ここで決めた値を使う） */
static void test_turn_cost_table(void)
{
  printf("[11] ターンごとの時間のコストの値\n");
  dijkstra_set_time_cost_diagonal(500.0f, 600.0f, 2000.0f, 500.0f, 2000.0f);
  /* 止まる：500mm/s から 6000mm/s²（SHORTEST_STOP_ACCEL_MM_S2）で 0.0833 秒 = 41.7（2ms 単位） */
  check(s_turn_stop_cost == 42, "ターンのあと止まる時間は 42（0.083 秒）");
  /* 90mm：500 → 600 に上げて戻すのに 27.5mm ずつ・0.05 秒ずつ、残り 35mm を 600mm/s で 0.0583 秒。合計 0.1583 秒 = 79.2 */
  check(orth_straight_cost(2) == 79, "縦横の直線 90mm は 79（0.158 秒）");
  check(orth_straight_cost(0) == 0, "長さ 0 の直線は 0");
  /* 大回り 90°：前距離・後距離（config/turn_tuning.h の BIG90_PRE_MM 6.8 + BIG90_POST_MM 9.6 = 16.4mm）を 500mm/s で 0.0328 秒。
   * スラロームは 800mm/s の値（最高 605.0deg/s・25600deg/s²）を 500mm/s に直して 90° ÷ 378.1 ＋ 378.1 ÷ 10000 = 0.2758 秒。
   * 合計 0.3086 秒 = 154.3（2ms 単位）。2026-12-25 に前距離を 6.5mm 以上にした（前は 4.8 / 7.5 / 587.2 で 153） */
  check(s_turn_cost[TURN_BIG90] == 154, "大回り 90° は 154（0.309 秒）");
  dijkstra_set_step_cost();
}

/* 総当たり（下の test_turn_cost_brute_force）で使う */
static bool s_brute_used[MAZE_SIZE][MAZE_SIZE];  /* 今の道で通った区画 */
static int s_brute_best = -1;                    /* 見つけた一番速い道のコスト（なければ -1） */
static long s_brute_route_count = 0;             /* 調べた道の数 */
static int s_brute_number = 4;                   /* 最短走行の No. */

/* 今の道（dijkstra.c の s_route_x/y、length 区画）を 1 区画ずつ延ばして、ゴールまでの道を全部調べる
 * （同じ区画は 2 回通らない。1 歩目は北）。ゴールに入ったら、その道の時間の見積もりを数える */
static void brute_force_extend(int length)
{
  int x = s_route_x[length - 1];
  int y = s_route_y[length - 1];
  if (is_in_goal(x, y)) {
    s_route_length = length;
    s_brute_route_count = s_brute_route_count + 1;
    int cost = count_route_turn_cost(s_brute_number);
    if (cost >= 0 && (s_brute_best < 0 || cost < s_brute_best)) {
      s_brute_best = cost;
    }
    return;
  }
  if (length >= ROUTE_CELL_MAX) {
    return;
  }
  for (int i = 0; i < 4; i++) {
    direction_t dir = (direction_t)i;
    if (length == 1 && dir != DIR_NORTH) {
      continue;  /* スタートの区画からは北へ出る */
    }
    if (s_true_wall[x][y][dir]) {
      continue;
    }
    int next_x = maze_next_x(x, dir);
    int next_y = maze_next_y(y, dir);
    if (!maze_is_inside(next_x, next_y) || s_brute_used[next_x][next_y]) {
      continue;
    }
    s_brute_used[next_x][next_y] = true;
    s_route_x[length] = (uint8_t)next_x;
    s_route_y[length] = (uint8_t)next_y;
    brute_force_extend(length + 1);
    s_brute_used[next_x][next_y] = false;
  }
}

/* 左下の width × height 区画だけが開いた小さな迷路（中の壁はでたらめ。ループあり）を作る。ゴールも中にでたらめに置く */
static void make_small_true_maze(int width, int height)
{
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      for (int i = 0; i < 4; i++) {
        s_true_wall[x][y][i] = true;
      }
    }
  }
  for (int x = 0; x < width; x++) {
    for (int y = 0; y < height; y++) {
      if (x + 1 < width && random_below(100) < 80) {
        open_true_wall(x, y, DIR_EAST);
      }
      if (y + 1 < height && random_below(100) < 80) {
        open_true_wall(x, y, DIR_NORTH);
      }
    }
  }
  s_true_wall[0][0][DIR_EAST] = true;
  s_true_wall[1][0][DIR_WEST] = true;
  open_true_wall(0, 0, DIR_NORTH);

  /* ゴール：1×1 か 2×2。スタートの近く（スタートの区画と、そのすぐ北）にはしない */
  s_goal_width = 1 + random_below(2);
  s_goal_height = s_goal_width;
  s_goal_x = random_below(width - s_goal_width + 1);
  s_goal_y = 2 + random_below(height - s_goal_height - 1);
  for (int x = s_goal_x; x + 1 < s_goal_x + s_goal_width; x++) {
    for (int y = s_goal_y; y < s_goal_y + s_goal_height; y++) {
      open_true_wall(x, y, DIR_EAST);
    }
  }
  for (int x = s_goal_x; x < s_goal_x + s_goal_width; x++) {
    for (int y = s_goal_y; y + 1 < s_goal_y + s_goal_height; y++) {
      open_true_wall(x, y, DIR_NORTH);
    }
  }
}

/* 小さな迷路で、スタートからゴールまでの道を全部数え上げて、ターンごとの時間のコストのダイクストラが、
 * 本当に一番速い道（大回り・斜めで走れる道のうち、見積もりが一番小さいもの）を選ぶかを調べる */
static void test_turn_cost_brute_force(int maze_count, int width, int height, int number)
{
  printf("[11] ターンごとの時間のコスト（No.%d の値）で本当の最短か：%d×%d の迷路 %d 個で道を総当たり\n", number, width,
         height, maze_count);
  int not_shortest_count = 0;
  long route_total = 0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 50001);
    make_small_true_maze(width, height);
    copy_true_maze_to_map();

    set_turn_cost(number);
    bool found = dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
    int dijkstra_cost = -1;
    if (found) {
      dijkstra_cost = dijkstra_get_route_cost();
    }

    /* 総当たり */
    for (int x = 0; x < MAZE_SIZE; x++) {
      for (int y = 0; y < MAZE_SIZE; y++) {
        s_brute_used[x][y] = false;
      }
    }
    s_brute_used[0][0] = true;
    s_route_x[0] = 0;
    s_route_y[0] = 0;
    s_brute_best = -1;
    s_brute_route_count = 0;
    s_brute_number = number;
    brute_force_extend(1);
    route_total = route_total + s_brute_route_count;

    if (dijkstra_cost != s_brute_best) {
      not_shortest_count = not_shortest_count + 1;
      if (not_shortest_count <= 3) {
        printf("  迷路 %d 番：ダイクストラ %d、総当たり %d（道 %ld 本）\n", maze_index, dijkstra_cost, s_brute_best,
               s_brute_route_count);
      }
    }
    dijkstra_set_step_cost();
  }
  printf("  調べた道 %ld 本、一番速い道と違った迷路 %d 個\n", route_total, not_shortest_count);
  check(not_shortest_count == 0, "ターンごとの時間のコストのダイクストラは、総当たりの一番速い道と同じコスト");
}

/* ダイクストラ 1 回にかかる時間を、PC で測って表示する（確かめるのではなく、目安。実機は PC の数十倍遅い） */
static void print_dijkstra_time(int maze_count)
{
  printf("[11] ダイクストラ 1 回にかかる時間（PC、ランダムな迷路 %d 個の平均）\n", maze_count);
  double step_total_s = 0.0;
  double turn_total_s = 0.0;
  for (int maze_index = 0; maze_index < maze_count; maze_index++) {
    s_random_seed = (unsigned int)(maze_index + 60001);
    make_random_true_maze();
    copy_true_maze_to_map();
    dijkstra_set_step_cost();
    clock_t begin = clock();
    dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, false);
    step_total_s = step_total_s + (double)(clock() - begin) / CLOCKS_PER_SEC;
    set_turn_cost(4);
    begin = clock();
    dijkstra_find_route(s_goal_x, s_goal_y, s_goal_width, s_goal_height, true);
    turn_total_s = turn_total_s + (double)(clock() - begin) / CLOCKS_PER_SEC;
    dijkstra_set_step_cost();
  }
  printf("  3 つの数のコスト（未知壁探索）%.2fms、ターンごとの時間のコスト（最短走行 No.4）%.2fms\n",
         1000.0 * step_total_s / maze_count, 1000.0 * turn_total_s / maze_count);
}

int main(void)
{
  test_maze_map();
  test_undo_recent_cells();
  test_dead_ends();
  test_step_map();
  test_known_path();
  test_explore("mazes/maze32_center2x2.txt");
  test_explore("mazes/maze32_offset3x3.txt");
  test_shortest_open();
  test_shortest_maze("mazes/maze32_center2x2.txt");
  test_shortest_maze("mazes/maze32_offset3x3.txt");
  test_unknown_wall_explore("mazes/maze32_center2x2.txt");
  test_unknown_wall_explore("mazes/maze32_offset3x3.txt");
  test_random_mazes(2000);
  test_unknown_wall_random(300);
  test_dijkstra_exact(500);
  test_time_cost_table();
  test_dijkstra_exact_time(100, 600.0f, 2000.0f);
  test_dijkstra_exact_time(100, 1000.0f, 3000.0f);
  test_time_cost_no_zigzag();
  test_explore_types("mazes/maze32_center2x2.txt", 28);
  test_explore_types("mazes/maze32_offset3x3.txt", 42);
  test_explore_failsafe("mazes/maze32_center2x2.txt");
  test_explore_failsafe("mazes/maze32_offset3x3.txt");
  test_explore_no_route();
  test_explore_time_limit("mazes/maze32_center2x2.txt");
  test_explore_time_limit("mazes/maze32_offset3x3.txt");
  test_explore_forgets_previous_records();
  test_explore_random(300);
  test_explore_side_align("mazes/maze32_center2x2.txt");
  test_explore_side_align("mazes/maze32_offset3x3.txt");
  test_explore_front_recheck("mazes/maze32_center2x2.txt");
  test_explore_front_recheck("mazes/maze32_offset3x3.txt");
  test_shortest_diagonal(300);
  test_turn_cost_table();
  test_turn_cost_random(300, 4);
  test_turn_cost_random(300, 5);
  test_turn_cost_brute_force(300, 6, 6, 4);
  test_turn_cost_brute_force(100, 7, 6, 5);
  print_dijkstra_time(100);

  if (s_fail_count == 0) {
    printf("すべて成功\n");
    return 0;
  }
  printf("失敗: %d 件\n", s_fail_count);
  return 1;
}
