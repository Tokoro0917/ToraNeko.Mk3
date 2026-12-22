/*
 * explore.c
 * 探索走行（モード0）：迷路の処理（maze/）に次の行き先を聞き、機体を動かす処理（ctrl/run）で 1 区画ずつ動かす。
 * 迷路の処理と機体を動かす処理をつなぐ、ただ 1 つの場所。
 *
 * ■ 機体の位置
 * 位置は s_x, s_y, s_dir で覚える。機体は次のどちらかの状態にいる（ctrl/run.h、maze/search.c と同じ考え方）。
 *   走っている  （s_stopped が false）：区画 (s_x, s_y) の入口の辺にいて、向き s_dir でその区画に入るところ。
 *                                       ここでセンサがその区画の前・左・右の壁を見て、記録する
 *   止まっている（s_stopped が true） ：区画 (s_x, s_y) の真ん中で、向き s_dir を向いて止まっている
 *
 * ■ 止まるところ
 *   - U ターン（止まって、後ろを向いて発進する）
 *   - 未知壁探索で計算するとき（ダイクストラは重いので、止まっているときだけ計算する。KOGUMA と同じ）
 *   - 横壁合わせ（下の「横壁合わせ」。未知壁探索では、止まったついでに計算し直す）
 *   - 終わり（スタートに戻ったとき、片道でゴールに着いたとき）
 *
 * ■ ゴールとスタートで止まるところ
 *   - ゴールは、ゴールの区画（2×2 のどれか）の入口の辺（区画の境目）に着いたところで「着いた」とみなす。
 *     片道（No.2）は、そこから進んで、その区画のまん中で止まる。往復・未知壁探索は、止まらずに次へ進む
 *   - スタートに戻ったら、スタート区画のまん中で止まり、前壁合わせをしつつ、その場で北を向いて止まってから、迷路を保存する
 *     （run_search_turn_back_at_center()。2026-11-10 に作者の案で足した。次にすぐスタートできるように）。
 *     回っているあいだにぶつかったら、ほかのフェイルセーフと同じく、最後に壁を記録した 5 区画ぶんを戻してから保存する。
 *     最後に、まっすぐ後ろへゆっくり下がって、お尻を後ろの壁に押し当てる（run_search_back_to_wall()。作者の案）。
 *     これで、走り出す前の置き方（お尻を後ろの壁に付ける）と同じになり、そのまま次のスタートができる
 *
 * ■ 全面探索（No.4。2026-11-21。作者の依頼）
 * ゴールに着いたら、まだ見ていない壁がある区画を全部目的地にして（search_set_target_unknown_cells()）、足立法で
 * いちばん近いところへ進むのを繰り返す（run_full_search()）。行けるところがなくなったら、止まらずにスタートへ戻る。
 * 3 方向が壁の区画（行き止まり）は塞いで見に行かない。塞ぐと、となりも行き止まりになることがあり、連鎖する
 * （2026-12-14。作者の依頼。maze/search.c の先頭のコメントの「行き止まりを塞ぐ」）。ゴールとスタートは塞がない。
 * 未知壁探索と違ってダイクストラを使わないので、止まって計算することはない（止まるのは U ターンと横壁合わせのときだけ）。
 * 時間を使いすぎないように、探索の時間の上限（下の「時間で帰る」）をこえたら、そこでやめてスタートへ戻る
 * （動く回数の上限 FULL_SEARCH_MAX_MOVES は、2026-12-14 に作者の依頼でなくした）。
 *
 * ■ 既知区間加速（No.3・4。2026-10-27 に追加。2026-12-14 から、モード0 の未知壁探索・全面探索はどちらもこれを使う）
 * 走っているとき（行き・未知壁を見に行くあいだ・帰り）、今いる区画から先に「見たことのある区画をまっすぐ進む」が 2 区画以上続くなら、
 * 1 区画ずつではなく、まとめて速く走る（run_search_known_straight()。速さは config/run_params.h の KNOWN_*）。
 * 見たことのある区画では、壁がもうわかっているので、1 区画ずつ止まらずに考えても同じ道になる（maze/path.c の
 * path_make_known と同じ考え方）。曲がるところは、ふだんどおり 1 区画ずつ小回りで走る。
 * まっすぐ進む区画を数えるだけにして、経路（path_t。約 4KB）は作らない（RAM が残り少ないため）。
 *
 * ■ 横壁合わせ（2026-11-02 に追加）
 * 走っているとき、今入った区画で横の壁が近すぎたら（wall_ctrl_is_left_too_close() など。config/run_params.h の SIDE_*）、
 * 動く前に、その区画のまん中で止まり、近すぎた側の壁で位置と向きを直す（run_search_align_to_side()）。
 * 直したあとは止まっているので、次の動きは、まん中からの発進になる（行き先の決め方は変わらない）。
 *
 * ■ 前の壁を読み直して止まる（2026-12-21。作者の依頼。config/run_params.h の FRONT_RECHECK_*）
 * 前の壁は区画の入口の辺で見るが、見落として「壁なし」と記録し、まっすぐ進むことにしたときのために、
 * 1 区画の直進（run_search_straight()）は、進み始めてすぐにもう一度前を見る。前に壁があれば、その区画のまん中で止まって
 * true を返すので、地図の前の壁を「あり」に直し、止まっていることにする（区画は進めない）。
 * そのあとは、横壁合わせのあとと同じく、まん中からの発進で次の行き先へ向かう（発進するときに前壁合わせもする）。
 * まん中では横のセンサが区画の壁を見ていないので、止まっているあいだは壁を記録し直さない（record_walls_here()）。
 * 直した壁は、入口で記録した区画の一部なので、フェイルセーフで止まったときは、入口で記録する前の状態に一緒に戻る。
 * また、入口で前の壁を見落としたあと、ほかの理由（未知壁探索の計算、横壁合わせなど）でその区画のまん中に止まってから、
 * まっすぐ発進することもある。そのときは、発進する前に、まん中で前の壁を見直す（front_wall_seen_at_center()。
 * まん中からは前の壁が 42mm と近いので、前壁合わせと同じしきい値ではっきり見える）。壁があれば、地図を直して発進しない。
 * PC のテスト（test/test_maze.c の「前の壁を見落としても」）で、この形のぶつかり方が見つかったので入れた。
 *
 * ■ 時間で帰る（2026-12-14。作者の依頼）
 * 探索を始めて（explore_run() を呼んで）から時間の上限（config/run_params.h。ふつうの大会〈16×16〉は EXPLORE_TIME_LIMIT_16_MS の 3 分、
 * 全日本〈32×32〉は EXPLORE_TIME_LIMIT_32_MS の 6 分。どちらかはモード7 No.13 で選ぶ。sys/goal.c）たったら、ほかの目的地をやめて、
 * スタートだけを目的地にして帰ってくる（大会の持ち時間を使いきらないため）。時間を見るのは、次の 3 か所の、1 区画ごと
 * （区画の入口の辺に着いたとき）：
 *   - 行き（ゴールへ向かっているあいだ）：ゴールに着いていなくても帰る（片道〈No.2〉も、ゴールで止まらずにスタートへ帰る）
 *   - 未知壁探索のあいだ
 *   - 全面探索のあいだ
 * 帰り道（スタートへ向かっているあいだ）は時間を見ない（必ずスタートまで戻って、迷路を保存する）。
 * 時間で帰ったときも、結果は「うまくいった」（EXPLORE_RESULT_DONE）にする。スタートに戻ったときの止まり方・保存も同じ。
 *
 * ■ Flash への保存（MODES.md の 5）
 *   - スタートに戻ったとき、片道でゴールに止まったとき
 *   - フェイルセーフで止まったとき（最後に壁を記録した 5 区画ぶんを、記録する前の状態に戻してから）
 */
#include "sys/explore.h"

#include <stdbool.h>

#include "config/run_params.h"
#include "ctrl/run.h"
#include "drv/timebase.h"
#include "ctrl/wall_ctrl.h"
#include "maze/maze_map.h"
#include "maze/search.h"
#include "sys/failsafe.h"
#include "sys/goal.h"
#include "sys/flash.h"

/* 1 つの区間（行き、未知壁探索、帰り）で、これだけ動いても終わらなければ、おかしいとみなしてやめる。
 * 壁の読み間違いなどで、同じところを回り続けないようにするため。
 * 32×32 の迷路の区画は全部で 1024 個なので、十分に大きい */
#define MOVE_LIMIT 5000

/* 機体の位置と向き（上の「機体の位置」） */
static int s_x = 0;
static int s_y = 0;
static direction_t s_dir = DIR_NORTH;
static bool s_stopped = true;

static bool s_use_known = false;  /* 既知区間加速をするか（EXPLORE_UNKNOWN_WALLS_KNOWN・EXPLORE_FULL_KNOWN のときだけ true） */

/* 時間で帰る（先頭のコメントの「時間で帰る」） */
static uint32_t s_start_ms = 0;      /* 探索を始めた時刻 [ms] */
static uint32_t s_limit_ms = 0;      /* この探索の時間の上限 [ms]（0 なら時間では帰らない） */
static bool s_watch_time = false;    /* 今、時間を見ているか（行き・未知壁探索・全面探索のあいだ true、帰り道は false） */
static bool s_time_up = false;       /* 時間の上限をこえて、帰ることにしたか */

/* 選んである大会の迷路の大きさ（モード7 No.13）での、探索の時間の上限 [ms]（config/run_params.h） */
uint32_t explore_time_limit_ms(void)
{
  if (goal_get_contest_size() == CONTEST_SIZE_32) {
    return EXPLORE_TIME_LIMIT_32_MS;
  }
  return EXPLORE_TIME_LIMIT_16_MS;
}

/* 時間の上限をこえたか。こえていたら、帰ることにする（s_time_up を true にする）。
 * 時間を見ていないとき（帰り道）と、上限が 0 のときは、いつも false */
static bool time_is_up(void)
{
  if (!s_watch_time) {
    return false;
  }
  if (s_limit_ms == 0) {
    return false;
  }
  /* uint32_t の引き算なので、時刻の数が一周して 0 に戻っても（約 49 日）、たった時間は正しく出る */
  uint32_t elapsed_ms = timebase_get_ms() - s_start_ms;
  if (elapsed_ms >= s_limit_ms) {
    s_time_up = true;
    return true;
  }
  return false;
}

/* ---------------------------------------------------------------------------
 * 1 区画ぶんの動き
 * ------------------------------------------------------------------------- */

/* 今入った区画の前・左・右の壁を、センサで見て記録する。区画の入口の辺に着いたときに呼ぶ。
 * 止まっているとき（1 区画の直進で前の壁を読み直して、まん中で止まったとき。先頭のコメント）は、
 * 横のセンサが区画の壁を見ていないので、記録しない */
static void record_walls_here(void)
{
  if (s_stopped) {
    return;
  }
  bool wall_front = wall_ctrl_has_wall_front();
  bool wall_left = wall_ctrl_has_wall_left();
  bool wall_right = wall_ctrl_has_wall_right();
  maze_map_record_walls(s_x, s_y, s_dir, wall_front, wall_left, wall_right);
}

/* 今入った区画の真ん中で止まる。もう止まっていれば何もしない */
static void stop_here(void)
{
  if (s_stopped) {
    return;
  }
  run_search_stop_at_center();
  s_stopped = true;
}

/* 止まっているところから、まっすぐ発進する前に、まん中で前の壁を見直す（先頭のコメントの「前の壁を読み直して止まる」）。
 * 前に壁が見えたら、地図の前の壁を「あり」に直して true を返す（発進しない。呼んだ側で行き先を決め直す）。
 * config/run_params.h の FRONT_RECHECK_ENABLE が 0 なら、見直さない */
static bool front_wall_seen_at_center(void)
{
  if (FRONT_RECHECK_ENABLE != 1) {
    return false;
  }
  if (!wall_ctrl_has_wall_front_at_center()) {
    return false;
  }
  maze_map_set_wall(s_x, s_y, s_dir, WALL_EXIST);
  return true;
}

/* 止まったあとに返す結果。止まる途中でぶつかって（フェイルセーフで止まって）いたら、
 * result の代わりに EXPLORE_RESULT_FAILSAFE を返す（5 区画ぶんを戻して保存するため） */
static explore_result_t result_after_stop(explore_result_t result)
{
  if (failsafe_is_stopped()) {
    return EXPLORE_RESULT_FAILSAFE;
  }
  return result;
}

/* 動き action をしたあとの向き */
static direction_t direction_after(direction_t dir, action_t action)
{
  if (action == ACTION_TURN_LEFT) {
    return maze_turn_left(dir);
  }
  if (action == ACTION_TURN_RIGHT) {
    return maze_turn_right(dir);
  }
  if (action == ACTION_UTURN) {
    return maze_turn_back(dir);
  }
  return dir;  /* ACTION_FORWARD */
}

/* 止まっているところから発進するときの、向きの変え方 */
static run_turn_t turn_from_center(action_t action)
{
  if (action == ACTION_TURN_LEFT) {
    return RUN_TURN_LEFT;
  }
  if (action == ACTION_TURN_RIGHT) {
    return RUN_TURN_RIGHT;
  }
  if (action == ACTION_UTURN) {
    return RUN_TURN_BACK;
  }
  return RUN_TURN_NONE;  /* ACTION_FORWARD */
}

/* 動き action で、今の区画を出て、次の区画の入口の辺まで動く。位置と向きも進める。
 *   止まっているとき：その場で向きを変えて発進する
 *   走っているとき  ：直進とスラロームはそのまま走る。U ターンは、止まってから後ろを向いて発進する
 * 前の壁を読み直して壁があったとき（走っていて直進で見つけたとき、止まっていてまっすぐ発進する前に見つけたとき）だけは、
 * 区画を進めずに、今の区画のまん中で止まったままになる（先頭のコメント）
 * action に ACTION_STOP を渡してはいけない（呼ぶ側で調べる） */
static void move(action_t action)
{
  if (s_stopped) {
    if (action == ACTION_FORWARD && front_wall_seen_at_center()) {
      return;  /* 前に壁があった。止まったまま（区画は進めない） */
    }
    run_search_go_from_center(turn_from_center(action));
  } else if (action == ACTION_FORWARD) {
    bool stopped_for_front_wall = run_search_straight();
    if (stopped_for_front_wall) {
      /* 前に壁があった（入口で見落としていた）。今の区画のまん中で止まっている。
       * 前の壁を「あり」に直し、位置と向きはそのまま（先頭のコメントの「前の壁を読み直して止まる」） */
      maze_map_set_wall(s_x, s_y, s_dir, WALL_EXIST);
      s_stopped = true;
      return;
    }
  } else if (action == ACTION_TURN_LEFT) {
    run_search_turn_left();
  } else if (action == ACTION_TURN_RIGHT) {
    run_search_turn_right();
  } else {
    /* ACTION_UTURN：止まってから、後ろを向いて発進する（止まる途中でぶつかったら、発進しない） */
    run_search_stop_at_center();
    if (!failsafe_is_stopped()) {
      run_search_go_from_center(RUN_TURN_BACK);
    }
  }

  s_stopped = false;
  s_dir = direction_after(s_dir, action);
  s_x = maze_next_x(s_x, s_dir);
  s_y = maze_next_y(s_y, s_dir);
}

/* 今いる区画（入口の辺にいる）から、見たことのある区画をまっすぐ何区画続けて進めるかを数える（既知区間加速）。
 * 見たことのない区画、目的地、まっすぐ以外の動きになる区画の手前で数えるのをやめる。
 * 歩数マップ（search_update_step_map()）は、呼ぶ前に作っておくこと */
static int count_known_straight(void)
{
  int x = s_x;
  int y = s_y;
  int count = 0;
  while (count < MAZE_SIZE) {
    if (!maze_map_is_visited(x, y)) {
      break;
    }
    if (search_is_in_target(x, y)) {
      break;
    }
    if (search_decide_action(x, y, s_dir) != ACTION_FORWARD) {
      break;
    }
    count = count + 1;
    x = maze_next_x(x, s_dir);
    y = maze_next_y(y, s_dir);
  }
  return count;
}

/* 既知区間加速：走っているときに、まっすぐ進む見たことのある区画が 2 区画以上続くなら、まとめて速く走る。
 * 走ったら true（位置を進め、着いた区画の壁を記録してある）。走らなかったら false */
static bool try_known_straight(void)
{
  if (!s_use_known || s_stopped) {
    return false;
  }
  int count = count_known_straight();
  if (count < 2) {
    return false;  /* 1 区画だけなら、ふだんの直進と同じ */
  }
  run_search_known_straight(count);
  for (int i = 0; i < count; i++) {
    s_x = maze_next_x(s_x, s_dir);
    s_y = maze_next_y(s_y, s_dir);
  }
  if (!failsafe_is_stopped()) {
    record_walls_here();
  }
  return true;
}

/* 横壁合わせ（先頭のコメント）：走っていて、今入った区画で横の壁が近すぎるなら、まん中で止まって、その壁で位置を直す。
 * 止まって直したら true（このあとは止まっている） */
static bool align_if_too_close(void)
{
  if (s_stopped) {
    return false;
  }
  bool left_too_close = wall_ctrl_is_left_too_close();
  bool right_too_close = false;
  if (!left_too_close) {
    right_too_close = wall_ctrl_is_right_too_close();
  }
  if (!left_too_close && !right_too_close) {
    return false;
  }
  stop_here();
  if (!failsafe_is_stopped()) {
    run_search_align_to_side(left_too_close);
  }
  return true;
}

/* ---------------------------------------------------------------------------
 * 区間ごとの走り方
 * ------------------------------------------------------------------------- */

/* 目的地（search_set_target() で決めた範囲）に着くまで、足立法で 1 区画ずつ走る。
 * 今いる区画の壁は、記録してあること。止まっているところから始めてもよい。
 * 着いたら EXPLORE_RESULT_DONE（その区画の入口の辺にいて、止まらない）。
 * 時間を見ているとき（行き）は、時間の上限をこえたら、着いていなくても EXPLORE_RESULT_DONE を返す（s_time_up が true） */
static explore_result_t run_to_target(void)
{
  for (int move_count = 0; move_count < MOVE_LIMIT; move_count++) {
    if (search_is_in_target(s_x, s_y)) {
      return EXPLORE_RESULT_DONE;
    }
    if (time_is_up()) {
      return EXPLORE_RESULT_DONE;  /* 時間で帰る（先頭のコメント）。止まらずに、このあとスタートへ向かう */
    }

    if (align_if_too_close() && failsafe_is_stopped()) {
      return EXPLORE_RESULT_FAILSAFE;
    }
    search_update_step_map();
    if (try_known_straight()) {
      if (failsafe_is_stopped()) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;  /* 見たことのある区画をまとめて走った。着いた区画で、また考える */
    }
    action_t action = search_decide_action(s_x, s_y, s_dir);
    if (action == ACTION_STOP) {
      stop_here();  /* どこへ進んでも目的地に着けない */
      return result_after_stop(EXPLORE_RESULT_NO_ROUTE);
    }

    move(action);
    if (failsafe_is_stopped()) {
      return EXPLORE_RESULT_FAILSAFE;
    }
    record_walls_here();
  }

  stop_here();  /* 動きすぎた */
  return result_after_stop(EXPLORE_RESULT_NO_ROUTE);
}

/* 未知壁探索の経路を、止まって計算し直す（ダイクストラは重いので、止まっているときだけ計算する）。
 * ゴールへの道が見つからなければ、このあとの search_check_unknown_walls() が UNKNOWN_WALL_NO_PLAN を返す。
 * 止まる途中でぶつかった（フェイルセーフで止まった）ときは、計算せずに false を返す */
static bool stop_and_plan(int goal_x, int goal_y, int goal_width, int goal_height)
{
  stop_here();
  if (failsafe_is_stopped()) {
    return false;
  }
  search_plan_unknown_walls(goal_x, goal_y, goal_width, goal_height);
  return true;
}

/* 未知壁探索（流れは KOGUMA_PORTING.md の「ToraNeko の未知壁探索の流れ」）。ゴールの区画の入口の辺に着いたところから呼ぶ。
 * 最短経路の上の見ていない壁を、なくなるまで見に行く。なくなったら、止まらずに EXPLORE_RESULT_DONE を返す
 * （このあと、そのままスタートへ戻る）。
 * ゴールへの道が見つからないなど、おかしなことが起きたときも、未知壁探索をやめて EXPLORE_RESULT_DONE を返す
 * （止まったまま。このあとスタートへ戻る） */
static explore_result_t scan_unknown_walls(int goal_x, int goal_y, int goal_width, int goal_height)
{
  /* ゴールに着いたのと、ほぼ同時に時間の上限をこえたときは、止まらずにそのままスタートへ向かう
   * （行きの run_to_target() は、着いたかを先に調べるので、着いた区画では時間を見ていない） */
  if (time_is_up()) {
    return EXPLORE_RESULT_DONE;
  }

  /* ゴールの区画の真ん中で止まって、見に行く壁を計算する */
  if (!stop_and_plan(goal_x, goal_y, goal_width, goal_height)) {
    return EXPLORE_RESULT_FAILSAFE;
  }

  for (int move_count = 0; move_count < MOVE_LIMIT; move_count++) {
    if (time_is_up()) {
      return EXPLORE_RESULT_DONE;  /* 時間で帰る（先頭のコメント）。止まらずに（止まっていればそのまま）、このあとスタートへ向かう */
    }
    int cell_x;
    int cell_y;
    direction_t wall_dir;
    unknown_wall_result_t result = search_check_unknown_walls(&cell_x, &cell_y, &wall_dir);

    if (result == UNKNOWN_WALL_NONE) {
      /* 見に行く壁がなくなった：止まらずにスタートへ戻る（最短経路は、最短走行のときに計算する） */
      return EXPLORE_RESULT_DONE;
    }
    /* 横の壁が近すぎたら、先に止まって横壁合わせをする（ほかの区間と同じく、既知区間加速より前に見る。
     * 前は既知区間加速のあとに見ていたので、近すぎるまま速く走り出すことがあった。2026-12-14）。
     * 道がふさがれた・道が見つからない（下の 2 つ）でも止まるが、止まったあとは横壁合わせをしないので、その前に見る。
     * 止まったので、ついでに見に行く壁を計算し直す（ダイクストラは止まっているときだけ計算する） */
    if (align_if_too_close()) {
      if (failsafe_is_stopped()) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      if (!stop_and_plan(goal_x, goal_y, goal_width, goal_height)) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;
    }

    if (result == UNKNOWN_WALL_NO_PLAN) {
      /* ゴールへの道が見つからなかった（壁の読み間違いなど）：未知壁探索をやめる */
      stop_here();
      return result_after_stop(EXPLORE_RESULT_DONE);
    }
    if (result == UNKNOWN_WALL_BLOCKED) {
      /* 経路の上に壁があった（経路がふさがれた）：止まって計算し直す */
      if (!stop_and_plan(goal_x, goal_y, goal_width, goal_height)) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;
    }

    /* UNKNOWN_WALL_FOUND：見ていない壁の手前の区画 (cell_x, cell_y) へ向かう。
     * その区画に入れば、センサでその壁を見られる */
    search_set_target(cell_x, cell_y, 1, 1);
    search_update_step_map();
    if (try_known_straight()) {
      if (failsafe_is_stopped()) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;  /* 見たことのある区画をまとめて走った。着いた区画で、また見に行く壁を確かめる */
    }
    action_t action = search_decide_action(s_x, s_y, s_dir);
    if (action == ACTION_STOP) {
      /* その区画へ行けない（普通は起きない）。
       * 止まっているなら、計算し直したばかりでも行けないので、未知壁探索をやめる
       * （この関数で止まるのは、計算し直すときだけ）。走っているなら、止まって計算し直す */
      if (s_stopped) {
        return EXPLORE_RESULT_DONE;
      }
      if (!stop_and_plan(goal_x, goal_y, goal_width, goal_height)) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;
    }
    if (action == ACTION_UTURN && !s_stopped) {
      /* U ターンでは止まるので、止まったついでに計算し直す（行き先が変わるかもしれない） */
      if (!stop_and_plan(goal_x, goal_y, goal_width, goal_height)) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;
    }

    move(action);
    if (failsafe_is_stopped()) {
      return EXPLORE_RESULT_FAILSAFE;
    }
    record_walls_here();
  }

  stop_here();  /* 動きすぎた：未知壁探索をやめる */
  return result_after_stop(EXPLORE_RESULT_DONE);
}

/* 全面探索（先頭のコメント）。ゴールの区画の入口の辺に着いたところから呼ぶ。
 * まだ見ていない壁がある区画のうち、いちばん近いところへ進むのを繰り返す。行けるところがなくなったか、
 * 時間の上限をこえたら、EXPLORE_RESULT_DONE を返す（止まらない。このあと、そのままスタートへ戻る）。
 * 動く回数は、ほかの区間と同じく MOVE_LIMIT までにしておく（壁の読み間違いで回り続けないための、念のための上限）。
 * goal_x・goal_y・goal_width・goal_height はゴールの範囲（行き止まりでも塞がない） */
static explore_result_t run_full_search(int goal_x, int goal_y, int goal_width, int goal_height)
{
  search_set_target_unknown_cells(goal_x, goal_y, goal_width, goal_height);  /* ゴールの区画は、行き止まりでも塞がない */
  for (int move_count = 0; move_count < MOVE_LIMIT; move_count++) {
    if (time_is_up()) {
      return EXPLORE_RESULT_DONE;  /* 時間で帰る（先頭のコメント）。止まらずに、このあとスタートへ向かう */
    }
    if (align_if_too_close() && failsafe_is_stopped()) {
      return EXPLORE_RESULT_FAILSAFE;
    }
    search_update_step_map();
    if (try_known_straight()) {
      if (failsafe_is_stopped()) {
        return EXPLORE_RESULT_FAILSAFE;
      }
      continue;  /* 見たことのある区画をまとめて走った。着いた区画で、また考える */
    }
    action_t action = search_decide_action(s_x, s_y, s_dir);
    if (action == ACTION_STOP) {
      return EXPLORE_RESULT_DONE;  /* 見に行ける区画がなくなった（全部見た） */
    }
    move(action);
    if (failsafe_is_stopped()) {
      return EXPLORE_RESULT_FAILSAFE;
    }
    record_walls_here();
  }
  return EXPLORE_RESULT_DONE;  /* 決めた回数だけ動いた：ここでやめてスタートへ戻る */
}

/* 途中で終わったときの後始末をして、result をそのまま返す。
 * フェイルセーフで止まったときは、最後に壁を記録した 5 区画ぶんを戻してから、迷路を Flash に保存する
 * （ぶつかる直前に読み間違えたかもしれない壁を残さないため。モーターは止まっている）。
 * 道がなくなって止まったときも、最後の 5 区画ぶんを戻す（2026-12-14。道がなくなったのは、壁を読み間違えて
 * 「ある」としたからかもしれない。戻さないと、続けて最短走行や探索をしたときに、その壁を信じてしまう）。
 * こちらは保存しない（Flash に残っているのは、前に保存した迷路のまま） */
static explore_result_t finish_early(explore_result_t result)
{
  if (result == EXPLORE_RESULT_FAILSAFE) {
    maze_map_undo_recent_cells();
    flash_save_maze();  /* 保存できなくても、フェイルセーフの表示を出すので、結果はそのまま */
  }
  if (result == EXPLORE_RESULT_NO_ROUTE) {
    maze_map_undo_recent_cells();
  }
  return result;
}

/* 最後まで走ったときの後始末。今いる区画の真ん中で止まって、迷路を Flash に保存する */
static explore_result_t finish_done(void)
{
  stop_here();
  if (failsafe_is_stopped()) {
    return finish_early(EXPLORE_RESULT_FAILSAFE);  /* 止まる途中でぶつかった */
  }
  /* 止まったあとはモーターの出力が 0 なので、CPU が止まっても動かない（run.h） */
  if (!flash_save_maze()) {
    return EXPLORE_RESULT_SAVE_FAILED;
  }
  return EXPLORE_RESULT_DONE;
}

/* スタートに戻ったときの後始末（先頭のコメント）。スタート区画のまん中で止まり、前壁合わせをしつつ、その場で北を向いてから、
 * 迷路を Flash に保存する。スタート区画には北からしか入れないので、着いたときは南を向いている。そのときだけ反対を向く */
static explore_result_t finish_at_start(void)
{
  stop_here();
  if (failsafe_is_stopped()) {
    return finish_early(EXPLORE_RESULT_FAILSAFE);  /* 止まる途中でぶつかった */
  }
  if (s_dir == DIR_SOUTH) {
    run_search_turn_back_at_center();
    if (failsafe_is_stopped()) {
      return finish_early(EXPLORE_RESULT_FAILSAFE);  /* 回っている途中でぶつかった */
    }
    s_dir = DIR_NORTH;
    run_search_back_to_wall();  /* お尻を後ろの壁に当てる（走り出す前の置き方と同じにする） */
    if (failsafe_is_stopped()) {
      /* 下がる途中で止まった（「うまくいった」にしない）。壁はスタート区画に着く前に見たものなので、
       * finish_early() のように最後の 5 区画を戻さず、そのまま保存する */
      flash_save_maze();  /* 保存できなくても、フェイルセーフの表示を出すので、結果はそのまま */
      return EXPLORE_RESULT_FAILSAFE;
    }
  }
  /* 止まったあとはモーターの出力が 0 なので、CPU が止まっても動かない（run.h） */
  if (!flash_save_maze()) {
    return EXPLORE_RESULT_SAVE_FAILED;
  }
  return EXPLORE_RESULT_DONE;
}

/* ---------------------------------------------------------------------------
 * 探索走行
 * ------------------------------------------------------------------------- */

/* 最後の探索で、時間の上限をこえて帰ってきたか（先頭のコメントの「時間で帰る」。PC のテストで使う） */
bool explore_was_time_up(void)
{
  return s_time_up;
}

/* 探索走行をする。機体をスタート区画に北向きに置いてから呼ぶ。走り終わるまで戻ってこない。
 * type で走り方を選ぶ（explore.h）。ゴールは、左下の区画 (goal_x, goal_y) と幅・高さ [区画] */
explore_result_t explore_run(explore_type_t type, int goal_x, int goal_y, int goal_width, int goal_height)
{
  explore_result_t result;

  /* 既知区間加速は EXPLORE_UNKNOWN_WALLS_KNOWN（No.3）と EXPLORE_FULL_KNOWN（No.4）だけ。
   * それぞれ、未知壁探索（EXPLORE_UNKNOWN_WALLS）・全面探索（EXPLORE_FULL）と、ほかは同じ */
  s_use_known = false;
  if (type == EXPLORE_UNKNOWN_WALLS_KNOWN) {
    s_use_known = true;
    type = EXPLORE_UNKNOWN_WALLS;
  }
  if (type == EXPLORE_FULL_KNOWN) {
    s_use_known = true;
    type = EXPLORE_FULL;
  }

  /* この走行で記録した壁だけを、フェイルセーフのときに戻すようにする */
  maze_map_clear_recent_cells();

  /* ここから時間を数える（先頭のコメントの「時間で帰る」） */
  s_start_ms = timebase_get_ms();
  s_limit_ms = explore_time_limit_ms();  /* 大会の迷路の大きさ（モード7 No.13）で決まる */
  s_watch_time = true;
  s_time_up = false;

  /* 1. スタート区画から走り出し、北隣の区画 (0, 1) の入口の辺まで進む */
  run_search_start();
  s_x = 0;
  s_y = 1;
  s_dir = DIR_NORTH;
  s_stopped = false;
  if (failsafe_is_stopped()) {
    return finish_early(EXPLORE_RESULT_FAILSAFE);
  }
  record_walls_here();

  /* 2. 行き：ゴールまで */
  search_set_target(goal_x, goal_y, goal_width, goal_height);
  result = run_to_target();
  if (result != EXPLORE_RESULT_DONE) {
    return finish_early(result);
  }

  /* 時間で帰ることにしたとき（行きで、ゴールに着く前に時間をこえた）は、3〜4b をとばして、5 の帰りへ進む */

  /* 3. 片道：ゴールの区画の真ん中で止まって終わり */
  if (type == EXPLORE_ONE_WAY && !s_time_up) {
    return finish_done();
  }

  /* 4. 未知壁探索 */
  if (type == EXPLORE_UNKNOWN_WALLS && !s_time_up) {
    result = scan_unknown_walls(goal_x, goal_y, goal_width, goal_height);
    if (result != EXPLORE_RESULT_DONE) {
      return finish_early(result);
    }
  }

  /* 4b. 全面探索 */
  if (type == EXPLORE_FULL && !s_time_up) {
    result = run_full_search(goal_x, goal_y, goal_width, goal_height);
    if (result != EXPLORE_RESULT_DONE) {
      return finish_early(result);
    }
  }

  /* 5. 帰り：スタートまで戻って止まり、迷路を保存してから、次にすぐスタートできるように北を向く。
   * 帰り道では時間を見ない（必ずスタートまで戻る） */
  s_watch_time = false;
  search_set_target(0, 0, 1, 1);
  result = run_to_target();
  if (result != EXPLORE_RESULT_DONE) {
    return finish_early(result);
  }
  return finish_at_start();
}
