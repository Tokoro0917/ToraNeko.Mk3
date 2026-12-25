/*
 * run.c
 * 機体を動かす（探索の動き：発進・直進・スラローム・止まる・その場で向きを変えて発進）
 *
 * ■ 2 つの状態（run.h の先頭のコメント）
 *   走っている  ：区画の入口の辺を、探索の速さ（300mm/s）で通るところ。動きの関数は、ここに着いたら戻る
 *   止まっている：区画のまん中で止まっている
 * 呼んだ側（sys/explore.c）は、関数が戻ってから次の動きを頼むまでのあいだに、壁を記録して次の行き先を決める。
 * そのあいだも機体は 300mm/s で前に進み続ける（目標の速さは、前の動きの終わりの速さのまま）。
 *
 * ■ 動きの作り方（値は config/run_params.h）
 *   発進       ：スタート区画（お尻を後ろの壁に付けて置く）から、北隣の区画の入口まで、速くしながら進む
 *   直進       ：1 区画（90mm）を 300mm/s のまま進む
 *   左・右     ：前距離 → スラローム 90° → 後距離 で、左・右の区画の入口へ（モード2 No.1 で確かめた値）
 *   止まる     ：入口から 45mm 進みながら止まり、まん中で止まる。モーターの出力を 0 にしてから戻る
 *   向きを変えて発進：その場で 90° 回ってから（回らないこともある）、45mm 進みながら速くして、入口へ。
 *                    U ターンは 90° を 2 回（左に 90° → 左に 90°）
 *
 * ■ 最短走行の動き（モード1 は sys/shortest.c、モード3 は sys/turn_test.c が使う）
 *   発進       ：制御を始めるだけ（動かない）。すぐあとに直進を頼む
 *   直進       ：決めた距離を、最高速まで速くしてから、決めた終わりの速さ（次のターンの速さ）まで遅くして進む
 *   斜めの直進 ：同じ。斜めのあいだは、横の壁に沿って走る補正を入れない（横のセンサが柱や斜めの壁を見るので）。
 *                かわりに、前のセンサで柱に近づいたら離れるように曲げる（斜めの補正。ctrl/control.c）
 *   左・右     ：探索と同じスラローム（前距離 → 90° → 後距離）
 *   大回り・斜めのターン：前距離 → スラローム → 後距離。前距離・後距離・角速度は config/turn_tuning.h（作者が合わせる表）、
 *                速さ・角加速度は config/turn_params.h（ターンの速さで曲がる）。
 *                斜めの向きで走る前距離（斜め出 45°・135°、V90）・後距離（斜め入り 45°・135°、V90）も、
 *                斜めの直進と同じく斜めの補正を入れる（2026-12-18。KOGUMA と同じ。config/run_params.h の DIAG_CONTROL_IN_TURN_ENABLE）
 *   止まる     ：決めた距離を進みながら止まり、モーターの出力を 0 にする
 *
 * ■ 前壁補正（config/run_params.h の FRONT_CORRECTION_*）
 * 区画の入口で曲がる・止まるとき、その区画に前の壁があれば、前センサで壁までの距離を測る。
 * 入口の辺なら FRONT_WALL_AT_ENTRY_MM（87mm）のはずなので、ずれた分だけ、前距離と止まる距離を直す。
 * 前の壁までの距離は、左前と右前が 6mm 以上違うときは近いほう、そうでなければ平均を使う（front_wall_distance_mm()）。
 * センサを読んだときには、入口の辺から少し進んでいる（探索の計算のあいだも進む）ので、その分を足して比べる。
 * かけた量（かけないときは、かけるはずだった量）は数えておき、モード7 No.1 で出す（run_get_front_correction_*）。
 *
 * ■ 壁切れ（config/run_params.h の WALL_EDGE_*・FAST_WALL_EDGE_*。2026-11-04 に、柱も使えるように作り直した）
 * 横のセンサで見つけた壁の終わり・柱の端（ctrl/side_edge.c）から、区画の境目の位置を求め、思っていた境目とのずれだけ、
 * 今の直進の残りの距離を直す（trajectory_add_distance()）。横に壁のない区間でも、柱ごとに前後の位置が直る。
 *   探索：1 区画まっすぐ進むあいだ（go_straight_one_cell()）。1 区画で 1 回だけ
 *   最短走行：縦横の直進（run_fast_straight()）。1 本の直進で何回でもよい。直進を始める位置が、うしろの区画の境目から
 *            何 mm 先か（start_in_cell_mm）を教えてもらい、そこから区画の境目は 90mm ごとにあるとする。
 *            スタート区画の出口の境目は使わない（ほかの境目より 1〜4mm ずれて見える。ctrl/side_edge.c の値のコメント）
 *   最短走行の、正面から入るターン（大回り 90°・180°、斜め入り 45°・135°）の前距離（run_pre_with_edges()。2026-12-18、
 *            2026-12-25 に作り直した）：直前の直進、または区画のまん中で終わるターンの後距離から、見張りを続けて、
 *            曲がる区画の前の境目の目印（地図で決めた、壁の終わりか柱だけ）で、前距離の長さを直す（config/run_params.h の TURN_EDGE_*）
 * いちばん近い境目からのずれが WALL_EDGE_WINDOW_MM より大きければ、読み違いとして使わない。
 * 最短走行では、ターン（スラローム）が終わってすぐに見つけた端も、読み違いとして使わない（edge_untrusted_after_turn()。
 * 縦横の直進と、正面から入るターンの前距離の両方。config/run_params.h の TURN_EDGE_SKIP_AFTER_TURN_MM）。
 * 探索の 1 区画の直進では見ない（ターンのすぐあとの読み違いは、境目から 34〜46mm ずれて見えるので、WALL_EDGE_WINDOW_MM で落ちる）
 * 直したら、そのぶん「思っている位置」もずらす（1 本の直進で 2 つ目からは、直したあとの位置で比べる。2026-11-04 に直した。
 * 前は、1 つ目で直した分を差し引かずに 2 つ目でまた直していた）。同じ境目を左右で見つけたら、2 つ目はずれの半分だけ直し、
 * 2 つの平均にする（機体が横にずれたり、向きがずれたりすると、左右で見える位置が逆向きにずれるので、平均で打ち消す。
 * 2026-11-04 の柱のテストで、まん中より 6mm 右・左へ 3° のとき、同じ境目で左 +4.6mm・右 −0.6mm だった）。
 * 見つけた端は 1 回ごとに覚えておき、モード7 No.1 で出す（使わなかったものも）。
 * 最短走行も、2026-11-04 から直している（FAST_WALL_EDGE_ENABLE が 1）。
 *
 * ■ 大回り 90° の後距離を、曲がる前の横のずれで変える（config/run_params.h の TURN_POST_SIDE_*。2026-12-21）
 * 縦横の直進の終わり近くで、横のセンサから横のずれを測っておき（side_offset_sample()）、すぐあとの大回り 90° で、
 * 外側に寄っていたら後距離を長く、内側なら短くする（fast_turn()。90° 曲がると、横のずれが前後のずれに変わるため）。
 *
 * ■ 壁切れの位置は、目標の位置ではなく、機体が本当にいる位置で数える（2026-11-04）
 * 加速しているあいだ、機体は目標の位置より少し遅れてついていく（1170mm/s に加速しているとき 3.4mm。走行ログで確かめた）。
 * 目標の位置で数えると、その遅れの分だけ「壁切れが遅く見えた」ことになってしまうので、制御の位置のずれ
 * （目標 − 測った値。ctrl/control.c の control_get_position_error_mm()。制御を始めてからずっと足し合わせている）を引く。
 *
 * ■ 横壁合わせ（run_search_align_to_side()。2026-11-02）
 * 止まっている区画のまん中で、横の壁のほうへ 90° 回り、その壁で前壁合わせをして、元の向きに戻る。
 * 前壁合わせで、その壁までの距離（＝左右の位置）と、壁に対する向きが直る。戻るときは、直した向きから 90° 回るので、
 * 元の向きもまっすぐになる。いつ使うかは sys/explore.c が決める（横の壁が近すぎたとき）。
 *
 * ■ 横の壁に沿って走る補正
 * 発進のときに入れる（ctrl/control.c）。直進のあいだだけ効く（スラローム・その場旋回のあいだは効かない）。
 *
 * ■ 前壁合わせ
 * 止まっているところから発進するとき（U ターンや、止まって計算したあと）、前に壁があれば、
 * 前の壁を使って位置と向きを、合うまで（上限 ALIGN_TIME_MAX_MS）直してから、向きを変える（run_front_align()・ctrl/control.c）。
 * 前後に動いてよい距離の端で止められて、それ以上直せないときは、上限を待たずにあきらめる（2026-12-18）。
 * U ターンでは、1 回目の 90° のあとにも、前（もとの横）に壁があれば、もう一度合わせる。
 * 行き止まりなら、前の壁で前後と向き、横の壁で左右と向きが直る
 *
 * ■ フェイルセーフ（run.h の約束 3）
 * 動きの途中でフェイルセーフで止まったら、すぐに戻る。止まっているあいだに呼ばれたら、何もせずにすぐ戻る。
 */
#include "ctrl/run.h"

#include <math.h>
#include <stdbool.h>

#include "config/run_params.h"
#include "config/turn_params.h"
#include "ctrl/control.h"
#include "ctrl/odometry.h"
#include "ctrl/pillar_pass.h"
#include "ctrl/side_edge.h"
#include "ctrl/trajectory.h"
#include "ctrl/wall_ctrl.h"
#include "drv/imu.h"
#include "drv/timebase.h"
#include "sys/failsafe.h"
#include "sys/log.h"

#define SEARCH_LOG_INTERVAL_MS 8  /* 探索の走行ログの間隔 [ms]（1000 行で 8 秒ぶん） */

/* 動きが戻ってから次の動きを頼まれるまでの時間を測る（探索の計算の時間） */
static bool s_waiting = false;          /* 走ったまま戻って、次の動きを待っているところか */
static uint32_t s_return_us = 0;        /* 戻った時刻 [µs] */
static uint32_t s_longest_wait_us = 0;  /* いちばん長かった待ち時間 [µs] */

/* 走ったまま戻るときに呼ぶ。戻った時刻を覚える */
static void mark_return(void)
{
  s_return_us = timebase_get_us();
  s_waiting = true;
}

/* 次の動きを頼まれたときに呼ぶ。戻ってからの時間が、いちばん長ければ覚える */
static void measure_wait(void)
{
  if (!s_waiting) {
    return;
  }
  uint32_t wait_us = timebase_get_us() - s_return_us;
  if (wait_us > s_longest_wait_us) {
    s_longest_wait_us = wait_us;
  }
  s_waiting = false;
}

/* 前壁補正の記録（探索を始めるたびに 0 に戻す） */
static int s_front_correction_count = 0;            /* 測った回数 */
static float s_front_correction_sum_mm = 0.0f;      /* 測った量の合計（平均を出すため） [mm] */
static float s_front_correction_min_mm = 0.0f;      /* いちばん小さかった量 [mm] */
static float s_front_correction_max_mm = 0.0f;      /* いちばん大きかった量 [mm] */

/* 前壁補正と壁切れを 1 回ごとに覚えておく数（それより多いときは、最初のこれだけを覚える） */
#define EVENT_LIST_MAX 40

/* 前壁補正の 1 回ごとの記録（2026-11-03 に足した。ずれがいつも同じか、走るほど増えるかを見るため） */
static float s_front_list_mm[EVENT_LIST_MAX];         /* 測った量 [mm] */
static float s_front_list_traveled_mm[EVENT_LIST_MAX];  /* そのときまでに走った距離 [mm]（探索を始めてから） */
static float s_search_start_mm = 0.0f;                 /* 探索を始めたときの、走った距離の合計（odometry） [mm] */
static float s_search_start_angle_deg = 0.0f;          /* 探索を始めたときの、ジャイロの角度 [deg]（区画の向きの基準） */
static run_front_detail_t s_front_details[EVENT_LIST_MAX];  /* 1 回ごとの、くわしい様子（run.h） */

/* 前壁合わせの記録（走り始めるたびに 0 に戻す。2026-12-16。run_front_align()） */
static int s_align_count = 0;                  /* 前壁合わせをした回数 */
static int s_align_timeout_count = 0;          /* そのうち、合わずに終わった回数（時間切れと、端で止まってあきらめたもの） */
static int s_align_limit_count = 0;            /* そのうち、動いてよい距離の端で止まって、あきらめた回数（2026-12-18） */
static uint32_t s_align_longest_ms = 0;        /* いちばん長くかかった時間 [ms] */
static float s_align_worst_distance_mm = 0.0f;  /* 終わったときの、前の壁との距離のずれのいちばん大きいもの [mm] */
static float s_align_worst_angle_mm = 0.0f;     /* 終わったときの、左前と右前の距離の差のずれのいちばん大きいもの [mm] */

/* 壁切れ（探索・最短走行）の 1 回ごとの記録（走り始めるたびに 0 に戻す。最初の EVENT_LIST_MAX 回まで） */
static int s_edge_count = 0;                       /* 見つけた回数 */
static float s_edge_error_mm[EVENT_LIST_MAX];      /* いちばん近い境目からのずれ [mm]（+ なら、思っているより手前にいる） */
static float s_edge_speed_mm_s[EVENT_LIST_MAX];    /* そのときの目標の速さ [mm/s] */
static float s_edge_traveled_mm[EVENT_LIST_MAX];   /* そのときまでに走った距離 [mm]（走り始めてから） */
static float s_edge_lag_mm[EVENT_LIST_MAX];        /* そのときの、目標の位置からの遅れ [mm]（制御の位置のずれ） */
static bool s_edge_is_left[EVENT_LIST_MAX];        /* 左のセンサで見つけたか */
static bool s_edge_is_pillar[EVENT_LIST_MAX];      /* 柱だけか（false なら壁の終わり） */
static bool s_edge_used[EVENT_LIST_MAX];           /* 位置を直すのに使えたか（範囲の外・スタート区画の出口なら false） */

/* 斜めから入るターン（斜め出 45°・135°、V90）の、曲がる側の柱を通りすぎてから曲がり始めるまでの距離の記録
 * （2026-12-18。ctrl/pillar_pass.c。走り始めるたびに 0 に戻す。最初の EVENT_LIST_MAX 回まで）。モード7 No.1 の Pillar pass の行に出す */
static int s_pass_count = 0;                         /* 記録した回数 */
static run_fast_turn_t s_pass_turn[EVENT_LIST_MAX];  /* どのターンか */
static bool s_pass_is_left[EVENT_LIST_MAX];          /* 左に曲がったか（見たのは曲がる側のセンサ） */
static bool s_pass_found[EVENT_LIST_MAX];            /* 走り始めてから、曲がる側で柱を通りすぎたのを 1 回でも見つけていたか */
static float s_pass_before_turn_mm[EVENT_LIST_MAX];  /* 柱を通りすぎてから、曲がり始めるまでに進んだ距離 [mm] */
static float s_pass_traveled_mm[EVENT_LIST_MAX];     /* 曲がり始めたときまでに走った距離 [mm]（走り始めてから） */
static float s_pass_speed_mm_s[EVENT_LIST_MAX];      /* そのときの目標の速さ [mm/s] */
static float s_pass_waited_mm[EVENT_LIST_MAX];       /* 柱に合わせて、前距離を変えた量 [mm]（+ なら長くした。変えなければ 0。run_pre_with_pillar()） */

/* 正面から入るターン（大回り 90°・180°、斜め入り 45°・135°）の、壁切れで前距離を直した記録
 * （2026-12-18。run_pre_with_edges()。走り始めるたびに 0 に戻す。最初の EVENT_LIST_MAX 回まで） */
static int s_pre_count = 0;                         /* 記録した回数 */
static run_fast_turn_t s_pre_turn[EVENT_LIST_MAX];  /* どのターンか */
static bool s_pre_is_left[EVENT_LIST_MAX];          /* 左に曲がったか */
static float s_pre_changed_mm[EVENT_LIST_MAX];      /* 前距離を変えた量 [mm]（+ なら長くした） */
static bool s_pre_front_found[EVENT_LIST_MAX];      /* 曲がる区画の前の境目の端を、曲がり始める前に使えたか */
static bool s_pre_waited[EVENT_LIST_MAX];           /* 端を待って、前距離を長くしたか */
static bool s_pre_wait_skipped[EVENT_LIST_MAX];     /* 目印を見つけないまま曲がり始めの位置に来たが、もう通りすぎていたので待たなかったか */
static run_landmark_t s_pre_landmark_left[EVENT_LIST_MAX];   /* 左で見た目印（地図で決めたもの） */
static run_landmark_t s_pre_landmark_right[EVENT_LIST_MAX];  /* 右で見た目印 */
static float s_pre_traveled_mm[EVENT_LIST_MAX];     /* 曲がり始めたときまでに走った距離 [mm]（走り始めてから） */
static float s_pre_speed_mm_s[EVENT_LIST_MAX];      /* そのときの目標の速さ [mm/s] */

/* 大回り 90°（最短走行）と探索のスラロームの後距離を、曲がる前の横のずれで変えた記録
 * （2026-12-21。fast_turn()・slalom()。走り始めるたびに 0 に戻す。最初の EVENT_LIST_MAX 回まで） */
static int s_post_side_count = 0;                        /* 記録した回数 */
static bool s_post_side_is_search[EVENT_LIST_MAX];       /* 探索のスラロームか（false なら最短走行の大回り 90°） */
static bool s_post_side_is_left[EVENT_LIST_MAX];         /* 左に曲がったか */
static bool s_post_side_measured[EVENT_LIST_MAX];        /* 直前の直進で、横のずれを測れたか */
static float s_post_side_offset_mm[EVENT_LIST_MAX];      /* 測った横のずれ [mm]（+ なら左へずれていた） */
static float s_post_side_changed_mm[EVENT_LIST_MAX];     /* 後距離を変えた量 [mm]（+ なら長くした。測れなければ 0） */
static float s_post_side_traveled_mm[EVENT_LIST_MAX];    /* そのターンを始めたとき（前距離の前）までに走った距離 [mm]（走り始めてから） */

/* 探索の 1 区画の直進で、前の壁を読み直して止まった記録
 * （2026-12-21。go_straight_one_cell()。走り始めるたびに 0 に戻す。最初の FRONT_RECHECK_LIST_MAX 回まで。モード7 No.1 で出す） */
#define FRONT_RECHECK_LIST_MAX 10
static int s_recheck_count = 0;                                  /* 止まった回数 */
static float s_recheck_traveled_mm[FRONT_RECHECK_LIST_MAX];      /* 止まると決めたときまでに走った距離 [mm]（走り始めてから） */
static float s_recheck_position_mm[FRONT_RECHECK_LIST_MAX];      /* そのとき、入口の辺から何 mm 進んでいたか（機体が本当にいる位置） */
static float s_recheck_front_mm[FRONT_RECHECK_LIST_MAX];         /* そのときの、前の壁までの距離 [mm] */
static float s_recheck_correction_mm[FRONT_RECHECK_LIST_MAX];    /* 止まる位置を直した量 [mm]（+ なら長く進んだ。上限をかける前） */

/* 前の壁を読み直すあいだの様子（front_recheck_*()） */
static int s_recheck_seen_in_row = 0;          /* 続けて前の壁が見えた回数 */
static float s_recheck_last_mm = 0.0f;         /* 最後に見たときの、走った距離（エンコーダ）[mm]（1mm ごとに見るため） */

/* 大回り 90°・探索のスラロームの後距離を変えるために、直前の直進の終わり近くで測る横のずれ（side_offset_sample() など） */
static float s_side_offset_sum_mm = 0.0f;      /* 測った横のずれの合計 [mm]（平均を出すため） */
static int s_side_offset_samples = 0;          /* 測った数 */
static float s_side_last_sample_mm = 0.0f;     /* 最後に測ったときの、走った距離（エンコーダ）[mm]（1mm ごとに測るため） */
static bool s_side_offset_ready = false;       /* 直前の直進で、横のずれを測れたか（次の大回り 90°・探索のスラロームで使う） */
static float s_side_offset_left_mm = 0.0f;     /* 測った横のずれの平均 [mm]（+ なら、区画のまん中より左にいる） */

/* いちばん長かった待ち時間 [µs] */
uint32_t run_get_longest_wait_us(void)
{
  return s_longest_wait_us;
}

/* 今の動きが終わるまで、休まずに待つ。フェイルセーフで止まったら、すぐに戻る。
 * 少しずつ休みながら待つと、そのあいだに機体が進んで次の動きの距離がずれるので、休まない
 * （trajectory_is_done() は割り込みが書き換える） */
static void wait_until_done(void)
{
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
  }
}

/* 区画の向き（探索を始めた向きから 90° ごと）に対する、今の機体の向きのずれ [deg]。
 * 探索を始めてから回った角度を 90° で割って、いちばん近い整数の 90° 倍を引く（-45〜+45° になる） */
static float yaw_from_grid_deg(void)
{
  float turned_deg = imu_get_angle_deg() - s_search_start_angle_deg;
  float quarter_count = roundf(turned_deg / 90.0f);  /* roundf は、いちばん近い整数にする（math.h） */
  return turned_deg - quarter_count * 90.0f;
}

/* 前壁補正を測ったときの様子を、count 回目として覚える */
static void record_front_detail(int count)
{
  s_front_details[count].front_left_mm = wall_ctrl_get_front_left_mm();
  s_front_details[count].front_right_mm = wall_ctrl_get_front_right_mm();
  s_front_details[count].side_left_mm = wall_ctrl_get_left_mm();
  s_front_details[count].side_right_mm = wall_ctrl_get_right_mm();
  s_front_details[count].overrun_mm = trajectory_get_overrun_mm();
  s_front_details[count].speed_mm_s = odometry_get_speed_mm_s();
  s_front_details[count].yaw_deg = yaw_from_grid_deg();
}

/* 前壁補正の量（上限をかける前の、測ったままの量）を記録する。平均・いちばん小さい・大きいをモード7 No.1 で出す */
static void record_front_correction(float measured_mm)
{
  if (s_front_correction_count == 0 || measured_mm < s_front_correction_min_mm) {
    s_front_correction_min_mm = measured_mm;
  }
  if (s_front_correction_count == 0 || measured_mm > s_front_correction_max_mm) {
    s_front_correction_max_mm = measured_mm;
  }
  s_front_correction_sum_mm = s_front_correction_sum_mm + measured_mm;
  if (s_front_correction_count < EVENT_LIST_MAX) {
    s_front_list_mm[s_front_correction_count] = measured_mm;
    s_front_list_traveled_mm[s_front_correction_count] = odometry_get_distance_mm() - s_search_start_mm;
    record_front_detail(s_front_correction_count);
  }
  s_front_correction_count = s_front_correction_count + 1;
}

/* 前壁補正に使う、前の壁までの距離 [mm]。左前と右前が FRONT_CORRECTION_SENSOR_GAP_MM より違うときは近いほう、
 * そうでなければ 2 つの平均（わけは config/run_params.h の FRONT_CORRECTION_SENSOR_GAP_MM） */
static float front_wall_distance_mm(void)
{
  float left_mm = wall_ctrl_get_front_left_mm();
  float right_mm = wall_ctrl_get_front_right_mm();
  float gap_mm = fabsf(left_mm - right_mm);  /* fabsf は、- を取った大きさ（math.h） */
  if (gap_mm < FRONT_CORRECTION_SENSOR_GAP_MM) {
    return (left_mm + right_mm) / 2.0f;
  }
  if (left_mm < right_mm) {
    return left_mm;
  }
  return right_mm;
}

/* 前壁補正の量 [mm] を決めて記録する（+ なら、壁が思ったより遠い＝まだ手前にいるので、そのぶん長く進む）。
 * 前に壁がないときは 0。FRONT_CORRECTION_ENABLE が 0 なら、記録だけして 0 を返す。
 * 記録するのは上限をかける前の量（2026-11-03 に変えた。上限で止めた値だと、本当はいくつずれていたかわからないため） */
static float front_correction_mm(void)
{
  if (!wall_ctrl_has_wall_front()) {
    return 0.0f;
  }
  /* 今いる位置は、入口の辺から、まだ頼んでいない分（trajectory_get_overrun_mm()）だけ進んだところ */
  float measured_mm = front_wall_distance_mm() + trajectory_get_overrun_mm() - FRONT_WALL_AT_ENTRY_MM;
  record_front_correction(measured_mm);

  float correction_mm = measured_mm;
  if (correction_mm > FRONT_CORRECTION_LIMIT_MM) {
    correction_mm = FRONT_CORRECTION_LIMIT_MM;
  }
  if (correction_mm < -FRONT_CORRECTION_LIMIT_MM) {
    correction_mm = -FRONT_CORRECTION_LIMIT_MM;
  }

  if (FRONT_CORRECTION_ENABLE == 0) {
    return 0.0f;
  }
  return correction_mm;
}

/* 前壁補正を測った回数・平均・いちばん小さかった量・いちばん大きかった量 [mm]（モード7 No.1 で出す） */
int run_get_front_correction_count(void)
{
  return s_front_correction_count;
}

float run_get_front_correction_average_mm(void)
{
  if (s_front_correction_count == 0) {
    return 0.0f;
  }
  return s_front_correction_sum_mm / s_front_correction_count;
}

float run_get_front_correction_min_mm(void)
{
  return s_front_correction_min_mm;
}

float run_get_front_correction_max_mm(void)
{
  return s_front_correction_max_mm;
}

/* 1 回ごとの記録の数（EVENT_LIST_MAX より多くは覚えない） */
static int list_count(int count)
{
  if (count > EVENT_LIST_MAX) {
    return EVENT_LIST_MAX;
  }
  return count;
}

/* 前壁補正の 1 回ごとの記録：覚えている数と、index 番目の量・そのときまでに走った距離 [mm]（モード7 No.1 で出す） */
int run_get_front_correction_list_count(void)
{
  return list_count(s_front_correction_count);
}

float run_get_front_correction_list_mm(int index)
{
  return s_front_list_mm[index];
}

float run_get_front_correction_list_traveled_mm(int index)
{
  return s_front_list_traveled_mm[index];
}

/* 前壁補正を測ったときの、くわしい様子（index 番目。index は 0 から run_get_front_correction_list_count() − 1 まで） */
run_front_detail_t run_get_front_correction_detail(int index)
{
  return s_front_details[index];
}

/* 前壁合わせの記録を 0 に戻す */
void run_clear_align_record(void)
{
  s_align_count = 0;
  s_align_timeout_count = 0;
  s_align_limit_count = 0;
  s_align_longest_ms = 0;
  s_align_worst_distance_mm = 0.0f;
  s_align_worst_angle_mm = 0.0f;
}

/* 前壁合わせの記録（モード7 No.1 で出す） */
int run_get_align_count(void)
{
  return s_align_count;
}

int run_get_align_timeout_count(void)
{
  return s_align_timeout_count;
}

int run_get_align_limit_count(void)
{
  return s_align_limit_count;
}

uint32_t run_get_align_longest_ms(void)
{
  return s_align_longest_ms;
}

float run_get_align_worst_distance_mm(void)
{
  return s_align_worst_distance_mm;
}

float run_get_align_worst_angle_mm(void)
{
  return s_align_worst_angle_mm;
}

/* 壁切れの 1 回ごとの記録（モード7 No.1 で出す）：覚えている数と、index 番目のずれ・速さ・走った距離・遅れ・左か・柱か・使えたか */
int run_get_edge_count(void)
{
  return list_count(s_edge_count);
}

float run_get_edge_error_mm(int index)
{
  return s_edge_error_mm[index];
}

float run_get_edge_speed_mm_s(int index)
{
  return s_edge_speed_mm_s[index];
}

float run_get_edge_traveled_mm(int index)
{
  return s_edge_traveled_mm[index];
}

float run_get_edge_lag_mm(int index)
{
  return s_edge_lag_mm[index];
}

bool run_get_edge_is_left(int index)
{
  return s_edge_is_left[index];
}

bool run_get_edge_is_pillar(int index)
{
  return s_edge_is_pillar[index];
}

bool run_get_edge_used(int index)
{
  return s_edge_used[index];
}

/* 斜めから入るターンの、柱を通りすぎてから曲がり始めるまでの記録（モード7 No.1 で出す）：覚えている数と、index 番目の
 * ターン・左か・見つけていたか・距離・走った距離・速さ */
int run_get_pass_count(void)
{
  return list_count(s_pass_count);
}

run_fast_turn_t run_get_pass_turn(int index)
{
  return s_pass_turn[index];
}

bool run_get_pass_is_left(int index)
{
  return s_pass_is_left[index];
}

bool run_get_pass_found(int index)
{
  return s_pass_found[index];
}

float run_get_pass_before_turn_mm(int index)
{
  return s_pass_before_turn_mm[index];
}

float run_get_pass_traveled_mm(int index)
{
  return s_pass_traveled_mm[index];
}

float run_get_pass_speed_mm_s(int index)
{
  return s_pass_speed_mm_s[index];
}

float run_get_pass_waited_mm(int index)
{
  return s_pass_waited_mm[index];
}

/* 正面から入るターンの、壁切れで前距離を直した記録（モード7 No.1 で出す）：覚えている数と、index 番目の
 * ターン・左か・変えた量・前の境目の端を使えたか・待ったか・走った距離・速さ */
int run_get_pre_count(void)
{
  return list_count(s_pre_count);
}

run_fast_turn_t run_get_pre_turn(int index)
{
  return s_pre_turn[index];
}

bool run_get_pre_is_left(int index)
{
  return s_pre_is_left[index];
}

float run_get_pre_changed_mm(int index)
{
  return s_pre_changed_mm[index];
}

bool run_get_pre_front_found(int index)
{
  return s_pre_front_found[index];
}

bool run_get_pre_wait_skipped(int index)
{
  return s_pre_wait_skipped[index];
}

run_landmark_t run_get_pre_landmark_left(int index)
{
  return s_pre_landmark_left[index];
}

run_landmark_t run_get_pre_landmark_right(int index)
{
  return s_pre_landmark_right[index];
}

bool run_get_pre_waited(int index)
{
  return s_pre_waited[index];
}

float run_get_pre_traveled_mm(int index)
{
  return s_pre_traveled_mm[index];
}

float run_get_pre_speed_mm_s(int index)
{
  return s_pre_speed_mm_s[index];
}

/* 大回り 90° の後距離を、曲がる前の横のずれで変えた記録（モード7 No.1 で出す）：覚えている数と、index 番目の
 * 左か・測れたか・横のずれ・変えた量・走った距離 */
int run_get_post_side_count(void)
{
  return list_count(s_post_side_count);
}

/* 探索で、前の壁を読み直して止まった記録（run.h） */
int run_get_front_recheck_count(void)
{
  return s_recheck_count;
}

int run_get_front_recheck_list_count(void)
{
  if (s_recheck_count > FRONT_RECHECK_LIST_MAX) {
    return FRONT_RECHECK_LIST_MAX;
  }
  return s_recheck_count;
}

float run_get_front_recheck_traveled_mm(int index)
{
  return s_recheck_traveled_mm[index];
}

float run_get_front_recheck_position_mm(int index)
{
  return s_recheck_position_mm[index];
}

float run_get_front_recheck_front_mm(int index)
{
  return s_recheck_front_mm[index];
}

float run_get_front_recheck_correction_mm(int index)
{
  return s_recheck_correction_mm[index];
}

bool run_get_post_side_is_search(int index)
{
  return s_post_side_is_search[index];
}

bool run_get_post_side_is_left(int index)
{
  return s_post_side_is_left[index];
}

bool run_get_post_side_measured(int index)
{
  return s_post_side_measured[index];
}

float run_get_post_side_offset_mm(int index)
{
  return s_post_side_offset_mm[index];
}

float run_get_post_side_changed_mm(int index)
{
  return s_post_side_changed_mm[index];
}

float run_get_post_side_traveled_mm(int index)
{
  return s_post_side_traveled_mm[index];
}

/* is_left 側（左なら true）で、いちばん新しく柱を通りすぎた位置（走った距離） [mm]。
 * 記録は割り込みが書くので、読んでいるあいだに書き換わっていないかを、数を読み直して確かめる
 * （書き換わっていたら、もう一度読む。ctrl/pillar_pass.c の先頭のコメント） */
static float latest_pillar_pass_mm(bool is_left)
{
  int count = pillar_pass_get_count(is_left);
  float pass_mm = pillar_pass_get_distance_mm(is_left);
  while (pillar_pass_get_count(is_left) != count) {
    count = pillar_pass_get_count(is_left);
    pass_mm = pillar_pass_get_distance_mm(is_left);
  }
  return pass_mm;
}

/* is_left 側で、いちばん新しく柱を通りすぎてから、今までに進んだ距離 [mm]。走り始めてから 1 回も見つけていなければ、とても大きい値 */
static float distance_since_pillar_mm(bool is_left)
{
  if (pillar_pass_get_count(is_left) == 0) {
    return 100000.0f;
  }
  return odometry_get_distance_mm() - latest_pillar_pass_mm(is_left);
}

/* 斜めから入るターン turn（左なら is_left が true）を曲がり始めるときに呼ぶ。曲がる側の柱を、いちばん新しく通りすぎた位置から、
 * 今までに進んだ距離と、柱に合わせて前距離を変えた量 waited_mm（+ なら長くした）を記録する（最初の EVENT_LIST_MAX 回まで。ctrl/pillar_pass.c） */
static void record_pillar_pass(run_fast_turn_t turn, bool is_left, float waited_mm)
{
  if (s_pass_count >= EVENT_LIST_MAX) {
    s_pass_count = s_pass_count + 1;
    return;
  }
  float now_mm = odometry_get_distance_mm();
  s_pass_turn[s_pass_count] = turn;
  s_pass_is_left[s_pass_count] = is_left;
  s_pass_found[s_pass_count] = pillar_pass_get_count(is_left) > 0;
  s_pass_before_turn_mm[s_pass_count] = now_mm - latest_pillar_pass_mm(is_left);
  s_pass_traveled_mm[s_pass_count] = now_mm - s_search_start_mm;
  s_pass_speed_mm_s[s_pass_count] = trajectory_get_speed_mm_s();
  s_pass_waited_mm[s_pass_count] = waited_mm;
  s_pass_count = s_pass_count + 1;
}

/* 斜めから入るターンの前距離を、柱に合わせるか（最短走行では true。ターンの調整では、広いところで柱がないので false。
 * run_fast_start()・run_fast_start_open_area()） */
static bool s_pillar_wait = false;

/* 大回り・斜めのターンで使う、ターンの値の組（1〜3 のどれか。config/turn_params.h の「■ ターンの組」）。
 * run_fast_set_turn_set() で変える。はじめは組 1 */
static int s_turn_set = 1;

/* 斜めから入るターン（左に曲がるなら is_left が true）の、柱を通りすぎてから曲がり始めるまでの目標の、前距離からのずれ [mm]
 * （config/run_params.h の PILLAR_OFFSET_LEFT_MM・_RIGHT_MM。目標 ＝ 前距離 ＋ このずれ）。
 * 斜めから入るターンは、どれも壁の辺のまん中から始まるので、柱を通りすぎる位置は、どのターンでも同じ（左右で 1 つずつ。2026-12-25） */
static float pillar_offset_mm(bool is_left)
{
  if (is_left) {
    return PILLAR_OFFSET_LEFT_MM;
  }
  return PILLAR_OFFSET_RIGHT_MM;
}

/* 斜めから入るターン（斜め出 45°・135°、V90）の前距離 pre_mm を、速さ speed_mm_s で、曲がる側（左なら is_left が true）の柱に合わせて走る
 * （config/run_params.h の「斜めから入るターンの、曲がる側の柱に合わせる」）。
 * 柱を通りすぎてから、目標の距離（前距離 pre_mm ＋ pillar_offset_mm()）で終わるように、前距離を長くも短くもする。
 * 前距離を変えた量 [mm] を返す（+ なら長くした）。
 *
 * 流れ：
 *   1. 前距離の直進を始める。そのとき、決めた前距離で終わる位置（エンコーダの走った距離）を覚えておく
 *   2. 走っているあいだ、曲がる側で、柱を通りすぎてから PILLAR_RECENT_MM より進んでいないか（＝曲がる柱を通りすぎたか）を見る。
 *      前のターンの後距離のあいだに、もう通りすぎていることもある（曲がっているあいだは、ctrl/pillar_pass.c が柱を見ない）
 *   3. 通りすぎていたら、終わりたい位置（通りすぎた位置 ＋ 目標）と、決めた前距離で終わる位置の差だけ、直進の長さを変える
 *      （短くするのは PILLAR_SHORTEN_MAX_MM、長くするのは PILLAR_WAIT_MAX_MM まで）。1 回だけ
 *   4. 通りすぎないまま、決めた前距離の終わりに来たら、PILLAR_WAIT_MAX_MM だけ長くして待つ（その中で通りすぎたら 3 をする） */
static float run_pre_with_pillar(float pre_mm, float speed_mm_s, bool is_left)
{
  /* 目標は、決めた前距離にずれを足したもの（モード3 で前距離を合わせると、目標も同じだけ動く。config/run_params.h） */
  float target_mm = pre_mm + pillar_offset_mm(is_left);
  /* 1. 直進は「前の動きが終わってから進んでしまった分」を引いて始まるので、エンコーダで数えた終わりの位置は、
   *    今の位置 ＋ 前距離 − 進んでしまった分 */
  float planned_goal_mm = pre_mm - trajectory_get_overrun_mm();  /* 直進の長さ（直進の中で数えた距離） */
  float planned_end_mm = odometry_get_distance_mm() + planned_goal_mm;
  float added_mm = 0.0f;   /* 直進の長さを、ここまでに変えた量 */
  bool adjusted = false;   /* 3 をしたか */
  bool extended = false;   /* 4 をしたか */
  trajectory_start_straight(pre_mm, speed_mm_s, speed_mm_s, SEARCH_ACCEL_MM_S2);
  /* 着くまで、休まずに柱を見る（休まずに待つ理由は wait_until_done() と同じ） */
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
    if (adjusted) {
      continue;  /* もう合わせた。あとは着くのを待つ */
    }
    /* 2・3. 曲がる柱を通りすぎたか */
    if (distance_since_pillar_mm(is_left) < PILLAR_RECENT_MM) {
      adjusted = true;
      float change_mm = latest_pillar_pass_mm(is_left) + target_mm - planned_end_mm;  /* 決めた前距離から変えたい量 */
      if (change_mm < -PILLAR_SHORTEN_MAX_MM) {
        change_mm = -PILLAR_SHORTEN_MAX_MM;
      }
      if (change_mm > PILLAR_WAIT_MAX_MM) {
        change_mm = PILLAR_WAIT_MAX_MM;
      }
      /* 今までに変えた量（4 で長くした分）を差し引いて、変えたい量にする。trajectory_add_distance() は、本当に変えた量を返す
       * （もう過ぎていたら、すぐ終わる長さまでしか短くできない） */
      added_mm = added_mm + trajectory_add_distance(change_mm - added_mm);
      continue;
    }
    /* 4. 通りすぎないまま、終わりの 1mm 手前まで来たら、長くして待つ */
    float remaining_mm = planned_goal_mm + added_mm - trajectory_get_distance_mm();
    if (!extended && remaining_mm < 1.0f) {
      extended = true;
      added_mm = added_mm + trajectory_add_distance(PILLAR_WAIT_MAX_MM);
    }
  }
  return added_mm;
}

/* 機体が本当にいる位置 [mm]：目標の位置 target_mm から、制御の位置のずれ（目標より遅れている分）を引く（先頭のコメント） */
static float actual_position_mm(float target_mm)
{
  return target_mm - control_get_position_error_mm();
}

/* 壁切れを 1 回記録する（最初の EVENT_LIST_MAX 回まで） */
static void record_edge(float error_mm, bool is_left, bool is_pillar, bool used)
{
  if (s_edge_count >= EVENT_LIST_MAX) {
    s_edge_count = s_edge_count + 1;
    return;
  }
  s_edge_error_mm[s_edge_count] = error_mm;
  s_edge_speed_mm_s[s_edge_count] = trajectory_get_speed_mm_s();
  s_edge_traveled_mm[s_edge_count] = odometry_get_distance_mm() - s_search_start_mm;
  s_edge_lag_mm[s_edge_count] = control_get_position_error_mm();
  s_edge_is_left[s_edge_count] = is_left;
  s_edge_is_pillar[s_edge_count] = is_pillar;
  s_edge_used[s_edge_count] = used;
  s_edge_count = s_edge_count + 1;
}

/* ---- 直進のあいだに、新しい端を見つけたかを見る（ctrl/side_edge.c の記録を読む） ----
 * 直進を始めるときに watch_edges_start() を呼び、そのあと new_edge_found() で左右を見る。
 * 道の上の位置（うしろの区画の境目から [mm]）＝ s_watch_origin_mm ＋ 走った距離（エンコーダ）。
 * 機体が本当にいる位置で数えるので、始めたときの目標の位置から、制御の位置のずれ（遅れ）を引いておく */
static int s_watch_seen_left = 0;        /* 直進を始めてから読んだ、左の端の数 */
static int s_watch_seen_right = 0;       /* 同じく、右 */
static float s_watch_origin_mm = 0.0f;   /* 道の上の位置 ＝ これ ＋ 走った距離 */
static float s_found_boundary_mm = 0.0f; /* new_edge_found() で見つけた端から求めた、境目の道の上の位置 [mm] */
static int s_last_used_cell = -1;        /* この直進で最後に使った境目が、何番目の境目か（道の上の位置 ÷ 90。まだなければ −1） */
static bool s_last_used_is_left = false; /* その端が、左のセンサか */
static bool s_found_is_pillar = false;   /* new_edge_found() で見つけた端が、柱だけか */
static float s_last_edge_changed_mm = 0.0f;  /* use_found_edge() で、直進の長さを本当に変えた量 [mm]（変えなければ 0） */
static float s_edge_unapplied_mm = 0.0f;     /* いちばん新しく使った端で、直したかったのに直しきれなかった量 [mm]
                                                （直進の終わり近くで見つけたとき。次のターンの前距離で直す。run_pre_with_edges()） */
static bool s_watch_skip_start_cell = false; /* 今の見張りで、スタート区画の出口の境目を使わないか */
static float s_found_edge_mm = 0.0f;         /* new_edge_found() で見つけた端そのものの、走った距離（エンコーダ） [mm] */
static int32_t s_found_peak_value = 0;       /* new_edge_found() で見つけた端の、山の高さ */
static float s_turn_end_mm = -100000.0f;     /* いちばん新しいターン（スラローム）が終わったときの、走った距離（エンコーダ） [mm] */
static float s_found_wall_end_boundary_mm = 0.0f;  /* new_edge_found() で見つけた端を、壁の終わりとみなしたときの境目の、走った距離 [mm]
                                                      （地図で壁の終わりとわかっているとき。new_landmark_found()） */
static float s_found_pillar_boundary_mm = 0.0f;    /* 同じ端を、柱だけとみなしたときの境目（柱だけの下がり始めを見落としたときの代わり） */
static int s_watch_seen_drop_left = 0;       /* 見張りを始めてから読んだ、左の「急に下がり始めたところ」の数（ctrl/side_edge.c） */
static int s_watch_seen_drop_right = 0;      /* 同じく、右 */

/* 直進を始めるときに呼ぶ。start_mm は、直進を始める目標の位置（うしろの区画の境目から [mm]） */
static void watch_edges_start(float start_mm)
{
  s_watch_seen_left = side_edge_get_count(true);
  s_watch_seen_right = side_edge_get_count(false);
  s_watch_seen_drop_left = side_edge_get_drop_count(true);
  s_watch_seen_drop_right = side_edge_get_drop_count(false);
  s_watch_origin_mm = actual_position_mm(start_mm) - odometry_get_distance_mm();
  s_last_used_cell = -1;
  s_edge_unapplied_mm = 0.0f;
}

/* is_left 側（左なら true）に、新しい端があれば、その端から求めた境目の道の上の位置を s_found_boundary_mm に、
 * 柱だけかを s_found_is_pillar に入れて true を返す。なければ false */
static bool new_edge_found(bool is_left)
{
  int seen = s_watch_seen_right;
  if (is_left) {
    seen = s_watch_seen_left;
  }
  int count = side_edge_get_count(is_left);
  if (count == seen) {
    return false;
  }
  /* 端の記録は割り込みが書くので、読んでいるあいだに次の端で書き換わっていないかを、数を読み直して確かめる
   * （書き換わっていたら、もう一度読む。ctrl/side_edge.c の先頭のコメント） */
  float boundary_mm = side_edge_get_boundary_mm(is_left);
  float wall_end_boundary_mm = side_edge_get_wall_end_boundary_mm(is_left);
  float pillar_boundary_mm = side_edge_get_pillar_boundary_mm(is_left);
  bool is_pillar = side_edge_is_pillar(is_left);
  float edge_mm = side_edge_get_distance_mm(is_left);
  int32_t peak_value = side_edge_get_peak_value(is_left);
  while (side_edge_get_count(is_left) != count) {
    count = side_edge_get_count(is_left);
    boundary_mm = side_edge_get_boundary_mm(is_left);
    wall_end_boundary_mm = side_edge_get_wall_end_boundary_mm(is_left);
    pillar_boundary_mm = side_edge_get_pillar_boundary_mm(is_left);
    is_pillar = side_edge_is_pillar(is_left);
    edge_mm = side_edge_get_distance_mm(is_left);
    peak_value = side_edge_get_peak_value(is_left);
  }
  if (is_left) {
    s_watch_seen_left = count;
  } else {
    s_watch_seen_right = count;
  }
  s_found_boundary_mm = s_watch_origin_mm + boundary_mm;
  s_found_wall_end_boundary_mm = s_watch_origin_mm + wall_end_boundary_mm;
  s_found_pillar_boundary_mm = s_watch_origin_mm + pillar_boundary_mm;
  s_found_is_pillar = is_pillar;
  s_found_edge_mm = edge_mm;
  s_found_peak_value = peak_value;
  return true;
}

/* is_left 側に、新しい「急に下がり始めたところ」（ctrl/side_edge.c）があれば、それを柱だけの下がり始めとみなして、
 * 境目の道の上の位置を s_found_boundary_mm に入れ、s_found_* を new_edge_found() と同じように入れて true を返す。なければ false。
 * 正面から入るターンの前距離で、地図で柱だけとわかっている側だけで使う（new_landmark_found()） */
static bool new_drop_found(bool is_left)
{
  int seen = s_watch_seen_drop_right;
  if (is_left) {
    seen = s_watch_seen_drop_left;
  }
  int count = side_edge_get_drop_count(is_left);
  if (count == seen) {
    return false;
  }
  /* new_edge_found() と同じく、読んでいるあいだに書き換わっていないかを、数を読み直して確かめる */
  float boundary_mm = side_edge_get_drop_boundary_mm(is_left);
  float drop_mm = side_edge_get_drop_distance_mm(is_left);
  while (side_edge_get_drop_count(is_left) != count) {
    count = side_edge_get_drop_count(is_left);
    boundary_mm = side_edge_get_drop_boundary_mm(is_left);
    drop_mm = side_edge_get_drop_distance_mm(is_left);
  }
  if (is_left) {
    s_watch_seen_drop_left = count;
  } else {
    s_watch_seen_drop_right = count;
  }
  s_found_boundary_mm = s_watch_origin_mm + boundary_mm;
  s_found_is_pillar = true;
  s_found_edge_mm = drop_mm;
  s_found_peak_value = 0;  /* 柱だけなので、ターンのすぐあとかどうかだけで決まる（edge_untrusted_after_turn()） */
  return true;
}

/* 地図で決めた目印 landmark の側 is_left に、新しい目印があれば、s_found_* に入れて true を返す（なければ false）。
 *   壁の終わり：山の半分の端（new_edge_found()）を、柱だけか壁の終わりかの見分けを使わずに、壁の終わりとみなす
 *   柱だけ    ：急に下がり始めたところ（new_drop_found()）。山の半分の端より、左 8mm・右 5mm ほど早く見つかる。
 *              ただし、曲がる区画の前の境目の目印をまだ使えていなければ（front_found が false）、山の半分の端も、
 *              柱だけとみなして使う（下がり始めを見落としたときの代わり。区画のまん中から +11mm くらいで来る）。
 *              使えたあとは、山の半分の端は見ない（同じ柱で 2 回直さないように）
 *   目印なし  ：見ない（false） */
static bool new_landmark_found(bool is_left, run_landmark_t landmark, bool front_found)
{
  if (landmark == RUN_LANDMARK_WALL_END) {
    if (!new_edge_found(is_left)) {
      return false;
    }
    s_found_boundary_mm = s_found_wall_end_boundary_mm;
    s_found_is_pillar = false;
    return true;
  }
  if (landmark == RUN_LANDMARK_PILLAR) {
    if (new_drop_found(is_left)) {
      return true;
    }
    if (!front_found && new_edge_found(is_left)) {
      s_found_boundary_mm = s_found_pillar_boundary_mm;
      s_found_is_pillar = true;
      return true;
    }
  }
  return false;
}

/* 境目の道の上の位置 boundary_mm の、いちばん近い区画の境目（90mm ごと）からのずれ [mm]（+ なら、思っているより手前にいる） */
static float boundary_error_mm(float boundary_mm)
{
  float cell_index = roundf(boundary_mm / CELL_MM);  /* roundf は、いちばん近い整数にする（math.h） */
  return boundary_mm - cell_index * CELL_MM;
}

/* 見つけた端（s_found_*）を、壁切れとして使う。ずれが範囲の中なら記録して、enable が 1 なら今の直進の残りを直す。
 * skip_start_cell が true なら、スタート区画の出口の境目（道の上の 90mm）は使わない（先頭のコメント）。使ったら true */
static bool use_found_edge(bool is_left, int enable, bool skip_start_cell)
{
  s_last_edge_changed_mm = 0.0f;
  float error_mm = boundary_error_mm(s_found_boundary_mm);
  int cell = (int)roundf(s_found_boundary_mm / CELL_MM);  /* 何番目の境目か（整数にする） */
  bool used = true;
  if (error_mm > WALL_EDGE_WINDOW_MM || error_mm < -WALL_EDGE_WINDOW_MM) {
    used = false;  /* 離れすぎている：読み違いとして使わない */
  }
  if (skip_start_cell && cell <= 1) {
    used = false;  /* スタート区画の出口の境目 */
  }
  record_edge(error_mm, is_left, s_found_is_pillar, used);
  if (!used || enable != 1) {
    return used;
  }
  /* 同じ境目を、反対側のセンサでもう見つけて直していたら、2 つ目はずれの半分だけ直す（2 つの平均にする。先頭のコメント） */
  float correction_mm = error_mm;
  if (cell == s_last_used_cell && is_left != s_last_used_is_left) {
    correction_mm = error_mm / 2.0f;
  }
  float changed_mm = trajectory_add_distance(correction_mm);
  /* 本当に直したぶんだけ、思っている位置もずらす。直進の終わり近くでは、残りの距離より多くは短くできない
   * （trajectory_add_distance() が切り捨てる）。そのときに頼んだ量の全部をずらすと、直しきれなかったずれが
   * 次の壁切れで見えなくなるため（2026-12-13 の見直し。logs/20261122-114636_result.txt の edge 3 は、直進の終わりで
   * 減速している途中に −13.2mm を頼んでいた。そのときの残りの距離は、速さから計算すると数 mm しかなかった） */
  s_watch_origin_mm = s_watch_origin_mm - changed_mm;
  s_last_used_cell = cell;
  s_last_used_is_left = is_left;
  s_last_edge_changed_mm = changed_mm;
  /* 直しきれなかった量を覚えておき、次のターンの前距離で直す（run_pre_with_edges()）。あとの端を使ったら、
   * その端で上書きする（あとの端は、直したあとの位置で比べるので、直しきれなかった分も含んで見える） */
  s_edge_unapplied_mm = correction_mm - changed_mm;
  return used;
}

/* 見つけた端（new_edge_found() のあと）が、ターン（スラローム）が終わってすぐの、信用できない端なら true
 * （config/run_params.h の TURN_EDGE_SKIP_AFTER_TURN_MM）。最短走行の縦横の直進（run_fast_straight()）と、
 * 正面から入るターンの前距離（use_landmark_in_pre()）の両方で使う。
 * 曲がっているあいだは、壁切れの計算（ctrl/side_edge.c）が値を捨てるので、曲がっているあいだから下がり始めていた値は、
 * 下がっている途中を山とみなしてしまい、端の位置がずれる（12-18 の最短走行で、−12〜−17mm の端が出ていた）。
 * ただし、壁の終わりで、山が TURN_EDGE_AFTER_TURN_PEAK_* 以上なら、下がり始める前から見ているので、信用する（false） */
static bool edge_untrusted_after_turn(bool is_left)
{
  int32_t trust_peak = TURN_EDGE_AFTER_TURN_PEAK_RIGHT;
  if (is_left) {
    trust_peak = TURN_EDGE_AFTER_TURN_PEAK_LEFT;
  }
  bool just_after_turn = s_found_edge_mm < s_turn_end_mm + TURN_EDGE_SKIP_AFTER_TURN_MM;
  bool peak_seen = !s_found_is_pillar && s_found_peak_value >= trust_peak;
  if (just_after_turn && !peak_seen) {
    return true;
  }
  return false;
}

/* ---- 大回り 90°・探索のスラロームの後距離を、曲がる前の横のずれで変える（config/run_params.h の TURN_POST_SIDE_*。2026-12-21） ----
 * 最短走行：縦横の直進（run_fast_straight()）の終わり近くで、横のずれを 1mm ごとに測って平均しておき、
 *           すぐあとの大回り 90°（fast_turn()）で、そのずれの分だけ後距離を長くする・短くする。
 *           直進とターンのあいだに別の動き（小回り）が入ったら、測った値は使わない。
 * 探索    ：1 区画の直進（go_straight_one_cell()）のまん中より手前で測っておき、すぐあとのスラローム（slalom()）で同じようにする。
 *           直進とスラロームのあいだに別の動き（まん中からの発進、既知区間加速）が入ったら、測った値は使わない（go_straight()）。
 * 測った値を入れておく変数は、ファイルの上のほう（s_side_offset_*）にある */

/* 横のずれの測り直しを始める（直進を始めるとき）。前に測った値は捨てる */
static void side_offset_start(void)
{
  s_side_offset_sum_mm = 0.0f;
  s_side_offset_samples = 0;
  s_side_last_sample_mm = -100000.0f;  /* まだ測っていない */
  s_side_offset_ready = false;
}

/* 直進のあいだ、休まずに呼ぶ。機体が直進の終わりの from_mm 手前から to_mm 手前までにいれば、
 * 1mm 進むごとに 1 回、横のずれを測って足しておく（from_mm・to_mm は、最短走行と探索で違う。config/run_params.h）。
 * 左右の壁のうち使えるもの（壁に沿って走る補正と同じ判定）で測る。両方使えれば 2 つの平均、どちらもなければ測らない */
static void side_offset_sample(float from_mm, float to_mm)
{
  /* 機体が本当にいる位置から、直進の終わりまでの距離。目標の位置からの残りに、制御の位置のずれ（遅れ）を足す
   * （速いときは、機体が目標より 10mm 以上遅れてついていく。2026-12-21 の大会のログで 12〜19mm） */
  float remaining_mm = trajectory_get_remaining_mm() + control_get_position_error_mm();
  if (remaining_mm > from_mm || remaining_mm < to_mm) {
    return;  /* 測るところではない */
  }
  float now_mm = odometry_get_distance_mm();
  if (now_mm < s_side_last_sample_mm + 1.0f) {
    return;  /* 前に測ってから、まだ 1mm 進んでいない */
  }
  s_side_last_sample_mm = now_mm;

  bool left_ok = wall_ctrl_can_use_left_wall();
  bool right_ok = wall_ctrl_can_use_right_wall();
  float left_closer_mm = wall_ctrl_get_left_closer_mm();    /* 左の壁に何 mm 近いか */
  float right_closer_mm = wall_ctrl_get_right_closer_mm();  /* 右の壁に何 mm 近いか */
  float offset_left_mm = 0.0f;  /* 区画のまん中より、左へ何 mm ずれているか */
  if (left_ok && right_ok) {
    /* 左に 2mm 近く、右から 2mm 遠ければ、左へ 2mm ずれている（2 つの平均） */
    offset_left_mm = (left_closer_mm - right_closer_mm) / 2.0f;
  } else if (left_ok) {
    offset_left_mm = left_closer_mm;
  } else if (right_ok) {
    offset_left_mm = -right_closer_mm;  /* 右の壁に近ければ、右へずれている（左へは −） */
  } else {
    return;  /* 使える壁がない */
  }
  s_side_offset_sum_mm = s_side_offset_sum_mm + offset_left_mm;
  s_side_offset_samples = s_side_offset_samples + 1;
}

/* 直進が終わったときに呼ぶ。十分な数を測れていれば、平均を次の大回り 90°・スラロームに渡す */
static void side_offset_finish(void)
{
  if (s_side_offset_samples < TURN_POST_SIDE_MIN_SAMPLES) {
    s_side_offset_ready = false;
    return;
  }
  s_side_offset_left_mm = s_side_offset_sum_mm / s_side_offset_samples;
  s_side_offset_ready = true;
}

/* 大回り 90°・スラロームの後距離を変える量 [mm]（+ なら長くする）。曲がる前の横のずれ offset_left_mm（+ なら左にいた）から決める。
 * 左に曲がるときは、右（外側）にいたほど曲がり終わりが手前になるので長くし、左（内側）にいたら短くする。
 * 右に曲がるときは逆。±TURN_POST_SIDE_LIMIT_MM まで */
static float side_post_change_mm(bool is_left, float offset_left_mm)
{
  float change_mm = offset_left_mm;  /* 右に曲がるとき：左（外側）にいた分だけ長くする */
  if (is_left) {
    change_mm = -offset_left_mm;     /* 左に曲がるとき：右（外側）にいた分だけ長くする */
  }
  if (change_mm > TURN_POST_SIDE_LIMIT_MM) {
    change_mm = TURN_POST_SIDE_LIMIT_MM;
  }
  if (change_mm < -TURN_POST_SIDE_LIMIT_MM) {
    change_mm = -TURN_POST_SIDE_LIMIT_MM;
  }
  return change_mm;
}

/* 大回り 90°・スラロームで、後距離を横のずれで変えた様子を記録する（最初の EVENT_LIST_MAX 回まで。モード7 No.1 で出す）。
 * is_search は、探索のスラロームなら true */
static void record_post_side(bool is_search, bool is_left, bool measured, float offset_left_mm, float changed_mm)
{
  if (s_post_side_count >= EVENT_LIST_MAX) {
    s_post_side_count = s_post_side_count + 1;
    return;
  }
  s_post_side_is_search[s_post_side_count] = is_search;
  s_post_side_is_left[s_post_side_count] = is_left;
  s_post_side_measured[s_post_side_count] = measured;
  s_post_side_offset_mm[s_post_side_count] = offset_left_mm;
  s_post_side_changed_mm[s_post_side_count] = changed_mm;
  s_post_side_traveled_mm[s_post_side_count] = odometry_get_distance_mm() - s_search_start_mm;
  s_post_side_count = s_post_side_count + 1;
}

/* ---- 探索の 1 区画の直進で、前の壁を読み直す（config/run_params.h の FRONT_RECHECK_*。2026-12-21） ---- */

/* 1 区画の直進で、機体が本当にいる位置が、区画の入口の辺から何 mm 先か。
 * 直進の長さは CELL_MM（入口から次の入口まで）なので、目標の位置は「CELL_MM − 残り」。
 * 機体は目標より、制御の位置のずれ（遅れ）の分だけ後ろにいる */
static float position_in_cell_mm(void)
{
  float target_mm = CELL_MM - trajectory_get_remaining_mm();
  return target_mm - control_get_position_error_mm();
}

/* 前の壁の読み直しを始める（1 区画の直進を始めるとき） */
static void front_recheck_start(void)
{
  s_recheck_seen_in_row = 0;
  s_recheck_last_mm = -100000.0f;  /* まだ見ていない */
}

/* 1 区画の直進のあいだ、休まずに呼ぶ。入口の辺から FRONT_RECHECK_FROM_MM〜FRONT_RECHECK_TO_MM 進んだところにいれば、
 * 1mm 進むごとに 1 回、前の壁を見る。FRONT_RECHECK_COUNT 回続けて見えたら true（前に壁がある） */
static bool front_recheck_found(void)
{
  if (FRONT_RECHECK_ENABLE != 1) {
    return false;
  }
  float position_mm = position_in_cell_mm();
  if (position_mm < FRONT_RECHECK_FROM_MM || position_mm > FRONT_RECHECK_TO_MM) {
    return false;  /* 見るところではない */
  }
  float now_mm = odometry_get_distance_mm();
  if (now_mm < s_recheck_last_mm + 1.0f) {
    return false;  /* 前に見てから、まだ 1mm 進んでいない */
  }
  s_recheck_last_mm = now_mm;

  bool left_seen = wall_ctrl_get_front_left() > FRONT_RECHECK_LEFT_VALUE;
  bool right_seen = wall_ctrl_get_front_right() > FRONT_RECHECK_RIGHT_VALUE;
  if (!left_seen || !right_seen) {
    s_recheck_seen_in_row = 0;  /* 見えなかった。数え直す */
    return false;
  }
  s_recheck_seen_in_row = s_recheck_seen_in_row + 1;
  if (s_recheck_seen_in_row < FRONT_RECHECK_COUNT) {
    return false;
  }
  return true;
}

/* 前の壁を読み直して止まったことを記録する（最初の FRONT_RECHECK_LIST_MAX 回まで。モード7 No.1 で出す） */
static void record_front_recheck(float position_mm, float front_mm, float correction_mm)
{
  if (s_recheck_count >= FRONT_RECHECK_LIST_MAX) {
    s_recheck_count = s_recheck_count + 1;
    return;
  }
  s_recheck_traveled_mm[s_recheck_count] = odometry_get_distance_mm() - s_search_start_mm;
  s_recheck_position_mm[s_recheck_count] = position_mm;
  s_recheck_front_mm[s_recheck_count] = front_mm;
  s_recheck_correction_mm[s_recheck_count] = correction_mm;
  s_recheck_count = s_recheck_count + 1;
}

/* 1 区画の直進の途中で、前に壁があるとわかったときに呼ぶ。今の区画のまん中で止まり、モーターの出力を 0 にする
 * （run_search_stop_at_center() と同じ止まり方）。止まる位置は、前壁補正と同じく、前の壁までの距離で直す：
 * 機体が入口の辺から position_mm 進んだところにいるなら、前の壁は FRONT_WALL_AT_ENTRY_MM − position_mm 先にあるはず。
 * それより遠ければ、そのぶん長く進む（上限 FRONT_CORRECTION_LIMIT_MM。FRONT_CORRECTION_ENABLE が 0 なら直さない） */
static void stop_at_center_for_front_wall(void)
{
  float position_mm = position_in_cell_mm();
  float front_mm = front_wall_distance_mm();
  float measured_mm = front_mm + position_mm - FRONT_WALL_AT_ENTRY_MM;
  record_front_recheck(position_mm, front_mm, measured_mm);

  float correction_mm = measured_mm;
  if (correction_mm > FRONT_CORRECTION_LIMIT_MM) {
    correction_mm = FRONT_CORRECTION_LIMIT_MM;
  }
  if (correction_mm < -FRONT_CORRECTION_LIMIT_MM) {
    correction_mm = -FRONT_CORRECTION_LIMIT_MM;
  }
  if (FRONT_CORRECTION_ENABLE == 0) {
    correction_mm = 0.0f;
  }

  /* 目標の位置（入口の辺から CELL_MM − 残り）から、まん中（HALF_CELL_MM）までの距離。
   * 今の直進をやめて、そこまでで止まる直進に置きかえる（今の目標の速さから始まる。ctrl/trajectory.c） */
  float target_mm = CELL_MM - trajectory_get_remaining_mm();
  float stop_mm = HALF_CELL_MM - target_mm + correction_mm;
  trajectory_start_straight(stop_mm, SEARCH_SPEED_MM_S, 0.0f, FRONT_RECHECK_STOP_ACCEL_MM_S2);
  wait_until_done();
  if (failsafe_is_stopped()) {
    return;
  }
  timebase_wait_ms(STOP_SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  control_stop();                    /* 制御をやめて、モーターを止める */
}

/* 探索で 1 区画まっすぐ進む（走っている → 次の区画の入口の辺へ）。進むあいだに、次の 3 つをする：
 *   ・壁切れを探す（先頭のコメント）。使うのは 1 区画で 1 回だけ（左右どちらか先に見つかったほう）
 *   ・横のずれを測る（次がスラロームなら、その後距離で使う。side_offset_*()）
 *   ・進み始めてすぐ、前の壁を読み直す（front_recheck_found()）。前に壁があれば、この区画のまん中で止まる
 * 前に壁があって止まったら true（このあとは止まっている）。次の区画の入口の辺に着いたら false */
static bool go_straight_one_cell(void)
{
  side_offset_start();
  if (failsafe_is_stopped()) {
    return false;
  }
  /* 区画の入口の辺から、もう進んでしまった分（この直進では引かれる分）。位置は「入口から」で数えるので足す */
  watch_edges_start(trajectory_get_overrun_mm());
  bool edge_used = false;
  front_recheck_start();

  trajectory_start_straight(CELL_MM, SEARCH_SPEED_MM_S, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
  /* 着くまで、休まずに見る（休まずに待つ理由は wait_until_done() と同じ） */
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
    if (front_recheck_found()) {
      stop_at_center_for_front_wall();
      return true;
    }
    side_offset_sample(TURN_POST_SIDE_SEARCH_FROM_MM, TURN_POST_SIDE_SEARCH_TO_MM);
    if (edge_used) {
      continue;  /* 壁切れはもう使った */
    }
    if (new_edge_found(true)) {
      edge_used = use_found_edge(true, WALL_EDGE_ENABLE, false);
    }
    if (!edge_used && new_edge_found(false)) {
      edge_used = use_found_edge(false, WALL_EDGE_ENABLE, false);
    }
  }
  side_offset_finish();
  return false;
}

/* distance_mm まっすぐ進んで、探索の速さで戻る。走っているときは速さを変えずに進み、
 * 止まっているところからなら、進みながら探索の速さまで速くする。
 * 1 区画の直進で測った横のずれは、すぐあとのスラロームでしか使わないので、ここで捨てる
 * （スラロームは、前距離の直進を始める前に読んでおく。search_post_change_mm()） */
static void go_straight(float distance_mm)
{
  s_side_offset_ready = false;
  if (failsafe_is_stopped()) {
    return;
  }
  trajectory_start_straight(distance_mm, SEARCH_SPEED_MM_S, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
  wait_until_done();
}

/* 探索のスラロームの後距離を変える量 [mm]（+ なら長くする。config/run_params.h の TURN_POST_SIDE_SEARCH_*）。
 * 直前の 1 区画の直進で測った横のずれから決めて、記録する。測った値は、ここで使ったら捨てる。
 * TURN_POST_SIDE_SEARCH_ENABLE が 0 なら、記録だけして 0 を返す */
static float search_post_change_mm(bool is_left)
{
  bool measured = s_side_offset_ready;
  s_side_offset_ready = false;
  float change_mm = 0.0f;
  if (measured) {
    change_mm = side_post_change_mm(is_left, s_side_offset_left_mm);
  }
  record_post_side(true, is_left, measured, s_side_offset_left_mm, change_mm);
  if (TURN_POST_SIDE_SEARCH_ENABLE != 1) {
    return 0.0f;
  }
  return change_mm;
}

/* 前距離 → スラローム angle_deg（左が +、右が -）→ 後距離 で、横の区画の入口へ。
 * 前に壁があれば、前距離を前壁補正で直す（前距離は 0 より短くしない）。
 * 後距離は post_change_mm だけ長くする（− なら短くする。0 より短くしない。探索で横のずれの分を渡す） */
static void slalom(float angle_deg, float post_change_mm)
{
  float pre_mm = SLALOM_PRE_MM + front_correction_mm();
  if (pre_mm < 0.0f) {
    pre_mm = 0.0f;
  }
  go_straight(pre_mm);
  if (failsafe_is_stopped()) {
    return;
  }
  trajectory_start_slalom(angle_deg, SEARCH_SPEED_MM_S, SLALOM_OMEGA_DEG_S, SLALOM_ALPHA_DEG_S2);
  wait_until_done();
  float post_mm = SLALOM_POST_MM + post_change_mm;
  if (post_mm < 0.0f) {
    post_mm = 0.0f;
  }
  go_straight(post_mm);
}

/* その場で angle_deg 回って止まる（左が +） */
static void pivot(float angle_deg)
{
  if (failsafe_is_stopped()) {
    return;
  }
  trajectory_start_pivot(angle_deg, PIVOT_OMEGA_DEG_S, PIVOT_ALPHA_DEG_S2);
  wait_until_done();
}

/* 前壁合わせで、今、前の壁との距離と向きが合っているか（config/run_params.h の ALIGN_DONE_DISTANCE_MM などのコメント） */
static bool is_front_aligned(void)
{
  if (fabsf(wall_ctrl_get_front_distance_error()) > ALIGN_DONE_DISTANCE_MM) {
    return false;
  }
  if (fabsf(wall_ctrl_get_front_angle_error()) > ALIGN_DONE_ANGLE_MM) {
    return false;
  }
  return true;
}

/* 前壁合わせで、ある状態が続き始めたときの位置（start_distance_mm）と向き（start_angle_deg）から、
 * 動いていないか（前後に ALIGN_STILL_MOVE_MM、向きに ALIGN_STILL_ANGLE_DEG より動いていなければ true） */
static bool has_stayed_still(float start_distance_mm, float start_angle_deg)
{
  float moved_mm = odometry_get_distance_mm() - start_distance_mm;
  float turned_deg = imu_get_angle_deg() - start_angle_deg;
  if (fabsf(moved_mm) > ALIGN_STILL_MOVE_MM) {
    return false;
  }
  if (fabsf(turned_deg) > ALIGN_STILL_ANGLE_DEG) {
    return false;
  }
  return true;
}

/* 前壁合わせのあいだの状態（run_front_align()） */
typedef enum {
  ALIGN_STATE_MOVING,    /* まだ合っていない（直している途中） */
  ALIGN_STATE_ALIGNED,   /* 距離も向きも合っている */
  ALIGN_STATE_AT_LIMIT   /* 向きは合っているが、距離が合わないまま、動いてよい距離の端で止められている（これ以上は直せない） */
} align_state_t;

/* 前壁合わせの、今の状態 */
static align_state_t get_align_state(void)
{
  if (is_front_aligned()) {
    return ALIGN_STATE_ALIGNED;
  }
  if (control_is_front_align_at_limit() && fabsf(wall_ctrl_get_front_angle_error()) <= ALIGN_DONE_ANGLE_MM) {
    return ALIGN_STATE_AT_LIMIT;
  }
  return ALIGN_STATE_MOVING;
}

/* 前壁合わせを 1 回終えたときに、回数・合わなかった回数・かかった時間・終わったときのずれを覚える（モード7 No.1 の結果に出す）。
 * end_state は終わったときの状態（ALIGN_STATE_MOVING なら、ALIGN_TIME_MAX_MS の時間切れか、フェイルセーフで止まった） */
static void record_align_result(align_state_t end_state, uint32_t start_ms)
{
  s_align_count = s_align_count + 1;
  if (end_state != ALIGN_STATE_ALIGNED) {
    s_align_timeout_count = s_align_timeout_count + 1;
  }
  if (end_state == ALIGN_STATE_AT_LIMIT) {
    s_align_limit_count = s_align_limit_count + 1;
  }
  uint32_t used_ms = timebase_get_ms() - start_ms;
  if (used_ms > s_align_longest_ms) {
    s_align_longest_ms = used_ms;
  }
  float distance_error_mm = fabsf(wall_ctrl_get_front_distance_error());
  if (distance_error_mm > s_align_worst_distance_mm) {
    s_align_worst_distance_mm = distance_error_mm;
  }
  float angle_error_mm = fabsf(wall_ctrl_get_front_angle_error());
  if (angle_error_mm > s_align_worst_angle_mm) {
    s_align_worst_angle_mm = angle_error_mm;
  }
}

/* 前の壁で、位置と向きを、合うまで直す（止まっているときに呼ぶ。2026-12-16 に「0.5 秒で必ず終わる」から変えた）。
 * 流れ：
 *   1. 前壁合わせを始める（目標の速さ・角速度は、割り込みの中で ctrl/control.c が前の壁から決める）
 *   2. 1ms ごとに、今の状態（get_align_state()）を見る。
 *      「合っている」が、動かないまま ALIGN_STILL_TIME_MS 続いたら、合ったとして終わる
 *      「端で止められている」（向きは合っているが、距離が合わないまま、前後に動いてよい距離の端に来た）が、
 *      動かないまま ALIGN_LIMIT_GIVE_UP_MS 続いたら、これ以上は直せないので、あきらめて終わる（2026-12-18。
 *      それまでは、端に来ても ALIGN_TIME_MAX_MS まで待っていた。待っても動けないので、終わったときの位置と向きは同じ）
 *      （その状態になり始めたときの位置と向きを覚えておき、そこから動いたら、そこから数え直す）
 *      （ただし、始めてから ALIGN_MIN_TIME_MS たつまでは終わらない）
 *   3. ALIGN_TIME_MAX_MS たっても終わらなければ、あきらめて終わる（合わなかった回数を数える）
 * 合ったら true を返す */
bool run_front_align(void)
{
  if (failsafe_is_stopped()) {
    return false;
  }
  control_set_front_align(true);
  uint32_t start_ms = timebase_get_ms();
  align_state_t last_state = ALIGN_STATE_MOVING;  /* 1 つ前に見たときの状態 */
  uint32_t state_since_ms = start_ms;            /* 今の状態が続き始めた時刻 */
  float state_since_mm = 0.0f;                   /* そのときの走った距離 [mm] */
  float state_since_deg = 0.0f;                  /* そのときの向き [deg] */
  align_state_t end_state = ALIGN_STATE_MOVING;  /* 終わったときの状態（MOVING のままなら時間切れ） */
  while (true) {
    if (failsafe_is_stopped()) {
      break;
    }
    uint32_t now_ms = timebase_get_ms();
    uint32_t elapsed_ms = now_ms - start_ms;
    if (elapsed_ms >= ALIGN_TIME_MAX_MS) {
      break;  /* 上限まで続けても合わなかった */
    }
    align_state_t state = get_align_state();
    if (state != ALIGN_STATE_MOVING) {
      /* その状態になり始めたとき、またはその状態のまま動いてしまったときは、今の時刻・位置・向きから数え直す */
      if (state != last_state || !has_stayed_still(state_since_mm, state_since_deg)) {
        state_since_ms = now_ms;
        state_since_mm = odometry_get_distance_mm();
        state_since_deg = imu_get_angle_deg();
      }
      /* その状態が、どれだけ続いたら終わるか（合ったときと、端であきらめるときで違う） */
      uint32_t need_ms = ALIGN_STILL_TIME_MS;
      if (state == ALIGN_STATE_AT_LIMIT) {
        need_ms = ALIGN_LIMIT_GIVE_UP_MS;
      }
      uint32_t state_ms = now_ms - state_since_ms;
      if (elapsed_ms >= ALIGN_MIN_TIME_MS && state_ms >= need_ms) {
        end_state = state;
        break;
      }
    }
    last_state = state;
    timebase_wait_ms(1);
  }
  control_set_front_align(false);
  record_align_result(end_state, start_ms);
  if (end_state == ALIGN_STATE_ALIGNED) {
    return true;
  }
  return false;
}

/* 前の壁で、位置と向きを直す（止まっているときに呼ぶ） */
static void align_to_front_wall(void)
{
  run_front_align();
}

/* 前に壁があれば前壁合わせをして、直した向きを、まっすぐの向きにし直す（止まっているときに呼ぶ） */
static void align_if_front_wall(void)
{
  /* フェイルセーフで止まったあとは何もしない（control_restart() が、止めたわけを「なし」に戻してしまうため） */
  if (failsafe_is_stopped()) {
    return;
  }
  if (wall_ctrl_has_wall_front_at_center()) {
    align_to_front_wall();
    if (failsafe_is_stopped()) {
      return;
    }
    control_restart();                   /* 直した向きを、まっすぐの向きにし直す */
    control_reset_heading_reference();   /* 前の壁で向きを合わせたので、今の向きを迷路の向きとみなす（ctrl/control.c） */
  }
}

/* 制御とログを始める（探索と最短走行の発進で使う）。横の壁に沿って走る補正も入れる */
static void start_control(void)
{
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒。電源を入れたときに手で動かしていてもよいように） */
  s_waiting = false;
  s_longest_wait_us = 0;
  s_front_correction_count = 0;
  s_front_correction_sum_mm = 0.0f;
  s_search_start_mm = odometry_get_distance_mm();
  s_search_start_angle_deg = imu_get_angle_deg();
  wall_ctrl_clear_too_close();
  s_edge_count = 0;
  s_pass_count = 0;
  s_pre_count = 0;
  s_post_side_count = 0;
  s_recheck_count = 0;
  run_clear_align_record();
  side_edge_reset_spacing();  /* 壁切れの端どうしの間隔の記録も消す（ctrl/side_edge.c。モード7 No.1 で出す） */
  log_start(SEARCH_LOG_INTERVAL_MS);
  control_set_wall_control(true);  /* 横の壁に沿って走る補正を入れる */
  control_start();                 /* 今の向き（スタート区画で、お尻を後ろの壁に付けた向き）を、迷路の向きの基準にする */
  control_set_heading_hold(true);  /* 使える横の壁がないときは、向きを迷路の向きに戻す（ctrl/control.c） */
}

/* スタート区画から走り出し、北隣の区画 (0, 1) の入口の辺まで進む。
 * スタート区画では、機体のお尻を後ろの壁に付けて置く（タイヤの軸は区画のまん中より START_OFFSET_MM 後ろ） */
void run_search_start(void)
{
  if (failsafe_is_stopped()) {
    return;
  }
  start_control();
  control_set_heading_auto_reset(true);  /* 探索は長く走るので、両側の壁が続いたら、基準の向きをリセットする（ctrl/control.c） */
  go_straight(START_OFFSET_MM + HALF_CELL_MM);
  mark_return();
}

/* 走っている → 1 区画まっすぐ進み、次の区画の入口の辺へ（壁切れで前後の位置を直す）。
 * 進み始めてすぐに前の壁を読み直し、前に壁があれば、今の区画のまん中で止まって true を返す
 * （止まったら、モーターの出力を 0 にしてから戻る。run.h の約束 2）。次の区画の入口の辺に着いたら false */
bool run_search_straight(void)
{
  measure_wait();
  bool stopped_for_front_wall = go_straight_one_cell();
  if (stopped_for_front_wall) {
    return true;  /* 止まったので、走っているときの待ち時間は測らない（run_search_stop_at_center() と同じ） */
  }
  mark_return();
  return false;
}

/* 走っている → 見たことのある区画を cells 区画まっすぐ進み、その先の区画の入口の辺へ（既知区間加速。sys/explore.c）。
 * KNOWN_MAX_SPEED_MM_S まで速くしてから、探索の速さに戻して着く */
void run_search_known_straight(int cells)
{
  measure_wait();
  s_side_offset_ready = false;  /* 横のずれは、1 区画の直進のすぐあとのスラロームでしか使わない */
  if (!failsafe_is_stopped()) {
    trajectory_start_straight(cells * CELL_MM, KNOWN_MAX_SPEED_MM_S, SEARCH_SPEED_MM_S, KNOWN_ACCEL_MM_S2);
    wait_until_done();
  }
  mark_return();
}

/* 走っている → スラロームで左 90°（直前の 1 区画の直進で横のずれを測れていれば、その分だけ後距離を変える） */
void run_search_turn_left(void)
{
  measure_wait();
  float post_change_mm = search_post_change_mm(true);
  slalom(SLALOM_ANGLE_DEG, post_change_mm);
  mark_return();
}

/* 走っている → スラロームで右 90°（左と同じ） */
void run_search_turn_right(void)
{
  measure_wait();
  float post_change_mm = search_post_change_mm(false);
  slalom(-SLALOM_ANGLE_DEG, post_change_mm);
  mark_return();
}

/* 走っている → 今入った区画のまん中で止まる。止まったら、モーターの出力を 0 にしてから戻る
 * （このあと Flash に保存して CPU が止まっても、機体が動かないように。run.h の約束 2） */
void run_search_stop_at_center(void)
{
  measure_wait();
  if (failsafe_is_stopped()) {
    return;
  }
  /* 前に壁があれば（行き止まりなど）、止まる距離を前壁補正で直す */
  float stop_mm = HALF_CELL_MM + front_correction_mm();
  trajectory_start_straight(stop_mm, SEARCH_SPEED_MM_S, 0.0f, SEARCH_ACCEL_MM_S2);
  wait_until_done();
  if (failsafe_is_stopped()) {
    return;
  }
  timebase_wait_ms(STOP_SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  control_stop();                    /* 制御をやめて、モーターを止める */
}

/* 止まっている → 横の壁（is_left が true なら左）のほうへ 90° 回って前壁合わせをし、元の向きに戻る（先頭のコメント）。
 * 終わったら、モーターの出力を 0 にして止まっている（run.h の約束 2） */
void run_search_align_to_side(bool is_left)
{
  if (failsafe_is_stopped()) {
    return;
  }
  float angle_deg = -90.0f;
  if (is_left) {
    angle_deg = 90.0f;
  }
  control_restart();  /* 止まっているので、制御を始め直す（迷路の向きの基準は、そのまま） */
  pivot(angle_deg);
  align_if_front_wall();
  pivot(-angle_deg);
  if (failsafe_is_stopped()) {
    return;
  }
  timebase_wait_ms(STOP_SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  control_stop();
}

/* 止まっている → その場で反対を向いて止まる（スタート区画に戻ったときに、次にすぐスタートできるように北を向く。sys/explore.c）。
 * U ターンと同じく、左に 90° 回るたびに、前に壁があれば前壁合わせをする（前・左右の位置と向きがそろう）。
 * 終わったら、モーターの出力を 0 にして止まっている（run.h の約束 2） */
void run_search_turn_back_at_center(void)
{
  if (failsafe_is_stopped()) {
    return;
  }
  control_restart();  /* 止まっているので、制御を始め直す（迷路の向きの基準は、そのまま） */
  align_if_front_wall();  /* 前（スタート区画の南の壁）で、前後の位置と向きを直す */
  pivot(90.0f);           /* 1 回目の 90°（左回り）。前には、もとの左の壁（スタート区画の東の壁）が来る */
  align_if_front_wall();  /* 左右の位置を直す */
  pivot(90.0f);           /* 2 回目の 90°。これで反対（北）を向く */
  if (failsafe_is_stopped()) {
    return;
  }
  timebase_wait_ms(STOP_SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  control_stop();
}

/* 止まっている → まっすぐ後ろへゆっくり下がって、お尻を後ろの壁に押し当てて止まる（スタート区画に戻ったときの最後。sys/explore.c）。
 * 速さの制御をしながら（左右のタイヤを同じ速さで回す）、区画のまん中から START_OFFSET_MM + BACK_TO_WALL_PRESS_MM 下がる
 * （config/run_params.h の BACK_TO_WALL_*）。壁に当たって止まると、頼んだ位置との差の分だけ後ろへ押し続けるので、
 * BACK_TO_WALL_PRESS_MS 待つあいだに、お尻が壁に沿う。これで、走り出す前の置き方（お尻を後ろの壁に付ける）と同じになる。
 * 横の壁に沿う補正は切る（前へ進むときの向きで計算しているため）。終わったら、モーターの出力を 0 にして止まっている */
void run_search_back_to_wall(void)
{
  if (failsafe_is_stopped()) {
    return;
  }
  control_restart();                 /* 止まっているので、制御を始め直す（向きは、今の向きをまっすぐにする） */
  control_set_wall_control(false);   /* 横の壁に沿う補正は使わない */
  trajectory_start_straight_back(START_OFFSET_MM + BACK_TO_WALL_PRESS_MM, BACK_TO_WALL_SPEED_MM_S,
                                 BACK_TO_WALL_ACCEL_MM_S2);
  wait_until_done();
  if (failsafe_is_stopped()) {
    return;
  }
  timebase_wait_ms(BACK_TO_WALL_PRESS_MS);  /* 押し当てたまま待つ */
  control_stop();                           /* 制御をやめて、モーターを止める */
}

/* 止まっている → 前に壁があれば前壁合わせをして、その場で向きを変えて（turn）、
 * 次の区画の入口の辺まで、速くしながら進む。U ターンは、左に 90° 回るたびに、前に壁があれば前壁合わせをする */
void run_search_go_from_center(run_turn_t turn)
{
  if (failsafe_is_stopped()) {
    return;
  }
  control_restart();  /* 止まっているので、制御を始め直す（迷路の向きの基準は、そのまま） */
  align_if_front_wall();
  if (turn == RUN_TURN_LEFT) {
    pivot(90.0f);
  } else if (turn == RUN_TURN_RIGHT) {
    pivot(-90.0f);
  } else if (turn == RUN_TURN_BACK) {
    pivot(90.0f);           /* 1 回目の 90°（左回り）。前には、もとの左の壁が来る */
    align_if_front_wall();
    pivot(90.0f);           /* 2 回目の 90°。これで反対を向く */
  }
  go_straight(HALF_CELL_MM);
  mark_return();
}

/* ---------------------------------------------------------------------------
 * 最短走行の動き（モード1。sys/shortest.c が使う）
 * ------------------------------------------------------------------------- */

static bool s_diag_correction = true;  /* 斜めの直進で、斜めの補正を入れるか（run_fast_set_diag_correction()） */
static bool s_open_area = false;       /* 壁のない広いところで走っているか（ターンの調整。run_fast_start_open_area()） */
/* 正面から入るターンの前距離を、壁切れで直すか（最短走行では true。ターンの調整では、広いところで壁がないので false。
 * run_pre_with_edges()） */
static bool s_turn_edge_on = false;
/* 次の正面から入るターンの前距離で、左右それぞれ見る目印（run_fast_set_turn_landmarks()。sys/shortest.c が地図で決める）。
 * fast_turn() で使ったら、目印なしに戻す */
static run_landmark_t s_turn_landmark_left = RUN_LANDMARK_NONE;
static run_landmark_t s_turn_landmark_right = RUN_LANDMARK_NONE;
/* 直前の動き（縦横の直進か、区画のまん中で終わるターンの後距離）から、壁切れの見張りを続けてよいか。
 * true なら、次の正面から入るターンの前距離は、その見張りの続きで端を見る（run_pre_with_edges()） */
static bool s_watch_continues = false;

/* 斜めの直進（run_fast_diag_straight・run_fast_diag_stop）で、斜めの補正を入れる（true。ふつうはこちら）・入れない（false）。
 * ターンの調整（sys/turn_test.c）では、補正が混ざらないように入れない。斜めの補正の値を測るとき（モード3 No.8）も入れない */
void run_fast_set_diag_correction(bool on)
{
  s_diag_correction = on;
}

/* 斜めの直進（と、斜めのターンの斜めの向きで走る前距離・後距離）を始める前・終わったあとに、
 * 斜めの直進のしるしと、斜めの補正を入れる・切る（ctrl/control.c）。
 * 広いところで走っているとき（ターンの調整）は、斜めの直進のあいだ、壁を見ないで向きを戻す */
static void set_on_diagonal(bool on)
{
  control_set_wall_control(false);  /* 横の壁に沿う補正は、斜めでは使えない */
  control_set_on_diagonal(on);
  if (on) {
    control_set_diag_control(s_diag_correction);
    control_set_heading_hold_without_walls(s_open_area);
  } else {
    control_set_diag_control(false);
    control_set_heading_hold_without_walls(false);  /* ターンの前距離・後距離には残さない（最短走行と同じにする） */
  }
}

/* 斜めのターンの、斜めの向きで走る前距離・後距離で、斜めの補正を入れるか（config/run_params.h の DIAG_CONTROL_IN_TURN_ENABLE）。
 * 最短走行のときだけ入れる。ターンの調整（広いところ）では入れない（入れると、ターンのずれと補正が混ざるため） */
static bool diag_control_in_turn(void)
{
  if (DIAG_CONTROL_IN_TURN_ENABLE != 1) {
    return false;
  }
  if (s_open_area) {
    return false;
  }
  return true;
}

/* 最短走行を始める。ジャイロのゼロ点を測り直して、制御とログを始める（機体はまだ動かない） */
void run_fast_start(void)
{
  if (failsafe_is_stopped()) {
    return;
  }
  start_control();
  /* 両側の壁が続いたら、基準の向きをリセットする（ctrl/control.c）。2026-11-04 に、吸引したまま止めておくと、
   * ジャイロが 1 秒に約 0.14° 流れた（モード6 No.3。30 秒で 4°）ので、数秒の最短走行でも入れる */
  control_set_heading_auto_reset(true);
  s_open_area = false;
  s_pillar_wait = true;  /* 斜めから入るターンの前距離を、曲がる側の柱に合わせる（run_pre_with_pillar()） */
  s_turn_edge_on = true; /* 正面から入るターンの前距離を、壁切れで直す（run_pre_with_edges()） */
  s_watch_continues = false;
  s_turn_landmark_left = RUN_LANDMARK_NONE;
  s_turn_landmark_right = RUN_LANDMARK_NONE;
  s_turn_end_mm = -100000.0f;  /* まだターンしていない */
  s_side_offset_ready = false; /* 横のずれは、まだ測っていない */
}

/* ターンの調整（sys/turn_test.c）で、壁のない広いところで走る最短走行を始める。run_fast_start() と同じだが、
 * このあとの run_fast_open_straight・run_fast_open_stop・斜めの直進では、横の壁や柱を見ないで、最短走行と同じように
 * 向きを迷路の向きに戻す（ctrl/control.c の「向きを戻す」）。
 * start_on_diagonal が true なら、北東（右斜め前 45°）を向けて置いて始める（置いた向きを、迷路の北ではなく北東とする） */
void run_fast_start_open_area(bool start_on_diagonal)
{
  run_fast_start();
  s_open_area = true;
  s_pillar_wait = false;  /* 広いところには柱がないので、合わせない */
  s_turn_edge_on = false; /* 広いところには壁も柱もないので、壁切れで直さない */
  if (start_on_diagonal) {
    control_turn_heading_reference(45.0f);  /* 迷路の北は、置いた向きより 45° 左 */
  }
}

/* 広いところで走っているとき（ターンの調整）に、このあとの直進では、向きを戻すのをやめる（今までどおりにする）。
 * ターンのあとの止まるところで使う（作者の案。ただし角度のフィードバックで、止まるまでに向きのずれはほとんど直る。sys/turn_test.c） */
void run_fast_end_open_area(void)
{
  s_open_area = false;
}

/* 広いところで distance_mm まっすぐ進む（ターンの調整の助走）。横の壁に沿う補正は入れず、向きを迷路の向きに戻す
 * （run_fast_start_open_area() のあと） */
void run_fast_open_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2)
{
  if (failsafe_is_stopped()) {
    return;
  }
  control_set_wall_control(false);
  control_set_heading_hold_without_walls(s_open_area);
  s_watch_continues = false;  /* 壁切れは見ていない */
  trajectory_start_straight(distance_mm, max_speed_mm_s, end_speed_mm_s, accel_mm_s2);
  wait_until_done();
  control_set_heading_hold_without_walls(false);  /* ターンの前距離・後距離には残さない（最短走行と同じにする） */
}

/* 縦横の直進のあいだに見つけた端（new_edge_found() のあと）を、壁切れとして使う。
 * ターンが終わってすぐの、信用できない端（edge_untrusted_after_turn()）なら、記録だけして使わない（not used と出る）。
 * skip_start_cell は use_found_edge() と同じ */
static void use_edge_in_straight(bool is_left, bool skip_start_cell)
{
  if (edge_untrusted_after_turn(is_left)) {
    record_edge(boundary_error_mm(s_found_boundary_mm), is_left, s_found_is_pillar, false);
    return;
  }
  use_found_edge(is_left, FAST_WALL_EDGE_ENABLE, skip_start_cell);
}

/* distance_mm まっすぐ進む。max_speed_mm_s まで速くしてから、end_speed_mm_s（次のターンの速さ）まで遅くして戻る。
 * 横の壁に沿って走る補正を入れる。進むあいだ、壁切れを探す（先頭のコメントの「■ 壁切れ」）。
 * start_in_cell_mm は、直進を始める位置が、うしろの区画の境目から何 mm 先か（区画のまん中なら 45、境目なら 0。
 * スタート区画から走り出すときは HALF_CELL_MM − START_OFFSET_MM で、そのときはスタート区画の出口の境目を使わない） */
void run_fast_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2,
                       float start_in_cell_mm)
{
  if (failsafe_is_stopped()) {
    return;
  }
  control_set_wall_control(true);
  bool from_start_cell = start_in_cell_mm == HALF_CELL_MM - START_OFFSET_MM;
  /* 前の動きが終わってから、もう進んでしまった分（この直進では引かれる分）。位置は「始める位置から」で数えるので足す */
  watch_edges_start(start_in_cell_mm + trajectory_get_overrun_mm());
  s_watch_skip_start_cell = from_start_cell;

  side_offset_start();  /* 終わり近くで横のずれを測り直す（次が大回り 90° なら、その後距離で使う） */
  trajectory_start_straight(distance_mm, max_speed_mm_s, end_speed_mm_s, accel_mm_s2);
  /* 着くまで、休まずに端を見る（休まずに待つ理由は wait_until_done() と同じ） */
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
    if (new_edge_found(true)) {
      use_edge_in_straight(true, from_start_cell);
    }
    if (new_edge_found(false)) {
      use_edge_in_straight(false, from_start_cell);
    }
    side_offset_sample(TURN_POST_SIDE_SAMPLE_FROM_MM, TURN_POST_SIDE_SAMPLE_TO_MM);
  }
  side_offset_finish();
  /* 次が正面から入るターンなら、その前距離で、この見張りの続きを見る（run_pre_with_edges()） */
  s_watch_continues = true;
}

/* 斜めに distance_mm まっすぐ進む（run_fast_straight と同じ。横の壁に沿って走る補正のかわりに、斜めの補正を入れる。
 * 斜めの補正は、柱や壁に近づいたら離れるように曲げる。ctrl/control.c の先頭のコメント） */
void run_fast_diag_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2)
{
  if (failsafe_is_stopped()) {
    return;
  }
  set_on_diagonal(true);
  s_watch_continues = false;  /* 斜めでは壁切れを見ていない */
  trajectory_start_straight(distance_mm, max_speed_mm_s, end_speed_mm_s, accel_mm_s2);
  wait_until_done();
  set_on_diagonal(false);
}

/* 次の正面から入るターン（大回り 90°・180°、斜め入り 45°・135°）の前距離で、左右それぞれ見る目印を決める
 * （sys/shortest.c が、地図の壁から決めて、run_fast_turn() の前に呼ぶ。TURN_PRE_PLAN.md の「目印の種類は地図で決める」）。
 * そのターンで使ったら、目印なしに戻る（呼ばなかったターンは、どちらの側も見ない） */
void run_fast_set_turn_landmarks(run_landmark_t left, run_landmark_t right)
{
  s_turn_landmark_left = left;
  s_turn_landmark_right = right;
}

/* ターン 1 つぶんの値（config/turn_params.h と config/turn_tuning.h の、そのターンの行） */
typedef struct {
  float angle_deg;          /* 曲がる角度 [deg]（左に曲がるとき。+） */
  float design_speed_mm_s;  /* そのターンを曲がる速さ（*_SPEED_MM_S） */
  float omega_deg_s;        /* その速さでの最高角速度（config/turn_tuning.h の *_OMEGA_DEG_S） */
  float alpha_deg_s2;       /* その速さでの角加速度（*_ALPHA_DEG_S2） */
  float pre_mm;             /* 前距離（config/turn_tuning.h の *_PRE_MM） */
  float post_mm;            /* 後距離（config/turn_tuning.h の *_POST_MM） */
} fast_turn_values_t;

/* 大回り・斜めのターンで、曲がる角度から引く分 [deg]。今の目標の向きの迷路の向き（45° ごと）からのずれを、
 * ±TURN_HEADING_FIX_LIMIT_DEG の中にしたもの（+ なら左を向いている。ctrl/control.c） */
static float heading_fix_for_turn_deg(void)
{
  float error_deg = control_get_heading_error_45_deg();
  if (error_deg > TURN_HEADING_FIX_LIMIT_DEG) {
    error_deg = TURN_HEADING_FIX_LIMIT_DEG;
  }
  if (error_deg < -TURN_HEADING_FIX_LIMIT_DEG) {
    error_deg = -TURN_HEADING_FIX_LIMIT_DEG;
  }
  return error_deg;
}

/* 正面から入るターン turn（左なら is_left が true）を曲がり始めるときに呼ぶ。壁切れで前距離を変えた量 changed_mm、
 * 曲がる区画の前の境目の目印を使えたか front_found、目印を待ったか waited、もう通りすぎていそうなので待たなかったか wait_skipped、
 * 左右で見た目印 landmark_left・landmark_right を記録する（最初の EVENT_LIST_MAX 回まで） */
static void record_turn_pre(run_fast_turn_t turn, bool is_left, float changed_mm, bool front_found, bool waited,
                            bool wait_skipped, run_landmark_t landmark_left, run_landmark_t landmark_right)
{
  if (s_pre_count >= EVENT_LIST_MAX) {
    s_pre_count = s_pre_count + 1;
    return;
  }
  s_pre_turn[s_pre_count] = turn;
  s_pre_is_left[s_pre_count] = is_left;
  s_pre_changed_mm[s_pre_count] = changed_mm;
  s_pre_front_found[s_pre_count] = front_found;
  s_pre_waited[s_pre_count] = waited;
  s_pre_wait_skipped[s_pre_count] = wait_skipped;
  s_pre_landmark_left[s_pre_count] = landmark_left;
  s_pre_landmark_right[s_pre_count] = landmark_right;
  s_pre_traveled_mm[s_pre_count] = odometry_get_distance_mm() - s_search_start_mm;
  s_pre_speed_mm_s[s_pre_count] = trajectory_get_speed_mm_s();
  s_pre_count = s_pre_count + 1;
}

/* 前距離のあいだに見つけた目印（new_landmark_found() のあと）を使う。曲がる区画の前の境目（front_cell 番目の境目）の目印なら、
 * 前距離の残りを直して（直した量は s_last_edge_changed_mm）、true を返す（ターンのすぐあとで使わなかったときも true）。
 * ほかの境目の目印（前の区画の柱など）は、何もしないで false。読み違い（ずれが WALL_EDGE_WINDOW_MM より大きい）も false */
static bool use_landmark_in_pre(bool is_left, int front_cell)
{
  s_last_edge_changed_mm = 0.0f;
  int cell = (int)roundf(s_found_boundary_mm / CELL_MM);  /* 何番目の境目か（整数にする） */
  if (cell != front_cell) {
    return false;
  }
  /* ターンが終わってすぐの目印は、山の高さがわからないまま見つけたものなので、記録だけして使わない
   * （edge_untrusted_after_turn()。縦横の直進と同じ判定。壁の終わりで、山が TURN_EDGE_AFTER_TURN_PEAK_* 以上なら使う）。
   * 位置は信用できないので直さないが、曲がる区画の前の境目の目印をもう通りすぎたことは確か。
   * そのときは true を返して、待って前距離を長くするのをやめる（2026-12-18。logs/20261218-214006 の大回り右 180° で、
   * 斜め出左 45° のすぐあとに右の柱の端を見つけていた〈−12.3mm、not used〉のに、見つけていないとして 10mm 待ち、遅れて曲がった） */
  if (edge_untrusted_after_turn(is_left)) {
    record_edge(boundary_error_mm(s_found_boundary_mm), is_left, s_found_is_pillar, false);
    return true;
  }
  return use_found_edge(is_left, TURN_EDGE_ENABLE, s_watch_skip_start_cell);
}

/* 道の上の境目の位置 boundary_mm（ctrl/side_edge.c の距離。見張りの始めからの道の上の位置に直して使う）が、
 * front_cell 番目かそれより先の境目なら true */
static bool boundary_at_or_after(float boundary_mm, int front_cell)
{
  int cell = (int)roundf((s_watch_origin_mm + boundary_mm) / CELL_MM);  /* 何番目の境目か（整数にする） */
  return cell >= front_cell;
}

/* is_left 側で、曲がる区画の前の境目（front_cell 番目）の柱を、もう通りすぎたら true
 * （正面から入るターンで、柱だけの目印を待つかを決める。landmark_still_ahead()）。
 * いちばん新しい「急に下がり始めたところ」か「山の半分の端」を、柱だけとみなして境目を求め、それが front_cell 番目
 * （かそれより先）なら、通りすぎた。1 つ手前の境目の柱（曲がる区画の 1 つ前の区画のうしろの柱）は、front_cell − 1 番目になるので数えない。
 * 前は「40mm 以内に柱を通りすぎたか」で見ていたが、機体が少し遅れていると、1 つ手前の柱の山の半分の端（区画のまん中から −34mm）が
 * 40mm 以内に入り、待つべきときに待たなくなるので、境目の番号で見る（2026-12-25 に、入れるときに直した） */
static bool passed_front_pillar(bool is_left, int front_cell)
{
  /* 記録は割り込みが書くが、ここは待つかどうかを決めるだけなので、読み直しはしない（1 区画に 1〜2 回しか書き換わらない） */
  if (side_edge_get_drop_count(is_left) > 0 && boundary_at_or_after(side_edge_get_drop_boundary_mm(is_left), front_cell)) {
    return true;
  }
  if (side_edge_get_count(is_left) > 0 && boundary_at_or_after(side_edge_get_pillar_boundary_mm(is_left), front_cell)) {
    return true;
  }
  return false;
}

/* is_left 側の目印 landmark が、まだ前にありそうなら true（見つけないまま曲がり始めの位置に来たときに、待つかを決める。
 * TURN_PRE_PLAN.md の「共通の決まり」の 3）：
 *   壁の終わり：その側のセンサが、まだ壁を見ている（ctrl/wall_ctrl.c の、壁があるかのしきい値）。もう見ていなければ、
 *              通りすぎた（見落とした）とみなす
 *   柱だけ    ：柱をまだ通りすぎていない（柱は手前でもあとでも値が低いので、今の値ではわからない。
 *              通りすぎたところを覚えていて決める。passed_front_pillar()）
 *   目印なし  ：false */
static bool landmark_still_ahead(bool is_left, run_landmark_t landmark, int front_cell)
{
  if (landmark == RUN_LANDMARK_WALL_END) {
    if (is_left) {
      return wall_ctrl_has_wall_left();
    }
    return wall_ctrl_has_wall_right();
  }
  if (landmark == RUN_LANDMARK_PILLAR) {
    return !passed_front_pillar(is_left, front_cell);
  }
  return false;
}

/* 正面から入るターン kind（大回り 90°・180°、斜め入り 45°・135°。左に曲がるなら is_left が true）の前距離 pre_mm を、速さ speed_mm_s で、
 * 曲がる区画の前の境目の目印で直しながら走る（TURN_PRE_PLAN.md の「共通の決まり」。config/run_params.h の
 * 「正面から入るターンの前距離を、壁切れで直す」）。landmark_left・landmark_right は、左右それぞれで見る目印
 * （地図で決めたもの。sys/shortest.c）。continue_watch が true なら、直前の直進・後距離の見張りの続きで目印を見る
 * （false なら、ここから見始める）。
 *
 * 目印が見つかる位置は、区画のまん中（前距離の始め）から、壁の終わり +4.5mm、柱だけ 左 +2.5mm・右 +6.2mm
 * （ctrl/side_edge.c の EDGE_WALL_END_TO_BOUNDARY_MM・DROP_PILLAR_TO_BOUNDARY_*）。前距離は 6.5mm 以上にしてあるので
 * （config/turn_tuning.h の TURN_PRE_MIN_MM）、機体がずれていなければ、どの目印も曲がり始めより前に見つかる。
 *
 * 流れ：
 *   1. 見張りを続けないときは、ここから見始める（前距離を始める位置は、曲がる区画のまん中）
 *   2. 前距離の直進を始める。直前の直進で直しきれなかった量（s_edge_unapplied_mm）があれば、前距離で直す
 *   3. 走っているあいだ、目印のある側を見て、曲がる区画の前の境目の目印を見つけたら、前距離の残りを直す（use_found_edge()）。
 *      早く見つけたら（思ったより奥に行き過ぎていた）前距離を削り（0 まで）、遅く見つけたら長くする。
 *      直前の直進のあいだに見つかっていた目印も、ここで使う（直進で使った壁の終わりは、もう使えたとする）。
 *      柱だけで下がり始めを見落としていたら、あとから来る山の半分の端で直す（new_landmark_found()）
 *   4. 見つけないまま、前距離の終わりの 1mm 手前まで来たら（思ったより手前にいた）、目印がまだ前にありそうなら
 *      （landmark_still_ahead()）、TURN_EDGE_WAIT_MAX_MM だけ長くして待つ。もう通りすぎていそうなら、待たずに曲がる
 *      （どちらの側も目印なしなら、待たない）
 *   5. 待っているあいだに見つけたら、3 で目印に合わせたうえで、4 で長くした分を戻す
 *   6. 曲がり始めるときに、前距離を変えた量などを記録する（record_turn_pre()） */
static void run_pre_with_edges(float pre_mm, float speed_mm_s, bool is_left, run_fast_turn_t kind, bool continue_watch,
                               run_landmark_t landmark_left, run_landmark_t landmark_right)
{
  /* 1. 見始める */
  if (!continue_watch) {
    watch_edges_start(HALF_CELL_MM + trajectory_get_overrun_mm());
    s_watch_skip_start_cell = false;
  }
  /* 曲がる区画の前の境目が何番目か：今の道の上の位置（区画のまん中のはず）から、半区画先のいちばん近い境目 */
  float now_on_path_mm = s_watch_origin_mm + odometry_get_distance_mm();
  int front_cell = (int)roundf((now_on_path_mm + HALF_CELL_MM) / CELL_MM);

  /* 2. 前距離の直進を始める。直進は「前の動きが終わってから進んでしまった分」を引いて始まる（run_pre_with_pillar() と同じ） */
  float planned_goal_mm = pre_mm - trajectory_get_overrun_mm();  /* 直進の長さ（直進の中で数えた距離） */
  float added_mm = 0.0f;       /* 直進の長さを、ここまでに変えた量 */
  float wait_added_mm = 0.0f;  /* 4 で長くした量（5 で戻すため） */
  bool front_found = false;    /* 曲がる区画の前の境目の目印を使えたか */
  /* 直前の直進で、曲がる区画の前の境目の端をもう使っていたら、使えたとする（2026-12-18 のレビューで足した）。
   * 機体が思っているより 4.5mm より前にいると、壁の終わりは直進の終わり近くで見つかり、直進のほうで使われる。
   * そのときは前距離のあいだに新しい端は来ないので、こうしないと、もう通りすぎた端を待って前距離を
   * TURN_EDGE_WAIT_MAX_MM 長くし、遅れて曲がってしまう（logs/20261218-214722 の edge 5 と pre 7 で、そうなる手前まで来ていた） */
  if (continue_watch && s_last_used_cell == front_cell) {
    front_found = true;
  }
  bool has_landmark = landmark_left != RUN_LANDMARK_NONE || landmark_right != RUN_LANDMARK_NONE;
  bool wait_decided = false;   /* 4 で、待つかどうかを決めたか（1 回だけ決める） */
  bool waited = false;         /* 4 で待ったか */
  bool wait_skipped = false;   /* 4 で、もう通りすぎていそうなので待たなかったか */
  trajectory_start_straight(pre_mm, speed_mm_s, speed_mm_s, SEARCH_ACCEL_MM_S2);
  if (TURN_EDGE_ENABLE == 1 && continue_watch && s_edge_unapplied_mm != 0.0f) {
    float changed_mm = trajectory_add_distance(s_edge_unapplied_mm);
    s_watch_origin_mm = s_watch_origin_mm - changed_mm;  /* 直したぶん、思っている位置もずらす（use_found_edge() と同じ） */
    s_edge_unapplied_mm = s_edge_unapplied_mm - changed_mm;
    added_mm = added_mm + changed_mm;
  }

  /* 着くまで、休まずに目印を見る（休まずに待つ理由は wait_until_done() と同じ） */
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
    /* 3. 左右の目印 */
    bool front_now = false;
    if (new_landmark_found(true, landmark_left, front_found)) {
      if (use_landmark_in_pre(true, front_cell)) {
        front_now = true;
      }
      added_mm = added_mm + s_last_edge_changed_mm;
    }
    if (new_landmark_found(false, landmark_right, front_found)) {
      if (use_landmark_in_pre(false, front_cell)) {
        front_now = true;
      }
      added_mm = added_mm + s_last_edge_changed_mm;
    }
    if (front_now) {
      front_found = true;
    }
    /* 5. 待っているあいだに見つけたら、待つために長くした分を戻す */
    if (front_now && wait_added_mm != 0.0f) {
      added_mm = added_mm + trajectory_add_distance(-wait_added_mm);
      wait_added_mm = 0.0f;
    }
    /* 4. 見つけないまま、前距離の終わりの 1mm 手前まで来たら、待つかどうかを決める（1 回だけ） */
    float remaining_mm = planned_goal_mm + added_mm - trajectory_get_distance_mm();
    if (TURN_EDGE_ENABLE == 1 && has_landmark && !wait_decided && !front_found && remaining_mm < 1.0f) {
      wait_decided = true;
      bool still_ahead = landmark_still_ahead(true, landmark_left, front_cell)
                         || landmark_still_ahead(false, landmark_right, front_cell);
      if (still_ahead) {
        waited = true;
        wait_added_mm = trajectory_add_distance(TURN_EDGE_WAIT_MAX_MM);
        added_mm = added_mm + wait_added_mm;
      } else {
        wait_skipped = true;
      }
    }
  }
  /* 6. 記録する */
  record_turn_pre(kind, is_left, added_mm, front_found, waited, wait_skipped, landmark_left, landmark_right);
}

/* 速さ speed_mm_s で、前距離 → 角度 turn.angle_deg のスラローム（is_left が false なら右）→ 後距離 と走る。kind はどのターンか
 * （斜めから入るターンなら、柱を通りすぎてから曲がり始めるまでを記録する。record_pillar_pass()）。
 * 前距離とスラロームは speed_mm_s のまま走る（入ってくる速さは speed_mm_s。今の呼ぶところは、どれもそう）。
 * 後距離は、加速度 post_accel_mm_s2 で、速さを end_speed_mm_s まで変えながら走る（2026-12-20。作者の案。ターンが続くとき、
 * 次のターンの速さに近づけるため。sys/shortest.c の先頭のコメント）。end_speed_mm_s が speed_mm_s と同じなら、速さは変わらない。
 * end_speed_mm_s は、後距離の中で変えきれる速さにしておく（呼ぶほうで計算する。変えきれないと、着いたときに速さが飛ぶ）。
 * 横の壁に沿って走る補正は入れない。
 * そのターンの速さ（turn.design_speed_mm_s）より遅いとき（最短走行で 500mm/s で曲がるとき、スタートの直後で
 * 速さが足りないときなど）は、最高角速度を k 倍、角加速度を k² 倍にする（k = 速さ ÷ そのターンの速さ）。
 * こうすると、曲がる形はまったく同じで、かかる時間だけが 1/k 倍になるので、前距離・後距離はそのまま使える
 * （KOGUMA の最初のターンと同じ考え方） */
static void fast_turn(float speed_mm_s, float end_speed_mm_s, float post_accel_mm_s2, fast_turn_values_t turn, bool is_left,
                      run_fast_turn_t kind)
{
  if (failsafe_is_stopped()) {
    return;
  }
  float ratio = speed_mm_s / turn.design_speed_mm_s;  /* k */
  float angle_deg = turn.angle_deg;
  if (!is_left) {
    angle_deg = -turn.angle_deg;
  }
  float pre_mm = turn.pre_mm;
  float post_mm = turn.post_mm;
  /* 大回り 90° は、直前の縦横の直進で測った横のずれの分だけ、後距離を長くする・短くする
   * （config/run_params.h の TURN_POST_SIDE_*。測った値は、このターンで使ったら捨てる） */
  bool side_measured = s_side_offset_ready;
  s_side_offset_ready = false;
  if (kind == RUN_FAST_TURN_BIG90) {
    float side_change_mm = 0.0f;
    if (side_measured) {
      side_change_mm = side_post_change_mm(is_left, s_side_offset_left_mm);
    }
    if (TURN_POST_SIDE_ADJUST_ENABLE == 1) {
      post_mm = post_mm + side_change_mm;
    }
    record_post_side(false, is_left, side_measured, s_side_offset_left_mm, side_change_mm);
  }
  control_set_wall_control(false);
  /* 直前の動きの壁切れの見張りを続けてよいかを読んで、消しておく（このターンの後距離で、また決める） */
  bool continue_watch = s_watch_continues;
  s_watch_continues = false;
  /* 前距離で見る目印を読んで、目印なしに戻しておく（次のターンには使わない） */
  run_landmark_t landmark_left = s_turn_landmark_left;
  run_landmark_t landmark_right = s_turn_landmark_right;
  s_turn_landmark_left = RUN_LANDMARK_NONE;
  s_turn_landmark_right = RUN_LANDMARK_NONE;
  bool diagonal_entry = kind == RUN_FAST_TURN_OUT45 || kind == RUN_FAST_TURN_OUT135 || kind == RUN_FAST_TURN_V90;
  /* 斜めの向きで終わるターン（後距離も斜めの向きで走る） */
  bool diagonal_exit = kind == RUN_FAST_TURN_IN45 || kind == RUN_FAST_TURN_IN135 || kind == RUN_FAST_TURN_V90;
  /* 斜めの向きで走る前距離・後距離で、斜めの補正を入れるか（diag_control_in_turn()） */
  bool diag_control_pre = diagonal_entry && diag_control_in_turn();
  bool diag_control_post = diagonal_exit && diag_control_in_turn();
  if (diag_control_pre) {
    set_on_diagonal(true);  /* 前距離のあいだは、斜めの直進と同じく斜めの補正を入れる */
  }
  /* 区画のまん中で、縦横の向きで終わるターン（後距離のあいだも壁切れを見られる） */
  bool orthogonal_exit = kind == RUN_FAST_TURN_BIG90 || kind == RUN_FAST_TURN_BIG180
                         || kind == RUN_FAST_TURN_OUT45 || kind == RUN_FAST_TURN_OUT135;
  if (!diagonal_entry && s_turn_edge_on) {
    /* 正面から入るターンは、前距離を壁切れで直しながら走る（run_pre_with_edges()） */
    run_pre_with_edges(pre_mm, speed_mm_s, is_left, kind, continue_watch, landmark_left, landmark_right);
  } else if (diagonal_entry && PILLAR_ADJUST_ENABLE == 1 && s_pillar_wait) {
    /* 斜めから入るターンは、前距離を曲がる側の柱に合わせて走る（run_pre_with_pillar()）。
     * 目標のずれは左右 1 つずつで、斜め出 45°・135°、V90 の全部で同じ（2026-12-25 から。斜め出 右 135° も同じ値を使う） */
    float changed_mm = run_pre_with_pillar(pre_mm, speed_mm_s, is_left);
    record_pillar_pass(kind, is_left, changed_mm);
  } else {
    trajectory_start_straight(pre_mm, speed_mm_s, speed_mm_s, SEARCH_ACCEL_MM_S2);
    wait_until_done();
    if (diagonal_entry) {
      record_pillar_pass(kind, is_left, 0.0f);  /* 合わせないときも、柱を通りすぎてから曲がり始めるまでは記録する */
    }
  }
  if (diag_control_pre) {
    set_on_diagonal(false);  /* 曲がっているあいだは、斜めの補正を入れない（前のとおり） */
  }
  if (failsafe_is_stopped()) {
    return;
  }
  /* 曲がる角度を、今の目標の向きの迷路の向きからのずれの分だけ直して、ターンが迷路の向きでちょうど終わるようにする
   * （config/turn_params.h の TURN_HEADING_FIX_LIMIT_DEG。KOGUMA-Mk4 の App/ctrl/run.c の fast_turn() から）。
   * たとえば左を向いて（+1.5°）いて左に 90° 曲がるときは、88.5° だけ曲がる */
  float heading_fix_deg = heading_fix_for_turn_deg();
  trajectory_start_slalom(angle_deg - heading_fix_deg, speed_mm_s, turn.omega_deg_s * ratio, turn.alpha_deg_s2 * ratio * ratio);
  wait_until_done();
  if (failsafe_is_stopped()) {
    return;
  }
  /* ターンが終わった位置を覚える（終わってから、もう進んでしまった分を引く。前距離と縦横の直進で、すぐあとの端を使わないため。
   * edge_untrusted_after_turn()） */
  s_turn_end_mm = odometry_get_distance_mm() - trajectory_get_overrun_mm();
  /* 区画のまん中で終わるターンは、後距離のあいだから壁切れの見張りを始める。次が正面から入るターンなら、
   * その前距離で続きを見る（ターンが続くとき。run_pre_with_edges()）。後距離を始める位置は、区画のまん中の post_mm 手前 */
  if (orthogonal_exit && s_turn_edge_on) {
    watch_edges_start(HALF_CELL_MM - post_mm + trajectory_get_overrun_mm());
    s_watch_skip_start_cell = false;
  }
  if (diag_control_post) {
    set_on_diagonal(true);  /* 後距離のあいだも、斜めの直進と同じく斜めの補正を入れる */
  }
  /* 後距離：速さを end_speed_mm_s まで変えながら進む。直進の最高速には、速いほうを渡す（遅くするときは今の速さ、
   * 速くするときは end_speed_mm_s。ctrl/trajectory.c は、最高速より上げず、終わりの速さに合わせて加速・減速する） */
  float post_max_mm_s = speed_mm_s;
  if (end_speed_mm_s > post_max_mm_s) {
    post_max_mm_s = end_speed_mm_s;
  }
  trajectory_start_straight(post_mm, post_max_mm_s, end_speed_mm_s, post_accel_mm_s2);
  wait_until_done();
  if (diag_control_post) {
    set_on_diagonal(false);
  }
  if (orthogonal_exit && s_turn_edge_on) {
    s_watch_continues = true;
  }
}

/* 組 1 のターン turn の値を取り出す（速さ・角加速度は config/turn_params.h、前距離・後距離・角速度は config/turn_tuning.h） */
static fast_turn_values_t fast_turn_values_set1(run_fast_turn_t turn)
{
  fast_turn_values_t values;
  if (turn == RUN_FAST_TURN_BIG180) {
    values.angle_deg = 180.0f;
    values.design_speed_mm_s = BIG180_SPEED_MM_S;
    values.omega_deg_s = BIG180_OMEGA_DEG_S;
    values.alpha_deg_s2 = BIG180_ALPHA_DEG_S2;
    values.pre_mm = BIG180_PRE_MM;
    values.post_mm = BIG180_POST_MM;
  } else if (turn == RUN_FAST_TURN_IN45) {
    values.angle_deg = 45.0f;
    values.design_speed_mm_s = IN45_SPEED_MM_S;
    values.omega_deg_s = IN45_OMEGA_DEG_S;
    values.alpha_deg_s2 = IN45_ALPHA_DEG_S2;
    values.pre_mm = IN45_PRE_MM;
    values.post_mm = IN45_POST_MM;
  } else if (turn == RUN_FAST_TURN_IN135) {
    values.angle_deg = 135.0f;
    values.design_speed_mm_s = IN135_SPEED_MM_S;
    values.omega_deg_s = IN135_OMEGA_DEG_S;
    values.alpha_deg_s2 = IN135_ALPHA_DEG_S2;
    values.pre_mm = IN135_PRE_MM;
    values.post_mm = IN135_POST_MM;
  } else if (turn == RUN_FAST_TURN_OUT45) {
    values.angle_deg = 45.0f;
    values.design_speed_mm_s = OUT45_SPEED_MM_S;
    values.omega_deg_s = OUT45_OMEGA_DEG_S;
    values.alpha_deg_s2 = OUT45_ALPHA_DEG_S2;
    values.pre_mm = OUT45_PRE_MM;
    values.post_mm = OUT45_POST_MM;
  } else if (turn == RUN_FAST_TURN_OUT135) {
    values.angle_deg = 135.0f;
    values.design_speed_mm_s = OUT135_SPEED_MM_S;
    values.omega_deg_s = OUT135_OMEGA_DEG_S;
    values.alpha_deg_s2 = OUT135_ALPHA_DEG_S2;
    values.pre_mm = OUT135_PRE_MM;
    values.post_mm = OUT135_POST_MM;
  } else if (turn == RUN_FAST_TURN_V90) {
    values.angle_deg = 90.0f;
    values.design_speed_mm_s = V90_SPEED_MM_S;
    values.omega_deg_s = V90_OMEGA_DEG_S;
    values.alpha_deg_s2 = V90_ALPHA_DEG_S2;
    values.pre_mm = V90_PRE_MM;
    values.post_mm = V90_POST_MM;
  } else {
    /* 大回り 90°（RUN_FAST_TURN_BIG90） */
    values.angle_deg = 90.0f;
    values.design_speed_mm_s = BIG90_SPEED_MM_S;
    values.omega_deg_s = BIG90_OMEGA_DEG_S;
    values.alpha_deg_s2 = BIG90_ALPHA_DEG_S2;
    values.pre_mm = BIG90_PRE_MM;
    values.post_mm = BIG90_POST_MM;
  }
  return values;
}

/* 組 2（吸引 5V で、滑り始めの 8 割まで。2026-12-14）のターン turn の値を、config/turn_params.h・config/turn_tuning.h の SET2_… から取り出す */
static fast_turn_values_t fast_turn_values_set2(run_fast_turn_t turn)
{
  fast_turn_values_t values;
  if (turn == RUN_FAST_TURN_BIG180) {
    values.angle_deg = 180.0f;
    values.design_speed_mm_s = SET2_BIG180_SPEED_MM_S;
    values.omega_deg_s = SET2_BIG180_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_BIG180_ALPHA_DEG_S2;
    values.pre_mm = SET2_BIG180_PRE_MM;
    values.post_mm = SET2_BIG180_POST_MM;
  } else if (turn == RUN_FAST_TURN_IN45) {
    values.angle_deg = 45.0f;
    values.design_speed_mm_s = SET2_IN45_SPEED_MM_S;
    values.omega_deg_s = SET2_IN45_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_IN45_ALPHA_DEG_S2;
    values.pre_mm = SET2_IN45_PRE_MM;
    values.post_mm = SET2_IN45_POST_MM;
  } else if (turn == RUN_FAST_TURN_IN135) {
    values.angle_deg = 135.0f;
    values.design_speed_mm_s = SET2_IN135_SPEED_MM_S;
    values.omega_deg_s = SET2_IN135_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_IN135_ALPHA_DEG_S2;
    values.pre_mm = SET2_IN135_PRE_MM;
    values.post_mm = SET2_IN135_POST_MM;
  } else if (turn == RUN_FAST_TURN_OUT45) {
    values.angle_deg = 45.0f;
    values.design_speed_mm_s = SET2_OUT45_SPEED_MM_S;
    values.omega_deg_s = SET2_OUT45_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_OUT45_ALPHA_DEG_S2;
    values.pre_mm = SET2_OUT45_PRE_MM;
    values.post_mm = SET2_OUT45_POST_MM;
  } else if (turn == RUN_FAST_TURN_OUT135) {
    values.angle_deg = 135.0f;
    values.design_speed_mm_s = SET2_OUT135_SPEED_MM_S;
    values.omega_deg_s = SET2_OUT135_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_OUT135_ALPHA_DEG_S2;
    values.pre_mm = SET2_OUT135_PRE_MM;
    values.post_mm = SET2_OUT135_POST_MM;
  } else if (turn == RUN_FAST_TURN_V90) {
    values.angle_deg = 90.0f;
    values.design_speed_mm_s = SET2_V90_SPEED_MM_S;
    values.omega_deg_s = SET2_V90_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_V90_ALPHA_DEG_S2;
    values.pre_mm = SET2_V90_PRE_MM;
    values.post_mm = SET2_V90_POST_MM;
  } else {
    /* 大回り 90°（RUN_FAST_TURN_BIG90） */
    values.angle_deg = 90.0f;
    values.design_speed_mm_s = SET2_BIG90_SPEED_MM_S;
    values.omega_deg_s = SET2_BIG90_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET2_BIG90_ALPHA_DEG_S2;
    values.pre_mm = SET2_BIG90_PRE_MM;
    values.post_mm = SET2_BIG90_POST_MM;
  }
  return values;
}

/* 組 3（吸引 7V で、滑り始めの 8 割まで。2026-12-14）のターン turn の値を、config/turn_params.h・config/turn_tuning.h の SET3_… から取り出す */
static fast_turn_values_t fast_turn_values_set3(run_fast_turn_t turn)
{
  fast_turn_values_t values;
  if (turn == RUN_FAST_TURN_BIG180) {
    values.angle_deg = 180.0f;
    values.design_speed_mm_s = SET3_BIG180_SPEED_MM_S;
    values.omega_deg_s = SET3_BIG180_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_BIG180_ALPHA_DEG_S2;
    values.pre_mm = SET3_BIG180_PRE_MM;
    values.post_mm = SET3_BIG180_POST_MM;
  } else if (turn == RUN_FAST_TURN_IN45) {
    values.angle_deg = 45.0f;
    values.design_speed_mm_s = SET3_IN45_SPEED_MM_S;
    values.omega_deg_s = SET3_IN45_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_IN45_ALPHA_DEG_S2;
    values.pre_mm = SET3_IN45_PRE_MM;
    values.post_mm = SET3_IN45_POST_MM;
  } else if (turn == RUN_FAST_TURN_IN135) {
    values.angle_deg = 135.0f;
    values.design_speed_mm_s = SET3_IN135_SPEED_MM_S;
    values.omega_deg_s = SET3_IN135_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_IN135_ALPHA_DEG_S2;
    values.pre_mm = SET3_IN135_PRE_MM;
    values.post_mm = SET3_IN135_POST_MM;
  } else if (turn == RUN_FAST_TURN_OUT45) {
    values.angle_deg = 45.0f;
    values.design_speed_mm_s = SET3_OUT45_SPEED_MM_S;
    values.omega_deg_s = SET3_OUT45_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_OUT45_ALPHA_DEG_S2;
    values.pre_mm = SET3_OUT45_PRE_MM;
    values.post_mm = SET3_OUT45_POST_MM;
  } else if (turn == RUN_FAST_TURN_OUT135) {
    values.angle_deg = 135.0f;
    values.design_speed_mm_s = SET3_OUT135_SPEED_MM_S;
    values.omega_deg_s = SET3_OUT135_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_OUT135_ALPHA_DEG_S2;
    values.pre_mm = SET3_OUT135_PRE_MM;
    values.post_mm = SET3_OUT135_POST_MM;
  } else if (turn == RUN_FAST_TURN_V90) {
    values.angle_deg = 90.0f;
    values.design_speed_mm_s = SET3_V90_SPEED_MM_S;
    values.omega_deg_s = SET3_V90_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_V90_ALPHA_DEG_S2;
    values.pre_mm = SET3_V90_PRE_MM;
    values.post_mm = SET3_V90_POST_MM;
  } else {
    /* 大回り 90°（RUN_FAST_TURN_BIG90） */
    values.angle_deg = 90.0f;
    values.design_speed_mm_s = SET3_BIG90_SPEED_MM_S;
    values.omega_deg_s = SET3_BIG90_OMEGA_DEG_S;
    values.alpha_deg_s2 = SET3_BIG90_ALPHA_DEG_S2;
    values.pre_mm = SET3_BIG90_PRE_MM;
    values.post_mm = SET3_BIG90_POST_MM;
  }
  return values;
}

/* 今の組（s_turn_set）のターン turn の値 */
static fast_turn_values_t fast_turn_values(run_fast_turn_t turn)
{
  if (s_turn_set == 2) {
    return fast_turn_values_set2(turn);
  }
  if (s_turn_set == 3) {
    return fast_turn_values_set3(turn);
  }
  return fast_turn_values_set1(turn);
}

/* 大回り・斜めのターンで使う、ターンの値の組を選ぶ（1：ゆるいターン 800mm/s・きついターン 600mm/s、
 * 2：吸引 5V で滑り始めの 8 割まで、3：吸引 7V で滑り始めの 8 割まで。2026-12-14 に 6 組から 3 組にした）。
 * 1〜3 のほかを渡したときは組 1 にする。最短走行（sys/shortest.c）は、走り終わったら組 1 に戻す */
void run_fast_set_turn_set(int set)
{
  if (set == 2) {
    s_turn_set = 2;
  } else if (set == 3) {
    s_turn_set = 3;
  } else {
    s_turn_set = 1;
  }
}

/* 今の組の、ターン turn を曲がる速さ [mm/s]（config/turn_params.h の *_SPEED_MM_S。ターンの調整（モード3）・最短走行で使う） */
float run_fast_turn_speed_mm_s(run_fast_turn_t turn)
{
  return fast_turn_values(turn).design_speed_mm_s;
}

/* 大回り・斜めのターンを 1 つ、速さ speed_mm_s で走る（is_left が true なら左）。その速さで走っているところから呼ぶ。
 * 速さは、そのターンの速さ（run_fast_turn_speed_mm_s()）以下にする。遅いときは同じ形で曲がる（fast_turn() のコメント）。
 * 後距離では、加速度 post_accel_mm_s2 で速さを end_speed_mm_s まで変える（変えないときは end_speed_mm_s に speed_mm_s を渡す）。
 * 始める位置と終わる位置は、config/turn_params.h の先頭のコメントと test/test_turn.c の表 */
void run_fast_turn(run_fast_turn_t turn, bool is_left, float speed_mm_s, float end_speed_mm_s, float post_accel_mm_s2)
{
  fast_turn(speed_mm_s, end_speed_mm_s, post_accel_mm_s2, fast_turn_values(turn), is_left, turn);
}

/* 今の組の、ターン turn の後距離 [mm]（config/turn_tuning.h の *_POST_MM。最短走行が、後距離で変えられる速さを計算するのに使う） */
float run_fast_turn_post_mm(run_fast_turn_t turn)
{
  return fast_turn_values(turn).post_mm;
}

/* ターンの速さで走っている → 探索と同じスラロームで左 90° */
void run_fast_turn_left(void)
{
  s_side_offset_ready = false;  /* 直前の直進で測った横のずれは、大回り 90° でしか使わない */
  slalom(SLALOM_ANGLE_DEG, 0.0f);
}

/* ターンの速さで走っている → 探索と同じスラロームで右 90° */
void run_fast_turn_right(void)
{
  s_side_offset_ready = false;  /* 直前の直進で測った横のずれは、大回り 90° でしか使わない */
  slalom(-SLALOM_ANGLE_DEG, 0.0f);
}

/* distance_mm 進みながら止まり、モーターの出力を 0 にして、ログを止める（run_fast_stop・run_fast_diag_stop の中身） */
static void stop_after(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
  if (!failsafe_is_stopped()) {
    trajectory_start_straight(distance_mm, max_speed_mm_s, 0.0f, accel_mm_s2);
    wait_until_done();
  }
  if (!failsafe_is_stopped()) {
    timebase_wait_ms(STOP_SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  }
  control_stop();
  control_set_wall_control(false);
  log_stop();
}

/* distance_mm 進みながら止まり（max_speed_mm_s まで速くしてもよい）、モーターの出力を 0 にして、ログを止める。
 * 横の壁に沿って走る補正は入れる */
void run_fast_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
  control_set_wall_control(true);
  stop_after(distance_mm, max_speed_mm_s, accel_mm_s2);
}

/* 広いところで distance_mm 進みながら止まる（ターンの調整。run_fast_stop と同じだが、横の壁に沿う補正は入れない。
 * run_fast_end_open_area() のあとなら、向きも戻さない） */
void run_fast_open_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
  control_set_wall_control(false);
  control_set_heading_hold_without_walls(s_open_area);
  stop_after(distance_mm, max_speed_mm_s, accel_mm_s2);
  control_set_heading_hold_without_walls(false);
}

/* 斜めに distance_mm 進みながら止まる（run_fast_stop と同じ。横の壁に沿って走る補正のかわりに、斜めの補正を入れる） */
void run_fast_diag_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
  set_on_diagonal(true);
  stop_after(distance_mm, max_speed_mm_s, accel_mm_s2);
  set_on_diagonal(false);
}
