/*
 * run.h
 * 機体を動かす（直進・スラローム・止まる・発進など）
 *
 * 中身は run.c（2026-10-24 に作った。横の壁に沿う補正と前壁合わせも入っている）。探索（sys/explore.c）が使う動き。
 * PC のテストでは、test/test_maze.c の中の「仮の機体」がこの関数を持っている。
 *
 * ■ 探索の動き（探索の速さ、吸引なし）
 * 機体は、次の 2 つの状態のどちらかにいる（sys/explore.c、maze/search.c と同じ考え方）。
 *   走っている  ：区画の入口の辺を、探索の速さで通るところ。ここでセンサがその区画の前・左・右の壁を見る
 *   止まっている：区画の真ん中で止まっている
 *
 *   run_search_start()            スタート区画から走り出し、北隣の区画 (0, 1) の入口の辺まで進む
 *   run_search_straight()         走っている → 1 区画まっすぐ進み、次の区画の入口の辺へ（false を返す）。
 *                                 進み始めてすぐ前の壁を読み直し、壁があれば、今の区画の真ん中で止まって true を返す
 *                                 （入口で前の壁を見落としたとき。2026-12-21。config/run_params.h の FRONT_RECHECK_*）
 *   run_search_known_straight(n)  走っている → 見たことのある区画を n 区画まっすぐ速く進み、その先の区画の入口の辺へ
 *                                 （既知区間加速。探索の速さで着く）
 *   run_search_turn_left()        走っている → スラロームで左 90°（区画の中で曲がり、左の区画の入口の辺へ）
 *   run_search_turn_right()       走っている → スラロームで右 90°
 *   run_search_stop_at_center()   走っている → 今入った区画の真ん中で止まる
 *   run_search_align_to_side(左)  止まっている → 横の壁のほうへ 90° 回って前壁合わせをし、元の向きに戻って止まる
 *                                 （横壁合わせ。横の壁が近すぎたときに sys/explore.c が使う）
 *   run_search_go_from_center()   止まっている → 前に壁があれば前壁合わせをし、その場で向きを変えて発進し、
 *                                 次の区画の入口の辺へ（U ターンは「止まる」と「後ろを向いて発進」でできている）
 *   run_search_turn_back_at_center()  止まっている → 前壁合わせ・左 90°・前壁合わせ・左 90° で反対を向いて止まる
 *                                 （スタート区画に戻ったとき、次にすぐスタートできるように北を向く。2026-11-10。
 *                                 最短走行でゴールに止まったとき、入ってきた向きを向くのにも使う。2026-11-11）
 *   run_search_back_to_wall()     止まっている → まっすぐ後ろへゆっくり下がり、お尻を後ろの壁に押し当てて止まる
 *                                 （北を向いたあとに使う。走り出す前の置き方と同じになる。2026-11-10）
 *
 * ■ 中身（run.c）を作るときに守ること（sys/explore.c と、test/test_maze.c の「仮の機体」はこれを前提にしている）
 *   1. 走っているあいだの動き（直進・スラローム）は、次の区画の入口の辺に着いたところで戻る。
 *      機体は探索の速さのまま進み続け、次の動きを頼まれるまで、まっすぐ進む。
 *      呼んだ側は、戻ってから次の動きを頼むまでのあいだに、壁の記録と歩数マップの計算をする（短くする）
 *   2. run_search_stop_at_center() は、真ん中で止まったあと、モーターの出力を 0 にしてから戻る。
 *      run_search_straight() が前の壁を読み直して止まったとき（true を返すとき）も同じ
 *      （このあと Flash に保存すると CPU が 1〜2 秒止まるが、出力が 0 なので機体は動かない）
 *   3. フェイルセーフで止まったときは、動きの途中でも戻ってくる（呼んだ側が failsafe_is_stopped() で調べる）。
 *      フェイルセーフで止まっているあいだに呼ばれたら、モーターを動かさず、何も待たずにすぐ戻る
 */
#ifndef CTRL_RUN_H
#define CTRL_RUN_H

#include <stdbool.h>
#include <stdint.h>

/* 止まっているところから発進するときの向きの変え方 */
typedef enum {
  RUN_TURN_NONE,   /* 向きを変えずに発進する */
  RUN_TURN_LEFT,   /* その場で左に 90° 回ってから発進する */
  RUN_TURN_RIGHT,  /* その場で右に 90° 回ってから発進する */
  RUN_TURN_BACK,   /* その場で左に 90° を 2 回回ってから発進する（U ターン。回るたびに、前に壁があれば前壁合わせ） */
} run_turn_t;

void run_search_start(void);
bool run_search_straight(void);
void run_search_known_straight(int cells);
void run_search_turn_left(void);
void run_search_turn_right(void);
void run_search_stop_at_center(void);
void run_search_go_from_center(run_turn_t turn);
void run_search_turn_back_at_center(void);
void run_search_back_to_wall(void);
void run_search_align_to_side(bool is_left);

/* 最短走行（モード1 は sys/shortest.c、モード3 のターンの調整は sys/turn_test.c）の動き。
 *   run_fast_start()                                  制御とログを始める（動かない）
 *   run_fast_straight(距離, 最高速, 終わりの速さ, 加速度, 始める位置)
 *                                                     直進（止まっているところからでもよい）。横の壁に沿う補正を入れる。
 *                                                     始める位置は、うしろの区画の境目から何 mm 先か（壁切れに使う）
 *   run_fast_diag_straight(…)                         斜めの直進（同じ。横の壁に沿う補正のかわりに、斜めの補正を入れる）
 *   run_fast_turn_left()・_right()                     探索の速さ（300mm/s）で、小回りのスラローム 90°
 *   run_fast_turn(ターン, 左なら true, 速さ, 後距離の終わりの速さ, 後距離の加速度)
 *                                                     大回り・斜めのターン（そのターンの速さ以下。遅くても同じ形で曲がる）。
 *                                                     後距離では、速さを「後距離の終わりの速さ」まで変える（2026-12-20）
 *   run_fast_turn_post_mm(ターン)                     そのターンの後距離（config/turn_tuning.h の *_POST_MM）
 *   run_fast_turn_speed_mm_s(ターン)                  そのターンを曲がる速さ（config/turn_params.h の *_SPEED_MM_S）
 *   run_fast_set_turn_set(組)                         ターンの値の組を選ぶ（1〜3。中身は config/turn_params.h の「■ ターンの組」。はじめは 1）
 *   run_fast_set_turn_landmarks(左の目印, 右の目印)    次の正面から入るターン（大回り 90°・180°、斜め入り 45°・135°）の前距離で、
 *                                                     左右それぞれ、どの目印を見るか（地図から決める。sys/shortest.c）。
 *                                                     そのターンで使ったら「目印なし」に戻る
 *   run_fast_stop(距離, 最高速, 加速度)                進みながら止まり、モーターの出力を 0 にして、ログを止める
 *   run_fast_diag_stop(…)                             斜めに進みながら止まる（同じ。横の壁に沿う補正のかわりに、斜めの補正を入れる）
 *   run_fast_set_diag_correction(入れるなら true)      斜めの直進で、斜めの補正を入れるか（ふつうは入れる。ターンの調整では入れない）
 * ターンの調整（壁のない広いところで走る）だけで使うもの：
 *   run_fast_start_open_area(斜めに置くなら true)       run_fast_start() と同じ。このあとの直進では、壁を見ないで向きを迷路の向きに戻す
 *   run_fast_open_straight(…)・run_fast_open_stop(…)    横の壁に沿う補正を入れない直進・止まる（run_fast_straight・run_fast_stop と同じ引数。
 *                                                     run_fast_straight の「始める位置」はない）
 *   run_fast_end_open_area()                          このあとの直進では、向きを戻すのをやめる（ターンのあとの止まるところ）
 * フェイルセーフで止まったときは、探索と同じく、すぐに戻る */

/* 大回り・斜めのターン（始めと終わりの位置は config/turn_params.h の先頭のコメント） */
typedef enum {
  RUN_FAST_TURN_BIG90,   /* 大回り 90°：区画のまん中 → 区画のまん中 */
  RUN_FAST_TURN_BIG180,  /* 大回り 180°：区画のまん中 → 区画のまん中（反対向き） */
  RUN_FAST_TURN_IN45,    /* 斜め入り 45°：区画のまん中 → 壁の辺のまん中（斜め） */
  RUN_FAST_TURN_IN135,   /* 斜め入り 135° */
  RUN_FAST_TURN_OUT45,   /* 斜め出 45°：壁の辺のまん中（斜め） → 区画のまん中 */
  RUN_FAST_TURN_OUT135,  /* 斜め出 135° */
  RUN_FAST_TURN_V90,     /* V90°：壁の辺のまん中（斜め） → 壁の辺のまん中（斜め） */
} run_fast_turn_t;

/* 正面から入るターンの前距離で見る、曲がる区画の前の境目の横の目印（TURN_PRE_PLAN.md） */
typedef enum {
  RUN_LANDMARK_NONE,      /* 目印なし（その側は見ない） */
  RUN_LANDMARK_WALL_END,  /* 壁の終わり（曲がる区画にはその側の壁があり、次の区画にはない） */
  RUN_LANDMARK_PILLAR,    /* 柱だけ（曲がる区画にも次の区画にも、その側の壁がない） */
} run_landmark_t;

void run_fast_start(void);
void run_fast_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2,
                       float start_in_cell_mm);
void run_fast_diag_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2);
void run_fast_turn_left(void);
void run_fast_turn_right(void);
void run_fast_turn(run_fast_turn_t turn, bool is_left, float speed_mm_s, float end_speed_mm_s, float post_accel_mm_s2);
void run_fast_set_turn_landmarks(run_landmark_t left, run_landmark_t right);
float run_fast_turn_post_mm(run_fast_turn_t turn);
float run_fast_turn_speed_mm_s(run_fast_turn_t turn);
void run_fast_set_turn_set(int set);
void run_fast_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2);
void run_fast_diag_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2);
void run_fast_set_diag_correction(bool on);
void run_fast_start_open_area(bool start_on_diagonal);
void run_fast_open_straight(float distance_mm, float max_speed_mm_s, float end_speed_mm_s, float accel_mm_s2);
void run_fast_open_stop(float distance_mm, float max_speed_mm_s, float accel_mm_s2);
void run_fast_end_open_area(void);

/* 走っているあいだに、動きが戻ってから次の動きを頼まれるまでの、いちばん長かった時間 [µs]（発進してから）。
 * 探索の計算が長すぎないかを確かめる（300mm/s では 1ms で 0.3mm 進む）。モード7 No.1 で出す */
uint32_t run_get_longest_wait_us(void);

/* 探索の前壁補正（run.c の先頭のコメント）を測った回数と、量の平均・いちばん小さい・大きい値 [mm]（上限をかける前の量）。モード7 No.1 で出す */
int run_get_front_correction_count(void);
float run_get_front_correction_average_mm(void);
float run_get_front_correction_min_mm(void);
float run_get_front_correction_max_mm(void);

/* 前壁補正の 1 回ごとの記録（最初の 40 回まで）。量と、そのときまでに走った距離 [mm]（探索を始めてから）。モード7 No.1 で出す */
int run_get_front_correction_list_count(void);
float run_get_front_correction_list_mm(int index);
float run_get_front_correction_list_traveled_mm(int index);

/* 前壁合わせ（止まっているときに呼ぶ）。合うまで直す（上限 ALIGN_TIME_MAX_MS）。合ったら true（2026-12-16。run.c） */
bool run_front_align(void);

/* 前壁合わせの記録（走り始めるたびに 0 に戻す。モード7 No.1 で出す）：回数、合わずに終わった回数、
 * そのうち動いてよい距離の端で止まってあきらめた回数（2026-12-18）、いちばん長くかかった時間 [ms]、
 * 終わったときのずれのいちばん大きいもの（前の壁との距離 [mm]、左前と右前の距離の差 [mm]） */
void run_clear_align_record(void);
int run_get_align_count(void);
int run_get_align_timeout_count(void);
int run_get_align_limit_count(void);
uint32_t run_get_align_longest_ms(void);
float run_get_align_worst_distance_mm(void);
float run_get_align_worst_angle_mm(void);

/* 壁切れ（探索・最短走行。run.c の先頭のコメント）の 1 回ごとの記録（最初の 40 回まで。モード7 No.1 で出す）：
 * いちばん近い区画の境目からのずれ [mm]（+ なら思っているより手前）、そのときの目標の速さ [mm/s]、走った距離 [mm]（走り始めてから）、
 * 目標の位置からの遅れ [mm]（ずれからは引いてある）、左のセンサか、柱だけか（壁の終わりなら false）、位置を直すのに使えたか */
int run_get_edge_count(void);
float run_get_edge_error_mm(int index);
float run_get_edge_speed_mm_s(int index);
float run_get_edge_traveled_mm(int index);
float run_get_edge_lag_mm(int index);
bool run_get_edge_is_left(int index);
bool run_get_edge_is_pillar(int index);
bool run_get_edge_used(int index);

/* 斜めから入るターン（斜め出 45°・135°、V90）の、曲がる側の柱を通りすぎてから曲がり始めるまでの記録（2026-12-18。
 * 最初の 40 回まで。モード7 No.1 で出す）：どのターンか、左に曲がったか、柱を見つけていたか、柱を通りすぎてから曲がり始めるまでに
 * 進んだ距離 [mm]、曲がり始めたときまでに走った距離 [mm]（走り始めてから）、そのときの目標の速さ [mm/s]、
 * 柱を待って前距離より多く進んだ距離 [mm] */
int run_get_pass_count(void);
run_fast_turn_t run_get_pass_turn(int index);
bool run_get_pass_is_left(int index);
bool run_get_pass_found(int index);
float run_get_pass_before_turn_mm(int index);
float run_get_pass_traveled_mm(int index);
float run_get_pass_speed_mm_s(int index);
float run_get_pass_waited_mm(int index);

/* 正面から入るターン（大回り 90°・180°、斜め入り 45°・135°）の、壁切れで前距離を直した記録（2026-12-18。
 * 走り始めるたびに 0 に戻す。モード7 No.1 で出す）。index は 0 から run_get_pre_count() − 1 まで */
int run_get_pre_count(void);
run_fast_turn_t run_get_pre_turn(int index);
bool run_get_pre_is_left(int index);
float run_get_pre_changed_mm(int index);   /* 前距離を変えた量 [mm]（+ なら長くした） */
bool run_get_pre_front_found(int index);   /* 曲がる区画の前の境目の目印を、曲がり始める前に使えたか */
bool run_get_pre_waited(int index);        /* 目印を待って、前距離を長くしたか */
bool run_get_pre_wait_skipped(int index);  /* 目印を見つけないまま曲がり始めの位置に来たが、もう通りすぎていそうなので待たなかったか（2026-12-25） */
run_landmark_t run_get_pre_landmark_left(int index);   /* 左で見た目印（地図で決めたもの。2026-12-25） */
run_landmark_t run_get_pre_landmark_right(int index);  /* 右で見た目印 */
float run_get_pre_traveled_mm(int index);  /* 曲がり始めたときまでに走った距離 [mm] */
float run_get_pre_speed_mm_s(int index);   /* そのときの目標の速さ [mm/s] */

/* 探索の 1 区画の直進で、前の壁を読み直して止まった記録（2026-12-21。config/run_params.h の FRONT_RECHECK_*。
 * 走り始めるたびに 0 に戻す。モード7 No.1 で出す）。count は止まった回数、list_count は記録した数（最初の 10 回まで）。
 * index は 0 から run_get_front_recheck_list_count() − 1 まで */
int run_get_front_recheck_count(void);
int run_get_front_recheck_list_count(void);
float run_get_front_recheck_traveled_mm(int index);    /* 止まると決めたときまでに走った距離 [mm] */
float run_get_front_recheck_position_mm(int index);    /* そのとき、区画の入口の辺から何 mm 進んでいたか */
float run_get_front_recheck_front_mm(int index);       /* そのときの、前の壁までの距離 [mm] */
float run_get_front_recheck_correction_mm(int index);  /* 止まる位置を直した量 [mm]（+ なら長く進んだ。上限をかける前） */

/* 大回り 90°（最短走行）と探索のスラロームの後距離を、曲がる前の横のずれで変えた記録（2026-12-21。
 * config/run_params.h の TURN_POST_SIDE_*。走り始めるたびに 0 に戻す。モード7 No.1 で出す）。
 * index は 0 から run_get_post_side_count() − 1 まで */
int run_get_post_side_count(void);
bool run_get_post_side_is_search(int index);     /* 探索のスラロームか（false なら最短走行の大回り 90°） */
bool run_get_post_side_is_left(int index);
bool run_get_post_side_measured(int index);      /* 直前の直進で、横のずれを測れたか */
float run_get_post_side_offset_mm(int index);    /* 測った横のずれ [mm]（+ なら、区画のまん中より左にいた） */
float run_get_post_side_changed_mm(int index);   /* 後距離を変えた量 [mm]（+ なら長くした。測れなければ 0） */
float run_get_post_side_traveled_mm(int index);  /* そのターンを始めたときまでに走った距離 [mm] */

/* 前壁補正を測ったときの、くわしい様子（1 回ごと。最初の 40 回まで）。2026-11-03 に足した。
 * 止めて測ると合っているのに、走っていると大きくずれる場所があったので、そのとき何が起きていたかを見る */
typedef struct {
  float front_left_mm;   /* 左前のセンサから求めた、前の壁までの距離 [mm] */
  float front_right_mm;  /* 右前のセンサから求めた、前の壁までの距離 [mm] */
  float side_left_mm;    /* 左の壁までの距離 [mm]（区画のまん中で 42） */
  float side_right_mm;   /* 右の壁までの距離 [mm] */
  float overrun_mm;      /* 入口の辺から、もう進んでいた距離 [mm]（測った量に足している分） */
  float speed_mm_s;      /* そのときの速さ [mm/s]（エンコーダ） */
  float yaw_deg;         /* 区画の向き（探索を始めた向きから 90° ごと）に対する、機体の向きのずれ [deg]（左回りが +） */
} run_front_detail_t;
run_front_detail_t run_get_front_correction_detail(int index);

#endif /* CTRL_RUN_H */
