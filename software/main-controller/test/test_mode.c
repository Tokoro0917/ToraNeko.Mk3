/*
 * test_mode.c
 * モード選択と操作（sys/mode.c、sys/ui.c、sys/goal.c）の PC 上でのテスト。実機がなくても動く
 *
 * ビルドと実行（このフォルダで）:  make
 *
 * ■ しくみ
 * mode.c・ui.c・goal.c が使う関数（時計、LED、タイヤ、スイッチ、前センサの手、Flash、探索、ログ出力、センサ値の表示、
 * フェイルセーフの解除）を、ここで仮に作る。
 *   - 時計：timebase_wait_ms() が呼ばれると、その分だけ仮の時計を進める
 *   - 入力：「何 ms に、タイヤを何段回す・スイッチを押す・手をかざす」という予定を先に作っておき、
 *           仮の時計がその時刻を過ぎたら入力を変える
 *   - LED：点けた・消した時刻を全部覚えておき、あとで「この時刻にどの LED が点いていたか」を調べる
 *   - 探索：explore_run() は走らずに、呼ばれた時刻と中身を覚えて、決めておいた結果を返す
 *   - ログ出力・フェイルセーフの解除：何もせずに、呼ばれたことを覚える
 *
 * ■ テストの内容
 *   1. LED の表し方（モードと No.、ゴールの値）
 *   2. 入力の読み方（タイヤの段、スイッチのチャタリング）
 *   3. ゴール（電源を入れたときに Flash から読む、使える位置か）
 *   4. モードを選んで、スタートして、探索を呼ぶまで（LED の表示と時刻、走り終わったら「うまくいった」、走ったあとも同じモード・No.）
 *   5. No.0 では決定しない、モードと No. は一周する、スタート待ちでの選び直し、前センサの手のチャタリング、
 *      フェイルセーフ（点滅、スイッチで解除、ロード中）、道がなくなった
 *   6. ログ出力（終わったら「うまくいった」）、ゴールの位置の入力（使えない位置のときは x に戻る）、迷路呼び出し、
 *      センサ値の表示（スタート待ちをしない）、エンコーダの歪みを測る・直進・その場 180° 旋回・スラローム 90°（スタート待ちのあとに呼ぶ）
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ctrl/wall_ctrl.h"
#include "drv/encoder.h"
#include "drv/led.h"
#include "drv/switch.h"
#include "drv/timebase.h"
#include "sys/explore.h"
#include "sys/failsafe.h"
#include "sys/flash.h"
#include "sys/goal.h"
#include "sys/mode.h"
#include "sys/output.h"
#include "sys/shortest.h"
#include "sys/ui.h"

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
 * 仮の時計と、入力の予定
 * ------------------------------------------------------------------------- */

static uint32_t s_now_ms = 0;          /* 仮の時計 [ms] */

/* モード選択に戻るときに出す「ロード中」の長さ [ms]（7 個 × 0.15 秒）。mode_run_once() は最後にこれを出してから戻る */
#define LOADING_MS 1050
static uint32_t s_time_limit_ms = 0;   /* これを過ぎたら、終わらないとみなしてテストをやめる */

/* 入力の種類 */
typedef enum {
  INPUT_LEFT_COUNT,   /* 左タイヤを value カウント回す */
  INPUT_RIGHT_COUNT,  /* 右タイヤを value カウント回す */
  INPUT_SWITCH,       /* スイッチを押す（value = 1）・離す（0） */
  INPUT_HAND,         /* 前センサに手をかざす（value = 1）・離す（0） */
} input_kind_t;

/* 入力の予定 1 つ */
typedef struct {
  uint32_t time_ms;
  input_kind_t kind;
  int value;
} input_event_t;

#define EVENT_MAX 200
static input_event_t s_events[EVENT_MAX];  /* 時刻の早い順に並べておく */
static int s_event_count = 0;
static int s_event_next = 0;               /* 次に使う予定 */

/* 今の入力 */
static int32_t s_left_count = 0;
static int32_t s_right_count = 0;
static bool s_switch = false;
static bool s_hand = false;

/* 予定を 1 つ足す。時刻の早い順になるように、後ろから入れる場所を探して入れる */
static void add_event(uint32_t time_ms, input_kind_t kind, int value)
{
  if (s_event_count >= EVENT_MAX) {
    printf("  予定が多すぎる\n");
    exit(1);
  }
  int i = s_event_count;
  while (i > 0 && s_events[i - 1].time_ms > time_ms) {
    s_events[i] = s_events[i - 1];
    i = i - 1;
  }
  s_events[i].time_ms = time_ms;
  s_events[i].kind = kind;
  s_events[i].value = value;
  s_event_count = s_event_count + 1;
}

/* 予定を作る道具 */
static void rotate_left_at(uint32_t time_ms, int steps)
{
  add_event(time_ms, INPUT_LEFT_COUNT, steps * UI_TIRE_COUNT_PER_STEP);
}

static void rotate_right_at(uint32_t time_ms, int steps)
{
  add_event(time_ms, INPUT_RIGHT_COUNT, steps * UI_TIRE_COUNT_PER_STEP);
}

static void press_switch_at(uint32_t time_ms)
{
  add_event(time_ms, INPUT_SWITCH, 1);
  add_event(time_ms + 100, INPUT_SWITCH, 0);
}

/* time_ms にスイッチを押し、duration_ms のあいだ押し続けてから離す */
static void hold_switch_at(uint32_t time_ms, uint32_t duration_ms)
{
  add_event(time_ms, INPUT_SWITCH, 1);
  add_event(time_ms + duration_ms, INPUT_SWITCH, 0);
}

static void hand_at(uint32_t time_ms, uint32_t duration_ms)
{
  add_event(time_ms, INPUT_HAND, 1);
  add_event(time_ms + duration_ms, INPUT_HAND, 0);
}

/* 仮の時計が過ぎた予定を、入力に反映する */
static void apply_events(void)
{
  while (s_event_next < s_event_count && s_events[s_event_next].time_ms <= s_now_ms) {
    input_event_t event = s_events[s_event_next];
    if (event.kind == INPUT_LEFT_COUNT) {
      s_left_count = s_left_count + event.value;
    } else if (event.kind == INPUT_RIGHT_COUNT) {
      s_right_count = s_right_count + event.value;
    } else if (event.kind == INPUT_SWITCH) {
      s_switch = (event.value == 1);
    } else {
      s_hand = (event.value == 1);
    }
    s_event_next = s_event_next + 1;
  }
}

/* ---------------------------------------------------------------------------
 * 仮の LED（点けた・消した時刻を覚えておく）
 * ------------------------------------------------------------------------- */

typedef struct {
  uint32_t time_ms;
  uint8_t num;
  bool on;
} led_change_t;

#define LED_CHANGE_MAX 20000
static led_change_t s_led_changes[LED_CHANGE_MAX];
static int s_led_change_count = 0;
static bool s_led_on[LED_COUNT + 1];  /* [1]〜[7] を使う */

/* time_ms の時点で、LED1〜LED7 が点いていたかを "1"（点）と "0"（消）の 7 文字で返す（左が LED1） */
static const char *leds_at(uint32_t time_ms)
{
  static char pattern[LED_COUNT + 1];
  for (int i = 0; i < LED_COUNT; i++) {
    pattern[i] = '0';
  }
  pattern[LED_COUNT] = '\0';
  for (int i = 0; i < s_led_change_count; i++) {
    if (s_led_changes[i].time_ms > time_ms) {
      break;
    }
    if (s_led_changes[i].on) {
      pattern[s_led_changes[i].num - 1] = '1';
    } else {
      pattern[s_led_changes[i].num - 1] = '0';
    }
  }
  return pattern;
}

/* time_ms の時点の LED が expected（"0110110" など）と同じか調べる */
static void check_leds_at(uint32_t time_ms, const char *expected, const char *message)
{
  const char *actual = leds_at(time_ms);
  if (strcmp(actual, expected) != 0) {
    printf("  %u ms の LED: %s（正しくは %s）\n", time_ms, actual, expected);
  }
  check(strcmp(actual, expected) == 0, message);
}

/* ---------------------------------------------------------------------------
 * 仮の Flash と探索
 * ------------------------------------------------------------------------- */

static bool s_flash_has_goal = false;    /* Flash にゴールが保存されているか */
static int s_flash_goal_x = 0;
static int s_flash_goal_y = 0;
static int s_flash_goal_save_count = 0;
static bool s_flash_has_maze = false;    /* Flash に迷路が保存されているか */
static int s_flash_maze_load_count = 0;
static int s_flash_contest_size = 16;    /* Flash に保存されている大会の迷路の大きさ（保存していなければ 16） */
static int s_flash_contest_save_count = 0;
static bool s_flash_save_fails = false;  /* true なら、ゴールの場所への保存が失敗する（Flash を消せなかったときのまね） */

static int s_failsafe_clear_count = 0;

static int s_output_count = 0;    /* 出力が呼ばれた回数 */
static int s_sensor_view_count = 0;         /* センサ値の表示が呼ばれた回数 */
static uint32_t s_sensor_view_time_ms = 0;  /* センサ値の表示が呼ばれた時刻 [ms] */
static int s_encoder_cal_count = 0;         /* エンコーダの歪みを測るのが呼ばれた回数 */
static int s_sensor_record_count = 0;       /* センサ値の記録（モード5 No.2）が呼ばれた回数 */
static int s_record_print_count = 0;        /* センサ値の記録を出すのが呼ばれた回数 */
static int s_record_print_output_count = 0; /* センサ値の記録を出したときの、出力が呼ばれた回数（出力より前に出すか） */
static int s_straight_count = 0;            /* 直進（モード6 No.1）が呼ばれた回数 */
static int s_pivot_count = 0;               /* その場 180° 旋回（モード2 No.3）が呼ばれた回数 */
static int s_slalom_count = 0;              /* スラローム 90°（モード2 No.1）が呼ばれた回数 */
static int s_along_wall_count = 0;          /* 壁に沿って直進（モード6 No.2）が呼ばれた回数 */
static int s_uturn_count = 0;               /* U ターン（モード2 No.2）が呼ばれた回数 */
static int s_align_count = 0;               /* 壁合わせだけ（モード2 No.4）が呼ばれた回数 */
static int s_result_print_count = 0;        /* 調整の動きの結果を出すのが呼ばれた回数 */
static int s_result_print_output_count = 0; /* そのとき、出力が何回呼ばれていたか（出力より前に出すことを確かめる） */
static int s_output_goal_x = 0;   /* 出力に渡されたゴール */
static int s_output_goal_y = 0;

static explore_result_t s_explore_result = EXPLORE_RESULT_DONE;  /* 探索が返す結果 */
static bool s_shortest_route = true;        /* 最短走行の道があることにするか */
static int s_shortest_count = 0;            /* 最短走行が呼ばれた回数 */
static int s_shortest_number = 0;           /* 最短走行に渡された No. */
static int s_shortest_goal_x = -1;          /* 最短走行に渡されたゴール */
static int s_shortest_goal_y = -1;
static uint32_t s_shortest_time_ms = 0;     /* 最短走行が呼ばれた時刻 */
static int s_explore_count = 0;           /* 探索が呼ばれた回数 */
static explore_type_t s_explore_type = EXPLORE_ROUND_TRIP;
static int s_explore_goal[4];             /* 渡されたゴール（x、y、幅、高さ） */
static uint32_t s_explore_time_ms = 0;    /* 呼ばれた時刻 */

/* テストを始める前に、仮の時計・入力・LED・Flash・探索を最初の状態にする */
static void reset_world(void)
{
  s_now_ms = 0;
  s_time_limit_ms = 100000;
  s_event_count = 0;
  s_event_next = 0;
  s_left_count = 0;
  s_right_count = 0;
  s_switch = false;
  s_hand = false;
  s_led_change_count = 0;
  for (int i = 0; i <= LED_COUNT; i++) {
    s_led_on[i] = false;
  }
  s_flash_has_goal = false;
  s_flash_goal_save_count = 0;
  s_flash_has_maze = false;
  s_flash_maze_load_count = 0;
  s_flash_contest_size = 16;
  s_flash_save_fails = false;
  s_flash_contest_save_count = 0;
  s_failsafe_clear_count = 0;
  s_sensor_view_count = 0;
  s_sensor_view_time_ms = 0;
  s_encoder_cal_count = 0;
  s_sensor_record_count = 0;
  s_record_print_count = 0;
  s_record_print_output_count = 0;
  s_straight_count = 0;
  s_pivot_count = 0;
  s_slalom_count = 0;
  s_along_wall_count = 0;
  s_uturn_count = 0;
  s_align_count = 0;
  s_result_print_count = 0;
  s_result_print_output_count = 0;
  s_output_count = 0;
  s_explore_result = EXPLORE_RESULT_DONE;
  s_explore_count = 0;
  s_shortest_route = true;
  s_shortest_count = 0;
  s_shortest_number = 0;
  s_shortest_goal_x = -1;
  s_shortest_goal_y = -1;
  s_shortest_time_ms = 0;
  s_explore_time_ms = 0;
}

/* ---------------------------------------------------------------------------
 * mode.c・ui.c・goal.c が使う関数（ここで仮に作る）
 * ------------------------------------------------------------------------- */

/* 今の時刻：仮の時計を返す */
uint32_t timebase_get_ms(void)
{
  return s_now_ms;
}

/* 待つ：仮の時計を wait_ms 進めて、その時刻までの入力の予定を反映する。決めた時間を過ぎたら、テストを止める */
void timebase_wait_ms(uint32_t wait_ms)
{
  s_now_ms = s_now_ms + wait_ms;
  apply_events();
  if (s_now_ms > s_time_limit_ms) {
    printf("  失敗: %u ms たっても終わらない（入力の予定が足りないか、待ち続けている）\n", s_now_ms);
    exit(1);
  }
}

/* LED を点ける・消す：変わったときだけ、時刻と一緒に覚える */
void led_set(uint8_t num, bool on)
{
  if (num < 1 || num > LED_COUNT) {
    return;
  }
  if (s_led_on[num] == on) {
    return;  /* 変わらないときは覚えない */
  }
  s_led_on[num] = on;
  if (s_led_change_count < LED_CHANGE_MAX) {
    s_led_changes[s_led_change_count].time_ms = s_now_ms;
    s_led_changes[s_led_change_count].num = num;
    s_led_changes[s_led_change_count].on = on;
    s_led_change_count = s_led_change_count + 1;
  }
}

/* LED を全部消す */
void led_all_off(void)
{
  for (uint8_t num = 1; num <= LED_COUNT; num++) {
    led_set(num, false);
  }
}

/* タイヤが回った量：入力の予定で決めた値を返す */
int32_t encoder_get_left_total(void)
{
  return s_left_count;
}

int32_t encoder_get_right_total(void)
{
  return s_right_count;
}

/* スイッチが押されているか：入力の予定で決めた値を返す */
bool switch_is_pressed(void)
{
  return s_switch;
}

/* 前センサに手がかざされているか：入力の予定で決めた値を返す */
bool wall_ctrl_is_hand_front(void)
{
  return s_hand;
}

/* フェイルセーフの解除：呼ばれた回数を数える */
void failsafe_clear(void)
{
  s_failsafe_clear_count = s_failsafe_clear_count + 1;
}

/* 迷路の読み込み：呼ばれた回数を数え、決めておいた答え（保存した迷路があるか）を返す */
bool flash_load_maze(void)
{
  s_flash_maze_load_count = s_flash_maze_load_count + 1;
  return s_flash_has_maze;
}

/* ゴールの保存：仮の Flash に覚えて、回数を数える。s_flash_save_fails なら、覚えずに false */
bool flash_save_goal(int goal_x, int goal_y)
{
  s_flash_goal_save_count = s_flash_goal_save_count + 1;
  if (s_flash_save_fails) {
    return false;
  }
  s_flash_has_goal = true;
  s_flash_goal_x = goal_x;
  s_flash_goal_y = goal_y;
  return true;
}

/* 大会の迷路の大きさの保存：仮の Flash に覚えて、回数を数える。s_flash_save_fails なら、覚えずに false */
bool flash_save_contest_size(int contest_size)
{
  s_flash_contest_save_count = s_flash_contest_save_count + 1;
  if (s_flash_save_fails) {
    return false;
  }
  s_flash_contest_size = contest_size;
  return true;
}

/* 大会の迷路の大きさの読み込み：仮の Flash に覚えた大きさを返す */
int flash_load_contest_size(void)
{
  return s_flash_contest_size;
}

/* ゴールの読み込み：仮の Flash に覚えたゴールを返す */
bool flash_load_goal(int *goal_x, int *goal_y)
{
  if (!s_flash_has_goal) {
    return false;
  }
  *goal_x = s_flash_goal_x;
  *goal_y = s_flash_goal_y;
  return true;
}

/* 出力：出さずに、呼ばれたことを覚える */
void output_all(int goal_x, int goal_y)
{
  s_output_count = s_output_count + 1;
  s_output_goal_x = goal_x;
  s_output_goal_y = goal_y;
}

/* センサ値の表示：出さずに、呼ばれた時刻を覚える */
void sensor_view_run(void)
{
  s_sensor_view_count = s_sensor_view_count + 1;
  s_sensor_view_time_ms = s_now_ms;
}

/* 会場で合わせるもの（モード7 No.2〜5。sys/venue.c）：測らずに、呼ばれた回数を覚える */
static int s_scale_measure_count = 0;
static int s_reference_measure_count = 0;
static int s_front_reference_measure_count = 0;
static int s_venue_reset_count = 0;
static int s_venue_print_count = 0;
void venue_init(void)
{
}
void venue_measure_scale_run(void)
{
  s_scale_measure_count = s_scale_measure_count + 1;
}
void venue_measure_reference_run(void)
{
  s_reference_measure_count = s_reference_measure_count + 1;
}
void venue_reset_run(void)
{
  s_venue_reset_count = s_venue_reset_count + 1;
}
void venue_measure_front_reference_run(void)
{
  s_front_reference_measure_count = s_front_reference_measure_count + 1;
}
void venue_print(void)
{
  s_venue_print_count = s_venue_print_count + 1;
}

/* 壁までの距離の表示：出さずに、呼ばれた回数と時刻を覚える */
static int s_distance_view_count = 0;
static uint32_t s_distance_view_time_ms = 0;
void sensor_view_distance_run(void)
{
  s_distance_view_count = s_distance_view_count + 1;
  s_distance_view_time_ms = s_now_ms;
}

/* 調整の動きの結果を出す：出さずに、呼ばれたことと、そのときの出力の回数を覚える */
void adjust_print_last_result(void)
{
  s_result_print_count = s_result_print_count + 1;
  s_result_print_output_count = s_output_count;
}

/* 調整の動きの結果を消す：このテストでは何もしない */
void adjust_forget_last_result(void)
{
}

/* U ターン：走らずに、呼ばれたことを覚える */
void adjust_uturn(void)
{
  s_uturn_count = s_uturn_count + 1;
}

/* 壁合わせだけ：動かずに、呼ばれたことを覚える */
void adjust_front_align(void)
{
  s_align_count = s_align_count + 1;
}

/* 壁に沿って直進：走らずに、呼ばれたことを覚える */
void adjust_straight_along_wall(void)
{
  s_along_wall_count = s_along_wall_count + 1;
}

/* スラローム 90°：走らずに、呼ばれたことを覚える */
void adjust_slalom_90(void)
{
  s_slalom_count = s_slalom_count + 1;
}

/* その場 180° 旋回：回らずに、呼ばれたことを覚える */
void adjust_pivot_180(void)
{
  s_pivot_count = s_pivot_count + 1;
}

/* 直進：走らずに、呼ばれたことを覚える */
void adjust_straight(void)
{
  s_straight_count = s_straight_count + 1;
}

/* ジャイロの倍率（モード6 No.7）：測らずに、呼ばれたことを覚える */
static int s_gyro_scale_count = 0;
void adjust_gyro_scale(void)
{
  s_gyro_scale_count = s_gyro_scale_count + 1;
}

/* 長い直進（モード6 No.6）：走らずに、呼ばれたことを覚える */
static int s_straight_long_count = 0;
void adjust_straight_long(void)
{
  s_straight_long_count = s_straight_long_count + 1;
}

/* センサ値の記録：測らずに、呼ばれたことを覚える */
void sensor_record_run(void)
{
  s_sensor_record_count = s_sensor_record_count + 1;
}

/* センサ値の記録を出す：出さずに、呼ばれたことと、そのときの出力の回数を覚える */
void sensor_record_print(void)
{
  s_record_print_count = s_record_print_count + 1;
  s_record_print_output_count = s_output_count;
}

/* 吸引 ON（モード6 No.3）：回さずに、呼ばれた回数を覚える */
static int s_suction_count = 0;
void adjust_suction_on(void)
{
  s_suction_count = s_suction_count + 1;
}

/* 吸引の力（モード6 No.4）：回さずに、呼ばれた回数を覚える */
static int s_suction_force_count = 0;
void adjust_suction_force(void)
{
  s_suction_force_count = s_suction_force_count + 1;
}

/* 吸引ありの加速度テスト（モード4）：走らずに、呼ばれた回数と No. を覚える */
static int s_accel_test_count = 0;
static int s_accel_test_number = 0;
void adjust_accel_test(int number)
{
  s_accel_test_count = s_accel_test_count + 1;
  s_accel_test_number = number;
}

/* モーターの定数を測るテスト（モード4 No.14・15）：走らずに、呼ばれた回数と No. を覚える */
static int s_motor_test_count = 0;
static int s_motor_test_number = 0;
void adjust_motor_test(int number)
{
  s_motor_test_count = s_motor_test_count + 1;
  s_motor_test_number = number;
}

/* 最短走行のターン（モード3）：走らずに、呼ばれた回数と No. を覚える */
static int s_turn_test_count = 0;
static int s_turn_test_number = 0;
void turn_test_run(int number)
{
  s_turn_test_count = s_turn_test_count + 1;
  s_turn_test_number = number;
}

/* 壁切れ・柱の見え方テスト（モード5 No.4〜6）：走らずに、呼ばれた回数と No. を覚える */
static int s_edge_test_count = 0;
static int s_edge_test_number = 0;
void edge_test_run(int number)
{
  s_edge_test_count = s_edge_test_count + 1;
  s_edge_test_number = number;
}

/* エンコーダの歪みを測る：回さずに、呼ばれたことを覚える */
void encoder_cal_run(void)
{
  s_encoder_cal_count = s_encoder_cal_count + 1;
}

/* 探索：走らずに、呼ばれたことを覚える。走っているあいだはタイヤが回るので、回った量も足す */
explore_result_t explore_run(explore_type_t type, int goal_x, int goal_y, int goal_width, int goal_height)
{
  s_explore_count = s_explore_count + 1;
  s_explore_type = type;
  s_explore_goal[0] = goal_x;
  s_explore_goal[1] = goal_y;
  s_explore_goal[2] = goal_width;
  s_explore_goal[3] = goal_height;
  s_explore_time_ms = s_now_ms;
  s_left_count = s_left_count + 100000;
  s_right_count = s_right_count + 77777;
  return s_explore_result;
}

/* 最短走行の道があるか：決めておいた答えを返す */
bool shortest_has_route(int number, int goal_x, int goal_y)
{
  (void)number;
  (void)goal_x;  /* 使わない引数（(void) を付けると、使っていないという警告が出ない） */
  (void)goal_y;
  return s_shortest_route;
}

/* 最短走行：走らずに、呼ばれたことと、渡された値を覚える */
shortest_result_t shortest_run(int number, int goal_x, int goal_y)
{
  s_shortest_count = s_shortest_count + 1;
  s_shortest_number = number;
  s_shortest_goal_x = goal_x;
  s_shortest_goal_y = goal_y;
  s_shortest_time_ms = s_now_ms;
  return SHORTEST_RESULT_DONE;
}

/* ---------------------------------------------------------------------------
 * 1. LED の表し方
 * ------------------------------------------------------------------------- */

static void test_led_display(void)
{
  printf("[1] LED の表し方\n");
  reset_world();

  /* モード5 = LED3 + LED5（4 + 1）、No.6 = LED2 + LED6（4 + 2） */
  ui_show_mode_number(5, 6);
  check_leds_at(0, "0110110", "モード5・No.6 の表示");
  s_now_ms = 10;
  ui_show_mode_number(7, 15);
  check_leds_at(10, "1111111", "モード7・No.15 は全部点く");
  s_now_ms = 20;
  ui_show_mode_number(0, 0);
  check_leds_at(20, "0000000", "モード0・No.0 は全部消える");
  s_now_ms = 30;
  ui_show_mode_number(2, 9);
  check_leds_at(30, "1001001", "モード2（LED4）・No.9（LED1 + LED7）");

  /* ゴールの値：LED3 = 16、LED4 = 8、LED5 = 4、LED6 = 2、LED7 = 1 */
  s_now_ms = 40;
  ui_show_value(20);
  check_leds_at(40, "0010100", "値 20 = LED3 + LED5");
  s_now_ms = 50;
  ui_show_value(30);
  check_leds_at(50, "0011110", "値 30 = LED3〜LED6");
}

/* ---------------------------------------------------------------------------
 * 2. 入力の読み方
 * ------------------------------------------------------------------------- */

static void test_inputs(void)
{
  printf("[2] 入力の読み方\n");

  /* タイヤ：1 段に足りない回転は覚えておき、足すと 1 段になる。後ろに回すと負 */
  reset_world();
  ui_init();
  add_event(100, INPUT_RIGHT_COUNT, UI_TIRE_COUNT_PER_STEP / 2);         /* 半段 */
  add_event(200, INPUT_RIGHT_COUNT, UI_TIRE_COUNT_PER_STEP / 2);         /* もう半段 */
  add_event(300, INPUT_RIGHT_COUNT, -(UI_TIRE_COUNT_PER_STEP + 50));    /* 後ろに 1 段と少し */
  ui_wait_ms(150);
  check(ui_read_right_steps() == 0, "半段だけ回しても、まだ 0 段");
  ui_wait_ms(100);
  check(ui_read_right_steps() == 1, "もう半段回すと 1 段");
  ui_wait_ms(100);
  check(ui_read_right_steps() == -1, "後ろに 1 段と少し回すと -1 段");
  check(ui_read_left_steps() == 0, "左タイヤは回していない");

  /* 回した量を忘れると、そのあと読んでも 0 段 */
  add_event(500, INPUT_LEFT_COUNT, 5000);
  ui_wait_ms(200);
  ui_forget_tire_rotation();
  check(ui_read_left_steps() == 0, "回した量を忘れたあとは 0 段");

  /* スイッチ：チャタリングがあっても 1 回押せば 1 回。押しっぱなしでも 1 回 */
  reset_world();
  ui_init();
  add_event(500, INPUT_SWITCH, 1);   /* 押した瞬間に、入ったり切れたりする */
  add_event(510, INPUT_SWITCH, 0);
  add_event(520, INPUT_SWITCH, 1);
  add_event(1500, INPUT_SWITCH, 0);  /* 1 秒押しっぱなしで離す */
  add_event(2000, INPUT_SWITCH, 1);  /* もう 1 回押す */
  add_event(2100, INPUT_SWITCH, 0);
  int push_count = 0;
  for (int i = 0; i < 300; i++) {
    if (ui_switch_pushed()) {
      push_count = push_count + 1;
    }
    ui_wait_ms(UI_POLL_MS);
  }
  check(push_count == 2, "2 回押したら、2 回だけ「押された」になる");
}

/* ---------------------------------------------------------------------------
 * 3. ゴール
 * ------------------------------------------------------------------------- */

static void test_goal(void)
{
  printf("[3] ゴール\n");
  reset_world();
  goal_init();
  check(goal_get_x() == 7 && goal_get_y() == 7, "Flash にゴールがなければ、基準のゴール（7, 7）");

  s_flash_has_goal = true;
  s_flash_goal_x = 3;
  s_flash_goal_y = 4;
  goal_init();
  check(goal_get_x() == 3 && goal_get_y() == 4, "Flash のゴールを読む");

  s_flash_goal_x = 0;
  s_flash_goal_y = 0;
  goal_init();
  check(goal_get_x() == 7 && goal_get_y() == 7, "Flash のゴールがおかしい（スタートを含む）ときは基準のゴール");

  check(goal_is_valid(30, 30), "(30, 30) は使える（2×2 が迷路の右上の角に入る）");
  check(!goal_is_valid(31, 5), "(31, 5) は迷路からはみ出す");
  check(!goal_is_valid(0, 0), "(0, 0) はスタートの区画を含む");
  check(goal_is_valid(0, 1), "(0, 1) はスタートの区画を含まない");
  check(!goal_set(0, 0), "使えない位置は設定できない");
  check(s_flash_goal_save_count == 0, "使えない位置は Flash に保存しない");

  /* 大会の迷路の大きさ（モード7 No.13） */
  reset_world();
  goal_init();
  check(goal_get_contest_size() == 16, "Flash に大会の大きさがなければ、16×16");
  s_flash_contest_size = 32;
  goal_init();
  check(goal_get_contest_size() == 32, "Flash の大会の大きさ（32×32）を読む");
  goal_set_contest_size(7);
  check(goal_get_contest_size() == 16 && s_flash_contest_size == 16 && s_flash_contest_save_count == 1,
        "32 でない大きさを入れると、16×16 にして保存する");
  check(goal_get_x() == 7 && goal_get_y() == 7 && s_flash_goal_save_count == 0,
        "ゴール (7, 7) は 16×16 に入るので、ゴールは変えない");

  /* 32×32 のゴール (15, 15) のまま 16×16 にすると、ゴールを (7, 7) に戻して保存する（2026-12-14） */
  reset_world();
  s_flash_contest_size = 32;
  s_flash_has_goal = true;
  s_flash_goal_x = 15;
  s_flash_goal_y = 15;
  goal_init();
  check(goal_get_x() == 15 && goal_get_y() == 15, "32×32 なら、ゴール (15, 15) を読む");
  check(goal_set_contest_size(16), "16×16 にできた（保存できた）");
  check(goal_get_x() == 7 && goal_get_y() == 7, "はみ出すゴール (15, 15) は (7, 7) に戻る");
  check(s_flash_goal_save_count == 1 && s_flash_goal_x == 7 && s_flash_goal_y == 7, "戻したゴールを Flash に保存する");
  goal_set_contest_size(32);
  check(goal_get_x() == 7 && goal_get_y() == 7 && s_flash_goal_save_count == 1, "32×32 に戻しても、ゴールは (7, 7) のまま");

  /* Flash で 16×16 なのに、ゴールが (15, 15)（はみ出す）なら、読んだときに (7, 7) にして、Flash にも保存する（2026-12-15） */
  reset_world();
  s_flash_has_goal = true;
  s_flash_goal_x = 15;
  s_flash_goal_y = 15;
  goal_init();
  check(goal_get_x() == 7 && goal_get_y() == 7, "16×16 ではみ出すゴールは、電源を入れたときに (7, 7) にする");
  check(s_flash_goal_save_count == 1 && s_flash_goal_x == 7 && s_flash_goal_y == 7, "戻したゴール (7, 7) を Flash に保存する");
  goal_set_contest_size(32);
  goal_init();  /* 32×32 にして、電源を入れ直す */
  check(goal_get_x() == 7 && goal_get_y() == 7, "32×32 にして電源を入れ直しても、前の (15, 15) に戻らない");
  check(s_flash_goal_save_count == 1, "はみ出していなければ、電源を入れたときに保存しない");
}

/* ---------------------------------------------------------------------------
 * 4・5. モードを選んで、走らせる
 * ------------------------------------------------------------------------- */

/* モード0 No.1 を選んで、スタートして、探索を呼ぶまで。LED の表示と時刻も調べる。
 * 走ったあとにもう一度スタートすると、同じモード・No. のまま（走っているあいだにタイヤが回っても変わらない） */
static void test_select_and_start(void)
{
  printf("[4] モードを選んで、スタートして、探索を呼ぶまで\n");
  reset_world();
  s_flash_has_goal = true;
  s_flash_goal_x = 10;
  s_flash_goal_y = 12;
  mode_init();

  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定（510 ms に「押された」になる） */
  hand_at(1500, 600);        /* 手をかざして、2100 ms に離す */
  mode_run_once();

  check(s_explore_count == 1, "探索が 1 回呼ばれる");
  check(s_explore_type == EXPLORE_ROUND_TRIP, "No.1 は往復");
  check(s_explore_goal[0] == 10 && s_explore_goal[1] == 12, "Flash から読んだゴールを渡す");
  check(s_explore_goal[2] == 2 && s_explore_goal[3] == 2, "ゴールの大きさは 2×2");
  check(s_explore_time_ms >= 2100 + 1000 && s_explore_time_ms <= 2100 + 1100, "手を離してから 1 秒後に走り出す");
  printf("  手を離した 2100 ms → 走り出した %u ms\n", s_explore_time_ms);

  check_leds_at(300, "0000001", "選んでいるあいだは、モード0・No.1 を点けたまま");
  check_leds_at(550, "1111111", "決定すると、全部が 1 回点滅する（点いているところ）");
  check_leds_at(700, "0000000", "決定すると、全部が 1 回点滅する（消えたところ）");
  check_leds_at(900, "0000001", "スタート待ちは、モードと No. を点滅させる（点いているところ）");
  check_leds_at(1150, "0000000", "スタート待ちは、モードと No. を点滅させる（消えたところ）");
  check_leds_at(1800, "1111111", "手をかざしているあいだは、全部点く");
  check_leds_at(2500, "0000000", "手を離すと、全部消える");
  check_leds_at(s_explore_time_ms + 500, "1111111", "走り終わったら、全部を 1 秒点ける（うまくいった）");
  check(s_now_ms >= s_explore_time_ms + 1000 + LOADING_MS && s_now_ms <= s_explore_time_ms + 1030 + LOADING_MS,
        "うまくいったの合図は 1 秒、そのあと「ロード中」を出して戻る");
  check_leds_at(s_now_ms - 100, "1111111", "戻る前に「ロード中」を出す（最後は 7 個全部）");
  check_leds_at(s_now_ms, "0000000", "「ロード中」が終わったら、全部消す");
  check_leds_at(s_now_ms, "0000000", "合図のあとは消す");

  /* 2 回目：選び直さずにスイッチを押せば、同じモード・No. で走る */
  uint32_t second_start = s_explore_time_ms + 2000;
  press_switch_at(second_start);
  hand_at(second_start + 1000, 500);
  mode_run_once();
  check(mode_get_mode() == 0 && mode_get_number() == 1, "走ったあとも、モード0・No.1 のまま");
  check(s_explore_count == 2 && s_explore_type == EXPLORE_ROUND_TRIP, "2 回目も往復で走る");
}

/* モード0 No.3 は未知壁探索＋既知区間加速、No.4 は全面探索＋既知区間加速で走る（2026-12-14 に、加速なしの 2 つを外して詰めた） */
static void test_explore_known(void)
{
  printf("[5] モード0 No.3 は未知壁探索＋既知区間加速、No.4 は全面探索＋既知区間加速\n");
  reset_world();
  mode_init();

  rotate_right_at(100, 3);   /* No.3 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_explore_count == 1 && s_explore_type == EXPLORE_UNKNOWN_WALLS_KNOWN, "No.3 は未知壁探索＋既知区間加速");

  reset_world();
  mode_init();
  rotate_right_at(100, 4);   /* No.4 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_explore_count == 1 && s_explore_type == EXPLORE_FULL_KNOWN, "No.4 は全面探索＋既知区間加速");

  check(mode_has_action(0, 1) && mode_has_action(0, 4) && !mode_has_action(0, 5) && !mode_has_action(0, 6),
        "モード0 は No.1〜4 だけ決定できる（2026-12-14 に、加速なしの未知壁探索と全面探索を外した）");
  check(mode_has_action(1, 4) && mode_has_action(1, 10) && !mode_has_action(1, 11), "モード1 は No.1〜10 を決定できる（2026-12-14 に No.11・12 をなくした）");
}

/* スタート待ちでスイッチを 1 秒以上押し続けると、手をかざさなくても始まる（前に壁があって、手が使えないとき） */
static void test_long_press_start(void)
{
  printf("[5] スタート待ちでスイッチを押し続けると、手をかざさなくても始まる\n");
  reset_world();
  mode_init();

  rotate_right_at(100, 2);     /* No.2（片道） */
  press_switch_at(500);        /* 決定 */
  hold_switch_at(1500, 1500);  /* スタート待ちで 1.5 秒押し続けて、3000ms に離す */
  mode_run_once();

  check(s_explore_count == 1 && s_explore_type == EXPLORE_ONE_WAY, "押し続けると、選んだモードで走る");
  check(s_explore_time_ms >= 3000 + 1000, "スイッチを離してから 1 秒たってから走り出す");
  check_leds_at(2700, "1111111", "押し続けて 1 秒たったら、離すまで全部点ける");
}

/* No.0 では決定しない。そのあと No.3 にすると、未知壁探索＋既知区間加速で走る */
static void test_number_zero(void)
{
  printf("[5] No.0 ではスイッチを押しても決定しない\n");
  reset_world();
  mode_init();

  press_switch_at(200);        /* No.0 で押す：何も起きない */
  rotate_right_at(1000, 3);    /* No.3 */
  press_switch_at(1500);
  hand_at(2500, 500);
  mode_run_once();

  check(s_explore_count == 1 && s_explore_type == EXPLORE_UNKNOWN_WALLS_KNOWN, "No.3 は未知壁探索＋既知区間加速");
  check(s_explore_time_ms > 3000, "No.0 で押したときは始まらない");
  check_leds_at(300, "0000000", "No.0 で押しても、点滅しない（選んでいるまま）");
}

/* モードは 0 の前が 7、No. は 0 の前が 15（一周する）。することのない番号では決定しない */
static void test_wrap(void)
{
  printf("[5] モードと No. は一周する\n");
  reset_world();
  mode_init();

  rotate_left_at(100, -1);    /* モード7 */
  rotate_right_at(100, 6);    /* No.6 */
  press_switch_at(500);       /* モード7・No.6 は何もない：決定しない（2026-11-11 にモード7 を並べ直したので No.7 から No.5 に、
                               * 2026-12-15 に No.5 に前壁合わせの目標を足したので No.6 に変えた。2026-12-18 に No.4 と No.5 を入れ替えた） */
  rotate_right_at(1000, -7);  /* No.6 - 7 = -1 → 一周して No.15（迷路呼び出し） */
  press_switch_at(1500);
  hand_at(2500, 500);
  mode_run_once();

  check_leds_at(300, "0111110", "モード7・No.6 は LED2〜6 が点く");
  check_leds_at(1200, "1111111", "モード7・No.15 は全部点く");
  check(mode_get_mode() == 7 && mode_get_number() == 15, "モード7・No.15 になる");
  check(s_flash_maze_load_count == 1, "迷路呼び出しが 1 回だけ呼ばれる（No.6 では決定しない）");
}

/* 前センサの手は、3 回続けて（0.03 秒）読んだときだけ「かざした」とみなす。短く触れただけでは始まらない */
static void test_hand_debounce(void)
{
  printf("[5] 前センサの手のチャタリング\n");
  reset_world();
  mode_init();

  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 20);         /* 0.02 秒だけ：2 回しか読めないので、かざしたとみなさない */
  hand_at(3000, 500);        /* 0.5 秒：かざしたとみなす。3500 ms に離す */
  mode_run_once();

  check(s_explore_count == 1, "探索は 1 回だけ");
  check(s_explore_time_ms >= 3500 + 1000, "短く触れただけでは始まらず、2 回目に手を離してから 1 秒後に始まる");
}

/* スタート待ちでスイッチを押すと、選び直しに戻る（走らない） */
static void test_reselect(void)
{
  printf("[5] スタート待ちでスイッチを押すと、選び直し\n");
  reset_world();
  mode_init();

  rotate_right_at(100, 2);    /* No.2（片道） */
  press_switch_at(500);       /* 決定 */
  press_switch_at(1500);      /* スタート待ちで押す：選び直し */
  mode_run_once();
  check(s_explore_count == 0, "スタート待ちでスイッチを押すと走らない");
  check_leds_at(s_now_ms - 100, "1111111", "選び直しに戻る前に「ロード中」を出す");
  check_leds_at(s_now_ms, "0000000", "選び直しに戻るとき、LED を消す");

  /* 選び直しで、そのまま決定してスタートすると、片道で走る */
  press_switch_at(s_now_ms + 500);
  hand_at(s_now_ms + 1500, 500);
  mode_run_once();
  check(s_explore_count == 1 && s_explore_type == EXPLORE_ONE_WAY, "No.2 は片道");
}

/* 探索がフェイルセーフで止まったら、全部を点滅させてスイッチを待ち、押されたら「ロード中」を出して、フェイルセーフを解除する。
 * 「ロード中」のあいだに押したスイッチは、次の決定にならない */
static void test_failsafe(void)
{
  printf("[5] 探索がフェイルセーフで止まったとき\n");
  reset_world();
  mode_init();
  s_explore_result = EXPLORE_RESULT_FAILSAFE;

  rotate_right_at(100, 1);
  press_switch_at(500);
  hand_at(1500, 500);
  hand_at(4500, 500);    /* フェイルセーフのあいだに手をかざして離しても、解除しない */
  press_switch_at(6000); /* スイッチで解除する。6000〜6030 ms に「ロード中」が始まる */
  press_switch_at(6400); /* 「ロード中」のあいだにもう一度押す：何も起きない */
  mode_run_once();

  uint32_t stop_ms = s_explore_time_ms;
  check(s_failsafe_clear_count == 1, "フェイルセーフを 1 回解除する");
  check(s_now_ms >= 6000, "手をかざしても解除せず、スイッチが押されるまで待つ");
  check_leds_at(stop_ms + 100, "1111111", "フェイルセーフのあいだは、全部を点滅させる（点いたところ）");
  check_leds_at(stop_ms + 600, "0000000", "フェイルセーフのあいだは、全部を点滅させる（消えたところ）");
  check_leds_at(stop_ms + 1100, "1111111", "0.5 秒ごとに点滅する");

  /* 「ロード中」：始まりが 6000〜6030 ms のどこでも、6090 + 150 × k ms には k + 1 個点いている */
  check_leds_at(6090, "1000000", "ロード中：LED1 から点ける");
  check_leds_at(6240, "1100000", "ロード中：次に LED2");
  check_leds_at(6540, "1111000", "ロード中：1 個ずつ増える");
  check_leds_at(6990, "1111111", "ロード中：最後に 7 個全部");
  check_leds_at(s_now_ms, "0000000", "ロード中が終わったら、全部消す");
  check(s_now_ms >= 7050 && s_now_ms <= 7100, "ロード中は約 1 秒（7 個 × 0.15 秒）");

  /* 「ロード中」のあいだに押したスイッチ（6400 ms）で決定していなければ、7600 ms のスイッチで決定して走る。
   * もし 6400 ms で決定していたら、7600 ms のスイッチはスタート待ちでの選び直しになり、走らない */
  press_switch_at(7600);
  hand_at(8600, 500);
  s_explore_result = EXPLORE_RESULT_DONE;
  mode_run_once();
  check(s_explore_count == 2, "ロード中に押したスイッチは、次の決定にならない");
}

/* 探索がゴールへ行けなかったら、外側の 4 個を速く点滅させる */
static void test_no_route(void)
{
  printf("[5] 探索がゴールへ行けなかったとき\n");
  reset_world();
  mode_init();
  s_explore_result = EXPLORE_RESULT_NO_ROUTE;

  rotate_right_at(100, 1);
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();

  check_leds_at(s_explore_time_ms + 40, "1100011", "外側の 4 個が点く");
  check_leds_at(s_explore_time_ms + 120, "0000000", "速く点滅する（消えたところ）");
  check(s_failsafe_clear_count == 0, "フェイルセーフの解除はしない");

  printf("[5] 探索で迷路を Flash に保存できなかったとき（2026-12-15）\n");
  reset_world();
  mode_init();
  s_explore_result = EXPLORE_RESULT_SAVE_FAILED;

  rotate_right_at(100, 1);
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();

  check_leds_at(s_explore_time_ms + 40, "1100011", "「できなかった」：外側の 4 個が点く");
  check_leds_at(s_explore_time_ms + 120, "0000000", "速く点滅する（消えたところ）");
  check(s_failsafe_clear_count == 0, "フェイルセーフの解除はしない");
}

/* 最短走行（モード1）は、スタート待ちのあとに、選んだ No. と今のゴールで走る */
static void test_shortest(void)
{
  printf("[5] 最短走行\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 1);    /* モード1 */
  rotate_right_at(100, 2);   /* No.2 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_shortest_count == 1, "最短走行が 1 回呼ばれる");
  check(s_shortest_number == 2, "選んだ No. を渡す");
  check(s_shortest_goal_x == goal_get_x() && s_shortest_goal_y == goal_get_y(), "今のゴールを渡す");
  check(s_shortest_time_ms >= 3000, "スタート待ち（手を離して 1 秒）のあとに走る");
  check(s_explore_count == 0, "探索は呼ばれない");
}

/* 最短走行で道がないときは、走らずに「できなかった」を出して選び直す */
static void test_shortest_no_route(void)
{
  printf("[5] 最短走行で道がないとき\n");
  reset_world();
  mode_init();
  s_shortest_route = false;

  rotate_left_at(100, 1);    /* モード1 */
  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定 */
  mode_run_once();

  check(s_shortest_count == 0, "最短走行は呼ばれない");
  check_leds_at(840, "1100011", "決定の点滅のあと、外側の 4 個が点く（できなかった）");
  check_leds_at(920, "0000000", "速く点滅する（消えたところ）");
}

/* ---------------------------------------------------------------------------
 * 6. ログ出力、ゴールの位置の入力、迷路呼び出し、センサ値の表示
 * ------------------------------------------------------------------------- */

/* センサ値の表示（モード5 No.1）は、スタート待ちをせずに、決定したらすぐ始まる */
static void test_sensor_view(void)
{
  printf("[6] センサ値の表示はスタート待ちをしない\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 5);    /* モード5 */
  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定（手はかざさない） */
  mode_run_once();

  check(s_sensor_view_count == 1, "センサ値の表示が 1 回呼ばれる");
  check(s_sensor_view_time_ms < 500 + 1000, "手をかざさなくても、決定してすぐ始まる");
  check(s_explore_count == 0, "探索は呼ばれない");
  check(s_now_ms >= s_sensor_view_time_ms + LOADING_MS, "センサ値の表示を終えたあとも「ロード中」を出して戻る");
}

/* 最短走行のターン（モード3 No.1〜7）・斜めの直進のテスト（No.8・9）は、スタート待ちのあとに、選んだ No. で走る */
static void test_turn_test(void)
{
  printf("[6] 最短走行のターン（モード3）\n");
  reset_world();
  mode_init();
  s_turn_test_count = 0;
  s_turn_test_number = 0;

  rotate_left_at(100, 3);    /* モード3 */
  rotate_right_at(100, 7);   /* No.7 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_turn_test_count == 1 && s_turn_test_number == 7, "モード3 No.7 で、ターンのテストが No.7 で 1 回呼ばれる");
  check(mode_has_action(3, 1) && mode_has_action(3, 12) && !mode_has_action(3, 13) && !mode_has_action(3, 0),
        "モード3 は No.1〜12 だけ決定できる（No.8・9 は斜めの直進のテスト、No.10〜12 は滑りを測る走行。右の大回り No.13・14 は 2026-12-20 に消した）");

  /* 壁切れ・柱の見え方テスト（モード5 No.4〜6）も、スタート待ちのあとに、選んだ No. で走る */
  reset_world();
  mode_init();
  s_edge_test_count = 0;
  s_edge_test_number = 0;
  rotate_left_at(100, 5);    /* モード5 */
  rotate_right_at(100, 6);   /* No.6 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();
  check(s_edge_test_count == 1 && s_edge_test_number == 6, "モード5 No.6 で、壁切れ・柱の見え方テストが No.6 で 1 回呼ばれる");
  check(mode_has_action(5, 4) && mode_has_action(5, 6) && !mode_has_action(5, 7),
        "モード5 の No.4〜6 は決定できて、No.7 はできない（感度合わせは 2026-11-10 にモード7 へ移した）");

  /* 倍率合わせ（モード7 No.2）・壁制御の目標（No.3）は、置いた位置がずれないように、スタート待ちをせずにすぐ始まる */
  reset_world();
  mode_init();
  s_scale_measure_count = 0;
  s_reference_measure_count = 0;
  s_front_reference_measure_count = 0;
  s_venue_reset_count = 0;
  rotate_left_at(100, 7);    /* モード7 */
  rotate_right_at(100, 2);   /* No.2 */
  press_switch_at(500);      /* 決定（手はかざさない） */
  mode_run_once();
  check(s_scale_measure_count == 1 && s_reference_measure_count == 0 && s_front_reference_measure_count == 0
        && s_venue_reset_count == 0,
        "モード7 No.2 で、倍率合わせが、手をかざさなくても 1 回呼ばれる（ほかは呼ばれない）");

  reset_world();
  mode_init();
  s_scale_measure_count = 0;
  s_reference_measure_count = 0;
  s_front_reference_measure_count = 0;
  s_venue_reset_count = 0;
  rotate_left_at(100, 7);    /* モード7 */
  rotate_right_at(100, 3);   /* No.3 */
  press_switch_at(500);      /* 決定 */
  mode_run_once();
  check(s_reference_measure_count == 1 && s_scale_measure_count == 0 && s_front_reference_measure_count == 0
        && s_venue_reset_count == 0,
        "モード7 No.3 で、壁制御の目標が 1 回呼ばれる（ほかは呼ばれない）");

  /* 前壁合わせの目標（モード7 No.4。2026-12-15 に No.5 として足し、2026-12-18 に No.4 に移した）も、スタート待ちをせずにすぐ始まる */
  /* 4 つの回数は、ケースごとに 0 に戻してから数える（前のケースの回数が残っていると、
     番号を入れ替える前のコードでも通ってしまうため。2026-12-18 のレビューで見つけた） */
  reset_world();
  mode_init();
  s_scale_measure_count = 0;
  s_reference_measure_count = 0;
  s_front_reference_measure_count = 0;
  s_venue_reset_count = 0;
  rotate_left_at(100, 7);    /* モード7 */
  rotate_right_at(100, 4);   /* No.4 */
  press_switch_at(500);      /* 決定（手はかざさない） */
  mode_run_once();
  check(s_front_reference_measure_count == 1 && s_reference_measure_count == 0 && s_scale_measure_count == 0
        && s_venue_reset_count == 0,
        "モード7 No.4 で、前壁合わせの目標が、手をかざさなくても 1 回呼ばれる（ほかは呼ばれない）");

  /* 元に戻す（モード7 No.5。2026-12-18 に No.4 から移した） */
  reset_world();
  mode_init();
  s_scale_measure_count = 0;
  s_reference_measure_count = 0;
  s_front_reference_measure_count = 0;
  s_venue_reset_count = 0;
  rotate_left_at(100, 7);    /* モード7 */
  rotate_right_at(100, 5);   /* No.5 */
  press_switch_at(500);      /* 決定 */
  mode_run_once();
  check(s_venue_reset_count == 1 && s_front_reference_measure_count == 0 && s_scale_measure_count == 0
        && s_reference_measure_count == 0,
        "モード7 No.5 で、元に戻すが 1 回呼ばれる（測るほうは呼ばれない）");
  check(mode_has_action(7, 1) && mode_has_action(7, 5) && !mode_has_action(7, 6) && !mode_has_action(7, 12)
        && mode_has_action(7, 13) && mode_has_action(7, 14) && mode_has_action(7, 15),
        "モード7 は No.1〜5 と No.13〜15 だけ決定できる（No.13 は 2026-12-14、No.5 は 2026-12-15 に足した）");

  /* 吸引 ON（モード6 No.3）も、スタート待ちのあとに始まる */
  reset_world();
  mode_init();
  s_suction_count = 0;
  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 3);   /* No.3 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_suction_count == 1, "モード6 No.3 で、吸引 ON が 1 回呼ばれる");

  /* 加速度テスト（モード4 No.1〜13）も、スタート待ちのあとに始まる */
  reset_world();
  mode_init();
  s_accel_test_count = 0;
  s_accel_test_number = 0;
  rotate_left_at(100, 4);    /* モード4 */
  rotate_right_at(100, 3);   /* No.3（吸引なし 3000mm/s²） */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_accel_test_count == 1 && s_accel_test_number == 3, "モード4 No.3 で、加速度テストが No.3 で 1 回呼ばれる");
  check(s_suction_force_count == 0, "モード4 No.3 では、吸引の力は呼ばれない（2026-11-10 にモード6 No.4 へ移した）");
  check(s_motor_test_count == 0, "モード4 No.3 では、モーターの定数を測るテストは呼ばれない");
  check(mode_has_action(4, 1) && mode_has_action(4, 5) && mode_has_action(4, 6) && mode_has_action(4, 13)
        && mode_has_action(4, 14) && mode_has_action(4, 15) && !mode_has_action(4, 0),
        "モード4 は No.1〜15 を決定できる（No.14・15 はモーターの定数を測るテスト。2026-12-15）");

  /* モード4 No.15：モーターの定数を測るテストが、スタート待ちのあとに No.15 で呼ばれる。加速度テストは呼ばれない */
  reset_world();
  mode_init();
  s_accel_test_count = 0;
  s_motor_test_count = 0;
  rotate_left_at(100, 4);    /* モード4 */
  rotate_right_at(100, 15);  /* No.15 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_motor_test_count == 1 && s_motor_test_number == 15 && s_accel_test_count == 0,
        "モード4 No.15 で、モーターの定数を測るテストが No.15 で 1 回呼ばれ、加速度テストは呼ばれない");

  /* 吸引の力（モード6 No.4）も、スタート待ちのあとに始まる。加速度テストは呼ばれない */
  reset_world();
  mode_init();
  s_suction_force_count = 0;
  s_accel_test_count = 0;
  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 4);   /* No.4 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_suction_force_count == 1 && s_accel_test_count == 0, "モード6 No.4 で、吸引の力が 1 回呼ばれる");
  check(mode_has_action(6, 1) && mode_has_action(6, 7) && !mode_has_action(6, 8),
        "モード6 は No.1〜7 だけ決定できる");
  check(mode_has_action(2, 1) && mode_has_action(2, 4) && !mode_has_action(2, 5),
        "モード2 は No.1〜4 だけ決定できる");

  /* 長い直進（モード6 No.6。2026-11-21）も、スタート待ちのあとに始まる。短い直進（No.1）は呼ばれない */
  reset_world();
  mode_init();
  s_straight_long_count = 0;
  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 6);   /* No.6 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_straight_long_count == 1 && s_straight_count == 0, "モード6 No.6 で、長い直進が 1 回呼ばれる");

  /* ジャイロの倍率（モード6 No.7。2026-12-07）も、スタート待ちのあとに始まる */
  reset_world();
  mode_init();
  s_gyro_scale_count = 0;
  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 7);   /* No.7 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_gyro_scale_count == 1, "モード6 No.7 で、ジャイロの倍率を測るのが 1 回呼ばれる");
}

/* 壁までの距離の表示（モード5 No.3）も、No.1 と同じくスタート待ちをしない */
static void test_distance_view(void)
{
  printf("[6] 壁までの距離の表示はスタート待ちをしない\n");
  reset_world();
  mode_init();
  s_distance_view_count = 0;

  rotate_left_at(100, 5);    /* モード5 */
  rotate_right_at(100, 3);   /* No.3 */
  press_switch_at(500);      /* 決定（手はかざさない） */
  mode_run_once();

  check(s_distance_view_count == 1, "壁までの距離の表示が 1 回呼ばれる");
  check(s_distance_view_time_ms < 500 + 1000, "手をかざさなくても、決定してすぐ始まる");
  check(s_sensor_view_count == 0, "センサ値の表示（No.1）は呼ばれない");
}

/* エンコーダの歪みを測る（モード6 No.5）は、ほかと同じくスタート待ちのあとに始まる */
static void test_encoder_cal(void)
{
  printf("[6] エンコーダの歪みを測る\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 5);   /* No.5 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_encoder_cal_count == 1, "エンコーダの歪みを測るのが 1 回呼ばれる");
  check(s_explore_count == 0 && s_sensor_view_count == 0 && s_straight_count == 0, "ほかのモードは呼ばれない");
}

/* センサ値の記録（モード5 No.2）は、No.1 と違い、スタート待ちのあとに始まる */
static void test_sensor_record(void)
{
  printf("[6] センサ値の記録\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 5);    /* モード5 */
  rotate_right_at(100, 2);   /* No.2 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_sensor_record_count == 1, "センサ値の記録が 1 回呼ばれる");
  check(s_sensor_view_count == 0 && s_explore_count == 0, "センサ値の表示・探索は呼ばれない");
}

/* 直進（モード6 No.1）は、ほかと同じくスタート待ちのあとに始まる */
static void test_straight(void)
{
  printf("[6] 直進\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_straight_count == 1, "直進が 1 回呼ばれる");
  check(s_encoder_cal_count == 0 && s_explore_count == 0 && s_pivot_count == 0, "ほかのモードは呼ばれない");
}

/* その場 180° 旋回（モード2 No.3）は、ほかと同じくスタート待ちのあとに始まる */
static void test_pivot(void)
{
  printf("[6] その場 180° 旋回\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 2);    /* モード2 */
  rotate_right_at(100, 3);   /* No.3 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_pivot_count == 1, "その場 180° 旋回が 1 回呼ばれる");
  check(s_straight_count == 0 && s_explore_count == 0 && s_slalom_count == 0, "ほかのモードは呼ばれない");
}

/* スラローム 90°（モード2 No.1）は、ほかと同じくスタート待ちのあとに始まる */
static void test_slalom(void)
{
  printf("[6] スラローム 90°\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 2);    /* モード2 */
  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_slalom_count == 1, "スラローム 90° が 1 回呼ばれる");
  check(s_pivot_count == 0 && s_explore_count == 0, "ほかのモードは呼ばれない");
}

/* 壁に沿って直進（モード6 No.2）は、ほかと同じくスタート待ちのあとに始まる */
static void test_along_wall(void)
{
  printf("[6] 壁に沿って直進\n");
  reset_world();
  mode_init();

  rotate_left_at(100, 6);    /* モード6 */
  rotate_right_at(100, 2);   /* No.2 */
  press_switch_at(500);      /* 決定 */
  hand_at(1500, 500);        /* スタート */
  mode_run_once();

  check(s_along_wall_count == 1, "壁に沿って直進が 1 回呼ばれる");
  check(s_straight_count == 0 && s_encoder_cal_count == 0, "ほかのモードは呼ばれない");
}

/* U ターン（モード2 No.2）と壁合わせだけ（モード2 No.4）は、ほかと同じくスタート待ちのあとに始まる */
static void test_uturn_and_align(void)
{
  printf("[6] U ターン、壁合わせだけ\n");
  reset_world();
  mode_init();
  rotate_left_at(100, 2);    /* モード2 */
  rotate_right_at(100, 2);   /* No.2 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_uturn_count == 1 && s_align_count == 0 && s_pivot_count == 0, "No.2 で U ターンが 1 回呼ばれる");

  reset_world();
  mode_init();
  rotate_left_at(100, 2);    /* モード2 */
  rotate_right_at(100, 4);   /* No.4 */
  press_switch_at(500);
  hand_at(1500, 500);
  mode_run_once();
  check(s_align_count == 1 && s_uturn_count == 0 && s_pivot_count == 0, "No.4 で壁合わせだけが 1 回呼ばれる");
}

/* モード7 No.14 を選んで、x = 20、y = 3 を入れる（32×32 の大会。x は 0〜30 まで入れられる） */
static void test_goal_input(void)
{
  printf("[6] ゴールの位置を入れる\n");
  reset_world();
  s_flash_contest_size = 32;
  mode_init();   /* Flash にゴールがないので、最初は基準のゴール (7, 7) */

  rotate_left_at(100, -1);    /* モード7 */
  rotate_right_at(100, -2);   /* No.14 */
  press_switch_at(1000);      /* 決定：手をかざさなくても、すぐに x の入力になる（モード7 はスタート待ちをしない。2026-12-15） */
  rotate_right_at(5000, 13);  /* x = 7 + 13 = 20 */
  press_switch_at(7000);      /* x を決める：y の入力へ */
  rotate_right_at(9000, -4);  /* y = 7 - 4 = 3 */
  press_switch_at(11000);     /* y を決める：保存 */
  mode_run_once();

  check_leds_at(1100, "1111111", "決定の合図で 1 回点滅する");
  check_leds_at(1450, "0000111", "決定の合図の 1 回の点滅のすぐあとに、x の入力（今の 7）になる（点滅が 2 回続かない。2026-12-15）");
  check_leds_at(6000, "0010100", "x = 20 を LED3 + LED5 で出す");
  check_leds_at(10000, "0000011", "y = 3 を LED6 + LED7 で出す");
  check_leds_at(11500, "1111111", "保存できたら、全部を 1 秒点ける");
  check(goal_get_x() == 20 && goal_get_y() == 3, "ゴールが (20, 3) になる");
  check(s_flash_goal_save_count == 1 && s_flash_goal_x == 20 && s_flash_goal_y == 3, "Flash に (20, 3) を 1 回保存する");
}

/* モード7 No.13 を選んで、大会の迷路の大きさを 16×16 → 32×32 → 16×16 → 32×32 と変えて、32×32 で決める
 * （2026-12-14 から、前に回すと 32×32、後ろに回すと 16×16） */
static void test_contest_size_input(void)
{
  printf("[6] 大会の迷路の大きさを選ぶ\n");
  reset_world();
  mode_init();   /* Flash に大きさがないので、最初は 16×16 */

  rotate_left_at(100, -1);    /* モード7 */
  rotate_right_at(100, -3);   /* No.13 */
  press_switch_at(1000);      /* 決定：手をかざさなくても、すぐに大きさの入力になる（2026-12-15） */
  rotate_right_at(5000, 1);   /* 前に回す：32×32 */
  rotate_right_at(6500, 1);   /* もう一度前に回しても 32×32 のまま（入れかわらない） */
  rotate_right_at(7000, -3);  /* 後ろに回す：16×16 */
  rotate_right_at(9000, 1);   /* 32×32 */
  press_switch_at(11000);     /* 決める：保存 */
  mode_run_once();

  check_leds_at(1450, "0010000", "決定の合図の 1 回の点滅のすぐあとに、大きさの入力になる（点滅が 2 回続かない。2026-12-15）");
  check_leds_at(4500, "0010000", "最初は今の大きさ（16×16）を LED3 で出す");
  check_leds_at(6000, "0100000", "32×32 は LED2 で出す");
  check_leds_at(6900, "0100000", "前に 2 回回しても 32×32 のまま");
  check_leds_at(8000, "0010000", "後ろに回すと 16×16 になる");
  check_leds_at(11500, "1111111", "保存できたら、全部を 1 秒点ける");
  check(goal_get_contest_size() == 32, "大会の大きさが 32×32 になる");
  check(s_flash_contest_save_count == 1 && s_flash_contest_size == 32, "Flash に 32×32 を 1 回保存する");
  check(s_flash_goal_save_count == 0, "ゴールの位置は保存しない");
}

/* 16×16 の大会では、ゴールは 0〜14 まで。0 から 1 段戻すと 14 になる（30 にはならない）。
 * 32×32 のときに入れた大きいゴール (20, 3) は、電源を入れたときに (7, 7) に戻る（2026-12-14。sys/goal.c の goal_init()） */
static void test_goal_input_16(void)
{
  printf("[6] 16×16 の大会では、ゴールは 0〜14\n");
  reset_world();
  s_flash_has_goal = true;
  s_flash_goal_x = 20;   /* 32×32 のときに入れたゴール */
  s_flash_goal_y = 3;
  mode_init();           /* 大会の大きさは 16×16 */

  rotate_left_at(100, -1);
  rotate_right_at(100, -2);    /* No.14 */
  press_switch_at(1000);       /* 決定：すぐに x の入力 */
  rotate_right_at(5000, -7);   /* x = 7 - 7 = 0 */
  rotate_right_at(6000, -1);   /* 0 から 1 段戻す：14 */
  press_switch_at(7000);       /* x を決める */
  press_switch_at(9000);       /* y = 7 のまま */
  mode_run_once();

  check_leds_at(4500, "0000111", "x は、はみ出すゴール 20 ではなく、戻した 7 から始まる（LED5 + LED6 + LED7）");
  check_leds_at(5500, "0000000", "7 段戻すと 0");
  check_leds_at(6500, "0001110", "0 から 1 段戻すと 14（30 にならない）");
  check(goal_get_x() == 14 && goal_get_y() == 7, "ゴールが (14, 7) になる");
}

/* Flash に保存できなかったときは、「できなかった」を出す（ゴールの位置・大会の大きさ） */
static void test_save_failed(void)
{
  printf("[6] Flash に保存できなかったとき\n");
  reset_world();
  s_flash_save_fails = true;
  mode_init();
  rotate_left_at(100, -1);
  rotate_right_at(100, -3);   /* No.13 */
  press_switch_at(1000);
  rotate_right_at(5000, 1);   /* 32×32 */
  press_switch_at(7000);      /* 保存：失敗する */
  mode_run_once();
  check_leds_at(7050, "1100011", "大会の大きさを保存できなかったら、外側の 4 個を速く点滅させる");
  check(s_flash_contest_save_count == 1 && s_flash_contest_size == 16, "Flash の大きさは 16×16 のまま");

  /* ゴールの位置（No.14）：保存できなくても、入力に戻らずに終わる（戻すと、失敗し続けたときに抜けられない） */
  reset_world();
  s_flash_save_fails = true;
  mode_init();
  rotate_left_at(100, -1);
  rotate_right_at(100, -2);   /* No.14 */
  press_switch_at(1000);      /* 決定：すぐに x の入力 */
  press_switch_at(5000);      /* x = 7 */
  press_switch_at(7000);      /* y = 7：保存は失敗する */
  mode_run_once();
  check_leds_at(7050, "1100011", "ゴールを保存できなかったら、外側の 4 個を速く点滅させる");
  check(s_flash_goal_save_count == 1, "保存は 1 回だけ試す（入力に戻らない）");
}

/* (0, 0) を入れると、保存せずに x の入力に戻る。入れ直すと保存する */
static void test_goal_input_invalid(void)
{
  printf("[6] ゴールの位置に (0, 0) を入れたとき\n");
  reset_world();
  mode_init();

  rotate_left_at(100, -1);
  rotate_right_at(100, -2);    /* No.14 */
  press_switch_at(2000);       /* 決定：すぐに x の入力 */
  rotate_right_at(8000, -7);   /* x = 0 */
  press_switch_at(10000);
  rotate_right_at(12000, -7);  /* y = 0 */
  press_switch_at(14000);      /* (0, 0)：保存せず、x の入力に戻る */
  rotate_right_at(18000, 1);   /* x = 7 + 1 = 8（最初の値は、今のゴールの 7） */
  press_switch_at(20000);
  press_switch_at(24000);      /* y = 7 のまま */
  mode_run_once();

  check_leds_at(14050, "1100011", "(0, 0) では、外側の 4 個を速く点滅させる");
  check(s_flash_goal_save_count == 1, "保存は 1 回だけ（入れ直したとき）");
  check(goal_get_x() == 8 && goal_get_y() == 7, "ゴールが (8, 7) になる");
}

/* ログ出力：モード7 No.1 を選んで決定すると（手はかざさない。2026-12-15）、今のゴールを渡して出力を呼ぶ */
static void test_output(void)
{
  printf("[6] ログ出力\n");
  reset_world();
  s_flash_has_goal = true;
  s_flash_goal_x = 8;
  s_flash_goal_y = 9;
  mode_init();
  rotate_left_at(100, -1);   /* モード7 */
  rotate_right_at(100, 1);   /* No.1 */
  press_switch_at(500);      /* 決定するとすぐ始まる（手をかざさない。2026-12-15） */
  mode_run_once();
  check(s_output_count == 1, "出力を 1 回呼ぶ");
  check(s_result_print_count == 1 && s_result_print_output_count == 0, "出力の前に、調整の動きの結果を 1 回出す");
  check(s_record_print_count == 1 && s_record_print_output_count == 0, "出力の前に、センサ値の記録を 1 回出す");
  check(s_output_goal_x == 8 && s_output_goal_y == 9, "今のゴールを渡す（ビューアがゴールを描くのに使う）");
  check(s_explore_count == 0, "走らない");
  check_leds_at(s_now_ms - LOADING_MS - 500, "1111111", "出し終わったら、全部を 1 秒点ける（うまくいった）");
}

/* 迷路呼び出し（モード7 No.15）：保存した迷路があれば全部を 1 秒点け、なければ外側の 4 個を速く点滅させる */
static void test_load_maze(void)
{
  printf("[6] 迷路呼び出し\n");
  reset_world();
  mode_init();
  s_flash_has_maze = true;
  rotate_left_at(100, -1);    /* モード7 */
  rotate_right_at(100, -1);   /* No.15 */
  press_switch_at(500);      /* 決定するとすぐ始まる（手をかざさない。2026-12-15） */
  mode_run_once();
  check(s_flash_maze_load_count == 1, "迷路呼び出しで、Flash の迷路を 1 回読む");
  check_leds_at(s_now_ms - LOADING_MS - 500, "1111111", "呼び出せたら、全部を点ける");

  reset_world();
  mode_init();
  s_flash_has_maze = false;
  rotate_left_at(100, -1);    /* モード7 */
  rotate_right_at(100, -1);   /* No.15 */
  press_switch_at(500);      /* 決定するとすぐ始まる（手をかざさない。2026-12-15） */
  mode_run_once();
  check(s_flash_maze_load_count == 1, "保存した迷路がなくても、Flash を読みに行く");
  check_leds_at(s_now_ms - LOADING_MS - 160 + 40, "1100011", "保存した迷路がなければ、外側の 4 個を速く点滅させる");
}

/* ---------------------------------------------------------------------------
 * main
 * ------------------------------------------------------------------------- */

int main(void)
{
  test_led_display();
  test_inputs();
  test_goal();
  test_select_and_start();
  test_number_zero();
  test_explore_known();
  test_wrap();
  test_reselect();
  test_long_press_start();
  test_hand_debounce();
  test_failsafe();
  test_no_route();
  test_output();
  test_goal_input();
  test_goal_input_16();
  test_save_failed();
  test_contest_size_input();
  test_goal_input_invalid();
  test_load_maze();
  test_sensor_view();
  test_encoder_cal();
  test_sensor_record();
  test_distance_view();
  test_turn_test();
  test_shortest();
  test_shortest_no_route();
  test_straight();
  test_pivot();
  test_slalom();
  test_along_wall();
  test_uturn_and_align();

  if (s_fail_count == 0) {
    printf("すべて成功\n");
    return 0;
  }
  printf("失敗: %d 件\n", s_fail_count);
  return 1;
}
