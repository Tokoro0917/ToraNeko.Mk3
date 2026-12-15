/*
 * test_flash.c
 * 迷路とゴールの位置の保存（sys/flash.c）の PC 上でのテスト。実機がなくても動く
 *
 * ビルドと実行（このフォルダで）:  make
 *
 * ■ しくみ
 * flash.c が使う Flash の関数（drv/flash_memory.h）を、ここで仮に作る。Flash の代わりに配列を使う。
 *   - 消すと、全部の語が 0xFFFFFFFF になる（本物と同じ）
 *   - 消していない語に書こうとしたら、数えておく。前と同じ値なら変わらず、違う値ならその語を壊す（0 にする）。
 *     本物の Flash も、同じ値を書き直しても変わらず、違う値だと前の値と混ざった値になる。HAL もエラーにしない
 *   - 「消すのに失敗する」「何語か書いたところで止まる（電源が切れたときのまね）」もできる
 *
 * ■ テストの内容
 *   1. 一度も保存していないとき：迷路もゴールも読めない（今の迷路は変わらない）
 *   2. 迷路を保存して読み込むと、壁と「入ったか」が全部元どおりになる（でたらめな迷路 20 個）
 *   3. 迷路を読み込むと、「最後に壁を記録した 5 区画」を忘れる
 *   4. 壊れた迷路（中の 1 語が違う、途中で止まった、消すのに失敗した、大きさが違う）は読まない。今の迷路も変わらない
 *   5. ゴールを保存して読み込む。壊れたもの・迷路の外の値は読まない
 *   6. 迷路とゴールは別の場所：片方を保存しても、もう片方は消えない
 *   7. 保存しているあいだは、外側の 4 個の LED（LED1・2・6・7）が点いていて、終わったら消える
 *   8・9. 会場ごとの感度の倍率と、壁制御の目標（ゴールと同じ場所）
 *   10. 大会の迷路の大きさ（ゴールと同じ場所。2026-12-14）
 */
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>

#include "drv/flash_memory.h"
#include "drv/led.h"
#include "maze/maze_map.h"
#include "sys/flash.h"
#include "sys/scheduler.h"
#include "drv/wall.h"

/* 制御周期の割り込みと壁センサ（sys/flash.c が Flash を消す前に止めて待つ）。PC ではないので、何もしない */
void scheduler_stop(void)
{
}

void scheduler_start(void)
{
}

bool wall_is_measuring(void)
{
  return false;
}

/* 迷路を保存したときに書く語の数（目印、大きさ、区画ごとに 5 語、確かめの数） */
#define MAZE_WORD_COUNT (2 + MAZE_SIZE * MAZE_SIZE * 5 + 1)
/* ゴールを保存したときに書く語の数（目印、x、y、確かめの数） */
#define GOAL_WORD_COUNT 13  /* 目印、x、y、感度の倍率 4 つ、壁制御の目標 2 つ、大会の迷路の大きさ、前壁合わせの目標 2 つ、確かめの数（2026-12-15 から） */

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
 * 仮の LED（点いているかを覚えておく）
 * ------------------------------------------------------------------------- */

static bool s_led_on[LED_COUNT + 1];  /* [1]〜[7] を使う */

/* LED を点ける・消す：点いているかを覚える */
void led_set(uint8_t num, bool on)
{
  s_led_on[num] = on;
}

/* LED を全部消す */
void led_all_off(void)
{
  for (int i = 1; i <= LED_COUNT; i++) {
    s_led_on[i] = false;
  }
}

/* 外側の 4 個（LED1・2・6・7）だけが点いていれば true */
static bool only_outer_leds_on(void)
{
  return s_led_on[1] && s_led_on[2] && !s_led_on[3] && !s_led_on[4] && !s_led_on[5] && s_led_on[6] && s_led_on[7];
}

/* 7 個とも消えていれば true */
static bool all_leds_off(void)
{
  for (int i = 1; i <= LED_COUNT; i++) {
    if (s_led_on[i]) {
      return false;
    }
  }
  return true;
}

/* ---------------------------------------------------------------------------
 * 仮の Flash（drv/flash_memory.h の関数を、配列で作る）
 * ------------------------------------------------------------------------- */

static uint32_t s_goal_words[FLASH_AREA_WORD_COUNT];  /* セクタ6 の代わり */
static uint32_t s_maze_words[FLASH_AREA_WORD_COUNT];  /* セクタ7 の代わり */

static int s_goal_erase_count = 0;  /* ゴールの場所を消した回数 */
static int s_maze_erase_count = 0;  /* 迷路の場所を消した回数 */
static int s_rewrite_count = 0;     /* 消していない語に書こうとした回数（0 でなければ、flash.c がおかしい） */
static bool s_erase_fails = false;  /* true なら、消すのに失敗する */
static int s_write_limit = -1;      /* 0 以上なら、この語数を書いたあとは書けない（電源が切れたときのまね） */
static int s_write_count = 0;       /* 書いた語の数 */
static int s_erase_with_leds = 0;   /* 外側の 4 個の LED だけが点いているときに消した回数 */

/* 仮の Flash を、一度も保存していない状態（全部消した状態）にする */
static void reset_flash(void)
{
  for (int i = 0; i < FLASH_AREA_WORD_COUNT; i++) {
    s_goal_words[i] = FLASH_ERASED_WORD;
    s_maze_words[i] = FLASH_ERASED_WORD;
  }
  s_goal_erase_count = 0;
  s_maze_erase_count = 0;
  s_rewrite_count = 0;
  s_erase_fails = false;
  s_write_limit = -1;
  s_write_count = 0;
  s_erase_with_leds = 0;
  led_all_off();
}

/* 仮の Flash の area の index 番目の語 */
static uint32_t get_word(flash_area_t area, int index)
{
  if (area == FLASH_AREA_GOAL) {
    return s_goal_words[index];
  }
  return s_maze_words[index];
}

/* 仮の Flash の area の index 番目の語を value にする */
static void set_word(flash_area_t area, int index, uint32_t value)
{
  if (area == FLASH_AREA_GOAL) {
    s_goal_words[index] = value;
  } else {
    s_maze_words[index] = value;
  }
}

/* 保存場所を消す：全部の語を 0xFFFFFFFF にする。消す瞬間に、外側の 4 個の LED だけが点いていたかも数える */
bool flash_memory_erase(flash_area_t area)
{
  if (only_outer_leds_on()) {
    s_erase_with_leds = s_erase_with_leds + 1;
  }
  if (s_erase_fails) {
    return false;
  }
  for (int i = 0; i < FLASH_AREA_WORD_COUNT; i++) {
    set_word(area, i, FLASH_ERASED_WORD);
  }
  if (area == FLASH_AREA_GOAL) {
    s_goal_erase_count = s_goal_erase_count + 1;
  } else {
    s_maze_erase_count = s_maze_erase_count + 1;
  }
  return true;
}

/* 1 語書く：消したあとの語なら書く。決めた語数を書いたあとは書けない（電源が切れたときのまね） */
bool flash_memory_write_word(flash_area_t area, int index, uint32_t value)
{
  if (index < 0 || index >= FLASH_AREA_WORD_COUNT) {
    return false;
  }
  if (s_write_limit >= 0 && s_write_count >= s_write_limit) {
    return false;  /* 電源が切れた */
  }
  s_write_count = s_write_count + 1;
  if (get_word(area, index) != FLASH_ERASED_WORD) {
    s_rewrite_count = s_rewrite_count + 1;
    if (get_word(area, index) != value) {
      set_word(area, index, 0);  /* 違う値を書くと、おかしな値になる */
    }
    return true;  /* 本物の HAL も、うまくいったと答える */
  }
  set_word(area, index, value);
  return true;
}

/* 1 語読む：保存場所の外なら、消したあとの値を返す */
uint32_t flash_memory_read_word(flash_area_t area, int index)
{
  if (index < 0 || index >= FLASH_AREA_WORD_COUNT) {
    return FLASH_ERASED_WORD;
  }
  return get_word(area, index);
}

/* area の先頭から count 語のうち、消したまま（0xFFFFFFFF）でない語の数 */
static int count_written_words(flash_area_t area, int count)
{
  int written = 0;
  for (int i = 0; i < count; i++) {
    if (get_word(area, i) != FLASH_ERASED_WORD) {
      written = written + 1;
    }
  }
  return written;
}

/* area の先頭の count - 1 語を足し直して、最後の語（確かめの数）に入れる。
 * 中の値を書き換えたあとに呼ぶと、「確かめの数は合っているが、中身がおかしい」保存になる */
static void fix_check_number(flash_area_t area, int count)
{
  uint32_t sum = 0;
  for (int i = 0; i < count - 1; i++) {
    sum = sum + get_word(area, i);
  }
  set_word(area, count - 1, sum);
}

/* ---------------------------------------------------------------------------
 * 迷路を作る・覚えておく・比べる
 * ------------------------------------------------------------------------- */

static unsigned int s_random_seed = 1;

/* 0〜(limit - 1) のでたらめな数（いつも同じ並びになるように、自分で計算する） */
static int random_below(int limit)
{
  s_random_seed = s_random_seed * 1103515245u + 12345u;
  int value = s_random_seed / 65536u;
  return value % limit;  /* limit で割った余りは 0〜(limit - 1) になる（一周させるためではなく、範囲を決めるため） */
}

/* でたらめな壁の状態 */
static wall_state_t random_wall_state(void)
{
  int value = random_below(3);
  if (value == 0) {
    return WALL_UNKNOWN;
  }
  if (value == 1) {
    return WALL_NONE;
  }
  return WALL_EXIST;
}

/* 全部の区画の壁と「入ったか」を、でたらめにした迷路を作る（外周とスタートの東は、決まりどおり壁になる） */
static void make_random_maze(void)
{
  maze_map_init();
  for (int y = 0; y < MAZE_SIZE; y++) {
    for (int x = 0; x < MAZE_SIZE; x++) {
      maze_map_set_wall(x, y, DIR_NORTH, random_wall_state());
      maze_map_set_wall(x, y, DIR_EAST, random_wall_state());
      maze_map_set_wall(x, y, DIR_SOUTH, random_wall_state());
      maze_map_set_wall(x, y, DIR_WEST, random_wall_state());
      maze_map_set_visited(x, y, random_below(2) == 1);
    }
  }
}

/* 覚えておいた迷路 */
static wall_state_t s_saved_walls[MAZE_SIZE][MAZE_SIZE][4];
static bool s_saved_visited[MAZE_SIZE][MAZE_SIZE];

/* 今の迷路を覚えておく */
static void remember_maze(void)
{
  for (int y = 0; y < MAZE_SIZE; y++) {
    for (int x = 0; x < MAZE_SIZE; x++) {
      s_saved_walls[x][y][DIR_NORTH] = maze_map_get_wall(x, y, DIR_NORTH);
      s_saved_walls[x][y][DIR_EAST] = maze_map_get_wall(x, y, DIR_EAST);
      s_saved_walls[x][y][DIR_SOUTH] = maze_map_get_wall(x, y, DIR_SOUTH);
      s_saved_walls[x][y][DIR_WEST] = maze_map_get_wall(x, y, DIR_WEST);
      s_saved_visited[x][y] = maze_map_is_visited(x, y);
    }
  }
}

/* 今の迷路が、覚えておいた迷路と同じなら true */
static bool maze_is_same_as_remembered(void)
{
  for (int y = 0; y < MAZE_SIZE; y++) {
    for (int x = 0; x < MAZE_SIZE; x++) {
      if (s_saved_walls[x][y][DIR_NORTH] != maze_map_get_wall(x, y, DIR_NORTH)) {
        return false;
      }
      if (s_saved_walls[x][y][DIR_EAST] != maze_map_get_wall(x, y, DIR_EAST)) {
        return false;
      }
      if (s_saved_walls[x][y][DIR_SOUTH] != maze_map_get_wall(x, y, DIR_SOUTH)) {
        return false;
      }
      if (s_saved_walls[x][y][DIR_WEST] != maze_map_get_wall(x, y, DIR_WEST)) {
        return false;
      }
      if (s_saved_visited[x][y] != maze_map_is_visited(x, y)) {
        return false;
      }
    }
  }
  return true;
}

/* でたらめな迷路を作って保存し、それとは違う迷路（でたらめな別の迷路）を今の迷路にして覚えておく。
 * 読み込みに失敗したときに「今の迷路が変わらない」ことを調べるための準備 */
static void save_one_and_keep_another(void)
{
  make_random_maze();
  flash_save_maze();
  make_random_maze();
  remember_maze();
}

/* ---------------------------------------------------------------------------
 * 1. 一度も保存していないとき
 * ------------------------------------------------------------------------- */

static void test_never_saved(void)
{
  printf("[1] 一度も保存していないとき\n");
  reset_flash();
  make_random_maze();
  remember_maze();

  check(!flash_load_maze(), "迷路は読めない");
  check(maze_is_same_as_remembered(), "今の迷路は変わらない");

  int goal_x = -7;
  int goal_y = -7;
  check(!flash_load_goal(&goal_x, &goal_y), "ゴールは読めない");
  check(goal_x == -7 && goal_y == -7, "ゴールの x・y には何も入れない");
}

/* ---------------------------------------------------------------------------
 * 2. 迷路を保存して読み込む
 * ------------------------------------------------------------------------- */

static void test_maze_round_trip(void)
{
  printf("[2] 迷路を保存して読み込む（でたらめな迷路 20 個）\n");
  reset_flash();

  int failed_count = 0;
  for (int i = 0; i < 20; i++) {
    make_random_maze();
    remember_maze();
    flash_save_maze();

    maze_map_init();  /* 今の迷路を空にしてから読み込む */
    bool loaded = flash_load_maze();
    if (!loaded || !maze_is_same_as_remembered()) {
      failed_count = failed_count + 1;
    }
  }
  check(failed_count == 0, "読み込んだ迷路が、保存した迷路と同じ");
  check(s_maze_erase_count == 20, "保存するたびに、迷路の場所を 1 回消す");
  check(s_rewrite_count == 0, "消していない語には書かない");
  check(count_written_words(FLASH_AREA_MAZE, FLASH_AREA_WORD_COUNT) == MAZE_WORD_COUNT,
        "書く語の数は 5123（目印、大きさ、32×32 区画 × 5、確かめの数）");
  check(s_maze_words[0] != FLASH_ERASED_WORD && s_maze_words[MAZE_WORD_COUNT - 1] != FLASH_ERASED_WORD,
        "先頭から続けて書く");
  check(s_goal_erase_count == 0 && count_written_words(FLASH_AREA_GOAL, FLASH_AREA_WORD_COUNT) == 0,
        "ゴールの場所には触らない");
  printf("  迷路 1 つで %d 語（%d バイト）を使う\n", MAZE_WORD_COUNT, MAZE_WORD_COUNT * 4);
}

/* ---------------------------------------------------------------------------
 * 3. 読み込むと、最後に壁を記録した 5 区画を忘れる
 * ------------------------------------------------------------------------- */

static void test_load_forgets_recent_cells(void)
{
  printf("[3] 迷路を読み込むと、最後に壁を記録した 5 区画を忘れる\n");
  reset_flash();
  make_random_maze();
  flash_save_maze();

  /* 空の迷路で 5 区画ぶん壁を記録してから（戻せる区画ができる）、保存した迷路を読み込む */
  maze_map_init();
  for (int y = 1; y <= 5; y++) {
    maze_map_record_walls(0, y, DIR_NORTH, false, true, false);
  }
  check(flash_load_maze(), "読み込める");
  remember_maze();

  /* 忘れていなければ、読み込んだ迷路の (0,1)〜(0,5) が、記録する前（空の迷路）の状態に戻ってしまう */
  maze_map_undo_recent_cells();
  check(maze_is_same_as_remembered(), "読み込んだあとに戻そうとしても、何も戻らない");
}

/* ---------------------------------------------------------------------------
 * 4. 壊れた迷路は読まない
 * ------------------------------------------------------------------------- */

static void test_broken_maze(void)
{
  printf("[4] 壊れた迷路は読まない\n");

  /* 中の 1 語（区画の壁）が違う */
  reset_flash();
  save_one_and_keep_another();
  s_maze_words[2000] = s_maze_words[2000] + 1;
  check(!flash_load_maze(), "中の 1 語が違うと読まない");
  check(maze_is_same_as_remembered(), "中の 1 語が違うとき、今の迷路は変わらない（途中まで入れない）");

  /* 最後の区画の「入ったか」が違う（最後まで調べてから入れるか） */
  reset_flash();
  save_one_and_keep_another();
  s_maze_words[MAZE_WORD_COUNT - 2] = s_maze_words[MAZE_WORD_COUNT - 2] + 1;
  check(!flash_load_maze(), "最後の区画が違うと読まない");
  check(maze_is_same_as_remembered(), "最後の区画が違うとき、今の迷路は変わらない（途中まで入れない）");

  /* 確かめの数が違う */
  reset_flash();
  save_one_and_keep_another();
  s_maze_words[MAZE_WORD_COUNT - 1] = s_maze_words[MAZE_WORD_COUNT - 1] + 1;
  check(!flash_load_maze(), "確かめの数が違うと読まない");

  /* 書いている途中で止まった（電源が切れた） */
  reset_flash();
  s_write_limit = 3000;
  save_one_and_keep_another();
  check(!flash_load_maze(), "途中までしか書けなかった迷路は読まない");
  check(maze_is_same_as_remembered(), "途中までしか書けなかったとき、今の迷路は変わらない");

  /* 前に保存した迷路があるところで、消すのに失敗した */
  reset_flash();
  make_random_maze();
  flash_save_maze();
  s_erase_fails = true;
  save_one_and_keep_another();
  check(!flash_load_maze(), "消すのに失敗して、前の迷路の上に書いてしまったものは読まない");
  check(maze_is_same_as_remembered(), "消すのに失敗したとき、今の迷路は変わらない");

  /* 大きさが違う（確かめの数は合わせておく） */
  reset_flash();
  save_one_and_keep_another();
  s_maze_words[1] = 16;
  fix_check_number(FLASH_AREA_MAZE, MAZE_WORD_COUNT);
  check(!flash_load_maze(), "大きさが違う迷路は読まない");
  check(maze_is_same_as_remembered(), "大きさが違うとき、今の迷路は変わらない");

  /* 目印が違う（確かめの数は合わせておく） */
  reset_flash();
  save_one_and_keep_another();
  s_maze_words[0] = 12345;
  fix_check_number(FLASH_AREA_MAZE, MAZE_WORD_COUNT);
  check(!flash_load_maze(), "目印が違うものは読まない");
}

/* ---------------------------------------------------------------------------
 * 5. ゴール
 * ------------------------------------------------------------------------- */

static void test_goal(void)
{
  printf("[5] ゴールを保存して読み込む\n");
  reset_flash();
  int goal_x = 0;
  int goal_y = 0;

  check(flash_save_goal(20, 3), "保存できたら true を返す");
  check(flash_load_goal(&goal_x, &goal_y), "保存したゴールを読める");
  check(goal_x == 20 && goal_y == 3, "読んだゴールは (20, 3)");
  /* 書くのは 13 語。壁制御の目標・前壁合わせの目標を測っていないときの 2 語ずつは、消したままと同じ 0xFFFFFFFF を書くので、数えると 9 */
  check(count_written_words(FLASH_AREA_GOAL, FLASH_AREA_WORD_COUNT) == GOAL_WORD_COUNT - 4,
        "書く語の数は 13（目印、x、y、感度の倍率 4 つ、壁制御の目標 2 つ、大会の迷路の大きさ、前壁合わせの目標 2 つ、確かめの数）");

  flash_save_goal(5, 30);
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 5 && goal_y == 30, "保存し直すと、新しいゴール (5, 30) を読める");
  check(s_goal_erase_count == 2 && s_rewrite_count == 0, "保存するたびに、ゴールの場所を消してから書く");
  check(s_maze_erase_count == 0 && count_written_words(FLASH_AREA_MAZE, FLASH_AREA_WORD_COUNT) == 0,
        "迷路の場所には触らない");

  /* 壊れたゴール */
  s_goal_words[1] = 21;
  goal_x = -7;
  goal_y = -7;
  check(!flash_load_goal(&goal_x, &goal_y), "x が違う（確かめの数が合わない）ゴールは読まない");
  check(goal_x == -7 && goal_y == -7, "読めないときは、ゴールの x・y に何も入れない");

  /* 迷路の外の値（確かめの数は合わせておく） */
  flash_save_goal(5, 30);
  s_goal_words[1] = 40;
  fix_check_number(FLASH_AREA_GOAL, GOAL_WORD_COUNT);
  check(!flash_load_goal(&goal_x, &goal_y), "迷路の外の値は読まない");

  /* 書いている途中で止まった */
  reset_flash();
  s_write_limit = 2;
  flash_save_goal(8, 9);
  check(!flash_load_goal(&goal_x, &goal_y), "途中までしか書けなかったゴールは読まない");
}

/* ---------------------------------------------------------------------------
 * 6. 迷路とゴールは別の場所
 * ------------------------------------------------------------------------- */

static void test_separate_areas(void)
{
  printf("[6] 迷路とゴールは別の場所\n");
  reset_flash();

  make_random_maze();
  remember_maze();
  flash_save_maze();
  flash_save_goal(12, 7);

  /* ゴールを保存したあとも、迷路を読める */
  maze_map_init();
  check(flash_load_maze() && maze_is_same_as_remembered(), "ゴールを保存しても、迷路は消えない");

  /* 迷路を保存し直したあとも、ゴールを読める */
  make_random_maze();
  flash_save_maze();
  int goal_x = 0;
  int goal_y = 0;
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 12 && goal_y == 7, "迷路を保存しても、ゴールは消えない");
}

/* ---------------------------------------------------------------------------
 * 8. 会場ごとの感度の倍率（ゴールと同じ場所。2026-11-10）
 * ------------------------------------------------------------------------- */

/* 2 つの倍率がほぼ同じか（保存すると小数 4 けたになるので、0.0001 まで） */
static bool scale_is_near(float a, float b)
{
  return fabsf(a - b) < 0.0001f;
}

/* 倍率 4 つを作る */
static sensor_scale_t make_scale(float front_left, float left, float right, float front_right)
{
  sensor_scale_t scale;
  scale.front_left = front_left;
  scale.left = left;
  scale.right = right;
  scale.front_right = front_right;
  return scale;
}

/* 倍率 4 つが、決めた値とほぼ同じか */
static bool scale_matches(sensor_scale_t scale, float front_left, float left, float right, float front_right)
{
  return scale_is_near(scale.front_left, front_left) && scale_is_near(scale.left, left)
         && scale_is_near(scale.right, right) && scale_is_near(scale.front_right, front_right);
}

static void test_sensor_scale(void)
{
  printf("[8] 会場ごとの感度の倍率\n");
  int goal_x = 0;
  int goal_y = 0;

  reset_flash();
  check(scale_matches(flash_load_sensor_scale(), 1.0f, 1.0f, 1.0f, 1.0f), "保存したことがなければ、倍率は全部 1");

  flash_save_sensor_scale(make_scale(1.0213f, 0.9512f, 1.25f, 0.8f));
  check(scale_matches(flash_load_sensor_scale(), 1.0213f, 0.9512f, 1.25f, 0.8f), "保存した倍率を読める（小数 4 けたまで）");
  check(!flash_load_goal(&goal_x, &goal_y), "ゴールを入れたことがなく、倍率だけを保存したときは、ゴールは読めない");

  flash_save_goal(7, 9);
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 7 && goal_y == 9, "倍率のあとにゴールを保存すると、ゴールを読める");
  check(scale_matches(flash_load_sensor_scale(), 1.0213f, 0.9512f, 1.25f, 0.8f), "ゴールを保存しても、倍率は消えない");

  flash_save_sensor_scale(make_scale(1.1f, 1.2f, 1.3f, 1.4f));
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 7 && goal_y == 9, "倍率を保存し直しても、ゴールは消えない");
  check(scale_matches(flash_load_sensor_scale(), 1.1f, 1.2f, 1.3f, 1.4f), "保存し直した倍率を読める");

  /* 壊れた保存：確かめの数が合わない */
  s_goal_words[4] = 12345;
  check(scale_matches(flash_load_sensor_scale(), 1.0f, 1.0f, 1.0f, 1.0f), "壊れているときは、倍率は全部 1");
  check(!flash_load_goal(&goal_x, &goal_y), "壊れているときは、ゴールも読まない");

  /* 2026-11-10 より前の形（目印 "GOA1"、x、y、確かめの数）で保存したゴール */
  reset_flash();
  s_goal_words[0] = 0x474F4131;
  s_goal_words[1] = 12;
  s_goal_words[2] = 13;
  fix_check_number(FLASH_AREA_GOAL, 4);
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 12 && goal_y == 13, "前の形で保存したゴールも読める");
  check(scale_matches(flash_load_sensor_scale(), 1.0f, 1.0f, 1.0f, 1.0f), "前の形のときは、倍率は全部 1");
  flash_save_sensor_scale(make_scale(1.05f, 1.0f, 1.0f, 1.0f));
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 12 && goal_y == 13,
        "前の形のゴールのあとに倍率を保存しても、ゴールは消えない（今の形で書き直す）");

  /* 2026-11-10 の途中の形（目印 "GOA2"、x、y、倍率 4 つ、確かめの数） */
  reset_flash();
  s_goal_words[0] = 0x474F4132;
  s_goal_words[1] = 3;
  s_goal_words[2] = 4;
  s_goal_words[3] = 11000;
  s_goal_words[4] = 9000;
  s_goal_words[5] = 10000;
  s_goal_words[6] = 10000;
  fix_check_number(FLASH_AREA_GOAL, 8);
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 3 && goal_y == 4, "途中の形で保存したゴールも読める");
  check(scale_matches(flash_load_sensor_scale(), 1.1f, 0.9f, 1.0f, 1.0f), "途中の形で保存した倍率も読める");
  check(!flash_load_wall_reference().is_set, "途中の形には壁制御の目標がないので、目標は「測っていない」");
}

/* ---------------------------------------------------------------------------
 * 9. 壁制御の目標（ゴール・倍率と同じ場所。2026-11-10）
 * ------------------------------------------------------------------------- */

static void test_wall_reference(void)
{
  printf("[9] 壁制御の目標\n");
  int goal_x = 0;
  int goal_y = 0;

  reset_flash();
  check(!flash_load_wall_reference().is_set, "保存したことがなければ、目標は「測っていない」");

  flash_save_goal(5, 6);
  flash_save_sensor_scale(make_scale(1.1f, 0.9f, 0.95f, 1.0f));
  wall_reference_t reference;
  reference.is_set = true;
  reference.left = 1352.4f;
  reference.right = 801.6f;
  flash_save_wall_reference(reference);
  wall_reference_t loaded = flash_load_wall_reference();
  check(loaded.is_set && fabsf(loaded.left - 1352.4f) < 0.06f && fabsf(loaded.right - 801.6f) < 0.06f,
        "保存した目標を読める（小数 1 けたまで）");
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 5 && goal_y == 6, "目標を保存しても、ゴールは消えない");
  check(scale_matches(flash_load_sensor_scale(), 1.1f, 0.9f, 0.95f, 1.0f), "目標を保存しても、倍率は消えない");

  flash_save_sensor_scale(make_scale(1.2f, 1.0f, 1.0f, 1.0f));
  check(flash_load_wall_reference().is_set && fabsf(flash_load_wall_reference().left - 1352.4f) < 0.06f,
        "倍率を保存しても、目標は消えない");
  flash_save_goal(8, 8);
  check(flash_load_wall_reference().is_set, "ゴールを保存しても、目標は消えない");

  /* 前壁合わせの目標（2026-12-15）も、ほかを消さずに保存できる */
  front_reference_t front;
  front.is_set = true;
  front.front_left = 3250.3f;
  front.front_right = 3301.7f;
  flash_save_front_reference(front);
  front_reference_t front_loaded = flash_load_front_reference();
  check(front_loaded.is_set && fabsf(front_loaded.front_left - 3250.3f) < 0.06f && fabsf(front_loaded.front_right - 3301.7f) < 0.06f,
        "保存した前壁合わせの目標を読める（小数 1 けたまで）");
  check(flash_load_wall_reference().is_set && fabsf(flash_load_wall_reference().left - 1352.4f) < 0.06f,
        "前壁合わせの目標を保存しても、壁制御の目標は消えない");
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 8 && goal_y == 8, "前壁合わせの目標を保存しても、ゴールは消えない");
  flash_save_wall_reference(reference);
  flash_save_contest_size(32);
  check(flash_load_front_reference().is_set && fabsf(flash_load_front_reference().front_left - 3250.3f) < 0.06f,
        "壁制御の目標・大会の大きさを保存しても、前壁合わせの目標は消えない");

  /* 元に戻す（倍率 1、2 つの目標なし）。大会の大きさは消えない */
  wall_reference_t none;
  none.is_set = false;
  none.left = 0.0f;
  none.right = 0.0f;
  front_reference_t front_none;
  front_none.is_set = false;
  front_none.front_left = 0.0f;
  front_none.front_right = 0.0f;
  flash_save_venue_values(make_scale(1.0f, 1.0f, 1.0f, 1.0f), none, front_none);
  check(!flash_load_wall_reference().is_set && scale_matches(flash_load_sensor_scale(), 1.0f, 1.0f, 1.0f, 1.0f),
        "元に戻すと、倍率は 1、目標は「測っていない」");
  check(!flash_load_front_reference().is_set, "元に戻すと、前壁合わせの目標も「測っていない」");
  check(flash_load_contest_size() == 32, "元に戻しても、大会の大きさは消えない");
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 8 && goal_y == 8, "元に戻しても、ゴールは消えない");
}

/* ---------------------------------------------------------------------------
 * 10. 大会の迷路の大きさ（ゴール・倍率・目標と同じ場所。2026-12-14）
 * ------------------------------------------------------------------------- */

static void test_contest_size(void)
{
  printf("[10] 大会の迷路の大きさ\n");
  int goal_x = 0;
  int goal_y = 0;

  reset_flash();
  check(flash_load_contest_size() == 16, "保存したことがなければ、16×16");

  flash_save_contest_size(32);
  check(flash_load_contest_size() == 32, "保存した 32×32 を読める");
  check(!flash_load_goal(&goal_x, &goal_y), "大きさだけを保存したときは、ゴールは読めない");

  flash_save_goal(4, 5);
  flash_save_sensor_scale(make_scale(1.1f, 0.9f, 0.95f, 1.0f));
  wall_reference_t reference;
  reference.is_set = true;
  reference.left = 1000.0f;
  reference.right = 900.0f;
  flash_save_wall_reference(reference);
  check(flash_load_contest_size() == 32, "ゴール・倍率・目標を保存しても、大きさは消えない");

  flash_save_contest_size(16);
  check(flash_load_contest_size() == 16, "保存し直した 16×16 を読める");
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 4 && goal_y == 5, "大きさを保存しても、ゴールは消えない");
  check(scale_matches(flash_load_sensor_scale(), 1.1f, 0.9f, 0.95f, 1.0f), "大きさを保存しても、倍率は消えない");
  check(flash_load_wall_reference().is_set && fabsf(flash_load_wall_reference().left - 1000.0f) < 0.06f,
        "大きさを保存しても、目標は消えない");

  /* 16・32 でない数が入っていたら（確かめの数は合わせておく）、16×16 として読む */
  flash_save_contest_size(32);
  s_goal_words[9] = 20;
  fix_check_number(FLASH_AREA_GOAL, GOAL_WORD_COUNT);
  check(flash_load_contest_size() == 16, "16・32 でない数は、16×16 として読む");

  /* 2026-12-14 より前の形（目印 "GOA3"、x、y、倍率 4 つ、目標 2 つ、確かめの数） */
  reset_flash();
  s_goal_words[0] = 0x474F4133;
  s_goal_words[1] = 6;
  s_goal_words[2] = 7;
  s_goal_words[3] = 12000;
  s_goal_words[4] = 10000;
  s_goal_words[5] = 10000;
  s_goal_words[6] = 10000;
  s_goal_words[7] = 13524;
  s_goal_words[8] = 8016;
  fix_check_number(FLASH_AREA_GOAL, 10);
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 6 && goal_y == 7, "前の形で保存したゴールも読める");
  check(scale_matches(flash_load_sensor_scale(), 1.2f, 1.0f, 1.0f, 1.0f), "前の形で保存した倍率も読める");
  check(flash_load_wall_reference().is_set && fabsf(flash_load_wall_reference().left - 1352.4f) < 0.06f,
        "前の形で保存した目標も読める");
  check(flash_load_contest_size() == 16, "前の形には大きさがないので、16×16");
  flash_save_contest_size(32);
  check(flash_load_contest_size() == 32 && flash_load_goal(&goal_x, &goal_y) && goal_x == 6 && goal_y == 7,
        "前の形のあとに大きさを保存すると、ゴールは消えずに今の形で書き直す");

  /* 2026-12-15 より前の形（目印 "GOA4"、x、y、倍率 4 つ、目標 2 つ、大きさ、確かめの数） */
  reset_flash();
  s_goal_words[0] = 0x474F4134;
  s_goal_words[1] = 6;
  s_goal_words[2] = 7;
  s_goal_words[3] = 12000;
  s_goal_words[4] = 10000;
  s_goal_words[5] = 10000;
  s_goal_words[6] = 10000;
  s_goal_words[7] = 13524;
  s_goal_words[8] = 8016;
  s_goal_words[9] = 32;
  fix_check_number(FLASH_AREA_GOAL, 11);
  check(flash_load_goal(&goal_x, &goal_y) && goal_x == 6 && goal_y == 7, "GOA4 の形で保存したゴールも読める");
  check(scale_matches(flash_load_sensor_scale(), 1.2f, 1.0f, 1.0f, 1.0f), "GOA4 の形で保存した倍率も読める");
  check(flash_load_wall_reference().is_set && fabsf(flash_load_wall_reference().left - 1352.4f) < 0.06f,
        "GOA4 の形で保存した壁制御の目標も読める");
  check(flash_load_contest_size() == 32, "GOA4 の形で保存した大きさも読める");
  check(!flash_load_front_reference().is_set, "GOA4 の形には前壁合わせの目標がないので、「測っていない」");

  /* 消すのに失敗したら false を返す（呼ぶ側が「できなかった」を出す。2026-12-14） */
  reset_flash();
  s_erase_fails = true;
  check(!flash_save_goal(5, 6), "消すのに失敗したら、ゴールの保存は false を返す");
  check(!flash_save_contest_size(32), "消すのに失敗したら、大会の大きさの保存も false を返す");
  s_erase_fails = false;
  check(flash_save_contest_size(32), "消せれば、保存は true を返す");

  /* 迷路の保存も、消すのに失敗したら false を返す（探索が「できなかった」を出す。2026-12-15） */
  reset_flash();
  make_random_maze();
  s_erase_fails = true;
  check(!flash_save_maze(), "消すのに失敗したら、迷路の保存は false を返す");
  s_erase_fails = false;
  check(flash_save_maze(), "消せれば、迷路の保存は true を返す");
}

/* ---------------------------------------------------------------------------
 * 7. 保存しているあいだの表示
 * ------------------------------------------------------------------------- */

static void test_saving_leds(void)
{
  printf("[7] 保存しているあいだの LED\n");
  reset_flash();

  make_random_maze();
  flash_save_maze();
  check(s_erase_with_leds == 1, "迷路を保存するとき、消す前に外側の 4 個（LED1・2・6・7）を点ける");
  check(all_leds_off(), "迷路を保存し終わったら、LED を消す");

  /* ゴールを入れたあとは、LED3〜7 にゴールの値が出ている（例：y = 15 → LED4〜7 が点いている）。その状態から保存する */
  led_set(4, true);
  led_set(5, true);
  led_set(6, true);
  led_set(7, true);
  flash_save_goal(3, 15);
  check(s_erase_with_leds == 2, "ゴールを保存するときも、それまでの表示を消して、外側の 4 個だけを点ける");
  check(all_leds_off(), "ゴールを保存し終わったら、LED を消す");

  int goal_x = 0;
  int goal_y = 0;
  flash_load_maze();
  flash_load_goal(&goal_x, &goal_y);
  check(all_leds_off(), "読み込むときは、LED を点けない");
}

/* ---------------------------------------------------------------------------
 * main
 * ------------------------------------------------------------------------- */

int main(void)
{
  test_never_saved();
  test_maze_round_trip();
  test_load_forgets_recent_cells();
  test_broken_maze();
  test_goal();
  test_separate_areas();
  test_saving_leds();
  test_sensor_scale();
  test_wall_reference();
  test_contest_size();

  if (s_fail_count == 0) {
    printf("すべて成功\n");
    return 0;
  }
  printf("失敗: %d 件\n", s_fail_count);
  return 1;
}
