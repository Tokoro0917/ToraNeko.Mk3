/*
 * goal.c
 * ゴールの位置（MODES.md のモード7 No.14）と、大会の迷路の大きさ（No.13）。Flash に保存し、電源を入れたときに読む
 */
#include "sys/goal.h"

#include "sys/flash.h"

/* 今のゴールの左下の区画 */
static int s_goal_x = GOAL_DEFAULT_X;
static int s_goal_y = GOAL_DEFAULT_Y;

/* 今の大会の迷路の大きさ（CONTEST_SIZE_16 か CONTEST_SIZE_32） */
static int s_contest_size = CONTEST_SIZE_DEFAULT;

/* 電源を入れたときに呼ぶ。Flash に保存したゴールを読む。
 * 保存したことがない、または値がおかしいときは、基準のゴール（goal.h の GOAL_DEFAULT_X・Y）にする */
void goal_init(void)
{
  int goal_x = GOAL_DEFAULT_X;
  int goal_y = GOAL_DEFAULT_Y;
  bool loaded = flash_load_goal(&goal_x, &goal_y);

  if (loaded && goal_is_valid(goal_x, goal_y)) {
    s_goal_x = goal_x;
    s_goal_y = goal_y;
  } else {
    s_goal_x = GOAL_DEFAULT_X;
    s_goal_y = GOAL_DEFAULT_Y;
  }

  /* 大会の迷路の大きさ（保存したことがなければ、flash_load_contest_size() が 16 を返す） */
  s_contest_size = flash_load_contest_size();
}

/* 今のゴールの左下の区画の x */
int goal_get_x(void)
{
  return s_goal_x;
}

/* 今のゴールの左下の区画の y */
int goal_get_y(void)
{
  return s_goal_y;
}

/* 左下の区画が (goal_x, goal_y) のゴールを使えるか。
 * 迷路からはみ出すときと、スタートの区画 (0, 0) を含むときは使えない */
bool goal_is_valid(int goal_x, int goal_y)
{
  if (goal_x < 0 || goal_x > GOAL_X_MAX) {
    return false;
  }
  if (goal_y < 0 || goal_y > GOAL_Y_MAX) {
    return false;
  }
  if (maze_is_in_area(0, 0, goal_x, goal_y, GOAL_WIDTH, GOAL_HEIGHT)) {
    return false;  /* スタートの区画を含む */
  }
  return true;
}

/* ゴールを (goal_x, goal_y) にして、Flash に保存する。使えない位置なら何もしないで false。
 * Flash に保存できなかったときも false（ゴールは変えるが、電源を切ると前のゴールに戻る）。
 * Flash に書いているあいだは CPU が止まるので、モーターを止めているときに呼ぶ */
bool goal_set(int goal_x, int goal_y)
{
  if (!goal_is_valid(goal_x, goal_y)) {
    return false;
  }
  s_goal_x = goal_x;
  s_goal_y = goal_y;
  return flash_save_goal(goal_x, goal_y);
}

/* 今の大会の迷路の大きさ（CONTEST_SIZE_16 か CONTEST_SIZE_32） */
int goal_get_contest_size(void)
{
  return s_contest_size;
}

/* 大会の迷路の大きさを contest_size にして、Flash に保存する。CONTEST_SIZE_32 でなければ CONTEST_SIZE_16 にする。
 * Flash に保存できたら true（できなくても大きさは変えるが、電源を切ると前の大きさに戻る）。
 * Flash に書いているあいだは CPU が止まるので、モーターを止めているときに呼ぶ */
bool goal_set_contest_size(int contest_size)
{
  if (contest_size == CONTEST_SIZE_32) {
    s_contest_size = CONTEST_SIZE_32;
  } else {
    s_contest_size = CONTEST_SIZE_16;
  }
  return flash_save_contest_size(s_contest_size);
}
