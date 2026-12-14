/*
 * goal.h
 * ゴールの位置（MODES.md のモード7 No.14）
 *
 * ゴールは「左下の区画 (x, y)」と大きさ（幅・高さ）で表す。
 *   - 大きさは 2×2 で決まり（下の GOAL_WIDTH、GOAL_HEIGHT）。違う大きさの大会では、ここを書き換えて書き込み直す
 *   - 位置は機体で入れて Flash に保存し、電源を入れたときに読む。一度も入れていなければ 16×16 の迷路の中央の 2×2（(7, 7)）
 *
 * 大会の迷路の大きさ（モード7 No.13。2026-12-14。作者の依頼）も、ここで持つ。
 *   - ふつうの大会は 16×16、全日本だけ 32×32。探索の時間の上限を、これで切り替える（sys/explore.c の「時間で帰る」）
 *   - 機体で選んで Flash に保存し、電源を入れたときに読む。一度も選んでいなければ 16×16
 *   - ゴールがその大きさの迷路からはみ出すとき（32×32 の (15, 15) のまま 16×16 にしたとき）は、ゴールを (7, 7) に戻す（2026-12-14）
 *   - 迷路の地図（maze/maze_map.h の MAZE_SIZE）は、どちらでも 32×32 のまま（16×16 の大会でも、そのまま使える。MODES.md のモード0）
 */
#ifndef SYS_GOAL_H
#define SYS_GOAL_H

#include <stdbool.h>

#include "maze/maze_map.h"

#define GOAL_WIDTH  2  /* ゴールの幅 [区画] */
#define GOAL_HEIGHT 2  /* ゴールの高さ [区画] */

/* 入れられる位置の最大（ゴールが迷路からはみ出さないように） */
#define GOAL_X_MAX (MAZE_SIZE - GOAL_WIDTH)
#define GOAL_Y_MAX (MAZE_SIZE - GOAL_HEIGHT)

/* 一度も入れていないとき（Flash にゴールがないとき）の位置。
 * 2026-10-24 に作者が (7, 7) に決めた（16×16 の迷路の中央の 2×2。その前は、試走の 4×4 の迷路の (2, 2)）。
 * 32×32 の大会では、モード7 No.14 で中央 (15, 15) を入れる */
#define GOAL_DEFAULT_X 7
#define GOAL_DEFAULT_Y 7

/* 大会の迷路の大きさ [区画]（縦横どちらも）。この 2 つのどちらか */
#define CONTEST_SIZE_16 16  /* ふつうの大会 */
#define CONTEST_SIZE_32 32  /* 全日本 */
#define CONTEST_SIZE_DEFAULT CONTEST_SIZE_16  /* 一度も選んでいないとき */

void goal_init(void);
int goal_get_x(void);
int goal_get_y(void);
bool goal_is_valid(int goal_x, int goal_y);
bool goal_set(int goal_x, int goal_y);
int goal_get_contest_size(void);
bool goal_set_contest_size(int contest_size);

#endif /* SYS_GOAL_H */
