/*
 * flash.h
 * 迷路とゴールの位置、会場ごとの感度の倍率と壁制御の目標・前壁合わせの目標、大会の迷路の大きさを Flash に保存する・読み込む（決めたことは MODES.md の 5、書く形は flash.c の先頭）
 *
 *   flash_save_maze()   今の迷路（maze_map）を保存する。消す・書くのが全部うまくいったら true（2026-12-15）
 *   flash_load_maze()   保存した迷路を、今の迷路（maze_map）に戻す。保存した迷路がない・壊れているときは false
 *   flash_save_goal()   ゴールの位置（左下の区画）を保存する
 *   flash_load_goal()   保存したゴールの位置を goal_x、goal_y に入れる。保存したことがない・壊れているときは false
 *   flash_save_sensor_scale()  会場ごとの感度の倍率を保存する（モード7 No.2。sys/venue.c）
 *   flash_load_sensor_scale()  保存した感度の倍率。保存したことがない・壊れているときは全部 1
 *   flash_save_wall_reference()  壁制御の目標（区画の中心で測った左右の値）を保存する（モード7 No.3。sys/venue.c）
 *   flash_load_wall_reference()  保存した壁制御の目標。保存したことがない・壊れているときは is_set が false
 *   flash_save_front_reference()  前壁合わせの目標（区画の中心で測った左前・右前の値）を保存する（モード7 No.4。sys/venue.c）
 *   flash_load_front_reference()  保存した前壁合わせの目標。保存したことがない・壊れているときは is_set が false
 *   flash_save_venue_values()  倍率と 2 つの目標を一度に保存する（モード7 No.5 で元に戻すとき）
 *   flash_save_contest_size()  大会の迷路の大きさ（16 か 32）を保存する（モード7 No.13。sys/goal.c）
 *   flash_load_contest_size()  保存した大会の迷路の大きさ。保存したことがない・壊れているときは 16
 * ゴールの場所に保存する関数（flash_save_goal() から flash_save_contest_size() まで）は、消す・書くのが全部うまくいったら true を返す
 * （失敗したら false。呼ぶ側は「失敗」の LED を見せる。2026-12-14）。
 * 迷路とゴールは別の場所に保存するので、片方を保存しても、もう片方は消えない。
 * ゴールと感度の倍率・壁制御の目標・大会の迷路の大きさ・前壁合わせの目標は同じ場所に保存するが、どれかを保存するときに、ほかを読んで一緒に書き直すので、消えない。
 *
 * PC のテスト：flash.c そのものは test_flash.c で調べる（Flash は仮の配列）。
 * 探索（test_maze.c の「仮の機体」）とモード選択（test_mode.c）のテストでは、この関数を仮のものに置き換えている。
 *
 * ■ 注意
 * Flash を消して書き込んでいるあいだは CPU が止まる（約 1〜2 秒）。
 * そのあいだは制御の割り込みも動かないので、モーターを止めているときだけ呼ぶ。
 */
#ifndef SYS_FLASH_H
#define SYS_FLASH_H

#include <stdbool.h>

#include "ctrl/wall_ctrl.h"

bool flash_save_maze(void);
bool flash_load_maze(void);
bool flash_save_goal(int goal_x, int goal_y);
bool flash_load_goal(int *goal_x, int *goal_y);
bool flash_save_sensor_scale(sensor_scale_t scale);
sensor_scale_t flash_load_sensor_scale(void);
bool flash_save_wall_reference(wall_reference_t reference);
wall_reference_t flash_load_wall_reference(void);
bool flash_save_front_reference(front_reference_t front_reference);
front_reference_t flash_load_front_reference(void);
bool flash_save_venue_values(sensor_scale_t scale, wall_reference_t reference, front_reference_t front_reference);
bool flash_save_contest_size(int contest_size);
int flash_load_contest_size(void);

#endif /* SYS_FLASH_H */
