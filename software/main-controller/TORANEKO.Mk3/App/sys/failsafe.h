/*
 * failsafe.h
 * 異常（ぶつかった、壁を押し続けている）を見つけて、機体を止める
 *
 * 中身（failsafe.c）は、止まっているかを覚えておくところ。異常を見つけるのは ctrl/control.c
 * （位置・角度のずれ、速さの異常。決めたことは KOGUMA_PORTING.md の F）。
 *   failsafe_is_stopped()  フェイルセーフで止まっているとき true
 *   failsafe_clear()       フェイルセーフを解除して、またモーターを動かせるようにする
 *   failsafe_stop()        モーターを止めて、フェイルセーフで止まった状態にする
 * PC のテストでは、test/ の中の仮の関数（test_maze.c の「仮の機体」、test_mode.c）がこの関数を持っている。
 */
#ifndef SYS_FAILSAFE_H
#define SYS_FAILSAFE_H

#include <stdbool.h>

bool failsafe_is_stopped(void);
void failsafe_clear(void);
void failsafe_stop(void);

#endif /* SYS_FAILSAFE_H */
