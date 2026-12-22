/*
 * turn_test.h
 * 最短走行のターン（大回り・斜め）を 1 つずつ走らせて調整する（モード3 No.1〜12。左だけ。No.8・9 は斜めの直進のテスト、No.10〜12 は滑りを測る走行。中身は turn_test.c）
 */
#ifndef SYS_TURN_TEST_H
#define SYS_TURN_TEST_H

void turn_test_run(int number);

#endif /* SYS_TURN_TEST_H */
