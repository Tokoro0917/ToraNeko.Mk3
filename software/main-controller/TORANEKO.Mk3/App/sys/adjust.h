/*
 * adjust.h
 * 動きを 1 つずつ走らせて調整する（モード2・4・6。MODES.md）
 */
#ifndef SYS_ADJUST_H
#define SYS_ADJUST_H

void adjust_straight(void);
void adjust_straight_long(void);
void adjust_pivot_180(void);
void adjust_slalom_90(void);
void adjust_straight_along_wall(void);
void adjust_uturn(void);
void adjust_front_align(void);
void adjust_print_last_result(void);
void adjust_forget_last_result(void);
void adjust_suction_on(void);
void adjust_suction_force(void);
void adjust_accel_test(int number);
void adjust_motor_test(int number);
void adjust_gyro_scale(void);

#endif /* SYS_ADJUST_H */
