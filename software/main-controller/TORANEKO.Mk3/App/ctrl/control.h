/*
 * control.h
 * 速度と角度の制御：目標の速さ・向きになるように、モーターにかける電圧を決める
 */
#ifndef CTRL_CONTROL_H
#define CTRL_CONTROL_H

#include <stdbool.h>

void control_start(void);
void control_restart(void);
void control_set_heading_hold(bool on);
void control_set_heading_hold_without_walls(bool on);
void control_set_failsafe_relaxed(bool on);
void control_stop(void);
void control_update(void);
void control_set_wall_control(bool on);
void control_set_on_diagonal(bool on);
void control_set_diag_control(bool on);
void control_reset_heading_reference(void);
void control_turn_heading_reference(float angle_deg);
float control_get_heading_error_45_deg(void);
void control_set_heading_auto_reset(bool on);
void control_set_front_align(bool on);
void control_set_open_loop_forward(bool on, float voltage_v);
bool control_is_running(void);

/* 前壁合わせで、動いてよい距離の端（前へ ALIGN_FORWARD_LIMIT_MM・後ろへ ALIGN_BACKWARD_LIMIT_MM）で止めているか（2026-12-18） */
bool control_is_front_align_at_limit(void);

/* 制御を始めてからの位置のずれ [mm] と、角度のずれ [deg]（目標の向き − ジャイロの角度）。動作確認用 */
float control_get_position_error_mm(void);
float control_get_angle_error_deg(void);
float control_get_heading_hold_omega_deg_s(void);  /* 向きを戻すために、最後に足した角速度 [deg/s]（テストで使う） */

/* フェイルセーフで止めたわけ（最後に止めたもの。control_start()・control_restart() で「なし」に戻る） */
typedef enum {
  CONTROL_FAILSAFE_NONE,      /* まだ止めていない */
  CONTROL_FAILSAFE_POSITION,  /* 位置のずれが大きすぎた */
  CONTROL_FAILSAFE_ANGLE,     /* 角度のずれが大きすぎた */
  CONTROL_FAILSAFE_SLOW,      /* 目標の速さより、ずっと遅かった（ぶつかった。F2） */
  CONTROL_FAILSAFE_STALL,     /* 走っているはずなのに、ほとんど進んでいなかった（壁を押し続けた。F3） */
} control_failsafe_reason_t;

control_failsafe_reason_t control_get_failsafe_reason(void);

#endif /* CTRL_CONTROL_H */
