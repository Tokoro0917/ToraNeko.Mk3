/*
 * pillar_pass.h
 * 横のセンサで、柱の横を通りすぎたところの位置を覚える（くわしくは pillar_pass.c の先頭のコメント）
 */
#ifndef CTRL_PILLAR_PASS_H
#define CTRL_PILLAR_PASS_H

#include <stdbool.h>
#include <stdint.h>

void pillar_pass_reset(void);
void pillar_pass_update(float distance_mm, int32_t left_value, int32_t right_value, bool is_turning);

int pillar_pass_get_count(bool is_left);
float pillar_pass_get_distance_mm(bool is_left);

#endif /* CTRL_PILLAR_PASS_H */
