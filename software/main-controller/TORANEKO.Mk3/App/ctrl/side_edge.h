/*
 * side_edge.h
 * 横のセンサで、壁の終わり・柱の端（値が下がるところ）を見つける（中身は ctrl/side_edge.c）
 */
#ifndef CTRL_SIDE_EDGE_H
#define CTRL_SIDE_EDGE_H

#include <stdbool.h>
#include <stdint.h>

void side_edge_reset(void);
void side_edge_update(float distance_mm, int32_t left_value, int32_t right_value, bool is_straight);

/* 見つけた端の記録（左右それぞれ、いちばん新しいもの）。is_left が true なら左、false なら右。
 *   count       ：これまでに見つけた数（増えたら、新しい端を見つけた）
 *   distance_mm ：見つけた端の、走った距離（エンコーダで測った値）[mm]
 *   is_pillar   ：柱だけ（前も後ろも壁がない）なら true、壁の終わりなら false
 *   peak_value  ：見つけたときの山の高さ（覚えた中のいちばん高い値）
 *   boundary_mm ：端の位置から求めた、区画の境目の、走った距離 [mm] */
int side_edge_get_count(bool is_left);
float side_edge_get_distance_mm(bool is_left);
bool side_edge_is_pillar(bool is_left);
int32_t side_edge_get_peak_value(bool is_left);
float side_edge_get_boundary_mm(bool is_left);

/* 急に下がり始めたところ（1mm で 4% 以上下がった。ctrl/side_edge.c の「■ 急に下がり始めたところ」。2026-12-25）の記録。
 * 柱だけの目印を、山の半分より早く見つけるために使う（ctrl/run.c）。壁の継ぎ目でも見つかるので、地図で柱だけのところだけで使う
 *   drop_count       ：これまでに見つけた数（増えたら、新しく見つけた）
 *   drop_distance_mm ：いちばん新しく見つけたところの、走った距離（エンコーダで測った値）[mm] */
int side_edge_get_drop_count(bool is_left);
float side_edge_get_drop_distance_mm(bool is_left);

/* 地図で目印の種類がわかっているときの、区画の境目の、走った距離 [mm]（ctrl/run.c の正面から入るターンの前距離）
 *   wall_end_boundary_mm ：いちばん新しい端（山の半分）を、壁の終わりとみなしたとき（柱だけか壁の終わりかの見分けは使わない）
 *   pillar_boundary_mm   ：いちばん新しい端（山の半分）を、柱だけとみなしたとき（下がり始めを見落としたときの代わり）
 *   drop_boundary_mm     ：いちばん新しい下がり始めを、柱だけの下がり始めとみなしたとき */
float side_edge_get_wall_end_boundary_mm(bool is_left);
float side_edge_get_pillar_boundary_mm(bool is_left);
float side_edge_get_drop_boundary_mm(bool is_left);

/* 端どうしの間隔（1 本の直進で、同じ側・同じ種類の端が、本当は 90mm ごとにあることから、走った距離の倍率を見る。2026-12-16）
 *   reset_spacing           ：記録を消す（探索・最短走行を始めるとき）
 *   spacing_count           ：数えた間隔の数
 *   spacing_average_mm      ：1 区画あたりの間隔の平均 [mm]。90 より大きければ、走った距離を多く数えている */
void side_edge_reset_spacing(void);
int side_edge_get_spacing_count(void);
float side_edge_get_spacing_average_mm(void);

#endif /* CTRL_SIDE_EDGE_H */
