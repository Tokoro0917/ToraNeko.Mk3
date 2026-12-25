/*
 * test_wall_ctrl.c
 * 壁の終わりの見分け（ctrl/wall_ctrl.c の WALL_END_*。2026-11-04）の PC 上でのテスト。実機がなくても動く
 *
 * ビルドと実行（このフォルダで）:  make
 *
 * 壁センサ（drv/wall.c）は、ここで仮に作る（テストが決めた値を答える）。走った距離を 1mm ずつ進めながら
 * wall_ctrl_update_end_check() を呼び、横の壁の補正に使える壁（wall_ctrl_get_side_walls_used()）を調べる。
 *   1. 壁の値が変わらなければ、左右とも使える
 *   2. 壁の終わり（6mm で 60 より大きく下がる）では、下限（左 1000）を切る前でも、左の壁を使わなくなる
 *   3. 下がり方がゆっくり（横に少しずつ寄るくらい）なら、使い続ける
 *   4. 壁の終わりとみなしてから 15mm 進んで、値が下がっていなければ、また使う
 *   5. 止まっているあいだは、値が変わっても見分けない（距離あたりで見るので）
 * 壁の終わり・柱の端を見つける処理（ctrl/side_edge.c。2026-11-04）も調べる：
 *   6. 壁の終わり（高い値から下がる）を 1 回だけ見つけ、「壁の終わり」と見分け、半分を切った位置を端とする
 *   7. 柱だけ（低い山）を 1 回だけ見つけ、「柱だけ」と見分ける。境目は、端＋柱の距離
 *   8. 何もないところで、値が少しゆれても見つけない
 *   9. 直進でないあいだ（ターン）は見つけず、直進に戻っても 6mm 進むまでは見つけない
 *  10. 同じ直進の、柱どうしの間隔を数え、ターンをはさんだものは数えない（走った距離の倍率を見るため）
 *  11. 高い柱の山（左 1000。前の高さでの見分けでは壁）でも、0.75H 以上が続いた長さが短ければ「柱だけ」と見分ける（2026-12-18）
 *  12. ターンのすぐあと（山の始まりを見ていない）で短いときは、前と同じく山の高さで見分ける
 *  13. 速いとき（1 回に 2mm 進む）でも、続いた長さを覚えた数ではなく mm で数える
 *
 *   ./test_wall_ctrl --replay ファイル…   実機の走行ログ（モード5 No.4〜6。スタート区画から北へ走ったもの）を読ませて、
 *                                       見つけた端と、区画の境目（90mm ごと）までの距離を出す（ctrl/side_edge.c の値を決めるのに使う）。
 *                                       最後に、端どうしの間隔（1 区画あたり何 mm と数えたか）も出す
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <stdlib.h>
#include <string.h>

#include "ctrl/side_edge.h"
#include "ctrl/wall_ctrl.h"
#include "drv/wall.h"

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
 * 仮の壁センサ（ctrl/wall_ctrl.c が使う drv/wall.c の関数）
 * 左の壁 = 組B の受光 3、右の壁 = 組A の受光 2、左前 = 組A の受光 1、右前 = 組B の受光 4（ctrl/wall_ctrl.c の先頭のコメント）
 * ------------------------------------------------------------------------- */

static int32_t s_fake_left = 1460;   /* 左の壁のセンサの値（区画のまん中の値） */
static int32_t s_fake_right = 815;   /* 右の壁のセンサの値（区画のまん中の値） */
static int32_t s_fake_front_left = 0;   /* 左前のセンサの値（ふだんは 0 = 前に壁はない。前壁合わせの目標のテストだけで使う） */
static int32_t s_fake_front_right = 0;  /* 右前のセンサの値（同じ） */

int32_t wall_get_a_minus_dark(int num)
{
  if (num == 2) {
    return s_fake_right;
  }
  return s_fake_front_left;  /* 左前 */
}

int32_t wall_get_b_minus_dark(int num)
{
  if (num == 3) {
    return s_fake_left;
  }
  return s_fake_front_right;  /* 右前 */
}

/* ---------------------------------------------------------------------------
 * テスト
 * ------------------------------------------------------------------------- */

static float s_distance_mm = 0.0f;  /* 仮の、走った距離 */

/* 左の壁を、横の壁の補正に使えるか（使える壁の 1 が左） */
static bool left_used(void)
{
  int used = wall_ctrl_get_side_walls_used();
  if (used == 1 || used == 3) {
    return true;
  }
  return false;
}

/* 走った距離を 1mm 進めて、左の値を left にし、壁の終わりの見分けを 1 回まわす */
static void step(int32_t left)
{
  s_fake_left = left;
  s_distance_mm = s_distance_mm + 1.0f;
  wall_ctrl_update_end_check(s_distance_mm);
}

/* 左右とも区画のまん中の値で、20mm 進んだところから始め直す */
static void reset(void)
{
  s_fake_left = 1460;
  s_fake_right = 815;
  s_distance_mm = 0.0f;
  wall_ctrl_reset_end_check(s_distance_mm);
  for (int i = 0; i < 20; i++) {
    step(1460);
  }
}

/* ---------------------------------------------------------------------------
 * 壁の終わり・柱の端（ctrl/side_edge.c）
 * ------------------------------------------------------------------------- */

static float s_edge_distance_mm = 0.0f;  /* 仮の、走った距離（side_edge のテスト用） */

/* 1mm 進めて、左の値を left、右の値を 100（何もない）にして、side_edge_update() を呼ぶ */
static void edge_step(int32_t left, bool is_straight)
{
  s_edge_distance_mm = s_edge_distance_mm + 1.0f;
  side_edge_update(s_edge_distance_mm, left, 100, is_straight);
}

/* step_mm 進めて（速く走っているとき）、左の値を left、右の値を 100 にして、直進として side_edge_update() を呼ぶ */
static void edge_step_mm(int32_t left, float step_mm)
{
  s_edge_distance_mm = s_edge_distance_mm + step_mm;
  side_edge_update(s_edge_distance_mm, left, 100, true);
}

/* 柱だけの山を 1 つ通る（何もない 20mm、15mm で上がる、15mm で下がる、何もない 40mm。あわせて 90mm） */
static void edge_pillar_cell(void)
{
  for (int i = 0; i < 20; i++) {
    edge_step(115, true);
  }
  for (int i = 1; i <= 15; i++) {
    edge_step(115 + 29 * i, true);
  }
  for (int i = 1; i <= 15; i++) {
    edge_step(550 - 29 * i, true);
  }
  for (int i = 0; i < 40; i++) {
    edge_step(115, true);
  }
}

/* 6〜16 のテスト */
static void test_side_edge(void)
{
  printf("[6] 壁の終わりを 1 回だけ見つけ、壁の終わりと見分ける\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 40; i++) {
    edge_step(1400, true);  /* 壁（左 1400） */
  }
  for (int i = 1; i <= 10; i++) {
    edge_step(1400 - 130 * i, true);  /* 10mm で 1400 → 100 に下がる（半分 757 は 40 + 約 5mm） */
  }
  for (int i = 0; i < 30; i++) {
    edge_step(110, true);
  }
  float edge_mm = side_edge_get_distance_mm(true);
  printf("  見つけた数 %d、端 %.1f mm、柱だけ %d、境目 %.1f mm\n", side_edge_get_count(true), edge_mm,
         side_edge_is_pillar(true), side_edge_get_boundary_mm(true));
  check(side_edge_get_count(true) == 1, "壁の終わりを 1 回だけ見つける");
  check(!side_edge_is_pillar(true), "壁の終わりと見分ける");
  check(edge_mm > 44.5f && edge_mm < 45.5f, "半分（1400 と 115 のまん中）を切った位置を端とする（約 44.9mm）");
  check(side_edge_get_count(false) == 0, "右（何もない）では見つけない");

  printf("[7] 柱だけ（低い山）を 1 回だけ見つけ、柱だけと見分ける\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    edge_step(115, true);
  }
  for (int i = 1; i <= 15; i++) {
    edge_step(115 + 29 * i, true);  /* 15mm で 550 まで上がる */
  }
  for (int i = 1; i <= 15; i++) {
    edge_step(550 - 29 * i, true);  /* 15mm で 115 まで下がる */
  }
  for (int i = 0; i < 20; i++) {
    edge_step(115, true);
  }
  printf("  見つけた数 %d、端 %.1f mm、柱だけ %d、境目 %.1f mm\n", side_edge_get_count(true),
         side_edge_get_distance_mm(true), side_edge_is_pillar(true), side_edge_get_boundary_mm(true));
  check(side_edge_get_count(true) == 1, "柱の山を 1 回だけ見つける");
  check(side_edge_is_pillar(true), "柱だけと見分ける（0.75H 以上が続いた長さが短い）");
  check(fabsf(side_edge_get_boundary_mm(true) - side_edge_get_distance_mm(true) - 34.0f) < 0.01f,
        "境目は、端 ＋ 柱だけの距離（34.0mm）");

  printf("[8] 何もないところで、値が少しゆれても見つけない\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 100; i++) {
    int32_t noise = 0;
    if (i == 10 || i == 13 || i == 16 || i == 40 || i == 41 || i == 70) {
      noise = 40;  /* ところどころ 40 だけ上がる */
    }
    edge_step(115 + noise, true);
  }
  check(side_edge_get_count(true) == 0, "何もないときより 100 以上高い山がなければ、見つけない");

  printf("[9] 直進でないあいだは見つけず、直進に戻っても 6mm 進むまでは見つけない\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    edge_step(1400, true);
  }
  for (int i = 1; i <= 10; i++) {
    edge_step(1400 - 130 * i, false);  /* ターンのあいだに下がる */
  }
  edge_step(1400, true);
  edge_step(100, true);   /* 直進に戻ってすぐ下がる（2mm 目） */
  for (int i = 0; i < 10; i++) {
    edge_step(100, true);
  }
  check(side_edge_get_count(true) == 0, "ターンのあいだと、直進に戻ってすぐの変化では見つけない");

  printf("[10] 同じ直進の、柱どうしの間隔を数え、ターンをはさんだものは数えない\n");
  side_edge_reset();
  side_edge_reset_spacing();
  s_edge_distance_mm = 0.0f;
  edge_pillar_cell();  /* 1 つ目の柱 */
  edge_pillar_cell();  /* 2 つ目の柱（90mm 先） */
  printf("  数えた数 %d、1 区画あたり %.1f mm\n", side_edge_get_spacing_count(), side_edge_get_spacing_average_mm());
  check(side_edge_get_spacing_count() == 1, "柱が 2 つで、間隔を 1 つ数える");
  check(fabsf(side_edge_get_spacing_average_mm() - 90.0f) < 0.5f, "1 区画あたり 90mm");
  for (int i = 0; i < 10; i++) {
    edge_step(115, false);  /* ターン */
  }
  edge_pillar_cell();  /* ターンのあとの柱（前の柱との間隔は数えない） */
  check(side_edge_get_spacing_count() == 1, "ターンをはさんだ柱どうしは数えない");
  edge_pillar_cell();
  check(side_edge_get_spacing_count() == 2, "ターンのあとの柱どうしは、また数える");

  printf("[11] 高い柱の山（左 1000）でも、続いた長さが短ければ柱だけと見分ける\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    edge_step(115, true);
  }
  for (int i = 1; i <= 15; i++) {
    edge_step(115 + 59 * i, true);  /* 15mm で 1000 まで上がる（前の高さでの見分けの 900 より高い） */
  }
  for (int i = 1; i <= 15; i++) {
    edge_step(1000 - 59 * i, true);  /* 15mm で 115 まで下がる */
  }
  for (int i = 0; i < 20; i++) {
    edge_step(115, true);
  }
  printf("  見つけた数 %d、柱だけ %d\n", side_edge_get_count(true), side_edge_is_pillar(true));
  check(side_edge_get_count(true) == 1, "高い柱の山を 1 回だけ見つける");
  check(side_edge_is_pillar(true), "0.75H 以上が 10mm くらいしか続かないので、柱だけと見分ける");

  printf("[12] ターンのすぐあと（山の始まりを見ていない）で短いときは、山の高さで見分ける\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    edge_step(1400, false);  /* ターンのあいだ、壁が見えている */
  }
  for (int i = 0; i < 10; i++) {
    edge_step(1400, true);  /* 直進に戻って 10mm で壁が終わる */
  }
  for (int i = 1; i <= 10; i++) {
    edge_step(1400 - 130 * i, true);
  }
  for (int i = 0; i < 20; i++) {
    edge_step(110, true);
  }
  check(side_edge_get_count(true) == 1, "ターンのすぐあとの壁の終わりを見つける");
  check(!side_edge_is_pillar(true), "続いた長さは短いが、始まりを見ていないので、山の高さ（1400）で壁の終わりとする");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    edge_step(600, false);
  }
  for (int i = 0; i < 6; i++) {
    edge_step(600, true);
  }
  for (int i = 1; i <= 10; i++) {
    edge_step(600 - 50 * i, true);
  }
  for (int i = 0; i < 20; i++) {
    edge_step(100, true);
  }
  check(side_edge_get_count(true) == 1, "ターンのすぐあとの低い山を見つける");
  check(side_edge_is_pillar(true), "始まりを見ていなくて短く、山も低い（600）ので、柱だけとする");

  printf("[13] 速いとき（1 回に 2mm 進む）でも、続いた長さを mm で数える\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    edge_step_mm(115, 2.0f);
  }
  for (int i = 0; i < 20; i++) {
    edge_step_mm(1400, 2.0f);  /* 覚えた数は 20 個だが、長さは 40mm（壁） */
  }
  for (int i = 1; i <= 5; i++) {
    edge_step_mm(1400 - 260 * i, 2.0f);
  }
  for (int i = 0; i < 20; i++) {
    edge_step_mm(110, 2.0f);
  }
  check(side_edge_get_count(true) == 1, "壁の終わりを 1 回だけ見つける");
  check(!side_edge_is_pillar(true), "40mm 続いたので、壁の終わりと見分ける");

  printf("[14] 急に下がり始めたところ（1mm で 4%%。2026-12-25）を、柱の山で 1 回だけ、山の半分より早く見つける\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  edge_pillar_cell();  /* 20mm 何もない → 15mm で 550 まで上がる（35mm が頂点） → 15mm で下がる */
  float drop_mm = side_edge_get_drop_distance_mm(true);
  printf("  見つけた数 %d、下がり始め %.1f mm、山の半分の端 %.1f mm、境目 %.1f mm\n", side_edge_get_drop_count(true), drop_mm,
         side_edge_get_distance_mm(true), side_edge_get_drop_boundary_mm(true));
  check(side_edge_get_drop_count(true) == 1, "柱の山で、下がり始めを 1 回だけ見つける（上がっているあいだは見つけない）");
  check(fabsf(drop_mm - 36.0f) < 0.01f, "頂点（35mm）のすぐあと、1 つ目に下がったところ（36mm。435 → 406 は 4% より大きく下がった）");
  check(drop_mm < side_edge_get_distance_mm(true) - 5.0f, "山の半分の端より 5mm 以上早い");
  check(fabsf(side_edge_get_drop_boundary_mm(true) - drop_mm - 42.5f) < 0.01f, "左の境目は、下がり始め ＋ 42.5mm");
  check(side_edge_get_drop_count(false) == 0, "右（何もない）では見つけない");

  printf("[15] 壁が続くあいだの小さなゆれ（2%%）では見つけず、壁の終わりで 1 回見つける。ターンのあとは 6mm 進むまで見つけない\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 60; i++) {
    int32_t wobble = 0;
    if (i % 2 == 1) {
      wobble = -25;  /* 1mm おきに 25 下がる（1285 の 2%） */
    }
    edge_step(1400 + wobble, true);
  }
  check(side_edge_get_drop_count(true) == 0, "壁の値が 2% ゆれても、下がり始めとしない");
  for (int i = 1; i <= 10; i++) {
    edge_step(1400 - 130 * i, true);
  }
  check(side_edge_get_drop_count(true) == 1, "壁の終わりで、下がり始めを 1 回見つける");
  for (int i = 0; i < 20; i++) {
    edge_step(1400, false);  /* ターン（値を捨てる） */
  }
  edge_step(1400, true);
  edge_step(1000, true);  /* 直進に戻ってすぐ下がる（2mm 目） */
  check(side_edge_get_drop_count(true) == 1, "ターンのすぐあとの変化では見つけない");

  printf("[16] 右の柱の下がり始めの境目は、下がり始め ＋ 38.8mm\n");
  side_edge_reset();
  s_edge_distance_mm = 0.0f;
  for (int i = 0; i < 20; i++) {
    s_edge_distance_mm = s_edge_distance_mm + 1.0f;
    side_edge_update(s_edge_distance_mm, 115, 100, true);
  }
  for (int i = 1; i <= 10; i++) {
    s_edge_distance_mm = s_edge_distance_mm + 1.0f;
    side_edge_update(s_edge_distance_mm, 115, 100 + 25 * i, true);  /* 右だけ 350 まで上がる */
  }
  for (int i = 1; i <= 10; i++) {
    s_edge_distance_mm = s_edge_distance_mm + 1.0f;
    side_edge_update(s_edge_distance_mm, 115, 350 - 25 * i, true);
  }
  check(side_edge_get_drop_count(false) == 1 && side_edge_get_drop_count(true) == 0, "右だけで、下がり始めを 1 回見つける");
  check(fabsf(side_edge_get_drop_boundary_mm(false) - side_edge_get_drop_distance_mm(false) - 38.8f) < 0.01f,
        "右の境目は、下がり始め ＋ 38.8mm（右のセンサは山の頂点が遅い）");
}

/* --replay：実機の走行ログを読ませて、見つけた端を出す（先頭のコメント）。
 * ログの x（走った距離）に、スタートのタイヤの軸の位置 35mm を足して、スタート区画の南の辺からの位置 y にする */
static int replay(int file_count, char *files[])
{
  for (int i = 0; i < file_count; i++) {
    FILE *file = fopen(files[i], "r");
    if (file == NULL) {
      printf("%s が開けない\n", files[i]);
      continue;
    }
    side_edge_reset();
    side_edge_reset_spacing();
    int seen_left = 0;
    int seen_right = 0;
    int seen_drop_left = 0;
    int seen_drop_right = 0;
    char line[512];
    while (fgets(line, sizeof(line), file) != NULL) {
      if (line[0] < '0' || line[0] > '9') {
        continue;  /* 数字で始まらない行（見出しなど）は読まない */
      }
      /* 列：t,x,v,v_target,w,w_target,angle,sensor_L,sensor_R,...,phase（20 列目） */
      double column[21];
      int count = 0;
      char *token = strtok(line, ",");
      while (token != NULL && count < 21) {
        column[count] = atof(token);
        count = count + 1;
        token = strtok(NULL, ",");
      }
      if (count < 20) {
        continue;
      }
      bool is_straight = column[19] > 0.5 && column[19] < 1.5;  /* phase 1 が直線 */
      side_edge_update(column[1], column[7], column[8], is_straight);
      for (int side = 0; side < 2; side++) {
        bool is_left = side == 0;
        int now = side_edge_get_count(is_left);
        int before = seen_right;
        if (is_left) {
          before = seen_left;
        }
        if (now != before) {
          float y_mm = side_edge_get_distance_mm(is_left) + 35.0f;
          float boundary_y_mm = roundf(y_mm / 90.0f + 0.3f) * 90.0f;  /* 端は境目より手前で見つかるので、先の境目を選ぶ */
          const char *side_name = "右";
          if (is_left) {
            side_name = "左";
          }
          const char *kind_name = "壁の終わり";
          if (side_edge_is_pillar(is_left)) {
            kind_name = "柱だけ";
          }
          printf("%s %s %s 端 y=%.1f 境目 %.0f まで %.1f mm\n", files[i], side_name, kind_name, y_mm, boundary_y_mm,
                 boundary_y_mm - y_mm);
          if (is_left) {
            seen_left = now;
          } else {
            seen_right = now;
          }
        }
        /* 急に下がり始めたところ（2026-12-25）。柱だけの目印に使うもの。区画のまん中から何 mm 先かも出す */
        int drop_now = side_edge_get_drop_count(is_left);
        int drop_before = seen_drop_right;
        if (is_left) {
          drop_before = seen_drop_left;
        }
        if (drop_now != drop_before) {
          float drop_y_mm = side_edge_get_drop_distance_mm(is_left) + 35.0f;
          float center_y_mm = roundf((drop_y_mm - 45.0f) / 90.0f) * 90.0f + 45.0f;  /* いちばん近い区画のまん中 */
          const char *side_name = "右";
          if (is_left) {
            side_name = "左";
          }
          printf("%s %s 下がり始め y=%.1f 区画のまん中から %+.1f mm\n", files[i], side_name, drop_y_mm, drop_y_mm - center_y_mm);
          if (is_left) {
            seen_drop_left = drop_now;
          } else {
            seen_drop_right = drop_now;
          }
        }
      }
    }
    fclose(file);
    if (side_edge_get_spacing_count() > 0) {
      printf("%s 端どうしの間隔 %d 個、1 区画あたり %.1f mm\n", files[i], side_edge_get_spacing_count(),
             side_edge_get_spacing_average_mm());
    }
  }
  return 0;
}

/* 会場ごとの感度の倍率で、センサの値が直るか（2026-11-10） */
static void test_sensor_scale(void)
{
  printf("[0] 会場ごとの感度の倍率\n");
  s_fake_left = 1460;
  s_fake_right = 815;
  sensor_scale_t scale = wall_ctrl_get_sensor_scale();
  check(scale.left == 1.0f && scale.right == 1.0f && scale.front_left == 1.0f && scale.front_right == 1.0f,
        "はじめは倍率が全部 1");
  check(wall_ctrl_get_left() == 1460 && wall_ctrl_get_right() == 815, "倍率 1 なら、そのままの値");

  scale.left = 2.0f;
  scale.right = 0.5f;
  wall_ctrl_set_sensor_scale(scale);
  check(wall_ctrl_get_left() == 730, "左の倍率 2 なら、左の値は半分（1460 → 730）");
  check(wall_ctrl_get_right() == 1630, "右の倍率 0.5 なら、右の値は 2 倍（815 → 1630）");
  check(wall_ctrl_get_left_raw() == 1460 && wall_ctrl_get_right_raw() == 815, "そのままの値（_raw）は倍率で変わらない");
  check(wall_ctrl_get_sensor_scale().left == 2.0f, "入れた倍率を読める");

  /* ほかのテストのために 1 に戻す */
  scale.left = 1.0f;
  scale.right = 1.0f;
  wall_ctrl_set_sensor_scale(scale);
}

/* 壁制御の目標（区画の中心で測った値。2026-11-10）：測った値のところで、横のずれが 0 になるか */
static void test_wall_reference(void)
{
  printf("[0b] 壁制御の目標\n");
  /* はじめは家の値（1460・815）。家の値の位置で、ずれは 0 */
  s_fake_left = 1460;
  s_fake_right = 815;
  check(!wall_ctrl_get_wall_reference().is_set, "はじめは、会場で測った目標なし");
  check(fabsf(wall_ctrl_get_side_error()) < 1.0f, "家の値の位置で、横のずれは 0");

  /* 会場で、左 1300・右 900 を目標にすると、そこでずれが 0 になる */
  wall_reference_t reference;
  reference.is_set = true;
  reference.left = 1300.0f;
  reference.right = 900.0f;
  wall_ctrl_set_wall_reference(reference);
  s_fake_left = 1300;
  s_fake_right = 900;
  check(fabsf(wall_ctrl_get_side_error()) < 1.0f, "会場で測った目標の位置で、横のずれは 0");

  /* 倍率が 1 でなくても、そのままの値が目標と同じなら、ずれは 0（目標も倍率で割って比べるため） */
  sensor_scale_t scale = wall_ctrl_get_sensor_scale();
  scale.left = 0.9f;
  scale.right = 1.1f;
  wall_ctrl_set_sensor_scale(scale);
  check(fabsf(wall_ctrl_get_side_error()) < 2.0f, "倍率を変えても、そのままの値が目標と同じなら、横のずれは 0");

  /* 左へ寄る（左の値が上がる）と、ずれは + */
  s_fake_left = 1400;
  check(wall_ctrl_get_side_error() > 50.0f, "左に寄ると、ずれは +");

  /* 壁に何 mm 近いか（2026-12-21。大回り 90° の後距離を変えるのに使う）：目標の値のところで 0、近づくと +、離れると − */
  s_fake_left = 1300;
  s_fake_right = 900;
  scale.left = 1.0f;
  scale.right = 1.0f;
  wall_ctrl_set_sensor_scale(scale);
  check(fabsf(wall_ctrl_get_left_closer_mm()) < 0.01f && fabsf(wall_ctrl_get_right_closer_mm()) < 0.01f,
        "目標の値のところで、左右の壁に近い量は 0mm");
  s_fake_left = 1500;
  check(wall_ctrl_get_left_closer_mm() > 0.5f, "左の値が上がると（近づくと）、左の壁に近い量は +");
  s_fake_right = 700;
  check(wall_ctrl_get_right_closer_mm() < -0.5f, "右の値が下がると（離れると）、右の壁に近い量は −");
  printf("  左 1300→1500 で %+.1f mm、右 900→700 で %+.1f mm\n", wall_ctrl_get_left_closer_mm(), wall_ctrl_get_right_closer_mm());

  /* ほかのテストのために戻す */
  scale.left = 1.0f;
  scale.right = 1.0f;
  wall_ctrl_set_sensor_scale(scale);
  reference.is_set = false;
  wall_ctrl_set_wall_reference(reference);
  s_fake_left = 1460;
  s_fake_right = 815;
}

/* 前壁合わせの目標（区画の中心で測った値。2026-12-15）：測った値のところで、前のずれ（距離・向き）が 0 になるか */
static void test_front_reference(void)
{
  printf("[0c] 前壁合わせの目標\n");
  /* はじめは家の値（3289・3304）。家の値の位置で、ずれは 0 */
  s_fake_front_left = 3289;
  s_fake_front_right = 3304;
  check(!wall_ctrl_get_front_reference().is_set, "はじめは、会場で測った前壁合わせの目標なし");
  check(fabsf(wall_ctrl_get_front_distance_error()) < 1.0f && fabsf(wall_ctrl_get_front_angle_error()) < 1.0f,
        "家の値の位置で、前のずれ（距離・向き）は 0");

  /* 会場で、左前 3100・右前 3250 を目標にすると、そこでずれが 0 になる */
  front_reference_t reference;
  reference.is_set = true;
  reference.front_left = 3100.0f;
  reference.front_right = 3250.0f;
  wall_ctrl_set_front_reference(reference);
  check(wall_ctrl_get_front_distance_error() > 2.0f, "目標を低くすると、家の値の位置は「近すぎる」（+）になる（約 3.7mm）");
  s_fake_front_left = 3100;
  s_fake_front_right = 3250;
  check(fabsf(wall_ctrl_get_front_distance_error()) < 1.0f && fabsf(wall_ctrl_get_front_angle_error()) < 1.0f,
        "会場で測った目標の位置で、前のずれ（距離・向き）は 0");

  /* 倍率が 1 でなくても、そのままの値が目標と同じなら、ずれは 0（会場で測った目標があるときは、倍率で割らずに比べるため） */
  sensor_scale_t scale = wall_ctrl_get_sensor_scale();
  scale.front_left = 0.9f;
  scale.front_right = 1.1f;
  wall_ctrl_set_sensor_scale(scale);
  check(fabsf(wall_ctrl_get_front_distance_error()) < 0.1f && fabsf(wall_ctrl_get_front_angle_error()) < 0.1f,
        "倍率を変えても、そのままの値が目標と同じなら、前のずれは 0");

  /* 2026-12-16 に家で起きたこと：右前の倍率 0.9332・目標 3332 で、倍率で割ると表の端（3490）を超えて、右前のずれがわからなくなっていた。
   * そのままの値で比べるので、目標より近づけば、右前のずれは +（距離のずれも +）になる */
  scale.front_left = 1.0293f;
  scale.front_right = 0.9332f;
  wall_ctrl_set_sensor_scale(scale);
  reference.front_left = 3351.7f;
  reference.front_right = 3332.1f;
  wall_ctrl_set_front_reference(reference);
  s_fake_front_left = 3351;
  s_fake_front_right = 3420;
  check(wall_ctrl_get_front_distance_error() > 1.0f, "右前の倍率 0.93 でも、右前が目標より近づけば、距離のずれは +（約 2.5mm）");
  check(wall_ctrl_get_front_angle_error() < -3.0f, "右前の倍率 0.93 でも、右前が近づけば、向きのずれは −（約 −5.0mm）");
  reference.front_left = 3100.0f;
  reference.front_right = 3250.0f;
  wall_ctrl_set_front_reference(reference);
  s_fake_front_left = 3100;
  s_fake_front_right = 3250;

  /* 前の壁に近づく（両方の値が上がる）と、距離のずれは + */
  s_fake_front_left = 3300;
  s_fake_front_right = 3450;
  check(wall_ctrl_get_front_distance_error() > 1.0f, "前の壁に近づくと、距離のずれは +（約 2.4mm）");

  /* ほかのテストのために戻す */
  scale.front_left = 1.0f;
  scale.front_right = 1.0f;
  wall_ctrl_set_sensor_scale(scale);
  reference.is_set = false;
  wall_ctrl_set_front_reference(reference);
  s_fake_front_left = 0;
  s_fake_front_right = 0;
}

int main(int argc, char *argv[])
{
  if (argc >= 2 && strcmp(argv[1], "--replay") == 0) {
    return replay(argc - 2, argv + 2);
  }

  test_sensor_scale();
  test_wall_reference();
  test_front_reference();

  printf("[1] 壁の値が変わらなければ、左右とも使える\n");
  reset();
  check(wall_ctrl_get_side_walls_used() == 3, "左右とも使える");

  printf("[2] 壁の終わり（1mm で 16 ずつ下がる）では、下限 1000 を切る前に、左の壁を使わなくなる\n");
  reset();
  int32_t left = 1460;
  int stopped_after_mm = -1;
  for (int i = 1; i <= 20; i++) {
    left = left - 16;
    step(left);
    if (!left_used() && stopped_after_mm < 0) {
      stopped_after_mm = i;
    }
  }
  printf("  下がり始めてから %d mm で使わなくなった（そのときの値 %d）\n", stopped_after_mm, 1460 - 16 * stopped_after_mm);
  check(stopped_after_mm > 0 && stopped_after_mm <= 5, "下がり始めてから 5mm 以内に、使わなくなる");
  check(1460 - 16 * stopped_after_mm > 1000, "値が下限 1000 を切るより前に、使わなくなる");
  check(wall_ctrl_get_side_walls_used() == 2, "右の壁は使い続ける");

  printf("[3] ゆっくり下がる（1mm で 5 ずつ。6mm で 30）なら、使い続ける\n");
  reset();
  left = 1460;
  bool always_used = true;
  for (int i = 0; i < 40; i++) {
    left = left - 5;
    step(left);
    if (!left_used()) {
      always_used = false;
    }
  }
  check(always_used, "横に少しずつ寄るくらいの変わり方では、壁の終わりとみなさない");

  printf("[4] 壁の終わりとみなしてから 15mm 進んで、値が下がっていなければ、また使う\n");
  reset();
  for (int i = 0; i < 6; i++) {
    step(1460 - 20 * (i + 1));  /* 6mm で 120 下がる：壁の終わりとみなす */
  }
  check(!left_used(), "下がったところで、使わなくなる");
  int32_t steady = 1460 - 20 * 6;
  for (int i = 0; i < 10; i++) {
    step(steady);
  }
  check(!left_used(), "みなしてから 15mm たつまでは、値が止まっても使わない");
  for (int i = 0; i < 10; i++) {
    step(steady);
  }
  check(left_used(), "15mm より進んで、値が下がっていなければ、また使う");

  printf("[5] 止まっているあいだは、値が変わっても見分けない\n");
  reset();
  for (int i = 0; i < 10; i++) {
    s_fake_left = 1460 - 30 * (i + 1);  /* 300 下がるが、距離は進まない */
    wall_ctrl_update_end_check(s_distance_mm);
  }
  check(left_used(), "距離が進んでいないので、壁の終わりとみなさない（値は下限 1000 より上）");

  /* 1 周期に 0.4mm 進む（800mm/s）とき。前は 1.2mm ごとに覚えていたので、6 個前が 7.2mm 前になり、
   * 1mm で 9 ずつ（6mm で 54。60 より小さい）の下がり方でも 7.2mm で 65 になって、壁の終わりとみなしていた */
  printf("[5b] 1 周期に 0.4mm 進むときも、比べるのは 6mm 前の値（1mm で 9 ずつ下がっても、使い続ける）\n");
  reset();
  bool used_at_0_4 = true;
  for (int i = 0; i < 100; i++) {
    s_distance_mm = s_distance_mm + 0.4f;
    s_fake_left = 1460 - 36 * (i + 1) / 10;  /* 0.4mm で 3.6 下がる（1mm で 9） */
    wall_ctrl_update_end_check(s_distance_mm);
    if (!left_used()) {
      used_at_0_4 = false;
    }
  }
  check(used_at_0_4, "0.4mm ずつでも、6mm で 54 の下がり方では、壁の終わりとみなさない");
  printf("[5c] 1 周期に 0.4mm 進むときも、1mm で 16 ずつ下がれば、使わなくなる\n");
  reset();
  bool stopped_at_0_4 = false;
  for (int i = 0; i < 25; i++) {
    s_distance_mm = s_distance_mm + 0.4f;
    s_fake_left = 1460 - 64 * (i + 1) / 10;  /* 0.4mm で 6.4 下がる（1mm で 16） */
    wall_ctrl_update_end_check(s_distance_mm);
    if (!left_used()) {
      stopped_at_0_4 = true;
    }
  }
  check(stopped_at_0_4, "10mm 進むまでに、使わなくなる");

  test_side_edge();

  if (s_fail_count == 0) {
    printf("すべて成功\n");
    return 0;
  }
  printf("失敗 %d 件\n", s_fail_count);
  return 1;
}
