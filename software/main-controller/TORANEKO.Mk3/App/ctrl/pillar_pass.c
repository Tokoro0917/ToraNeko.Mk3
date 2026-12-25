/*
 * pillar_pass.c
 * 横のセンサで、柱の横を通りすぎたところ（値がしきい値を下回ったところ）の位置を覚える（2026-12-18）。
 * 斜めから入るターン（斜め出 45°・135°、V90）の前距離を、曲がる側の柱を通りすぎた位置に合わせるのに使う（ctrl/run.c の run_pre_with_pillar()）。
 * KOGUMA の Motor_Wallcut_ST_NANAME() と同じ考え方（曲がる側の横センサが、決めた値を下回るのを見る）。
 *
 * ■ なぜ作ったか
 * 2026-12-18 の最短走行（logs/20261218-152626）で、斜め入り左 135° → V90 右 のつなぎで、V90 の曲がる側（右）の柱に当たった。
 * 曲がる側の横センサが 800 を下回ったところから、曲がり始めたところまでは：
 *   うまくいった V90 左：11.6mm、当たった V90 右：約 0mm（柱を通りすぎる前に曲がり始めていた）
 * ターンの前距離は決まった距離を走るだけなので、その前の 135° の終わりの位置がずれると、そのまま柱に近づいてしまう。
 * 柱を見てから曲がれば、前のずれに左右されない。はじめは測るだけにして、値がそろっていたので、同じ日のうちに前距離を直すのに使うようにした。
 *
 * ■ 流れ（pillar_pass_update() を制御周期ごとに呼ぶ。ctrl/control.c）
 *   1. 左右それぞれ、1 つ前の値がしきい値（PASS_THRESHOLD_*）以上で、今の値がしきい値より下なら、通りすぎたとする
 *   2. 通りすぎた位置は、1 つ前と今の位置を直線でつないで、ちょうどしきい値になるところにする
 *   3. 一度見つけたら、値が PASS_REARM_* より上がるまで、次を見つけない（1 つの柱で 2 回見つけないように）
 *   4. 下回る前の山が PASS_MIN_PEAK_* より低ければ、柱ではないので見ない
 * スラロームで曲がっているあいだは、しきい値を下回っても見ない（山の高さは覚える）。曲がるとセンサが壁や柱をなめて、
 * 柱でない上がり下がりが出る（logs/20261218-161330 で、V90 右のあいだに左が 1931 → 693 → 2454 と動き、693 を柱と取り違えて、
 * 次の 斜め出 左 45° の前距離を 10mm 短くしてしまった）。これまでのログ（1551〜1613 の 7 本）では、曲がる柱を通りすぎるのは
 * どれも曲がり終わったあとの直進のあいだだった（いちばん近いものは、V90 左が終わってから 4mm）。
 *
 * ■ 割り込みと、メインの処理
 * pillar_pass_update() は制御周期の割り込みから、pillar_pass_get_*() はメインの処理（ctrl/run.c）から呼ぶ。
 * 割り込みは、位置を書いてから最後に数を増やす。メインの処理は、数を読んでから位置を読み、もう一度数を読んで、
 * 変わっていなければ使う（ctrl/side_edge.c と同じやり方）。
 */
#include "ctrl/pillar_pass.h"

/* ---- 値（2026-12-18。logs/20261218-152626・1551〜1555 の、斜めのターンの前の横センサの値を見て決めた） ----
 * 左：曲がる側の柱の山は 1600〜2457。何もないときは 160〜600
 * 右：曲がる側の柱の山は 773〜2116（斜めの直進のあとの V90 の前では 773〜836 と低い）。何もないときは 90〜400。
 *     はじめは左と同じ 700・800 にしていたが、山が 773 のときに次を見つけられるようにならず、見落とした
 *     （logs/20261218-155207・155510 の pass 3）。右のセンサは、縦横の壁でも左の 6 割くらいの値なので、低くした */
#define PASS_THRESHOLD_LEFT    700  /* 左がこれより下がったら、柱を通りすぎたとする */
#define PASS_REARM_LEFT        800  /* 左で見つけたあと、これより上がったら、次を見つけられるようにする */
/* 右の、同じ値。はじめは 450 にしていたが、組 2 の最短走行（logs/20261218-215413 の pass 3）で、斜め出 右 45° の前の柱の山が
 * 423 と 450 に届かず、見落として 15mm 遅れて曲がり、そのあとの大回り左 180° で右の壁に当たった。右の柱の山は 423〜2539 まで
 * あるので、作者の了承で 330 に下げた（2026-12-18）。柱のないところの右の値は 70〜290。
 * 下げると、通りすぎたとする位置が少しあとになる（12-18 のログ 22 本で、V90 右の前の柱は +0.5〜+2.6mm、斜め出 右 45° の前の柱は
 * +3.3〜+8.1mm）。そのぶん、右の目標（2026-12-20 までは *_PILLAR_TARGET_*_RIGHT_MM、12-25 までは PILLAR_OFFSET_*_RIGHT_MM。
 * 今は config/run_params.h の PILLAR_OFFSET_RIGHT_MM 1 つ）を短くした */
#define PASS_THRESHOLD_RIGHT   330
/* 右で見つけたあと、これより上がったら、次を見つけられるようにする。
 * はじめは 550 にしていたが、logs/20261218-211926 で、斜めの直進のあとの 斜め出 右 45° の前の柱が
 * 290 → 374 → 519 → 407 と低く、550 を超えなかったので見つけられず、15mm 待ってから曲がった（pass 7）。
 * 柱のないところの右の値は 90〜290 なので、それより少し上の 350 にした */
#define PASS_REARM_RIGHT       380  /* しきい値を 330 に下げたので、350 → 380（しきい値より上にしておく） */
/* 下回る前の山が、これより高いときだけ、柱を通りすぎたとする（2026-12-18 に足した）。
 * logs/20261218-161330 で、V90 右で曲がっているあいだに、左のセンサが 748 → 693 → 808 と少しだけ 700 を下回り、
 * それを柱と取り違えて、次の 斜め出 左 45° の前距離を 10mm 短くしてしまった（本当の柱の山は 2454）。
 * 本当の柱の山は、左 1600〜2462、右 519〜2221（右の 519 は logs/20261218-211926 の pass 7。はじめ右は 700 にしていたが、これで見落としたので 480 にした。
 * そのあと logs/20261218-212752 の pass 7 で山が 474 とさらに低く、また見落としたので、しきい値と同じ 450 にした。
 * 右は、しきい値を上から下回れば柱とする。取り違えは、曲がっているあいだは見ないことで防ぐ。しきい値を 330 にしたので、これも 330） */
#define PASS_MIN_PEAK_LEFT    1200
#define PASS_MIN_PEAK_RIGHT    330

/* 片側（左か右）の記録 */
typedef struct {
  bool has_last;                     /* 1 つ前の値があるか（始めたばかりなら false） */
  int32_t last_value;                /* 1 つ前の値 */
  float last_distance_mm;            /* 1 つ前の値のときの、走った距離 */
  bool armed;                        /* 次を見つけてよいか */
  int32_t peak_value;                /* 次を見つけられるようになってから（armed が true になってから）の、いちばん高い値 */
  volatile int count;                /* 見つけた数 */
  volatile float pass_distance_mm;   /* いちばん新しく通りすぎた位置（走った距離） [mm] */
} pass_side_t;

static pass_side_t s_left;
static pass_side_t s_right;

/* 片側を最初からにする */
static void reset_side(pass_side_t *side)
{
  /* side は「片側の記録がある場所」。左右で同じ処理を使い回すために、場所を受け取って、そこを書き換える */
  side->has_last = false;
  side->armed = true;
  side->peak_value = 0;
  side->count = 0;
  side->pass_distance_mm = 0.0f;
}

/* 片側に、今の値 value（走った距離 distance_mm）を渡す。通りすぎたら記録する（先頭のコメントの流れ）。
 * threshold はしきい値、rearm_value は次を見つけられるようにする値、min_peak は柱とみなす山の高さの下限 */
static void process_side(pass_side_t *side, int32_t value, float distance_mm, int32_t threshold, int32_t rearm_value,
                         int32_t min_peak, bool is_turning)
{
  /* 3. 次を見つけられるようにする（山の高さを覚えるより先にする。後にすると、低い柱で、次を見つけられるようにした
   *    その値〈山のてっぺん〉を山として覚えそこね、山が低すぎるとして見落とす。logs/20261218-212752 の 474 の柱） */
  if (!side->armed && value > rearm_value) {
    side->armed = true;
  }
  if (side->armed && value > side->peak_value) {
    side->peak_value = value;  /* 山の高さを覚えておく */
  }
  if (side->has_last) {
    /* 1・2. 通りすぎたか（下回る前の山が低ければ、柱ではないので見ない） */
    bool crossed = side->last_value >= threshold && value < threshold && !is_turning;
    if (side->armed && crossed && side->peak_value < min_peak) {
      side->peak_value = 0;  /* 山の高さを数え直す（低い山のあとに、本当の柱の山が来る） */
    }
    if (side->armed && crossed && side->peak_value >= min_peak) {
      float above = side->last_value - threshold;  /* 1 つ前の値が、しきい値よりどれだけ上か */
      float drop = side->last_value - value;       /* 1 つ前から今までに、どれだけ下がったか */
      float ratio = above / drop;                  /* 前の点から、どれだけ先でしきい値を切ったか（0〜1） */
      side->pass_distance_mm = side->last_distance_mm + ratio * (distance_mm - side->last_distance_mm);
      side->count = side->count + 1;  /* 最後に数を増やす（メインの処理は、数が変わったら新しい記録とみなす） */
      side->armed = false;
      side->peak_value = 0;
    }
  }
  side->has_last = true;
  side->last_value = value;
  side->last_distance_mm = distance_mm;
}

/* 最初からやり直す（制御を始めるとき。ctrl/control.c） */
void pillar_pass_reset(void)
{
  reset_side(&s_left);
  reset_side(&s_right);
}

/* 制御周期ごとに呼ぶ。distance_mm は今の走った距離（エンコーダ）、left_value・right_value は左右の横のセンサの値、
 * is_turning はスラロームで曲がっているあいだか（曲がっているあいだは、しきい値を下回っても見ない） */
void pillar_pass_update(float distance_mm, int32_t left_value, int32_t right_value, bool is_turning)
{
  process_side(&s_left, left_value, distance_mm, PASS_THRESHOLD_LEFT, PASS_REARM_LEFT, PASS_MIN_PEAK_LEFT, is_turning);
  process_side(&s_right, right_value, distance_mm, PASS_THRESHOLD_RIGHT, PASS_REARM_RIGHT, PASS_MIN_PEAK_RIGHT, is_turning);
}

/* is_left が true なら左、false なら右の記録 */
static const pass_side_t *side_of(bool is_left)
{
  if (is_left) {
    return &s_left;
  }
  return &s_right;
}

/* 通りすぎたのを見つけた数（増えたら、新しく見つけた。ctrl/run.c は、この前後で 2 回読んで、書き換わっていないかを確かめる） */
int pillar_pass_get_count(bool is_left)
{
  return side_of(is_left)->count;
}

/* いちばん新しく通りすぎた位置（走った距離） [mm] */
float pillar_pass_get_distance_mm(bool is_left)
{
  return side_of(is_left)->pass_distance_mm;
}
