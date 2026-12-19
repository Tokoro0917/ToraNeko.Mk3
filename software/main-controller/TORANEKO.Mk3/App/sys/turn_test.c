/*
 * turn_test.c
 * 最短走行のターン（大回り・斜め）を 1 つずつ走らせて調整する（モード3 No.1〜7。MODES.md）。
 * 斜めの直進だけを走らせて、斜めの補正を調整する（モード3 No.8・9。下の「■ 斜めの直進のテスト」）
 *
 * KOGUMA のターン単体テスト（Move.c の Turn1000_Test など）と同じやり方（2026-11-03 に作り直した）：
 *   - ターンは 1 つだけ走る（ほかのターンをつなげない。つなげると、2 つのターンのずれが混ざってしまう）
 *   - 区画のまん中から入るターン（No.1〜4）は、スタート区画に置いて始める（お尻を後ろの壁に付ける。置き方がそろう）
 *   - 斜めから入るターン（No.5〜7）は、機体を斜めに置いて始め、斜め 1 つぶん進んでから曲がる
 * 曲がるのは左だけ（KOGUMA と同じ）。右は、大回り 90°・180° だけ別に走らせる（No.13・14。下の「■ 右の大回り」）。
 *
 * ■ 流れ
 *   1. 吸引を上げて（0.5 秒）、0.5 秒待つ（最短走行は吸引して走るので、ターンも吸引して合わせる。
 *      吸引なしでは 4000mm/s² で前後に滑っていて、500mm/s のターンの横向きの加速度 3000〜5800mm/s² では滑る）。
 *      吸う電圧は、その組を使う最短走行の No. と同じにする（2026-12-14。下の suction_v_of_set()。今は組 1・2 が 5.0V、
 *      組 3 が 7.5V〈2026-12-19 から〉。吸う強さで滑り方が変わり、前距離・後距離に足す分も変わるため）
 *   2. ジャイロのゼロ点を測り直す（約 0.5 秒。吸ったまま測る）
 *   3. そのターンの速さ（config/turn_params.h の *_SPEED_MM_S。組 1 は、ゆるいターン 800mm/s、きついターン 600mm/s。
 *      組 2・3 は、ターンごとに滑り始めの 8 割までの速さ〈組 2 は吸引 5V、組 3 は吸引 7V。2026-12-14〉。config/turn_params.h の
 *      「■ ターンの組」。どの組かは config/turn_params.h の TURN_TEST_TURN_SET で選ぶ）まで
 *      速くしながら、ターンの始まりまで進む
 *        No.1〜4：スタート区画から、次の区画のまん中まで（START_OFFSET_MM + 1 区画 = 100mm）
 *        No.5〜7：区画の辺のまん中から、斜めに 1 つぶん（63.6mm）進んで、次の辺のまん中まで
 *   4. 調べるターンを 1 つ走る
 *   5. 止まる：区画のまん中で終わるターンのあとは 1 区画（90mm）、斜めで終わるターンのあとは
 *      斜めの直進 1 つぶん（63.6mm）進みながら止まる
 *   3 と 5 の加速度は、ふつうは 8000mm/s²。速い組（組 2・3）では 8000mm/s² では距離が足りず、ターンの速さまで
 *   上がらない（止まりきれない）ので、その距離でちょうど間に合う加速度の 1.1 倍にする（2026-12-14。下の accel_for()。
 *   いちばん大きいのは組 3 の斜め出 45°〈1300mm/s を 63.6mm で〉の約 14600mm/s²。7.0V の吸引のグリップの上限 約 21700mm/s²
 *   より小さい）
 *   6. 吸引を止める
 * 走行ログは 1ms ごと（1 秒ぶん）。モード7 No.1 で出す。
 *
 * ■ 置き方と、どこで止まれば合っているか
 * 始めた区画を (0, 0)、北を前、東を x の + とする。単位は区画（区画のまん中が整数）。PC で計算した位置。
 *   No.1〜4：(0, 0) のスタート区画に、北向きに、お尻を後ろの壁に付けて置く
 *     No.1 大回り 90°  ：(0, 1) のまん中から曲がり、(−1, 2) のまん中で西を向く → 1 区画進んで (−2, 2) のまん中で止まる
 *     No.2 大回り 180° ：(0, 1) のまん中から曲がり、(−1, 1) のまん中で南を向く → 1 区画進んで (−1, 0) のまん中で止まる
 *     No.3 斜め入り 45°：(0, 2) の西の辺のまん中で北西を向く → 斜めに 1 つ進んで (−1, 2) の北の辺のまん中で止まる
 *     No.4 斜め入り 135°：(−1, 2) の南の辺のまん中で南西を向く → 斜めに 1 つ進んで (−1, 1) の西の辺のまん中で止まる
 *   No.5〜7：(0, 0) の南の辺のまん中に、タイヤの軸を置き、北東（右斜め前 45°）を向けて置く
 *     斜めに 1 つ進んで (0, 0) の東の辺のまん中で、曲がり始める
 *     No.5 斜め出 45°  ：(1, 1) のまん中で北を向く → 1 区画進んで (1, 2) のまん中で止まる
 *     No.6 斜め出 135° ：(0, 1) のまん中で西を向く → 1 区画進んで (−1, 1) のまん中で止まる
 *     No.7 V90°        ：(0, 1) の東の辺のまん中で北西を向く → 斜めに 1 つ進んで (0, 1) の北の辺のまん中で止まる
 * 通るところに壁や柱があるとぶつかるので、迷路の中ではなく、柱だけ（または何もない）の広いところで走らせる。
 * 止まった位置・向きがずれていたら、そのターンの前距離・後距離（config/turn_params.h）を直す。
 * ターンの調整（No.1〜7）では、斜めの補正（ctrl/control.c）を入れない（補正で曲がると、ターンのずれと混ざるため）。
 *
 * ■ 向き（2026-11-23。作者の依頼で、最短走行と同じにした）
 * 最短走行は、スタートの向きを 0° として「目標の向き」を持ち続け、壁や柱が使えない直進では、向きを迷路の向き
 * （縦横なら 0°・90° …、斜めなら 45°・135° …）に戻す（ctrl/control.c の「目標の向き」「向きを戻す」）。
 * ターンの調整も同じにする：助走の直進では、横の壁・斜めの補正は入れないまま、向きを迷路の向きに戻す
 * （run_fast_start_open_area()）。ターンの前距離・後距離では、最短走行と同じく戻さない。
 * ターンのあとの止まるところ（後距離のあと）は、今までどおり迷路の向きへは戻さない（run_fast_end_open_area()）。
 * ただし、角度のフィードバック（ANGLE_KI）は目標の向き（ターンの角度を足したもの）へ戻そうとするので、止まるまでの
 * 0.1〜0.2 秒で、ターンの向きのずれはほとんど直ってしまう（2026-11-04 の 0.05 → 0.15 から。2026-12-02 のレビューで確かめた）。
 * ターンで何度ずれたかは、走行ログで、ターンが終わったところ（phase 4 の最後）の angle と angle_target の差で見る。
 * 止まった位置（ターンで横にずれた分）は、今までどおり見られる。
 * No.5〜9 は北東を向けて置くので、置いた向きを斜め（北東）として始める。斜めの直進のテスト（No.8・9）はターンがないので、
 * 止まるまで向きを戻す。
 *
 * ■ 斜めの直進のテスト（No.8・9。2026-11-04 に足した）
 * 斜めの通り道（階段のような形に壁を並べたもの）で、斜めに DIAG_TEST_STEPS つぶん（6 つ、382mm）走って止まる。
 * 速さは最短走行 No.4 の斜めの直進と同じ 800mm/s。吸引する（1 と同じ。吸う電圧も 1 と同じく TURN_TEST_TURN_SET で選んだ組の
 * 電圧になる。組 3 を選んでいると 7.5V。斜めの補正のしきい値は、ふだん使う組〈組 1、5.0V〉で決めるとよい）。
 *   No.8：斜めの補正を入れない。走行ログに前のセンサの値が残るので、まん中を走ったときの値から、しきい値を決める
 *   No.9：斜めの補正を入れる。柱に近づいたら離れるかを見る
 * 置き方は No.5〜7 と同じ（(0, 0) の南の辺のまん中にタイヤの軸を置き、北東を向ける）。通り道は、
 * (0, 0)・(1, 0)・(1, 1)・(2, 1)・(2, 2)・(3, 2)・(3, 3) の 7 区画。通り道が通る辺（(0, 0) の南（置くところ）・
 * (0, 0) の東・(1, 0) の北・(1, 1) の東・(2, 1) の北・(2, 2) の東・(3, 2) の北）には壁を置かず、7 区画のほかの辺には
 * 全部壁を置く。止まるのは (3, 2) の北の辺のまん中。
 * 迷路の外の壁（南の端）にお尻が当たるので、迷路の角ではなく、まん中のあいているところに作る。
 *
 * ■ 滑りを測る走行（No.10〜12。2026-12-08。作者の依頼。akiaki96 さんの Qiita の記事「スラロームの調整」のやり方）
 * 大回り 90°・180° を、決めた速さより遅く走らせる。遅く走っても、fast_turn() が同じ形で曲がる（ctrl/run.c）ので、
 * 滑らなければ止まる位置は No.1・2 と同じになる。速さを変えたときの止まる位置のずれから、滑りの式の係数を
 * tools/turn_fit.py で求め、7 つのターンの前距離・後距離に足す分を計算する（MODES.md のモード3）。
 *   No.10：大回り 90° を 300mm/s   No.11：大回り 90° を 500mm/s   No.12：大回り 180° を 300mm/s
 * 置き方・止まれば合っている位置は No.1・2 と同じ。走行ログは 2ms ごと（2 秒ぶん。遅いので 1ms では止まるまで残らない）。
 *
 * ■ 右の大回り（No.13・14。2026-12-16 に足した）
 * 大回り 90°・180° を、右に曲がって走らせる。速さ・前距離・後距離は左と同じ値を使う（右用の値はない）。
 * 左と右で止まる位置のずれ方がちがえば、機体が左右で同じに曲がっていない（タイヤの径のちがい・重さのかたより・
 * ジャイロの向きなど）とわかる。最短走行は右にも曲がるので、右だけずれていても、左の調整（No.1・2）では見つからない。
 * 置き方は No.1・2 と同じ（(0, 0) のスタート区画に、北向きに、お尻を後ろの壁に付けて置く）。
 *   No.13 右の大回り 90° ：(0, 1) のまん中から曲がり、(1, 2) のまん中で東を向く → 1 区画進んで (2, 2) のまん中で止まる
 *   No.14 右の大回り 180°：(0, 1) のまん中から曲がり、(1, 1) のまん中で南を向く → 1 区画進んで (1, 0) のまん中で止まる
 * 左（No.1・2）とは、東西が反対になるだけ。走行ログは No.1・2 と同じく 1ms ごと。
 */
#include "sys/turn_test.h"

#include <stdbool.h>

#include "config/run_params.h"
#include "config/turn_params.h"
#include "ctrl/run.h"
#include "drv/fan.h"
#include "drv/timebase.h"
#include "sys/failsafe.h"
#include "sys/log.h"
#include "sys/suction.h"
#include "sys/ui.h"

#define TURN_TEST_LOG_INTERVAL_MS 1        /* 走行ログの間隔 [ms]（1000 行で 1 秒ぶん） */
#define TURN_TEST_ACCEL_MM_S2     8000.0f  /* 速くする・止まるときの加速度 [mm/s²]（1000mm/s まで 62.5mm。2026-11-10 に、斜め 1 つぶん
                                              63.6mm で、そのときの組 2〈1000mm/s〉に上げて止めるため 6000 から上げた。
                                              吸引 5.0V では 10000mm/s² まで滑らない）。これで間に合わない速い組は、
                                              accel_for() で大きくする */
#define TURN_TEST_ACCEL_MARGIN    1.1f     /* 速い組で、ちょうど間に合う加速度の何倍にするか（accel_for()。
                                              ちょうどだと、0.5ms ごとの計算の分だけ足りないことがあるため） */
#define TURN_TEST_SUCTION_WAIT_MS 500      /* 吸引を上げてから、走り出す前に待つ時間 [ms]（ファンの回り方を落ち着かせる） */
#define DIAG_TEST_STEPS           6        /* 斜めの直進のテスト（No.8・9）で進む、斜めの直進の数（6 つで 382mm） */
#define DIAG_TEST_SPEED_MM_S      SHORTEST4_DIAG_MAX_SPEED_MM_S  /* 同じく、速さ [mm/s]（最短走行 No.4 の斜めと同じ 800） */
#define SLIP_TEST_LOG_INTERVAL_MS 2        /* 滑りを測る走行（No.10〜12）の走行ログの間隔 [ms]。遅く走るので 1 秒では
                                              止まるまで残らない。2ms で 2 秒ぶん */
#define SLIP_TEST_SLOW_MM_S       300.0f   /* 滑りを測る走行の、遅いほうの速さ [mm/s]（No.10・12） */
#define SLIP_TEST_MIDDLE_MM_S     500.0f   /* 同じく、まん中の速さ [mm/s]（No.11） */

/* 組 turn_set（1〜3）を使う最短走行の No. の、吸引の電圧 [V]（config/run_params.h。どの No. がどの組かは sys/shortest.c の
 * turn_set_of()）。組 1 は No.4・5、組 2 は No.6・7、組 3 は No.8〜10 のように何個かの No. が使うので、いちばん小さい No. の電圧にする */
static float suction_v_of_set(int turn_set)
{
  if (turn_set == 2) {
    return SHORTEST6_SUCTION_V;
  }
  if (turn_set == 3) {
    return SHORTEST8_SUCTION_V;
  }
  return SHORTEST4_SUCTION_V;
}

/* distance_mm 進むあいだに、止まっているところから speed_mm_s まで上げる（または speed_mm_s から止まる）ときの加速度 [mm/s²]。
 * ふつうは TURN_TEST_ACCEL_MM_S2。それでは間に合わないとき（速い組）は、ちょうど間に合う加速度
 * （速さ² ÷（2 × 距離））の TURN_TEST_ACCEL_MARGIN 倍にする（先頭のコメントの「流れ」の 3 と 5） */
static float accel_for(float speed_mm_s, float distance_mm)
{
  float needed_mm_s2 = speed_mm_s * speed_mm_s / (2.0f * distance_mm);
  float accel_mm_s2 = needed_mm_s2 * TURN_TEST_ACCEL_MARGIN;
  if (accel_mm_s2 < TURN_TEST_ACCEL_MM_S2) {
    accel_mm_s2 = TURN_TEST_ACCEL_MM_S2;
  }
  return accel_mm_s2;
}

/* 吸引を上げ、制御とログを始める（まだ動かない）。start_on_diagonal は、北東を向けて置いたか（No.5〜9） */
static void prepare(bool start_on_diagonal)
{
  run_fast_set_turn_set(TURN_TEST_TURN_SET);  /* 走らせる組（config/turn_params.h） */
  run_fast_set_diag_correction(false);  /* ターンの調整では、斜めの補正を入れない（先頭のコメント） */
  suction_ramp_up_to(suction_v_of_set(TURN_TEST_TURN_SET));  /* 0.5 秒かけて吸引を上げる（sys/suction.c。電圧は最短走行と同じ） */
  ui_wait_ms(TURN_TEST_SUCTION_WAIT_MS);
  run_fast_start_open_area(start_on_diagonal);  /* ジャイロのゼロ点を測り直してから、制御を始める（向きは最短走行と同じ。先頭のコメント） */
  log_start(TURN_TEST_LOG_INTERVAL_MS);  /* ターンを細かく見たいので、ログは 1ms ごとにし直す */
}

/* No.1〜4：スタート区画から、次の区画のまん中まで進みながら、速さ speed_mm_s にする。
 * 迷路の外の広いところで走るので、横の壁に沿う補正は入れない（2026-11-04 に、補正を入れる run_fast_straight から変えた。
 * 止まるときに、横のセンサが何かを見て補正が入り、0.5° 回った）。向きは迷路の向き（北）に戻す（先頭のコメントの「向き」。
 * 2026-11-23 までは、補正のない直進として斜めの直進 run_fast_diag_straight を使っていた） */
static void approach_from_start(float speed_mm_s)
{
  float distance_mm = START_OFFSET_MM + CELL_MM;
  run_fast_open_straight(distance_mm, speed_mm_s, speed_mm_s, accel_for(speed_mm_s, distance_mm));
}

/* No.5〜7：区画の辺のまん中から、斜めに 1 つぶん進みながら、速さ speed_mm_s にする */
static void approach_on_diag(float speed_mm_s)
{
  run_fast_diag_straight(DIAG_STEP_MM, speed_mm_s, speed_mm_s, accel_for(speed_mm_s, DIAG_STEP_MM));
}

/* 区画のまん中から、1 区画進みながら止まる（速さ speed_mm_s から）。横の壁に沿う補正は入れない（approach_from_start と同じ）。
 * 向きは戻さない（run_fast_end_open_area() のあとに呼ぶ。先頭のコメントの「向き」） */
static void stop_after_cell(float speed_mm_s)
{
  run_fast_open_stop(CELL_MM, speed_mm_s, accel_for(speed_mm_s, CELL_MM));
}

/* 斜めの上（壁の辺のまん中）から、斜めの直進 1 つぶん進みながら止まる（速さ speed_mm_s から） */
static void stop_after_diag(float speed_mm_s)
{
  run_fast_diag_stop(DIAG_STEP_MM, speed_mm_s, accel_for(speed_mm_s, DIAG_STEP_MM));
}

/* ターン turn を、そのターンの速さで、左に 1 つ走る */
static void run_one_turn(run_fast_turn_t turn)
{
  run_fast_turn(turn, true, run_fast_turn_speed_mm_s(turn));
}

/* 終わったことを LED で知らせる。フェイルセーフで止まったときは、スイッチが押されるまで待って解除する */
static void signal_end(void)
{
  if (failsafe_is_stopped()) {
    ui_wait_failsafe_reset();
    failsafe_clear();
  } else {
    ui_signal_ok();
  }
}

/* No. で、調べるターンを決める（1 大回り 90°、2 大回り 180°、3 斜め入り 45°、4 斜め入り 135°、
 * 5 斜め出 45°、6 斜め出 135°、7 V90°） */
static run_fast_turn_t turn_of_number(int number)
{
  if (number == 1) {
    return RUN_FAST_TURN_BIG90;
  }
  if (number == 2) {
    return RUN_FAST_TURN_BIG180;
  }
  if (number == 3) {
    return RUN_FAST_TURN_IN45;
  }
  if (number == 4) {
    return RUN_FAST_TURN_IN135;
  }
  if (number == 5) {
    return RUN_FAST_TURN_OUT45;
  }
  if (number == 6) {
    return RUN_FAST_TURN_OUT135;
  }
  return RUN_FAST_TURN_V90;
}

/* ターン turn が、斜めの上（壁の辺のまん中）で終わるか（斜め入り 45°・135°、V90°）。
 * そうでなければ、区画のまん中で終わる（大回り、斜め出） */
static bool ends_on_diag(run_fast_turn_t turn)
{
  if (turn == RUN_FAST_TURN_IN45 || turn == RUN_FAST_TURN_IN135 || turn == RUN_FAST_TURN_V90) {
    return true;
  }
  return false;
}

/* No.8・9：斜めの直進のテストを走らせる（先頭のコメントの「■ 斜めの直進のテスト」）。
 * use_correction が true なら斜めの補正を入れる（No.9）、false なら入れない（No.8） */
static void run_diag_test(bool use_correction)
{
  prepare(true);  /* No.5〜7 と同じく、北東を向けて置く */
  run_fast_set_diag_correction(use_correction);
  run_fast_diag_stop(DIAG_TEST_STEPS * DIAG_STEP_MM, DIAG_TEST_SPEED_MM_S, TURN_TEST_ACCEL_MM_S2);
  run_fast_set_diag_correction(true);  /* ふつうの「入れる」に戻す（最短走行のため） */
  run_fast_set_turn_set(1);            /* 組 1 に戻す */
  fan_stop();
  signal_end();
}

/* No.10〜12：滑りを測る走行（先頭のコメントの「■ 滑りを測る走行」）。
 * 大回り turn（90° か 180°）を、決めた速さより遅い speed_mm_s で、左に 1 つ走る。置き方・止まる位置は No.1・2 と同じ */
static void run_slip_test(run_fast_turn_t turn, float speed_mm_s)
{
  prepare(false);
  log_start(SLIP_TEST_LOG_INTERVAL_MS);  /* 遅いので、止まるまで残るように 2ms ごとにし直す */
  approach_from_start(speed_mm_s);
  /* 決めた速さより遅いので、fast_turn() が最高角速度を k 倍・角加速度を k² 倍にして、同じ形で曲がる（ctrl/run.c） */
  run_fast_turn(turn, true, speed_mm_s);
  run_fast_end_open_area();
  stop_after_cell(speed_mm_s);
  fan_stop();
  run_fast_set_diag_correction(true);  /* ふつうの「入れる」に戻す（最短走行のため） */
  run_fast_set_turn_set(1);            /* 組 1 に戻す */
  signal_end();
}

/* No.13・14：右の大回り（先頭のコメントの「■ 右の大回り」）。
 * 大回り turn（90° か 180°）を、そのターンの速さで、右に 1 つ走る。置き方は No.1・2 と同じ */
static void run_right_big_turn_test(run_fast_turn_t turn)
{
  prepare(false);
  float speed_mm_s = run_fast_turn_speed_mm_s(turn);  /* prepare() で組を選んだあとに読む（turn_test_run と同じ） */
  approach_from_start(speed_mm_s);
  run_fast_turn(turn, false, speed_mm_s);  /* false で右に曲がる */
  run_fast_end_open_area();
  stop_after_cell(speed_mm_s);
  fan_stop();
  run_fast_set_diag_correction(true);  /* ふつうの「入れる」に戻す（最短走行のため） */
  run_fast_set_turn_set(1);            /* 組 1 に戻す */
  signal_end();
}

/* モード3 No.number のターンを走らせる（流れは先頭のコメント）。No.8・9 は斜めの直進のテスト、
 * No.10〜12 は滑りを測る走行、No.13・14 は右の大回り */
void turn_test_run(int number)
{
  if (number == 13) {
    run_right_big_turn_test(RUN_FAST_TURN_BIG90);
    return;
  }
  if (number == 14) {
    run_right_big_turn_test(RUN_FAST_TURN_BIG180);
    return;
  }
  if (number == 10) {
    run_slip_test(RUN_FAST_TURN_BIG90, SLIP_TEST_SLOW_MM_S);
    return;
  }
  if (number == 11) {
    run_slip_test(RUN_FAST_TURN_BIG90, SLIP_TEST_MIDDLE_MM_S);
    return;
  }
  if (number == 12) {
    run_slip_test(RUN_FAST_TURN_BIG180, SLIP_TEST_SLOW_MM_S);
    return;
  }
  if (number == 8) {
    run_diag_test(false);
    return;
  }
  if (number == 9) {
    run_diag_test(true);
    return;
  }

  run_fast_turn_t turn = turn_of_number(number);
  bool start_on_diagonal = number >= 5;  /* No.5〜7 は北東を向けて置く */
  prepare(start_on_diagonal);
  /* ターンの速さは、prepare() で走らせる組（TURN_TEST_TURN_SET）を選んだあとに読む
   * （2026-12-02 まで先に読んでいたので、助走と止まるところだけ組 1 の速さになり、ターンの入口で速さが跳ねていた） */
  float speed_mm_s = run_fast_turn_speed_mm_s(turn);

  /* ターンの始まりまで進む（No.1〜4 は区画のまん中から、No.5〜7 は斜めから入る） */
  if (number <= 4) {
    approach_from_start(speed_mm_s);
  } else {
    approach_on_diag(speed_mm_s);
  }

  run_one_turn(turn);
  run_fast_end_open_area();  /* 止まるところでは、今までどおり迷路の向きへは戻さない（ターンのずれは走行ログで見る。先頭のコメント） */

  /* 止まる */
  if (ends_on_diag(turn)) {
    stop_after_diag(speed_mm_s);
  } else {
    stop_after_cell(speed_mm_s);
  }

  fan_stop();  /* 吸引を止める（フェイルセーフで止まったときは、もう止まっている） */
  run_fast_set_diag_correction(true);  /* ふつうの「入れる」に戻す（最短走行のため） */
  run_fast_set_turn_set(1);            /* 組 1 に戻す */
  signal_end();
}
