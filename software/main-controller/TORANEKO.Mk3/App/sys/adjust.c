/*
 * adjust.c
 * 動きを 1 つずつ走らせて調整する（モード2・4・6。MODES.md）
 *
 * ■ モード4 No.1〜13 加速度テスト（adjust_accel_test。2026-11-03 に作り、2026-11-10 に番号を並べ直した）
 * 決めた加速度で速くなり、同じ加速度で遅くなって止まる。タイヤが滑り始める加速度（加速度の限界）を見つける。
 *   - No.1〜5 は吸引なし（2000・2500・3000・3500・4000mm/s²）。滑り始めた加速度から、タイヤの μ を出す
 *     （μ = 滑り始めた加速度 ÷ 9800）。タイヤを掃除したり替えたりしたときに比べる
 *   - No.6〜13 は吸引あり（4000〜21000mm/s²。No. が大きいほど加速度が大きい）
 *   - スタートの区画に、お尻を後ろの壁に付けて置く。4 区画まっすぐの通路で、4 区画目のまん中で止まる（280mm）
 *   - 吸引を上げて 0.5 秒待ち（No.1〜5 は吸引しない）、ジャイロのゼロ点を測り直してから（約 0.5 秒）走り出す
 *   - 走行ログ（1ms ごと）の v（エンコーダの速さ）と、acc_y（IMU の前後の加速度）を見比べる。
 *     滑っていなければ、v の傾きと IMU の加速度が同じになる。滑ると、IMU の加速度が目標より小さくなり、
 *     止まったあとに本当に走った距離（ものさし）が 280mm からずれる
 *   - 速さの上限は決めず、距離の半分まで加速して、残りの半分で止まる（三角の形）。
 *     いちばん速いときの速さは √(加速度 × 280mm)（4000mm/s² で 1058mm/s、21000mm/s² で 2425mm/s）
 *
 * ■ モード4 No.14・15 モーターの定数を測る（adjust_motor_test。2026-12-15）
 * 止まったところから、前に進む分に決めた電圧をかけたままにして（ctrl/control.c の「電圧を決めたまま進む」）、
 * 速さの変わり方を走行ログ（1ms ごと）に取る。曲がる分（角速度の制御）はふだんどおりなので、まっすぐ進む。
 * ログから tools/motor_fit.py で、電圧 = 速さ × FF_SPEED + 加速度 × FF_ACCEL + 摩擦 の 3 つの係数を求める
 * （config/ctrl_gains.h の FF_SPEED_V_PER_MM_S・FF_ACCEL_V_PER_MM_S2・FF_FRICTION_V・FF_SUCTION_FRICTION_V）。
 *   - 置き方は加速度テストと同じ（スタート区画に、お尻を後ろの壁に付ける。4 区画まっすぐの通路）
 *   - 電圧は途中で 1 回上げる（2 段）。No.14 は吸引なしで 0.4V → 60mm 進んだら 0.6V、
 *     No.15 は吸引ありで 0.8V → 70mm 進んだら 1.2V。
 *     1 つの電圧だけだと、「速さ × FF_SPEED + 加速度 × FF_ACCEL」がいつも（電圧 − 摩擦）になり、3 つの係数を分けられない
 *     （どれも同じ割合で大きくしても、同じログになる）。電圧を 2 つにすると分けられる
 *   - かけ始めの加速度は（電圧 − 摩擦）÷ FF_ACCEL で、いちばん大きいのは No.14 が約 2500、No.15 が約 4300mm/s²。
 *     タイヤが滑らない加速度（吸引なし 約 3600、吸引あり 約 10000mm/s²。モード4 の加速度テストの結果）より小さくした
 *   - 150mm 進むか、1 秒たったら、そのときの速さから制御で止める（吸引なしは 2000、吸引ありは 6000mm/s²）。
 *     計算では、No.14 は 0.31 秒で 60mm（約 275mm/s）、0.53 秒で 150mm（約 492mm/s）。
 *     No.15 は 0.28 秒で 70mm（約 374mm/s）、0.41 秒で 150mm（約 727mm/s）。止まるまで入れて約 195〜210mm なので、
 *     4 区画目のまん中（280mm）より手前で止まる
 *   - 結果：モード7 No.1 の `Motor test (suction … V): step … V then … V for … ms, … mm, speed at end … mm/s` と走行ログ
 *     （電圧を決めたままの行は phase が 0）
 *
 * ■ モード6 No.4 吸引の力（adjust_suction_force。2026-11-10。はじめはモード4 No.3 だった）
 * 吸引の強さを 1.0V から 1V ずつ 7.0V まで上げて、1 段 5 秒ずつ回す（機体は動かない）。
 *   - 機体を台などで固定して、はかりの皿のすぐ上（タイヤと皿のあいだに紙 1 枚が通るくらい）に浮かせて置く。
 *     はかりの表示が減った分が、その電圧の吸引の力
 *   - いまの段は、LED1 から順に、段の数だけ点けて出す（1 個 = 1.0V … 7 個 = 7.0V）
 *   - 1 段が終わるたびに、シリアルに `SUCTION_STEP,段,電圧[V],電池の電圧[V]` を出す。電池の電圧は、
 *     その電圧で 5 秒回したあと（ファンに電流が流れて下がったところ）の値。かけたい電圧より低ければ、
 *     ファンには電池の電圧までしかかかっていない
 *   - 6V・7V はファンのモーターの定格（3.7V）の 2 倍近いので、熱くなったり、変なにおい・音がしたりしたら、
 *     スイッチを押して止める
 *   - スイッチを押すと、途中でも止まる
 *
 * ■ モード6 No.1 直進（adjust_straight）
 * ゆっくり 280mm まっすぐ走って止まる。スタート区画に、お尻を後ろの壁に付けて置き、4 区画目のまん中で止まる
 * （10 + 3 × 90。作者の通路は 4 区画なので、2026-11-03 に 360mm から変えた。加速度テストと同じ置き方・距離）。
 *   - 止まったら、後ろの壁からお尻までをものさしで測る（それが走った距離）。モード7 No.1 の RESULT の encoder
 *     （エンコーダで測った距離）より短ければタイヤの直径（config/robot_params.h の TIRE_DIAMETER_MM）を小さく、
 *     長ければ大きくする（新しい直径 = 今の直径 × ものさしの距離 ÷ encoder の距離。280mm ではなく encoder と比べる。
 *     止まるときに摩擦でずれが残ると、encoder は 280mm より短くなるため）
 *   - 走行ログ（3ms ごと）を残すので、モード7 No.1 で PC へ出し、KOGUMA のビューアで目標の速さと
 *     測った速さを見比べて、config/ctrl_gains.h の係数を合わせる
 *   - 走り終わったら、エンコーダで測った距離と、ジャイロで測った向きのずれを覚えておく
 *
 * ■ モード6 No.6 長い直進（adjust_straight_long。2026-11-21。作者の依頼）
 * No.1 と同じ走り方で、16 区画（1360mm = 10 + 15 × 90）まっすぐ走り、16 区画目のまん中で止まる。
 * 距離が長いので、タイヤの直径のずれが No.1 の約 5 倍の大きさで出て、ものさしの読み違いの影響が小さくなる。
 * 測り方と直し方は No.1 と同じ（新しい直径 = 今の直径 × ものさしの距離 ÷ encoder の距離）。
 * 長いので、横の壁に沿う補正を入れる（2026-11-21。作者の依頼。距離はエンコーダで測るので、補正を入れても距離の測り方は変わらない）。
 * 走行ログは 3ms ごとなので、途中で記録がいっぱいになるが、走りは続ける
 *
 * ■ モード6 No.7 ジャイロの倍率を測る（adjust_gyro_scale。2026-12-07。KOGUMA-Mk4 の BRINGUP.md の 7 章から）
 *   1. 机の上に、まっすぐな板か定規を置き、機体のお尻（または横）をぴったり当てて置く。スタート待ちの手は、機体に触らずにかざす
 *   2. 走り出す合図のあと、ジャイロのゼロ点を測る（約 0.5 秒。動かさない）。測り終わると、LED が全部消える
 *   3. 機体を机に置いたまま、上から見て左回りに 10 回転させる（手で、ゆっくり。速さは何でもよい）。1 回転ごとに LED が 1 個ずつ点く
 *      （7 回転より先は 7 個のまま）
 *   4. もう一度、同じ板にぴったり当てて、スイッチをそっと押す。そのときのジャイロの角度を覚える
 *   5. 倍率 = 今の倍率 × 3600 ÷ 測った角度。モード7 No.1 の RESULT に「Gyro scale: turned … deg, scale now …, new scale …」と出るので、
 *      new scale を config/robot_params.h の GYRO_SCALE に書いて、書き込み直す。もう一度測って、turned が 3600 ± 4（0.1%）に入ればよい
 *   右回り（角度が −）でも測れる（倍率は角度の大きさで出す）。5 回転（1800°）より少ないときは、測り直す（RESULT に NG と出す）
 *   6. 2026-12-08 から、次の行に「Wheels: left … mm, right … mm, tread from wheels … mm」も出す。回しているあいだに左右のタイヤが
 *      進んだ距離と、そこから求めたトレッド幅（(右 − 左) ÷ 回った角度 [rad]）。走行ログでは、ターン中の左右の速さの差が
 *      トレッド幅 25mm で考えた値の 1.47 倍あったので、手で回したときにどうなるかを見る（25mm くらいなら、モーターで回すときだけ
 *      タイヤが前後に滑っている。36〜37mm なら、手で回しても同じ）。2026-12-15 に、TREAD_MM を CAD のタイヤの位置の 35.9mm に
 *      直したので、tread from wheels がそれに近ければ合っている。タイヤが机に付いたまま転がるように回す（持ち上げたり、
 *      タイヤを机にこすりつけたりしない）
 *
 * ■ モード6 No.2 壁に沿って直進（adjust_straight_along_wall）
 * No.1 と同じく、スタート区画にお尻を後ろの壁に付けて置き、4 区画目のまん中まで（280mm）を、探索の速さ（300mm/s）で、
 * 横の壁に沿って走る補正を入れて走って止まる（作者の通路は 4 区画なので、360mm だと前の壁に当たる）。
 *   - 左右に壁がある通路で、少し左か右に寄せて（または少し斜めに）置いて走らせ、まん中に戻るかを見る
 *   - 走行ログの wall_err（ずれ）、wall_p・wall_d（P・D の分）、w_target（補正を足した目標の角速度）で、
 *     config/ctrl_gains.h の WALL_KP・WALL_KD を合わせる
 *
 * ■ モード2 No.2 U ターン（adjust_uturn）
 * 区画のまん中に置き、前の区画が行き止まり（その区画の前に壁がある）になるようにして始める。
 * 前の区画へ進んでまん中で止まり、前壁合わせ（0.5 秒）→ 左に 90° → 前壁合わせ → 左に 90° で反対を向き、
 * 元の区画のまん中まで戻って止まる。
 * 探索の U ターンと同じ動き（ctrl/run.c の関数を使う）。元の区画のまん中で、反対を向いて止まれば合っている
 *
 * ■ モード2 No.4 壁合わせだけ（adjust_front_align）
 * 区画のまん中に、前に壁がある向きで置いて始める。前の壁で、位置と向きを合うまで（上限 1.5 秒）直して止まる。走行ログは 2ms ごと。
 * 少し斜めに、または前後にずらして置いて、まっすぐ・まん中に直るかを見る
 *
 * ■ モード2 No.3 その場 180° 旋回（adjust_pivot_180）
 * その場で左に 180° 回って止まる（U ターンの部品）。
 *   - 止まったら、本当に 180° 回ったかを目で見る（ジャイロの値と合っているか）
 *   - 走行ログ（1ms ごと）を残すので、目標の角速度と測った角速度を見比べて、config/ctrl_gains.h の係数を合わせる
 *   - 走り終わったら、ジャイロで測った角度と、エンコーダで測った前後のずれを覚えておく
 *
 * ■ モード2 No.1 スラローム 90°（adjust_slalom_90）
 * 探索の速さ（300mm/s）で、左に 90° のスラロームをする（探索の小回り）。
 *   1. 区画のまん中から、次の区画の入口の辺まで 45mm を、300mm/s まで速くしながら進む
 *   2. 前距離（曲がる前の直進）、左に 90° 曲がる、後距離（曲がったあとの直進）で、左の区画の入口の辺へ
 *      （300mm/s、最高 600deg/s、8000deg/s² なら、曲がるあいだに前へ 40.4mm、横へ 40.3mm 進むので、
 *        前距離・後距離はそれぞれ約 4.6mm にすると、区画 45mm ちょうどになる。PC で計算した値）
 *   3. 入口の辺から 45mm 進みながら止まり、左の区画のまん中で止まる
 *   - 止まったら、左の区画のまん中で、左を向いて止まっているかを目で見る
 *     曲がりが足りない・行きすぎるなら、前距離・後距離（SLALOM_PRE_MM・SLALOM_POST_MM）を合わせる
 *   - 走行ログ（2ms ごと）を残す
 *
 * ■ 走り出す前
 * 走り出す前に、ジャイロのゼロ点を測り直す（約 0.5 秒。スタートの合図のあと、機体は止まっている）。
 * 電源を入れた直後に測ったゼロ点は、機体を手で動かしていると大きくずれるため。
 *
 * ■ 結果の出し方
 * 走っているあいだはケーブルを挿していないので、結果は RAM に覚えておき、ケーブルを挿してから
 * モード7 No.1（ログ出力）で、走行ログの前に出す（adjust_print_last_result()）。電源を切ると消える。
 */
#include "sys/adjust.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "config/robot_params.h"
#include "config/run_params.h"
#include "ctrl/control.h"
#include "ctrl/odometry.h"
#include "ctrl/run.h"
#include "ctrl/side_edge.h"
#include "ctrl/trajectory.h"
#include "ctrl/wall_ctrl.h"
#include "drv/fan.h"
#include "drv/imu.h"
#include "drv/led.h"
#include "drv/timebase.h"
#include "drv/uart.h"
#include "drv/wall.h"
#include "sys/failsafe.h"
#include "sys/log.h"
#include "sys/suction.h"
#include "sys/ui.h"

#define RESULT_LINE_LENGTH_MAX 120  /* RESULT の 1 行の長さの上限 [文字]。出す前に、送信待ちバッファにこれだけの空きを待つ */
#define GYRO_SCALE_TURN_DEG     3600.0f  /* ジャイロの倍率を測るときに、手で回す角度 [deg]（10 回転） */
#define GYRO_SCALE_MIN_TURN_DEG 1800.0f  /* これより少ししか回していなければ、倍率を出さない [deg]（5 回転） */
#define GYRO_SCALE_POLL_MS      20       /* 回した数を LED に出し直す間隔 [ms] */
#define DEG_TO_RAD_VALUE        0.0174533f  /* 1° は何ラジアンか（円周率 ÷ 180） */

#define STRAIGHT_DISTANCE_MM  280.0f   /* 走る距離 [mm]（スタートから 4 区画目のまん中まで：10 + 3 × 90） */
#define STRAIGHT_LONG_DISTANCE_MM 1360.0f  /* 長い直進で走る距離 [mm]（スタートから 16 区画目のまん中まで：10 + 15 × 90。モード6 No.6） */
#define STRAIGHT_SPEED_MM_S   200.0f   /* 最高速 [mm/s] */
#define STRAIGHT_ACCEL_MM_S2  1000.0f  /* 加速度 [mm/s²] */
#define STRAIGHT_LOG_INTERVAL_MS 3     /* 走行ログの間隔 [ms]（止まるまで約 1.9 秒なので、1000 行に入るように） */
#define SETTLE_MS             300      /* 止まってから、制御を続けて待つ時間 [ms]（ぴたりと止めるため） */

#define ACCEL_TEST_DISTANCE_MM     280.0f   /* 加速度テストで走る距離 [mm]（スタートから 4 区画目のまん中まで：10 + 3 × 90） */
#define ACCEL_TEST_MAX_SPEED_MM_S  5000.0f  /* 速さの上限 [mm/s]（届かない大きさにして、三角の形で走る） */
#define ACCEL_TEST_SUCTION_WAIT_MS 500      /* 吸引を上げてから、走り出す前に待つ時間 [ms]（ファンの回り方を落ち着かせる） */
#define ACCEL_TEST_LOG_INTERVAL_MS 1        /* 走行ログの間隔 [ms]（1000 行 ＝ 1 秒。2000mm/s² だと、走るのが約 0.75 秒、止まってから待つのが 0.3 秒なので、最後の約 50ms は残らない） */

#define PIVOT_ANGLE_DEG       180.0f   /* 回る角度 [deg]（左回り） */
#define PIVOT_LOG_INTERVAL_MS 1        /* 走行ログの間隔 [ms]（約 0.65 秒なので、1000 行に入る） */

#define SLALOM_LOG_INTERVAL_MS 2       /* 走行ログの間隔 [ms]（約 1.2 秒なので、1000 行に入る） */
#define UTURN_LOG_INTERVAL_MS  3       /* 走行ログの間隔 [ms]（約 2.5 秒なので、1000 行に入る） */
#define ALIGN_LOG_INTERVAL_MS  2       /* 走行ログの間隔 [ms]（1000 行で 2 秒。前壁合わせの上限 1.5 秒がすべて残る。2026-12-16 に 1 → 2） */

#define MOTOR_TEST_OPEN_DISTANCE_MM  150.0f  /* 電圧を決めたまま進む距離 [mm]（これだけ進んだら止める。先頭のコメント） */
#define MOTOR_TEST_OPEN_MAX_MS       1000    /* 電圧を決めたまま進む時間の上限 [ms]（進まなくても、これで止める） */
#define MOTOR_TEST_STOP_ACCEL_MM_S2  2000.0f /* 吸引なしで止めるときの加速度 [mm/s²]（滑らない 約 3600 より小さく） */
#define MOTOR_TEST_STOP_ACCEL_SUCTION_MM_S2 6000.0f  /* 吸引ありで止めるときの加速度 [mm/s²]（滑らない 約 10000 より小さく） */
#define MOTOR_TEST_LOG_INTERVAL_MS   1       /* 走行ログの間隔 [ms]（1000 行 ＝ 1 秒。No.14 は止まって待ち終わるまで約 1.08 秒なので、最後の約 0.08 秒は残らない。電圧を決めたままの行〈約 0.53 秒〉は全部残る） */
/* 探索の速さ・スラローム・その場旋回・前壁合わせの値は config/run_params.h（探索と同じ値を使う） */

/* 最後に走らせた動きの結果（走り終わったときはケーブルを挿していないので、覚えておいて、あとで出す） */
typedef enum {
  RESULT_NONE = 0,   /* まだ何も走らせていない */
  RESULT_STRAIGHT,   /* 直進 */
  RESULT_PIVOT,      /* その場旋回 */
  RESULT_SLALOM,     /* スラローム */
  RESULT_ACCEL,      /* 加速度テスト（吸引あり・なし） */
  RESULT_GYRO_SCALE, /* ジャイロの倍率（モード6 No.7） */
  RESULT_MOTOR,      /* モーターの定数を測るテスト（モード4 No.14・15） */
} result_kind_t;

typedef struct {
  result_kind_t kind;
  float target;             /* 目標（直進は距離 [mm]、旋回は角度 [deg]、加速度テストは加速度 [mm/s²]、モーターの定数を測るテストは 1 段目の電圧 [V]） */
  float moved_mm;           /* エンコーダで測った、進んだ距離 [mm] */
  float turned_deg;         /* ジャイロで測った、回った角度 [deg] */
  float position_error_mm;  /* 終わったときの位置のずれ [mm] */
  float angle_error_deg;    /* 終わったときの角度のずれ [deg] */
  bool failsafe;            /* フェイルセーフで止まったか */
  float suction_v;          /* 走ったときの吸引の電圧 [V]（加速度テストだけ。吸引なしなら 0） */
  float left_moved_mm;      /* 左のタイヤだけで進んだ距離 [mm]（ジャイロの倍率だけ。トレッド幅を見る） */
  float right_moved_mm;     /* 右のタイヤだけで進んだ距離 [mm]（同じ） */
  float second_voltage_v;   /* 2 段目の電圧 [V]（モーターの定数を測るテストだけ） */
  float open_loop_ms;       /* 電圧を決めたまま進んだ時間 [ms]（同じ） */
  float open_loop_mm;       /* そのあいだに進んだ距離 [mm]（同じ） */
  float open_loop_end_mm_s; /* 電圧を決めたまま進み終わったときの速さ [mm/s]（同じ） */
} run_result_t;

static run_result_t s_result = {RESULT_NONE, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

/* 今の動き（直進・スラローム）が終わるまで、休まずに待つ。止まらずに次の動きへつなぐときに使う。
 * ui_wait_ms() で 10ms ずつ待つと、そのあいだに機体が 3mm（300mm/s のとき）進んでしまい、
 * 次の動きの距離がずれるので、終わったらすぐに戻る（trajectory_is_done() は割り込みが書き換える） */
static void wait_until_done_quick(void)
{
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
  }
}

/* 決めた距離・角度を走り終えるか、フェイルセーフで止まるまで待つ */
static void wait_until_done(void)
{
  while (!trajectory_is_done() && !failsafe_is_stopped()) {
    ui_wait_ms(UI_POLL_MS);
  }
}

/* 止まるまで制御を続けてから、制御とログを止める（フェイルセーフで止まったときは、すぐ止める） */
static void settle_and_stop(void)
{
  if (!failsafe_is_stopped()) {
    ui_wait_ms(SETTLE_MS);  /* 目標の速さ 0 のまま制御を続けて、ぴたりと止める */
  }
  control_stop();
  log_stop();
}

/* 終わったことを LED で知らせる。フェイルセーフで止まったときは、スイッチが押されるまで待って解除する */
static void signal_end(void)
{
  if (failsafe_is_stopped()) {
    /* 7 個全部を点滅させて、スイッチが押されるまで待ち、フェイルセーフを解除する */
    ui_wait_failsafe_reset();
    failsafe_clear();
  } else {
    ui_signal_ok();
  }
}

/* 直進の結果を覚える（ケーブルは走り終わってから挿すので、あとでモード7 No.1 で出す） */
static void save_straight_result(float target_mm, float start_distance_mm, float start_angle_deg)
{
  s_result.kind = RESULT_STRAIGHT;
  s_result.target = target_mm;
  s_result.moved_mm = odometry_get_distance_mm() - start_distance_mm;
  s_result.turned_deg = imu_get_angle_deg() - start_angle_deg;
  s_result.position_error_mm = control_get_position_error_mm();
  s_result.angle_error_deg = control_get_angle_error_deg();
  s_result.failsafe = failsafe_is_stopped();
}

/* 前壁補正の 1 回ごとの量を、走った距離といっしょに 1 行ずつ出す（ずれがいつも同じか、走るほど増えるかを見る） */
static void print_front_correction_list(void)
{
  for (int i = 0; i < run_get_front_correction_list_count(); i++) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("  front %d: traveled %.0f mm, correction %.1f mm\r\n", i + 1, run_get_front_correction_list_traveled_mm(i),
           run_get_front_correction_list_mm(i));
    /* そのときの様子：前の壁までの距離（左前・右前）、横の壁までの距離、入口から進んでいた距離、速さ、向きのずれ */
    run_front_detail_t detail = run_get_front_correction_detail(i);
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("    FL %.1f FR %.1f mm, side L %.1f R %.1f mm, overrun %.1f mm, speed %.0f mm/s, yaw %.1f deg\r\n",
           detail.front_left_mm, detail.front_right_mm, detail.side_left_mm, detail.side_right_mm,
           detail.overrun_mm, detail.speed_mm_s, detail.yaw_deg);
  }
}

/* 壁切れの端どうしの間隔（ctrl/side_edge.c の先頭のコメント）から、1 区画を何 mm と数えたかと、タイヤの直径の目安を 1 行出す。
 * 1 区画を 90mm より長く数えていたら、直径が大きすぎる。目安の直径 = 今の直径 × 90 ÷ 数えた長さ。
 * 1 行の形：Edge spacing: 6 pairs, 92.4 mm per cell (tire 14.65 mm now, about 14.27 mm by spacing) */
static void print_edge_spacing(void)
{
  int count = side_edge_get_spacing_count();
  if (count == 0) {
    return;
  }
  float per_cell_mm = side_edge_get_spacing_average_mm();
  float tire_guess_mm = TIRE_DIAMETER_MM * 90.0f / per_cell_mm;
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Edge spacing: %d pairs, %.1f mm per cell (tire %.2f mm now, about %.2f mm by spacing)\r\n", count, per_cell_mm,
         TIRE_DIAMETER_MM, tire_guess_mm);
}

/* 壁切れ（探索・最短走行）の 1 回ごとのずれを、左右・柱か壁の終わりか・速さ・走った距離・遅れ・使えたかといっしょに 1 行ずつ出す。
 * 1 行の形：  edge 1: left, pillar, traveled 110 mm, speed 800 mm/s, error 1.2 mm, lag 0.8 mm, used */
static void print_edge_list(void)
{
  int count = run_get_edge_count();
  if (count == 0) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);  /* すぐ前の前壁の補正の一覧で送信待ちバッファが一杯でも、文字を捨てないように待つ */
  printf("Wall edge: %d times (search applied=%d, shortest applied=%d)\r\n", count, WALL_EDGE_ENABLE, FAST_WALL_EDGE_ENABLE);
  for (int i = 0; i < count; i++) {
    const char *side = "right";
    if (run_get_edge_is_left(i)) {
      side = "left";
    }
    const char *kind = "wall end";
    if (run_get_edge_is_pillar(i)) {
      kind = "pillar";
    }
    const char *used = "not used";
    if (run_get_edge_used(i)) {
      used = "used";
    }
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("  edge %d: %s, %s, traveled %.0f mm, speed %.0f mm/s, error %.1f mm, lag %.1f mm, %s\r\n", i + 1, side, kind,
           run_get_edge_traveled_mm(i), run_get_edge_speed_mm_s(i), run_get_edge_error_mm(i), run_get_edge_lag_mm(i), used);
  }
  print_edge_spacing();
}

/* ターン turn の名前（結果の行に出す） */
static const char *fast_turn_name(run_fast_turn_t turn)
{
  if (turn == RUN_FAST_TURN_OUT45) {
    return "out45";
  }
  if (turn == RUN_FAST_TURN_OUT135) {
    return "out135";
  }
  if (turn == RUN_FAST_TURN_V90) {
    return "V90";
  }
  if (turn == RUN_FAST_TURN_BIG90) {
    return "big90";
  }
  if (turn == RUN_FAST_TURN_BIG180) {
    return "big180";
  }
  if (turn == RUN_FAST_TURN_IN45) {
    return "in45";
  }
  return "in135";
}

/* 斜めから入るターンの、曲がる側の柱を通りすぎてから曲がり始めるまでの距離を、1 回ごとに 1 行ずつ出す（2026-12-18。ctrl/pillar_pass.c）。
 * 1 行の形：  pass 1: V90, right, traveled 2014 mm, speed 600 mm/s, 9.5 mm after pillar, changed -2.1 mm
 * （changed は、柱に合わせて前距離を変えた量。+ なら長くした。ctrl/run.c の run_pre_with_pillar()）。
 * 走り始めてから、曲がる側で柱を 1 回も見つけていなければ「no pillar」 */
static void print_pass_list(void)
{
  int count = run_get_pass_count();
  if (count == 0) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Pillar pass: %d times (diagonal turns, adjust=%d)\r\n", count, PILLAR_ADJUST_ENABLE);
  for (int i = 0; i < count; i++) {
    const char *side = "right";
    if (run_get_pass_is_left(i)) {
      side = "left";
    }
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    if (run_get_pass_found(i)) {
      printf("  pass %d: %s, %s, traveled %.0f mm, speed %.0f mm/s, %.1f mm after pillar, changed %+.1f mm\r\n", i + 1,
             fast_turn_name(run_get_pass_turn(i)), side, run_get_pass_traveled_mm(i), run_get_pass_speed_mm_s(i),
             run_get_pass_before_turn_mm(i), run_get_pass_waited_mm(i));
    } else {
      printf("  pass %d: %s, %s, traveled %.0f mm, speed %.0f mm/s, no pillar\r\n", i + 1,
             fast_turn_name(run_get_pass_turn(i)), side, run_get_pass_traveled_mm(i), run_get_pass_speed_mm_s(i));
    }
  }
}

/* 前距離で見た目印の名前（モード7 No.1 の Turn pre の行で使う） */
static const char *landmark_name(run_landmark_t landmark)
{
  if (landmark == RUN_LANDMARK_WALL_END) {
    return "wall";
  }
  if (landmark == RUN_LANDMARK_PILLAR) {
    return "pillar";
  }
  return "none";
}

/* 正面から入るターンの、壁切れで前距離を直した量を、1 回ごとに 1 行ずつ出す（2026-12-18。ctrl/run.c の run_pre_with_edges()）。
 * 1 行の形：  pre 1: in45, right, traveled 1630 mm, speed 600 mm/s, L wall R pillar, changed -2.9 mm, front edge
 * （L・R のうしろは、左右で見た目印〈地図で決めたもの。wall は壁の終わり、pillar は柱だけ、none は見ない〉。
 * changed は前距離を変えた量で、+ なら長くした、− なら削った。曲がる区画の前の境目の目印を使えたら「front edge」、
 * 使えなかったら「no front edge」。目印を待って前距離を長くしたら、うしろに「, waited」、見つけないまま曲がり始めの位置に来たが、
 * もう通りすぎていそうなので待たなかったら「, passed (not waited)」） */
static void print_pre_list(void)
{
  int count = run_get_pre_count();
  if (count == 0) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Turn pre: %d times (straight-entry turns, applied=%d)\r\n", count, TURN_EDGE_ENABLE);
  for (int i = 0; i < count; i++) {
    const char *side = "right";
    if (run_get_pre_is_left(i)) {
      side = "left";
    }
    const char *front = "no front edge";
    if (run_get_pre_front_found(i)) {
      front = "front edge";
    }
    const char *waited = "";
    if (run_get_pre_waited(i)) {
      waited = ", waited";
    }
    if (run_get_pre_wait_skipped(i)) {
      waited = ", passed (not waited)";
    }
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("  pre %d: %s, %s, traveled %.0f mm, speed %.0f mm/s, L %s R %s, changed %+.1f mm, %s%s\r\n", i + 1,
           fast_turn_name(run_get_pre_turn(i)), side, run_get_pre_traveled_mm(i), run_get_pre_speed_mm_s(i),
           landmark_name(run_get_pre_landmark_left(i)), landmark_name(run_get_pre_landmark_right(i)),
           run_get_pre_changed_mm(i), front, waited);
  }
}

/* 大回り 90°（最短走行）・探索のスラロームの後距離を、曲がる前の横のずれで変えた量を、1 回ごとに 1 行ずつ出す
 * （2026-12-21。ctrl/run.c の fast_turn()・slalom()）。
 * 1 行の形：  post 1: big90 right, traveled 1290 mm, side +2.3 mm, changed +2.3 mm
 * （big90 は最短走行の大回り 90°、search は探索のスラローム。side は直前の直進で測った横のずれで、+ なら区画のまん中より
 * 左にいた。changed は後距離を変える量で、+ なら長くする。applied が 0 なら、量を出すだけで後距離は変えていない。
 * 直前の直進で測れなかったら、side と changed のかわりに「not measured」） */
static void print_post_side_list(void)
{
  int count = run_get_post_side_count();
  if (count == 0) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Turn post side: %d times (big90 applied=%d, search applied=%d)\r\n", count, TURN_POST_SIDE_ADJUST_ENABLE,
         TURN_POST_SIDE_SEARCH_ENABLE);
  for (int i = 0; i < count; i++) {
    const char *kind = "big90";
    if (run_get_post_side_is_search(i)) {
      kind = "search";
    }
    const char *side = "right";
    if (run_get_post_side_is_left(i)) {
      side = "left";
    }
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    if (run_get_post_side_measured(i)) {
      printf("  post %d: %s %s, traveled %.0f mm, side %+.1f mm, changed %+.1f mm\r\n", i + 1, kind, side,
             run_get_post_side_traveled_mm(i), run_get_post_side_offset_mm(i), run_get_post_side_changed_mm(i));
    } else {
      printf("  post %d: %s %s, traveled %.0f mm, not measured\r\n", i + 1, kind, side, run_get_post_side_traveled_mm(i));
    }
  }
}

/* 探索の 1 区画の直進で、前の壁を読み直して止まった回数と、1 回ごとの様子を出す（2026-12-21。ctrl/run.c の go_straight_one_cell()）。
 * 止まらなかったら、何も出さない。
 * 1 行目の形：  Front recheck: 1 times (enabled=1)
 * 2 行目から：  recheck 1: traveled 2150 mm, at 9.2 mm, front 76.8 mm, correction -1.0 mm
 * （at は区画の入口の辺から進んでいた距離、front はそのときの前の壁までの距離。correction は止まる位置を直した量
 * 〈上限をかける前〉で、+ なら長く進んだ） */
static void print_front_recheck_list(void)
{
  if (run_get_front_recheck_count() == 0) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Front recheck: %d times (enabled=%d)\r\n", run_get_front_recheck_count(), FRONT_RECHECK_ENABLE);
  int count = run_get_front_recheck_list_count();
  for (int i = 0; i < count; i++) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("  recheck %d: traveled %.0f mm, at %.1f mm, front %.1f mm, correction %+.1f mm\r\n", i + 1,
           run_get_front_recheck_traveled_mm(i), run_get_front_recheck_position_mm(i), run_get_front_recheck_front_mm(i),
           run_get_front_recheck_correction_mm(i));
  }
}

/* 前壁合わせの回数と、合わずに終わった回数・いちばん長くかかった時間・終わったときのずれのいちばん大きいものを 1 行出す（2026-12-16）。
 * 合わずに終わった回数のうち、動いてよい距離の端で止まってあきらめた回数を、行の終わりに足した（2026-12-18。at limit）。
 * 1 行の形：  Front align: 5 times, not aligned 1, longest 230 ms, worst distance 0.6 mm, worst angle 0.8 mm, at limit 1 */
static void print_align_record(void)
{
  if (run_get_align_count() == 0) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Front align: %d times, not aligned %d, longest %lu ms, worst distance %.1f mm, worst angle %.1f mm, at limit %d\r\n",
         run_get_align_count(), run_get_align_timeout_count(), run_get_align_longest_ms(),
         run_get_align_worst_distance_mm(), run_get_align_worst_angle_mm(), run_get_align_limit_count());
}

/* 探索で、区画の入口に着いてから次の動きを頼まれるまでの、いちばん長かった時間と、前壁補正の量・壁切れの位置を出す（探索を走らせていれば） */
static void print_search_wait(void)
{
  uint32_t wait_us = run_get_longest_wait_us();
  if (wait_us > 0) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);  /* 前に出した一覧で送信待ちバッファが一杯でも、文字を捨てないように */
    printf("Search: longest wait between moves %lu us\r\n", wait_us);
  }
  if (run_get_front_correction_count() > 0) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Search: front correction %d times, average %.1f mm, min %.1f mm, max %.1f mm (applied=%d)\r\n",
           run_get_front_correction_count(), run_get_front_correction_average_mm(), run_get_front_correction_min_mm(),
           run_get_front_correction_max_mm(), FRONT_CORRECTION_ENABLE);
    print_front_correction_list();
  }
  if (wall_ctrl_get_too_close_count() > 0) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Search: side wall too close %d times, nearest %.1f mm (aligned=%d)\r\n",
           wall_ctrl_get_too_close_count(), wall_ctrl_get_too_close_min_mm(), SIDE_ALIGN_ENABLE);
  }
  print_edge_list();
  print_pass_list();
  print_pre_list();
  print_post_side_list();
  print_front_recheck_list();
  print_align_record();
}

/* ジャイロの倍率（モード6 No.7）で、手で回したあいだの左右のタイヤの距離と、そこから求めたトレッド幅を 1 行出す。
 * タイヤが滑らずに転がれば、右 − 左 = トレッド幅 × 回った角度 [rad] になる（左回りなら右が前・左が後ろに回る）。
 * なので、トレッド幅 = (右 − 左) ÷ 回った角度 [rad]。TREAD_MM（35.9mm）と同じくらいなら、タイヤの間隔どおりに転がっている。
 * 2026-12-08 の走行ログでは、ターン中の「左右の速さの差 ÷ 25mm」がジャイロの 1.47 倍あった。手で回しても同じなら
 * タイヤが床に触れている所の問題、25mm くらいなら、モーターで回すときだけタイヤが前後に滑っている。
 * 2026-12-14：基板の配置図ではホイールのまん中どうしが約 35.9mm なので、36mm くらいになるはず（robot_params.h） */
static void print_wheel_tread_result(void)
{
  float turned_rad = s_result.turned_deg * DEG_TO_RAD_VALUE;
  float wheel_difference_mm = s_result.right_moved_mm - s_result.left_moved_mm;
  float tread_from_wheels_mm = wheel_difference_mm / turned_rad;
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("Wheels: left %.1f mm, right %.1f mm, tread from wheels %.2f mm (TREAD_MM %.1f)\r\n",
         s_result.left_moved_mm, s_result.right_moved_mm, tread_from_wheels_mm, TREAD_MM);
}

/* ジャイロの倍率（モード6 No.7）の結果を 1 行出す。手で回した角度と、今の倍率と、新しい倍率 */
static void print_gyro_scale_result(void)
{
  float turned_deg = s_result.turned_deg;
  if (turned_deg < 0.0f) {
    turned_deg = -turned_deg;  /* 右回りでも、大きさで比べる */
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  if (turned_deg < GYRO_SCALE_MIN_TURN_DEG) {
    printf("Gyro scale: turned %.1f deg (NG: turn 10 times and measure again), scale now %.5f\r\n",
           s_result.turned_deg, GYRO_SCALE);
    return;
  }
  /* 新しい倍率 = 今の倍率 × 本当に回った角度（3600°）÷ ジャイロで測った角度 */
  float new_scale = GYRO_SCALE * GYRO_SCALE_TURN_DEG / turned_deg;
  printf("Gyro scale: turned %.1f deg (target 3600.0), scale now %.5f, new scale %.5f\r\n",
         s_result.turned_deg, GYRO_SCALE, new_scale);
  print_wheel_tread_result();
}

/* 最後に走らせた動き（直進・その場旋回・スラローム）の結果を出す。まだ何も走らせていなければ何も出さない */
static void print_move_result(void)
{
  if (s_result.kind == RESULT_STRAIGHT) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Straight: target %.1f mm, encoder %.1f mm, angle %.2f deg\r\n",
           s_result.target, s_result.moved_mm, s_result.turned_deg);
  } else if (s_result.kind == RESULT_PIVOT) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Pivot: target %.1f deg, gyro %.2f deg, moved %.2f mm\r\n",
           s_result.target, s_result.turned_deg, s_result.moved_mm);
  } else if (s_result.kind == RESULT_SLALOM) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Slalom: target %.1f deg, gyro %.2f deg, encoder %.1f mm\r\n",
           s_result.target, s_result.turned_deg, s_result.moved_mm);
  } else if (s_result.kind == RESULT_GYRO_SCALE) {
    print_gyro_scale_result();
    return;  /* 走っていないので、位置・角度のずれは出さない */
  } else if (s_result.kind == RESULT_MOTOR) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Motor test (suction %.1f V): step %.2f V then %.2f V for %.0f ms, %.1f mm, speed at end %.0f mm/s, encoder %.1f mm, angle %.2f deg\r\n",
           s_result.suction_v, s_result.target, s_result.second_voltage_v, s_result.open_loop_ms, s_result.open_loop_mm,
           s_result.open_loop_end_mm_s, s_result.moved_mm, s_result.turned_deg);
  } else if (s_result.kind == RESULT_ACCEL) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Accel test (suction %.1f V): accel %.0f mm/s2, target %.1f mm, encoder %.1f mm, angle %.2f deg\r\n",
           s_result.suction_v, s_result.target, ACCEL_TEST_DISTANCE_MM, s_result.moved_mm, s_result.turned_deg);
  } else {
    return;  /* 調整の動きは、まだ何も走らせていない */
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("  position error %.2f mm, angle error %.2f deg\r\n",
         s_result.position_error_mm, s_result.angle_error_deg);
  if (s_result.failsafe) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("  stopped by failsafe\r\n");
  }
}

/* 最後にフェイルセーフで止めたわけを出す（止めていなければ何も出さない） */
static void print_failsafe_reason(void)
{
  control_failsafe_reason_t reason = control_get_failsafe_reason();
  if (reason == CONTROL_FAILSAFE_POSITION) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Failsafe: position error too large\r\n");
  } else if (reason == CONTROL_FAILSAFE_ANGLE) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Failsafe: angle error too large\r\n");
  } else if (reason == CONTROL_FAILSAFE_SLOW) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Failsafe: much slower than target (hit something)\r\n");
  } else if (reason == CONTROL_FAILSAFE_STALL) {
    uart_wait_free(RESULT_LINE_LENGTH_MAX);
    printf("Failsafe: not moving while running (pushing a wall)\r\n");
  }
}

/* 最後に走らせた動きの結果と、探索の待ち時間・前壁補正の量をシリアルに出す。モード7 No.1（ログ出力）でも呼ぶ。
 * ビューア（tools/viewer.html）が 1 つのデータとして受け取って保存できるように、
 * #BEGIN RESULT と #END RESULT ではさむ。出すものがなければ何も出さない。電源を切ると消える（走行ログと同じ） */
void adjust_print_last_result(void)
{
  if (s_result.kind == RESULT_NONE && run_get_longest_wait_us() == 0 && run_get_front_correction_count() == 0
      && run_get_edge_count() == 0 && run_get_pass_count() == 0 && run_get_pre_count() == 0
      && wall_ctrl_get_too_close_count() == 0 && run_get_align_count() == 0
      && control_get_failsafe_reason() == CONTROL_FAILSAFE_NONE) {
    return;
  }
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("\r\n#BEGIN RESULT\r\n");
  print_move_result();
  print_search_wait();
  print_failsafe_reason();
  uart_wait_free(RESULT_LINE_LENGTH_MAX);
  printf("#END RESULT\r\n");
}

/* 覚えている調整の動きの結果を消す。モード7 以外を走らせる前に呼ぶ（mode.c の run_selected()）。
 * 消さないと、たとえば直進のテストのあとに探索をして、ログ出力（モード7 No.1）をしたとき、
 * 前の直進のテストの結果が、探索のログといっしょに出てしまう（2026-12-14 のレビューで見つけた） */
void adjust_forget_last_result(void)
{
  s_result.kind = RESULT_NONE;
}

/* 直進のテスト（モード6 No.1・No.6）：ゆっくり distance_mm まっすぐ走って止まり、結果を覚える（流れは先頭のコメント）。
 * use_wall_control が true なら、横の壁に沿って走る補正を入れる（No.6。長いので、向きのずれで壁に寄らないように） */
static void run_straight_test(float distance_mm, bool use_wall_control)
{
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒） */
  float start_distance_mm = odometry_get_distance_mm();
  float start_angle_deg = imu_get_angle_deg();

  log_start(STRAIGHT_LOG_INTERVAL_MS);
  control_set_wall_control(use_wall_control);  /* 横の壁に沿って走る補正（No.1 は入れない、No.6 は入れる） */
  control_start();
  trajectory_start_straight(distance_mm, STRAIGHT_SPEED_MM_S, 0.0f, STRAIGHT_ACCEL_MM_S2);
  wait_until_done();
  settle_and_stop();
  control_set_wall_control(false);  /* ほかの動きに残さないように、切っておく */

  save_straight_result(distance_mm, start_distance_mm, start_angle_deg);
  adjust_print_last_result();  /* ケーブルを挿したまま走らせたときのために、すぐにも出す */
  signal_end();
}

/* モード6 No.1 直進：ゆっくり 280mm（4 区画目のまん中まで）まっすぐ走って止まる */
void adjust_straight(void)
{
  run_straight_test(STRAIGHT_DISTANCE_MM, false);
}

/* モード6 No.6 長い直進：ゆっくり 1360mm（16 区画目のまん中まで）、横の壁に沿う補正を入れて、まっすぐ走って止まる */
void adjust_straight_long(void)
{
  run_straight_test(STRAIGHT_LONG_DISTANCE_MM, true);
}

/* その場旋回の結果を覚える（あとでモード7 No.1 で出す） */
static void save_pivot_result(float start_distance_mm, float start_angle_deg)
{
  s_result.kind = RESULT_PIVOT;
  s_result.target = PIVOT_ANGLE_DEG;
  s_result.moved_mm = odometry_get_distance_mm() - start_distance_mm;
  s_result.turned_deg = imu_get_angle_deg() - start_angle_deg;
  s_result.position_error_mm = control_get_position_error_mm();
  s_result.angle_error_deg = control_get_angle_error_deg();
  s_result.failsafe = failsafe_is_stopped();
}

/* モード2 No.3 その場 180° 旋回：その場で左に 180° 回って止まる（流れは先頭のコメント） */
void adjust_pivot_180(void)
{
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒） */
  float start_distance_mm = odometry_get_distance_mm();
  float start_angle_deg = imu_get_angle_deg();

  log_start(PIVOT_LOG_INTERVAL_MS);
  control_set_wall_control(false);  /* 横の壁に沿って走る補正は入れない */
  control_start();
  trajectory_start_pivot(PIVOT_ANGLE_DEG, PIVOT_OMEGA_DEG_S, PIVOT_ALPHA_DEG_S2);
  wait_until_done();
  settle_and_stop();

  save_pivot_result(start_distance_mm, start_angle_deg);
  adjust_print_last_result();
  signal_end();
}

/* スラロームの結果を覚える（あとでモード7 No.1 で出す）。target は角度、moved はスラローム全体の距離 */
static void save_slalom_result(float start_distance_mm, float start_angle_deg)
{
  s_result.kind = RESULT_SLALOM;
  s_result.target = SLALOM_ANGLE_DEG;
  s_result.moved_mm = odometry_get_distance_mm() - start_distance_mm;
  s_result.turned_deg = imu_get_angle_deg() - start_angle_deg;
  s_result.position_error_mm = control_get_position_error_mm();
  s_result.angle_error_deg = control_get_angle_error_deg();
  s_result.failsafe = failsafe_is_stopped();
}

/* モード2 No.1 スラローム 90°：区画のまん中から走り出し、次の区画で左に 90° 曲がり、左の区画のまん中で止まる
 * （流れは先頭のコメント） */
void adjust_slalom_90(void)
{
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒） */
  float start_distance_mm = odometry_get_distance_mm();
  float start_angle_deg = imu_get_angle_deg();

  log_start(SLALOM_LOG_INTERVAL_MS);
  control_set_wall_control(false);  /* 横の壁に沿って走る補正は入れない */
  control_start();
  /* 1. 次の区画の入口の辺まで、速くしながら進む */
  trajectory_start_straight(HALF_CELL_MM, SEARCH_SPEED_MM_S, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
  wait_until_done_quick();
  /* 2. 前距離、左に 90°、後距離 */
  trajectory_start_straight(SLALOM_PRE_MM, SEARCH_SPEED_MM_S, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
  wait_until_done_quick();
  trajectory_start_slalom(SLALOM_ANGLE_DEG, SEARCH_SPEED_MM_S, SLALOM_OMEGA_DEG_S, SLALOM_ALPHA_DEG_S2);
  wait_until_done_quick();
  trajectory_start_straight(SLALOM_POST_MM, SEARCH_SPEED_MM_S, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
  wait_until_done_quick();
  /* 3. 左の区画のまん中まで進んで止まる */
  trajectory_start_straight(HALF_CELL_MM, SEARCH_SPEED_MM_S, 0.0f, SEARCH_ACCEL_MM_S2);
  wait_until_done();
  settle_and_stop();

  save_slalom_result(start_distance_mm, start_angle_deg);
  adjust_print_last_result();
  signal_end();
}

/* モード6 No.2 壁に沿って直進：スタート区画から 4 区画目のまん中まで（280mm）を、横の壁に沿って走る補正を入れて、探索の速さで走って止まる */
void adjust_straight_along_wall(void)
{
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒） */
  float start_distance_mm = odometry_get_distance_mm();
  float start_angle_deg = imu_get_angle_deg();

  log_start(STRAIGHT_LOG_INTERVAL_MS);
  control_set_wall_control(true);  /* 横の壁に沿って走る補正を入れる */
  control_start();
  trajectory_start_straight(STRAIGHT_DISTANCE_MM, SEARCH_SPEED_MM_S, 0.0f, SEARCH_ACCEL_MM_S2);
  wait_until_done();
  settle_and_stop();
  control_set_wall_control(false);

  save_straight_result(STRAIGHT_DISTANCE_MM, start_distance_mm, start_angle_deg);
  adjust_print_last_result();
  signal_end();
}

/* モード2 No.2 U ターン：区画のまん中から、行き止まりの次の区画へ進んで止まり、前壁合わせをして、
 * その場で 180° 回って、元の区画のまん中まで戻って止まる（探索の U ターンと同じ動き。ctrl/run.c を使う） */
void adjust_uturn(void)
{
  s_result.kind = RESULT_NONE;  /* RESULT は出さない動き。前に走らせた動きの結果が、この動きの結果のように出ないように消す */
  imu_remeasure_offset();  /* ジャイロのゼロ点を測り直す（約 0.5 秒） */
  log_start(UTURN_LOG_INTERVAL_MS);
  /* 今の向きを迷路の向きの基準にして、制御を始める（run_search_go_from_center() は control_restart() で、基準を
   * そのまま使うので、ここで決めておかないと、前に走らせたモードの基準が残る。2026-12-02 のレビューで、
   * モード3 No.5〜9 のあとだと基準が 45° ずれたまま走るのを見つけた） */
  control_start();
  control_set_heading_hold(true);  /* 探索と同じく、使える横の壁がないときは向きを迷路の向きに戻す */
  control_set_wall_control(true);  /* 探索と同じく、横の壁に沿って走る補正を入れる */
  run_search_go_from_center(RUN_TURN_NONE);   /* 次の区画の入口へ（前に壁がなければ、そのまま発進） */
  run_search_stop_at_center();                /* 行き止まりの区画のまん中で止まる */
  run_search_go_from_center(RUN_TURN_BACK);   /* 前壁合わせ → 90° → 前壁合わせ → 90° → 元の区画の入口へ */
  run_search_stop_at_center();                /* 元の区画のまん中で止まる */
  control_stop();
  control_set_wall_control(false);
  log_stop();
  signal_end();
}

/* モード2 No.4 壁合わせだけ：区画のまん中で、前の壁で位置と向きを直して止まる */
void adjust_front_align(void)
{
  s_result.kind = RESULT_NONE;  /* RESULT は出さない動き（adjust_uturn() と同じ） */
  imu_remeasure_offset();
  log_start(ALIGN_LOG_INTERVAL_MS);
  control_set_wall_control(false);
  control_start();
  run_clear_align_record();
  run_front_align();  /* 合うまで直す（上限 ALIGN_TIME_MAX_MS。2026-12-16 から。それまでは 0.5 秒で必ず終わっていた） */
  control_stop();
  log_stop();
  signal_end();
}

/* ---------------------------------------------------------------------------
 * モード6 No.3 吸引 ON（2026-10-28）
 * ------------------------------------------------------------------------- */

#define SUCTION_BLINK_MS   500  /* 吸っているあいだ、真ん中の 3 個を点滅させる間隔 [ms]（ジャイロの角度も、この間隔で出す） */
#define SUCTION_SETTLE_MS  500  /* 吸引を上げてから、ジャイロのゼロ点を測る前に待つ時間 [ms]（最短走行と同じ） */

/* 真ん中の 3 個（LED3・4・5）を点ける・消す */
static void show_middle_leds(bool on)
{
  led_set(3, on);
  led_set(4, on);
  led_set(5, on);
}

/* モード6 No.3 吸引 ON：吸引ファンを回し、スイッチが押されるまで吸い続ける（機体は動かない）。
 * 机に置いて吸い付くか、手で持ち上げてどれくらいの力が要るかを見て、SUCTION_VOLTAGE_V を決める。
 * 2026-11-04 から、吸っているあいだ、ジャイロの角度を 0.5 秒ごとにシリアルに出す（`SUCTION_GYRO,時間[s],角度[deg]`）。
 * 機体は止まっているので、角度が変わった分は、吸引ファンの振動などでジャイロが流れた分（走っているあいだの向きは、
 * ジャイロの角度で測っているので、流れた分だけ曲がって走る。どれくらい流れるかを見る。ctrl/control.c の「向きを戻す」） */
void adjust_suction_on(void)
{
  suction_ramp_up();  /* 0.5 秒かけて吸引を上げる（sys/suction.c） */
  ui_wait_ms(SUCTION_SETTLE_MS);
  imu_remeasure_offset();  /* 吸ったまま、ジャイロのゼロ点を測り直す（最短走行と同じ。約 0.5 秒） */
  uint32_t start_ms = timebase_get_ms();
  bool lit = true;
  uint32_t next_toggle_ms = timebase_get_ms() + SUCTION_BLINK_MS;
  while (!ui_switch_pushed()) {
    if (timebase_get_ms() >= next_toggle_ms) {
      lit = !lit;
      next_toggle_ms = next_toggle_ms + SUCTION_BLINK_MS;
      /* LED を切り替えるたび（0.5 秒ごと）に、ジャイロの角度を出す */
      float elapsed_s = (timebase_get_ms() - start_ms) / 1000.0f;
      printf("SUCTION_GYRO,%.1f,%.2f\r\n", elapsed_s, imu_get_angle_deg());
    }
    show_middle_leds(lit);
    ui_wait_ms(UI_POLL_MS);
  }
  fan_stop();
  ui_all_off();
  ui_signal_ok();
}

/* 吸引の力のテストの、いまの段を出す：LED1 から順に、段の数だけ点ける */
static void show_suction_step(int step)
{
  ui_all_off();
  for (int i = 1; i <= step; i++) {
    led_set(i, true);
  }
}

/* 吸引の力のテストの 1 段を回す。スイッチが押されたら true を返す（そこで止める） */
static bool run_suction_step(int step)
{
  float voltage_v = SUCTION_TEST_STEP_V * step;
  fan_set_voltage(voltage_v);
  show_suction_step(step);
  uint32_t end_ms = timebase_get_ms() + SUCTION_TEST_HOLD_MS;
  while (timebase_get_ms() < end_ms) {
    if (ui_switch_pushed()) {
      return true;
    }
    ui_wait_ms(UI_POLL_MS);
  }
  printf("SUCTION_STEP,%d,%.1f,%.2f\r\n", step, voltage_v, wall_get_battery_v());
  return false;
}

/* モード6 No.4 吸引の力：吸引の強さを段ごとに上げて、1 段 5 秒ずつ回す（流れは先頭のコメント）。
 * 1 段で上げる電圧は 1.0V だけなので、段のあいだは少しずつ上げなくても、電池の電圧は大きく落ちない */
void adjust_suction_force(void)
{
  for (int step = 1; step <= SUCTION_TEST_STEPS; step++) {
    bool stopped = run_suction_step(step);
    if (stopped) {
      break;
    }
  }
  fan_stop();
  ui_all_off();
  ui_signal_ok();
}

/* ---------------------------------------------------------------------------
 * モード6 No.7 ジャイロの倍率を測る（2026-12-07。流れは先頭のコメント）
 * ------------------------------------------------------------------------- */

/* 何回転したか（turned_deg の大きさ ÷ 360 の整数部分）だけ、LED を 1 から点ける（7 回転より先は 7 個のまま） */
static void show_turn_count(float turned_deg)
{
  if (turned_deg < 0.0f) {
    turned_deg = -turned_deg;
  }
  int turns = (int)(turned_deg / 360.0f);  /* (int) で小数を切り捨てる（3.9 回転なら 3） */
  for (int led = 1; led <= 7; led++) {
    if (led <= turns) {
      led_set(led, true);
    } else {
      led_set(led, false);
    }
  }
}

/* モード6 No.7：ジャイロのゼロ点を測り、手で回した角度を、スイッチが押されるまで数える。押されたときの角度を覚える */
void adjust_gyro_scale(void)
{
  ui_all_off();
  imu_remeasure_offset();  /* 動かさずにゼロ点を測る（約 0.5 秒）。角度は 0 に戻る */
  float start_left_mm = odometry_get_left_distance_mm();    /* 回し始める前の、左右のタイヤの距離を覚えておく */
  float start_right_mm = odometry_get_right_distance_mm();
  while (!ui_switch_pushed()) {
    show_turn_count(imu_get_angle_deg());
    ui_wait_ms(GYRO_SCALE_POLL_MS);
  }
  s_result.kind = RESULT_GYRO_SCALE;
  s_result.target = GYRO_SCALE_TURN_DEG;
  s_result.turned_deg = imu_get_angle_deg();
  s_result.moved_mm = 0.0f;
  s_result.position_error_mm = 0.0f;
  s_result.angle_error_deg = 0.0f;
  s_result.failsafe = false;
  s_result.left_moved_mm = odometry_get_left_distance_mm() - start_left_mm;
  s_result.right_moved_mm = odometry_get_right_distance_mm() - start_right_mm;
  ui_all_off();
  ui_signal_ok();
}

/* ---------------------------------------------------------------------------
 * モード4 No.1〜13 加速度テスト（2026-11-03。流れは先頭のコメント）
 * ------------------------------------------------------------------------- */

/* No. から、加速度テストの加速度 [mm/s²] を決める。表にない No. なら 0 を返す。
 * No.1〜5 は吸引なし、No.6〜13 は吸引あり（2026-11-10 に並べ直した） */
static float accel_test_accel_mm_s2(int number)
{
  /* 吸引なし（タイヤの μ を測る。μ = 滑り始めた加速度 ÷ 9800） */
  if (number == 1) {
    return 2000.0f;
  }
  if (number == 2) {
    return 2500.0f;
  }
  if (number == 3) {
    return 3000.0f;
  }
  if (number == 4) {
    return 3500.0f;
  }
  if (number == 5) {
    return 4000.0f;
  }
  /* 吸引あり */
  if (number == 6) {
    return 4000.0f;
  }
  if (number == 7) {
    return 6000.0f;
  }
  if (number == 8) {
    return 8000.0f;
  }
  if (number == 9) {
    return 10000.0f;
  }
  if (number == 10) {
    return 12000.0f;
  }
  if (number == 11) {
    return 15000.0f;
  }
  if (number == 12) {
    return 18000.0f;
  }
  if (number == 13) {
    return 21000.0f;
  }
  return 0.0f;
}

/* No. で、吸引するかを決める。No.1〜5 は吸引しない */
static bool accel_test_uses_suction(int number)
{
  if (number <= 5) {
    return false;
  }
  return true;
}

/* 加速度テストの結果を覚える（あとでモード7 No.1 で出す） */
static void save_accel_result(float accel_mm_s2, float suction_v, float start_distance_mm, float start_angle_deg)
{
  s_result.kind = RESULT_ACCEL;
  s_result.target = accel_mm_s2;
  s_result.moved_mm = odometry_get_distance_mm() - start_distance_mm;
  s_result.turned_deg = imu_get_angle_deg() - start_angle_deg;
  s_result.position_error_mm = control_get_position_error_mm();
  s_result.angle_error_deg = control_get_angle_error_deg();
  s_result.failsafe = failsafe_is_stopped();
  s_result.suction_v = suction_v;
}

/* モード4 No.1〜13 加速度テスト：No. で決まる加速度で 280mm 走って止まる（No.1〜5 は吸引なし、No.6〜13 は吸引あり） */
void adjust_accel_test(int number)
{
  float accel_mm_s2 = accel_test_accel_mm_s2(number);
  if (accel_mm_s2 <= 0.0f) {
    return;  /* 表にない No.（mode.c で選べないようにしてあるので、ふつうは来ない） */
  }

  /* 1. 吸引を上げて、少し待つ（吸引なしの No.1〜5 では、何もしない） */
  if (accel_test_uses_suction(number)) {
    suction_ramp_up();  /* 0.5 秒かけて吸引を上げる（sys/suction.c） */
    ui_wait_ms(ACCEL_TEST_SUCTION_WAIT_MS);
  }
  float suction_v = fan_get_voltage();

  /* 2. 走るときと同じ状態で、ジャイロのゼロ点を測り直す（吸引ありなら、ファンの揺れがあっても吸ったまま測る） */
  imu_remeasure_offset();
  float start_distance_mm = odometry_get_distance_mm();
  float start_angle_deg = imu_get_angle_deg();

  /* 3. 走る（横の壁に沿う補正は入れない） */
  log_start(ACCEL_TEST_LOG_INTERVAL_MS);
  control_set_wall_control(false);
  control_start();
  trajectory_start_straight(ACCEL_TEST_DISTANCE_MM, ACCEL_TEST_MAX_SPEED_MM_S, 0.0f, accel_mm_s2);
  wait_until_done();
  settle_and_stop();

  /* 4. 吸引を止めて、結果を覚える（フェイルセーフで止まったときは、もう止まっている） */
  fan_stop();
  save_accel_result(accel_mm_s2, suction_v, start_distance_mm, start_angle_deg);
  adjust_print_last_result();  /* ケーブルを挿したまま走らせたときのために、すぐにも出す */
  signal_end();
}

/* ---------------------------------------------------------------------------
 * モード4 No.14・15 モーターの定数を測る（2026-12-15。流れは先頭のコメント）
 * ------------------------------------------------------------------------- */

/* モーターの定数を測るテストの決まり（No. ごとに 1 つ） */
typedef struct {
  float first_voltage_v;   /* 1 段目の電圧 [V] */
  float second_voltage_v;  /* 2 段目の電圧 [V] */
  float switch_mm;         /* 2 段目に上げるまでに進む距離 [mm] */
  bool use_suction;        /* 吸引するか */
  float stop_accel_mm_s2;  /* 止めるときの加速度 [mm/s²] */
} motor_test_setting_t;

/* No. から、テストの決まりを返す。No.14 は吸引なし、No.15 は吸引あり。表にない No. なら、電圧が 0 のものを返す */
static motor_test_setting_t motor_test_setting(int number)
{
  motor_test_setting_t setting;
  setting.first_voltage_v = 0.0f;
  setting.second_voltage_v = 0.0f;
  setting.switch_mm = 0.0f;
  setting.use_suction = false;
  setting.stop_accel_mm_s2 = MOTOR_TEST_STOP_ACCEL_MM_S2;
  if (number == 14) {
    setting.first_voltage_v = 0.4f;
    setting.second_voltage_v = 0.6f;
    setting.switch_mm = 60.0f;
  }
  if (number == 15) {
    setting.first_voltage_v = 0.8f;
    setting.second_voltage_v = 1.2f;
    setting.switch_mm = 70.0f;
    setting.use_suction = true;
    setting.stop_accel_mm_s2 = MOTOR_TEST_STOP_ACCEL_SUCTION_MM_S2;
  }
  return setting;
}

/* 電圧を決めたまま進むのを、やめるか次の段に進むときか（distance_mm 進んだ、時間の上限になった、フェイルセーフで止まった） */
static bool motor_test_step_is_over(float start_distance_mm, float distance_mm, uint32_t start_ms)
{
  if (failsafe_is_stopped()) {
    return true;
  }
  if (odometry_get_distance_mm() - start_distance_mm >= distance_mm) {
    return true;
  }
  if (timebase_get_ms() - start_ms >= MOTOR_TEST_OPEN_MAX_MS) {
    return true;
  }
  return false;
}

/* モード4 No.14・15 モーターの定数を測る：決めた電圧（途中で 1 回上げる）をかけたまま 150mm 進み、そこから制御で止める
 * （流れは先頭のコメント） */
void adjust_motor_test(int number)
{
  motor_test_setting_t setting = motor_test_setting(number);
  if (setting.first_voltage_v <= 0.0f) {
    return;  /* 表にない No.（mode.c で選べないようにしてあるので、ふつうは来ない） */
  }

  /* 1. 吸引を上げて、少し待つ（吸引なしの No.14 では、何もしない） */
  if (setting.use_suction) {
    suction_ramp_up();  /* 0.5 秒かけて吸引を上げる（sys/suction.c） */
    ui_wait_ms(ACCEL_TEST_SUCTION_WAIT_MS);
  }
  float suction_v = fan_get_voltage();

  /* 2. 走るときと同じ状態で、ジャイロのゼロ点を測り直す */
  imu_remeasure_offset();
  float start_distance_mm = odometry_get_distance_mm();
  float start_angle_deg = imu_get_angle_deg();

  /* 3. 電圧を決めたまま進む（横の壁に沿う補正は入れない）。1 段目で switch_mm 進んだら 2 段目に上げ、
   *    150mm 進んだらやめる。休まずに待つ（10ms ずつ待つと、700mm/s では 7mm 進んでしまうので） */
  log_start(MOTOR_TEST_LOG_INTERVAL_MS);
  control_set_wall_control(false);
  control_start();
  uint32_t start_ms = timebase_get_ms();
  control_set_open_loop_forward(true, setting.first_voltage_v);
  while (!motor_test_step_is_over(start_distance_mm, setting.switch_mm, start_ms)) {
  }
  control_set_open_loop_forward(true, setting.second_voltage_v);
  while (!motor_test_step_is_over(start_distance_mm, MOTOR_TEST_OPEN_DISTANCE_MM, start_ms)) {
  }
  s_result.open_loop_ms = timebase_get_ms() - start_ms;
  s_result.open_loop_mm = odometry_get_distance_mm() - start_distance_mm;
  s_result.open_loop_end_mm_s = odometry_get_speed_mm_s();

  /* 4. 今の速さから、制御で止める。先に目標の速さを今の速さに合わせてから、制御に戻す
   *    （ctrl/control.c の「電圧を決めたまま進む」。逆にすると、目標の速さ 0 で急ブレーキがかかる） */
  if (!failsafe_is_stopped()) {
    trajectory_start_stop_from_speed(s_result.open_loop_end_mm_s, setting.stop_accel_mm_s2);
    control_set_open_loop_forward(false, 0.0f);
    wait_until_done();
  }
  settle_and_stop();

  /* 5. 吸引を止めて、結果を覚える（open_loop_* は上で入れた） */
  fan_stop();
  s_result.kind = RESULT_MOTOR;
  s_result.target = setting.first_voltage_v;
  s_result.second_voltage_v = setting.second_voltage_v;
  s_result.moved_mm = odometry_get_distance_mm() - start_distance_mm;
  s_result.turned_deg = imu_get_angle_deg() - start_angle_deg;
  s_result.position_error_mm = control_get_position_error_mm();
  s_result.angle_error_deg = control_get_angle_error_deg();
  s_result.failsafe = failsafe_is_stopped();
  s_result.suction_v = suction_v;
  adjust_print_last_result();  /* ケーブルを挿したまま走らせたときのために、すぐにも出す */
  signal_end();
}
