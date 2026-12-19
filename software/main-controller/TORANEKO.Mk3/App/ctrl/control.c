/*
 * control.c
 * 速度と角度の制御：目標の速さ・向きになるように、モーターにかける電圧を決める
 *
 * ■ 流れ（制御周期 0.5ms ごと。sys/scheduler.c から control_update() が呼ばれる）
 *   1. 目標の速さを 1 周期ぶん進める（ctrl/trajectory.c）
 *   2. 前に進む分の電圧を決める
 *        フィードフォワード：目標の速さ × FF_SPEED + 目標の加速度 × FF_ACCEL（+ 摩擦の分）
 *        フィードバック    ：速さのずれ × SPEED_KP + 位置のずれ × SPEED_KI
 *   3. 向きの分の電圧を決める（直進のときは目標の角速度 0、その場旋回・スラロームのときは ctrl/trajectory.c の目標の角速度）
 *        フィードフォワード：目標の角速度 × FF_TURN + 目標の角加速度 × FF_TURN_ACCEL（その場旋回では + 摩擦の分）
 *                            （2026-12-14 までは、トレッド幅 25mm でタイヤ 1 つの速さ・加速度に直して、2 と同じ係数をかけていた。
 *                            トレッド幅と FF_ACCEL を直してもターンが変わらないように、同じ値を config/ctrl_gains.h に分けた）
 *        フィードバック    ：角速度のずれ × OMEGA_KP + 角度のずれ × ANGLE_KI
 *        角度のずれ ＝ 目標の向き − ジャイロの角度（下の「目標の向き」）
 *      横の壁に沿って走る補正が入っているときは、直進中の目標の角速度に、横の壁からのずれで決めた分を足す
 *      （ずれ × WALL_KP + ずれの変わる速さ × WALL_KD。左の壁に近ければ右へ曲げる）
 *      斜めの補正が入っているときは（斜めの直進。KOGUMA の calWallConrol_NANAME）、前のセンサがしきい値を超えた分で決めた分を足す
 *      （ずれ × DIAG_KP ×（目標の速さ ÷ 1000）。左の柱・壁に近ければ右へ曲げる。下の「斜めの直進」）
 *      横の壁の補正が入っているのに、左右とも使える壁がないとき（斜めの直進では、斜めの補正を入れているのに、柱や壁が
 *      見えていないとき）は、向きを迷路の向きに戻す分を足す（下の「向きを戻す」）
 *   4. 左 = 前に進む分 − 向きの分、右 = 前に進む分 + 向きの分 をモーターにかける
 *      （左回りが + なので、左に向けたいときは右を速く、左を遅くする）
 *   5. 走行ログに 1 行渡す（sys/log.c が、決めた間隔ごとに残す）
 *   6. 次のどれかなら、フェイルセーフで止める（止めたわけは control_get_failsafe_reason()）
 *      - 位置か角度のずれが大きすぎる（すぐに止める）
 *      - 目標の速さより、ずっと遅い（ぶつかった）、または、走っているはずなのにほとんど進んでいない（壁を押している）。
 *        この 2 つは、FAILSAFE_HOLD_MS 続いたら止める（KOGUMA_PORTING.md の F2〜F4）
 * 係数は config/ctrl_gains.h にある。
 *
 * ■ 目標の向き（2026-11-23）
 * 制御を始めたとき（最短走行ならスタート）の向きを 0° として、「機体が向いているはずの向き」を、走り終わるまで 1 つの値で持つ。
 *     目標の向き ＝ 始めたときの向き ＋（目標の角速度 ＋ 補正で足した角速度）を 0.5ms ごとに足していったもの
 * 動作ごとに 0 に戻さない（KOGUMA は動作ごとに 0 に戻す）。なので、ターンで 3° 回り足りなければ、次の直進のあいだも
 * 角度のずれ 3° が残り、ANGLE_KI の分で戻す。斜めの直進なら、目標の向きはちょうど 45°・135° … になっている。
 * 横の壁の補正・斜めの補正・向きを戻す分も目標の向きに足す（壁があるときは、壁で決めた向きを信じる）。
 * ジャイロの角度も、同じ角速度を同じ周期で足した値なので（drv/imu.c）、
 * 目標の向き − ジャイロの角度 は、「目標の角速度 − 測った角速度」を足し合わせた値と同じになる。
 * 制御を始め直したとき（control_restart()。探索で止まったあと）は、そのときの向きを目標の向きにする。
 *
 * ■ 向きを戻す（2026-11-04。斜めは 2026-11-23）
 * 横の壁の補正は、横の位置を直すために向きを少し変える。壁がなくなると、変えた向きがそのまま残り、斜めに進んでしまう
 * （柱のテストで、壁のない区間を 2〜4° 向いたまま走り、壁や柱に当たった）。そこで、縦横の直進で、横の壁の補正を入れて
 * いるのに左右とも使える壁がないときは、目標の向きを「迷路の向き」（基準の向きから 90° ごと）に戻す：
 *     戻す角速度 ＝ −（目標の向き − いちばん近い迷路の向き）× HEADING_HOLD_GAIN ×（目標の速さ ÷ 1000）（上限 HEADING_HOLD_LIMIT_DEG_S）
 * 戻す角速度は目標の向きに足されるので、目標の向きが迷路の向きへ戻り、機体は角度のフィードバック（ANGLE_KI）でそれについていく。
 * 2026-12-14 までは、目標の向きではなくジャイロで測った向きを見ていた。そうすると、ジャイロの向きと目標の向きの差
 * （角度のずれ。これは ANGLE_KI が直す）も一緒に直そうとして、同じずれを 2 か所で直してしまう。
 * 12-08 のログでは、向きを戻しているあいだの角度のずれが 0.1〜0.5°（多いと 1.4°）あり、戻していたずれ（0.2〜1.5°）と
 * 同じくらいだった。大回り・斜めのターンの角度合わせ（control_get_heading_error_45_deg()）も目標の向きで見るので、そろえた。
 * 迷路の向きの基準（下の「基準の向き」）は、今までどおりジャイロの角度で決める（壁に合わせたときに、本当に向いている向きなので）
 * 速さに比例させるのは、向きが戻るまでに進む距離を、速さによらずそろえるため（1000 ÷ HEADING_HOLD_GAIN mm で戻る）。
 * 斜めの直進では、斜めの補正を入れているときは戻さない（2026-12-19 から。前は、柱や壁が見えていないときは戻していたが、
 * 補正で向けた向きを柱と柱のあいだで元に戻してしまい、横にはほとんど戻れていなかった。should_hold_heading() のコメント）。
 * 斜めの補正を切っているとき（ターンの調整）は、下の「壁を見ないで戻す」で戻す。斜めの迷路の向きは、基準の向きから
 * 45° ずらして 90° ごと（45°・135°・−45°・−135°）。
 * 壁を見ないで戻す（control_set_heading_hold_without_walls(true)。ターンの調整。2026-11-23）：ターンの調整は、壁のない
 * 広いところで走るので、横の壁の補正も斜めの補正も切っている。そのときも、最短走行と同じように直進のあいだ向きを戻す
 * （補正を切ったまま、いつも戻す。斜めの補正を入れているときは、斜めでは戻さない）。
 * 基準の向き：
 *   - 制御を始めたときの向き（control_start()。最短走行は、これだけ）
 *   - 壁で姿勢を合わせたとき（前壁合わせ・横壁合わせのあと。ctrl/run.c が control_reset_heading_reference() を呼ぶ）
 *   - 両側の壁が使えて、まん中に近く、横に動いていない状態が HEADING_RESET_DISTANCE_MM 続いたとき
 *     （control_set_heading_auto_reset(true) のときだけ。探索と最短走行で入れる。ジャイロの角度は、たくさん曲がるうちに
 *      誤差がたまり（探索の 8 秒で 2〜3°）、吸引していると止まっていても 1 秒に約 0.14° 流れる（2026-11-04、モード6 No.3）
 *      ので、壁に平行に走れているときの向きを、迷路の向きとみなす）
 * ジャイロの角度は足し合わせた値なので、角速度の細かいゆれ（吸引ファンなど）はほとんど効かない。
 *
 * ■ 斜めの直進（control_set_on_diagonal(true) のあいだ）
 * 横のセンサは斜めの直進では使えない（壁が斜めに並ぶので、まん中の値が決まらない）。そのかわり、前のセンサで柱や壁に
 * 近づいたことを見て、離れるように曲げる（control_set_diag_control(true) のときだけ）。
 * 速さに比例させる（KOGUMA と同じ）のは、同じ角度だけ向きを変えても、速いほど早く横にずれるため。
 * 走行ログの dist_L・dist_R の列には、横の壁までの距離のかわりに、左前・右前のセンサの値をそのまま残す
 * （2026-12-18 から。前は左前・右前から求めた距離。logs/README.md）。斜めの補正のしきい値を決めるため。
 * 最短走行では、斜めのターンの斜めの向きで走る前距離・後距離も、ここに入る（ctrl/run.c の fast_turn()。2026-12-18 から）
 *
 * ■ 前壁合わせ（control_set_front_align(true) のあいだ）
 * 目標の速さ・角速度を、ctrl/trajectory.c ではなく、前の壁からのずれで決める（ctrl/wall_ctrl.c）。
 *   目標の速さ   = −距離のずれ [mm] × ALIGN_SPEED_GAIN（近すぎれば下がる）
 *   目標の角速度 =  向きのずれ [mm] × ALIGN_OMEGA_GAIN（右を向いていれば左へ回す）
 * （2026-12-16 から、ずれはセンサの値ではなく mm。いつ終わるかは ctrl/run.c の run_front_align() が決める）
 * 目標は、ずれから求めた値へ一気には変えず、ALIGN_ACCEL_MM_S2・ALIGN_ALPHA_DEG_S2 の分ずつ近づける（2026-12-16。動きが荒かったため）。
 * あとは、いつもと同じように速さと角速度の制御で電圧を決める。
 * 前センサの値が横の壁の光で大きくなっていると、下がっても距離のずれが減らず、下がり続けてしまう
 * （2026-10-24 の U ターンで 44mm 下がった）。なので、合わせ始めた位置から前後に
 * 前へ ALIGN_FORWARD_LIMIT_MM、後ろへ ALIGN_BACKWARD_LIMIT_MM より遠くへは動かさない（それより先へ動く向きの目標の速さは 0 にする）。
 * 目標の速さを 0 にしているあいだは「端で止めている」とし、control_is_front_align_at_limit() で答える
 * （ctrl/run.c の run_front_align() が、端で止まったまま向きも合っていれば、1.5 秒を待たずにあきらめるのに使う。2026-12-18）。
 * ログの dist_L・dist_R の列には、ふだんは横の壁までの距離 [mm]、前壁合わせのあいだは、
 * 左前・右前のセンサから求めた前の壁までの距離 [mm] を入れる（どれも区画のまん中で 42mm）。
 * 斜め（phase 2）のあいだは、左前・右前のセンサの値をそのまま入れる（mm ではない。下の record_log()）。
 *
 * ■ 電圧を決めたまま進む（control_set_open_loop_forward(true, 電圧) のあいだ。モーターの定数を測るテスト。2026-12-15）
 * 前に進む分の電圧を、目標の速さから決めずに、決めた電圧のままにする。曲がる分（角速度の制御）はふだんどおりなので、まっすぐ進む。
 * モーターに決めた電圧をかけたときに、速さがどう変わるかを走行ログに取り、フィードフォワードの係数を求める（tools/motor_fit.py）。
 * そのあいだは位置のずれを 0 のままにする（目標の速さで走っていないので）。目標の速さは 0 のままなので、
 * フェイルセーフの「目標よりずっと遅い」「進んでいない」も当てはまらない（角度のずれだけ見る）。
 * 制御に戻すときは、先に trajectory_start_stop_from_speed() で、目標の速さを今の速さに合わせてから、false にする
 * （逆にすると、目標の速さ 0 のまま 1 周期だけ制御して、急ブレーキの電圧がかかる）。
 * ログの phase の列は 0（そのほか）にする。
 *
 * ■ ずれの足し合わせ
 * 「速さのずれ × 0.5ms」を足していくと、目標の位置と本当の位置のずれ [mm] になる。
 * 速さのずれだけで電圧を決めると、少し遅れたぶんを取り戻せないので、足し合わせたずれも使う（I の項）。
 * 向きも同じで、角速度のずれだけでなく、角度のずれ（上の「目標の向き」）も使う。
 *
 * ■ 割り込み
 * control_start()・control_stop() はメインの処理から呼ぶ。値を書いているあいだに割り込みが
 * 中途半端な値を使わないように、先に「動いていない」にしてから値を書き、最後に「動いている」にする。
 */
#include "ctrl/control.h"

#include <math.h>

#include "config/ctrl_gains.h"
#include "config/robot_params.h"
#include "ctrl/odometry.h"
#include "ctrl/pillar_pass.h"
#include "ctrl/side_edge.h"
#include "ctrl/trajectory.h"
#include "ctrl/wall_ctrl.h"
#include "drv/fan.h"
#include "drv/imu.h"
#include "drv/irq.h"
#include "drv/motor.h"
#include "drv/wall.h"
#include "sys/failsafe.h"
#include "sys/log.h"

/* 割り込みの中で書き換える（volatile の理由は sys/scheduler.c の先頭のコメント） */
static volatile bool s_running = false;
static volatile float s_position_error_mm = 0.0f;  /* 位置のずれ（速さのずれの足し合わせ） */
static volatile float s_target_heading_deg = 0.0f; /* 目標の向き [deg]（ジャイロの角度と同じ数え方。先頭のコメントの「目標の向き」） */
static volatile float s_angle_error_deg = 0.0f;    /* 角度のずれ [deg]（目標の向き − ジャイロの角度） */
static volatile float s_start_angle_deg = 0.0f;    /* 始めたときの向き */
static volatile float s_left_voltage_v = 0.0f;     /* 最後にかけた電圧（ログ用） */
static volatile float s_right_voltage_v = 0.0f;
static volatile bool s_wall_control = false;        /* 横の壁に沿って走る補正を入れるか */
static volatile bool s_front_align = false;         /* 前壁合わせをしているか */
static volatile float s_align_speed_mm_s = 0.0f;    /* 前壁合わせの目標の速さ（ログ用） */
static volatile float s_align_omega_deg_s = 0.0f;   /* 前壁合わせの目標の角速度（ログ用） */
static volatile float s_align_start_mm = 0.0f;      /* 前壁合わせを始めたときの、走った距離 [mm] */
static volatile bool s_align_at_limit = false;      /* 前壁合わせで、動いてよい距離の端で止めているか（limit_align_distance()） */
static volatile float s_wall_error = 0.0f;          /* 横の壁からのずれ（ゆれを減らしたもの。ログ用） */
static volatile float s_wall_error_rate = 0.0f;     /* ずれの変わる速さ [1/s] */
static volatile float s_wall_omega_deg_s = 0.0f;    /* 補正で曲げた角速度（ログ用） */
static volatile int s_wall_used = 0;                /* 使った壁（ログ用） */
static volatile bool s_wall_error_restart = true;   /* 次の周期で、横の壁からのずれを測り直すか（ターンのあと・走り出し。update_wall_error） */
static volatile bool s_on_diagonal = false;         /* 斜めの直進をしているか（ログの dist_L・dist_R の列に、左前・右前のセンサの値を残す） */
static volatile bool s_diag_control = false;        /* 斜めの補正を入れるか */
static volatile float s_diag_error = 0.0f;          /* 斜めの補正のずれ（+ なら左の柱・壁に近い。ログ用） */
static volatile float s_diag_omega_deg_s = 0.0f;    /* 斜めの補正で曲げた角速度（ログ用） */
static volatile int s_diag_used = 0;                /* しきい値を超えた前のセンサ（0 なし、1 左前、2 右前。ログ用） */
static volatile float s_heading_reference_deg = 0.0f;  /* 迷路の向きの基準（ジャイロの角度。ここから 90° ごとが迷路の向き） */
static volatile bool s_heading_hold_enabled = false;   /* 向きを戻すのを入れるか（探索と最短走行で入れる） */
static volatile bool s_hold_without_walls = false;     /* 補正を切っている直進でも、向きを戻すか（ターンの調整で入れる） */
static volatile bool s_heading_auto_reset = false;     /* 両側の壁が続いたら、基準の向きをリセットするか（探索と最短走行で入れる） */
static volatile float s_both_walls_mm = 0.0f;          /* 両側の壁で、まっすぐ・まん中を走れている状態が続いた距離 [mm] */
static volatile bool s_heading_hold_active = false;    /* 今、向きを戻しているか（ログ用） */
static volatile float s_heading_error_deg = 0.0f;      /* 目標の向きの、迷路の向きからのずれ [deg]（+ なら左を向いている。ログ用） */
static volatile float s_heading_hold_omega_deg_s = 0.0f;  /* 向きを戻すために足した角速度（ログ用） */
static volatile int s_slow_ticks = 0;               /* 「目標よりずっと遅い」が続いた制御周期の数 */
static volatile int s_stall_ticks = 0;              /* 「ほとんど進んでいない」が続いた制御周期の数 */
static volatile bool s_failsafe_relaxed = false;    /* 「目標よりずっと遅い」を、最短走行用のゆるい値で見るか（control_set_failsafe_relaxed()） */
static volatile control_failsafe_reason_t s_failsafe_reason = CONTROL_FAILSAFE_NONE;  /* 最後に止めたわけ */
static volatile bool s_open_loop_forward = false;   /* 前に進む分の電圧を、決めた値のままにしているか（モーターの定数を測る。下の「電圧を決めたまま進む」） */
static volatile float s_open_loop_forward_v = 0.0f; /* そのときの、前に進む分の電圧 [V] */

/* FAILSAFE_HOLD_MS を、制御周期の数にしたもの */
#define FAILSAFE_HOLD_TICKS (FAILSAFE_HOLD_MS * CTRL_FREQ_HZ / 1000)
/* FAST_FAILSAFE_HOLD_MS（最短走行の「目標よりずっと遅い」）を、制御周期の数にしたもの */
#define FAST_FAILSAFE_HOLD_TICKS (FAST_FAILSAFE_HOLD_MS * CTRL_FREQ_HZ / 1000)

#define ALIGN_FRICTION_MIN_SPEED_MM_S 2.0f  /* 前壁合わせで、摩擦の分を足す目標の速さの下限 [mm/s]（前のずれ 約 0.1mm ぶん。forward_friction_ff_v） */
#define ALIGN_TURN_FRICTION_MIN_DEG_S 5.0f  /* 前壁合わせで、回る摩擦の分を足す目標の角速度の下限 [deg/s]（左右の差 約 0.3mm ぶん。turn_voltage。2026-12-16） */

#define WALL_FILTER_RATIO 0.05f  /* ずれのゆれを減らす割合（1 周期で新しい値に 5% 近づける。約 10ms で落ち着く） */

/* control_start()・control_restart() の、共通のところ。今の向きを、まっすぐの向きにする */
static void start_common(void)
{
  trajectory_reset();
  s_position_error_mm = 0.0f;
  s_angle_error_deg = 0.0f;
  s_start_angle_deg = imu_get_angle_deg();
  s_target_heading_deg = s_start_angle_deg;  /* 今の向きを、目標の向きにする（最短走行なら、スタートの向き = 0°） */
  s_both_walls_mm = 0.0f;
  s_wall_error_restart = true;  /* 走り出しは、横の壁からのずれを測り直す（前の走りの値を使わない） */
  wall_ctrl_reset_end_check(odometry_get_distance_mm());
  side_edge_reset();
  pillar_pass_reset();
  s_slow_ticks = 0;
  s_stall_ticks = 0;
  s_failsafe_reason = CONTROL_FAILSAFE_NONE;
  s_open_loop_forward = false;  /* 前の動き（モーターの定数を測るテスト）の設定を残さない */
}

/* 制御を始める（止まっているところから）。今の向きを、まっすぐの向きにする。
 * 今の向きを迷路の向きの基準にし、向きを戻すのと、基準の向きのリセットは切っておく（使うときは、このあとで入れる。ctrl/run.c） */
void control_start(void)
{
  s_running = false;  /* 書いているあいだは、割り込みに使わせない */
  start_common();
  s_heading_reference_deg = s_start_angle_deg;
  s_heading_hold_enabled = false;
  s_hold_without_walls = false;
  s_heading_auto_reset = false;
  s_running = true;   /* 最後に、動いているにする */
}

/* 探索の途中で止まって、また動き出すときに、制御を始め直す（ctrl/run.c）。control_start() と同じだが、
 * 迷路の向きの基準と、向きを戻すかどうかは、そのままにする（止まったときに少し斜めを向いていても、それを基準にしない） */
void control_restart(void)
{
  s_running = false;  /* 書いているあいだは、割り込みに使わせない */
  start_common();
  s_running = true;   /* 最後に、動いているにする */
}

/* 向きを戻す（先頭のコメントの「向きを戻す」）を入れる（true）・入れない（false）。探索と最短走行の発進で入れる（ctrl/run.c） */
void control_set_heading_hold(bool on)
{
  s_heading_hold_enabled = on;
}

/* フェイルセーフの「目標よりずっと遅い」（F2）を、最短走行用のゆるい値（config/ctrl_gains.h の FAST_*）で見る（true）・
 * ふだんの値で見る（false）。最短走行の走っているあいだだけ入れる（sys/shortest.c。2026-12-19） */
void control_set_failsafe_relaxed(bool on)
{
  s_failsafe_relaxed = on;
}

/* 横の壁の補正・斜めの補正を切っている直進でも、向きを戻す（true）・戻さない（false）。
 * ターンの調整の、助走と止まるところの直進で入れる（ctrl/run.c。先頭のコメントの「向きを戻す」） */
void control_set_heading_hold_without_walls(bool on)
{
  s_hold_without_walls = on;
}

/* 横の壁に沿って走る補正を入れる（true）・入れない（false）。探索（ctrl/run.c）で入れる */
void control_set_wall_control(bool on)
{
  s_wall_control = on;
}

/* 斜めの直進をしている（true）・していない（false）。ログの phase を 2 にし、dist_L・dist_R の列に左前・右前のセンサの値を残す（ctrl/run.c） */
void control_set_on_diagonal(bool on)
{
  s_on_diagonal = on;
}

/* 斜めの補正を入れる（true）・入れない（false）。最短走行の斜めの直進（ctrl/run.c）で入れる */
void control_set_diag_control(bool on)
{
  s_diag_control = on;
}

/* 角度 angle_deg（ジャイロの角度か目標の向き。どちらも同じ数え方）の、いちばん近い迷路の向き（基準の向きから 90° ごと）からの
 * ずれ [deg]（−45〜+45°。+ なら左を向いている） */
static float heading_error_from_grid_deg(float angle_deg)
{
  float turned_deg = angle_deg - s_heading_reference_deg;
  float quarter_count = roundf(turned_deg / 90.0f);  /* roundf は、いちばん近い整数にする（math.h） */
  return turned_deg - quarter_count * 90.0f;
}

/* 角度 angle_deg の、今走っている向きの迷路の向きからのずれ [deg]（−45〜+45°。+ なら左を向いている）。
 * 斜めの直進のあいだは、基準の向きから 45° ずらした向き（45°・135° …）を迷路の向きとする */
static float heading_error_now_deg(float angle_deg)
{
  if (s_on_diagonal) {
    /* 45° 引いてから縦横の向きのずれを求めると、45° ずらした向きからのずれになる */
    return heading_error_from_grid_deg(angle_deg - 45.0f);
  }
  return heading_error_from_grid_deg(angle_deg);
}

/* 今の向きを、迷路の向き（90° ごと）とみなして、基準の向きをリセットする。
 * 壁で姿勢を合わせたあとに呼ぶ（ctrl/run.c）。割り込みの中（両側の壁が続いたとき）からも呼ぶ */
void control_reset_heading_reference(void)
{
  /* 普通の処理から呼ばれたときに、読んでから書くまでのあいだに割り込みが同じ変数を書きかえると、その書きかえが
   * 消えてしまう。なので、そのあいだは割り込みを止める（割り込みの中〈両側の壁が続いたとき〉から呼ばれたときも、
   * 止めて戻すだけなので困らない。ほかの割り込みが数行のあいだ待たされるだけ） */
  irq_disable();
  float angle_deg = imu_get_angle_deg();
  /* 今の向きのずれの分だけ基準を動かすと、今の向きのずれが 0 になる（90° ごとの数は変わらない） */
  s_heading_reference_deg = s_heading_reference_deg + heading_error_from_grid_deg(angle_deg);
  irq_enable();
}

/* 今の目標の向きの、いちばん近い迷路の向き（基準の向きから 45° ごと。縦横と斜め）からのずれ [deg]（+ なら左を向いている）。
 * 大回り・斜めのターンを始めるときに、曲がる角度をこの分だけ直して、ターンが迷路の向きでちょうど終わるようにする（ctrl/run.c）。
 * KOGUMA-Mk4 の App/ctrl/control.c の control_get_heading_error_45_deg() から持ってきた（2026-12-07）。
 * Mk4 はジャイロの角度で見るが、ToraNeko は目標の向きで見る。ジャイロの角度と目標の向きの差（角度のずれ）は、
 * 角度のフィードバック（ANGLE_KI）がこれから直すので、ジャイロで見ると、その分を二重に直してしまうため。
 * 目標の向きで見ると、ターンのあとの目標の向きがちょうど迷路の向きになり、機体はフィードバックでそこへ向く */
float control_get_heading_error_45_deg(void)
{
  float turned_deg = s_target_heading_deg - s_heading_reference_deg;
  float eighth_count = roundf(turned_deg / 45.0f);  /* roundf は、いちばん近い整数にする（math.h） */
  return turned_deg - eighth_count * 45.0f;
}

/* 迷路の向きの基準を、angle_deg だけ回す（+ なら左へ）。斜めに置いて始めるとき（ターンの調整）に、
 * 置いた向きを「迷路の北」ではなく「斜め」とするために使う（ctrl/run.c） */
void control_turn_heading_reference(float angle_deg)
{
  irq_disable();  /* 割り込みも書きかえる変数なので、読んでから書くまで割り込みを止める（control_reset_heading_reference() と同じ） */
  s_heading_reference_deg = s_heading_reference_deg + angle_deg;
  irq_enable();
}

/* 両側の壁が続いたら、基準の向きをリセットする（true）・しない（false）。探索と最短走行で入れる（ctrl/run.c） */
void control_set_heading_auto_reset(bool on)
{
  s_heading_auto_reset = on;
  s_both_walls_mm = 0.0f;
}

/* 前壁合わせを始める（true）・やめる（false）。止まっているときに使う（ctrl/run.c） */
void control_set_front_align(bool on)
{
  /* 割り込みが使う前に、始めた位置を書いておく（そのあとで「合わせている」にする） */
  s_align_start_mm = odometry_get_distance_mm();
  s_align_speed_mm_s = 0.0f;   /* 止まっているところから、少しずつ目標を上げる（update_align_target()） */
  s_align_omega_deg_s = 0.0f;
  s_align_at_limit = false;
  s_front_align = on;
}

/* 前壁合わせで、動いてよい距離の端で止めているか（その先へ動きたいのに、目標の速さを 0 にしているか）。ctrl/run.c が使う */
bool control_is_front_align_at_limit(void)
{
  return s_align_at_limit;
}

/* value を -limit〜limit の中にする */
static float limit_value(float value, float limit)
{
  if (value > limit) {
    return limit;
  }
  if (value < -limit) {
    return -limit;
  }
  return value;
}

/* 前壁合わせで、合わせ始めた位置から前へ ALIGN_FORWARD_LIMIT_MM、後ろへ ALIGN_BACKWARD_LIMIT_MM より先へ動く向きなら、
 * 目標の速さを 0 にする */
static float limit_align_distance(float speed_mm_s)
{
  float moved_mm = odometry_get_distance_mm() - s_align_start_mm;
  if (moved_mm >= ALIGN_FORWARD_LIMIT_MM && speed_mm_s > 0.0f) {
    return 0.0f;
  }
  if (moved_mm <= -ALIGN_BACKWARD_LIMIT_MM && speed_mm_s < 0.0f) {
    return 0.0f;
  }
  return speed_mm_s;
}

/* current を goal へ近づける。1 回に動かすのは max_step まで（目標を少しずつ変えるのに使う） */
static float move_toward(float current, float goal, float max_step)
{
  if (goal > current + max_step) {
    return current + max_step;
  }
  if (goal < current - max_step) {
    return current - max_step;
  }
  return goal;
}

/* 前壁合わせの、目標の速さと角速度を、前の壁からのずれで決める。
 * ずれから求めた値へ、1 周期に ALIGN_ACCEL_MM_S2・ALIGN_ALPHA_DEG_S2 の分だけ近づける（急に変えると、動きが荒くなるため） */
static void update_align_target(void)
{
  float speed_mm_s = -wall_ctrl_get_front_distance_error() * ALIGN_SPEED_GAIN;
  float omega_deg_s = wall_ctrl_get_front_angle_error() * ALIGN_OMEGA_GAIN;
  speed_mm_s = limit_value(speed_mm_s, ALIGN_SPEED_LIMIT_MM_S);
  /* 端で止めたか：動きたい速さがあるのに、limit_align_distance() で 0 にされたら、端で止めている */
  float limited_mm_s = limit_align_distance(speed_mm_s);
  if (speed_mm_s != 0.0f && limited_mm_s == 0.0f) {
    s_align_at_limit = true;
  } else {
    s_align_at_limit = false;
  }
  speed_mm_s = limited_mm_s;
  omega_deg_s = limit_value(omega_deg_s, ALIGN_OMEGA_LIMIT_DEG_S);
  s_align_speed_mm_s = move_toward(s_align_speed_mm_s, speed_mm_s, ALIGN_ACCEL_MM_S2 * CTRL_PERIOD_S);
  s_align_omega_deg_s = move_toward(s_align_omega_deg_s, omega_deg_s, ALIGN_ALPHA_DEG_S2 * CTRL_PERIOD_S);
}

/* 今の目標の速さ [mm/s]（前壁合わせのあいだは、前の壁で決めた値） */
static float target_speed_mm_s(void)
{
  if (s_front_align) {
    return s_align_speed_mm_s;
  }
  return trajectory_get_speed_mm_s();
}

/* 今の目標の角速度 [deg/s] */
static float target_omega_deg_s(void)
{
  if (s_front_align) {
    return s_align_omega_deg_s;
  }
  return trajectory_get_omega_deg_s();
}

/* 今の目標の加速度 [mm/s²]・角加速度 [deg/s²]（前壁合わせのあいだは 0） */
static float target_accel_mm_s2(void)
{
  if (s_front_align) {
    return 0.0f;
  }
  return trajectory_get_accel_mm_s2();
}

static float target_alpha_deg_s2(void)
{
  if (s_front_align) {
    return 0.0f;
  }
  return trajectory_get_alpha_deg_s2();
}

/* 制御をやめて、モーターを止める */
void control_stop(void)
{
  s_running = false;
  motor_stop();
}

/* on が true なら、前に進む分の電圧を voltage_v のままにする（上の「電圧を決めたまま進む」）。false なら、ふだんの制御に戻す。
 * モーターの定数を測るテスト（sys/adjust.c の adjust_motor_test()）だけで使う。control_start() で false に戻る */
void control_set_open_loop_forward(bool on, float voltage_v)
{
  /* 先に電圧を書いてから切り替える（割り込みが、前の電圧のまま切り替わった状態を読まないように。どちらも volatile なので、
   * 書く順番は入れかわらない） */
  s_open_loop_forward_v = voltage_v;
  s_open_loop_forward = on;
}

/* 制御の途中か */
bool control_is_running(void)
{
  return s_running;
}

/* 摩擦の分の電圧 [V]。目標の速さが + なら +friction_v、- なら -friction_v、0 なら 0 */
static float friction_voltage(float speed_mm_s, float friction_v)
{
  if (speed_mm_s > 0.0f) {
    return friction_v;
  }
  if (speed_mm_s < 0.0f) {
    return -friction_v;
  }
  return 0.0f;
}

/* 前に進むときの、摩擦の分の電圧の大きさ [V]。吸引しているときは、吸引で増えた摩擦の分を足す */
static float forward_friction_v(void)
{
  float friction_v = FF_FRICTION_V;
  if (fan_get_voltage() > 0.0f) {
    friction_v = friction_v + FF_SUCTION_FRICTION_V;
  }
  return friction_v;
}

/* 前に進む分の、摩擦の分の電圧 [V]。前壁合わせのあいだは、目標の速さが ALIGN_FRICTION_MIN_SPEED_MM_S より小さいときは足さない。
 * 合わせ終わりのあたりでは、目標の速さが 0 のまわりで + と − を行き来するので、摩擦の分も ±0.15V（吸引中は ±0.45V）で
 * 入れ替わり、機体がガタついていた。ただし、全部やめると、1mm くらいのずれを直す力が静止摩擦に負けて残るので、
 * 動かしたいときは足す（2026-12-13 の見直し） */
static float forward_friction_ff_v(float target_speed_mm_s)
{
  if (s_front_align && fabsf(target_speed_mm_s) < ALIGN_FRICTION_MIN_SPEED_MM_S) {
    return 0.0f;
  }
  return friction_voltage(target_speed_mm_s, forward_friction_v());
}

/* 前に進む分の電圧 [V] を決める */
static float forward_voltage(void)
{
  if (s_open_loop_forward) {
    /* 電圧を決めたまま進む（モーターの定数を測るテスト）。目標の速さで走っていないので、位置のずれは足さずに 0 のままにする
     * （制御に戻したときに、0 から始めるため） */
    s_position_error_mm = 0.0f;
    return s_open_loop_forward_v;
  }
  float target_mm_s = target_speed_mm_s();
  float speed_error_mm_s = target_mm_s - odometry_get_speed_mm_s();
  s_position_error_mm = s_position_error_mm + speed_error_mm_s * CTRL_PERIOD_S;

  float feedforward_v = target_mm_s * FF_SPEED_V_PER_MM_S
                      + target_accel_mm_s2() * FF_ACCEL_V_PER_MM_S2
                      + forward_friction_ff_v(target_mm_s);

  float feedback_v = speed_error_mm_s * SPEED_KP + s_position_error_mm * SPEED_KI;
  return feedforward_v + feedback_v;
}

/* 横の壁からのずれを読み、ゆれを減らして、変わる速さも求める。使う壁が変わったときは、そこから測り直す
 * （壁が急に見えたり見えなくなったりしたときに、変わる速さが大きく出ないように）。
 * 直進でないとき（ターン・その場旋回）も測り直す。曲がっているあいだは、横のセンサが壁をなめて、ずれが大きく動くので、
 * それを直進に持ち込むと、ターンを抜けた最初の周期に D の分が上限（45deg/s）まで振り切れていたため
 * （2026-12-13 の見直し。logs/20261104-214500_log.txt の t=7.672 で wall_d 91.9・w_target −45） */
static void update_wall_error(void)
{
  float raw_error = wall_ctrl_get_side_error();
  int used = wall_ctrl_get_side_walls_used();
  if (trajectory_get_kind() != TRAJECTORY_STRAIGHT) {
    s_wall_error_restart = true;
  }
  if (used != s_wall_used || s_wall_error_restart) {
    s_wall_used = used;
    s_wall_error = raw_error;
    s_wall_error_rate = 0.0f;
    s_wall_error_restart = false;
    return;
  }
  float last_error = s_wall_error;
  s_wall_error = s_wall_error + (raw_error - s_wall_error) * WALL_FILTER_RATIO;
  s_wall_error_rate = (s_wall_error - last_error) / CTRL_PERIOD_S;
}

/* 横の壁に沿って走る補正で、目標の角速度に足す分 [deg/s]（+ なら左へ曲げる）。
 * 補正を入れていないとき、直進でないとき、遅いときは 0 */
static float wall_omega_deg_s(void)
{
  update_wall_error();
  if (!s_wall_control || trajectory_get_kind() != TRAJECTORY_STRAIGHT
      || trajectory_get_speed_mm_s() < WALL_CONTROL_MIN_SPEED_MM_S) {
    s_wall_omega_deg_s = 0.0f;
    return 0.0f;
  }
  float omega_deg_s = -(s_wall_error * WALL_KP + s_wall_error_rate * WALL_KD);  /* 左の壁に近い（+）なら右（-）へ */
  if (omega_deg_s > WALL_OMEGA_LIMIT_DEG_S) {
    omega_deg_s = WALL_OMEGA_LIMIT_DEG_S;
  }
  if (omega_deg_s < -WALL_OMEGA_LIMIT_DEG_S) {
    omega_deg_s = -WALL_OMEGA_LIMIT_DEG_S;
  }
  s_wall_omega_deg_s = omega_deg_s;
  return omega_deg_s;
}

/* 両側の壁で、まっすぐ・まん中を走れている状態が HEADING_RESET_DISTANCE_MM 続いたら、基準の向きをリセットする
 * （control_set_heading_auto_reset(true) のときだけ。先頭のコメントの「向きを戻す」） */
static void update_heading_auto_reset(void)
{
  if (!s_heading_auto_reset) {
    return;
  }
  bool straight_and_centered = s_wall_control && trajectory_get_kind() == TRAJECTORY_STRAIGHT && s_wall_used == 3
                               && fabsf(s_wall_error) < HEADING_RESET_WALL_ERROR_MAX
                               && fabsf(s_wall_error_rate) < HEADING_RESET_WALL_RATE_MAX;
  if (!straight_and_centered) {
    s_both_walls_mm = 0.0f;
    return;
  }
  s_both_walls_mm = s_both_walls_mm + odometry_get_speed_mm_s() * CTRL_PERIOD_S;
  if (s_both_walls_mm >= HEADING_RESET_DISTANCE_MM) {
    control_reset_heading_reference();
    s_both_walls_mm = 0.0f;
  }
}

/* 今、向きを戻すときか（先頭のコメントの「向きを戻す」）。使える壁（s_wall_used）と、斜めの補正で使ったセンサ（s_diag_used）を
 * 決めてから呼ぶ */
static bool should_hold_heading(float speed_mm_s)
{
  if (!s_heading_hold_enabled || s_front_align) {
    return false;
  }
  if (trajectory_get_kind() != TRAJECTORY_STRAIGHT || speed_mm_s < WALL_CONTROL_MIN_SPEED_MM_S) {
    return false;
  }
  if (s_on_diagonal) {
    if (s_diag_control) {
      /* 斜めの補正を入れている：戻さない（2026-12-19。作者の了承）。
       * 前は「柱や壁が見えていないときだけ戻す」にしていたが、モード3 No.9 で、左の柱で右へ 2〜3° 向けても、柱が見えなく
       * なった瞬間に 45deg/s で元の向きに戻してしまい、横にはほとんど戻れず、次の左の柱にまた近づいていた
       * （logs/20261219-160954・161029・161059）。斜めでは柱が 63.6mm ごとに左右交互に見えるので、補正で向けた向きを残して、
       * 反対側の柱に押し返してもらう（KOGUMA と同じく、左右の柱の押し合いでまん中に寄せる）。柱が見えないあいだは、
       * ジャイロで向きを保つだけ */
      return false;
    }
    /* 斜めの補正を切っている：壁を見ないで戻すとき（ターンの調整）だけ */
    return s_hold_without_walls;
  }
  if (s_wall_control) {
    /* 横の壁の補正を入れている：左右とも使える壁がないときだけ */
    return s_wall_used == 0;
  }
  /* 横の壁の補正を切っている：壁を見ないで戻すとき（ターンの調整）だけ */
  return s_hold_without_walls;
}

/* 向きを戻すために、目標の角速度に足す分 [deg/s]（+ なら左へ曲げる。先頭のコメントの「向きを戻す」）。
 * 戻すときでなければ 0 */
static float heading_hold_omega_deg_s(void)
{
  float speed_mm_s = trajectory_get_speed_mm_s();
  /* ジャイロの角度ではなく、目標の向きのずれを見る（先頭のコメントの「向きを戻す」。2026-12-14） */
  s_heading_error_deg = heading_error_now_deg(s_target_heading_deg);
  s_heading_hold_active = should_hold_heading(speed_mm_s);
  if (!s_heading_hold_active) {
    s_heading_hold_omega_deg_s = 0.0f;
    return 0.0f;
  }
  float omega_deg_s = -s_heading_error_deg * HEADING_HOLD_GAIN * (speed_mm_s / 1000.0f);  /* 左を向いている（+）なら右（-）へ */
  if (omega_deg_s > HEADING_HOLD_LIMIT_DEG_S) {
    omega_deg_s = HEADING_HOLD_LIMIT_DEG_S;
  }
  if (omega_deg_s < -HEADING_HOLD_LIMIT_DEG_S) {
    omega_deg_s = -HEADING_HOLD_LIMIT_DEG_S;
  }
  s_heading_hold_omega_deg_s = omega_deg_s;
  return omega_deg_s;
}

/* 斜めの補正で、目標の角速度に足す分 [deg/s]（+ なら左へ曲げる）。
 * 補正を入れていないとき、直進でないとき、遅いときは 0 */
static float diag_omega_deg_s(void)
{
  s_diag_error = wall_ctrl_get_diag_error();
  s_diag_used = wall_ctrl_get_diag_used();
  float speed_mm_s = trajectory_get_speed_mm_s();
  if (!s_diag_control || trajectory_get_kind() != TRAJECTORY_STRAIGHT || speed_mm_s < WALL_CONTROL_MIN_SPEED_MM_S) {
    s_diag_omega_deg_s = 0.0f;
    return 0.0f;
  }
  float omega_deg_s = -s_diag_error * DIAG_KP * (speed_mm_s / 1000.0f);  /* 左の柱・壁に近い（+）なら右（-）へ */
  if (omega_deg_s > DIAG_OMEGA_LIMIT_DEG_S) {
    omega_deg_s = DIAG_OMEGA_LIMIT_DEG_S;
  }
  if (omega_deg_s < -DIAG_OMEGA_LIMIT_DEG_S) {
    omega_deg_s = -DIAG_OMEGA_LIMIT_DEG_S;
  }
  s_diag_omega_deg_s = omega_deg_s;
  return omega_deg_s;
}

/* 向きの分の電圧 [V] を決める（+ なら左に向ける。右のタイヤに +、左のタイヤに - でかける） */
static float turn_voltage(void)
{
  float target_deg_s = target_omega_deg_s();
  /* 横の壁の補正・斜めの補正・向きを戻す分（同時には入らない。向きを戻すのは、使える壁や柱がないときだけ）。
   * wall_omega_deg_s() が使える壁（s_wall_used）を、diag_omega_deg_s() が使ったセンサ（s_diag_used）を決めるので、
   * 向きを戻す分より先に、1 行ずつ順に呼ぶ */
  float wall_deg_s = wall_omega_deg_s();
  float diag_deg_s = diag_omega_deg_s();
  float hold_deg_s = heading_hold_omega_deg_s();
  float correction_deg_s = wall_deg_s + diag_deg_s + hold_deg_s;
  update_heading_auto_reset();

  /* 目標の向きを、この周期の目標の角速度（補正も入れたもの）の分だけ進める（先頭のコメントの「目標の向き」） */
  float omega_with_correction_deg_s = target_deg_s + correction_deg_s;
  s_target_heading_deg = s_target_heading_deg + omega_with_correction_deg_s * CTRL_PERIOD_S;
  s_angle_error_deg = s_target_heading_deg - imu_get_angle_deg();
  float omega_error_deg_s = omega_with_correction_deg_s - imu_get_gyro_z_dps();

  /* 目標の角速度・角加速度に、そのまま係数をかける（config/ctrl_gains.h の FF_TURN_V_PER_DEG_S・FF_TURN_ACCEL_V_PER_DEG_S2。
   * 2026-12-14 までの「トレッド幅 25mm でタイヤの速さ・加速度に直して FF_SPEED・FF_ACCEL をかける」と同じ値） */
  float feedforward_v = target_deg_s * FF_TURN_V_PER_DEG_S
                      + target_alpha_deg_s2() * FF_TURN_ACCEL_V_PER_DEG_S2;
  /* 摩擦の分は、その場旋回のときだけ足す（左右のタイヤが逆に回り、床をこするので摩擦が大きい）。
   * スラロームでは左右とも前に回っていて、摩擦の分は前に進む分（forward_voltage）に入っている */
  /* 前壁合わせのあいだは足さない（目標の動きは止まっていて、trajectory_get_kind() は前の動き〈その場旋回など〉のまま残っているため。
   * 2026-12-13 の見直し。logs/20261110-203956_log.txt の t=3.58〜4.06 秒で、volt_L と volt_R が逆向きに ±0.2〜0.4V 行き来していた） */
  if (trajectory_get_kind() == TRAJECTORY_PIVOT && !s_front_align) {
    feedforward_v = feedforward_v + friction_voltage(target_deg_s, FF_TURN_FRICTION_V);  /* 向き（+ か - か）だけを見る */
  }
  /* 前壁合わせで向きを直すときは、目標の角速度が ALIGN_TURN_FRICTION_MIN_DEG_S より大きいときだけ、回る摩擦の分を足す（2026-12-16）。
   * 足さないと、小さい角速度では静止摩擦に負けて回らず、向きのずれが残ったまま終わっていた。0 のまわりでは足さない
   * （+ と − で入れ替わってガタつかないように。前に進む分の ALIGN_FRICTION_MIN_SPEED_MM_S と同じ考え方） */
  if (s_front_align && fabsf(target_deg_s) >= ALIGN_TURN_FRICTION_MIN_DEG_S) {
    feedforward_v = feedforward_v + friction_voltage(target_deg_s, FF_TURN_FRICTION_V);
  }
  /* 吸引しながらスラロームで曲がるときは、タイヤが横にこすれる分を足す（config/ctrl_gains.h の FF_SUCTION_SLALOM_V_PER_DEG_S） */
  if (trajectory_get_kind() == TRAJECTORY_SLALOM && fan_get_voltage() > 0.0f) {
    feedforward_v = feedforward_v + target_deg_s * FF_SUCTION_SLALOM_V_PER_DEG_S;
  }

  float feedback_v = omega_error_deg_s * OMEGA_KP + s_angle_error_deg * ANGLE_KI;
  return feedforward_v + feedback_v;
}

/* 走行ログに、今の値を 1 行渡す */
static void record_log(void)
{
  log_values_t values = {0};  /* {0} で、全部の値を 0 にしてから入れる（入れない列は 0 のまま） */
  values.distance_mm = odometry_get_distance_mm();
  values.speed_mm_s = odometry_get_speed_mm_s();
  values.speed_target_mm_s = target_speed_mm_s();
  values.omega_deg_s = imu_get_gyro_z_dps();
  values.omega_target_deg_s = target_omega_deg_s() + s_wall_omega_deg_s + s_diag_omega_deg_s + s_heading_hold_omega_deg_s;
  values.wall_used = s_wall_used;
  values.suction_v = fan_get_voltage();
  values.wall_error = s_wall_error;
  values.wall_p = s_wall_error * WALL_KP;
  values.wall_d = s_wall_error_rate * WALL_KD;
  if (s_heading_hold_active) {
    /* 向きを戻しているあいだは、wall_err の列に目標の向きの、迷路の向きからのずれ [deg]、wall_p の列に戻す角速度（+ なら右へ）を入れる
     * （logs/README.md。横の壁の補正は入っていないので、その列はあいている）。
     * 横の壁の値を入れたあとで書く（2026-11-23 まで、先に書いていたので、横の壁の値で上書きされて 0 になっていた） */
    values.wall_error = s_heading_error_deg;
    values.wall_p = -s_heading_hold_omega_deg_s;
    values.wall_d = 0.0f;
    values.wall_used = 0;  /* 向きを戻している行は wall が 0（logs/README.md。ターンの調整では、壁が見えていても戻すため） */
  }
  values.angle_deg = imu_get_angle_deg() - s_start_angle_deg;
  values.angle_target_deg = s_target_heading_deg - s_start_angle_deg;  /* 目標の向き（angle の列と同じく、始めたときを 0°） */
  values.left_speed_mm_s = odometry_get_left_speed_mm_s();    /* 左右のタイヤの速さ（滑ったのか、電圧が足りなかったのかを見る） */
  values.right_speed_mm_s = odometry_get_right_speed_mm_s();
  values.sensor_left = wall_ctrl_get_left();
  values.sensor_right = wall_ctrl_get_right();
  values.voltage_left_v = s_left_voltage_v;
  values.voltage_right_v = s_right_voltage_v;
  values.battery_v = wall_get_battery_v();
  values.accel_y_mm_s2 = imu_get_accel_y_mps2() * 1000.0f;  /* 前後の加速度。m/s² を mm/s² に直す */
  values.wall_dist_left_mm = wall_ctrl_get_left_mm();    /* 横の壁までの距離 [mm]（区画のまん中で 42） */
  values.wall_dist_right_mm = wall_ctrl_get_right_mm();
  if (s_open_loop_forward) {
    values.phase = LOG_PHASE_OTHER;  /* 電圧を決めたまま進んでいる行（モーターの定数を測るテスト）。tools/motor_fit.py がこの行を使う */
  } else if (s_front_align) {
    values.phase = LOG_PHASE_ALIGN;
    values.wall_dist_left_mm = wall_ctrl_get_align_front_left_mm();    /* 前壁合わせのあいだは、dist_L の列に、前壁合わせで見ている左前の距離 */
    values.wall_dist_right_mm = wall_ctrl_get_align_front_right_mm();  /* dist_R の列に、右前の距離 */
  } else if (s_on_diagonal) {
    /* 斜めの直進のあいだは、横の壁の列に、斜めの補正の値を入れる（logs/README.md） */
    values.phase = LOG_PHASE_DIAG;
    /* sensor_L・sensor_R の列は、横のセンサの値のまま（2026-12-18 から。前は左前・右前の値を入れていた）。
     * 斜めの直進のあいだに、横のセンサで柱がどう見えるかを見るため（ctrl/pillar_pass.c） */
    /* dist_L・dist_R の列には、左前・右前のセンサの値を、距離に直さずそのまま入れる（2026-12-18 から。前は距離 [mm]）。
     * 距離の表は 109mm より遠い（左前 576・右前 920 より小さい値）と、どれも 109 になってしまい、
     * 柱を少しだけ見たときの値が残らないため。斜めの補正のしきい値を決めるのに使う（logs/README.md）。
     * ログには 0.1 きざみの整数で残すので（sys/log.c の SCALE_DIST）、3276 より大きい値は 3276 になる（柱に当たりそうなときだけ） */
    values.wall_dist_left_mm = wall_ctrl_get_front_left();
    values.wall_dist_right_mm = wall_ctrl_get_front_right();
    /* 向きを戻しているあいだは、上で入れた向きの値（wall は 0）をそのまま残す（そのとき斜めの補正は 0） */
    if (!s_heading_hold_active) {
      values.wall_used = s_diag_used;
      values.wall_error = s_diag_error;
      values.wall_p = -s_diag_omega_deg_s;  /* 曲げた角速度（横の壁の補正の P 項と同じ向き。+ なら右へ曲げた） */
      values.wall_d = 0.0f;
    }
  } else if (trajectory_get_kind() == TRAJECTORY_PIVOT) {
    values.phase = LOG_PHASE_PIVOT;
  } else if (trajectory_get_kind() == TRAJECTORY_SLALOM) {
    values.phase = LOG_PHASE_TURN;
    /* スラロームのあいだは、横壁制御の P 項・D 項の列（ターン中は補正に使っていない）に、IMU の横の加速度 X [m/s²] を入れる
     * （wall_p と wall_out の列。wall_d は 0。logs/README.md）。2026-12-14 から。
     * 横の加速度 ÷ 角速度 [rad/s] が、床の上の本当の速さになる。エンコーダの速さとくらべて、大回り 180° が内側を回るのは
     * タイヤが空回りしているからかを確かめる（config/turn_params.h のコメント。計算は tools/turn_speed.py） */
    values.wall_p = imu_get_accel_x_mps2();
    values.wall_d = 0.0f;
  } else {
    values.phase = LOG_PHASE_STRAIGHT;
  }
  log_record(values);
}

/* condition が続いた制御周期の数を数える（当てはまらなければ 0 に戻す）。hold_ticks に届いたら true */
static bool held_long_enough(bool condition, volatile int *ticks, int hold_ticks)
{
  /* ticks は「数を入れておく変数の場所」。2 つの異常で、同じ数え方を使い回すため */
  if (!condition) {
    *ticks = 0;
    return false;
  }
  *ticks = *ticks + 1;
  if (*ticks >= hold_ticks) {
    return true;
  }
  return false;
}

/* 目標の速さより、測った速さがずっと遅いか（F2。ぶつかった）。
 * 後ろへ進むとき（目標の速さが負）は、引き算が負になるので見ない。後ろへ下がるのは、お尻を後ろの壁に押し当てる動き
 * （ctrl/run.c の run_search_back_to_wall()。わざと壁を押すため、見ると押し当てたところで止まってしまう）と、
 * 前壁合わせで前の壁に近すぎて少し下がるとき（update_align_target() の目標の速さが負になる）。どちらも、この見分けは効かない */
static bool is_much_slower(void)
{
  float drop_mm_s = target_speed_mm_s() - odometry_get_speed_mm_s();
  float limit_mm_s = SPEED_DROP_LIMIT_MM_S;
  if (s_failsafe_relaxed) {
    limit_mm_s = FAST_SPEED_DROP_LIMIT_MM_S;  /* 最短走行のあいだは、ゆるくする */
  }
  if (drop_mm_s > limit_mm_s) {
    return true;
  }
  return false;
}

/* 加速も減速もせずに走っているはずなのに、ほとんど進んでいないか（F3。壁を押し続けている） */
static bool is_stalled(void)
{
  if (target_accel_mm_s2() != 0.0f) {
    return false;  /* 速くしている・遅くしているところは、遅れて当たり前なので見ない */
  }
  if (target_speed_mm_s() < STALL_TARGET_MIN_MM_S) {
    return false;
  }
  if (odometry_get_speed_mm_s() < STALL_SPEED_MAX_MM_S) {
    return true;
  }
  return false;
}

/* 止めるわけがあれば、そのわけを返す（なければ CONTROL_FAILSAFE_NONE）。制御周期ごとに 1 回呼ぶ */
static control_failsafe_reason_t find_failsafe_reason(void)
{
  if (s_position_error_mm > POSITION_ERROR_LIMIT_MM || s_position_error_mm < -POSITION_ERROR_LIMIT_MM) {
    return CONTROL_FAILSAFE_POSITION;
  }
  if (s_angle_error_deg > ANGLE_ERROR_LIMIT_DEG || s_angle_error_deg < -ANGLE_ERROR_LIMIT_DEG) {
    return CONTROL_FAILSAFE_ANGLE;
  }
  /* 2 つとも毎回数える（片方が当てはまっても、もう片方の数を続けて数えるため） */
  int slow_hold_ticks = FAILSAFE_HOLD_TICKS;
  if (s_failsafe_relaxed) {
    slow_hold_ticks = FAST_FAILSAFE_HOLD_TICKS;  /* 最短走行のあいだは、長く続いたときだけ止める */
  }
  bool slow = held_long_enough(is_much_slower(), &s_slow_ticks, slow_hold_ticks);
  bool stalled = held_long_enough(is_stalled(), &s_stall_ticks, FAILSAFE_HOLD_TICKS);
  if (slow) {
    return CONTROL_FAILSAFE_SLOW;
  }
  if (stalled) {
    return CONTROL_FAILSAFE_STALL;
  }
  return CONTROL_FAILSAFE_NONE;
}

/* 最後にフェイルセーフで止めたわけ（モード7 No.1 で出す） */
control_failsafe_reason_t control_get_failsafe_reason(void)
{
  return s_failsafe_reason;
}

/* 制御周期ごとに呼ぶ（流れは先頭のコメント）。制御の途中でなければ何もしない */
void control_update(void)
{
  if (!s_running) {
    return;
  }
  if (failsafe_is_stopped()) {
    s_running = false;  /* どこかでフェイルセーフになったら、制御もやめる（モーターは failsafe_stop() が止めている） */
    return;
  }

  if (s_front_align) {
    update_align_target();  /* 前壁合わせのあいだは、目標を前の壁で決める */
  } else {
    trajectory_update();
  }
  wall_ctrl_update_end_check(odometry_get_distance_mm());  /* 壁の終わりの見分け（ctrl/wall_ctrl.c） */
  /* 壁の終わり・柱の端を見つける（ctrl/side_edge.c）。縦横の直進のときだけ（ターン・その場旋回・斜めの直進・前壁合わせのあいだは、
   * 覚えた値を捨てる） */
  bool orthogonal_straight = trajectory_get_kind() == TRAJECTORY_STRAIGHT && !s_on_diagonal && !s_front_align;
  side_edge_update(odometry_get_distance_mm(), wall_ctrl_get_left(), wall_ctrl_get_right(), orthogonal_straight);
  /* 柱の横を通りすぎたところを見つける（ctrl/pillar_pass.c）。斜めから入るターンの前に、曲がる側の柱を見るため。
   * スラロームで曲がっているあいだは、通りすぎたとはしない */
  bool is_turning = trajectory_get_kind() == TRAJECTORY_SLALOM;
  pillar_pass_update(odometry_get_distance_mm(), wall_ctrl_get_left(), wall_ctrl_get_right(), is_turning);
  float forward_v = forward_voltage();
  float turn_v = turn_voltage();
  s_left_voltage_v = forward_v - turn_v;
  s_right_voltage_v = forward_v + turn_v;
  motor_set_voltage(s_left_voltage_v, s_right_voltage_v);
  record_log();

  control_failsafe_reason_t reason = find_failsafe_reason();
  if (reason != CONTROL_FAILSAFE_NONE) {
    s_failsafe_reason = reason;
    s_running = false;
    failsafe_stop();  /* モーターを止めて、フェイルセーフで止まった状態にする */
  }
}

/* 位置のずれ [mm]（目標 − 測った値。+ なら目標より遅れている） */
float control_get_position_error_mm(void)
{
  return s_position_error_mm;
}

/* 向きを戻すために、最後に足した角速度 [deg/s]（+ なら左へ曲げた。テストで使う） */
float control_get_heading_hold_omega_deg_s(void)
{
  return s_heading_hold_omega_deg_s;
}

/* 角度のずれ [deg]（目標の向き − ジャイロの角度。+ なら目標より右を向いている＝左回りが足りない） */
float control_get_angle_error_deg(void)
{
  return s_angle_error_deg;
}
