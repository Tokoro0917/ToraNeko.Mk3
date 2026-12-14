/*
 * log.c
 * 走行ログ：制御周期ごとに機体の状態を記録し、あとで PC へ出す（KOGUMA_PORTING.md の B1〜B3）
 *
 * ■ 持ち方（KOGUMA の docs/log_design.md と同じ）
 * RAM を減らすため、走った距離のほかは、単位を決めた 2 バイトの整数（int16）にして持つ
 * （例：角速度は 0.1 deg/s 単位。12.34 deg/s なら 123）。出すときに元の単位に戻す。1 行 44 バイト × 1000 行。
 * KOGUMA の列のあとに、IMU の前後の加速度の列（acc_y。前後の軸は Y）を足している（2026-11-03。加速度テストで、
 * タイヤが滑り始めるところを見るため。左右の X は、2026-12-14 から、スラロームのあいだだけ wall_p の列に入れる）。そのあとに、目標の向きの列（angle_target）を
 * 足している（2026-11-23。angle と比べると、ターンでずれた角度がわかる）。その後ろに、左右のタイヤの速さの列（v_L・v_R）を
 * 足している（2026-12-07。KOGUMA-Mk4 と同じ。左右の速さの差と角速度をくらべると、ターンで滑ったのか、電圧が足りなかったのかがわかる）。ビューアは、知らない列も 1 つずつグラフにする。
 *
 * ■ 割り込みとの受け渡し
 * log_record() は制御周期の割り込みの中から、log_start()・log_stop()・log_print() は普通の処理から呼ぶ。
 * 両方から読み書きする変数には volatile を付ける（毎回メモリから読み書きさせ、順番も入れ替えさせないため）。
 *   - log_start() は、ほかの変数を全部書いてから、最後に s_recording を true にする
 *   - log_print() は、log_stop() のあと（記録していないとき）に呼ぶ
 *
 * ■ 出力の形（KOGUMA のビューア tools/viewer.html で読める）
 *   #BEGIN LOG dt=間隔[s] n=行数 div=間隔[ms] full=いっぱいになったか(1/0) turn_acc=1 suction=吸引の電圧[V]
 *     suction= は、記録したあいだの吸引ファンの電圧のいちばん大きい値（2026-12-14 から。0.0 なら吸引なし）。
 *     ビューアは、直進の加速度のグラフで、電圧から加速度を見積もるときの摩擦を、これで選ぶ
 *     turn_acc=1 は、ターン（phase 4）の行の wall_p の列が IMU の横の加速度 [m/s²] という印（2026-12-14 から。
 *     ctrl/control.c の record_log()）。ビューアと tools/turn_speed.py は、この印があるログだけ、床の上の速さを計算する
 *   列名の行
 *   値の行（CSV）
 *   #END LOG
 */
#include "sys/log.h"

#include <stdint.h>
#include <stdio.h>

#include "config/robot_params.h"
#include "drv/uart.h"

/* 値を int16 にするときに掛ける数（KOGUMA と同じ単位） */
#define SCALE_SPEED 1.0f    /* 速度：1 mm/s */
#define SCALE_OMEGA 10.0f   /* 角速度：0.1 deg/s、角度：0.1 deg */
#define SCALE_DIST  10.0f   /* 壁までの距離：0.1 mm */
#define SCALE_ERROR 10.0f   /* 横壁制御の誤差：0.1 */
#define SCALE_PID   100.0f  /* 横壁制御の P 項・D 項：0.01 */
#define SCALE_VOLT  10.0f   /* 電圧：0.1 V */
#define SCALE_BATT  100.0f  /* 電池：0.01 V */
#define SCALE_ACCEL 0.1f    /* 加速度：10 mm/s²（±327000 mm/s² まで入る） */

/* 1 行の長さの上限 [文字]。出す前に、UART の送信待ちバッファにこれだけの空きができるのを待つ */
#define LINE_LENGTH_MAX 200

/* 記録した 1 行 */
typedef struct {
  float distance_mm;       /* 記録を始めてから走った距離 [mm] */
  int16_t speed;           /* 速度 [1 mm/s] */
  int16_t speed_target;    /* 目標の速度 [1 mm/s] */
  int16_t omega;           /* 角速度 [0.1 deg/s] */
  int16_t omega_target;    /* 目標の角速度 [0.1 deg/s] */
  int16_t angle;           /* 角度 [0.1 deg] */
  int16_t sensor_left;     /* 左の横センサの値 */
  int16_t sensor_right;    /* 右の横センサの値 */
  int16_t wall_dist_left;  /* 左の壁までの距離 [0.1 mm] */
  int16_t wall_dist_right; /* 右の壁までの距離 [0.1 mm] */
  int16_t wall_error;      /* 横壁制御の誤差 [0.1] */
  int16_t wall_p;          /* 横壁制御の P 項 [0.01] */
  int16_t wall_d;          /* 横壁制御の D 項 [0.01] */
  int16_t voltage_left;    /* 左のモーターの電圧 [0.1 V] */
  int16_t voltage_right;   /* 右のモーターの電圧 [0.1 V] */
  int16_t battery;         /* 電池の電圧 [0.01 V] */
  int16_t accel_y;         /* IMU の前後の加速度 Y [10 mm/s²] */
  int16_t angle_target;    /* 目標の向き [0.1 deg] */
  int16_t speed_left;      /* 左のタイヤの速さ [1 mm/s] */
  int16_t speed_right;     /* 右のタイヤの速さ [1 mm/s] */
  int8_t wall_used;        /* 使った壁（1 左、2 右、3 両方、0 なし） */
  int8_t phase;            /* 何の動作中か（log_phase_t） */
} log_row_t;

static log_row_t s_rows[LOG_ROW_MAX];

/* 割り込み（log_record）と普通の処理の両方から使う変数 */
static volatile bool s_recording = false;         /* 記録中か */
static volatile bool s_full = false;              /* いっぱいになって、記録をやめたか */
static volatile int s_count = 0;                  /* 記録した行数 */
static volatile int s_interval_ms = 1;            /* 何 ms ごとに 1 行残すか */
static volatile int s_periods_per_row = 2;        /* 何回の制御周期ごとに 1 行残すか */
static volatile int s_period_count = 0;           /* 前に残してから、何回呼ばれたか */

/* log_record()（割り込み）の中だけで使う変数 */
static float s_start_distance_mm = 0.0f;          /* 記録を始めたときの距離 [mm] */

/* 記録したあいだの、吸引ファンの電圧のいちばん大きい値 [V]（2026-12-14）。log_start() で 0 にし、log_record()（割り込み）で
 * 大きくし、log_print()（記録が終わったあと）で #BEGIN LOG の行に出す。記録中に読み書きが重ならないので volatile は要らない
 * （s_start_distance_mm と同じ） */
static float s_suction_max_v = 0.0f;

/* 記録を始める。interval_ms [ms] ごとに 1 行残す（制御周期の何回ぶんかに直す。2kHz なら 1ms = 2 回）。
 * 1 より小さい値を渡されたら 1ms にする（出力の dt・div と、本当の間隔をそろえるため）。前のログは消える */
void log_start(int interval_ms)
{
  s_recording = false;

  if (interval_ms < 1) {
    interval_ms = 1;
  }

  int periods = interval_ms * CTRL_FREQ_HZ / 1000;
  if (periods < 1) {
    periods = 1;
  }
  s_interval_ms = interval_ms;
  s_periods_per_row = periods;
  s_period_count = periods - 1;  /* 最初に呼ばれたときに 1 行目を残す */
  s_count = 0;
  s_full = false;
  s_suction_max_v = 0.0f;

  s_recording = true;  /* 最後に記録中にする */
}

/* value × scale を四捨五入して、2 バイトの整数にする。入りきらない値は、入る値の端にそろえる */
static int16_t to_int16(float value, float scale)
{
  float scaled = value * scale;
  /* NaN（計算できなかった値。0 で割ったときなど）は、どの数とくらべても false になり、下の端にそろえる処理を
   * すり抜ける。NaN を整数にするのは C では決まっていない動きなので、先に 0 にする（NaN は自分と等しくない数） */
  if (scaled != scaled) {
    return 0;
  }
  if (scaled > 32767.0f) {
    scaled = 32767.0f;
  }
  if (scaled < -32767.0f) {
    scaled = -32767.0f;
  }
  /* (int16_t) は、小数を切り捨てて整数にする。0.5 を足して（負なら引いて）から切り捨てると四捨五入になる */
  if (scaled >= 0.0f) {
    return (int16_t)(scaled + 0.5f);
  }
  return (int16_t)(scaled - 0.5f);
}

/* 今の値を記録する。制御周期の割り込みから毎回呼ぶ。間隔の回数に 1 回だけ、1 行残す。
 * いっぱいなら記録をやめるだけ（走行は止めない） */
void log_record(log_values_t values)
{
  if (!s_recording) {
    return;
  }

  /* 間隔の回数に 1 回だけ残す */
  s_period_count = s_period_count + 1;
  if (s_period_count < s_periods_per_row) {
    return;
  }
  s_period_count = 0;

  if (s_count >= LOG_ROW_MAX) {
    s_full = true;
    s_recording = false;
    return;
  }

  /* 吸引の電圧のいちばん大きい値を覚える（列には残さない。#BEGIN LOG の行に出す） */
  if (values.suction_v > s_suction_max_v) {
    s_suction_max_v = values.suction_v;
  }

  int row = s_count;
  if (row == 0) {
    s_start_distance_mm = values.distance_mm;
  }
  s_rows[row].distance_mm = values.distance_mm - s_start_distance_mm;
  s_rows[row].speed = to_int16(values.speed_mm_s, SCALE_SPEED);
  s_rows[row].speed_target = to_int16(values.speed_target_mm_s, SCALE_SPEED);
  s_rows[row].omega = to_int16(values.omega_deg_s, SCALE_OMEGA);
  s_rows[row].omega_target = to_int16(values.omega_target_deg_s, SCALE_OMEGA);
  s_rows[row].angle = to_int16(values.angle_deg, SCALE_OMEGA);
  s_rows[row].sensor_left = to_int16((float)values.sensor_left, 1.0f);
  s_rows[row].sensor_right = to_int16((float)values.sensor_right, 1.0f);
  s_rows[row].wall_dist_left = to_int16(values.wall_dist_left_mm, SCALE_DIST);
  s_rows[row].wall_dist_right = to_int16(values.wall_dist_right_mm, SCALE_DIST);
  s_rows[row].wall_error = to_int16(values.wall_error, SCALE_ERROR);
  s_rows[row].wall_p = to_int16(values.wall_p, SCALE_PID);
  s_rows[row].wall_d = to_int16(values.wall_d, SCALE_PID);
  s_rows[row].voltage_left = to_int16(values.voltage_left_v, SCALE_VOLT);
  s_rows[row].voltage_right = to_int16(values.voltage_right_v, SCALE_VOLT);
  s_rows[row].battery = to_int16(values.battery_v, SCALE_BATT);
  s_rows[row].accel_y = to_int16(values.accel_y_mm_s2, SCALE_ACCEL);
  s_rows[row].angle_target = to_int16(values.angle_target_deg, SCALE_OMEGA);
  s_rows[row].speed_left = to_int16(values.left_speed_mm_s, SCALE_SPEED);
  s_rows[row].speed_right = to_int16(values.right_speed_mm_s, SCALE_SPEED);
  s_rows[row].wall_used = (int8_t)values.wall_used;
  s_rows[row].phase = (int8_t)values.phase;
  s_count = row + 1;
}

/* 記録をやめる（記録した行は残る） */
void log_stop(void)
{
  s_recording = false;
}

/* 記録した行があるか */
bool log_has_data(void)
{
  if (s_count > 0) {
    return true;
  }
  return false;
}

/* いっぱいになって、途中で記録をやめたか */
bool log_is_full(void)
{
  return s_full;
}

/* 記録した行数 */
int log_get_count(void)
{
  return s_count;
}

/* 記録した row 行目を、元の単位に戻して 1 行に出す。time_s はその行の時刻 [s] */
static void print_row(int row, float time_s)
{
  float wall_p = s_rows[row].wall_p / SCALE_PID;
  float wall_d = s_rows[row].wall_d / SCALE_PID;
  float accel_y_mm_s2 = s_rows[row].accel_y / SCALE_ACCEL;
  printf("%.3f,%.1f,%d,%d,%.1f,%.1f,%.1f,%d,%d,%.1f,%.1f,%d,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,%.2f,%d,%.0f,%.1f,%d,%d\r\n",
         time_s,
         s_rows[row].distance_mm,
         s_rows[row].speed,
         s_rows[row].speed_target,
         s_rows[row].omega / SCALE_OMEGA,
         s_rows[row].omega_target / SCALE_OMEGA,
         s_rows[row].angle / SCALE_OMEGA,
         s_rows[row].sensor_left,
         s_rows[row].sensor_right,
         s_rows[row].wall_dist_left / SCALE_DIST,
         s_rows[row].wall_dist_right / SCALE_DIST,
         s_rows[row].wall_used,
         s_rows[row].wall_error / SCALE_ERROR,
         wall_p,
         wall_d,
         wall_p + wall_d,
         s_rows[row].voltage_left / SCALE_VOLT,
         s_rows[row].voltage_right / SCALE_VOLT,
         s_rows[row].battery / SCALE_BATT,
         s_rows[row].phase,
         accel_y_mm_s2,
         s_rows[row].angle_target / SCALE_OMEGA,
         s_rows[row].speed_left,
         s_rows[row].speed_right);
}

/* 記録したログを、KOGUMA のビューアで読める形で出す（記録していないときに呼ぶ）。
 * 1 行ずつ、UART の送信待ちバッファに空きができるのを待ってから出す（一杯になって文字を捨てないように） */
void log_print(void)
{
  int count = s_count;
  int full = 0;
  if (s_full) {
    full = 1;
  }
  float interval_s = s_interval_ms / 1000.0f;

  uart_wait_free(LINE_LENGTH_MAX);
  printf("\r\n#BEGIN LOG dt=%.3f n=%d div=%d full=%d turn_acc=1 suction=%.1f\r\n", interval_s, count, s_interval_ms, full,
         s_suction_max_v);
  uart_wait_free(LINE_LENGTH_MAX);
  printf("t,x,v,v_target,w,w_target,angle,sensor_L,sensor_R,dist_L,dist_R,wall,"
         "wall_err,wall_p,wall_d,wall_out,volt_L,volt_R,batt,phase,acc_y,angle_target,v_L,v_R\r\n");

  for (int i = 0; i < count; i++) {
    uart_wait_free(LINE_LENGTH_MAX);
    print_row(i, i * interval_s);
  }

  uart_wait_free(LINE_LENGTH_MAX);
  printf("#END LOG\r\n");
}
