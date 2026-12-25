/*
 * mode.c
 * モードを選んで、走らせる（MODES.md の 2・4）
 *
 * ■ 流れ（mode_run_once() の 1 回ぶん）
 *   1. 左タイヤでモード、右タイヤで No. を選ぶ。スイッチで決定する
 *   2. スタート待ち（前センサに手をかざして離すと、1 秒後に始まる。スイッチで 1 に戻る）。
 *      センサ値の表示（モード5 No.1）と壁までの距離の表示（No.3）は、前センサの値を見たいので、スタート待ちをせずにすぐ始める。
 *      モード7（出力と設定）も、どの No. もスタート待ちをしない（動かないので。会場で手をかざす手間を減らすため、
 *      2026-12-15 にログ出力・大会の迷路の大きさ・ゴールの位置・迷路呼び出しもやめた。
 *      倍率合わせ・壁制御の目標・元に戻す・前壁合わせの目標は、前からしていなかった）
 *   3. 選んだモードを走らせる。終わったら、同じモード・No. のまま 1 に戻る
 *      （最後まで走れたら「うまくいった」、フェイルセーフならスイッチで解除するまで待ち、道がなくなったら「できなかった」を出す）
 *   1 に戻るときは、どの道からでも（スタート待ちで取り消したとき、センサ値の表示を終えたとき、走り終わったとき、
 *   フェイルセーフを解除したとき）「ロード中」（約 1 秒）を出す。このあいだはスイッチを押しても何も起きないので、
 *   続けて押したスイッチが、次の決定にならない（2026-10-22 に決定）
 *
 * ■ 今あるモード（ほかのモードは、中身を作ったときにここに足す。2026-11-10 に、番号の穴をなくし、
 *   似たものを同じモードに集めるように並べ直した。作者が決めた）
 *   モード0 No.1〜4  探索（往復・片道・未知壁探索＋既知区間加速・全面探索＋既知区間加速）
 *                    （既知区間加速なしの未知壁探索〈もとの No.3〉と全面探索〈もとの No.5〉は、2026-12-14 に作者の依頼で
 *                    モードから外し、あとを詰めた。もとの No.4 → No.3、No.6 → No.4。走る処理〈sys/explore.c〉は残してある）
 *                    （モード0 はどの No. も、始めて時間の上限〈ふつうの大会 16×16 は 3 分、全日本 32×32 は 6 分。
 *                    どちらかはモード7 No.13 で選ぶ〉たったら、スタートだけを目的地にして帰る。
 *                    片道も、時間で帰ったときはスタートに帰る。2026-12-14）
 *                    （走り終わって迷路を Flash に保存できなかったときは「できなかった」を出す。2026-12-15）
 *                    全面探索（No.4）は、ゴールのあと、まだ見ていない壁がある区画を全部見に行ってからスタートへ戻る
 *                    〈2026-11-21〉。3 方向が壁の区画〈行き止まり〉は塞いで見に行かず、
 *                    塞いだせいでとなりも行き止まりになれば、それも塞ぐ〈連鎖。2026-12-14〉）
 *                    （壁切れで、柱だけか壁の終わりかは、高い値が続いた長さで見分ける。2026-12-18。最短走行も同じ。ctrl/side_edge.c）
 *                    （1 区画まっすぐ進むときは、進み始めてすぐ前の壁を読み直し、壁があればその区画のまん中で止まる。
 *                    スラロームの後距離は、直前の 1 区画の直進で測った横のずれで変える。どちらも 2026-12-21。
 *                    config/run_params.h の FRONT_RECHECK_*・TURN_POST_SIDE_SEARCH_*）
 *   モード1 No.1〜10 最短走行（No.1〜3 は曲がるところが探索と同じ小回りで、直進の速さが No.1 → 3 で速くなる。
 *                    No.4〜10 は大回り・斜めのターンで曲がる〈曲がる角度は、迷路の向きでちょうど終わるように直す〉。
 *                    斜めの直進と、斜めのターンの斜めの向きで走る前距離・後距離では、斜めの補正を入れる〈2026-12-18〉。
 *                    走っているあいだは、フェイルセーフの「目標よりずっと遅い」をゆるくする〈600mm/s・30ms。2026-12-19〉。
 *                    ターンの前距離は、斜めから入るターンは曲がる側の柱に、正面から入るターンは壁切れに合わせる〈2026-12-18〉。
 *                    正面から入るターンは、地図で決めた目印（壁の終わり・柱だけ）で、早ければ削り、遅ければ 10mm まで待つ。
 *                    斜めから入るターンの柱からのずれは左右 1 つずつ〈どちらも 2026-12-25。TURN_PRE_PLAN.md〉。
 *                    直進でも前距離でも、ターンが終わってから 10mm より手前で見つけた端は使わない〈2026-12-18〉。
 *                    ターンが直進をはさまずに続くときは、前のターンの後距離で、次のターンの速さに近づけるように
 *                    加速・減速する〈2026-12-20〉。
 *                    大回り 90° の後距離を、直前の直進の終わり近くで測った横のずれの分だけ長く・短くする〈±5mm まで。2026-12-21〉。
 *                    ターンは No.4・5 が組 1〈ゆるいターン 800・きついターン 600mm/s。吸引 5V〉、
 *                    No.6・7 が組 2〈吸引 5V で滑り始めの 8 割。850〜1150mm/s〉、
 *                    No.8〜10 が組 3〈吸引 7V で滑り始めの 8 割。950〜1300mm/s。吸引は 2026-12-19 から 7.5V〉。
 *                    直進は No.4 が 1000、No.5・6 が 1500、No.7・8 が 2000、No.9 が 2500、No.10 が 3000mm/s
 *                    〈2026-12-14 に組を 3 つに作り直し、No.11・12 をなくした〉）。直進の加速度は、吸引の強さから出した
 *                    グリップの上限で抑える（sys/shortest.c）。
 *                    決定したときに道がなければ、「できなかった」を出して選び直す。
 *                    ゴールで止まったら、入ってきた向きを向いて、止まった位置を覚える
 *   モード2 No.1     スラローム 90°（探索の速さで左に曲がり、左の区画のまん中で止まる）
 *   モード2 No.2     U ターン（行き止まりで止まり、前壁合わせ、180°、戻って止まる）
 *   モード2 No.3     その場 180° 旋回（左に回って止まる。旋回の制御の係数を合わせる）
 *   モード2 No.4     壁合わせだけ（前の壁で位置と向きを、合うまで直す。上限 1.5 秒。2026-12-16 から。
 *                    前後に動いてよい距離の端で止められたら、1.5 秒を待たずにあきらめる。2026-12-18 から）
 *   モード3 No.1〜7  最短走行のターンを 1 つずつ（大回り 90°・180°、斜め入り 45°・135°、斜め出 45°・135°、V90°。左だけ。
 *                    助走の直進では、最短走行と同じく向きを迷路の向きに戻す。止まるところは今までどおり。
 *                    曲がる角度は、最短走行と同じく迷路の向きでちょうど終わるように直す。
 *                    走らせる組は config/turn_params.h の TURN_TEST_TURN_SET〈2026-12-18 から組 1〉。
 *                    吸う電圧は、走らせる組を使う最短走行の No. と同じ〈組 1・2 は 5.0V、組 3 は 7.5V〉。
 *                    助走・止まるときの加速度は 8000mm/s²〈速い組は、間に合うように大きくする〉）
 *   モード3 No.8・9  斜めの直進のテスト（No.8 は斜めの補正なし、No.9 はあり）
 *   モード3 No.10〜12 滑りを測る走行（No.10 大回り 90° を 300mm/s、No.11 大回り 90° を 500mm/s、
 *                    No.12 大回り 180° を 300mm/s。置き方は No.1・2 と同じ。tools/turn_fit.py で滑りの式を求める）
 *   （モード3 No.13・14 の右の大回りは、2026-12-20 に作者が「右のターンは要らない」と決めて消した）
 *   モード4 No.1〜13 加速度テスト（No.1〜5 は吸引なし 2000〜4000mm/s²、No.6〜13 は吸引あり 4000〜21000mm/s²）
 *   モード4 No.14・15 モーターの定数を測る（決めた電圧をかけたまま 150mm 進み、速さの変わり方を走行ログに取る。
 *                    電圧は途中で 1 回上げる。No.14 は吸引なし 0.4V → 0.6V、No.15 は吸引あり 0.8V → 1.2V。
 *                    tools/motor_fit.py で係数を出す。2026-12-15）
 *   モード5 No.1     センサ値の表示（スイッチを押すと終わる）
 *   モード5 No.2     センサ値の記録（区画のまん中で 1 秒測り、平均をモード7 No.1 で出す）
 *   モード5 No.3     壁までの距離の表示（センサの値と距離 [mm] を出し続ける。スイッチを押すと終わる）
 *   モード5 No.4〜6  壁切れ・柱の見え方テスト
 *   モード6 No.1     直進（ゆっくり 280mm 走って止まる。タイヤの直径と、制御の係数を合わせる）
 *   モード6 No.2     壁に沿って直進（横の壁に沿って走る補正を入れて、スタート区画から 4 区画目のまん中まで 280mm 走って止まる）
 *   モード6 No.3     吸引 ON（吸引ファンを回し、スイッチを押すまで吸い続ける）
 *   モード6 No.4     吸引の力（吸引の強さを段ごとに上げて回す。はかりで測る）
 *   モード6 No.5     エンコーダの歪みを測る（タイヤを浮かせて、左右のモーターを回す）
 *   モード6 No.6     長い直進（16 区画 1360mm を、横の壁に沿う補正を入れて走って止まる。タイヤの直径を合わせる。2026-11-21）
 *   モード6 No.7     ジャイロの倍率を測る（手で 10 回転させて、スイッチを押す。2026-12-07）。
 *                    回したあいだの左右のタイヤの距離と、そこから求めたトレッド幅も出す（2026-12-08）
 *   （モード7 は、どの No. も決定するとすぐ始まる。スタート待ちをしない。2026-12-15）
 *   モード7 No.1     ログ出力（迷路と走行ログを PC へ出す。調整の結果は、最後に走らせた動きが調整の動きのときだけ出る。2026-12-14）
 *   モード7 No.2     倍率合わせ（区画の境目で測って、感度の倍率を Flash に保存する。置いた位置がずれないように、
 *                    スタート待ちをせず、決定してから 2 秒後に測る）
 *   モード7 No.3     壁制御の目標（区画の中心で測って、横の壁に沿う補正の目標を Flash に保存する。No.2 と同じく 2 秒後に測る）
 *   モード7 No.4     前壁合わせの目標（前・左・右に壁がある区画の中心で測って、前壁合わせで止まる位置の目標を Flash に保存する。
 *                    No.2 と同じく 2 秒後に測る。2026-12-15。前は会場でコードを直してビルドし直していた。2026-12-18 に No.5 から移した）
 *   モード7 No.5     倍率と 2 つの目標（壁制御・前壁合わせ）を元に戻す（倍率 1、目標は家の値にして保存する。決定するとすぐ。
 *                    2026-12-18 に No.4 から移した）
 *   モード7 No.13    大会の迷路の大きさ（16×16 か 32×32）を選ぶ（探索の時間の上限が変わる。Flash に保存する。2026-12-14）。
 *                    16×16 にしたとき、ゴールがはみ出していたら (7, 7) に戻して保存する（sys/goal.c）
 *   モード7 No.14    ゴールの位置を入れる（入れられるのは、No.13 が 16×16 なら 0〜14、32×32 なら 0〜30。2026-12-14）
 *   モード7 No.15    迷路呼び出し（Flash に保存した迷路を RAM に戻す）
 *   （ゴールの位置と迷路呼び出しは、2026-11-11 に作者の案で No.14・15 へ移し、あいたところを詰めた）
 * Flash に書く・読む操作（ゴール、大きさ、倍率、2 つの目標、迷路呼び出し）は、モード7 にまとめる（2026-11-10。作者が決めた）。
 * 作者が会場で合わせるのは、ゴールの位置（No.14）、迷路の大きさ（No.13）、横の壁の値（No.3）、前壁合わせの値（No.4）、
 * 壁のあり・なしのしきい値（No.2 の倍率で合わせる）の 5 つ（2026-12-15。CONTEST.md の 3 章）。
 * No.0 と、まだ何もない番号では、スイッチを押しても決定しない（何も起きない）。
 */
#include "sys/mode.h"

#include "maze/maze_map.h"
#include "sys/adjust.h"
#include "sys/encoder_cal.h"
#include "sys/explore.h"
#include "sys/failsafe.h"
#include "sys/flash.h"
#include "sys/goal.h"
#include "sys/output.h"
#include "sys/sensor_record.h"
#include "sys/venue.h"
#include "sys/shortest.h"
#include "sys/turn_test.h"
#include "sys/edge_test.h"
#include "sys/sensor_view.h"
#include "sys/ui.h"

/* 選んでいるモードと No.（走り終わっても、そのまま残す） */
static int s_mode = 0;
static int s_number = 0;

/* 起動時に 1 回呼ぶ。迷路は空にし、ゴールは Flash から読む。モード0 の No.0 から始める */
void mode_init(void)
{
  ui_init();
  maze_map_init();
  goal_init();
  venue_init();  /* Flash に保存した会場ごとの感度の倍率と、2 つの目標（壁制御・前壁合わせ）を読む */
  s_mode = 0;
  s_number = 0;
}

/* 今選んでいるモード */
int mode_get_mode(void)
{
  return s_mode;
}

/* 今選んでいる No. */
int mode_get_number(void)
{
  return s_number;
}

/* モード mode の No. number に、することがあるか（決定できるか） */
bool mode_has_action(int mode, int number)
{
  if (mode == 0) {
    if (number >= 1 && number <= 4) {
      return true;  /* 探索（No.3 は未知壁探索、No.4 は全面探索。どちらも既知区間加速あり） */
    }
    return false;
  }
  if (mode == 1) {
    if (number >= 1 && number <= SHORTEST_NUMBER_MAX) {
      return true;  /* 最短走行（No.1〜10。2026-12-14 に No.1〜12 から No.1〜10 にした。sys/shortest.h） */
    }
    return false;
  }
  if (mode == 3) {
    if (number >= 1 && number <= 12) {
      return true;  /* 最短走行のターン（No.1〜7）、斜めの直進のテスト（No.8・9）、滑りを測る走行（No.10〜12） */
    }
    return false;
  }
  if (mode == 2) {
    if (number >= 1 && number <= 4) {
      return true;  /* スラローム 90°、U ターン、その場 180° 旋回、壁合わせだけ */
    }
    return false;
  }
  if (mode == 4) {
    if (number >= 1 && number <= 13) {
      return true;  /* 加速度テスト（No.1〜5 は吸引なし、No.6〜13 は吸引あり） */
    }
    if (number == 14 || number == 15) {
      return true;  /* モーターの定数を測る（No.14 は吸引なし、No.15 は吸引あり。2026-12-15） */
    }
    return false;
  }
  if (mode == 5) {
    if (number >= 1 && number <= 6) {
      return true;  /* センサ値の表示・記録、壁までの距離の表示、壁切れ・柱の見え方テスト */
    }
    return false;
  }
  if (mode == 6) {
    if (number >= 1 && number <= 7) {
      return true;  /* 直進、壁に沿って直進、吸引 ON、吸引の力、エンコーダの歪み、長い直進、ジャイロの倍率 */
    }
    return false;
  }
  if (mode == 7) {
    if (number >= 1 && number <= 5) {
      return true;  /* ログ出力、倍率合わせ、壁制御の目標、前壁合わせの目標（2026-12-15 に足した）、元に戻す */
    }
    if (number >= 13 && number <= 15) {
      return true;  /* 大会の迷路の大きさ、ゴールの位置、迷路呼び出し */
    }
    return false;
  }
  return false;  /* ほかのモードは、まだ作っていない */
}

/* value に steps を足して、0〜(count - 1) の中で一周させる（count - 1 の次は 0、0 の前は count - 1） */
static int add_and_wrap(int value, int steps, int count)
{
  value = value + steps;
  while (value >= count) {
    value = value - count;
  }
  while (value < 0) {
    value = value + count;
  }
  return value;
}

/* ---------------------------------------------------------------------------
 * モードを選ぶ
 * ------------------------------------------------------------------------- */

/* 左タイヤでモード、右タイヤで No. を選び、スイッチで決定するまで待つ。選んでいるものは LED に出す。
 * することのない番号（No.0 など）では、スイッチを押しても決定しない */
static void select_mode(void)
{
  ui_forget_tire_rotation();
  while (true) {
    s_mode = add_and_wrap(s_mode, ui_read_left_steps(), MODE_COUNT);
    s_number = add_and_wrap(s_number, ui_read_right_steps(), NUMBER_COUNT);
    ui_show_mode_number(s_mode, s_number);

    /* ui_switch_pushed() は、押されたかを毎回読む必要がある（チャタリングを取り除くため）ので、&& の左に置く。
     * && は左が false なら右を調べないので、左右を入れ替えると、することのない番号のあいだスイッチを読まなくなる */
    if (ui_switch_pushed() && mode_has_action(s_mode, s_number)) {
      ui_blink_all(1);  /* 決定の合図 */
      return;
    }
    ui_wait_ms(UI_POLL_MS);
  }
}

/* ---------------------------------------------------------------------------
 * モード0：探索
 * ------------------------------------------------------------------------- */

/* 探索走行をする（No.1 往復、No.2 片道、No.3 未知壁探索＋既知区間加速、No.4 全面探索＋既知区間加速）。
 * 既知区間加速なしの未知壁探索（EXPLORE_UNKNOWN_WALLS）と全面探索（EXPLORE_FULL）は、2026-12-14 にモードから外した */
static void run_explore(int number)
{
  explore_type_t type = EXPLORE_ROUND_TRIP;
  if (number == 2) {
    type = EXPLORE_ONE_WAY;
  } else if (number == 3) {
    type = EXPLORE_UNKNOWN_WALLS_KNOWN;
  } else if (number == 4) {
    type = EXPLORE_FULL_KNOWN;
  }

  explore_result_t result = explore_run(type, goal_get_x(), goal_get_y(), GOAL_WIDTH, GOAL_HEIGHT);

  if (result == EXPLORE_RESULT_DONE) {
    ui_signal_ok();  /* 走り終わった（迷路の保存は explore_run() の中で済んでいる） */
  } else if (result == EXPLORE_RESULT_FAILSAFE) {
    /* 7 個全部を点滅させて、スイッチが押されるまで待ち、フェイルセーフを解除する（「ロード中」は mode_run_once() が出す） */
    ui_wait_failsafe_reset();
    failsafe_clear();
  } else if (result == EXPLORE_RESULT_NO_ROUTE) {
    ui_signal_error();  /* 道がなくなった（行き・帰りのどちらか）か、動きすぎた。迷路は保存せず、RAM の迷路は最後の 5 区画を戻してある（explore.c） */
  } else if (result == EXPLORE_RESULT_SAVE_FAILED) {
    ui_signal_error();  /* 走り終わったが、迷路を Flash に保存できなかった（2026-12-15）。電源を切らなければ RAM の迷路で最短走行はできる */
  }
}

/* ---------------------------------------------------------------------------
 * モード1：最短走行
 * ------------------------------------------------------------------------- */

/* 最短走行をする（No. で直進の速さを選ぶ） */
static void run_shortest(int number)
{
  shortest_result_t result = shortest_run(number, goal_get_x(), goal_get_y());

  if (result == SHORTEST_RESULT_DONE) {
    ui_signal_ok();  /* ゴールで止まり、入ってきた向きを向いた。スタートへは手で戻す */
  } else if (result == SHORTEST_RESULT_FAILSAFE) {
    /* 7 個全部を点滅させて、スイッチが押されるまで待ち、フェイルセーフを解除する */
    ui_wait_failsafe_reset();
    failsafe_clear();
  } else {
    ui_signal_error();  /* 道がない（決定したときに調べているので、ふつうは起きない） */
  }
}

/* ---------------------------------------------------------------------------
 * モード7：設定
 * ------------------------------------------------------------------------- */

/* ゴールの x か y を 1 つ入れる（0〜value_max）。右タイヤで 1 ずつ変え、スイッチで決める。
 * 値は LED3〜LED7 に 2 進数で出す。value は最初の値 */
static int input_goal_value(int value, int value_max)
{
  ui_forget_tire_rotation();
  while (true) {
    value = add_and_wrap(value, ui_read_right_steps(), value_max + 1);
    ui_show_value(value);

    if (ui_switch_pushed()) {
      return value;
    }
    ui_wait_ms(UI_POLL_MS);
  }
}

/* ゴールの入力の最初の値。今のゴールの値 value が value_max より大きければ、value_max にする（16×16 にしたときにゴールを (7, 7) に
 * 戻すようにしたので〈sys/goal.c〉、ふつうは起きない。念のため） */
static int start_value(int value, int value_max)
{
  if (value > value_max) {
    return value_max;
  }
  return value;
}

/* ゴールの位置（左下の区画の x・y）を入れて、Flash に保存する（MODES.md のモード7 No.14）。
 * 使えない位置（スタートの区画を含む）なら、保存せずに x の入力に戻る。
 * Flash に保存できなかったときは「できなかった」を出して終わる（入力に戻すと、失敗し続けたときに抜けられないため） */
static void input_goal(void)
{
  /* 入れられるいちばん大きい値は、大会の迷路の大きさ（No.13）で決める。16×16 なら 14、32×32 なら 30
   * （2×2 のゴールが、大会の迷路からはみ出さないように。前は 16×16 でも 30 まで入れられ、0 から 1 段戻すと 30 になった。2026-12-14） */
  int value_max_x = goal_get_contest_size() - GOAL_WIDTH;
  int value_max_y = goal_get_contest_size() - GOAL_HEIGHT;
  bool first_time = true;
  while (true) {
    /* x の入力の合図（1 回の点滅）。最初は、決定の合図（select_mode() の 1 回の点滅）が、そのまま x の入力の合図になるので
     * 点滅させない（モード7 はスタート待ちをしないので、続けて点滅させると 2 回に見え、y の入力の合図と同じになるため。2026-12-15） */
    if (!first_time) {
      ui_blink_all(1);  /* 使えない位置を入れて、x の入力に戻ったとき */
    }
    first_time = false;
    int goal_x = input_goal_value(start_value(goal_get_x(), value_max_x), value_max_x);
    ui_blink_all(2);  /* y の入力 */
    int goal_y = input_goal_value(start_value(goal_get_y(), value_max_y), value_max_y);

    if (!goal_is_valid(goal_x, goal_y)) {
      ui_signal_error();
      continue;  /* 使えない位置：x の入力に戻る */
    }
    if (goal_set(goal_x, goal_y)) {
      ui_signal_ok();
    } else {
      ui_signal_error();  /* Flash に保存できなかった（ゴールは変わったが、電源を切ると前のゴールに戻る） */
    }
    return;
  }
}

/* 大会の迷路の大きさ（16×16 か 32×32）を選んで、Flash に保存する（MODES.md のモード7 No.13）。
 * 右タイヤを前に回すと 32、後ろに回すと 16 になる。32 なら LED2、16 なら LED3 が点く。スイッチで決める */
static void input_contest_size(void)
{
  /* 決定の合図（select_mode() の 1 回の点滅）のすぐあとに、大きさの入力になる（ここでも点滅させると 2 回に見えるので、
   * 点滅させない。モード7 はスタート待ちをしないため。2026-12-15） */
  int contest_size = goal_get_contest_size();
  ui_forget_tire_rotation();
  while (true) {
    int steps = ui_read_right_steps();
    /* 回した向きで決める（2026-12-14。前は回すたびに入れかえていたが、ゆっくり 2 段回すと 2 回入れかわって
     * 元に戻り、速く回すと 1 回だけ入れかわるので、同じ回し方でも結果が変わることがあった） */
    if (steps > 0) {
      contest_size = CONTEST_SIZE_32;  /* 前に回した（数字を大きくする向き）：大きいほう */
    }
    if (steps < 0) {
      contest_size = CONTEST_SIZE_16;  /* 後ろに回した：小さいほう */
    }
    ui_show_contest_size(contest_size);

    if (ui_switch_pushed()) {
      if (goal_set_contest_size(contest_size)) {
        ui_signal_ok();
      } else {
        ui_signal_error();  /* Flash に保存できなかった */
      }
      return;
    }
    ui_wait_ms(UI_POLL_MS);
  }
}

/* Flash に保存した迷路を RAM に戻す（MODES.md のモード7 No.15 迷路呼び出し） */
static void load_maze(void)
{
  if (flash_load_maze()) {
    ui_signal_ok();
  } else {
    ui_signal_error();  /* 保存した迷路がない */
  }
}

/* 出力と設定（モード7。No.1 ログ出力、No.2 倍率合わせ、No.3 壁制御の目標、No.4 前壁合わせの目標、No.5 元に戻す、No.13 大会の迷路の大きさ、
 * No.14 ゴールの位置、No.15 迷路呼び出し）。どれもスタート待ちをせずに、mode_run_once() から呼ぶ */
static void run_setting(int number)
{
  if (number == 2) {
    venue_measure_scale_run();  /* 置いた位置がずれないように、手をかざさない（決定して 2 秒後に測る） */
  } else if (number == 3) {
    venue_measure_reference_run();  /* 同じ */
  } else if (number == 4) {
    venue_measure_front_reference_run();  /* No.2 と同じ（決定して 2 秒後に測る）。2026-12-18 に No.5 から移した */
  } else if (number == 5) {
    venue_reset_run();  /* 2026-12-18 に No.4 から移した */
  } else if (number == 1) {
    adjust_print_last_result();  /* 最後に走らせた調整の動きの結果（走ったときはケーブルを挿していないので、ここで出す） */
    sensor_record_print();       /* 最後に測ったセンサ値の記録（モード5 No.2） */
    venue_print();               /* 今の会場ごとの感度の倍率と、2 つの目標（モード7 No.2・3・4） */
    output_all(goal_get_x(), goal_get_y());
    ui_signal_ok();  /* 出し終わった */
  } else if (number == 13) {
    input_contest_size();
  } else if (number == 14) {
    input_goal();
  } else if (number == 15) {
    load_maze();
  }
}

/* ---------------------------------------------------------------------------
 * 1 回ぶん
 * ------------------------------------------------------------------------- */

/* 選んだモードを走らせる（スタートしたあと） */
static void run_selected(void)
{
  /* 前に走らせた調整の動きの結果を消す（2026-12-14）。消さないと、ログ出力（モード7 No.1）で、
   * あとで走らせた動き（探索・ターンのテストなど）の走行ログといっしょに、前の結果が出てしまう。
   * 結果を出す動き（直進のテストなど）は、走り終わったときに結果を入れ直す。
   * モード7（ログ出力など）は、ここを通らない（mode_run_once() から直接呼ぶ）ので消えない */
  adjust_forget_last_result();

  if (s_mode == 0) {
    run_explore(s_number);
  } else if (s_mode == 1) {
    run_shortest(s_number);
  } else if (s_mode == 2 && s_number == 1) {
    adjust_slalom_90();
  } else if (s_mode == 2 && s_number == 2) {
    adjust_uturn();
  } else if (s_mode == 2 && s_number == 3) {
    adjust_pivot_180();
  } else if (s_mode == 2 && s_number == 4) {
    adjust_front_align();
  } else if (s_mode == 3) {
    turn_test_run(s_number);
  } else if (s_mode == 4 && s_number <= 13) {
    adjust_accel_test(s_number);
  } else if (s_mode == 4) {
    adjust_motor_test(s_number);
  } else if (s_mode == 5 && s_number == 2) {
    sensor_record_run();
  } else if (s_mode == 5 && s_number >= 4 && s_number <= 6) {
    edge_test_run(s_number);
  } else if (s_mode == 6 && s_number == 1) {
    adjust_straight();
  } else if (s_mode == 6 && s_number == 2) {
    adjust_straight_along_wall();
  } else if (s_mode == 6 && s_number == 3) {
    adjust_suction_on();
  } else if (s_mode == 6 && s_number == 4) {
    adjust_suction_force();
  } else if (s_mode == 6 && s_number == 5) {
    encoder_cal_run();
  } else if (s_mode == 6 && s_number == 6) {
    adjust_straight_long();
  } else if (s_mode == 6 && s_number == 7) {
    adjust_gyro_scale();
  }
}

/* モードを選んで、スタートして、走らせる。走り終わったら戻る（起動後、繰り返し呼ぶ）。
 * スタート待ちでスイッチが押されたときは、走らずに戻る（次に呼ばれたときに選び直す）。
 * どの道から戻るときも、最後に「ロード中」を出す */
void mode_run_once(void)
{
  select_mode();

  if (s_mode == 1 && !shortest_has_route(s_number, goal_get_x(), goal_get_y())) {
    ui_signal_error();  /* 最短走行で、スタートからゴールへの道がない。走らずに選び直す */
  } else if (s_mode == 5 && s_number == 1) {
    sensor_view_run();  /* スタート待ちをしない */
  } else if (s_mode == 5 && s_number == 3) {
    sensor_view_distance_run();  /* スタート待ちをしない（前センサの値を見たいので） */
  } else if (s_mode == 7) {
    run_setting(s_number);  /* 出力と設定は、どの No. もスタート待ちをしない（動かないので。2026-12-15） */
  } else if (ui_wait_start(s_mode, s_number)) {
    run_selected();
  }

  ui_show_loading();
}
