/*
 * turn_params.h
 * 最短走行のターン（大回り・斜め）の値。ctrl/run.c と sys/turn_test.c（モード3）が使う
 *
 * ターンは「前距離（まっすぐ）→ スラローム（前に進む速さは一定、角速度は台形）→ 後距離（まっすぐ）」。
 * 曲がる角度・始めと終わりの位置は迷路の形で決まる（test/test_turn.c の先頭のコメント）。
 *
 * ■ ターンごとの速さ（2026-11-03）
 * ターンごとに「そのターンを曲がる速さ」（*_SPEED_MM_S）と角加速度（*_ALPHA_DEG_S2）を決める。
 * 曲がると横向きに「速さ × 角速度」の加速度がかかり、吸引 5.0V では 10000mm/s² を超えると滑る
 * （モード4 の加速度テスト。12000mm/s² で滑り始めた）。余裕をみて 8000mm/s² くらいまでにする。
 *   - ゆるいターン（大回り 90°・斜め入り 45°・斜め出 45°）：800mm/s（横向きの加速度 7800〜8200mm/s²）
 *   - きついターン（大回り 180°・斜め入り 135°・斜め出 135°・V90）：600mm/s（同じく 8170〜8260mm/s²）
 * 角加速度は、500mm/s で 10000deg/s² のときと同じ形になるように、10000 ×（速さ ÷ 500）² にする。
 * 同じ形なので、前距離・後距離は 500mm/s のときと同じになる。
 *
 * ■ 決めた速さより遅く曲がるとき
 * ctrl/run.c の fast_turn() は、決めた速さより遅いときは、最高角速度を k 倍、角加速度を k² 倍にして
 * （k = 速さ ÷ 決めた速さ）、同じ形で曲がる。最短走行（sys/shortest.c）は、ターンごとの速さで曲がる。
 * ただし、上げきれないとき・ターンが続くとき・ゴールで止まるときは、遅く曲がる（sys/shortest.c の先頭のコメント）。
 *
 * ■ 値の決め方
 *   1. ターンごとの速さと角加速度を決める
 *   2. software/main-controller/test で make test_turn && ./test_turn --calc を実行し、出た行を下に貼る
 *      （最高角速度は、前距離・後距離の短いほうが 3mm になるように計算する）
 *   3. 実機でモード3 の No. ごとに走らせて、ずれる分を、下の「実機で足す前距離・後距離」（*_PRE_ADJUST_MM・
 *      *_POST_ADJUST_MM）に入れる。2 の計算の値はそのままにしておく（test_turn が、計算の値でターンの形を確かめるため）。
 *      前距離を足すと、曲がり始めが前にずれる（止まる位置が、始めの向きに進む）。後距離を足すと、曲がったあとが長くなる
 * 2026-11-04 に、7 つのターンとも実機（吸引 5.0V）で合わせ終わった。
 * 2026-12-08 に、組 1 の「実機で足す前距離・後距離」を全部 0 に戻した（作者が決めた。合わせ直すため）。
 * 11-04 のあとで向きの制御を変えた（11-23 の「目標の向き」、12-07 のターンの角度合わせ）ので、11-04 に合わせた分が
 * 今の制御に合わなくなったと考えた（12-08 に最短走行 No.4 が、4 つ目のターンのあとで左の柱に 2 回とも同じ場所で当たった）。
 *
 * ■ ターンの組（2026-11-10。組 3 は 2026-11-11）
 * ターンの値は 6 組ある。どの組で曲がるかは、ctrl/run.c の run_fast_set_turn_set() で選ぶ。
 *   - 組 1（下の BIG90_… などの名前）：ゆるいターン 800mm/s、きついターン 600mm/s。最短走行 No.4・5 が使う
 *   - 組 2（T1000_BIG90_… などの名前。T1000 は「1000mm/s のターン」）：7 つとも 1000mm/s。最短走行 No.6 が使う
 *   - 組 3（T1200_BIG90_… などの名前）：ゆるいターン（大回り 90°・斜め入り 45°・斜め出 45°）1200mm/s、
 *     きついターン（大回り 180°・斜め入り 135°・斜め出 135°・V90°）は組 2 と同じ 1000mm/s。最短走行 No.7・No.8 が使う
 *   - 組 4（2026-11-21 の大会で足した。値は持たない）：ゆるいターンは組 2 の 1000mm/s、きついターンは組 1 の 600mm/s（今は使う No. がない）
 *   - 組 5（T1300_…。2026-11-21 の大会で足した）：ゆるいターン 1300mm/s、きついターン 1100mm/s。最短走行 No.9・No.10 が使う（吸引 7V）
 *   - 組 6（T1400_…。2026-11-21 の大会で足した）：ゆるいターン 1400mm/s、きついターン 1200mm/s。最短走行 No.11・No.12 が使う（吸引 7V）
 * モード3（ターンの調整）がどの組を走らせるかは、TURN_TEST_TURN_SET で選ぶ（下）。
 */
#ifndef CONFIG_TURN_PARAMS_H
#define CONFIG_TURN_PARAMS_H

/* 最短走行の経路を選ぶとき（maze/dijkstra.c の走る時間の見積もり）に、どのターンも曲がるとする速さ [mm/s]。
 * 本当に走るときは、ターンごとの速さ（下）で曲がる（sys/shortest.c の先頭のコメント）。ターンごとの速さより遅くする */
#define FAST_TURN_SPEED_MM_S   500.0f

#define DIAG_STEP_MM 63.64f  /* 斜めの直進の 1 つぶん [mm]（壁の辺のまん中から、となりの辺のまん中まで = 45 × √2） */

/* ターンごとの速さ [mm/s] と角加速度 [deg/s²]（先頭のコメント） */
#define BIG90_SPEED_MM_S    800.0f
#define BIG90_ALPHA_DEG_S2  25600.0f
#define BIG180_SPEED_MM_S   600.0f
#define BIG180_ALPHA_DEG_S2 14400.0f
#define IN45_SPEED_MM_S     800.0f
#define IN45_ALPHA_DEG_S2   25600.0f
#define IN135_SPEED_MM_S    600.0f
#define IN135_ALPHA_DEG_S2  14400.0f
#define OUT45_SPEED_MM_S    800.0f
#define OUT45_ALPHA_DEG_S2  25600.0f
#define OUT135_SPEED_MM_S   600.0f
#define OUT135_ALPHA_DEG_S2 14400.0f
#define V90_SPEED_MM_S      600.0f
#define V90_ALPHA_DEG_S2    14400.0f

/* 実機で足す前距離・後距離 [mm]（先頭のコメントの 3。計算の値に足して走る）。
 * ■ 2026-12-08 に全部 0 に戻した（先頭のコメント）。合わせ直すときは、モード3 の No.1・2・10〜12（大回り 90°・180° を
 *   速さを変えて走らせる）で止まった位置のずれを測り、tools/turn_fit.py で滑りの式を求めて、7 つとも計算で出す
 *   （MODES.md のモード3「滑りを測って、まとめて合わせる」）。斜めのターンは止まった位置を測りにくいので、実機では合わせない。
 *   0 に戻す前の値（2026-11-04 に合わせたもの）：
 *     大回り 90° +8.0・+7.0、大回り 180° +20.0・+20.0、斜め入り 45° +5.5・+2.0、斜め入り 135° +8.0・+10.0、
 *     斜め出 45° +5.5・+1.0、斜め出 135° +7.0・+8.0、V90° +5.0・+3.0（前距離・後距離の順）
 *   大回り 180° の幅に足す分（BIG180_WIDTH_ADJUST_MM）は、最高角速度の計算に使っているので、そのままにした。
 * ■ 2026-12-08 に、滑りの式で計算した値を入れた（tools/turn_fit.py。大回り 90° を 300・500・800mm/s で走らせた 3 本
 *   〈logs/20261208-210446_*・211524_*・211617_*〉から。係数 c −2.10mm、d +5.29mm、s +0.48%。止まる位置のずれは
 *   滑りなし 2.9mm → 滑りの式 1.6mm で、定規のばらつきの中に入った）。
 *   大回り 180° の 2 本（211045_*・211705_*）は入れていない：速さによらず約 13mm 内側を回っていて（300mm/s で 14mm、
 *   600mm/s で 12mm）、大回り 90° の式（3mm）では説明できない。速さによらないので、滑りではない何かがある（まだわからない）。
 *   斜め入り 135°・斜め出 135° は、はじめ同じ式の値（+4.3 / +4.0）を入れたが、最短走行 No.4 の斜め出左 135° で内側の柱に当たった
 *   （logs/20261208-212201_*）。モード3 No.6（斜め出 135°、600mm/s）で測ると、南（内側）に 5mm ずれて止まった
 *   （logs/20261208-212755_*。滑りの式との差も約 6mm 内側。180° と同じく、式では説明できない内側のずれがある）。
 *   北に 5mm 動かすため、前距離（北東）・後距離（西）の両方に +7.1mm 足して +11.4 / +11.1 にした。
 *   斜め入り 135° は斜め出 135° を逆向きに走る形なので、同じ値にした（止まる位置を測りにくいので仮）。大回り 180° は +20 / +20 のまま。
 * 下の説明は、11-04 に合わせたときの記録。
 * 大回り 90°：2026-11-04 に 800mm/s で走らせたら、止まる位置が始めの向き（北）に 10mm、曲がったあとの向き（西）に
 * 10mm 手前だった（エンコーダとジャイロから計算した位置は 3mm 以内に合っていたので、曲がっているあいだにタイヤが
 * 少しずつ空回りしている。まっすぐ 6000mm/s² で加速しても滑らなかった）。前距離・後距離を 10mm ずつ足す。
 * そのあと、向きの制御を直して（ctrl_gains.h の FF_SUCTION_SLALOM_V_PER_DEG_S・ANGLE_KI）走らせたら、止まる位置のずれは
 * 北・西とも 1mm、向きは 90° ちょうどになった（2026-11-04）。作者が、その 1mm も直すため、前距離を 1mm・後距離を
 * 2mm 減らし（+10 → +9、+10 → +8）、さらに実機で前距離・後距離を 1mm ずつ減らした（+9 → +8、+8 → +7。
 * 作者は計算の値のほうを 3.0 → 2.0・3.2 → 2.2 に変えていたので、走る距離は同じまま、こちらに移した。
 * 計算の値を変えると、test_turn がターンの形がずれたと判断して失敗するため）。走る前距離は 11.0mm、後距離は 10.2mm
 * （ここまでは 2026-11-04 の記録。2026-12-08 に合わせ直したので、今の値は下の #define） */
#define BIG90_PRE_ADJUST_MM   1.8f
#define BIG90_POST_ADJUST_MM  4.3f
/* 大回り 180°：2026-11-04 に作者が実機で合わせた（前距離・後距離とも +20mm。曲がるところ全体を 20mm 北へずらす。
 * 止まる位置の前後は変わらない） */
/* 2026-12-08：一度 0 に戻したら、モード3 No.2 で手前の柱に当たったので、+20 / +20 に戻した。この +20 は、止まる位置ではなく、
 * 柱をよけるために曲がるところ全体を北へずらす分（前後に同じだけ足すので、止まる位置は変わらない。滑りの式の計算にも効かない） */
#define BIG180_PRE_ADJUST_MM  20.0f
#define BIG180_POST_ADJUST_MM 20.0f
/* 大回り 180° の左右の幅に足す分 [mm]。大回り 180° は、前距離・後距離では前後しか動かず、左右の幅（ふつうは 90mm）は
 * 最高角速度だけで決まる。なので、実機で幅がずれたら、ここに足す分を入れ、test_turn --calc で、
 * 幅が「90mm + この値」になる最高角速度を計算し直して、BIG180_OMEGA_DEG_S に貼る。
 * 2026-11-04：600mm/s で走らせたら、8mm くらい内側を走った（幅 82mm）。98mm で計算する */
#define BIG180_WIDTH_ADJUST_MM 8.0f
/* 斜め出 45° の、前距離・後距離の短いほうの長さ [mm]（ほかのターンと同じ 3mm。test/test_turn.c の TURN_MARGIN_MM）。
 * 短くするほど、最高角速度が下がって大きく回る（旋回半径が大きくなる。いちばん大きく回れるのは 0.5mm）。
 * 2026-11-04 に一度 0.5mm（最高角速度 511.2deg/s）にしたが、作者が 3mm（562.1deg/s）に戻し、前距離・後距離に足す分で合わせた */
#define OUT45_STRAIGHT_MIN_MM 3.0f
/* 斜め入り 45°：2026-11-04 に作者が実機で合わせた（前距離 +5.5mm、後距離 +2.0mm）。2026-12-08 に合わせ直したので、今の値は下の #define */
#define IN45_PRE_ADJUST_MM    0.0f
#define IN45_POST_ADJUST_MM   2.5f
/* 斜め入り 135°・斜め出 45°・斜め出 135°・V90°：2026-11-04 に作者が実機で合わせた（そのときは、どれも合わせ終わり。2026-12-08 から合わせ直している）。
 * 大回り 180° を除くと、どのターンも前距離・後距離とも +1〜+10mm 足していて、引いたものはない
 * （曲がっているあいだにタイヤが少しずつ空回りして、計算より短く進むため）。滑りの式で、まとめて計算するときの材料にする。
 * 2026-11-04 に、空回りの式（test/test_turn.c --slip）で調べた：「床の上の速さ ＝ 速さ ×（1 − 係数 × 横向きの加速度）」の
 * 係数 1 つ（1000mm/s² あたり 1.04%。横向き 8000mm/s² で 8% 遅い）で、6 つのターンの足した分が平均 1.5mm のずれで合い
 * （空回りなしでは 6.5mm）、大回り 180° の幅（781.0deg/s のとき実機 82mm、式 82.5mm）も合った。
 * 決めた速さより遅く曲がるときは、空回りが小さいので、足す分は少なくてよい（--slip の表。大回り 90° を 693mm/s で
 * 曲がるなら約 5mm）。今は速さによらず同じ分を足している（ゴールに入るときなど、遅く曲がると 2mm くらい効きすぎる） */
#define IN135_PRE_ADJUST_MM   11.4f
#define IN135_POST_ADJUST_MM  11.1f
#define OUT45_PRE_ADJUST_MM   0.0f
#define OUT45_POST_ADJUST_MM  2.5f
#define OUT135_PRE_ADJUST_MM  11.4f
#define OUT135_POST_ADJUST_MM 11.1f
#define V90_PRE_ADJUST_MM     1.9f
#define V90_POST_ADJUST_MM    1.5f

/* 最高角速度・前距離・後距離（test_turn --calc の出力） */
/* 前距離・後距離の短いほう 3.0mm で計算（test/test_turn.c --calc） */
/* 大回り 90°（800mm/s、角加速度 25600deg/s²。横向きの加速度はいちばん大きいとき 8199mm/s²） */
#define BIG90_OMEGA_DEG_S 587.2f
#define BIG90_PRE_MM 3.0f
#define BIG90_POST_MM 3.2f
/* 大回り 180°（600mm/s、角加速度 14400deg/s²。横向きの加速度はいちばん大きいとき 7461mm/s²）。
 * 幅 98mm（90 + BIG180_WIDTH_ADJUST_MM）で計算（2026-11-04 に 781.0 から変えた） */
#define BIG180_OMEGA_DEG_S 712.4f
#define BIG180_PRE_MM 3.0f
#define BIG180_POST_MM 3.0f
/* 斜め入り 45°（800mm/s、角加速度 25600deg/s²。横向きの加速度はいちばん大きいとき 7915mm/s²） */
#define IN45_OMEGA_DEG_S 566.9f
#define IN45_PRE_MM 3.0f
#define IN45_POST_MM 21.6f
/* 斜め入り 135°（600mm/s、角加速度 14400deg/s²。横向きの加速度はいちばん大きいとき 8168mm/s²） */
#define IN135_OMEGA_DEG_S 780.0f
#define IN135_PRE_MM 10.4f
#define IN135_POST_MM 3.1f
/* 斜め出 45°（800mm/s、角加速度 25600deg/s²。横向きの加速度はいちばん大きいとき 7848mm/s²） */
#define OUT45_OMEGA_DEG_S 562.1f
#define OUT45_PRE_MM 21.4f
#define OUT45_POST_MM 3.2f
/* 斜め出 135°（600mm/s、角加速度 14400deg/s²。横向きの加速度はいちばん大きいとき 8204mm/s²） */
#define OUT135_OMEGA_DEG_S 783.4f
#define OUT135_PRE_MM 3.0f
#define OUT135_POST_MM 11.1f
/* V90°（600mm/s、角加速度 14400deg/s²。横向きの加速度はいちばん大きいとき 8260mm/s²） */
#define V90_OMEGA_DEG_S 788.7f
#define V90_PRE_MM 3.0f
#define V90_POST_MM 3.2f

/* ===========================================================================
 * 組 2：7 つとも 1000mm/s のターン（2026-11-10。作者が「全部 1m/s のターン」を作りたいので足した）
 * 角加速度は、組 1 と同じく 10000 ×（速さ ÷ 500）² = 40000deg/s²。500mm/s のときと同じ形になるので、
 * 前距離・後距離の計算の値は組 1 とほぼ同じになり（0.5ms ごとに計算するので 0.1〜0.4mm 違う）、最高角速度が速さに比例して大きくなる。
 * 横向きの加速度（速さ × 角速度）は速さの 2 乗で増える。組 1 より、ゆるいターンは 1.56 倍（約 12800mm/s²）、
 * きついターンは 2.78 倍（約 20700〜23000mm/s²）になる（下の --calc の行）。2026-11-10 に作者が測った吸引の力
 * （5.0V で 130g）なら、滑り始める加速度は約 21600mm/s² の見込み（MODES.md のモード6 No.4）なので、
 * きついターン（大回り 180°・斜め入り 135°・斜め出 135°・V90）は滑るかもしれない。モード3 で 1 つずつ確かめる。
 * 滑るターンは、そのターンの *_SPEED_MM_S だけを下げて、角加速度を 10000 ×（速さ ÷ 500）² にし、--calc をやり直す
 * =========================================================================== */

/* ターンごとの速さ [mm/s] と角加速度 [deg/s²] */
#define T1000_BIG90_SPEED_MM_S    1000.0f
#define T1000_BIG90_ALPHA_DEG_S2  40000.0f
#define T1000_BIG180_SPEED_MM_S   1000.0f
#define T1000_BIG180_ALPHA_DEG_S2 40000.0f
#define T1000_IN45_SPEED_MM_S     1000.0f
#define T1000_IN45_ALPHA_DEG_S2   40000.0f
#define T1000_IN135_SPEED_MM_S    1000.0f
#define T1000_IN135_ALPHA_DEG_S2  40000.0f
#define T1000_OUT45_SPEED_MM_S    1000.0f
#define T1000_OUT45_ALPHA_DEG_S2  40000.0f
#define T1000_OUT135_SPEED_MM_S   1000.0f
#define T1000_OUT135_ALPHA_DEG_S2 40000.0f
#define T1000_V90_SPEED_MM_S      1000.0f
#define T1000_V90_ALPHA_DEG_S2    40000.0f

/* 実機で足す前距離・後距離 [mm]。まだ実機で合わせていないので、はじめは組 1 で合わせた値と同じにしてある
 * （1000mm/s では横向きの加速度が大きく、空回りが増えるが、吸引も 55g から 130g に強くなって空回りしにくくなったので、
 * どちらに動くかわからないため）。モード3（TURN_TEST_TURN_SET を 2 にする）で走らせて合わせる */
#define T1000_BIG90_PRE_ADJUST_MM   BIG90_PRE_ADJUST_MM
#define T1000_BIG90_POST_ADJUST_MM  BIG90_POST_ADJUST_MM
#define T1000_BIG180_PRE_ADJUST_MM  BIG180_PRE_ADJUST_MM
#define T1000_BIG180_POST_ADJUST_MM BIG180_POST_ADJUST_MM
#define T1000_BIG180_WIDTH_ADJUST_MM BIG180_WIDTH_ADJUST_MM  /* 大回り 180° の幅に足す分（組 1 の BIG180_WIDTH_ADJUST_MM と同じ使い方） */
#define T1000_OUT45_STRAIGHT_MIN_MM  OUT45_STRAIGHT_MIN_MM   /* 斜め出 45° の前距離・後距離の短いほう（組 1 と同じ） */
#define T1000_IN45_PRE_ADJUST_MM    IN45_PRE_ADJUST_MM
#define T1000_IN45_POST_ADJUST_MM   IN45_POST_ADJUST_MM
#define T1000_IN135_PRE_ADJUST_MM   IN135_PRE_ADJUST_MM
#define T1000_IN135_POST_ADJUST_MM  IN135_POST_ADJUST_MM
#define T1000_OUT45_PRE_ADJUST_MM   OUT45_PRE_ADJUST_MM
#define T1000_OUT45_POST_ADJUST_MM  OUT45_POST_ADJUST_MM
#define T1000_OUT135_PRE_ADJUST_MM  OUT135_PRE_ADJUST_MM
#define T1000_OUT135_POST_ADJUST_MM OUT135_POST_ADJUST_MM
#define T1000_V90_PRE_ADJUST_MM     V90_PRE_ADJUST_MM
#define T1000_V90_POST_ADJUST_MM    V90_POST_ADJUST_MM

/* 最高角速度・前距離・後距離（test_turn --calc の出力の、組 2 の行） */
/* 前距離・後距離の短いほう 3.0mm で計算（test/test_turn.c --calc）。大回り 180° は幅 98mm（90 + T1000_BIG180_WIDTH_ADJUST_MM） */
/* 大回り 90°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 12791mm/s²） */
#define T1000_BIG90_OMEGA_DEG_S 732.9f
#define T1000_BIG90_PRE_MM 3.0f
#define T1000_BIG90_POST_MM 3.1f
/* 大回り 180°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 20721mm/s²） */
#define T1000_BIG180_OMEGA_DEG_S 1187.2f
#define T1000_BIG180_PRE_MM 3.0f
#define T1000_BIG180_POST_MM 3.0f
/* 斜め入り 45°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 12315mm/s²） */
#define T1000_IN45_OMEGA_DEG_S 705.6f
#define T1000_IN45_PRE_MM 3.0f
#define T1000_IN45_POST_MM 22.0f
/* 斜め入り 135°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 22604mm/s²） */
#define T1000_IN135_OMEGA_DEG_S 1295.1f
#define T1000_IN135_PRE_MM 10.3f
#define T1000_IN135_POST_MM 3.1f
/* 斜め出 45°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 12303mm/s²） */
#define T1000_OUT45_OMEGA_DEG_S 704.9f
#define T1000_OUT45_PRE_MM 21.6f
#define T1000_OUT45_POST_MM 3.4f
/* 斜め出 135°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 22726mm/s²） */
#define T1000_OUT135_OMEGA_DEG_S 1302.1f
#define T1000_OUT135_PRE_MM 3.0f
#define T1000_OUT135_POST_MM 10.9f
/* V90°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 22743mm/s²） */
#define T1000_V90_OMEGA_DEG_S 1303.1f
#define T1000_V90_PRE_MM 3.0f
#define T1000_V90_POST_MM 3.1f

/* 最短走行 No.6 の経路を選ぶとき（maze/dijkstra.c の走る時間の見積もり）に、どのターンも曲がるとする速さ [mm/s]。
 * 組 1 の FAST_TURN_SPEED_MM_S と同じ使い方。組 2 のターンごとの速さのいちばん遅いもの以下にする */
#define T1000_PATH_TURN_SPEED_MM_S 1000.0f

/* ===========================================================================
 * 組 3：ゆるいターン 1200mm/s・きついターン 1000mm/s（2026-11-11。作者の依頼）
 * 2026-11-10 の吸引の力（5.0V で 130g）から出した見込みでは、滑り始める加速度は約 21600mm/s²。
 * ゆるいターンは 1000mm/s で横向きの加速度が約 12800mm/s² なので、1200mm/s（1.44 倍で約 17500〜18400mm/s²。
 * 滑り始めの約 81〜85%）まで上げる。きついターンは 1000mm/s ですでに約 20700〜22700mm/s² なので、組 2 のまま。
 * きついターン 4 つは、組 2 の値（T1000_…。実機で足す分も）をそのまま使う（ctrl/run.c の fast_turn_values_set3()）。
 * ここには、ゆるいターン 3 つの値だけを置く。角加速度は、組 1・2 と同じく 10000 ×（速さ ÷ 500）² = 57600deg/s²
 * =========================================================================== */

/* ゆるいターンの速さ [mm/s] と角加速度 [deg/s²] */
#define T1200_BIG90_SPEED_MM_S    1200.0f
#define T1200_BIG90_ALPHA_DEG_S2  57600.0f
#define T1200_IN45_SPEED_MM_S     1200.0f
#define T1200_IN45_ALPHA_DEG_S2   57600.0f
#define T1200_OUT45_SPEED_MM_S    1200.0f
#define T1200_OUT45_ALPHA_DEG_S2  57600.0f

/* 実機で足す前距離・後距離 [mm]。まだ合わせていないので、組 2 の値をそのまま使う（組 2 も、まだ組 1 の値のまま）。
 * モード3（TURN_TEST_TURN_SET を 3 にする）で走らせて合わせる */
#define T1200_BIG90_PRE_ADJUST_MM   T1000_BIG90_PRE_ADJUST_MM
#define T1200_BIG90_POST_ADJUST_MM  T1000_BIG90_POST_ADJUST_MM
#define T1200_IN45_PRE_ADJUST_MM    T1000_IN45_PRE_ADJUST_MM
#define T1200_IN45_POST_ADJUST_MM   T1000_IN45_POST_ADJUST_MM
#define T1200_OUT45_PRE_ADJUST_MM   T1000_OUT45_PRE_ADJUST_MM
#define T1200_OUT45_POST_ADJUST_MM  T1000_OUT45_POST_ADJUST_MM
#define T1200_OUT45_STRAIGHT_MIN_MM T1000_OUT45_STRAIGHT_MIN_MM  /* 斜め出 45° の前距離・後距離の短いほう（組 2 と同じ） */

/* 最高角速度・前距離・後距離（test_turn --calc の出力の、組 3 の行） */
/* 前距離・後距離の短いほう 3.0mm で計算（test/test_turn.c --calc） */
/* 大回り 90°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 18392mm/s²） */
#define T1200_BIG90_OMEGA_DEG_S 878.2f
#define T1200_BIG90_PRE_MM 3.0f
#define T1200_BIG90_POST_MM 3.3f
/* 斜め入り 45°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 17660mm/s²） */
#define T1200_IN45_OMEGA_DEG_S 843.2f
#define T1200_IN45_PRE_MM 3.0f
#define T1200_IN45_POST_MM 21.6f
/* 斜め出 45°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 17478mm/s²） */
#define T1200_OUT45_OMEGA_DEG_S 834.5f
#define T1200_OUT45_PRE_MM 21.4f
#define T1200_OUT45_POST_MM 3.2f

/* 最短走行 No.7 の経路を選ぶとき（maze/dijkstra.c の走る時間の見積もり）に、どのターンも曲がるとする速さ [mm/s]。
 * 組 3 のターンごとの速さのいちばん遅いもの（きついターンの 1000mm/s）以下にする */
#define T1200_PATH_TURN_SPEED_MM_S 1000.0f

/* ===========================================================================
 * 組 5：ゆるいターン 1300mm/s・きついターン 1100mm/s（2026-11-21 の大会で作者の依頼で足した。最短走行 No.9 が使う）
 * 角加速度は、組 1〜3 と同じく 10000 ×（速さ ÷ 500）²（1300mm/s で 67600、1100mm/s で 48400deg/s²）。
 * 横向きの加速度は、ゆるいターンで約 21000〜21600、きついターンで約 25000〜27500mm/s²（下の --calc の行）。
 * 5.0V の吸引で滑り始める見込み（約 21600mm/s²）を超えるので、No.9 は 7.0V で吸う（SHORTEST9_SUCTION_V。7.0V で約 27100mm/s²）。
 * それでも、きついターンは滑り始めの見込みとほぼ同じなので、滑るかもしれない。前距離・後距離に足す分は、組 2 と同じ（組 1 のまま。合わせていない）
 * =========================================================================== */

/* ターンごとの速さ [mm/s] と角加速度 [deg/s²] */
#define T1300_BIG90_SPEED_MM_S      1300.0f
#define T1300_BIG90_ALPHA_DEG_S2      67600.0f
#define T1300_BIG180_SPEED_MM_S     1100.0f
#define T1300_BIG180_ALPHA_DEG_S2     48400.0f
#define T1300_IN45_SPEED_MM_S       1300.0f
#define T1300_IN45_ALPHA_DEG_S2       67600.0f
#define T1300_IN135_SPEED_MM_S      1100.0f
#define T1300_IN135_ALPHA_DEG_S2      48400.0f
#define T1300_OUT45_SPEED_MM_S      1300.0f
#define T1300_OUT45_ALPHA_DEG_S2      67600.0f
#define T1300_OUT135_SPEED_MM_S     1100.0f
#define T1300_OUT135_ALPHA_DEG_S2     48400.0f
#define T1300_V90_SPEED_MM_S        1100.0f
#define T1300_V90_ALPHA_DEG_S2        48400.0f

/* 実機で足す前距離・後距離 [mm]。まだ合わせていないので、組 2 の値（＝組 1 の値）をそのまま使う */
#define T1300_BIG90_PRE_ADJUST_MM  T1000_BIG90_PRE_ADJUST_MM
#define T1300_BIG90_POST_ADJUST_MM T1000_BIG90_POST_ADJUST_MM
#define T1300_BIG180_PRE_ADJUST_MM  T1000_BIG180_PRE_ADJUST_MM
#define T1300_BIG180_POST_ADJUST_MM T1000_BIG180_POST_ADJUST_MM
#define T1300_IN45_PRE_ADJUST_MM  T1000_IN45_PRE_ADJUST_MM
#define T1300_IN45_POST_ADJUST_MM T1000_IN45_POST_ADJUST_MM
#define T1300_IN135_PRE_ADJUST_MM  T1000_IN135_PRE_ADJUST_MM
#define T1300_IN135_POST_ADJUST_MM T1000_IN135_POST_ADJUST_MM
#define T1300_OUT45_PRE_ADJUST_MM  T1000_OUT45_PRE_ADJUST_MM
#define T1300_OUT45_POST_ADJUST_MM T1000_OUT45_POST_ADJUST_MM
#define T1300_OUT135_PRE_ADJUST_MM  T1000_OUT135_PRE_ADJUST_MM
#define T1300_OUT135_POST_ADJUST_MM T1000_OUT135_POST_ADJUST_MM
#define T1300_V90_PRE_ADJUST_MM  T1000_V90_PRE_ADJUST_MM
#define T1300_V90_POST_ADJUST_MM T1000_V90_POST_ADJUST_MM
#define T1300_BIG180_WIDTH_ADJUST_MM T1000_BIG180_WIDTH_ADJUST_MM  /* 大回り 180° の幅に足す分（組 2 と同じ） */
#define T1300_OUT45_STRAIGHT_MIN_MM  T1000_OUT45_STRAIGHT_MIN_MM   /* 斜め出 45° の前距離・後距離の短いほう（組 2 と同じ） */

/* 最高角速度・前距離・後距離（test_turn --calc の出力の、組 5 の行） */
/* 前距離・後距離の短いほう 3.0mm で計算（斜め出 45° は OUT45_STRAIGHT_MIN_MM。test/test_turn.c --calc） */
/* 大回り 90°（1300mm/s、角加速度 67600deg/s²。横向きの加速度はいちばん大きいとき 21569mm/s²） */
#define T1300_BIG90_OMEGA_DEG_S 950.6f
#define T1300_BIG90_PRE_MM 3.0f
#define T1300_BIG90_POST_MM 3.3f
/* 大回り 180°（1100mm/s、角加速度 48400deg/s²。横向きの加速度はいちばん大きいとき 25071mm/s²） */
#define T1300_BIG180_OMEGA_DEG_S 1305.9f
#define T1300_BIG180_PRE_MM 3.0f
#define T1300_BIG180_POST_MM 3.0f
/* 斜め入り 45°（1300mm/s、角加速度 67600deg/s²。横向きの加速度はいちばん大きいとき 20682mm/s²） */
#define T1300_IN45_OMEGA_DEG_S 911.5f
#define T1300_IN45_PRE_MM 3.0f
#define T1300_IN45_POST_MM 22.1f
/* 斜め入り 135°（1100mm/s、角加速度 48400deg/s²。横向きの加速度はいちばん大きいとき 27395mm/s²） */
#define T1300_IN135_OMEGA_DEG_S 1426.9f
#define T1300_IN135_PRE_MM 10.5f
#define T1300_IN135_POST_MM 3.4f
/* 斜め出 45°（1300mm/s、角加速度 67600deg/s²。横向きの加速度はいちばん大きいとき 20658mm/s²） */
#define T1300_OUT45_OMEGA_DEG_S 910.5f
#define T1300_OUT45_PRE_MM 21.6f
#define T1300_OUT45_POST_MM 3.4f
/* 斜め出 135°（1100mm/s、角加速度 48400deg/s²。横向きの加速度はいちばん大きいとき 27480mm/s²） */
#define T1300_OUT135_OMEGA_DEG_S 1431.4f
#define T1300_OUT135_PRE_MM 3.0f
#define T1300_OUT135_POST_MM 11.1f
/* V90°（1100mm/s、角加速度 48400deg/s²。横向きの加速度はいちばん大きいとき 27460mm/s²） */
#define T1300_V90_OMEGA_DEG_S 1430.3f
#define T1300_V90_PRE_MM 3.0f
#define T1300_V90_POST_MM 3.5f

/* 最短走行 No.9 の経路を選ぶときに、どのターンも曲がるとする速さ [mm/s]（組 5 のいちばん遅いターン 1100mm/s 以下） */
#define T1300_PATH_TURN_SPEED_MM_S 1100.0f

/* ===========================================================================
 * 組 6：ゆるいターン 1400mm/s・きついターン 1200mm/s（2026-11-21 の大会で作者の依頼で足した。最短走行 No.11・No.12 が使う）
 * 角加速度は、組 1〜5 と同じく 10000 ×（速さ ÷ 500）²（1400mm/s で 78400、1200mm/s で 57600deg/s²）。
 * 横向きの加速度は、ゆるいターンで約 23900〜25000、きついターンで約 29800〜32700mm/s²（下の --calc の行）。
 * 7.0V の吸引で滑り始める見込み（約 27100mm/s²）を、きついターンは超える。滑る見込みが高い。前距離・後距離に足す分は、組 2 と同じ（組 1 のまま）
 * =========================================================================== */

/* ターンごとの速さ [mm/s] と角加速度 [deg/s²] */
#define T1400_BIG90_SPEED_MM_S      1400.0f
#define T1400_BIG90_ALPHA_DEG_S2      78400.0f
#define T1400_BIG180_SPEED_MM_S     1200.0f
#define T1400_BIG180_ALPHA_DEG_S2     57600.0f
#define T1400_IN45_SPEED_MM_S       1400.0f
#define T1400_IN45_ALPHA_DEG_S2       78400.0f
#define T1400_IN135_SPEED_MM_S      1200.0f
#define T1400_IN135_ALPHA_DEG_S2      57600.0f
#define T1400_OUT45_SPEED_MM_S      1400.0f
#define T1400_OUT45_ALPHA_DEG_S2      78400.0f
#define T1400_OUT135_SPEED_MM_S     1200.0f
#define T1400_OUT135_ALPHA_DEG_S2     57600.0f
#define T1400_V90_SPEED_MM_S        1200.0f
#define T1400_V90_ALPHA_DEG_S2        57600.0f

/* 実機で足す前距離・後距離 [mm]。まだ合わせていないので、組 2 の値（＝組 1 の値）をそのまま使う */
#define T1400_BIG90_PRE_ADJUST_MM  T1000_BIG90_PRE_ADJUST_MM
#define T1400_BIG90_POST_ADJUST_MM T1000_BIG90_POST_ADJUST_MM
#define T1400_BIG180_PRE_ADJUST_MM  T1000_BIG180_PRE_ADJUST_MM
#define T1400_BIG180_POST_ADJUST_MM T1000_BIG180_POST_ADJUST_MM
#define T1400_IN45_PRE_ADJUST_MM  T1000_IN45_PRE_ADJUST_MM
#define T1400_IN45_POST_ADJUST_MM T1000_IN45_POST_ADJUST_MM
#define T1400_IN135_PRE_ADJUST_MM  T1000_IN135_PRE_ADJUST_MM
#define T1400_IN135_POST_ADJUST_MM T1000_IN135_POST_ADJUST_MM
#define T1400_OUT45_PRE_ADJUST_MM  T1000_OUT45_PRE_ADJUST_MM
#define T1400_OUT45_POST_ADJUST_MM T1000_OUT45_POST_ADJUST_MM
#define T1400_OUT135_PRE_ADJUST_MM  T1000_OUT135_PRE_ADJUST_MM
#define T1400_OUT135_POST_ADJUST_MM T1000_OUT135_POST_ADJUST_MM
#define T1400_V90_PRE_ADJUST_MM  T1000_V90_PRE_ADJUST_MM
#define T1400_V90_POST_ADJUST_MM T1000_V90_POST_ADJUST_MM
#define T1400_BIG180_WIDTH_ADJUST_MM T1000_BIG180_WIDTH_ADJUST_MM  /* 大回り 180° の幅に足す分（組 2 と同じ） */
#define T1400_OUT45_STRAIGHT_MIN_MM  T1000_OUT45_STRAIGHT_MIN_MM   /* 斜め出 45° の前距離・後距離の短いほう（組 2 と同じ） */

/* 最高角速度・前距離・後距離（test_turn --calc の出力の、組 6 の行） */
/* 前距離・後距離の短いほう 3.0mm で計算（斜め出 45° は OUT45_STRAIGHT_MIN_MM。test/test_turn.c --calc） */
/* 大回り 90°（1400mm/s、角加速度 78400deg/s²。横向きの加速度はいちばん大きいとき 25043mm/s²） */
#define T1400_BIG90_OMEGA_DEG_S 1024.9f
#define T1400_BIG90_PRE_MM 3.1f
#define T1400_BIG90_POST_MM 3.7f
/* 大回り 180°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 29835mm/s²） */
#define T1400_BIG180_OMEGA_DEG_S 1424.5f
#define T1400_BIG180_PRE_MM 3.0f
#define T1400_BIG180_POST_MM 3.0f
/* 斜め入り 45°（1400mm/s、角加速度 78400deg/s²。横向きの加速度はいちばん大きいとき 23936mm/s²） */
#define T1400_IN45_OMEGA_DEG_S 979.6f
#define T1400_IN45_PRE_MM 3.0f
#define T1400_IN45_POST_MM 21.5f
/* 斜め入り 135°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 32430mm/s²） */
#define T1400_IN135_OMEGA_DEG_S 1548.4f
#define T1400_IN135_PRE_MM 10.1f
#define T1400_IN135_POST_MM 3.0f
/* 斜め出 45°（1400mm/s、角加速度 78400deg/s²。横向きの加速度はいちばん大きいとき 23976mm/s²） */
#define T1400_OUT45_OMEGA_DEG_S 981.2f
#define T1400_OUT45_PRE_MM 21.7f
#define T1400_OUT45_POST_MM 3.5f
/* 斜め出 135°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 32682mm/s²） */
#define T1400_OUT135_OMEGA_DEG_S 1560.4f
#define T1400_OUT135_PRE_MM 3.0f
#define T1400_OUT135_POST_MM 10.8f
/* V90°（1200mm/s、角加速度 57600deg/s²。横向きの加速度はいちばん大きいとき 32609mm/s²） */
#define T1400_V90_OMEGA_DEG_S 1556.9f
#define T1400_V90_PRE_MM 3.0f
#define T1400_V90_POST_MM 3.3f

/* 最短走行 No.11・12 の経路を選ぶときに、どのターンも曲がるとする速さ [mm/s]（組 6 のいちばん遅いターン 1200mm/s 以下） */
#define T1400_PATH_TURN_SPEED_MM_S 1200.0f


/* 大回り・斜めのターンを始めるときに、今の目標の向き（ctrl/control.c の「目標の向き」）の迷路の向き（45° ごと）からのずれを、曲がる角度から引いて、
 * ターンが迷路の向きでちょうど終わるようにする。そのとき直すいちばん大きい角度 [deg]（ctrl/run.c の fast_turn()。2026-12-07）。
 * 前距離の直進の終わりで、横の壁の補正などで 1〜2° 傾いていることがあり、そのまま曲がると傾きがターンのあとにも残って、
 * ターンが続くと横のずれがたまる（2026-11-22 の大会で、ターンが続くところで柱に当たった）。KOGUMA-Mk4 では、
 * 迷路を通しで走るシミュレーションで、柱に当たったのが 15 個中 9 個から 0 個になった。
 * 読み違いで大きく直さないように 5° までにする。直さないときは 0.0f にする */
#define TURN_HEADING_FIX_LIMIT_DEG 5.0f

/* モード3（ターンの調整。sys/turn_test.c）で走らせる組（1〜6 のどれか）。2026-11-10 に、組 2 を合わせるため 2 にした。
 * 2026-12-08 に、組 1 を合わせ直すため 1 にした。ほかの組を走らせたいときは、その番号にして書き込み直す */
#define TURN_TEST_TURN_SET 1

/* モード3（ターンの調整）で吸う電圧 [V]（2026-11-10）。最短走行の、その組を使う No. と同じ電圧にする
 * （組 1 なら config/run_params.h の SHORTEST4_SUCTION_V・SHORTEST5_SUCTION_V、組 2 なら SHORTEST6_SUCTION_V、
 * 組 3 なら SHORTEST7_SUCTION_V）。
 * 吸う強さで滑り方が変わり、前距離・後距離に足す分も変わるため */
#define TURN_TEST_SUCTION_V 5.0f

#endif /* CONFIG_TURN_PARAMS_H */
