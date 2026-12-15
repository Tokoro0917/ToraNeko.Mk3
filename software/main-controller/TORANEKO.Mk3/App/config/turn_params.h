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
 * ■ ターンの組（2026-12-14 に作り直した。作者が決めた）
 * ターンの値は 3 組ある。どの組で曲がるかは、ctrl/run.c の run_fast_set_turn_set() で選ぶ。
 *   - 組 1（下の BIG90_… などの名前）：ゆるいターン 800mm/s、きついターン 600mm/s（吸引 5V）。最短走行 No.4・5 が使う
 *   - 組 2（SET2_BIG90_… などの名前）：吸引 5V で、ターンごとに滑り始めの 8 割まで。最短走行 No.6・7 が使う
 *     （大回り 90°・斜め入り 45°・斜め出 45° は 1150mm/s、大回り 180° は 900mm/s、斜め入り 135°・斜め出 135°・V90° は 850mm/s）
 *   - 組 3（SET3_BIG90_… などの名前）：吸引 7V で、ターンごとに滑り始めの 8 割まで。最短走行 No.8〜10 が使う
 *     （大回り 90° は 1275mm/s、斜め入り 45°・斜め出 45° は 1300mm/s、大回り 180° は 1000mm/s、斜め入り 135°・斜め出 135°・V90° は 950mm/s）
 * 組 2・3 の速さは、tools/turn_shape.py で出した「曲がれるいちばん速い速さ」（README の「ターンの形と、曲がれるいちばん速い速さ」）。
 * 組 1 は、横向きの加速度が滑り始めの約 4 割で余裕があり、実機で合わせてあるので、そのまま残した。
 * それまでの組 2〜6（2026-11-10〜21 に足した。7 つとも 1000mm/s、1200・1000、1000・600、1300・1100、1400・1200mm/s）は、
 * きついターンが滑り始めの 9〜12 割で滑るので、2026-12-14 にやめた（大会で、きついターン 1000mm/s の大回り 180° が外へ約 14mm ふくらんだ）。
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
 *   2026-12-14 にログを調べ直した（2 本とも）：エンコーダの速さとジャイロの角度で位置を足していくと、幅は 98.4mm で、計画の
 *   98mm（90 + BIG180_WIDTH_ADJUST_MM）どおりだった。なので、ずれは、ログに出ないところ（タイヤと床のあいだ）で起きている。
 *   ターン中の左右のタイヤの速さの差は、トレッド幅 25mm で考えた値の 1.46〜1.48 倍だったが、これは大回り 90° でも同じ（1.47 倍）で、
 *   90° はずれが小さいので、これだけでは 180° のずれは説明できない（この 1.47 倍は、TREAD_MM がタイヤの間隔と違っていたため。
 *   2026-12-15 に、CAD のタイヤの位置から TREAD_MM を 35.9mm に直した。config/robot_params.h の TREAD_MM のコメント）。
 *   2026-12-14 から、ターン中の走行ログの wall_p の列に IMU の横の加速度を出すようにした。モード3 No.2・12 などを走らせて、
 *   tools/turn_speed.py にログを渡すと、床の上の速さ ÷ エンコーダの速さ が出る（0.87 くらいなら、空回りで内側を回っている）
 *   横滑り（スリップ角。進む向きが機体の向きより少し遅れて曲がる）では説明できない（2026-12-14 に考えた）：遅れる角度が角速度に
 *   比例するなら、通ったあとは「同じターンを少し遅れて始めた」形になる。90° では外側にずれるが、180° では前後にずれるだけで、
 *   幅は変わらない。180° の幅が狭くなるのは、床の上で、エンコーダより遅く（小さく）回ったときだけ
 *   斜め入り 135°・斜め出 135° は、はじめ同じ式の値（+4.3 / +4.0）を入れたが、最短走行 No.4 の斜め出左 135° で内側の柱に当たった
 *   （logs/20261208-212201_*）。モード3 No.6（斜め出 135°、600mm/s）で測ると、南（内側）に 5mm ずれて止まった
 *   （logs/20261208-212755_*。滑りの式との差も約 6mm 内側。180° と同じく、式では説明できない内側のずれがある）。
 *   北に 5mm 動かすため、前距離（北東）・後距離（西）の両方に +7.1mm 足して +11.4 / +11.1 にした。
 *   斜め入り 135° は斜め出 135° を逆向きに走る形なので、同じ値にした（止まる位置を測りにくいので仮）。大回り 180° は +20 / +20 のまま。
 * ■ 2026-12-15：上の「南（内側）に 5mm」は読み違いだった。作者は No.6 を「最後に南を向く」置き方（turn_test.c のコメントの
 *   置き方を 90° 回した形）で置いていたので、南は進む向き（5mm 行き過ぎ）で、横はずれていなかった。
 *   今の +11.4 / +11.1 で No.6 を 3 本走らせたら、西（機体の右＝外側）に 3・2・2mm、南（行き過ぎ）に 1・2・2mm だった
 *   （logs/20261215-225452_*・225929_*。3 本目はログなし）。平均で外側 2.3mm・行き過ぎ 1.7mm。
 *   前距離（斜めの向きに走る）を 3.3mm 減らすと、止まる位置は内側へ 2.3mm・前（行き過ぎの向き）へ 2.3mm 動く（3.3 ÷ √2 = 2.3）。
 *   後距離（曲がったあとの向きに走る）を 4.0mm 減らすと、後ろへ 4.0mm 動く。前後は 行き過ぎ 1.7 + 2.3 − 4.0 = 0 になる。
 *   なので、斜め出 135° は 前距離 11.4 → 8.1、後距離 11.1 → 7.1 にした。
 *   斜め入り 135° は、逆向きに走る形なので、前距離と後距離を入れ替えた値にした（前距離 7.1、後距離 8.1。まだ実機で測っていない）。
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
 * 2026-11-04：600mm/s で走らせたら、8mm くらい内側を走った（幅 82mm）。98mm で計算する
 * 2026-12-15：98mm で計算した形で、600mm/s で 4mm・300mm/s で 5mm 外側（西）に止まった（幅 94mm・95mm。
 *   logs/20261215-223958_*・224152_*）。はじめ内側と読み違えて +13 にしたが、作者が東西の + を逆に覚えていた
 *   （西を + と思っていた。正しくは東が +）ので、外側だった。計算の幅より約 3.5mm 広く回っているので、93mm で計算する（+8 → +3）。
 *   この 2 本と大回り 90° の 1 本（x=0 y=0）は、滑りの式（tools/turn_fit.py）で 1.4mm のずれに収まる（滑りなしでも 1.7mm）。
 *   なので「大回り 180° だけ速さによらず内側に 13mm 入る」（12-08 に書いた）は、今は起きていない。
 *   最高角速度は tools/turn_shape.py の solve_shape で計算した（この PC では test_turn を実行できないため。
 *   98mm で 712.6 と出て --calc の 712.4 とほぼ同じなので、93mm の 753.9 から同じだけ引いて 753.7 にした）
 *   組 2・3 の幅に足す分は、最高角速度を 98mm で計算してあるので、8.0 のままにした（下の SET2_・SET3_BIG180_WIDTH_ADJUST_MM） */
#define BIG180_WIDTH_ADJUST_MM 3.0f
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
#define IN135_PRE_ADJUST_MM   7.1f
#define IN135_POST_ADJUST_MM  8.1f
#define OUT45_PRE_ADJUST_MM   0.0f
#define OUT45_POST_ADJUST_MM  2.5f
#define OUT135_PRE_ADJUST_MM  8.1f
#define OUT135_POST_ADJUST_MM 7.1f
#define V90_PRE_ADJUST_MM     1.9f
#define V90_POST_ADJUST_MM    1.5f

/* 最高角速度・前距離・後距離（test_turn --calc の出力） */
/* 前距離・後距離の短いほう 3.0mm で計算（test/test_turn.c --calc） */
/* 大回り 90°（800mm/s、角加速度 25600deg/s²。横向きの加速度はいちばん大きいとき 8199mm/s²） */
#define BIG90_OMEGA_DEG_S 587.2f
#define BIG90_PRE_MM 3.0f
#define BIG90_POST_MM 3.2f
/* 大回り 180°（600mm/s、角加速度 14400deg/s²。横向きの加速度はいちばん大きいとき 7893mm/s²）。
 * 幅 93mm（90 + BIG180_WIDTH_ADJUST_MM）で計算（2026-11-04 に 781.0 → 712.4〈幅 98mm〉、
 * 2026-12-15 に 712.4 → 753.7〈幅 93mm〉。BIG180_WIDTH_ADJUST_MM のコメント） */
#define BIG180_OMEGA_DEG_S 753.7f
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
 * 組 2：吸引 5V で、滑り始めの 8 割まで（2026-12-14。作者が決めた。最短走行 No.6・7 が使う）
 * ターンごとに、tools/turn_shape.py で出した「曲がれるいちばん速い速さ」（吸引 5V、滑り始めの 8 割まで）にした。
 * 大回り 90°・斜め入り 45°・斜め出 45° は 1150mm/s、大回り 180° は 900mm/s、斜め入り 135°・斜め出 135°・V90° は 850mm/s。
 * 滑り始める加速度は、吸引 5V で約 21600mm/s² の見込み（README の「機体の速さと電流の見込み」）。横向きの加速度は約 16500〜17100mm/s²
 * =========================================================================== */

/* ターンごとの速さ [mm/s] と角加速度 [deg/s²]（角加速度は 10000 ×（速さ ÷ 500）²。組 1 と同じ決まり） */
#define SET2_BIG90_SPEED_MM_S   1150.0f
#define SET2_BIG90_ALPHA_DEG_S2   52900.0f
#define SET2_BIG180_SPEED_MM_S  900.0f
#define SET2_BIG180_ALPHA_DEG_S2  32400.0f
#define SET2_IN45_SPEED_MM_S    1150.0f
#define SET2_IN45_ALPHA_DEG_S2    52900.0f
#define SET2_IN135_SPEED_MM_S   850.0f
#define SET2_IN135_ALPHA_DEG_S2   28900.0f
#define SET2_OUT45_SPEED_MM_S   1150.0f
#define SET2_OUT45_ALPHA_DEG_S2   52900.0f
#define SET2_OUT135_SPEED_MM_S  850.0f
#define SET2_OUT135_ALPHA_DEG_S2  28900.0f
#define SET2_V90_SPEED_MM_S     850.0f
#define SET2_V90_ALPHA_DEG_S2     28900.0f

/* 実機で足す前距離・後距離 [mm]。
 * ■ 2026-12-15：組 1 を実機で合わせ終わった結果から、計算で出した（作者の依頼。まだ実機で確かめていない）。
 *   組 2 のターンは、組 1 と同じ形を速く曲がるだけ（角加速度は速さの 2 乗に比べて同じ）。滑りがなければ、組 1 と同じ足す分でよい。
 *   速くなると滑りが増えるので、その分だけを滑りの式（tools/turn_fit.py。組 1 のモード3 の 5 本
 *   〈logs/20261215-223804_*・223958_*・224152_*・224931_*・225017_*〉で求めた係数 c −0.25mm、d +1.23mm、s +0.22%。ずれ 1.6mm）で計算して足した：
 *     組 2 の足す分 ＝ 組 1 で実機で合わせた足す分 ＋（式で出した組 2 の速さの足す分 − 式で出した組 1 の速さの足す分）
 *   足した分（前距離・後距離）：大回り 90° +0.7・+2.3、大回り 180° −1.1（前距離だけ）、斜め入り 45°・斜め出 45° −0.2・+1.4、
 *   斜め入り 135°・斜め出 135° +1.5・+2.4、V90° +0.4・+1.2。大回り 180° の幅は、式で組 1 より 2.0mm 狭くなるので、幅に足す分を 3 + 2 = 5mm にした。
 *   式は 800mm/s までのデータで求めたので、1150mm/s では外れるかもしれない。モード3（TURN_TEST_TURN_SET を 2 にする）で確かめる。
 *   → 同じ日に、モード3 No.1（大回り 90°）・No.2（大回り 180°）・No.6（斜め出 135°）を走らせて、3 つとも合っていた（作者が見た） */
#define SET2_BIG90_PRE_ADJUST_MM   2.5f
#define SET2_BIG90_POST_ADJUST_MM  6.6f
#define SET2_BIG180_PRE_ADJUST_MM  18.9f
#define SET2_BIG180_POST_ADJUST_MM 20.0f
#define SET2_IN45_PRE_ADJUST_MM    -0.2f
#define SET2_IN45_POST_ADJUST_MM   3.9f
#define SET2_IN135_PRE_ADJUST_MM   8.6f
#define SET2_IN135_POST_ADJUST_MM  10.5f
#define SET2_OUT45_PRE_ADJUST_MM   -0.2f
#define SET2_OUT45_POST_ADJUST_MM  3.9f
#define SET2_OUT135_PRE_ADJUST_MM  9.6f
#define SET2_OUT135_POST_ADJUST_MM 9.5f
#define SET2_V90_PRE_ADJUST_MM     2.3f
#define SET2_V90_POST_ADJUST_MM    2.7f
#define SET2_BIG180_WIDTH_ADJUST_MM 5.0f  /* 大回り 180° の幅に足す分（組 1 の 3mm に、速くなって狭くなる分 2mm を足した。上のコメント） */
#define SET2_OUT45_STRAIGHT_MIN_MM  OUT45_STRAIGHT_MIN_MM   /* 斜め出 45° の前距離・後距離の短いほう（組 1 と同じ） */

/* 最高角速度・前距離・後距離（test_turn --calc の出力の、この組の行） */
/* 前距離・後距離の短いほう 3.0mm で計算（斜め出 45° は OUT45_STRAIGHT_MIN_MM。test/test_turn.c --calc） */
/* 大回り 90°（1150mm/s、角加速度 52900deg/s²。横向きの加速度はいちばん大きいとき 16898mm/s²） */
#define SET2_BIG90_OMEGA_DEG_S 841.9f
#define SET2_BIG90_PRE_MM 3.0f
#define SET2_BIG90_POST_MM 3.4f
/* 大回り 180°（900mm/s、角加速度 32400deg/s²。横向きの加速度はいちばん大きいとき 17352mm/s²）。
 * 2026-12-15 に幅 98mm の 1068.5 から、幅 95mm（90 + SET2_BIG180_WIDTH_ADJUST_MM）の 1104.7 にした
 * （tools/turn_shape.py の solve_shape で 1105.1。98mm では 1068.9 で --calc より 0.4 大きいので、0.4 引いた） */
#define SET2_BIG180_OMEGA_DEG_S 1104.7f
#define SET2_BIG180_PRE_MM 3.0f
#define SET2_BIG180_POST_MM 3.0f
/* 斜め入り 45°（1150mm/s、角加速度 52900deg/s²。横向きの加速度はいちばん大きいとき 16236mm/s²） */
#define SET2_IN45_OMEGA_DEG_S 808.9f
#define SET2_IN45_PRE_MM 3.0f
#define SET2_IN45_POST_MM 22.1f
/* 斜め入り 135°（850mm/s、角加速度 28900deg/s²。横向きの加速度はいちばん大きいとき 16345mm/s²） */
#define SET2_IN135_OMEGA_DEG_S 1101.8f
#define SET2_IN135_PRE_MM 10.3f
#define SET2_IN135_POST_MM 3.1f
/* 斜め出 45°（1150mm/s、角加速度 52900deg/s²。横向きの加速度はいちばん大きいとき 16235mm/s²） */
#define SET2_OUT45_OMEGA_DEG_S 808.8f
#define SET2_OUT45_PRE_MM 21.6f
#define SET2_OUT45_POST_MM 3.5f
/* 斜め出 135°（850mm/s、角加速度 28900deg/s²。横向きの加速度はいちばん大きいとき 16436mm/s²） */
#define SET2_OUT135_OMEGA_DEG_S 1107.9f
#define SET2_OUT135_PRE_MM 3.0f
#define SET2_OUT135_POST_MM 10.9f
/* V90°（850mm/s、角加速度 28900deg/s²。横向きの加速度はいちばん大きいとき 16485mm/s²） */
#define SET2_V90_OMEGA_DEG_S 1111.2f
#define SET2_V90_PRE_MM 3.0f
#define SET2_V90_POST_MM 3.3f

/* 最短走行 No.6・7 の経路を選ぶとき（maze/dijkstra.c の走る時間の見積もり）に、どのターンも曲がるとする速さ [mm/s]。
 * 組 1 の FAST_TURN_SPEED_MM_S と同じ使い方。この組のいちばん遅いターンの速さにする */
#define SET2_PATH_TURN_SPEED_MM_S 850.0f

/* ===========================================================================
 * 組 3：吸引 7V で、滑り始めの 8 割まで（2026-12-14。作者が決めた。最短走行 No.8〜10 が使う）
 * ターンごとに、tools/turn_shape.py で出した「曲がれるいちばん速い速さ」（吸引 7V、滑り始めの 8 割まで）にした。
 * 大回り 90° は 1275mm/s、斜め入り 45°・斜め出 45° は 1300mm/s、大回り 180° は 1000mm/s、斜め入り 135°・斜め出 135°・V90° は 950mm/s。
 * 滑り始める加速度は、吸引 7V で約 27100mm/s² の見込み。横向きの加速度は約 20600〜21300mm/s²。
 * 7V はファンのモーターの定格（3.7V）の 2 倍近いので、続けて何回も走らせない
 * =========================================================================== */

/* ターンごとの速さ [mm/s] と角加速度 [deg/s²]（角加速度は 10000 ×（速さ ÷ 500）²。組 1 と同じ決まり） */
#define SET3_BIG90_SPEED_MM_S   1275.0f
#define SET3_BIG90_ALPHA_DEG_S2   65025.0f
#define SET3_BIG180_SPEED_MM_S  1000.0f
#define SET3_BIG180_ALPHA_DEG_S2  40000.0f
#define SET3_IN45_SPEED_MM_S    1300.0f
#define SET3_IN45_ALPHA_DEG_S2    67600.0f
#define SET3_IN135_SPEED_MM_S   950.0f
#define SET3_IN135_ALPHA_DEG_S2   36100.0f
#define SET3_OUT45_SPEED_MM_S   1300.0f
#define SET3_OUT45_ALPHA_DEG_S2   67600.0f
#define SET3_OUT135_SPEED_MM_S  950.0f
#define SET3_OUT135_ALPHA_DEG_S2  36100.0f
#define SET3_V90_SPEED_MM_S     950.0f
#define SET3_V90_ALPHA_DEG_S2     36100.0f

/* 実機で足す前距離・後距離 [mm]。まだ実機で合わせていないので、はじめは組 1 の値と同じにしてある。
 * モード3（TURN_TEST_TURN_SET をこの組の番号にする）で走らせて合わせる。
 * （組 2 は 2026-12-15 に、組 1 の結果から計算した値にした。組 3 もいずれ同じやり方で計算できる） */
#define SET3_BIG90_PRE_ADJUST_MM  BIG90_PRE_ADJUST_MM
#define SET3_BIG90_POST_ADJUST_MM BIG90_POST_ADJUST_MM
#define SET3_BIG180_PRE_ADJUST_MM  BIG180_PRE_ADJUST_MM
#define SET3_BIG180_POST_ADJUST_MM BIG180_POST_ADJUST_MM
#define SET3_IN45_PRE_ADJUST_MM  IN45_PRE_ADJUST_MM
#define SET3_IN45_POST_ADJUST_MM IN45_POST_ADJUST_MM
#define SET3_IN135_PRE_ADJUST_MM  IN135_PRE_ADJUST_MM
#define SET3_IN135_POST_ADJUST_MM IN135_POST_ADJUST_MM
#define SET3_OUT45_PRE_ADJUST_MM  OUT45_PRE_ADJUST_MM
#define SET3_OUT45_POST_ADJUST_MM OUT45_POST_ADJUST_MM
#define SET3_OUT135_PRE_ADJUST_MM  OUT135_PRE_ADJUST_MM
#define SET3_OUT135_POST_ADJUST_MM OUT135_POST_ADJUST_MM
#define SET3_V90_PRE_ADJUST_MM  V90_PRE_ADJUST_MM
#define SET3_V90_POST_ADJUST_MM V90_POST_ADJUST_MM
#define SET3_BIG180_WIDTH_ADJUST_MM 8.0f  /* 大回り 180° の幅に足す分（SET3_BIG180_OMEGA_DEG_S は 98mm で計算したので 8.0。組 1 は 2026-12-15 に 3.0 にした） */
#define SET3_OUT45_STRAIGHT_MIN_MM  OUT45_STRAIGHT_MIN_MM   /* 斜め出 45° の前距離・後距離の短いほう（組 1 と同じ） */

/* 最高角速度・前距離・後距離（test_turn --calc の出力の、この組の行） */
/* 前距離・後距離の短いほう 3.0mm で計算（斜め出 45° は OUT45_STRAIGHT_MIN_MM。test/test_turn.c --calc） */
/* 大回り 90°（1275mm/s、角加速度 65025deg/s²。横向きの加速度はいちばん大きいとき 20752mm/s²） */
#define SET3_BIG90_OMEGA_DEG_S 932.5f
#define SET3_BIG90_PRE_MM 3.0f
#define SET3_BIG90_POST_MM 3.4f
/* 大回り 180°（1000mm/s、角加速度 40000deg/s²。横向きの加速度はいちばん大きいとき 20721mm/s²） */
#define SET3_BIG180_OMEGA_DEG_S 1187.2f
#define SET3_BIG180_PRE_MM 3.0f
#define SET3_BIG180_POST_MM 3.0f
/* 斜め入り 45°（1300mm/s、角加速度 67600deg/s²。横向きの加速度はいちばん大きいとき 20682mm/s²） */
#define SET3_IN45_OMEGA_DEG_S 911.5f
#define SET3_IN45_PRE_MM 3.0f
#define SET3_IN45_POST_MM 22.1f
/* 斜め入り 135°（950mm/s、角加速度 36100deg/s²。横向きの加速度はいちばん大きいとき 20448mm/s²） */
#define SET3_IN135_OMEGA_DEG_S 1233.3f
#define SET3_IN135_PRE_MM 10.4f
#define SET3_IN135_POST_MM 3.3f
/* 斜め出 45°（1300mm/s、角加速度 67600deg/s²。横向きの加速度はいちばん大きいとき 20658mm/s²） */
#define SET3_OUT45_OMEGA_DEG_S 910.5f
#define SET3_OUT45_PRE_MM 21.6f
#define SET3_OUT45_POST_MM 3.4f
/* 斜め出 135°（950mm/s、角加速度 36100deg/s²。横向きの加速度はいちばん大きいとき 20517mm/s²） */
#define SET3_OUT135_OMEGA_DEG_S 1237.4f
#define SET3_OUT135_PRE_MM 3.0f
#define SET3_OUT135_POST_MM 11.1f
/* V90°（950mm/s、角加速度 36100deg/s²。横向きの加速度はいちばん大きいとき 20548mm/s²） */
#define SET3_V90_OMEGA_DEG_S 1239.3f
#define SET3_V90_PRE_MM 3.0f
#define SET3_V90_POST_MM 3.4f

/* 最短走行 No.8〜10 の経路を選ぶとき（maze/dijkstra.c の走る時間の見積もり）に、どのターンも曲がるとする速さ [mm/s]。
 * 組 1 の FAST_TURN_SPEED_MM_S と同じ使い方。この組のいちばん遅いターンの速さにする */
#define SET3_PATH_TURN_SPEED_MM_S 950.0f

/* 大回り・斜めのターンを始めるときに、今の目標の向き（ctrl/control.c の「目標の向き」）の迷路の向き（45° ごと）からのずれを、曲がる角度から引いて、
 * ターンが迷路の向きでちょうど終わるようにする。そのとき直すいちばん大きい角度 [deg]（ctrl/run.c の fast_turn()。2026-12-07）。
 * 前距離の直進の終わりで、横の壁の補正などで 1〜2° 傾いていることがあり、そのまま曲がると傾きがターンのあとにも残って、
 * ターンが続くと横のずれがたまる（2026-11-22 の大会で、ターンが続くところで柱に当たった）。KOGUMA-Mk4 では、
 * 迷路を通しで走るシミュレーションで、柱に当たったのが 15 個中 9 個から 0 個になった。
 * 読み違いで大きく直さないように 5° までにする。直さないときは 0.0f にする */
#define TURN_HEADING_FIX_LIMIT_DEG 5.0f

/* モード3（ターンの調整。sys/turn_test.c）で走らせる組（1〜3 のどれか）。2026-11-10 に、組 2 を合わせるため 2 にした。
 * 2026-12-08 に、組 1 を合わせ直すため 1 にした。2026-12-15 に、組 1 を合わせ終わり、組 2 を確かめるため 2 にした。
 * ほかの組を走らせたいときは、その番号にして書き込み直す */
#define TURN_TEST_TURN_SET 2

/* モード3（ターンの調整）で吸う電圧は、2026-12-14 から、走らせる組を使う最短走行の No. の電圧
 * （config/run_params.h の SHORTEST*_SUCTION_V）を自動で使う（sys/turn_test.c の suction_v_of_set()）。
 * それまでの TURN_TEST_SUCTION_V（5.0V で固定）は、組を変えたときに直し忘れると、7V で走る組を 5V で合わせてしまうのでやめた */

#endif /* CONFIG_TURN_PARAMS_H */
