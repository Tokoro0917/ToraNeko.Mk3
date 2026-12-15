/*
 * run_params.h
 * 探索の動きの値（速さ、スラローム、その場旋回、区画の大きさ）。ctrl/run.c と sys/adjust.c が使う
 *
 * 調整の動き（モード2）と探索（モード0）で同じ値を使うので、ここに 1 か所にまとめる。
 */
#ifndef CONFIG_RUN_PARAMS_H
#define CONFIG_RUN_PARAMS_H

/* ---- 区画と、スタートの位置 ---- */

#define HALF_CELL_MM 45.0f  /* 区画の半分 [mm]（ハーフの 1 区画は 90mm） */
#define CELL_MM      90.0f  /* 1 区画 [mm] */

/* スタート区画で、機体のお尻を後ろの壁に付けて置いたとき、タイヤの軸が区画のまん中から何 mm 後ろにあるか。
 * 壁の内側は区画のまん中から 42mm 後ろ（区画の半分 45mm − 壁の厚さの半分 3mm）、
 * タイヤの軸は基板の後ろの端から 32mm 前（hardware/kicad/TORANEKO.Mk3 の配置ガイドの図から。
 * 基板は前後 64mm で、軸はそのまん中）なので、42 − 32 = 10mm。実機で合わせる */
#define START_OFFSET_MM 10.0f

/* ---- 探索の直進 ---- */

#define SEARCH_SPEED_MM_S  300.0f   /* 探索の速さ [mm/s] */
#define SEARCH_ACCEL_MM_S2 1000.0f  /* 探索の加速度 [mm/s²]（止まったところから 45mm で 300mm/s になる） */

/* 探索の時間の上限 [ms]（モード0 のどの No. も。2026-12-14。作者の依頼。sys/explore.c の先頭のコメントの「時間で帰る」）。
 * 探索を始めて（スタート区画から走り出して）からこれだけたったら、ゴールに着いていなくても、未知壁探索・全面探索の途中でも、
 * スタートだけを目的地にして帰ってくる。帰り道のあいだは時間を見ない（必ずスタートまで戻る）。
 * どちらを使うかは、モード7 No.13 で選んだ大会の迷路の大きさで決まる（sys/goal.c。一度も選んでいなければ 16×16）。
 * 帰り道にかかる時間を残して決める。PC の試験では、帰り道は 16×16 の迷路（ふつうの大会）で 22〜74 回、
 * 32×32 の迷路（全日本）で 25〜160 回動いた（1 回 0.3〜0.5 秒として、16×16 で最大 40 秒くらい、32×32 で最大 1 分くらい）。
 * 0 にすると、時間では帰らない */
#define EXPLORE_TIME_LIMIT_16_MS 180000  /* ふつうの大会（16×16）：3 分（2026-12-14 に作者が決めた） */
#define EXPLORE_TIME_LIMIT_32_MS 360000  /* 全日本（32×32）：6 分（2026-12-14 に作者が決めた） */

/* 全面探索（今はモード0 No.4。2026-12-14 まではモード0 No.5・6）の、ゴールのあとに動く回数の上限（FULL_SEARCH_MAX_MOVES。2026-11-21 に 1000、大会で 400）は、
 * 2026-12-14 に作者の依頼でなくした。帰るのは、見に行く区画がなくなったときと、上の時間の上限をこえたときだけ */

/* ---- 既知区間加速（探索 No.3・4。見たことのある区画がまっすぐ 2 区画以上続くところ）（仮） ---- */

#define KNOWN_MAX_SPEED_MM_S 600.0f   /* 最高速 [mm/s] */
#define KNOWN_ACCEL_MM_S2    2000.0f  /* 加速度 [mm/s²]（300 → 600mm/s に 68mm。2 区画あれば上げて戻せる） */

/* ---- 探索のスラローム（小回り 90°） ---- */

#define SLALOM_ANGLE_DEG    90.0f    /* 曲がる角度 [deg] */
#define SLALOM_OMEGA_DEG_S  600.0f   /* 最高の角速度 [deg/s] */
#define SLALOM_ALPHA_DEG_S2 8000.0f  /* 角加速度 [deg/s²] */
/* 前距離・後距離 [mm]（曲がる前・後の直進）。300mm/s、600deg/s、8000deg/s² なら、曲がるあいだに
 * 前へ 40.4mm、横へ 40.3mm 進むので、区画の半分 45mm から引いた値（PC で計算）。
 * 2026-10-24 に実機で、左の区画のまん中で止まった */
#define SLALOM_PRE_MM  4.6f
#define SLALOM_POST_MM 4.7f

/* ---- 最短走行（モード1）の直進。曲がるところは探索と同じスラローム（300mm/s） ---- */

/* No.1：探索と同じ速さ（道を確かめる） */
#define SHORTEST1_MAX_SPEED_MM_S 300.0f   /* 直進の最高速 [mm/s] */
#define SHORTEST1_ACCEL_MM_S2    1000.0f  /* 直進の加速度 [mm/s²] */
/* No.2 */
#define SHORTEST2_MAX_SPEED_MM_S 600.0f
#define SHORTEST2_ACCEL_MM_S2    2000.0f
/* No.3 */
#define SHORTEST3_MAX_SPEED_MM_S 1000.0f
#define SHORTEST3_ACCEL_MM_S2    3000.0f

/* ---- 最短走行（モード1）No.4・5：大回り・斜めのターンで、ターンごとの速さ（config/turn_params.h）で曲がる ----
 * 吸引して走る（吸引 5.0V では 10000mm/s² まで滑らなかった。モード4 の加速度テスト）。
 * ターンは 800mm/s（ゆるいターン）・600mm/s（きついターン）なので、最高速はそれより速くする。
 * 2026-11-04：ターンを合わせたので、仮の値から上げた（直進の速さを実機で確かめるのは、これから）。
 * No.4 はまず確かめる用（加速度は滑らない値の半分くらい）、No.5 はもう一段速くしたもの */

/* 決まり（2026-12-14 のレビューで書き足した）：縦横・斜めの直進の最高速は、その No. の組のターンの速さより遅くしない。
 * ターンのあとの直進が最高速より速く始まると、速さが一度に下がるため（sys/shortest.c の speed_limit_ahead_mm_s()）。
 * 今は、組 1 は 800mm/s 以下（No.4 斜め 800）、組 2 は 1150mm/s 以下（No.6 斜め 1200）、組 3 は 1300mm/s 以下（No.8 斜め 1500）で守れている */
/* No.4 */
#define SHORTEST4_MAX_SPEED_MM_S      1000.0f  /* 縦横の直進の最高速 [mm/s] */
#define SHORTEST4_ACCEL_MM_S2         4000.0f  /* 縦横の直進の加速度 [mm/s²] */
#define SHORTEST4_DIAG_MAX_SPEED_MM_S 800.0f   /* 斜めの直進の最高速 [mm/s]（斜めは柱が近いので、縦横より遅くする） */
#define SHORTEST4_DIAG_ACCEL_MM_S2    4000.0f  /* 斜めの直進の加速度 [mm/s²] */
/* No.5 */
#define SHORTEST5_MAX_SPEED_MM_S      1500.0f
#define SHORTEST5_ACCEL_MM_S2         6000.0f
#define SHORTEST5_DIAG_MAX_SPEED_MM_S 1200.0f
#define SHORTEST5_DIAG_ACCEL_MM_S2    6000.0f
/* No.4〜10 の吸引の電圧 [V]（2026-11-10。No. ごとに変えられるようにした。No.1〜3 は吸引しない）。
 * 上限は drv/fan.c の FAN_LIMIT_V（7.0V）。2026-11-10 の吸引の力のテストで、5V 130g、6V 150g、7V 170g。
 * 6V・7V はファンのモーターの定格（3.7V）の 2 倍近いので、熱くなりやすい。続けて何回も走らせない。
 * 吸引を強くすると摩擦も増える（config/ctrl_gains.h の FF_SUCTION_FRICTION_V は 5V で決めた値）。
 * ターンの前距離・後距離も、走るときと同じ電圧で合わせる（モード3 は、走らせる組を使う No. の電圧を自動で使う。sys/turn_test.c）。
 * ターンの組 2 は吸引 5V、組 3 は吸引 7V で滑らない速さにしてあるので（config/turn_params.h）、組 3 を使う No.8〜10 は 7V にする */
#define SHORTEST4_SUCTION_V 5.0f
#define SHORTEST5_SUCTION_V 5.0f
#define SHORTEST6_SUCTION_V 5.0f
#define SHORTEST7_SUCTION_V 5.0f
#define SHORTEST8_SUCTION_V 7.0f   /* 組 3 のターンは吸引 7V で決めた速さなので、いちばん強く吸う（続けて走らせない） */
#define SHORTEST9_SUCTION_V 7.0f   /* No.8 と同じ */
#define SHORTEST10_SUCTION_V 7.0f  /* No.8 と同じ */

/* ■ 2026-12-14 にターンの組を作り直して、No.6〜12 を No.6〜10 に並べ直した（作者が決めた）。
 *   ターンの組 2・3 は、ターンごとに「滑り始めの 8 割まで」の速さ（config/turn_params.h）。
 *   直進の値は、前の No. のものを使った（新しい No.6 ← 前の No.6・7、No.7 ← 前の No.8、No.8 ← 前の No.9、
 *   No.9 ← 前の No.10・11、No.10 ← 前の No.12） */

/* No.6：ターンは組 2（吸引 5V で滑り始めの 8 割まで）。直進は No.5 と同じ */
#define SHORTEST6_MAX_SPEED_MM_S      1500.0f
#define SHORTEST6_ACCEL_MM_S2         6000.0f
#define SHORTEST6_DIAG_MAX_SPEED_MM_S 1200.0f
#define SHORTEST6_DIAG_ACCEL_MM_S2    6000.0f

/* No.7：ターンは No.6 と同じ組 2 で、直進・斜めだけ速くする（前の No.8 の直進。2026-11-21 の大会で決めた値）。
 * 加速度 10000mm/s² は、2026-11-03 の加速度テスト（吸引 5V、そのときの吸引の力 55g）で滑らなかったいちばん大きい値。
 * 今の吸引の力（5V で 130g）でのグリップの上限は約 17300mm/s² なので、まだ余裕がある。
 * 組 2 のきついターンの 850mm/s から 2000mm/s まで上げて戻すのに約 330mm（4 区画くらい。ゆるいターンの 1150mm/s からなら約 270mm）
 * 要るので、短い直進では 2000mm/s まで届かない */
#define SHORTEST7_MAX_SPEED_MM_S      2000.0f
#define SHORTEST7_ACCEL_MM_S2         10000.0f
#define SHORTEST7_DIAG_MAX_SPEED_MM_S 1500.0f
#define SHORTEST7_DIAG_ACCEL_MM_S2    8000.0f

/* No.8：ターンは組 3（吸引 7V で滑り始めの 8 割まで）。直進・斜めは No.7 と同じ。吸引 7.0V（上の SHORTEST8_SUCTION_V） */
#define SHORTEST8_MAX_SPEED_MM_S      2000.0f
#define SHORTEST8_ACCEL_MM_S2         10000.0f
#define SHORTEST8_DIAG_MAX_SPEED_MM_S 1500.0f
#define SHORTEST8_DIAG_ACCEL_MM_S2    8000.0f

/* No.9：ターンと吸引（7.0V）は No.8 と同じ組 3。直進・斜めをもっと速くする（前の No.10・11 の直進）。
 * 7.0V の吸引でのグリップの上限は約 21700mm/s² なので、加速度 12000mm/s² はその内側。モーターが出せる加速度は、
 * 2500mm/s でも約 32000mm/s² の見込み（ctrl/trajectory.c）。組 3 のきついターンの 950mm/s から 2500mm/s まで
 * 上げて戻すのに約 450mm（5 区画くらい。ゆるいターンの 1300mm/s からなら約 380mm）要る */
#define SHORTEST9_MAX_SPEED_MM_S      2500.0f
#define SHORTEST9_ACCEL_MM_S2         12000.0f
#define SHORTEST9_DIAG_MAX_SPEED_MM_S 1800.0f
#define SHORTEST9_DIAG_ACCEL_MM_S2    10000.0f

/* No.10：ターンと吸引（7.0V）は No.8 と同じ組 3。直進・斜めをもっと速くする（前の No.12 の直進）。
 * 加速度 14000mm/s² は、7.0V の吸引でのグリップの上限（約 21700mm/s²）の内側。モーターが出せる加速度は、3000mm/s で約 26000mm/s² の見込み
 * （ただし 2026-11-16 にログから求め直した係数だと、それより 3 割くらい小さい）。組 3 のきついターンの 950mm/s から
 * 3000mm/s まで上げて戻すのに約 580mm（6〜7 区画くらい。ゆるいターンの 1300mm/s からなら約 520mm）要る */
#define SHORTEST10_MAX_SPEED_MM_S      3000.0f
#define SHORTEST10_ACCEL_MM_S2         14000.0f
#define SHORTEST10_DIAG_MAX_SPEED_MM_S 2100.0f
#define SHORTEST10_DIAG_ACCEL_MM_S2    12000.0f

/* ゴールにターンで入って終わるときに止まる加速度 [mm/s²] と、止まるまでの距離の上限 [mm]。
 * ゴールの区画のまん中から壁までは 45mm なので、40mm 以内で止まる。6000mm/s² で 40mm なら 693mm/s から止まれる。
 * 2026-11-10 から、最短走行はゴールに入ってからもう 1 区画進んで止まる（sys/shortest.c の「■ ゴールで止まるところ」）ので、
 * これを使うのは、もう 1 区画進めないとき（ふつうは起きない）だけ */
#define SHORTEST_STOP_ACCEL_MM_S2  6000.0f
#define SHORTEST_STOP_DISTANCE_MM  40.0f

/* ---- 探索の前壁補正（ctrl/run.c。2026-10-28） ----
 * 区画の入口で、その区画に前の壁があるとき、前センサで測った壁までの距離が FRONT_WALL_AT_ENTRY_MM からずれていれば、
 * そのぶん、曲がり始め（スラロームの前距離）と、区画のまん中で止まる位置を直す。
 * 走るうちに前後の位置がずれても、前に壁がある区画で毎回もとに戻る。 */

/* 補正を実際にかけるか（1 かける、0 かけない）。0 でも、かけるはずだった量は測って、モード7 No.1 で出す。
 * 2026-11-03 に 1 にした：前の表を測って直したあと、探索 1 回で 15 回の平均 +1.6mm（−7.0〜+9.3mm）。
 * 同じ場所では前の走りと似たずれが出たので、読み違いではなく本当の前後のずれと考えた。
 * 有効にして探索すると、作者が見て「だいぶ良くなった」（2026-11-03。測ったずれは平均 +2.0mm、−7.0〜+14.8mm。
 * 同じ 2 区画でいつも +8〜+15mm と大きく出る。その前の壁の読み方がずれているらしい）。
 * うまくいかないとき（次の区画で測ったずれが大きくなるなど）は 0 に戻す */
#define FRONT_CORRECTION_ENABLE 1
#define FRONT_WALL_AT_ENTRY_MM   87.0f  /* 区画の入口の辺にいるときの、前の壁までの距離 [mm]（45 + 42） */
/* 左前と右前の距離がこれ以上違うときは、近いほうだけを使う [mm]（2026-11-03）。
 * 探索のログで、片側に横の壁がないと、その側の前センサだけが 10〜17mm 遠く読んでいた（向きのずれは 2° 以下なので、
 * 斜めを向いたせいではない）。前の表は横の壁がある状態で測っていて、横の壁から返ってくる光の分が足りないと、
 * 遠く読む。近いほうは横の壁の光が足りているので、そちらを使う。違いが小さいときは、これまでどおり 2 つの平均 */
#define FRONT_CORRECTION_SENSOR_GAP_MM 6.0f
#define FRONT_CORRECTION_LIMIT_MM 5.0f  /* 直す量の上限 [mm]（センサの読み違いで大きく直さないように。1 回ごとのばらつきが ±5mm ほどあるので、2026-11-03 に 10 → 5） */

/* ---- 壁切れ（ctrl/run.c・ctrl/side_edge.c。2026-10-28 に作り、2026-11-04 に柱も使えるように作り直した） ----
 * 探索の 1 区画の直進と、最短走行の縦横の直進で、横のセンサで見つけた壁の終わり・柱の端から区画の境目を求め、
 * 思っていた境目とのずれだけ、今の直進の残りの距離を直す。端の見つけ方と、端から境目までの距離は ctrl/side_edge.c。
 * 前は「壁あり」のしきい値を切ったところで見ていた（左 53.5・右 56.0mm で見つかった。しきい値が左右でちがうので
 * 左右で 3mm ちがった）。柱だけの山は低くしきい値に届かないので、山の半分で見るようにした（ctrl/side_edge.c）。 */
#define WALL_EDGE_ENABLE      1      /* 探索で、直進の残りを直すか（1 直す、0 測るだけ。測った量はモード7 No.1 で出す） */
/* 最短走行で、直進の残りを直すか。2026-11-04 に、測るだけで最短走行 No.4 を 3 回走らせ、ずれが 950〜1170mm/s でも
 * 0〜3mm と小さかった（logs/20261104-150708・150735・215001 の result）ので 1 にした */
#define FAST_WALL_EDGE_ENABLE 1
#define WALL_EDGE_WINDOW_MM   20.0f  /* いちばん近い境目から、これ以上ずれていたら、読み違いとして使わない [mm] */

/* ---- 探索の横壁合わせ（sys/explore.c・ctrl/run.c。2026-11-02） ----
 * 走っていて、区画の入口で横の壁が SIDE_TOO_CLOSE_MM より近いとわかったら、その区画のまん中で止まり、
 * 近すぎた側の壁のほうへ 90° 回って前壁合わせをし、元の向きに戻ってから探索を続ける（左右のずれと向きを直す）。 */

/* 横壁合わせをするか（1 する、0 しない）。0 でも、近すぎた回数と、いちばん近かった距離は測って、モード7 No.1 で出す。
 * 2026-11-03 に 1 にした：横の表（L・R）を測った値にしたあと、探索で毎回 1 回ずつ 30.0〜31.7mm まで近づいていた
 * （ターンのあとに横へずれたところ）。読み違いではなく本当に近かったので、止まって直す */
#define SIDE_ALIGN_ENABLE 1
/* 横の壁がこれより近ければ「近すぎる」[mm]（区画のまん中で 42mm。10mm 寄っている）。
 * 2026-11-03 に一時的に 40.0f にして実機で動きを見た：止まって 90° 回り、前壁合わせをして元の向きに戻る動きは問題なかった */
#define SIDE_TOO_CLOSE_MM 32.0f

/* ---- 吸引（drv/fan.c。2026-10-28） ---- */

/* 吸引ファンにかける電圧 [V]（2026-11-02 に 2.0 → 5.0。上限は drv/fan.c の FAN_LIMIT_V（2026-11-10 から 7.0V））。
 * 2026-11-02 に作者が測った：5.0V で吸引の力 55g（機体 26g の約 2.1 倍。はかりの皿の上に浮かせて、表示が 55g 減った）。
 * 押しつける力は 26 + 55 = 81g なので、滑らずに出せる加速度は吸引なしの約 3.1 倍（μ = 0.8 なら約 2.5G） */
#define SUCTION_VOLTAGE_V 5.0f
#define SUCTION_RAMP_MS   500   /* 0 から SUCTION_VOLTAGE_V まで上げるのにかける時間 [ms]（急に回して電池の電圧が落ちないように） */

/* 吸引の力のテスト（モード6 No.4。2026-11-10）：1.0V から 1V ずつ 7.0V まで、1 段 5 秒ずつ回す。
 * 2026-11-10 に作者が測った（袋を貼り直し、一次スカートも変えたあと）：
 * 1V 10g、2V 50g、3V 80g、4V 110g、5V 130g、6V 150g、7V 170g（はかりの表示が減った分）。
 * 3V から上は 1V で約 20〜30g ずつ、電圧にほぼ比例して増える（電圧の 2 乗ではない。MODES.md のモード6 No.4） */
#define SUCTION_TEST_STEP_V   1.0f  /* 1 段で上げる電圧 [V] */
#define SUCTION_TEST_STEPS    7     /* 段の数（7 段目が 7.0V。drv/fan.c の上限 FAN_LIMIT_V と同じ。LED も 7 個） */
#define SUCTION_TEST_HOLD_MS  5000  /* 1 段を回す時間 [ms]（はかりの表示が落ち着いてから読めるように） */

/* ---- グリップの上限（最短走行の直進の加速度。2026-11-11。sys/shortest.c の grip_accel_limit_mm_s2()） ----
 * 吸引すると床に押しつけられて、滑りにくくなる。滑り始める加速度は、だいたい
 *   滑り始める加速度 = 吸引なしで滑り始める加速度 ×（機体の重さ + 吸引の力）÷ 機体の重さ
 * （2026-11-03 の加速度テストで、吸引 55g のとき、この式で約 11000mm/s²、測ると 12000mm/s² から滑り始めた）。
 * 最短走行の直進の加速度（No. ごとの SHORTEST*_ACCEL_MM_S2・*_DIAG_ACCEL_MM_S2）は、これに GRIP_MARGIN をかけた値を超えないようにする。
 * 吸引の力は、その No. の吸引の電圧から、下の表（2026-11-10 に測った）で出す（あいだは直線でつなぐ。7V より上は 7V の値）。
 * 今の値だと、吸引なしで約 2900、5V で約 17300、7V で約 21700mm/s²。 */
#define GRIP_NO_SUCTION_SLIP_MM_S2 3600.0f  /* 吸引なしで滑り始める加速度 [mm/s²]（2026-11-03 の加速度テスト。μ 約 0.37） */
#define GRIP_MARGIN                0.8f     /* 滑り始める加速度の何割まで使うか */
#define SUCTION_FORCE_1V_G  10.0f   /* 吸引の電圧ごとの吸引の力 [g]（2026-11-10 に測った。上の SUCTION_TEST の説明） */
#define SUCTION_FORCE_2V_G  50.0f
#define SUCTION_FORCE_3V_G  80.0f
#define SUCTION_FORCE_4V_G  110.0f
#define SUCTION_FORCE_5V_G  130.0f
#define SUCTION_FORCE_6V_G  150.0f
#define SUCTION_FORCE_7V_G  170.0f

/* ---- その場旋回 ---- */

#define PIVOT_OMEGA_DEG_S  720.0f   /* 最高の角速度 [deg/s]（KOGUMA は 2000。まずゆっくり） */
#define PIVOT_ALPHA_DEG_S2 7200.0f  /* 角加速度 [deg/s²]（KOGUMA は 50000。まずゆっくり） */

/* ---- 前壁合わせ ---- */

/* 2026-12-16 に「0.5 秒で必ず終わる」から「合ったら終わる」にした（作者の依頼。KOGUMA の Motor_Robot_Alignment() の終わり方に、
 * ずれの大きさも足したもの。ctrl/run.c の run_front_align()）。次の 3 つがそろった状態が ALIGN_STILL_TIME_MS 続いたら終わる：
 *   - 前の壁との距離のずれが ALIGN_DONE_DISTANCE_MM 以下
 *   - 向きのずれ（左前と右前の距離の差のずれ）が ALIGN_DONE_ANGLE_MM 以下
 *   - その状態が続き始めてから、前後に ALIGN_STILL_MOVE_MM、向きに ALIGN_STILL_ANGLE_DEG より動いていない（止まっている）
 * はじめの ALIGN_MIN_TIME_MS は終わらない（止まったまま始まるので、すぐ「止まっている」になるため）。
 * ALIGN_TIME_MAX_MS たっても合わなければ、あきらめて終わる（その回数を数えて、モード7 No.1 の結果に出す）。
 * ずれの幅は、前壁合わせの終わりのほうで前のセンサの距離が 0.3〜0.8mm ゆれていた（logs/20261104-214926_*・20261110-203956_*）ので、
 * それより少し大きい 1mm にした。2026-12-16 に、作者の「合わせが荒い」で 0.5mm にした（12-16 のログでは、止まっているときの前のセンサの距離のゆれは
 * ±0.2mm くらいだった。logs/20261216-002559_log.txt の 0.4 秒から先。0.5mm で合わずに 1.5 秒まで続くようなら、ここを見直す） */
#define ALIGN_TIME_MAX_MS 1500        /* これだけたっても合わなければ終わる [ms]（それまでは 0.5 秒で必ず終わっていた） */
#define ALIGN_MIN_TIME_MS 100         /* これより早くは終わらない [ms]（KOGUMA の Align_Min_Time と同じ） */
#define ALIGN_STILL_TIME_MS 50        /* 合って止まっている状態がこれだけ続いたら終わる [ms]（KOGUMA の Align_Still_Time と同じ） */
#define ALIGN_DONE_DISTANCE_MM 0.5f   /* 前の壁との距離のずれが、これ以下なら合っている [mm]（2026-12-16 に 1.0 → 0.5。作者：「合わせが荒い」） */
#define ALIGN_DONE_ANGLE_MM 0.5f      /* 左前と右前の距離の差のずれが、これ以下なら合っている [mm]（約 0.5〜1°。同じく 1.0 → 0.5） */
/* 止まっているかは、タイヤの速さではなく、合っている状態のあいだに動いた量で見る（2026-12-16）。
 * はじめは KOGUMA の Align_Still_V と同じく「左右のタイヤの速さがどちらも 10mm/s より遅い」で見ていたが、止まっていても
 * エンコーダから求めた速さが ±15mm/s（左は 44mm/s まで）ぶれて、50ms 続かず、合っているのに 1.5 秒の上限まで終わらなかった
 * （logs/20261216-003459_log.txt。0.3 秒から先は x が 4.2〜4.3mm、角度が 4.8° のまま止まっていた）。
 * 50ms で 0.5mm は 10mm/s と同じ速さ */
#define ALIGN_STILL_MOVE_MM 0.5f      /* 合っている状態のあいだに、前後にこれより動いていなければ止まっている [mm] */
#define ALIGN_STILL_ANGLE_DEG 0.5f    /* 合っている状態のあいだに、向きがこれより変わっていなければ止まっている [deg] */

/* ---- 止まるとき ---- */

#define STOP_SETTLE_MS 100  /* 区画のまん中で止まってから、制御を続けて待つ時間 [ms]（ぴたりと止めるため） */

/* ---- 探索でスタートに戻ったとき、お尻を後ろの壁に当てる（ctrl/run.c の run_search_back_to_wall()。2026-11-10） ----
 * 区画のまん中で北を向いたあと、速さの制御をしながら、まっすぐ後ろへゆっくり下がり、お尻を後ろの壁に押し当てる。
 * まん中から壁までは 10mm（START_OFFSET_MM）なので、それより BACK_TO_WALL_PRESS_MM だけ多く下がるように頼む。
 * 壁に当たって止まると、頼んだ位置との差（数 mm）の分だけ制御が後ろへ押し続けるので、お尻が壁に沿って、向きもそろう。
 * 2026-11-10 に最初は電圧を直接かけていたが、左右の摩擦の違いで片方のタイヤしか回らなかったので、速さの制御にした */
#define BACK_TO_WALL_SPEED_MM_S 50.0f   /* 下がる速さ [mm/s] */
#define BACK_TO_WALL_ACCEL_MM_S2 1000.0f  /* 速くする・遅くする加速度 [mm/s²] */
#define BACK_TO_WALL_PRESS_MM   3.0f    /* 壁まで（START_OFFSET_MM）より多く下がるように頼む分 [mm]（押し当てる強さ） */
#define BACK_TO_WALL_PRESS_MS   200     /* 下がり終わってから、押し当てたまま待つ時間 [ms] */

#endif /* CONFIG_RUN_PARAMS_H */
