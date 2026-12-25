/*
 * turn_tuning.h
 * 最短走行のターンの「前距離・後距離・角速度」の表。作者がモード3 で合わせて、ここを書きかえる（2026-12-20 に作った）。
 *
 * ■ 書きかえ方
 *   1. config/turn_params.h の TURN_TEST_TURN_SET で、合わせる組（1〜3）を選ぶ
 *   2. モード3 でターンを 1 つ走らせて、止まった位置を見る（No. と止まれば合っている位置は MODES.md のモード3）
 *   3. 下の、その組・そのターンの値を書きかえて、ビルドして書き込み、もう一度走らせる
 *        前距離 *_PRE_MM [mm]        ：増やすと、曲がり始めが遅くなる（曲がる前に、まっすぐ長く進む）
 *        後距離 *_POST_MM [mm]       ：増やすと、曲がったあとに、まっすぐ長く進む
 *        角速度 *_OMEGA_DEG_S [deg/s]：増やすと小さく（内側を）回り、減らすと大きく（外側を）回る。
 *                                       曲がる角度は変わらない（角度は迷路の形で決まっている）
 *
 * ■ 知っておくこと
 *   - 走るときは、ここの値をそのまま使う（ほかの値を足したりしない）
 *   - 柱に合わせて曲がり始めるターン（V90、斜め出 45°・135°）は、迷路の中では「柱を通りすぎてから、
 *     前距離 ＋ 決まったずれ だけ進んだところ」で曲がり始める（config/run_params.h の PILLAR_OFFSET_LEFT_MM・_RIGHT_MM。
 *     2026-12-25 から、ずれは左右 1 つずつで、どのターンも同じ）。
 *     なので、ここで前距離を 1mm 増やせば、迷路の中でも 1mm 遅く曲がり始める（モード3 で合わせた分が、そのまま効く）
 *   - 前距離・後距離は 0 より小さくしない（まっすぐ進む距離なので）
 *   - 速さ・角加速度、計算で出した値（*_CALC_*）、これまでの合わせ方の記録は config/turn_params.h にある。
 *     角速度を大きく変えたときに、計算ではどうなるかを見たいときは、test_turn --calc（config/turn_params.h の先頭のコメント）
 *   - 右に曲がるときも、左と同じ値を使う
 *   - 正面から入るターン（大回り 90°・180°、斜め入り 45°・135°）の前距離は、TURN_PRE_MIN_MM（6.5mm）より短くしない（下の「■ 前距離の下限」）
 *
 * ■ 2026-12-20 に作ったときの値
 * それまでは「計算の値（config/turn_params.h の *_PRE_MM など）＋ 実機で足す分（*_PRE_ADJUST_MM など）」を走っていた。
 * その足したあとの値を、そのまま下に書いた（走り方は変わっていない）。
 *
 * ■ 前距離の下限（2026-12-25。TURN_PRE_PLAN.md）
 * 正面から入るターンは、前距離のあいだに、曲がる区画の前の境目の横の目印（壁の終わり・柱）を見つけて、
 * 前距離を削ったり待ったりして、曲がり始めの位置を直す（ctrl/run.c の run_pre_with_edges()）。
 * 目印が見つかるのは、区画のまん中（前距離の始め）から、壁の終わりで +4.5mm、柱だけで 左 +2.5mm・右 +6.2mm 先。
 * 前距離がこれより短いと、目印が曲がり始めのあとに来て、直せない。いちばん遅い右の柱でも間に合うように、
 * 前距離は 6.5mm 以上にする（test/test_turn.c で、これより短いと失敗にしている）。
 * 大回り 90°・斜め入り 45° は 3mm くらいしかなかったので、2026-12-25 に延ばした：前距離が延びた分は最高角速度を上げて
 * （小さく回って）ターンの終わりの位置を変えないようにし、計算の値（config/turn_params.h の *_CALC_*）に、
 * それまで実機で足していた分をそのまま足した。実機ではまだ確かめていないので、モード3 で合わせ直す
 * （組 1：大回り 90° 4.8 / 7.5 / 587.2 → 6.8 / 9.6 / 605.0、斜め入り 45° 3.0 / 24.1 / 566.9 → 7.0 / 28.3 / 689.4。
 *   組 2・3 も同じやり方。前の値は git の記録にある）
 */
#ifndef CONFIG_TURN_TUNING_H
#define CONFIG_TURN_TUNING_H

/* 正面から入るターンの前距離の下限 [mm]（上の「■ 前距離の下限」） */
#define TURN_PRE_MIN_MM 6.5f

/* ===========================================================================
 * 組 1（最短走行 No.4・5。ゆるいターン 800mm/s、きついターン 600mm/s。吸引 5.0V）
 * =========================================================================== */

/* 大回り 90°（800mm/s） */
#define BIG90_PRE_MM          6.8f
#define BIG90_POST_MM         9.6f
#define BIG90_OMEGA_DEG_S   605.0f

/* 大回り 180°（600mm/s） */
#define BIG180_PRE_MM        23.0f
#define BIG180_POST_MM       23.0f
#define BIG180_OMEGA_DEG_S  753.7f

/* 斜め入り 45°（800mm/s） */
#define IN45_PRE_MM           7.0f
#define IN45_POST_MM         28.3f
#define IN45_OMEGA_DEG_S    689.4f

/* 斜め入り 135°（600mm/s） */
#define IN135_PRE_MM         14.6f
#define IN135_POST_MM         8.2f
#define IN135_OMEGA_DEG_S   780.0f

/* 斜め出 45°（800mm/s） */
#define OUT45_PRE_MM         21.4f
#define OUT45_POST_MM         5.7f
#define OUT45_OMEGA_DEG_S   562.1f

/* 斜め出 135°（600mm/s） */
#define OUT135_PRE_MM        11.1f
#define OUT135_POST_MM       18.2f
#define OUT135_OMEGA_DEG_S  783.4f

/* V90°（600mm/s） */
#define V90_PRE_MM            4.9f
#define V90_POST_MM           4.7f
#define V90_OMEGA_DEG_S     788.7f

/* ===========================================================================
 * 組 2（最短走行 No.6・7。850〜1150mm/s。吸引 5.0V）
 * =========================================================================== */

/* 大回り 90°（1150mm/s） */
#define SET2_BIG90_PRE_MM          7.5f
#define SET2_BIG90_POST_MM        11.8f
#define SET2_BIG90_OMEGA_DEG_S   867.3f

/* 大回り 180°（900mm/s） */
#define SET2_BIG180_PRE_MM        21.9f
#define SET2_BIG180_POST_MM       23.0f
#define SET2_BIG180_OMEGA_DEG_S 1104.7f

/* 斜め入り 45°（1150mm/s） */
#define SET2_IN45_PRE_MM           6.8f
#define SET2_IN45_POST_MM         30.0f
#define SET2_IN45_OMEGA_DEG_S    980.2f

/* 斜め入り 135°（850mm/s） */
#define SET2_IN135_PRE_MM         16.0f
#define SET2_IN135_POST_MM        10.6f
#define SET2_IN135_OMEGA_DEG_S  1101.8f

/* 斜め出 45°（1150mm/s） */
#define SET2_OUT45_PRE_MM         21.4f
#define SET2_OUT45_POST_MM         7.4f
#define SET2_OUT45_OMEGA_DEG_S   808.8f

/* 斜め出 135°（850mm/s） */
#define SET2_OUT135_PRE_MM        12.6f
#define SET2_OUT135_POST_MM       20.4f
#define SET2_OUT135_OMEGA_DEG_S 1107.9f

/* V90°（850mm/s） */
#define SET2_V90_PRE_MM            5.3f
#define SET2_V90_POST_MM           6.0f
#define SET2_V90_OMEGA_DEG_S    1111.2f

/* ===========================================================================
 * 組 3（最短走行 No.8〜10。950〜1300mm/s。吸引 7.5V）
 * =========================================================================== */

/* 大回り 90°（1275mm/s） */
#define SET3_BIG90_PRE_MM          7.8f
#define SET3_BIG90_POST_MM        13.2f
#define SET3_BIG90_OMEGA_DEG_S   961.2f

/* 大回り 180°（1000mm/s） */
#define SET3_BIG180_PRE_MM        21.5f
#define SET3_BIG180_POST_MM       23.0f
#define SET3_BIG180_OMEGA_DEG_S 1216.4f

/* 斜め入り 45°（1300mm/s） */
#define SET3_IN45_PRE_MM           6.7f
#define SET3_IN45_POST_MM         30.4f
#define SET3_IN45_OMEGA_DEG_S   1103.0f

/* 斜め入り 135°（950mm/s） */
#define SET3_IN135_PRE_MM         16.9f
#define SET3_IN135_POST_MM        11.9f
#define SET3_IN135_OMEGA_DEG_S  1233.3f

/* 斜め出 45°（1300mm/s） */
#define SET3_OUT45_PRE_MM         21.3f
#define SET3_OUT45_POST_MM         8.1f
#define SET3_OUT45_OMEGA_DEG_S   910.5f

/* 斜め出 135°（950mm/s） */
#define SET3_OUT135_PRE_MM        13.4f
#define SET3_OUT135_POST_MM       21.7f
#define SET3_OUT135_OMEGA_DEG_S 1237.4f

/* V90°（950mm/s） */
#define SET3_V90_PRE_MM            5.5f
#define SET3_V90_POST_MM           6.7f
#define SET3_V90_OMEGA_DEG_S    1239.3f

#endif /* CONFIG_TURN_TUNING_H */
