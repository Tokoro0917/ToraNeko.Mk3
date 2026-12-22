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
 *   - 柱に合わせて曲がり始めるターン（V90、斜め出 45°、斜め出 左 135°）は、迷路の中では「柱を通りすぎてから、
 *     前距離 ＋ 決まったずれ だけ進んだところ」で曲がり始める（config/run_params.h の PILLAR_OFFSET_*）。
 *     なので、ここで前距離を 1mm 増やせば、迷路の中でも 1mm 遅く曲がり始める（モード3 で合わせた分が、そのまま効く）
 *   - 前距離・後距離は 0 より小さくしない（まっすぐ進む距離なので）
 *   - 速さ・角加速度、計算で出した値（*_CALC_*）、これまでの合わせ方の記録は config/turn_params.h にある。
 *     角速度を大きく変えたときに、計算ではどうなるかを見たいときは、test_turn --calc（config/turn_params.h の先頭のコメント）
 *   - 右に曲がるときも、左と同じ値を使う
 *
 * ■ 2026-12-20 に作ったときの値
 * それまでは「計算の値（config/turn_params.h の *_PRE_MM など）＋ 実機で足す分（*_PRE_ADJUST_MM など）」を走っていた。
 * その足したあとの値を、そのまま下に書いた（走り方は変わっていない）。
 */
#ifndef CONFIG_TURN_TUNING_H
#define CONFIG_TURN_TUNING_H

/* ===========================================================================
 * 組 1（最短走行 No.4・5。ゆるいターン 800mm/s、きついターン 600mm/s。吸引 5.0V）
 * =========================================================================== */

/* 大回り 90°（800mm/s） */
#define BIG90_PRE_MM          4.8f
#define BIG90_POST_MM         7.5f
#define BIG90_OMEGA_DEG_S   587.2f

/* 大回り 180°（600mm/s） */
#define BIG180_PRE_MM        23.0f
#define BIG180_POST_MM       23.0f
#define BIG180_OMEGA_DEG_S  753.7f

/* 斜め入り 45°（800mm/s） */
#define IN45_PRE_MM           3.0f
#define IN45_POST_MM         24.1f
#define IN45_OMEGA_DEG_S    566.9f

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
#define SET2_BIG90_PRE_MM          5.5f
#define SET2_BIG90_POST_MM        10.0f
#define SET2_BIG90_OMEGA_DEG_S   841.9f

/* 大回り 180°（900mm/s） */
#define SET2_BIG180_PRE_MM        21.9f
#define SET2_BIG180_POST_MM       23.0f
#define SET2_BIG180_OMEGA_DEG_S 1104.7f

/* 斜め入り 45°（1150mm/s） */
#define SET2_IN45_PRE_MM           2.8f
#define SET2_IN45_POST_MM         26.0f
#define SET2_IN45_OMEGA_DEG_S    808.9f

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
#define SET3_BIG90_PRE_MM          5.8f
#define SET3_BIG90_POST_MM        11.0f
#define SET3_BIG90_OMEGA_DEG_S   932.5f

/* 大回り 180°（1000mm/s） */
#define SET3_BIG180_PRE_MM        21.5f
#define SET3_BIG180_POST_MM       23.0f
#define SET3_BIG180_OMEGA_DEG_S 1216.4f

/* 斜め入り 45°（1300mm/s） */
#define SET3_IN45_PRE_MM           2.7f
#define SET3_IN45_POST_MM         26.8f
#define SET3_IN45_OMEGA_DEG_S    911.5f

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
