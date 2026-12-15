/*
 * explore.h
 * 探索走行（モード0）：迷路の処理（maze/）に次の行き先を聞き、機体を動かす処理（ctrl/run）で 1 区画ずつ動かす
 *
 * ■ 走り方（MODES.md のモード0。どれも吸引なしのスラローム探索）
 *   EXPLORE_ROUND_TRIP    往復      ：スタート → ゴール → スタート（No.1）
 *   EXPLORE_ONE_WAY       片道      ：スタート → ゴール。ゴールの区画の真ん中で止まる（No.2）
 *   EXPLORE_UNKNOWN_WALLS 未知壁探索：スタート → ゴール → 最短経路の上の見ていない壁を見に行く → スタート
 *                         （モードからは外した。2026-12-14）
 *   EXPLORE_UNKNOWN_WALLS_KNOWN 未知壁探索＋既知区間加速：EXPLORE_UNKNOWN_WALLS と同じ道を通り、行きと帰りで、見たことのある区画が
 *                                 まっすぐ 2 区画以上続くところは、まとめて速く走る（No.3）
 *   EXPLORE_FULL          全面探索  ：スタート → ゴール → まだ見ていない壁がある区画を、近いところから全部見に行く → スタート
 *                         （2026-11-21。モードからは外した。2026-12-14）
 *   EXPLORE_FULL_KNOWN    全面探索＋既知区間加速（No.4）
 *
 * ■ 使い方
 * 機体をスタート区画に北向きに置いてから explore_run() を呼ぶ。走り終わるまで戻ってこない。
 * 迷路は、今 RAM にある迷路の続きから使う（電源を入れた直後なら空の迷路）。
 */
#ifndef SYS_EXPLORE_H
#define SYS_EXPLORE_H

#include <stdbool.h>
#include <stdint.h>

/* 探索の走り方 */
typedef enum {
  EXPLORE_ROUND_TRIP,     /* 往復 */
  EXPLORE_ONE_WAY,        /* 片道 */
  EXPLORE_UNKNOWN_WALLS,  /* 未知壁探索 */
  EXPLORE_UNKNOWN_WALLS_KNOWN,  /* 未知壁探索＋既知区間加速 */
  EXPLORE_FULL,           /* 全面探索 */
  EXPLORE_FULL_KNOWN,     /* 全面探索＋既知区間加速 */
} explore_type_t;

/* 探索の結果 */
typedef enum {
  EXPLORE_RESULT_DONE,      /* 最後まで走った（往復・未知壁探索はスタート、片道はゴールの区画の真ん中で止まっている） */
  EXPLORE_RESULT_FAILSAFE,  /* フェイルセーフで止まった（最後に壁を記録した 5 区画ぶんを戻してから、迷路を保存した。
                             * スタートで後ろの壁へ下がる途中で止まったときは、戻さずに保存した） */
  EXPLORE_RESULT_NO_ROUTE,  /* 目的地（行きはゴール、帰りはスタート）へ行く道がなくなった（壁の読み間違いなど）、
                             * または動きすぎた。その場で止まっている。迷路は保存しない */
  EXPLORE_RESULT_SAVE_FAILED,  /* 最後まで走ったが、迷路を Flash に保存できなかった（2026-12-15）。RAM の迷路はあるので、
                                * 電源を切らなければ最短走行はできる。電源を切ると、前に保存した迷路に戻る */
} explore_result_t;

explore_result_t explore_run(explore_type_t type, int goal_x, int goal_y, int goal_width, int goal_height);
bool explore_was_time_up(void);
uint32_t explore_time_limit_ms(void);

#endif /* SYS_EXPLORE_H */
