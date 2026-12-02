/*
 * timebase.c
 * 時間の取得
 *
 * ms 単位は SysTick（HAL_GetTick）、µs 単位は TIM5 で数える。
 * TIM5 は 32 ビットのタイマーで、CubeMX で 1MHz（1 カウント = 1µs）に設定してある（100MHz を 100 で割る）。
 * 0 から 4294967295 まで数えると 0 に戻る（約 71 分）。2 つの時刻の差は「後 − 前」の引き算で求める。
 * uint32_t の引き算は、途中で 0 に戻っていても正しい差になる（入りきらない分を捨てる決まりのため）。
 */
#include "drv/timebase.h"

#include "main.h"
#include "tim.h"

/* µs を数える TIM5 を動かし始める。起動時に 1 回だけ呼ぶ */
void timebase_init(void)
{
  HAL_TIM_Base_Start(&htim5);
}

/* 起動してからの経過時間 [ms]。SysTick（1ms ごとの割り込み）で数えている */
uint32_t timebase_get_ms(void)
{
  return HAL_GetTick();
}

/* timebase_init() を呼んでからの経過時間 [µs]。約 71 分で 0 に戻る */
uint32_t timebase_get_us(void)
{
  return __HAL_TIM_GET_COUNTER(&htim5);  /* TIM5 の今の数（カウンタ）を読む */
}

/* wait_ms [ms] のあいだ待つ（そのあいだ、ほかのことはしない）。割り込み（制御周期など）は、待っているあいだも動く。
 * SysTick の ms の数が wait_ms だけ進むまで待つ。呼んだのが ms の区切りの途中なら、最初の 1ms は短くなる
 * （wait_ms − 1 〜 wait_ms ms 待つ）。続けて呼ぶと、2 回目からは区切りから数えるので、ちょうど wait_ms ずつになる
 * （1ms ごとに 1000 回測ると、ちょうど約 1 秒）。
 * 2026-12-02 まで使っていた HAL_Delay() は、1ms 足して数えるので、1ms を頼むと約 2ms 待っていた */
void timebase_wait_ms(uint32_t wait_ms)
{
  uint32_t start_ms = timebase_get_ms();
  /* 引き算で経った時間を出す（uint32_t の数が 0 に戻っても、引き算なら正しい経過時間になる） */
  while (timebase_get_ms() - start_ms < wait_ms) {
    /* SysTick の割り込みが ms を数えるのを待つ */
  }
}

/* マイコンのクロック周波数 [Hz]。クロック設定が正しければ 100000000（100MHz） */
uint32_t timebase_get_sysclk_hz(void)
{
  return HAL_RCC_GetSysClockFreq();
}
