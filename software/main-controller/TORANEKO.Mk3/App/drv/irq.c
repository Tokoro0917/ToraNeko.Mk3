/*
 * irq.c
 * 割り込みを少しのあいだ止める・戻す（使い方は irq.h の先頭のコメント）
 */
#include "drv/irq.h"

#include "main.h"

/* 割り込みを止める（CMSIS の __disable_irq()。止めているあいだは、制御周期の割り込みも待たされる） */
void irq_disable(void)
{
  __disable_irq();
}

/* 止めた割り込みを戻す（CMSIS の __enable_irq()） */
void irq_enable(void)
{
  __enable_irq();
}
