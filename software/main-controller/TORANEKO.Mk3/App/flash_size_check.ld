/*
 * flash_size_check.ld
 * プログラムが大きくなりすぎて、迷路・ゴールの保存場所に重なっていないかを、ビルドのとき（リンクのとき）に調べる
 *
 * ■ なぜ要るか
 *   Flash は 512KB あり、CubeMX が作った STM32F411xx_FLASH.ld では、全部をプログラムに使ってよいことになっている。
 *   ところが、256KB 目から後ろ（0x08040000 から。セクタ6・7）は、ゴールと迷路の保存場所に使っている（App/drv/flash_memory.c）。
 *   プログラムがそこまで大きくなると、保存するたびにプログラムの一部を消してしまい、動かなくなる。
 *   リンカは、そのままでは何も言わないので、ここで調べて、重なっていたらビルドを失敗させる。
 *   （2026-12-15 に作った。そのときのプログラムは約 117KB で、まだ余裕はたっぷりある）
 *
 * ■ しくみ
 *   これはリンカ（ld）への命令を書いたファイル。CMakeLists.txt で、リンクのときにいっしょに渡している。
 *   CubeMX のファイル（STM32F411xx_FLASH.ld）は書き換えないで、そこで決めている名前を使って調べるだけ。
 *   - _sidata：RAM に置く変数の、はじめの値を Flash に置いた場所（プログラムの最後に置かれる）
 *   - _edata − _sdata：その大きさ
 *   なので、_sidata + (_edata − _sdata) が、Flash の中でプログラムが終わる番地になる。
 *   ASSERT(条件, 文) は、条件が成り立たなければ、文を出してリンクを失敗させる命令。
 *
 * ■ 0x08040000 を変えるとき
 *   App/drv/flash_memory.c の GOAL_AREA_ADDRESS（いちばん前の保存場所）と同じにする
 */
ASSERT(_sidata + (_edata - _sdata) <= 0x08040000, "The program is too big: it overlaps the save area at 0x08040000 (App/drv/flash_memory.c). See App/flash_size_check.ld")
