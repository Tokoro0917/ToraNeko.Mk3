# Mk4 の回路図の下ごしらえ

Mk4 のメイン基板の回路図を KiCad で描く前に、**Mk3 の回路から何が変わるか**と、**マイコンのピンの割り当て**をまとめたもの。
決めたことのわけは [next-machine.md](./next-machine.md) の各節にある。ここでは「回路図に何を描くか」だけを書く。

- Mk3 の回路：`hardware/kicad/TORANEKO.Mk3/`（[README](../hardware/kicad/TORANEKO.Mk3/README.md)、回路図の PDF）
- Mk3 のピン：`software/main-controller/TORANEKO.Mk3/TORANEKO.Mk3.ioc`（CubeMX）
- 作者の方針：**余計な回路は作らない**（2026-12-11）

## Mk3 から変わるところ

| ブロック | Mk3 | Mk4 | 回路図でやること |
|---|---|---|---|
| マイコン | STM32F411CEU6（UFQFPN48）、水晶 10MHz | **同じ** | ピンの付け替え（下の表） |
| モータードライバ | MP6551 × 2（TIM4 CH1〜4） | **同じ部品**。右モーターだけ TIM2（PA0・PA1）へ | 右の MP6551 の IN1・IN2 の線をつなぎ替える |
| エンコーダ | AS5047P × 2（SPI2）、エンコーダ基板を直角にはんだ | **同じ**。直角にはんだ付けも同じだが、パッド 6 個を全部エンコーダ基板の内側の面に並べる（Mk3 は内側に 4 個、IC の面に 2 個） | メイン基板の裏のパッド 6 個（MOSI・MISO・SCK・CS・VCC・GND。幅 0.6mm・1.0mm ごと）。位置は `mechanical/mk4_board/README.md` |
| IMU | LSM6DSRXTR（SPI1） | **同じ** | そのまま |
| 壁センサの発光 | OSI5FU3A11C ＋ NCR321PAS × 4、3.3V、Rext 5.1Ω（約 155mA） | **SFH 4045N**（横向き）＋ NCR321PAS × 4。電源と電流は**同じ**（3.3V・約 150mA） | LED の部品を替えるだけ。組A（PB0）・組B（PA7）も同じ |
| 壁センサの受光 | LTR-209 × 4 ＋ 抵抗 | **HST9-B400**（横向きのフォトトランジスタ）× 4 ＋ 抵抗。**基板の裏（下の面）** | 抵抗の値は試し基板（V2・V3）で決める。ADC は同じ PA3〜PA6 |
| 吸引ファン | Q5（MOSFET）の PWM（TIM2 CH2・PA1）＋ D11 | **MP8859**（I2C で電圧を決める昇降圧）。**Q5・D11 はなくす** | 回路図（案）は next-machine.md の 2 の「回路図（案）」。EN は PC14 |
| ToF 距離センサ | なし | **VL53L4CD**。前のえぐりの奥に立てる小さい基板（7 × 5mm）の上 | メイン基板とは 4 本（3.3V・GND・SCL・SDA）でつなぐ。XSHUT は ToF 基板の上で 3.3V に。GPIO1 はつながない |
| I2C | なし | **I2C1（PB8・PB9）**。MP8859（0x60）と VL53L4CD（0x29）が同じ線 | プルアップ 4.7kΩ を 2 本（SCL・SDA → 3.3V）。メイン基板に 1 組だけ |
| 表示 LED | LED1〜7（マイコンから電流を出して点ける） | 7 個のまま。**LED7 だけ PC13 に移し、向きを逆にする**（3.3V → 抵抗 → LED → PC13。Low で点く） | LED7 の抵抗は、電流が 3mA 以下になる値にする |
| 電源 | 2 セル LiPo、3.3V は LXDC55FAAA-203 | **同じ** | そのまま |
| 基板 | 2 層 0.6mm | **4 層 0.8mm**（JLCPCB） | 層の使い方はまだ |

## ピンの割り当て（2026-12-11 に作者が決めた）

作者が選んだ案：**右モーターを TIM2 へ移して、I2C1 を PB8・PB9 に置く**。

Mk3 と変わるピンだけ太字にした。

| ピン | Mk3 | Mk4 | 使う機能（CubeMX での名前） |
|---|---|---|---|
| PA0 | LED7 | **右モーター IN1** | TIM2_CH1 |
| PA1 | ファンの PWM | **右モーター IN2** | TIM2_CH2 |
| PA2 | 電池の電圧 | 電池の電圧 | ADC1_IN2 |
| PA3〜PA6 | 壁センサの受光 1〜4 | 壁センサの受光 1〜4 | ADC1_IN3〜IN6 |
| PA7 | 壁センサの LED 組B | 壁センサの LED 組B | GPIO_Output |
| PA8 | 左エンコーダの CS | 左エンコーダの CS | GPIO_Output |
| PA9 | シリアル送信 | シリアル送信 | USART1_TX |
| PA10 | LED2 | LED2 | GPIO_Output |
| PA11 | LED1 | LED1 | GPIO_Output |
| PA12 | スイッチ | スイッチ | GPIO_Input |
| PA13・PA14 | 書き込み（SWD） | 書き込み（SWD） | SYS |
| PA15 | IMU の CS | IMU の CS | GPIO_Output |
| PB0 | 壁センサの LED 組A | 壁センサの LED 組A | GPIO_Output |
| PB1 | LED6 | LED6 | GPIO_Output |
| PB2 | LED5 | LED5 | GPIO_Output |
| PB3〜PB5 | IMU の SPI | IMU の SPI | SPI1 |
| PB6・PB7 | 左モーター IN1・IN2 | 左モーター IN1・IN2 | TIM4_CH1・CH2 |
| PB8 | 右モーター IN1 | **I2C の SCL** | I2C1_SCL |
| PB9 | 右モーター IN2 | **I2C の SDA** | I2C1_SDA |
| PB10 | LED4 | LED4 | GPIO_Output |
| PB12 | LED3 | LED3 | GPIO_Output |
| PB13〜PB15 | エンコーダの SPI | エンコーダの SPI | SPI2 |
| PC13 | （空き） | **LED7**（Low で点く） | GPIO_Output |
| PC14 | （空き） | **MP8859 の EN**（High でファンが動く） | GPIO_Output |
| PC15 | 右エンコーダの CS | 右エンコーダの CS | GPIO_Output |
| PH0・PH1 | 水晶 | 水晶 | RCC_OSC |

**空きのピンは、なくなる**。PB11 は 48 ピンの形にはない。

### この案にしたわけ

- STM32F411 で I2C に使えるピンは PB6〜PB9（I2C1）、PB10・PB3・PB9（I2C2）、PA8・PB4・PB8（I2C3）だけで、Mk3 ではどれも使っている
- 3 つの案をくらべた。この案は、**動かすのが右モーターの 2 本だけ**ですむ
  - ほかの案：表示 LED を 6 個に減らして XSHUT をつなぐ案、IMU の SPI を SPI3 に移して I2C2 を空ける案
- 右モーターを移す先の TIM2 は、ファンの PWM がなくなって空く。TIM4 と同じ APB1 のタイマー（100MHz）なので、**分周 10・100 数える（100kHz）の設定をそのまま使える**

### 気をつけるところ

- **PC13・PC14 は弱いピン**（データシート：PC13〜PC15 は電流を出す向きには使えない。吸い込む向きでも 3mA まで、速さは 2MHz まで）
  - そこで LED7 は「3.3V → 抵抗 → LED → PC13」とつなぎ、**Low で点く**ようにする（ほかの LED と逆）。プログラムの `led.c` で LED7 だけ逆にする
  - MP8859 の EN は入力なので、電流はほとんど流れない。PC14 でよい
- **MP8859 の EN は、中に 2MΩ のプルダウンがある**。マイコンのリセット中や書き込み中は PC14 が入力（つながっていないのと同じ）になるので、ファンは止まっている。外にプルダウンの抵抗は足さない
- **ToF の XSHUT は 3.3V につなぎっぱなし**にする。ToF は 1 個だけなので、アドレスを変えるために止める必要がない。ToF の基板への線が 1 本減る（3.3V・GND・SCL・SDA の 4 本）
  - そのかわり、ToF だけをやり直す（電源を入れ直す）ことはできない。固まったら機体ごとリセットする
- **ToF の GPIO1 はつながない**。測り終わったかは、I2C で読んで確かめる（ST のドライバの `VL53L4CD_CheckForDataReady`）
- **MP8859 の ALT（異常のお知らせ）もつながない**（ピンがない。異常は I2C で状態を読めばわかる）
- I2C の速さは 400kHz にする（VL53L4CD は 1MHz まで、MP8859 は 400kHz と 3.4MHz に対応。STM32F411 の I2C は 400kHz まで）。プルアップは 4.7kΩ を 1 組。ToF の基板にはプルアップを付けない
- CubeMX で、PB8・PB9 が I2C1 になること、PA0・PA1 が TIM2_CH1・CH2 になることを、ピンを選んで確かめる（回路図を描く前に）

## プログラムで変わるところ（Mk4 のファームウェアを作るとき）

回路図には関係ないが、ピンを変えたので、あとで直すところを書いておく。

| ファイル | 変わること |
|---|---|
| `drv/motor.c` | 右モーターを `htim4` の CH3・CH4 から `htim2` の CH1・CH2 へ |
| `drv/led.c` | LED7 だけ、点けるときに Low を出す |
| `drv/fan.c` | PWM をやめて、MP8859 に I2C で電圧を送る。EN（PC14）で止める |
| （新しく）I2C | MP8859 と VL53L4CD の読み書き |
| （新しく）ToF | ST の VL53L4CD_ULD を使う |

## まだ決めていないこと

- [ ] 4 層の使い方（どの層を GND にするか）
- [ ] 壁センサの受光の抵抗の値（試し基板の V2・V3）
- [ ] MP8859 のコイル・コンデンサの部品（ファンの電流 S7 を測ってから）
- [ ] ToF の基板とメイン基板のつなぎ方（はんだで直角に付けるか、線でつなぐか）
- [ ] 表示 LED の色と抵抗（LED7 は 3mA 以下）
