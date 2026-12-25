/*
 * side_edge.c
 * 横のセンサで、壁の終わり・柱の端（値が下がるところ）を見つけ、そこから区画の境目の位置を求める（2026-11-04）。
 * KOGUMA の docs/pillar_cut_design.md と同じ考え方。壁切れ（ctrl/run.c）が、見つけた境目で前後の位置を直す。
 *
 * ■ なぜ「しきい値」ではなく「山の半分」で見るか
 * 横のセンサは、区画の境目の柱の前を通るたびに値が山になる（柱だけのとき）。壁が終わるところでは、高い値から下がる。
 * 柱だけの山は低い（モード5 No.4〜6 で、右 320〜384、左 544〜564。何もないときは右 74〜150、左 113〜118）ので、
 * 「壁あり」のしきい値（右 400）には届かない（左は 2026-11-10 にしきい値を 650 → 500 に下げたので、柱の山 544〜564 が
 * 届くことがある。ctrl/wall_ctrl.c）。そこで、直前のいちばん高い値と、何もないときの値のまん中
 * （「半分」）を切ったところを、下がる端とする。山の高さが変わっても（壁との距離、明るさ）、半分を切る位置は変わりにくい。
 * 速さ（300〜1000mm/s）・左右でも、半分を切る位置はほとんど変わらなかった（モード5 No.4〜6 のログ）。
 *
 * ■ 流れ（side_edge_update() を制御周期ごとに呼ぶ。ctrl/control.c）
 *   1. 1mm 進むごとに、左右の値と、そのときの走った距離を覚える（いちばん新しい EDGE_HISTORY_COUNT 個）
 *   2. 新しいほうから EDGE_PEAK_COUNT 個の中のいちばん高い値 H と、何もないときの値 open のまん中を「半分」mid とする
 *   3. 前の値が mid 以上で、今の値が mid より下なら、そのあいだ（直線でつないだところ）を下がる端とする。
 *      ただし、H が open より EDGE_MIN_RISE 以上高いとき（壁か柱があったとき）だけ
 *   4. 柱だけか、壁の終わりかを、「H の 0.75 倍以上の値が続いた長さ」で決める（下の「■ 柱だけか、壁の終わりか」）
 *   5. 区画の境目 ＝ 下がる端 ＋ 種類ごとの距離（EDGE_*_TO_BOUNDARY_MM。横のセンサは斜め前を見るので、境目より手前で下がる）
 *   6. 一度見つけたら、値が mid ＋ EDGE_REARM_MARGIN より上がるまで、次を見つけない（1 つの柱で 2 回見つけないように）
 * 直進でないとき（ターン・その場旋回）は、覚えた値を捨てる（回るとセンサが壁をなめて、端でない変化が出る）。
 * 覚え直してから EDGE_MIN_FILLED mm 進むまでは見つけないので、ターンのすぐあとも見ない。
 *
 * ■ 柱だけか、壁の終わりか（2026-12-18 に、山の高さから「続いた長さ」に変えた）
 * 端を見つけたら、覚えた値を新しいほうからさかのぼって、H の 0.75 倍（EDGE_PLATEAU_RATIO）以上の値が
 * 何 mm 続いていたかを数える（measure_plateau()）。KOGUMA の Edge_Plateau_Wall と同じ考え方。
 *   ・柱だけの山は細い：0.75H 以上は 10〜20mm（12-08〜12-18 のログで、山の始まりから見えていた柱 22 個が 10.5〜19.7mm。
 *     11-04 のモード5 No.4〜6 でも 11.6〜17.9mm）
 *   ・壁は 1 区画（90mm）以上続く：山の始まりから見えていた壁 7 個が 92.7〜99.6mm
 *   そこで、EDGE_PLATEAU_WALL_MM（30mm）以上続いていたら「壁の終わり」、短ければ「柱だけ」とする。
 * 前は山の高さ（左 900・右 550 より低ければ柱）で決めていたが、柱の山と壁の山の高さは、壁との距離や迷路で重なる
 * （logs/20261218-141737 の edge 10 は、左の柱の山が 962 で「壁の終わり」とまちがえ、境目を 6.5mm 先に置いた）。
 * 長さで見るのは、山の全部の幅（40〜70mm。何もないときの値より上のところ）ではなく、H の 0.75 倍より上のところだけ。
 * ただし、直進を始める前から（ターンのあいだから）高い値が続いていたときは、山の始まりを見ていないので、長さはわからない。
 * そのときは、数えた長さが EDGE_PLATEAU_WALL_MM 以上なら壁の終わり、短ければ前と同じく山の高さで決める（decide_is_pillar()）。
 *
 * ■ 端どうしの間隔で、走った距離の倍率を見る（2026-12-16）
 * 柱・壁の終わりは、本当は 90mm ごとにある。1 本の直進のあいだに、同じ側・同じ種類（柱どうし、壁の終わりどうし）の端を
 * 続けて見つけたら、その間隔を区画の数（1〜3）で割り、1 区画あたり何 mm と数えたかを足しておく（record_spacing()）。
 * 90mm より長く数えていれば、タイヤの直径（config/robot_params.h の TIRE_DIAMETER_MM）が大きすぎる。
 * モード7 No.1 で、平均と、そこから求めたタイヤの直径の目安を出す（sys/adjust.c）。距離の倍率を直すのではなく、出すだけ。
 * 2026-11 のログでは、直径 15.05mm のときに 1 区画を 92.4mm と数えていて、それで直径が 2.7% 大きかったとわかった。
 * 柱の位置がずれている迷路もあるので、1 回の値ではなく、たくさん集めた平均で見る。
 *
 * ■ 急に下がり始めたところ（2026-12-25。TURN_PRE_PLAN.md）
 * 「山の半分」とは別に、値が急に下がり始めたところも記録する（drop。正面から入るターンの前距離で、柱だけの目印に使う。ctrl/run.c）。
 * 1mm 進むあいだに、何もないときの値を引いた値（今の値 − open）が、1 つ前の値の DROP_RATIO（0.96）倍より小さくなったら、
 * つまり 4% 以上下がったら、そこを下がり始めとする（Astraea のやり方を ToraNeko にあてはめたもの）。
 * 柱だけの山は低くて丸いので、「山の半分」で見ると、壁の終わりより 6〜8mm あとで見つかる（区画のまん中から +11mm）。
 * 下がり始めなら、左の柱は +2.5mm、右の柱は +6.2mm で見つかる（12 月の迷路の柱 左 15・右 17 個と、11-04 のモード5 No.4〜6）。
 * ただし敏感なので、壁が次の区画へ続くところの継ぎ目（値が一瞬 840 → 550 くらいに下がる）でも見つけてしまう。
 * なので、使うのは、地図で「柱だけ」とわかっているところだけ（ctrl/run.c が決める。ここでは区別しない）。
 * 「山の半分」と同じく、H が open より EDGE_MIN_RISE 以上高いときだけ見つける。一度見つけたら、値が mid より下がり
 * （その山を下りきり）、そのあと mid ＋ EDGE_REARM_MARGIN より上がる（次の山に来る）まで、次を見つけない
 * （下がっているあいだは、ずっと 4% 以上下がり続けるので、1 つの山で何回も見つけないように）。
 * 次の山は、上がっているあいだは下がらないので、頂点を過ぎて下がり始めたところで見つかる。
 * ■ 下がり始めの確かめ（本物の下がり始めだけを数える）
 * 右のセンサの柱の山は、頂点の 10mm ほど手前に小さな肩があり（値が 250 → 237 と少し下がってから、また 317 まで上がる。
 * 11-04 のモード5 No.4 の 3 回とも）、4% の決まりだけだと、その肩を下がり始めとしてしまう（区画のまん中から −7〜−10mm）。
 * なので、4% 下がったところは「候補」として覚えておき（位置は候補のところ）、
 *   - そのあと、何もないときより高い分が、候補の 1 つ前の値の DROP_CONFIRM_RATIO（0.85）倍より小さくなったら（さらに下がりきったら）、
 *     本物として数える（数を増やす。記録する位置は候補のところのまま。数えるのは 1〜2mm 遅れる）
 *   - その前に、候補の 1 つ前の値より上がったら（肩だった）、候補を捨てて、次の下がり始めを待つ
 * 速いときは 1 つが 1〜1.6mm になるが、そのまま 1 つ前の値とくらべる（少し早めに見つかるだけ）
 *
 * ■ 割り込みと、メインの処理
 * side_edge_update() は制御周期の割り込みから、side_edge_get_*() はメインの処理（ctrl/run.c）から呼ぶ。
 * 見つけた端の記録（数・距離・種類）は、割り込みが書く。メインの処理は、数を読んでから距離・種類を読み、
 * もう一度数を読んで、変わっていなければ使う（ctrl/run.c。読んでいるあいだに書き換わっていないかを確かめるため）。
 */
#include "ctrl/side_edge.h"

#include <math.h>

/* ---- 値（2026-11-04。モード5 No.4〜6 の 6 回のログを、PC で、このファイルと同じ計算に読ませて決めた。
 *      test/test_wall_ctrl.c の --replay） ---- */
#define EDGE_HISTORY_COUNT   48      /* 覚えておく値の数（1mm 以上進むごとに 1 つ）。続いた長さを 30mm より先まで数えるため、
                                        2026-12-18 に 16 → 48 にした（速いときは 1 つが 1〜2mm になるので、48 個で 48mm 以上） */
#define EDGE_PEAK_COUNT      16      /* いちばん高い値 H は、新しいほうからこの数の中で探す（直前 15mm くらい。前と同じ） */
#define EDGE_OPEN_LEFT       115     /* 左の、何もないときの値（モード5 No.4〜6 で 113〜118） */
#define EDGE_OPEN_RIGHT      100     /* 右の、何もないときの値（同じく 74〜150。場所でちがうので、あいだをとった） */
#define EDGE_MIN_RISE        100     /* 何もないときより、これだけ高い山があったときだけ、端とする */
#define EDGE_REARM_MARGIN    30      /* 端を見つけたあと、mid よりこれだけ上がったら、次の端を見つけられるようにする */
#define EDGE_MIN_FILLED      6       /* 覚え直してから、これだけ覚えたら（6mm 進んだら）見つけ始める（スタート区画の壁の終わりは、
                                        走り始めて 15mm くらいで来るので、15mm 待つと間に合わない） */
#define EDGE_PLATEAU_RATIO    0.75f  /* H のこの割合以上の値が続いた長さで、柱だけか壁の終わりかを見る（KOGUMA と同じ） */
#define EDGE_PLATEAU_WALL_MM  30.0f  /* 続いた長さがこれ以上なら壁の終わり、短ければ柱だけ [mm]（柱 10.5〜19.7、壁 92.7 以上） */
/* 山の始まりを見ていない（ターンのすぐあと）ときだけ使う、山の高さでの見分け。左右それぞれ、山がこれより低ければ柱だけ */
#define EDGE_PILLAR_MAX_LEFT  900    /* 左（11-04 は柱 552〜562、壁 1376〜1414。12-18 は柱 627〜962 もあった） */
#define EDGE_PILLAR_MAX_RIGHT 550    /* 右（11-04 は柱 317〜366、壁 804〜829） */
/* 端から、区画の境目まで [mm]。モード5 No.4〜6 の 6 回（2026-11-04 の 160244・160310・160340・160407・160431・160456。
 * 300・800・1000mm/s、左右）で：
 *   壁の終わり：y=180 の境目で 36.9〜38.4mm（平均 37.7）。スタート区画の出口（y=90）だけは 38.8〜41.5mm とずれた
 *              （速さによらないので、置き方かスタート区画の壁の形のため。ctrl/run.c は、スタート区画の出口の端を使わない）
 *   柱だけ    ：y=180 で 32.3〜35.9mm（平均 33.9）、y=270 で 32.8〜35.6mm（平均 34.0）。あわせた平均 34.0
 * ■ 2026-12-16 に直した（前は 34.8mm・29.9mm）
 * 上の 6 回は、タイヤの直径が 15.05mm のときのログで、距離を 2.7% 多く数えていた（2026-11-21 に、16 区画の長い直進で
 * 14.65mm に直した。config/robot_params.h）。前の値は、その多く数えた距離のまま求めていたので、直径を直したあと、
 * 壁の終わりの壁切れが毎回 −5mm くらい（2026-11-21 より前は ±0）ずれていた（logs/ の result の edge の行。23 回の平均 −5.3mm）。
 * そこで、6 回のログの x を 14.65 ÷ 15.05 倍してから、test/test_wall_ctrl の --replay で求め直した。
 * 前は柱の y=180 と y=270 で 2mm 違っていたが、直すと同じになった（直径のずれで、遠い境目ほど多く数えていたため）
 * ■ 2026-12-16 に、壁の終わりだけ 37.7 → 40.5mm にした
 * 12 月のログで、ターンを挟まずにスタートからまっすぐ進んで y=180 の境目の壁の終わりを見ると、左右とも 40.5mm くらいだった
 *   左：logs/20261215-223958・224152・224931・225017・234325（モード3、300〜1000mm/s）で 39.7〜40.6mm（--replay）
 *   右：logs/20261208-201745・20261216-003912 の result の edge 1（探索の最初の直進）で、どちらも 40.6mm
 * 37.7mm との違い（2.8mm）のわけは、まだわかっていない（柱は変わっていない）。モード5 No.4 を走らせたら、もう一度確かめる */
#define EDGE_WALL_END_TO_BOUNDARY_MM 40.5f
#define EDGE_PILLAR_TO_BOUNDARY_MM   34.0f

/* 急に下がり始めたところ（先頭のコメントの「■ 急に下がり始めたところ」） */
#define DROP_RATIO      0.96f  /* （今の値 − open）が（1 つ前の値 − open）のこの倍より小さければ、下がり始めとする（4% 下がった） */
#define DROP_MIN_LEVEL  5      /* 1 つ前の値が open よりこれだけ高いときだけ見る（open のあたりの小さなゆれで見つけないように） */
#define DROP_CONFIRM_RATIO 0.85f  /* 候補のあと、（今の値 − open）が（候補の 1 つ前の値 − open）のこの倍より小さくなったら本物とする */
/* 柱だけの下がり始めから、区画の境目まで [mm]。下がり始めは、区画のまん中（境目の 45mm 手前）から 左 +2.5mm・右 +6.2mm で見つかる
 * （TURN_PRE_PLAN.md の「調べたこと」。12 月の迷路の柱 左 15・右 17 個と、11-04 のモード5 No.4〜6）ので、45 − 2.5 と 45 − 6.2。
 * 右が遅いのは、右のセンサの山の頂点が左より 3〜4mm 遅いため（右のセンサそのものの性質。TURN_PRE_PLAN.md の「右のセンサ」） */
#define DROP_PILLAR_TO_BOUNDARY_LEFT_MM   42.5f
#define DROP_PILLAR_TO_BOUNDARY_RIGHT_MM  38.8f

/* 端どうしの間隔（先頭のコメントの「■ 端どうしの間隔」） */
#define SPACING_CELL_MM    90.0f  /* 端は、本当はこの間隔で並んでいる [mm]（1 区画） */
#define SPACING_WINDOW_MM  6.0f   /* 1 区画あたりの間隔が 90mm からこれより離れていたら、読み違いとして数えない [mm]
                                     （直径が 3% 違っても 2.7mm なので、6mm あれば足りる） */
#define SPACING_MAX_CELLS  3      /* 何区画はなれた端どうしまで数えるか（遠いほど、そのあいだに向きなどが変わりやすい） */

/* 片側（左か右）のセンサの、覚えた値と、見つけた端の記録 */
typedef struct {
  int32_t values[EDGE_HISTORY_COUNT];  /* 1mm ごとに覚えた値 */
  float distances_mm[EDGE_HISTORY_COUNT];  /* その値を覚えたときの、走った距離（values と同じ場所に入れる） */
  int next_index;                      /* 次に書く場所（端まで来たら 0 に戻す） */
  int filled;                          /* 覚えた数（EDGE_HISTORY_COUNT まで） */
  float plateau_mm;                    /* measure_plateau() で数えた、0.75H 以上が続いた長さ [mm] */
  bool plateau_start_seen;             /* measure_plateau() で、続いたところの始まり（0.75H より低い値）まで見えたか */
  int32_t last_value;                  /* 1 つ前に覚えた値 */
  float last_distance_mm;              /* 1 つ前に覚えたときの、走った距離 */
  bool armed;                          /* 次の端を見つけてよいか */
  volatile int count;                  /* 見つけた数 */
  volatile float edge_distance_mm;     /* いちばん新しい端の、走った距離 */
  volatile bool edge_is_pillar;        /* いちばん新しい端が、柱だけか */
  volatile int32_t edge_peak_value;    /* いちばん新しい端を見つけたときの、山の高さ（覚えた中のいちばん高い値） */
  bool drop_armed;                     /* 次の下がり始めを見つけてよいか */
  bool drop_went_low;                  /* 下がり始めを見つけたあと、値が mid より下がったか（次の山に来たら、また見つけてよい） */
  bool drop_pending;                   /* 下がり始めの候補があるか（まだ本物か確かめている） */
  int32_t drop_pending_top;            /* 候補の 1 つ前の値（そこから下がった） */
  float drop_pending_mm;               /* 候補の、走った距離 */
  volatile int drop_count;             /* 下がり始めを見つけた数 */
  volatile float drop_distance_mm;     /* いちばん新しい下がり始めの、走った距離 */
  bool has_previous_edge;              /* この直進で、前に端を見つけたか（間隔を測るため。ターンで false に戻す） */
  float previous_edge_mm;              /* その端の、走った距離 */
  bool previous_edge_is_pillar;        /* その端が、柱だけか */
} side_t;

static side_t s_left;
static side_t s_right;
static float s_last_sample_mm = 0.0f;  /* 最後に値を覚えたときの、走った距離 */
static bool s_have_sample = false;     /* まだ 1 回も覚えていなければ false */
/* 端どうしの間隔の記録。割り込み（side_edge_update()）が書き、メインの処理（モード7 No.1 の出力）が読む。
 * 読むのは走り終わって制御を止めたあとなので、読んでいるあいだに書き換わることはない */
static volatile int s_spacing_count = 0;         /* 数えた間隔の数 */
static volatile float s_spacing_sum_mm = 0.0f;   /* 1 区画あたりの間隔の合計 [mm]（平均を出すため） */

/* 片側の覚えた値を捨てる（見つけた端の記録は残す） */
static void clear_history(side_t *side)
{
  /* side は「片側の記録がある場所」。左右で同じ処理を使い回すために、場所を受け取って、そこを書き換える */
  side->next_index = 0;
  side->filled = 0;
  side->armed = true;
  side->drop_armed = true;
  side->drop_went_low = false;
  side->drop_pending = false;
  side->has_previous_edge = false;  /* ターンをはさんだ端どうしは、間隔を測らない */
}

/* 見つけた端（走った距離 edge_mm、柱だけなら is_pillar が true）と、この直進で前に見つけた端との間隔を数える。
 * 同じ種類で、1〜SPACING_MAX_CELLS 区画はなれていて、1 区画あたりが 90mm に近いときだけ足す（先頭のコメント） */
static void record_spacing(side_t *side, float edge_mm, bool is_pillar)
{
  if (side->has_previous_edge && side->previous_edge_is_pillar == is_pillar) {
    float spacing_mm = edge_mm - side->previous_edge_mm;
    int cells = (int)roundf(spacing_mm / SPACING_CELL_MM);  /* 何区画はなれているか（いちばん近い整数） */
    if (cells >= 1 && cells <= SPACING_MAX_CELLS) {
      float per_cell_mm = spacing_mm / cells;
      if (fabsf(per_cell_mm - SPACING_CELL_MM) <= SPACING_WINDOW_MM) {
        s_spacing_sum_mm = s_spacing_sum_mm + per_cell_mm;
        s_spacing_count = s_spacing_count + 1;
      }
    }
  }
  side->has_previous_edge = true;
  side->previous_edge_mm = edge_mm;
  side->previous_edge_is_pillar = is_pillar;
}

/* 覚えた値の場所 index の、1 つ古い値の場所（0 の 1 つ古いのは、いちばん後ろ。覚えた値は輪のように使っているため） */
static int older_index(int index)
{
  int older = index - 1;
  if (older < 0) {
    older = EDGE_HISTORY_COUNT - 1;
  }
  return older;
}

/* 覚えた値のうち、新しいほうから EDGE_PEAK_COUNT 個の中で、いちばん高い値 */
static int32_t highest_value(const side_t *side)
{
  int count = side->filled;
  if (count > EDGE_PEAK_COUNT) {
    count = EDGE_PEAK_COUNT;
  }
  int index = older_index(side->next_index);  /* いちばん新しい値の場所 */
  int32_t highest = side->values[index];
  for (int i = 1; i < count; i++) {
    index = older_index(index);
    if (side->values[index] > highest) {
      highest = side->values[index];
    }
  }
  return highest;
}

/* 端（走った距離 edge_mm）を見つけたときに呼ぶ。覚えた値を新しいほうからさかのぼって、
 * 山の高さ highest の 0.75 倍以上の値が何 mm 続いていたかを数え、side->plateau_mm と side->plateau_start_seen に入れる。
 * 割り込みの中で呼ぶが、端を見つけたとき（1 区画に 1〜2 回）だけで、さかのぼるのも EDGE_HISTORY_COUNT 個までなので、重くない */
static void measure_plateau(side_t *side, int32_t highest, float edge_mm)
{
  float level = EDGE_PLATEAU_RATIO * highest;
  int index = side->next_index;  /* older_index() で 1 つ古くすると、いちばん新しい値の場所になる */
  int checked = 0;               /* 見た値の数 */

  /* 1. 新しいほうの、下がっている途中の値（0.75H より低い）を飛ばす。いちばん新しい値（mid を切った値）も、ここで飛ばす */
  while (checked < side->filled) {
    index = older_index(index);
    checked = checked + 1;
    if (side->values[index] >= level) {
      break;
    }
  }

  /* 2. 0.75H 以上の値が続くあいだ、さかのぼる。いちばん古い 0.75H 以上の値の距離を start_mm に覚える */
  float start_mm = side->distances_mm[index];
  bool start_seen = false;
  while (checked < side->filled) {
    index = older_index(index);
    checked = checked + 1;
    if (side->values[index] < level) {
      start_seen = true;  /* 0.75H より低い値まで来た：続いたところの始まりが見えた */
      break;
    }
    start_mm = side->distances_mm[index];
  }
  /* 覚えた値のいちばん古いところまで 0.75H 以上だったら、start_seen は false のまま（始まりは、覚える前にあった） */

  side->plateau_mm = edge_mm - start_mm;
  side->plateau_start_seen = start_seen;
}

/* measure_plateau() で数えた長さから、柱だけ（true）か壁の終わり（false）かを決める（先頭のコメントの「■ 柱だけか、壁の終わりか」）。
 * highest は山の高さ、pillar_max は、山の始まりを見ていないときに使う、柱だけとみなす山の高さの上限 */
static bool decide_is_pillar(const side_t *side, int32_t highest, int32_t pillar_max)
{
  if (side->plateau_mm >= EDGE_PLATEAU_WALL_MM) {
    return false;  /* 長く続いた：壁の終わり */
  }
  if (side->plateau_start_seen) {
    return true;   /* 始まりから見えていて、短い：柱だけ */
  }
  /* 始まりを見ていなくて、見えた分は短い（ターンのすぐあと）：長さではわからないので、前と同じく山の高さで決める */
  if (highest < pillar_max) {
    return true;
  }
  return false;
}

/* 急に下がり始めたかを見る（先頭のコメントの「■ 急に下がり始めたところ」）。value は今の値、distance_mm はそのときの走った距離、
 * highest は覚えた中のいちばん高い値、mid は「半分」、open_value は何もないときの値。process_side() の中で、
 * side->last_value（1 つ前の値）を今の値で書きかえる前に呼ぶ */
static void find_drop(side_t *side, int32_t value, float distance_mm, int32_t highest, float mid, int32_t open_value)
{
  int32_t last_above_open = side->last_value - open_value;  /* 1 つ前の値の、何もないときより高い分 */
  int32_t now_above_open = value - open_value;              /* 今の値の、何もないときより高い分 */
  /* 1. 候補があれば、本物か確かめる（先頭のコメントの「■ 下がり始めの確かめ」） */
  if (side->drop_pending) {
    int32_t top_above_open = side->drop_pending_top - open_value;
    if (value > side->drop_pending_top) {
      side->drop_pending = false;  /* また上がった：肩だったので捨てる（次の下がり始めを待つ） */
    } else if (now_above_open < DROP_CONFIRM_RATIO * top_above_open) {
      /* 下がりきった：本物として数える。位置は候補のところ */
      side->drop_pending = false;
      side->drop_distance_mm = side->drop_pending_mm;
      side->drop_count = side->drop_count + 1;  /* 最後に数を増やす（メインの処理は、数が変わったら新しい下がり始めとみなす） */
      side->drop_armed = false;
      side->drop_went_low = false;
    }
    return;
  }
  /* 2. 4% 下がったら、候補にする */
  bool dropped = now_above_open < DROP_RATIO * last_above_open;
  if (side->drop_armed && highest - open_value >= EDGE_MIN_RISE && last_above_open > DROP_MIN_LEVEL && dropped) {
    side->drop_pending = true;
    side->drop_pending_top = side->last_value;
    side->drop_pending_mm = distance_mm;
    return;
  }
  /* 山の半分より下がり（その山を下りきり）、そのあと半分より十分上がったら（次の柱・壁）、次の下がり始めを見つけられるようにする */
  if (!side->drop_armed && value < mid) {
    side->drop_went_low = true;
  }
  if (!side->drop_armed && side->drop_went_low && value >= mid + EDGE_REARM_MARGIN) {
    side->drop_armed = true;
  }
}

/* 片側に、1mm 進んだところの値 value（走った距離 distance_mm）を渡す。下がる端を見つけたら記録する（先頭のコメントの流れ）。
 * open_value は何もないときの値、pillar_max は、山の始まりを見ていないときに使う、柱だけとみなす山の高さの上限 */
static void process_side(side_t *side, int32_t value, float distance_mm, int32_t open_value, int32_t pillar_max)
{
  /* 1. 覚える */
  side->values[side->next_index] = value;
  side->distances_mm[side->next_index] = distance_mm;
  side->next_index = side->next_index + 1;
  if (side->next_index >= EDGE_HISTORY_COUNT) {
    side->next_index = 0;
  }
  if (side->filled < EDGE_HISTORY_COUNT) {
    side->filled = side->filled + 1;
  }

  if (side->filled >= EDGE_MIN_FILLED) {
    /* 2. 半分 */
    int32_t highest = highest_value(side);
    float mid = (highest + open_value) / 2.0f;

    /* 3・4. 下がる端 */
    bool crossed = side->last_value >= mid && value < mid;
    if (side->armed && crossed && highest - open_value >= EDGE_MIN_RISE) {
      float ratio = (side->last_value - mid) / (side->last_value - value);  /* 前の点から、どれだけ先で切ったか（0〜1） */
      side->edge_distance_mm = side->last_distance_mm + ratio * (distance_mm - side->last_distance_mm);
      measure_plateau(side, highest, side->edge_distance_mm);
      side->edge_is_pillar = decide_is_pillar(side, highest, pillar_max);
      side->edge_peak_value = highest;
      record_spacing(side, side->edge_distance_mm, side->edge_is_pillar);
      side->count = side->count + 1;  /* 最後に数を増やす（メインの処理は、数が変わったら新しい端とみなす） */
      side->armed = false;
    }
    /* 6. 次の端を見つけられるようにする */
    if (!side->armed && value >= mid + EDGE_REARM_MARGIN) {
      side->armed = true;
    }
    /* 急に下がり始めたところも見る */
    find_drop(side, value, distance_mm, highest, mid, open_value);
  }

  side->last_value = value;
  side->last_distance_mm = distance_mm;
}

/* 最初からやり直す（覚えた値と、見つけた端の記録を消す。制御を始めるとき。ctrl/control.c） */
void side_edge_reset(void)
{
  clear_history(&s_left);
  clear_history(&s_right);
  s_left.count = 0;
  s_right.count = 0;
  s_left.drop_count = 0;
  s_right.drop_count = 0;
  s_have_sample = false;
}

/* 制御周期ごとに呼ぶ。distance_mm は今の走った距離（エンコーダ）、left_value・right_value は左右の横のセンサの値、
 * is_straight は直進中か（直進でなければ、覚えた値を捨てる） */
void side_edge_update(float distance_mm, int32_t left_value, int32_t right_value, bool is_straight)
{
  if (!is_straight) {
    clear_history(&s_left);
    clear_history(&s_right);
    s_have_sample = false;
    return;
  }
  if (s_have_sample && distance_mm < s_last_sample_mm + 1.0f) {
    return;  /* まだ 1mm 進んでいない（止まっている、下がっているときも、覚えない） */
  }
  s_have_sample = true;
  s_last_sample_mm = distance_mm;
  process_side(&s_left, left_value, distance_mm, EDGE_OPEN_LEFT, EDGE_PILLAR_MAX_LEFT);
  process_side(&s_right, right_value, distance_mm, EDGE_OPEN_RIGHT, EDGE_PILLAR_MAX_RIGHT);
}

/* is_left が true なら左、false なら右の記録 */
static const side_t *side_of(bool is_left)
{
  if (is_left) {
    return &s_left;
  }
  return &s_right;
}

/* 見つけた端の数（増えたら、新しい端を見つけた。ctrl/run.c は、この前後で 2 回読んで、書き換わっていないかを確かめる） */
int side_edge_get_count(bool is_left)
{
  return side_of(is_left)->count;
}

/* いちばん新しい端を見つけたときの、走った距離 [mm] */
float side_edge_get_distance_mm(bool is_left)
{
  return side_of(is_left)->edge_distance_mm;
}

/* いちばん新しい端が、柱だけ（前も後ろも壁がない）なら true、壁の終わりなら false */
bool side_edge_is_pillar(bool is_left)
{
  return side_of(is_left)->edge_is_pillar;
}

/* いちばん新しい端を見つけたときの、山の高さ（覚えた中のいちばん高い値）。ターンのすぐあとの端を使ってよいかを
 * 決めるのに使う（ctrl/run.c の use_edge_in_pre()） */
int32_t side_edge_get_peak_value(bool is_left)
{
  return side_of(is_left)->edge_peak_value;
}

/* いちばん新しい端から求めた、区画の境目の、走った距離 [mm]（先頭のコメントの流れの 5） */
float side_edge_get_boundary_mm(bool is_left)
{
  const side_t *side = side_of(is_left);
  if (side->edge_is_pillar) {
    return side->edge_distance_mm + EDGE_PILLAR_TO_BOUNDARY_MM;
  }
  return side->edge_distance_mm + EDGE_WALL_END_TO_BOUNDARY_MM;
}

/* 急に下がり始めたところを見つけた数（増えたら、新しく見つけた。ctrl/run.c は、この前後で 2 回読んで、書き換わっていないかを確かめる） */
int side_edge_get_drop_count(bool is_left)
{
  return side_of(is_left)->drop_count;
}

/* いちばん新しい、急に下がり始めたところの、走った距離 [mm] */
float side_edge_get_drop_distance_mm(bool is_left)
{
  return side_of(is_left)->drop_distance_mm;
}

/* いちばん新しい端を、壁の終わりとみなしたときの、区画の境目の、走った距離 [mm]（柱だけか壁の終わりかの見分けを使わない。
 * 地図で壁の終わりとわかっているとき。ctrl/run.c の正面から入るターンの前距離） */
float side_edge_get_wall_end_boundary_mm(bool is_left)
{
  return side_of(is_left)->edge_distance_mm + EDGE_WALL_END_TO_BOUNDARY_MM;
}

float side_edge_get_pillar_boundary_mm(bool is_left)
{
  return side_of(is_left)->edge_distance_mm + EDGE_PILLAR_TO_BOUNDARY_MM;
}

/* いちばん新しい下がり始めを、柱だけの下がり始めとみなしたときの、区画の境目の、走った距離 [mm]
 * （地図で柱だけとわかっているとき。ctrl/run.c の正面から入るターンの前距離） */
float side_edge_get_drop_boundary_mm(bool is_left)
{
  if (is_left) {
    return s_left.drop_distance_mm + DROP_PILLAR_TO_BOUNDARY_LEFT_MM;
  }
  return s_right.drop_distance_mm + DROP_PILLAR_TO_BOUNDARY_RIGHT_MM;
}

/* 端どうしの間隔の記録を消す（探索・最短走行を始めるとき。ctrl/run.c）。side_edge_reset() とは別にするのは、
 * 探索で止まって走り直すたびに制御を始め直す（side_edge_reset() が呼ばれる）が、間隔は探索のあいだずっと集めたいため */
void side_edge_reset_spacing(void)
{
  s_spacing_count = 0;
  s_spacing_sum_mm = 0.0f;
}

/* 数えた、端どうしの間隔の数 */
int side_edge_get_spacing_count(void)
{
  return s_spacing_count;
}

/* 端どうしの間隔の、1 区画あたりの平均 [mm]（数えていなければ 0） */
float side_edge_get_spacing_average_mm(void)
{
  if (s_spacing_count == 0) {
    return 0.0f;
  }
  return s_spacing_sum_mm / s_spacing_count;
}
