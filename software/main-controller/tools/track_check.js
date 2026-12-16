/*
 * track_check.js
 * ビューア(viewer.html)の「迷路の上の走った線」(addTrack)を、正解のわかっている仮想の走行(tools/track_sim.py)で確かめる(2026-12-15)。
 *
 * ■ 使い方
 *   node tools/track_check.js フォルダ [フォルダ …]
 *   フォルダの中の _log.txt を全部読み、ビューアと同じ関数(parseCSV・addTrack)で線を作る。
 *   同じ名前の _truth.csv(track_sim.py が書く正解)があれば、正解とくらべた値を表にする。
 *   正解がない実機のログ(logs/)を渡すと、エラーにならないかと、線の終わりの区画だけを出す。
 *
 * ■ しくみ
 *   viewer.html の <script> の中身を取り出し、Node.js の vm(別の入れ物の中で JavaScript を動かす機能)で動かす。
 *   画面(document など)はないので、何を呼んでも何もしない「にせもの」(Proxy)を渡しておく。
 *   viewer.html は書きかえない。
 *
 * ■ 出す値(正解のあるログ)
 *   ・直した行の割合：縦横の直進(phase 1)で横の壁を使った行のうち、壁で直した行(fixed)の割合
 *   ・横のずれ(直した行)：壁で直した線と正解の、通路に直角な向きの差 [mm] の RMS と最大
 *   ・位置のずれ：計算した線(calc)・壁で直した線(fix)と正解の距離の最大と、最後の行での値 [mm]
 *   ・前後のずれ：縦横の直進(phase 1)の行で、壁で直した線と正解の、進む向きの差 [mm] の RMS と最大(+ なら線が前にある)
 *   ・通路の取りちがえ：直した行で、横のずれが 30mm を超えたことがあるか(となりの通路に置き直した)
 *   ・ジャイロのずれ：ビューアが覚えたずれ(gyro_gap から同じ計算で出す)と、本当のずれ(正解の向き − angle)の差 [deg]
 *   ・迷路の壁：直した行で、ログが「壁を使った」と言っている側に、迷路のファイル(parseMaze で読んだもの)の壁があるか
 */
"use strict";
const fs = require("fs");
const path = require("path");
const vm = require("vm");

/* ---------- viewer.html の関数を読み込む ---------- */
/* 直し方の案を試すための書きかえ(--variant 名前)。viewer.html のファイルは書きかえず、読み込んだ文字だけを書きかえる。
   (2026-12-15 に試した「許す幅を広げる」「横のずれの傾きを足して覚える」は、viewer.html に入れたので消した) */
const VARIANTS = {
  /* ジャイロのずれを覚える割合を 0.1 → 0.02(壁に沿って走るときのふらつきを、長い距離でならす) */
  gain002: [["const TRACK_HEADING_GAIN = 0.1;", "const TRACK_HEADING_GAIN = 0.02;"]],
};
/* htmlPath の viewer.html を読み込み、使う関数を返す。variants の書きかえが見つからないときは、その書きかえだけとばして知らせる */
function loadViewer(htmlPath, variants) {
  let html = fs.readFileSync(htmlPath, "utf8");
  for (const name of variants) {
    if (!VARIANTS[name]) throw new Error("そんな書きかえはない: " + name);
    for (const [from, to] of VARIANTS[name]) {
      if (!html.includes(from)) {
        console.error(`注意: ${htmlPath} に書きかえ ${name} の場所が見つからないので、とばした: ${from.slice(0, 60)}`);
        continue;
      }
      html = html.replace(from, to);
    }
  }
  const match = /<script>([\s\S]*)<\/script>/.exec(html);
  /* 何を読んでも、何を呼んでも、自分を返す「にせもの」。画面を作る処理は、これで何もしないで通る */
  const fake = new Proxy(function () {}, {
    get: (target, key) => {
      if (key === Symbol.toPrimitive) return () => "";
      if (key === Symbol.iterator) return function* () {};
      return fake;
    },
    apply: () => fake,
    construct: () => fake,
    has: () => false,
  });
  const context = {
    document: fake, window: fake, navigator: {}, console,
    getComputedStyle: () => ({ getPropertyValue: () => "" }),
    matchMedia: () => fake, ResizeObserver: function () { return fake; },
    setInterval: () => 0, setTimeout: () => 0, clearTimeout: () => 0,
  };
  vm.createContext(context);
  /* const で作った関数は外から見えないので、最後に 1 行足して、使うものを取り出す */
  vm.runInContext(match[1] + "\n;globalThis.__api = { parseCSV, addTrack, Parser, parseMaze, TRACK_HEADING_GAIN };", context);
  return context.__api;
}
/* コマンドラインの --variant 名前 と --viewer ファイル を取り出す(残りはフォルダかファイル)。
   --viewer を 2 つ以上書くと、それぞれで調べて、横に並べて出す。書かなければ tools/viewer.html */
const variantNames = [];
const viewerPaths = [];
const inputs = [];
{
  const args = process.argv.slice(2);
  for (let i = 0; i < args.length; i++) {
    if (args[i] === "--variant") { variantNames.push(args[i + 1]); i++; }
    else if (args[i] === "--viewer") { viewerPaths.push(args[i + 1]); i++; }
    else inputs.push(args[i]);
  }
  if (viewerPaths.length === 0) viewerPaths.push(path.join(__dirname, "viewer.html"));
}
let viewer = null;	//今調べている viewer.html の関数(main() が 1 つずつ入れかえる)

/* ---------- ファイルを読む ---------- */
/* ファイルの中のデータ(#BEGIN 〜 #END)を、ビューアと同じ Parser で取り出す */
function readBlocks(filePath) {
  const blocks = [];
  const parser = new viewer.Parser(() => {}, (b) => blocks.push(b));
  parser.feed(fs.readFileSync(filePath, "utf8"));
  parser.flush();
  return blocks;
}

/* 正解の CSV を読む。列の名前ごとの配列 */
function readTruth(filePath) {
  const lines = fs.readFileSync(filePath, "utf8").trim().split("\n");
  const names = lines[0].split(",");
  const truth = {};
  for (const name of names) truth[name] = [];
  for (let i = 1; i < lines.length; i++) {
    const values = lines[i].split(",");
    for (let j = 0; j < names.length; j++) truth[names[j]].push(Number(values[j]));
  }
  return truth;
}

/* 同じ時刻(ログの 1 秒前まで)の _maze.txt を探す。実機も同じ時刻か 1 秒前に保存される */
function findMaze(logPath) {
  const dir = path.dirname(logPath);
  const stamp = path.basename(logPath).slice(0, 15);
  const m = /^(\d{8})-(\d{2})(\d{2})(\d{2})$/.exec(stamp);
  if (!m) return null;
  for (const back of [0, 1, 2]) {
    let seconds = Number(m[2]) * 3600 + Number(m[3]) * 60 + Number(m[4]) - back;
    if (seconds < 0) continue;
    const hh = String(Math.floor(seconds / 3600)).padStart(2, "0");
    seconds = seconds - Math.floor(seconds / 3600) * 3600;
    const mm = String(Math.floor(seconds / 60)).padStart(2, "0");
    const ss = String(seconds - Math.floor(seconds / 60) * 60).padStart(2, "0");
    const candidate = path.join(dir, `${m[1]}-${hh}${mm}${ss}_maze.txt`);
    if (fs.existsSync(candidate)) return candidate;
  }
  return null;
}

/* ---------- 迷路の壁 ---------- */
/* 区画 (cx, cy) の、向き dir(0 北・1 西・2 南・3 東)の側に壁があるか(parseMaze で読んだ M から) */
function hasWall(M, cx, cy, dir) {
  if (dir === 0) return Math.floor(M.row[cy + 1] / 2 ** cx) % 2 === 1;	// 北の壁 = cy+1 本目の横の線の cx 番目
  if (dir === 2) return Math.floor(M.row[cy] / 2 ** cx) % 2 === 1;	// 南の壁 = cy 本目の横の線
  if (dir === 1) return Math.floor(M.col[cx] / 2 ** cy) % 2 === 1;	// 西の壁 = cx 本目の縦の線の cy 番目
  return Math.floor(M.col[cx + 1] / 2 ** cy) % 2 === 1;	// 東の壁
}

/* ---------- 正解とくらべる ---------- */
function rms(values) {
  if (values.length === 0) return NaN;
  let sum = 0;
  for (const v of values) sum += v * v;
  return Math.sqrt(sum / values.length);
}
function maxAbs(values) {
  let best = 0;
  for (const v of values) if (Math.abs(v) > best) best = Math.abs(v);
  return best;
}

function compare(A, T, truth, M) {
  const d = A.data;
  const n = T.n;
  const toRad = Math.PI / 180;
  let wallRows = 0, fixedRows = 0, wallMismatch = 0;
  const latFixed = [], latFixedCalc = [], latPhase1 = [];
  const alongPhase1 = [];	//縦横の直進の行の、進む向きのずれ(前後のずれ)
  let maxCalc = 0, maxFix = 0;
  let wrongCorridorAt = null;
  let headingFix = 0;
  let lastTrueGap = NaN;
  const headingErr = [];
  for (let i = 0; i < n; i++) {
    const hNom = truth.heading_nominal[i];
    /* 通路に直角な向き(左向き)。北向きなら西 */
    const leftX = -Math.cos(hNom * toRad), leftY = -Math.sin(hNom * toRad);
    const errFixX = T.fixX[i] - truth.x_true[i], errFixY = T.fixY[i] - truth.y_true[i];
    const errCalcX = T.calcX[i] - truth.x_true[i], errCalcY = T.calcY[i] - truth.y_true[i];
    const latFix = errFixX * leftX + errFixY * leftY;
    const latCalc = errCalcX * leftX + errCalcY * leftY;
    maxCalc = Math.max(maxCalc, Math.hypot(errCalcX, errCalcY));
    maxFix = Math.max(maxFix, Math.hypot(errFixX, errFixY));
    const orth = Math.abs(hNom - Math.round(hNom / 90) * 90) < 0.01;
    if (d.phase[i] === 1 && orth) {
      latPhase1.push(latFix);
      /* 進む向き(北向きなら北)の成分 */
      const aheadX = -Math.sin(hNom * toRad), aheadY = Math.cos(hNom * toRad);
      alongPhase1.push(errFixX * aheadX + errFixY * aheadY);
      if (d.wall[i] > 0) wallRows++;
    }
    if (T.fixed[i]) {
      fixedRows++;
      latFixed.push(latFix);
      latFixedCalc.push(latCalc);
      if (Math.abs(latFix) > 30 && wrongCorridorAt === null) wrongCorridorAt = d.t[i];
      /* ログが使ったと言っている側に、迷路の壁があるか(正解の位置の区画で見る) */
      if (M) {
        let dir = Math.round(hNom / 90) % 4;
        if (dir < 0) dir += 4;
        const leftDir = (dir + 1) % 4, rightDir = (dir + 3) % 4;
        const usedLeft = d.wall[i] === 1 || d.wall[i] === 3;
        const usedRight = d.wall[i] === 2 || d.wall[i] === 3;
        /* センサが壁を見る点は車軸より前(track_sim.py では 44mm 前。実機のログからは 40mm 前後)なので、
           車軸の 6mm 後ろ〜50mm 前のどこかの区画に壁があればよい(2026-12-15 までは 22mm 前までしか見ず、壁があるのに「食いちがい」と数えていた) */
        let leftOk = false, rightOk = false;
        for (const ahead of [-6, 10, 22, 36, 50]) {
          const px = truth.x_true[i] - ahead * Math.sin(hNom * toRad), py = truth.y_true[i] + ahead * Math.cos(hNom * toRad);
          const cx = Math.floor(px / 90), cy = Math.floor(py / 90);
          if (hasWall(M, cx, cy, leftDir)) leftOk = true;
          if (hasWall(M, cx, cy, rightDir)) rightOk = true;
        }
        if (usedLeft && !leftOk) wallMismatch++;
        if (usedRight && !rightOk) wallMismatch++;
      }
    }
    /* ビューアが覚えているジャイロのずれ(addTrack と同じ計算を gyro_gap からやり直す) */
    /* ビューアが使ったずれ(heading_fix の列)があれば、それをそのまま使う(倍率のずれ k の分も入っている) */
    if (d.heading_fix) headingFix = d.heading_fix[i];
    else if (isFinite(d.gyro_gap[i])) headingFix = headingFix + viewer.TRACK_HEADING_GAIN * (d.gyro_gap[i] - headingFix);
    /* 本当のずれ = 正解の向き − ジャイロの角度。壁で直した行で、覚えたずれとくらべる */
    const trueGap = truth.heading_true[i] - d.angle[i];
    if (T.fixed[i]) { headingErr.push(headingFix - trueGap); lastTrueGap = trueGap; }
  }
  const last = n - 1;
  return {
    coverage: wallRows > 0 ? fixedRows / wallRows : NaN,
    fixedRows, wallRows,
    latRms: rms(latFixed), latMax: maxAbs(latFixed),
    calcLatRms: rms(latFixedCalc),
    p1Rms: rms(latPhase1), p1Max: maxAbs(latPhase1),
    alongRms: rms(alongPhase1), alongMax: maxAbs(alongPhase1),
    maxCalc, maxFix,
    endCalc: Math.hypot(T.calcX[last] - truth.x_true[last], T.calcY[last] - truth.y_true[last]),
    endFix: Math.hypot(T.fixX[last] - truth.x_true[last], T.fixY[last] - truth.y_true[last]),
    wrongCorridorAt,
    headingErrEnd: headingErr.length ? headingErr[headingErr.length - 1] : NaN,
    headingErrRms: rms(headingErr),
    trueGyroGapEnd: lastTrueGap,
    wallMismatch,
  };
}

/* ---------- 1 つのログ ---------- */
function f1(v) { return isFinite(v) ? v.toFixed(1) : "-"; }
function f2(v) { return isFinite(v) ? v.toFixed(2) : "-"; }

function checkLog(logPath, results) {
  const name = path.basename(logPath);
  let blocks;
  try { blocks = readBlocks(logPath); } catch (e) { results.push({ name, error: "読めない: " + e.message }); return; }
  for (const b of blocks) {
    if (b.type !== "LOG") continue;
    let A, T;
    /* 同じ時刻の迷路があれば addTrack に渡す(今の viewer.html は使わない。2026-12-15 に、壁の切れ目で前後の位置を直す案を、迷路で確かめながら試したときのもの。
       その案は、実機では直す場面がほとんどなかったので入れていない) */
    let maze = null;
    const mazeFile = findMaze(logPath);
    if (mazeFile) {
      const mazeBlock = readBlocks(mazeFile).find((x) => x.type === "MAZE");
      if (mazeBlock) maze = viewer.parseMaze(mazeBlock);
    }
    try {
      A = viewer.parseCSV(b);
      T = viewer.addTrack(A, maze);
    } catch (e) {
      results.push({ name, memo: b.memo, error: "例外: " + e.stack.split("\n").slice(0, 2).join(" ") });
      continue;
    }
    if (!T) { results.push({ name, memo: b.memo, note: "線なし(addTrack が null)" }); continue; }
    const last = T.n - 1;
    const row = { name, memo: b.memo, n: T.n, full: b.params.full, endCell: `(${(T.fixX[last] / 90 - 0.5).toFixed(2)}, ${(T.fixY[last] / 90 - 0.5).toFixed(2)})` };
    /* NaN・無限大が混ざっていないか */
    let bad = 0;
    for (let i = 0; i < T.n; i++) if (!isFinite(T.fixX[i]) || !isFinite(T.fixY[i]) || !isFinite(T.calcX[i]) || !isFinite(T.calcY[i])) bad++;
    row.nanRows = bad;
    let fixed = 0;
    for (let i = 0; i < T.n; i++) if (T.fixed[i]) fixed++;
    row.fixed = fixed;
    row.biasMm = T.biasMm;	//右のセンサのずれの見積もり(この値を返す viewer.html だけ)
    row.biasRows = T.biasRows;
    const truthPath = logPath.replace(/_log\.txt$/, "_truth.csv");
    if (fs.existsSync(truthPath)) {
      const truth = readTruth(truthPath);
      if (truth.t.length !== T.n) { row.error = `正解の行の数がちがう(${truth.t.length} と ${T.n})`; results.push(row); continue; }
      const mazePath = findMaze(logPath);
      let M = null;
      if (mazePath) {
        const mb = readBlocks(mazePath).find((x) => x.type === "MAZE");
        if (mb) M = viewer.parseMaze(mb);
      }
      row.cmp = compare(A, T, truth, M);
      row.maze = !!M;
      const lastTruth = T.n - 1;
      row.trueEndCell = `(${(truth.x_true[lastTruth] / 90 - 0.5).toFixed(2)}, ${(truth.y_true[lastTruth] / 90 - 0.5).toFixed(2)})`;
    }
    results.push(row);
  }
}

/* ---------- 表を出す ---------- */
function printResults(results) {
  const withTruth = results.filter((r) => r.cmp);
  if (withTruth.length) {
    console.log("| 場面 | 行 | 直した行/壁を使った行 | 横のずれ(直した行) RMS / 最大 [mm] | 横のずれ(phase1 全部) RMS / 最大 | 前後のずれ(phase1 全部) RMS / 最大 [mm] | 位置のずれ 最大 calc / fix [mm] | 最後の位置のずれ calc / fix [mm] | 通路の取りちがえ | ジャイロのずれの覚えちがい 最後 / RMS [deg](本当のずれ) | 壁の食いちがい |");
    console.log("|---|---|---|---|---|---|---|---|---|---|---|");
    for (const r of withTruth) {
      const c = r.cmp;
      const wrong = c.wrongCorridorAt === null ? "なし" : `あり(t=${c.wrongCorridorAt.toFixed(2)}s)`;
      console.log(`| ${(r.memo || r.name).replace(/^sim-/, "")} | ${r.n}${r.full === "1" ? "(full)" : ""} | ${c.fixedRows}/${c.wallRows} (${f1(100 * c.coverage)}%) | ${f1(c.latRms)} / ${f1(c.latMax)} | ${f1(c.p1Rms)} / ${f1(c.p1Max)} | ${f1(c.alongRms)} / ${f1(c.alongMax)} | ${f1(c.maxCalc)} / ${f1(c.maxFix)} | ${f1(c.endCalc)} / ${f1(c.endFix)} | ${wrong} | ${f2(c.headingErrEnd)} / ${f2(c.headingErrRms)} (${f2(c.trueGyroGapEnd)}) | ${r.maze ? c.wallMismatch : "迷路なし"} |`);
    }
  }
  const others = results.filter((r) => !r.cmp);
  if (others.length) {
    console.log("\n正解のないログ:");
    for (const r of others) {
      if (r.error) console.log(`  ${r.name}  エラー: ${r.error}`);
      else if (r.note) console.log(`  ${r.name}  ${r.note}`);
      else console.log(`  ${r.name}  ${r.n} 行、直した行 ${r.fixed}、終わりの区画 ${r.endCell}、NaN の行 ${r.nanRows}`);
    }
  }
}

/* 2 つの viewer.html の結果を、場面ごとに横に並べて出す(「前 → 後」) */
function printSideBySide(names, resultsList) {
  console.log("A = " + names[0] + "\nB = " + names[1] + "\n");
  const a = resultsList[0], b = resultsList[1];
  const pair = (x, y) => (x === y ? x : `${x} → ${y}`);
  console.log("| 場面 | 直した行/壁を使った行 A → B | 横のずれ(直した行) RMS/最大 A → B | 横のずれ(phase1 全部) 最大 A → B | 前後のずれ(phase1 全部) RMS/最大 A → B | 位置のずれ 最大 fix A → B | 最後の位置のずれ fix A → B | 通路の取りちがえ A / B | ジャイロの覚えちがい RMS A → B | 右のずれの見積もり B [mm] |");
  console.log("|---|---|---|---|---|---|---|---|---|---|");
  for (let i = 0; i < a.length; i++) {
    if (!a[i].cmp || !b[i].cmp) continue;
    const ca = a[i].cmp, cb = b[i].cmp;
    const wrong = (c) => (c.wrongCorridorAt === null ? "なし" : `あり(${c.wrongCorridorAt.toFixed(2)}s)`);
    console.log(`| ${(a[i].memo || a[i].name).replace(/^sim-/, "")} | ${pair(`${ca.fixedRows}/${ca.wallRows}`, `${cb.fixedRows}/${cb.wallRows}`)} | ${pair(`${f1(ca.latRms)}/${f1(ca.latMax)}`, `${f1(cb.latRms)}/${f1(cb.latMax)}`)} | ${pair(f1(ca.p1Max), f1(cb.p1Max))} | ${pair(`${f1(ca.alongRms)}/${f1(ca.alongMax)}`, `${f1(cb.alongRms)}/${f1(cb.alongMax)}`)} | ${pair(f1(ca.maxFix), f1(cb.maxFix))} | ${pair(f1(ca.endFix), f1(cb.endFix))} | ${wrong(ca)} / ${wrong(cb)} | ${pair(f2(ca.headingErrRms), f2(cb.headingErrRms))} | ${f1(b[i].biasMm)} (${b[i].biasRows ?? "-"} 行) |`);
  }
  console.log("\n正解のないログ(A → B):");
  for (let i = 0; i < a.length; i++) {
    if (a[i].cmp) continue;
    const show = (r) => {
      if (r.error) return "エラー: " + r.error;
      if (r.note) return r.note;
      return `直した ${r.fixed}/${r.n} 行 終わり ${r.endCell}` + (r.nanRows ? ` NaN ${r.nanRows} 行` : "") + (r.biasMm !== undefined ? ` 右のずれ ${f1(r.biasMm)}mm(${r.biasRows} 行)` : "");
    };
    const sa = show(a[i]), sb = show(b[i]);
    console.log(`  ${a[i].name}: ${sa === sb ? "同じ: " + sa : sa + "  →  " + sb}`);
  }
}

function main() {
  const args = inputs;
  if (args.length === 0) {
    console.log("使い方: node tools/track_check.js [--viewer viewer.html のパス …] [--variant gain002 …] フォルダ [フォルダ …]");
    process.exit(1);
  }
  if (variantNames.length) console.log("書きかえて試した案: " + variantNames.join(", ") + "\n");
  let files = [];
  for (const arg of args) {
    if (fs.statSync(arg).isDirectory()) files = files.concat(fs.readdirSync(arg).filter((f) => f.endsWith("_log.txt")).sort().map((f) => path.join(arg, f)));
    else files.push(arg);
  }
  const resultsList = [];
  for (const viewerPath of viewerPaths) {
    viewer = loadViewer(viewerPath, variantNames);
    const results = [];
    for (const f of files) checkLog(f, results);
    resultsList.push(results);
  }
  if (resultsList.length === 1) printResults(resultsList[0]);
  else printSideBySide(viewerPaths, resultsList);
  let errors = 0;
  for (const results of resultsList) errors += results.filter((r) => r.error).length;
  if (errors > 0) process.exit(2);
}

main();
