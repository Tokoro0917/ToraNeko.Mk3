#!/bin/bash
# push_logs.sh
# logs/ に保存したログを、まとめて GitHub に送る（git pull → git add → git commit → git push を 1 回で）
#
# ■ 使い方
#   1 回だけ、次の命令で「git logs」という短い命令を作っておく（ToraNeko.Mk3 のどのフォルダでもよい）：
#     git config alias.logs '!bash software/main-controller/tools/push_logs.sh'
#   そのあとは、ログを保存するたびに、ターミナルで次を打つだけ：
#     git logs
#   （git の「alias（別名）」の機能。先頭に ! を付けると、git は ToraNeko.Mk3 のいちばん上のフォルダで、
#     その後ろの命令を実行する）
#
# ■ すること
#   1. ToraNeko.Mk3 のいちばん上のフォルダへ移る
#   2. git pull で、GitHub の新しい変更を取り込む
#   3. software/main-controller/logs/ のファイルだけを git add する（ほかのファイルは入れない）
#   4. 新しいログがあれば、日時を名前にしてコミットする
#   5. git push で送る
#
# ■ 気をつけること
#   - git push は、今のブランチのまだ送っていないコミットを全部送る（ログのコミットだけではない）。
#     ログ以外にも、まだ送りたくないコミットがあるときは使わない（送る前に、送るコミットの一覧を出す）

# どこかで失敗したら、そこで止める（失敗したまま次へ進まない）
set -e

cd "$(git rev-parse --show-toplevel)"

echo "== 1/3 GitHub の新しい変更を取り込む（git pull）"
# --no-rebase --no-edit：こちらと GitHub の両方に新しいコミットがあるときは、まぜる（マージする）。
# 付けないと、git 2.27 からは「どうまぜるか決めて」というエラーで止まり、ログをコミットできなかった（2026-12-14）
git pull --no-rebase --no-edit

echo "== 2/3 logs/ のファイルをコミットする"
git add software/main-controller/logs/
# 最後に -- logs/ を付けて、logs/ だけを見る・コミットする（ほかに git add してあるファイルを、ログと一緒にコミットしないように）
if git diff --cached --quiet -- software/main-controller/logs/; then
  echo "新しいログはありません（コミットしない）"
else
  git commit -m "ログ $(date '+%Y-%m-%d %H:%M')" -- software/main-controller/logs/
fi

echo "== 3/3 GitHub に送る（git push）"
echo "送るコミット："
# @{u} は、このブランチの GitHub 側（送り先）。送り先がまだないときは一覧を出せないので、エラーにしない（|| true）
git log --oneline @{u}..HEAD || true
git push

echo "== 送れました"
