# hardware/

回路・基板の設計データを格納します。設計ツールは [KiCad](https://www.kicad.org/) を使用します。

## 構成の考え方

基板（プロジェクト）ごとにディレクトリを分けて `hardware/kicad/` 以下に配置してください。例:

```
hardware/
├── kicad/
│   ├── TORANEKO.Mk3/
│   ├── motor-driver-board/
│   └── sensor-board/
├── mk4/           # Mk4 の回路の確かめ（check_pins.py：マイコンのピンの割り当てを ST のデータで確かめる）
└── datasheets/    # 使用部品のデータシートPDF（型番横断で一元管理）
```

使用部品のデータシートは [datasheets/](./datasheets/) にまとめています。

各プロジェクトディレクトリには、KiCad のプロジェクト一式（`.kicad_pro` / `.kicad_sch` / `.kicad_pcb` など）に加えて、
以下も一緒に管理することを推奨します。

- `BOM.csv`（部品表）
- `README.md`（基板の役割、電源電圧、コネクタ・ピンアサインの概要）
- 発注用に出力したガーバー・ドリルデータ（`fab-output/` 等のサブディレクトリにまとめる）

## 運用メモ

- 基板データが大きくなってきた場合は Git LFS の導入を検討します（現時点では未導入）。
- 回路変更とそれに対応するソフトウェア変更は、可能な限り同じコミット/PRで紐付けてください。
