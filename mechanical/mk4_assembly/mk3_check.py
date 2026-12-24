"""Mk3 を、assembly.py と同じ密度・同じ仮の重さで見積もり、測った重さ（約 26g）とくらべる。

使い方:  python3 mk3_check.py
わけ:    assembly.py の重さには、電池・モーターなど、重さがわからない部品の「仮の値」が入っている。
         同じ仮の値で Mk3 を見積もると、測った 26g とどれだけずれるかで、仮の値が大きすぎるか小さすぎるかがわかる。
         Mk4 と Mk3 の差は、仮の値がずれていてもあまり変わらない（同じ部品は、両方で同じだけずれるため）

Mk3 の部品の体積は、Mk3 の STEP（../exported/TORANEKO.Mk3_v36.step）から読んだ値（2026-12-11）。
STEP から部品ごとの体積を読むには細かい関数がいるので、ここには読んだ数だけを書いた。
スカートの枠とバッテリーホルダーは、STEP に入っていないので、../skirt_slider/ と ../battery_holder/ の STEP から読んだ。
"""
import math

import assembly

MK3_MEASURED_G = 26.0    # 2026-11-10 に吸引の力を測ったときの機体の重さ（docs/next-machine.md の 2 つ目）
MK3_RESIN_DENSITY = 1.15 # Mk3 のホイール・マウント・センサホルダ・支柱の材料はわからないので、光造形の樹脂とした（仮）
LED_DENSITY = 1.2        # 3mm の砲弾型 LED（エポキシ）
MK3_SCREW_COUNT = 8      # Mk3 のねじの数（仮）


def row(name, weight_g, how):
    """表の 1 行（名前・重さ・出し方）。"""
    return {"name": name, "weight": weight_g, "how": how}


def from_volume(name, count, volume_mm3, density, how):
    """体積 × 密度 × 個数 で、表の 1 行を作る。"""
    weight_g = count * volume_mm3 / 1000.0 * density
    return row(f"{name} × {count}", weight_g, how)


def mk3_rows():
    """Mk3 の部品の一覧。"""
    a = assembly   # 短く書くため
    rows = []
    rows.append(from_volume("基板（板だけ。0.6mm）", 1, 1209.9, a.PCB_DENSITY, "CAD"))
    rows.append(from_volume("上部固定基板（板だけ）", 1, 272.7, a.PCB_DENSITY, "CAD"))
    rows.append(from_volume("ホイール", 2, 320.5, MK3_RESIN_DENSITY, "CAD仮（材料がわからない）"))
    # タイヤは Mk4 と同じ RT のマイクロマウス用タイヤ 30 度（2026-12-11 に作者が教えてくれた）。
    # Mk3 の STEP のタイヤ（168.6mm³）は実物より細いので、買ったときの大きさ（外径 12.2・内径 8.6・幅 3.8）から体積を出す。
    # 伸ばしてはめても、ゴムの体積は変わらない
    tire_mm3 = math.pi / 4 * (12.2 ** 2 - 8.6 ** 2) * 3.8
    rows.append(from_volume("タイヤ（RT 30 度）", 2, tire_mm3, a.TIRE_DENSITY, "データシート（RT の大きさ）"))
    rows.append(from_volume("41T", 2, 135.0, a.BRASS_DENSITY, "CAD（真鍮）"))
    rows.append(from_volume("ピニオン", 2, 14.7, a.BRASS_DENSITY, "CAD（真鍮）"))
    rows.append(from_volume("軸受 LF-630", 4, 36.2, a.STEEL_DENSITY, "CAD（玉まで描いてある）"))
    rows.append(from_volume("平行ピン 3×6", 2, 42.4, a.STEEL_DENSITY, "CAD"))
    rows.append(from_volume("磁石 φ3", 2, 7.1, a.MAGNET_DENSITY, "CAD"))
    rows.append(from_volume("モータマウント", 2, 371.5, MK3_RESIN_DENSITY, "CAD仮（材料がわからない）"))
    rows.append(from_volume("センサホルダ", 4, 181.2, MK3_RESIN_DENSITY, "CAD仮（材料がわからない）"))
    rows.append(from_volume("3mm の LED", 4, 71.5, LED_DENSITY, "CAD仮"))
    rows.append(from_volume("支柱", 2, 53.6, MK3_RESIN_DENSITY, "CAD仮（材料がわからない）"))
    rows.append(from_volume("吸引ファンモータマウント", 1, 136.7, MK3_RESIN_DENSITY, "CAD仮"))
    rows.append(from_volume("吸引ファン（アクリル）", 1, 424.3, a.ACRYLIC_DENSITY, "CAD"))
    rows.append(from_volume("スカートの枠（長方形）", 1, 367.0, a.PLA_DENSITY, "CAD"))
    rows.append(from_volume("バッテリーホルダー", 1, 1039.8, a.PLA_DENSITY, "CAD（使っていたとして）"))
    rows.append(row("電池 × 2", 2 * a.BATTERY_G, "assembly.py と同じ"))
    rows.append(row("モーター × 2", 2 * a.MOTOR_G, "assembly.py と同じ"))
    rows.append(row("ファンのモーター", a.FAN_MOTOR_G, "assembly.py と同じ"))
    rows.append(row("エンコーダ基板 × 2", 2 * a.ENCODER_BOARD_G, "assembly.py と同じ"))
    rows.append(row("基板の部品", a.BOARD_PARTS_G, "assembly.py と同じ"))
    rows.append(row(f"ねじ × {MK3_SCREW_COUNT}", MK3_SCREW_COUNT * a.SCREW_G, "仮"))
    rows.append(row("線", a.WIRES_G, "assembly.py と同じ"))
    rows.append(row("両面テープ・スカートの袋など", a.OTHERS_G, "assembly.py と同じ"))
    return rows


def print_rows(rows):
    """表を出して、合計を返す。"""
    total_g = 0.0
    for one in rows:
        print(f"  {one['name']:<26}{one['weight']:>6.2f}g   {one['how']}")
        total_g = total_g + one["weight"]
    return total_g


if __name__ == "__main__":
    print("Mk3 の重さの見積もり（assembly.py と同じ密度・同じ仮の値で）")
    total_g = print_rows(mk3_rows())
    print(f"  合計 {total_g:.2f}g（測った重さ {MK3_MEASURED_G:.0f}g との差 {total_g - MK3_MEASURED_G:+.2f}g）")
    if total_g > MK3_MEASURED_G:
        print("  → 見積もりのほうが重い。仮の値（電池・基板の部品など）か、Mk3 の部品の密度が大きすぎるかもしれない")
    else:
        print("  → 見積もりのほうが軽い。仮の値が小さすぎるか、数えていない部品がある")
