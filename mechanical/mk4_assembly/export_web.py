"""暫定の 3D（docs/mk4/mk4_concept.html）に、今の CAD の形を入れる。

使い方:  python3 export_web.py   （cadquery が必要）
         先に assembly.py と同じ順で、下フレーム・ファン・足回り・メイン基板のスクリプトを動かして、STEP を作っておく
出力:    docs/mk4/mk4_concept.html の中の <script id="mesh-data" ...> 〜 </script> を書きかえる
         （ページのほかの所はさわらない。部品の色・説明はページの中の PART_STYLE で決めている）

【しくみ】
  assembly.py の部品の一覧（all_parts）から、形のある部品を 1 つずつ取り出し、面を小さな三角形に分ける。
  三角形の角の座標を 0.01mm 単位の整数（-327.68〜327.67mm まで入る）にして、
  数の並びを base64（文字だけでバイナリを書く方法）にしてページに入れる。
  面ごとに三角形を分けるので、ページでは、面のなかは滑らかに、面と面の境目は角が立って見える。

  壁センサ（発光・受光・OPV 基板）はページの中で、向きを変えられる形として作っているので、ここでは入れない。
"""
import base64
import json
from array import array
from pathlib import Path

import assembly

OUT = Path(__file__).resolve().parent
HTML = OUT.parent.parent / "docs" / "mk4" / "mk4_concept.html"

TOLERANCE_MM = 0.02        # 三角形と本当の面のずれの最大（小さいほどきれいだが、ページが重くなる）
ANGLE_TOLERANCE_RAD = 0.25 # 曲がった面を分けるときの、となりの三角形の向きの差の最大
SKIP_NAMES = ["壁センサ（発光 4・受光 4・OPV 基板 2）"]   # ページの中で作る部品

BEGIN_TAG = '<script id="mesh-data" type="application/json">'
END_TAG = "</script>"


def to_hundredths(value_mm):
    """mm の値を、0.01mm 単位の整数にする。"""
    return int(round(value_mm * 100))


def part_mesh(shape):
    """形を三角形に分けて、角の座標の並び（x, y, z, x, y, z, ...）と、三角形の並び（角の番号 3 つずつ）を返す。
    面ごとに分けるので、となりの面と同じ点でも、別の角として数える"""
    positions = array("h")   # "h" は 2 バイトの整数（-32768〜32767）
    indices = []
    for face in shape.val().Faces():
        points, triangles = face.tessellate(TOLERANCE_MM, ANGLE_TOLERANCE_RAD)
        first = len(positions) // 3   # この面の最初の角の番号
        for point in points:
            positions.append(to_hundredths(point.x))
            positions.append(to_hundredths(point.y))
            positions.append(to_hundredths(point.z))
        for a, b, c in triangles:
            indices.append(first + a)
            indices.append(first + b)
            indices.append(first + c)
    return positions, indices


def to_base64(numbers):
    """数の並び（array）を base64 の文字にする。"""
    return base64.b64encode(numbers.tobytes()).decode("ascii")


def part_record(part):
    """1 つの部品を、ページに入れる形（名前・座標・三角形）にする。"""
    positions, indices = part_mesh(part["shape"])
    corner_count = len(positions) // 3
    big = corner_count > 65535
    if big:
        index_array = array("I", indices)   # 4 バイトの整数（角が 65536 個より多いとき）
    else:
        index_array = array("H", indices)   # 2 バイトの整数
    print(f"  {part['name']:<28}角 {corner_count:>6}、三角形 {len(indices) // 3:>6}")
    return {"name": part["name"], "pos": to_base64(positions), "idx": to_base64(index_array), "big": big}


def write_into_html(records):
    """ページの中の mesh-data の所を書きかえる。"""
    text = HTML.read_text(encoding="utf-8")
    start = text.index(BEGIN_TAG) + len(BEGIN_TAG)
    end = text.index(END_TAG, start)
    data = json.dumps({"unit_mm": 0.01, "parts": records}, ensure_ascii=False)
    text = text[:start] + data + text[end:]
    HTML.write_text(text, encoding="utf-8")
    print(f"形のデータ {len(data) / 1000:.0f}kB、ページ全体 {len(text.encode('utf-8')) / 1000:.0f}kB")


if __name__ == "__main__":
    records = []
    for part in assembly.all_parts():
        if part["shape"] is None:
            continue
        if part["name"] in SKIP_NAMES:
            continue
        records.append(part_record(part))
    write_into_html(records)
    print(f"出力: {HTML}")
