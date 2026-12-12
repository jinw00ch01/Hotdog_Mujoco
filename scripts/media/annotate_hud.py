"""HUD 화면 그림에 번호를 붙인다 (README 와 docs/engineering/web-hud.md 의 그림).

    python3 scripts/media/annotate_hud.py            # docs/images/hud.png, hud_drone.png → docs/assets/hud/

빨간 동그라미(둥근 테두리)는 누르는 것, 파란 상자는 읽기만 하는 것이다. 번호는 web-hud.md 의 표와 같다.
자리는 1600x900 으로 찍은 화면(`scripts/hud_capture.py` 의 기본 크기)에서 잰 것이다. 화면 배치를 바꾸면
아래 표를 고치거나, `--rects 이름.json` 으로 {"번호": [x0, y0, x1, y1]} 를 넘겨 덮어쓴다.
필요한 것은 Pillow 뿐이다.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
RED, BLUE, WHITE, DARK = (255, 77, 79), (56, 189, 248), (255, 255, 255), (4, 18, 28)
S = 2                                    # 그릴 때의 배율 (가장자리를 매끄럽게)

# 번호: (누르는 것인가, [x0, y0, x1, y1], 번호표 자리)
#   번호표 자리: 'tl' 'tr' 'bl' 'br' 는 모서리 바깥, 'l' 'r' 은 옆 가운데, 't' 는 위 가운데
OVERVIEW = {
    1: (True, [248, 8, 575, 54], "bl"),
    2: (False, [594, 10, 964, 54], "bl"),
    3: (False, [1236, 20, 1360, 42], "bl"),
    4: (True, [1366, 12, 1464, 50], "bl"),
    5: (True, [1472, 12, 1584, 50], "br"),
    6: (True, [60, 84, 440, 114], "bl"),
    7: (True, [486, 88, 712, 110], "bl"),
    8: (False, [34, 200, 698, 686], "tr"),
    9: (False, [20, 767, 576, 791], "r"),
    10: (False, [14, 812, 718, 886], "tr"),
    11: (True, [868, 84, 972, 114], "r"),
    12: (True, [1174, 88, 1248, 110], "l"),
    13: (False, [734, 124, 1254, 380], "tr"),
    14: (False, [738, 384, 970, 412], "r"),
    15: (True, [734, 480, 1254, 884], "tr"),
    16: (True, [1120, 442, 1248, 464], "l"),
    17: (False, [1280, 132, 1576, 274], "tr"),
    18: (False, [1280, 286, 1576, 368], "tr"),
    19: (False, [1276, 401, 1550, 423], "r"),
    20: (True, [1276, 428, 1582, 762], "l"),
    21: (False, [1276, 840, 1580, 878], "l"),
}

# 드론을 고른 화면: 달라지는 곳만
DRONE = {
    1: (True, [248, 8, 354, 54], "bl"),
    2: (False, [594, 10, 964, 54], "bl"),
    4: (True, [1366, 12, 1464, 50], "bl"),
    8: (False, [468, 722, 550, 764], "l"),
    10: (False, [14, 812, 718, 886], "tr"),
    11: (True, [840, 84, 928, 114], "r"),
    13: (False, [734, 124, 1254, 380], "tr"),
    14: (False, [738, 384, 892, 412], "r"),
    19: (False, [1278, 314, 1530, 336], "r"),
    20: (True, [1276, 342, 1582, 662], "l"),
}

# 잘라 낼 곳: 이름 → (자를 자리, 남길 번호)
CROPS = {
    "annotated_header": ([236, 0, 1600, 82], range(1, 6)),
    "annotated_map": ([8, 72, 738, 892], range(6, 11)),
    "annotated_camera": ([728, 72, 1260, 422], range(11, 15)),
    "annotated_alerts": ([728, 428, 1260, 892], range(15, 17)),
    "annotated_fire": ([1232, 72, 1596, 892], range(17, 22)),
}


def font(size: int) -> ImageFont.FreeTypeFont:
    for name in ("DejaVuSans-Bold.ttf", "NanumGothicBold.ttf", "NotoSansCJK-Bold.ttc"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def badge_at(box, where: str, r: float):
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    return {
        "tl": (x0 + r * 0.2, y0 - r * 0.2), "tr": (x1 - r * 0.2, y0 - r * 0.2),
        "bl": (x0 + r * 0.6, y1 + r * 0.9), "br": (x1 - r * 0.6, y1 + r * 0.9),
        "l": (x0 - r * 1.2, cy), "r": (x1 + r * 1.2, cy), "t": (cx, y0 - r * 1.1),
    }[where]


def annotate(src: Path, marks: dict, only=None, radius: int = 15) -> Image.Image:
    """번호를 그린 그림을 S 배로 키운 크기로 돌려준다."""
    img = Image.open(src).convert("RGB")
    img = img.resize((img.width * S, img.height * S), Image.LANCZOS)
    g = ImageDraw.Draw(img)
    f = font(int(radius * 1.15 * S))
    for n, (press, box, where) in marks.items():
        if only is not None and n not in only:
            continue
        color = RED if press else BLUE
        b = [v * S for v in box]
        if press:                        # 누르는 것: 둥근 테두리
            rad = min((b[3] - b[1]) / 2, 22 * S)
            g.rounded_rectangle(b, radius=rad, outline=color, width=3 * S)
        else:                            # 읽는 것: 네모 상자
            g.rectangle(b, outline=color, width=2 * S)
    for n, (press, box, where) in marks.items():      # 번호표는 테두리 위에
        if only is not None and n not in only:
            continue
        color = RED if press else BLUE
        r = radius * S
        cx, cy = (v * S for v in badge_at(box, where, radius))
        cx = min(max(cx, r + 2), img.width - r - 2)
        cy = min(max(cy, r + 2), img.height - r - 2)
        g.ellipse([cx - r, cy - r, cx + r, cy + r], fill=color, outline=WHITE, width=2 * S)
        g.text((cx, cy), str(n), font=f, fill=WHITE if press else DARK, anchor="mm")
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", type=Path, default=ROOT / "docs/images/hud.png", help="로봇을 고른 화면")
    ap.add_argument("--drone", type=Path, default=ROOT / "docs/images/hud_drone.png", help="드론을 고른 화면")
    ap.add_argument("--rects", type=Path, help="로봇 화면의 자리를 덮어쓸 JSON: {번호: [x0, y0, x1, y1]}")
    ap.add_argument("--out", type=Path, default=ROOT / "docs/assets/hud")
    args = ap.parse_args()
    marks = dict(OVERVIEW)
    if args.rects:
        for k, box in json.loads(args.rects.read_text()).items():
            press, _, where = marks[int(k)]
            marks[int(k)] = (press, box, where)
    args.out.mkdir(parents=True, exist_ok=True)

    full = annotate(args.robot, marks)
    full.resize((full.width // S, full.height // S), Image.LANCZOS).save(args.out / "annotated_overview.png", optimize=True)
    for name, (crop, keep) in CROPS.items():
        part = annotate(args.robot, marks, only=set(keep)).crop([v * S for v in crop])
        part.save(args.out / f"{name}.png", optimize=True)
    drone = annotate(args.drone, DRONE)
    drone.resize((drone.width // S, drone.height // S), Image.LANCZOS).save(args.out / "annotated_drone.png", optimize=True)
    for p in sorted(args.out.glob("annotated_*.png")):
        print(p.relative_to(ROOT), Image.open(p).size, f"{p.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
