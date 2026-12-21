"""Saving range-test results: JSON data and a chart."""

import json
from pathlib import Path

from PIL import Image, ImageDraw


def save_json(result, path):
    Path(path).write_text(json.dumps(result, indent=1))


def chart(result, path):
    """Angle against pulse width: sweeps up (blue), down (red), end-stop search (grey)."""
    w, h, m = 900, 560, 70
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)
    pts = [p for s in result["sweeps"] for p in s["points"] if p[1] is not None]
    pts += [p for e in result["explore"].values() for p in e["points"] if p[1] is not None]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    x0, x1 = min(xs) - 20, max(xs) + 20
    y0, y1 = min(ys) - 5, max(ys) + 5
    X = lambda v: m + (v - x0) / (x1 - x0) * (w - 2 * m)
    Y = lambda v: h - m - (v - y0) / (y1 - y0) * (h - 2 * m)
    d.rectangle([m, m, w - m, h - m], outline="#999")
    for v in range(int(x0 // 250 + 1) * 250, int(x1) + 1, 250):
        d.line([X(v), m, X(v), h - m], fill="#eee")
        d.text((X(v) - 14, h - m + 8), str(v), fill="#444")
    for v in range(int(y0 // 30 + 1) * 30, int(y1) + 1, 30):
        d.line([m, Y(v), w - m, Y(v)], fill="#eee")
        d.text((m - 40, Y(v) - 6), f"{v}", fill="#444")
    colours = {"up": "#2563eb", "down": "#dc2626"}
    for s in result["sweeps"]:
        line = [(X(u), Y(a)) for u, a in s["points"] if a is not None]
        if len(line) > 1:
            d.line(line, fill=colours[s["direction"]], width=2)
    for e in result["explore"].values():
        for u, a in e["points"]:
            if a is not None:
                d.ellipse([X(u) - 2, Y(a) - 2, X(u) + 2, Y(a) + 2], fill="#888")
    s = result.get("summary", {})
    if s:
        d.text((m, 20), f"Servo SER{result['servo']}: {s['range_deg']} deg over "
               f"{s['range_us'][0]}-{s['range_us'][1]} us, backlash {s['backlash_deg_median']} deg",
               fill="#111")
    d.text((m, 38), "blue = sweeping up, red = down, grey = finding the end stops", fill="#666")
    d.text((w / 2 - 50, h - 30), "pulse width (us)", fill="#444")
    d.text((8, m - 20), "angle (deg)", fill="#444")
    img.save(path)
