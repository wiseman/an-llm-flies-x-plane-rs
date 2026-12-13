# /// script
# requires-python = ">=3.11"
# dependencies = [
#     "rich",
# ]
# ///
"""Render a TUI screen capture (ANSI text) to a PNG.

Capture a running TUI with tmux, then render:

    tmux capture-pane -e -p -t SESSION > screen.ansi
    uv run scripts/tui_screenshot.py screen.ansi screen.png

Each character is placed in its own fixed-size cell, so braille, box-drawing
and fallback glyphs stay on the grid whatever their font metrics. The page is
rendered with headless Chrome.
"""

import argparse
import html
import re
import subprocess
import sys
import tempfile
from pathlib import Path

from rich.color import ColorType
from rich.console import Console
from rich.style import Style
from rich.terminal_theme import TerminalTheme
from rich.text import Text

CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"

# A dark terminal palette (background, foreground, 8 normal, 8 bright).
THEME = TerminalTheme(
    (13, 17, 23),
    (201, 209, 217),
    [
        (72, 79, 88),
        (255, 123, 114),
        (63, 185, 80),
        (210, 153, 34),
        (88, 166, 255),
        (188, 140, 255),
        (57, 197, 207),
        (177, 186, 196),
    ],
    [
        (110, 118, 129),
        (255, 161, 152),
        (86, 211, 100),
        (227, 179, 65),
        (121, 192, 255),
        (210, 168, 255),
        (86, 212, 221),
        (240, 246, 252),
    ],
)


def hexrgb(rgb) -> str:
    r, g, b = rgb
    return f"#{r:02x}{g:02x}{b:02x}"


def resolve(color, foreground: bool) -> str | None:
    if color is None or color.type == ColorType.DEFAULT:
        return None
    return hexrgb(color.get_truecolor(THEME, foreground=foreground))


def cell_css(style: Style) -> str:
    fg = resolve(style.color, True)
    bg = resolve(style.bgcolor, False)
    if style.reverse:
        fg, bg = bg or hexrgb(THEME.background_color), fg or hexrgb(THEME.foreground_color)
    out = []
    if fg:
        out.append(f"color:{fg}")
    if bg:
        out.append(f"background:{bg}")
    if style.bold:
        out.append("font-weight:700")
    if style.dim:
        out.append("opacity:.6")
    if style.italic:
        out.append("font-style:italic")
    if style.underline:
        out.append("text-decoration:underline")
    return ";".join(out)


# Box-drawing characters drawn as line segments: arms (left, right, up, down).
BOX_ARMS = {
    "─": "lr", "│": "ud", "┌": "rd", "┐": "ld", "└": "ru", "┘": "lu",
    "├": "udr", "┤": "udl", "┬": "lrd", "┴": "lru", "┼": "lrud",
}
LINE = "1.5px"
ARM = {
    "l": f"left center/calc(50% + 0.75px) {LINE}",
    "r": f"right center/calc(50% + 0.75px) {LINE}",
    "u": f"center top/{LINE} calc(50% + 0.75px)",
    "d": f"center bottom/{LINE} calc(50% + 0.75px)",
}
# Braille dot bits: (bit, column, row) in a 2x4 grid.
BRAILLE = [(0x01, 0, 0), (0x02, 0, 1), (0x04, 0, 2), (0x40, 0, 3),
           (0x08, 1, 0), (0x10, 1, 1), (0x20, 1, 2), (0x80, 1, 3)]


def glyph(ch: str, cell_w: float, cell_h: float) -> tuple[str, str]:
    """Return (extra css, inner html) for one character cell."""
    if ch in BOX_ARMS:
        layers = ",".join(
            f"linear-gradient(currentColor,currentColor) {ARM[a]} no-repeat" for a in BOX_ARMS[ch]
        )
        return f"background:{layers}", ""
    code = ord(ch)
    if 0x2800 < code <= 0x28FF:
        bits = code - 0x2800
        dots = []
        for bit, cx, cy in BRAILLE:
            if bits & bit:
                x = (cx + 0.5) * cell_w / 2
                y = (cy + 0.5) * cell_h / 4
                dots.append(f'<i style="left:{x:.2f}px;top:{y:.2f}px"></i>')
        return "", "".join(dots)
    return "", html.escape(ch)


def parse_range(spec: str | None, total: int) -> tuple[int, int]:
    """'A-B' (1-based, inclusive) -> (start, end) 0-based half-open."""
    if not spec:
        return 0, total
    a, b = spec.split("-")
    return int(a) - 1, int(b)


def build_html(
    ansi: str,
    cols: int,
    cell_w: float,
    cell_h: float,
    font_px: float,
    row_spec: str | None = None,
    col_spec: str | None = None,
) -> tuple[str, int, int]:
    console = Console(width=cols, color_system="truecolor", force_terminal=True)
    lines = ansi.rstrip("\n").split("\n")
    r0, r1 = parse_range(row_spec, len(lines))
    lines = lines[r0:r1]
    c0, c1 = parse_range(col_spec, cols)
    rows = []
    for line in lines:
        text = Text.from_ansi(line, no_wrap=True, end="")
        spans = []
        col = 0
        for seg in text.render(console):
            css = cell_css(seg.style) if seg.style else ""
            for ch in seg.text:
                if col >= c1:
                    break
                if col < c0 or (ch == " " and "background" not in css):
                    col += 1
                    continue
                extra, inner = glyph(ch, cell_w, cell_h)
                if extra and "background:" in css:
                    # Keep the cell background under the drawn lines.
                    bg = re.search(r"background:([^;]+)", css).group(1)
                    extra = extra + "," + f"{bg}"
                    css = re.sub(r"background:[^;]+;?", "", css)
                style = ";".join(x for x in (f"left:{(col - c0) * cell_w:.2f}px", css, extra) if x)
                spans.append(f'<span style="{style}">{inner}</span>')
                col += 1
        rows.append(f'<div class="r">{"".join(spans)}</div>')
    pad = 16
    width = int((c1 - c0) * cell_w + 2 * pad)
    height = int(len(lines) * cell_h + 2 * pad)
    page = f"""<!DOCTYPE html><html><head><meta charset="utf-8"><style>
html,body{{margin:0;background:{hexrgb(THEME.background_color)};}}
#t{{position:relative;padding:{pad}px;color:{hexrgb(THEME.foreground_color)};
  font-family:"Fira Code",Menlo,monospace;font-size:{font_px}px;font-variant-ligatures:none;}}
.r{{position:relative;height:{cell_h}px;}}
.r span{{position:absolute;top:0;width:{cell_w}px;height:{cell_h}px;line-height:{cell_h}px;
  text-align:center;white-space:pre;overflow:visible;}}
.r span i{{position:absolute;width:2.4px;height:2.4px;margin:-1.2px 0 0 -1.2px;
  border-radius:50%;background:currentColor;}}
</style></head><body><div id="t">{"".join(rows)}</div></body></html>"""
    return page, width, height


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ansi", type=Path)
    ap.add_argument("png", type=Path)
    ap.add_argument("--cols", type=int, default=160)
    ap.add_argument("--rows", help="crop to rows A-B (1-based, inclusive)")
    ap.add_argument("--columns", help="crop to columns A-B (1-based, inclusive)")
    ap.add_argument("--font-px", type=float, default=13.0)
    ap.add_argument("--scale", type=float, default=2.0)
    args = ap.parse_args()

    cell_w = round(args.font_px * 0.6, 2)
    cell_h = round(args.font_px * 1.25, 2)
    page, width, height = build_html(
        args.ansi.read_text(), args.cols, cell_w, cell_h, args.font_px, args.rows, args.columns
    )
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "screen.html"
        src.write_text(page)
        cmd = [
            CHROME,
            "--headless=new",
            "--disable-gpu",
            "--hide-scrollbars",
            f"--force-device-scale-factor={args.scale}",
            f"--window-size={width},{height}",
            f"--user-data-dir={tmp}/profile",
            f"--screenshot={args.png.resolve()}",
            src.as_uri(),
        ]
        # Headless Chrome occasionally exits non-zero; one retry is enough.
        for _ in range(2):
            done = subprocess.run(cmd, capture_output=True)
            if done.returncode == 0:
                break
        else:
            sys.exit(f"chrome failed ({done.returncode}): {done.stderr.decode(errors='replace')[-500:]}")
    print(args.png, file=sys.stderr)


if __name__ == "__main__":
    main()
