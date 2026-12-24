"""Shared drawing helpers: text as outlines, language switching, themes.

Text is converted to paths, so a card looks the same everywhere and every line
is measured before it is placed.

Language: an SVG shown through <img> still honours <switch systemLanguage>, so
one file carries all three languages and the visitor's browser picks one. The
browser takes the FIRST child that matches ANY of its languages, which is why
English goes last and has no attribute (most uk/ru visitors list English too).
Russian goes before Ukrainian: a Russian browser that also lists Ukrainian must
stay Russian. The price: a Ukrainian browser that also lists Russian gets Russian.
"""
from functools import lru_cache
from pathlib import Path

from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.ttLib import TTFont
from fontTools.varLib.instancer import instantiateVariableFont

ROOT = Path(__file__).resolve().parent.parent
FONTS = ROOT / "tools" / "fonts"
LANGS = ("ru", "uk", "en")  # order matters, see above

INK = "#16130d"
YELLOW = "#ffd93d"
THEMES = {
    "light": dict(paper="#fffdf6", ink=INK, line=INK, muted="#5f594b", empty="#e9e4d6"),
    "dark": dict(paper="#1b1912", ink="#fbf6e6", line="#fbf6e6", muted="#b9b19c", empty="#38342a"),
}
FACES = {"display": ("unbounded", 800), "body": ("onest", 500), "bold": ("onest", 700)}


@lru_cache(None)
def _faces(face):
    family, weight = FACES[face]
    out = []
    for script in ("latin", "cyrillic", "cyrillic-ext"):
        path = FONTS / f"{family}-{script}-wght-normal.woff2"
        font = instantiateVariableFont(TTFont(path), {"wght": weight})
        out.append((font["head"].unitsPerEm, font.getBestCmap(), font.getGlyphSet()))
    return out


@lru_cache(None)
def _glyph(face, ch):
    for upm, cmap, glyphs in _faces(face):
        if ord(ch) in cmap:
            pen = SVGPathPen(glyphs, ntos=lambda v: str(round(v)))
            glyph = glyphs[cmap[ord(ch)]]
            glyph.draw(pen)
            return pen.getCommands(), glyph.width, upm
    raise ValueError(f"no glyph for {ch!r} in {face}")


def width(text, face, size):
    return sum(w * size / upm for _, w, upm in (_glyph(face, c) for c in text))


def text(x, y, s, face, size, fill, anchor="start"):
    """One line of text with its baseline at y."""
    x -= {"start": 0, "middle": 0.5, "end": 1}[anchor] * width(s, face, size)
    out = []
    for ch in s:
        d, w, upm = _glyph(face, ch)
        k = size / upm
        if d:
            out.append(f'<path transform="translate({x:.1f} {y:.1f})scale({k:.4f} {-k:.4f})" d="{d}"/>')
        x += w * k
    return f'<g fill="{fill}">{"".join(out)}</g>'


def wrap(s, face, size, max_width, max_lines):
    lines, line = [], ""
    for word in s.split():
        trial = f"{line} {word}".strip()
        if line and width(trial, face, size) > max_width:
            lines.append(line)
            line = word
        else:
            line = trial
    lines.append(line)
    if len(lines) > max_lines or any(width(l, face, size) > max_width for l in lines):
        raise ValueError(f"text does not fit ({len(lines)} lines): {s}")
    return lines


def paragraph(x, y, s, face, size, fill, max_width, max_lines, leading=1.35):
    return "".join(
        text(x, y + i * size * leading, l, face, size, fill)
        for i, l in enumerate(wrap(s, face, size, max_width, max_lines))
    )


def frame(w, h, theme):
    """Outlined card with a hard offset shadow."""
    t = THEMES[theme]
    return (
        f'<rect x="8" y="8" width="{w - 10}" height="{h - 10}" rx="16" fill="{t["line"]}"/>'
        f'<rect x="2" y="2" width="{w - 10}" height="{h - 10}" rx="16" fill="{t["paper"]}" stroke="{t["line"]}" stroke-width="3"/>'
    )


def write(out_dir, name, w, h, common, per_lang):
    """Write name.svg (browser picks the language) and <lang>/name.svg (fixed).

    per_lang: callable(lang) -> svg markup that differs between languages.
    """
    parts = {lang: per_lang(lang) for lang in LANGS}
    switch = "".join(
        f'<g systemLanguage="{lang}">{body}</g>' if lang != "en" else f"<g>{body}</g>"
        for lang, body in parts.items()
    )
    bodies = {"": f"<switch>{switch}</switch>", **parts}
    for sub, body in bodies.items():
        path = Path(out_dir) / sub / f"{name}.svg"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">{common}{body}</svg>',
            encoding="utf-8",
        )
