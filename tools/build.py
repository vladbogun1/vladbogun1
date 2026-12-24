"""Builds the profile page: assets/*.svg and the four READMEs.

    pip install fonttools brotli
    python tools/build.py

Edit the texts below, run, commit. Live numbers are made by tools/stats.py.
"""
import base64
import re

from svgkit import INK, LANGS, ROOT, THEMES, YELLOW, frame, paragraph, text, width, write

ASSETS = ROOT / "assets"
IMG = ROOT / "tools" / "img"
GH = "https://github.com/vladbogun1"
RAW_STATS = "https://raw.githubusercontent.com/vladbogun1/vladbogun1/output"

NAME = {"uk": ("Влад", "Богун"), "ru": ("Влад", "Богун"), "en": ("Vlad", "Bogun")}
ROLE = {
    "uk": "Інженер-програміст, CHI Software",
    "ru": "Инженер-программист, CHI Software",
    "en": "Software engineer at CHI Software",
}
ABOUT = {
    "uk": "Роблю магазин ігрових девайсів, програми для Windows та інструменти для стримерів.",
    "ru": "Делаю магазин игровых девайсов, программы для Windows и инструменты для стримеров.",
    "en": "I build a gaming gear shop, Windows apps and tools for streamers.",
}
SHOP = {
    "uk": "Магазин ігрових девайсів: сайт, застосунок у Telegram та адмінка. Працює трьома мовами.",
    "ru": "Магазин игровых девайсов: сайт, приложение в Telegram и админка. Работает на трёх языках.",
    "en": "Gaming gear shop: website, Telegram app and admin panel. Runs in three languages.",
}
SHOP_CTA = {"uk": "Відкрити магазин", "ru": "Открыть магазин", "en": "Open the shop"}
SITE = "bogun.site"
EMAIL = "vladbogun@gmail.com"
MAIL_CTA = {"uk": "Написати мені", "ru": "Написать мне", "en": "Email me"}

# slug, title, tech, link, {theme: picture}, texts
CARDS = [
    ("sounddeck", "SoundDeck", "C#, .NET, WebView2", f"{GH}/sounddeck",
     {"light": "sounddeck-light", "dark": "sounddeck-dark"},
     {"uk": "Звук кожної програми йде на свій пристрій: просто перетягни картку.",
      "ru": "Звук каждой программы идёт на своё устройство: просто перетащи карточку.",
      "en": "Sends each app's sound to its own device. Just drag the card."}),
    ("tunneldeck", "TunnelDeck", "C#, .NET, sing-box", f"{GH}/tunneldeck",
     {"light": "tunneldeck", "dark": "tunneldeck"},
     {"uk": "VPN лише для вибраних програм. Ігри та дзвінки йдуть напряму.",
      "ru": "VPN только для выбранных программ. Игры и звонки идут напрямую.",
      "en": "VPN only for the apps you pick. Games and calls go direct."}),
    ("dubbed", "Dubbed", "JavaScript, Chrome, Firefox", f"{GH}/dubbed",
     {"light": "dubbed", "dark": "dubbed"},
     {"uk": "Показує у Steam ігри, які справді озвучені твоєю мовою.",
      "ru": "Показывает в Steam игры, которые правда озвучены на твоём языке.",
      "en": "Finds Steam games that are really voiced in your language."}),
    ("obs-overlay", "OBS Overlay", "TypeScript, PixiJS, GLSL", f"{GH}/obs-overlay",
     {"light": "obs-overlay", "dark": "obs-overlay"},
     {"uk": "Анімована плашка для стриму та онлайн-конструктор до неї.",
      "ru": "Анимированная плашка для стрима и онлайн-конструктор к ней.",
      "en": "Animated badge for your stream, with an online editor."}),
    ("edgedeck", "EdgeDeck", "Go, Caddy, Docker", f"{GH}/edgedeck", None,
     {"uk": "Панель доменів для свого сервера. Сертифікати випускає сама.",
      "ru": "Панель доменов для своего сервера. Сертификаты выпускает сама.",
      "en": "Domain panel for your own server. Issues certificates by itself."}),
    ("rozetka-studio", "Rozetka Studio", "Python, Codex", f"{GH}/rozetka-studio", None,
     {"uk": "Перетворює пост із Telegram на картку товару для Rozetka.",
      "ru": "Превращает пост из Telegram в карточку товара для Rozetka.",
      "en": "Turns a Telegram post into a product listing for Rozetka."}),
    ("moonlight-mic", "Moonlight Mic", "C++, Qt", f"{GH}/moonlight-qt/tree/feat/mic", None,
     {"uk": "Мій форк Moonlight передає мікрофон на ігровий ПК із Vibepollo.",
      "ru": "Мой форк Moonlight передаёт микрофон на игровой ПК с Vibepollo.",
      "en": "My Moonlight fork sends your mic to a gaming PC with Vibepollo."}),
    ("zapret", "Zapret Manager", "C#, WPF", f"{GH}/zapret-by-grubeer", None,
     {"uk": "Керує рушієм zapret у Windows і відкочує невдалі оновлення.",
      "ru": "Управляет движком zapret в Windows и откатывает неудачные обновления.",
      "en": "Runs the zapret engine on Windows and rolls back bad updates."}),
]


def data_uri(name):
    return "data:image/webp;base64," + base64.b64encode((IMG / f"{name}.webp").read_bytes()).decode()


def picture(name, x, y, w, h, clip):
    return (f'<image href="{data_uri(name)}" x="{x}" y="{y}" width="{w}" height="{h}" '
            f'preserveAspectRatio="xMidYMid slice" clip-path="url(#{clip})"/>')


def button(x, y, label, fill, ink, size=18):
    w = width(label, "bold", size) + 44
    return (f'<rect x="{x}" y="{y}" width="{w:.0f}" height="48" rx="12" fill="{fill}"/>'
            + text(x + 22, y + 24 + size * 0.35, label, "bold", size, ink))


def hero():
    # The face slides up once; it stays put for people who asked for less motion.
    style = ("<style>@media (prefers-reduced-motion:no-preference){.f{animation:u .7s cubic-bezier(.2,.8,.2,1) both}}"
             "@keyframes u{from{transform:translateY(45%)}}</style>")
    for name, w, h, face, title, tx, ty, about_w in (
        ("hero", 816, 372, (486, 64, 308), 76, 40, 112, 430),
        ("hero-mobile", 400, 560, (76, 312, 248), 54, 28, 78, 344),
    ):
        fx, fy, fs = face
        common = (style + f'<clipPath id="c"><rect width="{w}" height="{h}" rx="20"/></clipPath>'
                  f'<g clip-path="url(#c)"><rect width="{w}" height="{h}" fill="{YELLOW}"/>'
                  f'<image class="f" href="{data_uri("face")}" x="{fx}" y="{fy}" width="{fs}" height="{fs}"/></g>')
        big, small = (21, 19) if w > 500 else (19, 18)

        def body(lang):
            y = ty + title * 1.08
            return (text(tx, ty, NAME[lang][0], "display", title, INK)
                    + text(tx, y, NAME[lang][1], "display", title, INK)
                    + text(tx, y + 48, ROLE[lang], "bold", big, INK)
                    + paragraph(tx, y + 80, ABOUT[lang], "body", small, INK, about_w, 4))

        write(ASSETS, name, w, h, common, body)


def shop():
    bg, orange, white = "#111012", "#ff6a13", "#f6f2ee"
    for name, w, h, img, tx, ty, tw in (
        ("chisetup", 816, 320, (376, 0, 440, 320), 36, 72, 316),
        ("chisetup-mobile", 400, 470, (0, 0, 400, 190), 26, 238, 348),
    ):
        x, y, iw, ih = img
        common = (f'<clipPath id="c"><rect width="{w}" height="{h}" rx="16"/></clipPath>'
                  f'<rect width="{w}" height="{h}" rx="16" fill="{bg}"/>'
                  + picture("chisetup", x, y, iw, ih, "c")
                  + f'<rect x="1.5" y="1.5" width="{w - 3}" height="{h - 3}" rx="14.5" fill="none" stroke="{orange}" stroke-width="3"/>'
                  + text(tx, ty, "ChiSetup", "display", 34, white))
        write(ASSETS, name, w, h, common, lambda lang: (
            paragraph(tx, ty + 38, SHOP[lang], "body", 18, "#d8d0c9", tw, 4)
            + text(tx, ty + 146, "Java, Spring Boot, Next.js", "body", 15, "#a69c94")
            + button(tx, ty + 166, SHOP_CTA[lang], orange, "#140a02")))


def cards():
    w = 400
    for slug, title, tech, _, pics, texts in CARDS:
        top = 206 if pics else 0
        h = top + 178
        for theme, t in THEMES.items():
            common = frame(w, h, theme)
            if pics:
                common += (f'<clipPath id="c"><path d="M3.5 {top}V18A14.5 14.5 0 0 1 18 3.5H376A14.5 14.5 0 0 1 390.5 18V{top}Z"/></clipPath>'
                           + picture(pics[theme], 3, 3, 388, top - 3, "c")
                           + f'<path d="M2 {top}H392" stroke="{t["line"]}" stroke-width="3"/>')
            common += (text(24, top + 46, title, "display", 23, t["ink"])
                       + text(24, top + 146, tech, "body", 15, t["muted"]))
            write(ASSETS, f"{slug}-{theme}", w, h, common,
                  lambda lang: paragraph(24, top + 78, texts[lang], "body", 17, t["ink"], 348, 2))


def contacts():
    w = 230
    for name, label in (("mail", lambda lang: MAIL_CTA[lang]), ("site", lambda lang: SITE)):
        write(ASSETS, name, w, 52, f'<rect width="{w}" height="52" rx="14" fill="{YELLOW}"/>',
              lambda lang: text(w / 2, 33, label(lang), "bold", 19, INK, "middle"))


HALF = ' width="400"'  # two cards per row on desktop, one on a phone


# --- READMEs ---------------------------------------------------------------

def themed(base, name, alt, extra=""):
    return (f'<picture><source media="(prefers-color-scheme: dark)" srcset="{base}/{name}-dark.svg">'
            f'<img src="{base}/{name}-light.svg" alt="{alt}"{extra}></picture>')


def responsive(base, name, alt):
    return (f'<picture><source media="(max-width: 600px)" srcset="{base}/{name}-mobile.svg">'
            f'<img src="{base}/{name}.svg" alt="{alt}"></picture>')


def readme(lang=None):
    """lang=None is the main page, where the browser picks the language."""
    words = lang or "en"
    sub = f"/{lang}" if lang else ""
    a, s = f"assets{sub}", f"{RAW_STATS}{sub}"
    names = {"en": "English", "uk": "Українська", "ru": "Русский"}
    switch = " · ".join(f"<b>{n}</b>" if l == lang else f'<a href="{GH}/vladbogun1/blob/main/README.{l}.md">{n}</a>'
                        for l, n in names.items())
    grid = " ".join(
        f'<a href="{link}">{themed(a, slug, f"{title}: {texts[words]}", HALF)}</a>'
        for slug, title, _, link, _, texts in CARDS)
    stats = {"en": ("Contributions over the last year", "Languages in my public repositories"),
             "uk": ("Активність за останній рік", "Мови в моїх публічних репозиторіях"),
             "ru": ("Активность за последний год", "Языки в моих публичных репозиториях")}[words]
    snake = {"en": "Snake eating my contribution graph", "uk": "Змійка їсть мій графік активності",
             "ru": "Змейка ест мой график активности"}[words]
    body = f"""<!-- Generated by tools/build.py. Edit the texts there, not here. -->
<div align="center">

{responsive(a, "hero", f"{' '.join(NAME[words])}. {ROLE[words]}. {ABOUT[words]}")}

<sub>{switch}</sub>

<a href="https://chisetup.com.ua">{responsive(a, "chisetup", f"ChiSetup: {SHOP[words]}")}</a>

{grid}

{themed(s, "activity", stats[0], HALF)} {themed(s, "languages", stats[1], HALF)}

{themed(RAW_STATS, "snake", snake)}

<a href="https://{SITE}"><img src="{a}/site.svg" alt="{SITE}"></a> <a href="mailto:{EMAIL}"><img src="{a}/mail.svg" alt="{MAIL_CTA[words]}"></a>

</div>
"""
    (ROOT / (f"README.{lang}.md" if lang else "README.md")).write_text(body, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    hero()
    shop()
    cards()
    contacts()
    for lang in (None, *LANGS):
        readme(lang)
    total = sum(f.stat().st_size for f in ASSETS.rglob("*.svg"))
    print(f"ok, assets {total // 1024} KB")
