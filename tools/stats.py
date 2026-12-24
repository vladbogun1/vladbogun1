"""Draws the live cards (activity, languages) into dist/. Run by the workflow.

    GITHUB_TOKEN=... python tools/stats.py dist
"""
import json
import os
import sys
import urllib.request
from collections import Counter

from svgkit import THEMES, YELLOW, frame, text, write

LOGIN = "vladbogun1"
QUERY = """query($login:String!){user(login:$login){
  contributionsCollection{contributionCalendar{totalContributions weeks{contributionDays{contributionCount}}}}
  repositories(first:100,ownerAffiliations:OWNER,isFork:false,privacy:PUBLIC){nodes{
    languages(first:10,orderBy:{field:SIZE,direction:DESC}){edges{size node{name color}}}}}}}"""
W, H = 400, 250
SKIP = {"HTML", "CSS", "Batchfile", "Shell", "Dockerfile", "PowerShell"}  # markup and glue

LANGUAGES = {"uk": "Чим пишу", "ru": "На чём пишу", "en": "What I write in"}


def plural_slavic(n, one, few, many):
    if n % 10 == 1 and n % 100 != 11:
        return one
    if n % 10 in (2, 3, 4) and n % 100 not in (12, 13, 14):
        return few
    return many


def activity_label(lang, n):
    if lang == "uk":
        return plural_slavic(n, "внесок", "внески", "внесків") + " за рік"
    if lang == "ru":
        return plural_slavic(n, "вклад", "вклада", "вкладов") + " за год"
    return "contributions in a year"


def fetch():
    req = urllib.request.Request(
        "https://api.github.com/graphql",
        json.dumps({"query": QUERY, "variables": {"login": LOGIN}}).encode(),
        {"Authorization": f"Bearer {os.environ['GITHUB_TOKEN']}", "Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=30) as r:
        data = json.load(r)
    if data.get("errors"):
        raise SystemExit(data["errors"])
    return data["data"]["user"]


def activity(out, theme, calendar):
    t = THEMES[theme]
    weeks = [sum(d["contributionCount"] for d in w["contributionDays"]) for w in calendar["weeks"]]
    total, peak = calendar["totalContributions"], max(max(weeks), 1)
    step = 348 / len(weeks)
    bars = "".join(
        f'<rect x="{23 + i * step:.1f}" y="{218 - h:.1f}" width="{step - 1.6:.1f}" height="{h:.1f}" rx="1.5" '
        f'fill="{YELLOW if n else t["empty"]}" stroke="{t["line"] if theme == "light" and n else "none"}" stroke-width=".8"/>'
        for i, n in enumerate(weeks) for h in [max(3, 96 * n / peak)])
    common = frame(W, H, theme) + bars + text(24, 60, f"{total:,}".replace(",", " "), "display", 36, t["ink"])
    write(out, f"activity-{theme}", W, H, common,
          lambda lang: text(24, 90, activity_label(lang, total), "body", 17, t["ink"]))


def languages(out, theme, repos):
    t = THEMES[theme]
    size, color = Counter(), {}
    for repo in repos:
        for e in repo["languages"]["edges"]:
            name = e["node"]["name"]
            if name not in SKIP:
                size[name] += e["size"]
                color[name] = e["node"]["color"] or t["muted"]
    top, total = size.most_common(6), sum(size.values())
    common, x = frame(W, H, theme) + '<clipPath id="b"><rect x="24" y="66" width="348" height="20" rx="6"/></clipPath><g clip-path="url(#b)">', 24
    shown = sum(n for _, n in top)
    for name, n in top:
        w = 348 * n / shown
        common += f'<rect x="{x:.1f}" y="66" width="{w + .5:.1f}" height="20" fill="{color[name]}"/>'
        x += w
    common += "</g>"
    for i, (name, n) in enumerate(top):
        cx, cy = 24 + i % 2 * 180, 122 + i // 2 * 38
        pct = 100 * n / total
        common += (f'<circle cx="{cx + 6}" cy="{cy - 5}" r="6" fill="{color[name]}"/>'
                   + text(cx + 20, cy, name, "bold", 16, t["ink"])
                   + text(cx + 160, cy, f"{pct:.0f}%" if pct >= 1 else "<1%", "body", 15, t["muted"], "end"))
    write(out, f"languages-{theme}", W, H, common,
          lambda lang: text(24, 46, LANGUAGES[lang], "display", 21, t["ink"]))


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "dist"
    user = fetch()
    for theme in THEMES:
        activity(out, theme, user["contributionsCollection"]["contributionCalendar"])
        languages(out, theme, user["repositories"]["nodes"])
    print("ok")
