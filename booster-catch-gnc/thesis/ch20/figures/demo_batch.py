"""Chapter 20: success rates of the browser demo (web/catch_demo.html) over 200 seeds for a few
conditions, computed by running the page's own JavaScript in headless Chromium (Playwright).
Run: python -m thesis.ch20.figures.demo_batch
"""
from __future__ import annotations

import asyncio
import json
from pathlib import Path

from playwright.async_api import async_playwright

from sim.report import write_macros

ROOT = Path(__file__).resolve().parents[3]
CONDS = {"Calm": dict(wind=0, gust=0, nav=0, fail=-1), "Nominal": dict(wind=6, gust=1.5, nav=0.3, fail=-1),
         "Windy": dict(wind=12, gust=2.5, nav=0.3, fail=-1), "BadNav": dict(wind=6, gust=1.5, nav=3.0, fail=-1),
         "EngTwelve": dict(wind=6, gust=1.5, nav=0.3, fail=12), "EngTwentyTwo": dict(wind=6, gust=1.5, nav=0.3, fail=22)}


async def run():
    html = (ROOT / "web/catch_demo.html").read_text()
    async with async_playwright() as p:
        b = await p.chromium.launch()
        pg = await b.new_page()
        await pg.route("**/*", lambda r: r.abort() if r.request.url.startswith("http") else r.continue_())
        await pg.set_content("<!doctype html><html><head><meta charset=utf-8></head><body>" + html + "</body></html>")
        out = {}
        for k, c in CONDS.items():
            out[k] = await pg.evaluate("(c)=>{let ok=0;for(let s=0;s<200;s++){if(window.catchDemoFly({...c,seed:s}).ok)ok++;}return ok/2;}", c)
        await b.close()
    return out


def main():
    N = {f"demo{k}": v for k, v in asyncio.run(run()).items()}
    write_macros(20, "Nrd", N, [(k, k, 1, 1) for k in N], stem="ch20_demo_numbers")
    print(json.dumps(N, indent=1))


if __name__ == "__main__":
    main()
