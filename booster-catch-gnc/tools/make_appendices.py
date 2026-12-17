"""Generate Appendix E (figure -> source script table), Appendix G rows (chapter scripts and demos)
and Appendix H (merged claims ledgers) from the repository. Run after all chapters are written:
    python tools/make_appendices.py
Outputs: thesis/appendices/appE_rows.tex, appG_rows.tex, appH_body.tex
"""
from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TH = ROOT / "thesis"


UNI = {"ç": "\\c{c}", "ı": "{\\i}", "ş": "\\c{s}", "à": "\\`a", "×": "$\\times$", "°": "$^\\circ$", "Å": "\\AA{}",
       "ö": "\\\"o", "≈": "$\\approx$", "ω": "$\\omega$", "ζ": "$\\zeta$", "²": "$^2$", "α": "$\\alpha$", "≤": "$\\le$",
       "√": "$\\surd$", "±": "$\\pm$", "τ": "$\\tau$", "σ": "$\\sigma$", "−": "$-$", "³": "$^3$", "ṁ": "$\\dot m$",
       "∝": "$\\propto$", "Δ": "$\\Delta$", "≥": "$\\ge$", "μ": "$\\mu$", "–": "--", "—": "---", "’": "'", "“": "``", "”": "''"}


def tex_escape(s: str) -> str:
    s = s.replace("\\", "\\textbackslash{}")
    for a, b in (("&", "\\&"), ("%", "\\%"), ("$", "\\$"), ("#", "\\#"), ("_", "\\_"), ("{", "\\{"), ("}", "\\}"),
                 ("~", "\\textasciitilde{}"), ("^", "\\textasciicircum{}")):
        s = s.replace(a, b)
    s = s.replace("\\textbackslash\\{\\}", "\\textbackslash{}")
    for a, b in UNI.items():
        s = s.replace(a, b)
    return s


def figures():
    rows = []
    for ch in sorted(TH.glob("ch[0-9][0-9]")):
        scripts = sorted((ch / "figures").glob("*.py")) if (ch / "figures").exists() else []
        texts = {p: p.read_text() for p in scripts}
        for tex in sorted(ch.glob("*.tex")):
            src = tex.read_text()
            for m in re.finditer(r"\\begin\{figure\}(.*?)\\end\{figure\}", src, re.S):
                body = m.group(1)
                lab = re.search(r"\\label\{(fig:[^}]+)\}", body)
                if not lab:
                    continue
                g = re.search(r"\\includegraphics(?:\[[^]]*\])?\{([^}]+)\}", body)
                t = re.search(r"\\input\{([^}]*tikz[^}]*)\}", body)
                if g:
                    name = g.group(1)
                    if not list(TH.glob(f"ch*/figures/out/{name}.*")):
                        continue                      # figure not produced yet (chapter still running)
                    who = [p for p, s in texts.items() if f'"{name}"' in s or f"'{name}'" in s or name in s]
                    srcs = ", ".join(f"\\texttt{{{tex_escape(str(p.relative_to(ROOT)))}}}" for p in who) or "see chapter script"
                else:
                    srcs = f"TikZ: \\texttt{{{tex_escape(t.group(1))}.tex}}" if t else "--"
                rows.append(f"\\ref{{{lab.group(1)}}} & {srcs} \\\\")
    (TH / "appendices/appE_rows.tex").write_text("\n".join(rows) + "\n")
    return len(rows)


def scripts():
    rows = []
    for ch in sorted(TH.glob("ch[0-9][0-9]")):
        n = int(ch.name[2:])
        lab = "ch:physics" if n == 2 else f"ch:{n:02d}"
        for p in sorted((ch / "figures").glob("*.py")) if (ch / "figures").exists() else []:
            if p.name == "__init__.py":
                continue
            raw = p.read_text().split('"""')[1] if '"""' in p.read_text() else ""
            raw = " ".join(l.strip() for l in raw.strip().splitlines() if not l.strip().startswith("Run:"))
            raw = re.sub(r"^Chapter \d+[,:.]?\s*", "", raw)
            doc = re.split(r"(?<=[a-z0-9)])\.\s", raw + " ")[0].strip().rstrip(".")
            doc = re.sub(r"^\(?\d\)\s*", "", doc)
            doc = doc[0].upper() + doc[1:] if doc else doc
            if len(doc) > 160:
                doc = doc[:157].rsplit(" ", 1)[0] + "..."
            rows.append(f"\\ref{{{lab}}} & \\texttt{{{tex_escape(str(p.relative_to(ROOT)))}}} & {tex_escape(doc)} \\\\")
    extra = [("ch:20", "web/catch_demo.html", "Interactive catch demo in a web browser (also published as a web page)"),
             ("ch:20", "cpp/bench.cpp", "C++ guidance core: equivalence test and timing"),
             ("ch:16", "simulator/flight.py", "Closed-loop 6-DoF landing simulator"),
             ("ch:18", "thesis/ch18/tune.py", "Guidance tuning on the tuning seeds"),
             ("ch:19", "thesis/ch19/campaign.py", "Pre-registered test campaign")]
    for lab, f, d in extra:
        if (ROOT / f).exists():
            rows.append(f"\\ref{{{lab}}} & \\texttt{{{tex_escape(f)}}} & {d} \\\\")
    (TH / "appendices/appG_rows.tex").write_text("\n".join(rows) + "\n")
    return len(rows)


def ledgers():
    out = []
    for f in sorted((ROOT / "docs").glob("ch*_claims_ledger.md")):
        lines = f.read_text().splitlines()
        title = lines[0].lstrip("# ").replace("Claims ledger: ", "")
        out.append(f"\\section*{{{tex_escape(title)}}}\n\\addcontentsline{{toc}}{{section}}{{{tex_escape(title)}}}")
        out.append("{\\scriptsize\n\\begin{longtable}{@{}p{8.6cm}p{1.1cm}p{4.6cm}@{}}\n\\toprule Claim & Label & Source \\\\ \\midrule\\endhead")
        order_src = False
        for i, ln in enumerate(lines):
            if ln.startswith("|") and ln.strip("| ").lower().startswith("source"):
                order_src = True
            elif ln.startswith("| Claim") or (ln.startswith("|") and ln.strip("| ").lower().startswith(("assumption", "chapter"))):
                order_src = False
            if not ln.startswith("|") or set(ln.replace("|", "").strip()) <= set("-: ") or ln.startswith("| Claim"):
                continue
            cells = [c.strip() for c in ln.strip().strip("|").split("|")]
            if len(cells) < 3:
                continue
            cells = [tex_escape(c.replace("**", "")) for c in cells[:3]]
            if order_src:
                cells = [cells[1], cells[2], cells[0]]
            nxt = lines[i + 1] if i + 1 < len(lines) else ""
            if nxt.startswith("|") and set(nxt.replace("|", "").strip()) <= set("-: "):
                cells = [f"\\textbf{{{c}}}" for c in cells]          # header of a sub-table
                out.append("\\midrule")
            out.append(" & ".join(cells) + " \\\\")
        out.append("\\bottomrule\n\\end{longtable}}")
    (TH / "appendices/appH_body.tex").write_text("\n".join(out) + "\n")
    return len(out)


def vehicle():
    """Appendix B: the Super Heavy-class vehicle and catch geometry, read from the code (single source of truth)."""
    src = (ROOT / "simulator/config.py").read_text()
    body = src[src.index("class SimConfig"):src.index("# navigation ---")]
    rows = []
    for m in re.finditer(r"^[ \t]+(\w+): [\w\[\]]+ = (.+?)[ \t]+# (.+)$", body, re.M):
        name, val, com = m.groups()
        lab = re.findall(r"\[([PEAM])\]", com)
        com = re.sub(r"\s*\[[PEAM]\]", "", com).strip()
        val = val.replace("_", "")
        if "np.radians(" in val:
            per_s = "rad/s" in com or name.endswith("rate")
            val = val.replace("np.radians(", "").rstrip(")") + (" deg/s" if per_s else " deg")
            com = com.replace("rad/s, ", "").replace("rad/s", "").strip(", ")
        tag = "".join(f"\\tag{l}" for l in lab) or "--"
        rows.append(f"\\texttt{{{tex_escape(name)}}} & {tex_escape(val)} & {tex_escape(com)} & {tag} \\\\")
    import sys
    sys.path.insert(0, str(ROOT))
    from capture.envelope import PARAMS
    rows.append("\\midrule")
    for k, (nom, lo, hi, unit, lab, why) in PARAMS.items():
        rows.append(f"\\texttt{{{tex_escape(k)}}} & {nom:g} {unit} ({lo:g} to {hi:g}) & {tex_escape(why)} & \\tag{lab} \\\\")
    (TH / "appendices/appB_vehicle_rows.tex").write_text("\n".join(rows) + "\n")
    return len(rows)


if __name__ == "__main__":
    print("vehicle rows", vehicle())
    print("figures", figures(), "scripts", scripts(), "ledger blocks", ledgers())
