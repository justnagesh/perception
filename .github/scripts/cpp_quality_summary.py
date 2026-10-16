"""Summarise C++ static-analysis logs as Markdown for $GITHUB_STEP_SUMMARY.

    python cpp_quality_summary.py --clang-tidy tidy.log --cppcheck cppcheck.log \
        --warnings build.log [--fail-on clang-tidy]

Reads compiler / clang-tidy diagnostics (`file:line:col: warning: msg [check]`)
and cppcheck output (`file:line:severity:id:message`), groups them by MISRA
topic and prints a report. Exits 1 when a tool named in --fail-on has findings.

The MISRA topic is a guide to which part of MISRA C++:2023 a finding relates
to; these open-source checks do not prove MISRA compliance.
"""

import argparse
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

GCC_RE = re.compile(r"^(?P<file>[^:\s]+):(?P<line>\d+):\d+: (?P<sev>warning|error): (?P<msg>.*?) \[(?P<check>[^\]]+)\]$")
CPPCHECK_RE = re.compile(r"^(?P<file>[^:]+):(?P<line>\d+):(?P<sev>[a-z]+):(?P<check>[^:]+):(?P<msg>.*)$")

# Check-name prefixes or substrings -> MISRA C++:2023 topic.
TOPICS = [
    ("braces-around-statements", "Control flow: compound statements"),
    ("multiway-paths-covered", "Control flow: switch"),
    ("switch-missing-default", "Control flow: switch"),
    ("switch", "Control flow: switch"),
    ("goto", "Control flow: goto"),
    ("recursion", "Control flow: recursion"),
    ("implicit-bool", "Conversions: to bool"),
    ("narrowing", "Conversions: numeric"),
    ("sign-conversion", "Conversions: numeric"),
    ("Wconversion", "Conversions: numeric"),
    ("double-promotion", "Conversions: numeric"),
    ("float-conversion", "Conversions: numeric"),
    ("integer-division", "Conversions: numeric"),
    ("widening-cast", "Conversions: numeric"),
    ("signed-bitwise", "Conversions: numeric"),
    ("literal-suffix", "Literals"),
    ("init-variables", "Initialisation"),
    ("member-init", "Initialisation"),
    ("uninit", "Initialisation"),
    ("isolate-declaration", "Declarations"),
    ("shadow", "Declarations"),
    ("cstyle-cast", "Casts"),
    ("old-style-cast", "Casts"),
    ("const-cast", "Casts"),
    ("cast-qual", "Casts"),
    ("reinterpret-cast", "Casts"),
    ("union", "Casts"),
    ("vararg", "Language subset"),
    ("slicing", "Classes"),
    ("special-member-functions", "Classes"),
    ("explicit-conversions", "Classes"),
    ("use-override", "Classes"),
    ("virtual-class-destructor", "Classes"),
    ("err33", "Unchecked results"),
    ("unused-return-value", "Unchecked results"),
    ("unused", "Unused or dead code"),
    ("deadcode", "Unused or dead code"),
    ("redundant", "Unused or dead code"),
    ("no-malloc", "Language subset"),
    ("c-arrays", "Language subset"),
    ("nullptr", "Language subset"),
    ("deprecated-headers", "Language subset"),
    ("cert-dcl50", "Language subset"),
    ("cert-msc50", "Language subset"),
    ("assembler", "Language subset"),
    ("err58", "Exceptions"),
    ("exception", "Exceptions"),
    ("use-after-move", "Object lifetime"),
    ("dangling", "Object lifetime"),
    ("self-assignment", "Object lifetime"),
    ("memory-manipulation", "Object lifetime"),
    ("clang-analyzer", "Undefined behaviour (path analysis)"),
    ("float-equal", "Floating point"),
]


def topic(check: str) -> str:
    for key, name in TOPICS:
        if key in check:
            return name
    return "Other code quality"


def parse(path: str | None, regex: re.Pattern, tool: str, root: str) -> list[dict]:
    if not path or not Path(path).exists():
        return []
    seen, findings = set(), []
    for line in Path(path).read_text(errors="replace").splitlines():
        m = regex.match(line.strip())
        if not m:
            continue
        f = m.groupdict()
        f["check"] = f["check"].replace(",-warnings-as-errors", "")
        if f["check"] in ("checkersReport", "missingIncludeSystem", "missingInclude", "unmatchedSuppression"):
            continue
        f["file"] = f["file"].split(root, 1)[-1] if root in f["file"] else f["file"]
        if "/_deps/" in f["file"] or f["file"].startswith("/usr/"):
            continue
        key = (f["file"], f["line"], f["check"])
        if key in seen:  # headers are reported once per including file
            continue
        seen.add(key)
        f["tool"] = tool
        f["topic"] = topic(f["check"])
        findings.append(f)
    return findings


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--clang-tidy")
    ap.add_argument("--cppcheck")
    ap.add_argument("--warnings")
    ap.add_argument("--root", default="cpp/", help="path prefix to show file paths from")
    ap.add_argument("--fail-on", nargs="*", default=[], choices=["clang-tidy", "cppcheck", "compiler"])
    args = ap.parse_args()

    findings = (
        parse(args.clang_tidy, GCC_RE, "clang-tidy", args.root)
        + parse(args.cppcheck, CPPCHECK_RE, "cppcheck", args.root)
        + parse(args.warnings, GCC_RE, "compiler", args.root)
    )
    per_tool = Counter(f["tool"] for f in findings)
    failing = [t for t in args.fail_on if per_tool[t]]
    missing = [name for name, p in (("clang-tidy", args.clang_tidy), ("cppcheck", args.cppcheck),
                                    ("compiler", args.warnings)) if p and not Path(p).exists()]

    mark = "❌" if failing or missing else ("⚠️" if findings else "✅")
    print(f"### {mark} C++ static analysis (MISRA C++:2023-aligned): {len(findings)} findings\n")
    print("| Tool | Findings | Gate |\n|---|---|---|")
    for tool in ("clang-tidy", "cppcheck", "compiler"):
        gate = "fails CI" if tool in args.fail_on else "report only"
        print(f"| {tool} | {per_tool[tool]} | {gate} |")
    if missing:
        print(f"\nMissing log for: {', '.join(missing)} (the tool did not run).")

    if findings:
        by_topic = defaultdict(Counter)
        for f in findings:
            by_topic[f["topic"]][f["check"]] += 1
        print("\n| MISRA topic | Findings | Checks |\n|---|---|---|")
        for name, checks in sorted(by_topic.items(), key=lambda kv: -sum(kv[1].values())):
            listed = ", ".join(f"`{c}` ({n})" for c, n in checks.most_common())
            print(f"| {name} | {sum(checks.values())} | {listed} |")

        print("\n<details><summary>All findings</summary>\n")
        print("| File | Line | Tool | Check | Message |\n|---|---|---|---|---|")
        for f in sorted(findings, key=lambda f: (f["file"], int(f["line"]))):
            msg = f["msg"].replace("|", "\\|")
            print(f"| `{f['file']}` | {f['line']} | {f['tool']} | `{f['check']}` | {msg} |")
        print("\n</details>")

    print("\nOpen-source checks approximate MISRA C++:2023; a compliance claim needs a "
          "licensed MISRA checker. Mark a justified deviation in place with "
          "`// NOLINT(<check>): <reason>`.")
    sys.exit(1 if failing or missing else 0)


if __name__ == "__main__":
    main()
