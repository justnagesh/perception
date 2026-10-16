"""Render MISRA-aligned analysis logs as a Markdown summary for $GITHUB_STEP_SUMMARY.

Each log holds `file:line:col: severity: message [check]` diagnostics, as
printed by GCC/Clang, clang-tidy and cppcheck (with a matching --template).

    python misra_summary.py "Compiler=build.log" "clang-tidy=tidy.log" "cppcheck=cppcheck.log"
"""

import re
import sys
from collections import Counter
from pathlib import Path

DIAG = re.compile(
    r"^(?P<file>[^:\s][^:]*):(?P<line>\d+):(?:(?P<col>\d+):)?\s*"
    r"(?P<sev>error|warning|style|performance|portability):\s*(?P<msg>.*?)\s*\[(?P<check>[^\]]+)\]\s*$"
)
REPO_PREFIX = re.compile(r"^.*?/(?=cpp/)")


def parse(path: Path) -> list[dict] | None:
    if not path.exists():
        return None
    seen, out = set(), []
    for raw in path.read_text(errors="replace").splitlines():
        m = DIAG.match(raw.strip())
        if not m:
            continue
        d = m.groupdict()
        d["file"] = REPO_PREFIX.sub("", d["file"])
        d["check"] = d["check"].replace(",-warnings-as-errors", "").replace("-Werror,", "")
        d["check"] = d["check"].replace("-Werror=", "-W")
        key = (d["file"], d["line"], d["check"])
        if key not in seen:  # the same header finding repeats once per translation unit
            seen.add(key)
            out.append(d)
    return out


def main() -> None:
    rows, details, total, missing = [], [], 0, []
    for arg in sys.argv[1:]:
        tool, _, log = arg.partition("=")
        findings = parse(Path(log))
        if findings is None:
            missing.append(tool)
            rows.append(f"| {tool} | ⚠️ no log |")
            continue
        total += len(findings)
        rows.append(f"| {tool} | {'✅' if not findings else '❌'} {len(findings)} |")
        if not findings:
            continue
        by_check = Counter(f["check"] for f in findings)
        lines = []
        for f in sorted(findings, key=lambda f: (f["file"], int(f["line"]))):
            msg = f["msg"].replace("|", "\\|")
            lines.append(f"| `{f['file']}:{f['line']}` | `{f['check']}` | {msg} |")
        checks = ", ".join(f"`{c}` ×{n}" for c, n in by_check.most_common())
        details.append(
            f"<details><summary>{tool}: {checks}</summary>\n\n"
            "| Location | Check | Message |\n|---|---|---|\n" + "\n".join(lines) + "\n</details>\n"
        )

    ok = total == 0 and not missing
    print(f"### {'✅' if ok else '❌'} C++ MISRA-aligned analysis: {total} finding(s)\n")
    print("Scope: `cpp/core`, `cpp/gazebo`. MISRA-aligned subset via open-source tools, "
          "not a certified MISRA C++ compliance report.\n")
    print("| Tool | Findings |\n|---|---|")
    print("\n".join(rows) + "\n")
    print("\n".join(details))


if __name__ == "__main__":
    main()
