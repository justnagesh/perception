"""Render a JUnit XML report as a Markdown summary for $GITHUB_STEP_SUMMARY.

    python junit_summary.py "<title>" report.xml [report.xml ...]
"""

import sys
import xml.etree.ElementTree as ET


def main() -> None:
    title, paths = sys.argv[1], sys.argv[2:]
    rows, failures = [], []
    totals = {"tests": 0, "failures": 0, "errors": 0, "skipped": 0, "time": 0.0}

    for path in paths:
        try:
            root = ET.parse(path).getroot()
        except (OSError, ET.ParseError) as e:
            print(f"### {title}\n\nNo test report ({e}).")
            return
        for suite in root.iter("testsuite"):
            for key in totals:
                totals[key] += float(suite.get(key, 0))
            for case in suite.iter("testcase"):
                name = f"{case.get('classname')}::{case.get('name')}"
                problem = case.find("failure")
                if problem is None:
                    problem = case.find("error")
                if problem is not None:
                    status = "❌"
                    failures.append((name, problem.get("message", "")))
                elif case.find("skipped") is not None:
                    status = "⏭️"
                else:
                    status = "✅"
                rows.append(f"| {status} | `{name}` | {float(case.get('time', 0)):.3f}s |")

    failed = int(totals["failures"] + totals["errors"])
    passed = int(totals["tests"]) - failed - int(totals["skipped"])
    print(f"### {'✅' if not failed else '❌'} {title}: {passed} passed, {failed} failed, "
          f"{int(totals['skipped'])} skipped in {totals['time']:.2f}s\n")
    for name, message in failures:
        print(f"- **{name}**: {message.splitlines()[0] if message else 'failed'}")
    print("\n<details><summary>All tests</summary>\n")
    print("| | Test | Time |\n|---|---|---|")
    print("\n".join(rows))
    print("\n</details>")


if __name__ == "__main__":
    main()
