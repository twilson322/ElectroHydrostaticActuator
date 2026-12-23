"""Helpers for export_web_data.py: filling the text templates with numbers and writing
the project page's data, its entry in the site registry and README.md."""

import json
import math
import re
import sys
from pathlib import Path

import numpy as np


def rounded(values, digits):
    return [None if not math.isfinite(v) else round(float(v), digits) for v in np.ravel(values)]


def require(condition, message):
    if not condition:
        sys.exit(message)


def test_summary():
    lines = [
        line
        for name in ("engine",)
        for line in Path(f"results/tests_{name}.txt").read_text().splitlines()
        if re.search(r"\b(PASS|FAIL)\b", line)
    ]
    failed = [line for line in lines if "FAIL" in line]
    require(not failed, "tests failed, fix them before exporting:\n" + "\n".join(failed))
    seconds = sum(
        float(m.group(1)) for line in lines for m in [re.search(r"\(([\d.]+) s\)", line)] if m
    )
    return {"testCount": str(len(lines)), "testSeconds": f"{10 * math.ceil(seconds / 10):.0f}"}


def fill(value, numbers):
    if isinstance(value, str):
        missing = set(re.findall(r"{(\w+)}", value)) - numbers.keys()
        require(
            not missing,
            f"template uses numbers the exporter does not compute: {', '.join(sorted(missing))}",
        )
        return value.format(**numbers)
    if isinstance(value, list):
        return [fill(v, numbers) for v in value]
    if isinstance(value, dict):
        return {k: fill(v, numbers) for k, v in value.items()}
    return value


def write(slug, site_folder, registry_path, numbers, charts, extra):
    numbers = {**numbers, **test_summary(), "siteUrl": f"https://whoistristanwilson.com/{slug}/"}
    template = json.loads(Path("docs/page.template.json").read_text())
    for result in template["results"]:
        result["chart"] = charts[result["chart"].lstrip("@")]
    content = fill(template, numbers)
    target = Path(site_folder) / "data" / "project.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps({"content": content, **extra}, separators=(",", ":"), ensure_ascii=False) + "\n"
    )

    registry = json.loads(Path(registry_path).read_text())
    entry = next((project for project in registry["projects"] if project["slug"] == slug), None)
    require(entry, f"{slug} is not in {registry_path}; add its entry first")
    entry.update({"summary": content["summary"], "coverAlt": content["coverAlt"], "tools": ["C++"]})
    Path(registry_path).write_text(json.dumps(registry, indent=2, ensure_ascii=False) + "\n")

    Path("README.md").write_text(fill(Path("docs/README.template.md").read_text(), numbers))
    print(f"wrote {target} ({target.stat().st_size // 1024} KB), README.md and the registry entry")
    print(json.dumps(numbers, ensure_ascii=False))
