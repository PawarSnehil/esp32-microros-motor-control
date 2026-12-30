"""Render the sampled response and check the timing of the watchdog."""

import csv
from pathlib import Path
from statistics import mean

root = Path(__file__).parent
with (root / "telemetry.csv").open() as data:
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(data)]
errors = [r["error_rpm"] for r in rows if 1100 < r["elapsed_ms"] < 1800]
stop = next(r for r in rows if not r["connected"] and r["elapsed_ms"] > 1800)
last = max(r["elapsed_ms"] for r in rows if 200 <= r["elapsed_ms"] < 1800)
assert 1000 <= stop["elapsed_ms"] - last < 1000 + stop["cycle_ms"]
assert mean(map(abs, errors)) < 1
print(
    f"Mean signed error {mean(errors):.3f} RPM, mean absolute error {mean(map(abs, errors)):.3f} RPM"
)


def trace(field):
    return " ".join(
        f"{56 + r['elapsed_ms'] * 0.25:.2f},{246 - r[field] * 2.6:.2f}" for r in rows
    )


svg = f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 310" fill="#e9f6f7" font-family="Arial,sans-serif" font-size="16">
<rect width="960" height="310" fill="#102533"/>
<text x="55" y="38" font-size="21" font-weight="bold">Motor response</text>
<text x="621" y="38" fill="#6be3c2">Encoder estimate</text>
<text x="792" y="38" fill="#ffc76e">Target RPM</text>
<path d="M56 90H906 M56 168H906 M56 246H906" stroke="#39505c"/>
<text x="22" y="96">60</text><text x="22" y="174">30</text><text x="30" y="251">0</text>
<polyline fill="none" stroke="#6be3c2" stroke-width="3" points="{trace("estimated_rpm")}"/>
<polyline fill="none" stroke="#ffc76e" stroke-width="2" stroke-dasharray="6 5" points="{trace("target_rpm")}"/>
<path d="M506 103V246" stroke="#afc3ca" stroke-dasharray="3 3"/>
<text x="515" y="133">Updates stop</text><text x="765" y="130">Timeout</text>
<text x="54" y="281">0 s</text><text x="486" y="281">1.8 s</text>
<text x="728" y="281">2.79 s</text><text x="870" y="281">3.4 s</text></svg>"""
(root / "response.svg").write_text(svg + "\n", encoding="utf8")
