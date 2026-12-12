"""Durable machine-readable results; blocked coverage is never reported as passing."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path


def functional_coverage(results):
    """Which settings the run demonstrated, and which it only saw accepted.

    A setting can appear under both: proved by one case and left unproven by
    another whose scene could not show it. Neither entry is dropped, so the
    report never implies a setting was demonstrated everywhere it was set.
    """
    proven, unproven = {}, {}
    for item in results:
        effects = (item.get("metrics") or {}).get("effects") or {}
        for setting, detail in effects.get("proven", {}).items():
            proven.setdefault(setting, {}).setdefault(detail, []).append(item["name"])
        for setting, reason in effects.get("unproven", {}).items():
            unproven.setdefault(setting, {}).setdefault(reason, []).append(item["name"])

    def collapse(group):
        return {
            setting: {detail: sorted(names) for detail, names in sorted(entries.items())}
            for setting, entries in sorted(group.items())
        }

    return {"proven": collapse(proven), "unproven": collapse(unproven)}


def write(directory, results, metadata):
    directory = Path(directory)
    failed = sum(item["status"] == "failed" for item in results)
    blocked = sum(item["status"] == "blocked" for item in results)
    report = dict(
        metadata=metadata,
        acceptance="failed" if failed else "partial" if blocked else "passed",
        counts={"passed": len(results) - failed - blocked, "failed": failed, "blocked": blocked},
        functional_coverage=functional_coverage(results),
        cases=results,
    )
    temporary = directory / "report.json.tmp"
    temporary.write_text(json.dumps(report, indent=2) + "\n")
    temporary.replace(directory / "report.json")
    suite = ET.Element(
        "testsuite",
        name="seyond-hardware",
        tests=str(len(results)),
        failures=str(failed),
        skipped=str(blocked),
    )
    for item in results:
        case = ET.SubElement(
            suite,
            "testcase",
            classname="nebula_hil",
            name=item["name"],
            time=str(item.get("duration_s", 0)),
        )
        if item["status"] in ("blocked", "failed"):
            tag = "skipped" if item["status"] == "blocked" else "failure"
            ET.SubElement(case, tag, message=item.get("reason", ""))
        ET.SubElement(case, "system-out").text = json.dumps(item.get("metrics", {}))
    ET.ElementTree(suite).write(directory / "junit.xml", encoding="unicode", xml_declaration=True)
    return report
