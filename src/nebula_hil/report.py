"""Durable machine-readable results; blocked coverage is never reported as passing."""

import json
import xml.etree.ElementTree as ET
from pathlib import Path


def write(directory, results, metadata):
    directory = Path(directory)
    failed = sum(item["status"] == "failed" for item in results)
    blocked = sum(item["status"] == "blocked" for item in results)
    report = dict(
        metadata=metadata,
        acceptance="failed" if failed else "partial" if blocked else "passed",
        counts={"passed": len(results) - failed - blocked, "failed": failed, "blocked": blocked},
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
