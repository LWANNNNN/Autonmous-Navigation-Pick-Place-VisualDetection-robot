#!/usr/bin/env python3
"""Collect ROS2 discovery information; never issue robot control commands."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import subprocess


COMMANDS = (
    ("nodes", ("ros2", "node", "list")),
    ("topics", ("ros2", "topic", "list", "-t")),
    ("actions", ("ros2", "action", "list", "-t")),
    ("services", ("ros2", "service", "list", "-t")),
    ("packages", ("ros2", "pkg", "list")),
    ("arm_description", ("ros2", "pkg", "prefix", "interbotix_xsarm_descriptions")),
    ("arm_control", ("ros2", "pkg", "prefix", "interbotix_xsarm_control")),
    ("group_message", ("ros2", "interface", "show", "interbotix_xs_msgs/msg/JointGroupCommand")),
    ("single_message", ("ros2", "interface", "show", "interbotix_xs_msgs/msg/JointSingleCommand")),
)
ENV_NAMES = ("ROS_DISTRO", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION")


def as_text(value):
    if isinstance(value, bytes):
        return value.decode("utf-8", errors="replace")
    return value or ""


def query(command, timeout):
    result = {"command": list(command)}
    try:
        completed = subprocess.run(
            command, capture_output=True, text=True, encoding="utf-8",
            errors="replace", timeout=timeout, check=False, shell=False,
            stdin=subprocess.DEVNULL,
        )
        result.update(
            status="ok" if completed.returncode == 0 else "error",
            returncode=completed.returncode,
            stdout=completed.stdout, stderr=completed.stderr,
        )
    except subprocess.TimeoutExpired as exc:
        result.update(status="timeout", stdout=as_text(exc.stdout), stderr=as_text(exc.stderr))
    except OSError as exc:
        result.update(status="unavailable", stdout="", stderr=str(exc))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan", action="store_true", help="Print commands without running them")
    parser.add_argument("--output", type=Path, help="New JSON file; existing files are never overwritten")
    parser.add_argument("--timeout", type=int, default=10, help="Seconds per command (1-30)")
    args = parser.parse_args()
    if not 1 <= args.timeout <= 30:
        parser.error("--timeout must be between 1 and 30 seconds")
    if args.plan:
        for name, command in COMMANDS:
            print(f"{name}: {' '.join(command)}")
        return 0
    if args.output is None:
        parser.error("--output is required unless --plan is used")
    try:
        report_file = args.output.open("x", encoding="utf-8")
    except OSError as exc:
        parser.error(f"Cannot create report: {exc}")

    with report_file:
        report = {
            "schema_version": 1,
            "started_at_utc": datetime.now(timezone.utc).isoformat(),
            "platform": platform.platform(),
            "environment": {name: os.environ.get(name) for name in ENV_NAMES},
            "timeout_seconds": args.timeout,
            "scope": "Environment and ROS2 discovery only; no hardware validation",
            "results": {},
        }
        os_release = Path("/etc/os-release")
        if platform.system() == "Linux" and os_release.is_file():
            report["os_release"] = os_release.read_text(encoding="utf-8", errors="replace")
        for name, command in COMMANDS:
            report["results"][name] = query(command, args.timeout)
            print(f"{name}: {report['results'][name]['status']}", flush=True)
            report_file.seek(0)
            json.dump(report, report_file, ensure_ascii=False, indent=2)
            report_file.truncate()
            report_file.flush()
        report["finished_at_utc"] = datetime.now(timezone.utc).isoformat()
        report_file.seek(0)
        json.dump(report, report_file, ensure_ascii=False, indent=2)
        report_file.truncate()
    print(f"Report saved: {args.output}")
    return 0 if all(item["status"] == "ok" for item in report["results"].values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
