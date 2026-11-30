"""
Reliability-test analysis for the GPS tracker.

Reads the CSV file(s) that ble_bridge.py records and writes the numbers the Final Report asks for:
uptime, messages expected vs. received, every gap with its likely cause, GPS status breakdown,
and event counts. No extra packages needed.

    python analyze_reliability.py reliability_20261130_090000.csv
    python analyze_reliability.py reliability_*.csv          (if the bridge was restarted)

The summary is printed and also saved as reliability_summary.md.

How gaps are found: the tracker numbers its messages (seq +1 per second). A missing number, a jump
of more than GAP_SECONDS in arrival time, or seq starting again from a low number marks a gap.
Causes are inferred from what the recording shows around the gap, so read them as "likely" and
check them against the tracker's own flash log (type `log` in the serial monitor).
"""

import csv
import glob
import sys
from collections import Counter
from datetime import datetime

GAP_SECONDS = 3  # messages arrive once a second; a longer silence counts as a gap


def load(paths):
    rows = []
    for pattern in paths:
        for path in sorted(glob.glob(pattern)) or [pattern]:
            with open(path, newline="", encoding="utf-8") as f:
                for row in csv.DictReader(f):
                    row["time"] = datetime.fromisoformat(row["pc_time"])
                    rows.append(row)
    rows.sort(key=lambda r: r["time"])
    return rows


def to_int(value):
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return None


def duration(seconds):
    seconds = int(round(seconds))
    h, rest = divmod(seconds, 3600)
    m, s = divmod(rest, 60)
    return f"{h}h {m:02d}m {s:02d}s" if h else f"{m}m {s:02d}s"


def events_between(rows, start, end, wanted):
    return [r for r in rows if start <= r["time"] <= end and wanted(r)]


def analyse(rows):
    locs = [r for r in rows if r["type"] == "loc" and to_int(r["seq"]) is not None]
    if len(locs) < 2:
        sys.exit("Not enough location messages in the recording.")
    start, end = locs[0]["time"], locs[-1]["time"]
    window = (end - start).total_seconds()

    # Split into tracker "boots": seq or uptime going backwards means the tracker restarted.
    boots, gaps = [[locs[0]]], []
    tracker_down = 0.0
    for prev, cur in zip(locs, locs[1:]):
        p_seq, c_seq = to_int(prev["seq"]), to_int(cur["seq"])
        dt = (cur["time"] - prev["time"]).total_seconds()
        restarted = c_seq < p_seq or (to_int(cur["uptime_s"]) or 0) < (to_int(prev["uptime_s"]) or 0)
        if restarted:
            boots.append([cur])
        else:
            boots[-1].append(cur)

        missing = (c_seq - 1) if restarted else (c_seq - p_seq - 1)
        if not restarted and missing <= 0 and dt <= GAP_SECONDS:
            continue  # normal: next message, on time

        disconnects = events_between(rows, prev["time"], cur["time"],
                                     lambda r: r["type"] == "bridge" and r["msg"] == "disconnected")
        boot_logs = events_between(rows, prev["time"], cur["time"] + (cur["time"] - prev["time"]),
                                   lambda r: r["type"] == "log" and "BOOT" in (r["msg"] or ""))
        if restarted:
            # The tracker was off from (roughly) the last message until (now - its new uptime).
            new_uptime = to_int(cur["uptime_s"]) or 0
            off = max(0.0, dt - new_uptime)
            tracker_down += off
            reason = "reset reason not recorded"
            if boot_logs:  # "... BOOT (reset reason: BROWNOUT (...))" -> "reset reason: BROWNOUT (...)"
                reason = boot_logs[0]["msg"].split("BOOT", 1)[1].strip()
                if reason.startswith("(") and reason.endswith(")"):
                    reason = reason[1:-1]
            cause = f"Tracker restarted ({reason}); off for about {duration(off)}"
        elif disconnects:
            cause = "BLE link lost (bridge disconnected and reconnected)"
        elif missing > 0 and dt > GAP_SECONDS and abs(missing + 1 - dt) <= 2:
            cause = "Receiver not listening (PC asleep, or bridge paused/restarted); tracker kept counting"
        elif missing > 0:
            cause = "Notifications dropped over BLE (no disconnect recorded)"
        else:
            cause = "Messages arrived late (receiver or BLE delay); none missing"
        gaps.append({"start": prev["time"], "end": cur["time"], "seconds": dt,
                     "missing": max(missing, 0), "cause": cause,
                     "status_before": prev["status"], "status_after": cur["status"]})

    # Expected vs received.
    expected_by_time = int(window) + 1
    expected_by_seq = sum(to_int(b[-1]["seq"]) - to_int(b[0]["seq"]) + 1 for b in boots)
    expected_by_seq += sum(to_int(b[0]["seq"]) - 1 for b in boots[1:])  # messages before 1st receipt after a restart
    received = sum(len({to_int(r["seq"]) for r in b}) for b in boots)
    duplicates = len(locs) - received

    statuses = Counter(r["status"] for r in locs)
    log_msgs = [r["msg"] or "" for r in rows if r["type"] == "log"]
    alert_msgs = [r["msg"] or "" for r in rows if r["type"] == "alert"]
    bridge_disc = sum(1 for r in rows if r["type"] == "bridge" and r["msg"] == "disconnected")

    def count(msgs, text):
        return sum(1 for m in msgs if text in m)

    out = []
    w = out.append
    w("# Reliability test summary\n")
    w(f"- Recording: {start:%Y-%m-%d %H:%M:%S} to {end:%Y-%m-%d %H:%M:%S} ({duration(window)}, "
      f"{window / 3600:.1f} h)")
    w(f"- Tracker restarts seen: {len(boots) - 1}")
    w(f"- Tracker uptime: {100 * (window - tracker_down) / window:.2f}% "
      f"(down about {duration(tracker_down)} in total)")
    w(f"- BLE link drops recorded by the bridge: {bridge_disc}\n")

    w("## Messages expected vs. received (location messages, 1 per second)\n")
    w("| Measure | Count |")
    w("|---|---|")
    w(f"| Expected, from test duration | {expected_by_time:,} |")
    w(f"| Expected, from tracker sequence numbers | {expected_by_seq:,} |")
    w(f"| Received (unique) | {received:,} |")
    w(f"| Missing (vs. sequence numbers) | {expected_by_seq - received:,} |")
    w(f"| Delivery rate (vs. sequence numbers) | {100 * received / expected_by_seq:.2f}% |")
    w(f"| Delivery rate (vs. duration) | {100 * received / expected_by_time:.2f}% |")
    w(f"| Duplicates | {duplicates:,} |\n")

    w(f"## Gaps (silence over {GAP_SECONDS} s, missing sequence numbers, or a restart)\n")
    if gaps:
        w("| # | Start | End | Length | Missing msgs | Status before → after | Likely cause |")
        w("|---|---|---|---|---|---|---|")
        for i, g in enumerate(gaps, 1):
            w(f"| {i} | {g['start']:%m-%d %H:%M:%S} | {g['end']:%m-%d %H:%M:%S} | {duration(g['seconds'])} | "
              f"{g['missing']:,} | {g['status_before']} → {g['status_after']} | {g['cause']} |")
        causes = Counter(g["cause"].split(" (")[0].split(";")[0] for g in gaps)
        w("\nGaps by cause: " + ", ".join(f"{c}: {n}" for c, n in causes.most_common()))
    else:
        w("No gaps.")

    w("\n## GPS status while recording (share of location messages)\n")
    w("| Status | Messages | Share |")
    w("|---|---|---|")
    for status, n in statuses.most_common():
        w(f"| {status} | {n:,} | {100 * n / len(locs):.1f}% |")

    w("\n## Events\n")
    w("| Event | Count |")
    w("|---|---|")
    for label, msgs, text in [
        ("Outside-fence alerts (each crossing sends 3)", alert_msgs, "OUTSIDE FENCE"),
        ("Back-inside alerts", alert_msgs, "BACK INSIDE"),
        ("GPS offline alerts", alert_msgs, "GPS OFFLINE"),
        ("Phone out of range alerts", alert_msgs, "PHONE OUT OF RANGE"),
        ("GPS turned off (no motion)", log_msgs, "GPS OFF"),
        ("GPS turned on", log_msgs, "GPS ON"),
        ("MPU6050 lost", log_msgs, "MPU6050 lost"),
        ("MPU6050 recovered", log_msgs, "MPU6050 recovered"),
        ("Heartbeats logged (expected about 1 per 10 min)", log_msgs, "HEARTBEAT"),
        ("Boots logged", log_msgs, "BOOT"),
    ]:
        w(f"| {label} | {count(msgs, text):,} |")
    w(f"\nExpected heartbeats over the recording: about {int(window // 600):,}. Note that only log lines "
      "sent while the bridge was connected appear here; the tracker's own flash log has the rest.")
    return "\n".join(out)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    report = analyse(load(sys.argv[1:]))
    print(report)
    with open("reliability_summary.md", "w", encoding="utf-8") as f:
        f.write(report + "\n")
    print("\nSaved reliability_summary.md")
