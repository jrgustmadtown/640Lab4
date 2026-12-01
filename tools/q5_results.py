import argparse
import csv
import re
from collections import defaultdict
from pathlib import Path
from statistics import median


LINE = re.compile(r"\[\d+ ms\] \[(G\d+-Q5-([FSL])([1-3]))\] \[(AP|Client)\] (.*)")
FIELDS = re.compile(r"\b(\w+)=([^\s]+)")
WIFI_DIAGNOSTIC = re.compile(r"[EWID] \(\d+\) wifi:[^\n]*$")
MESSAGES = 512
BYTES = 746_077
CONFIG_FIELDS = (
    "version", "condition", "trial", "messages", "receiver_queue", "sender_slots",
    "app_delay_ms", "initial_pause", "retransmit_ms", "window_repeat_ms",
    "run_timeout_ms", "loss_pct", "prng", "seed",
)
AP_COUNTS = (
    "started", "elapsed_ms", "accepted", "delivered", "verified", "bytes",
    "order_errors", "payload_errors", "deliberate_drops", "peak_queue", "full_queue_discards",
)
CLIENT_COUNTS = ("acked", "highest_sent", "retransmissions", "local_send_errors", "sender_elapsed_ms")


def serial_lines(path, first_line):
    lines = path.read_bytes().decode("utf-8", errors="replace").split("\n")
    index = first_line - 1
    while index < len(lines):
        number = index + 1
        line = lines[index].rstrip("\r")
        index += 1

        # ESP Wi-Fi diagnostics can interrupt a firmware line mid-field.
        warning = WIFI_DIAGNOSTIC.search(line) if LINE.search(line) else None
        if warning and index < len(lines):
            continuation = lines[index].rstrip("\r")
            if re.match(r"[^\s=]+=", continuation):
                line = line[:warning.start()] + continuation
                index += 1
        yield number, line


def read_sessions(log_dir, first_lines):
    sessions = defaultdict(list)
    paths = sorted(log_dir.glob("Q5-*.txt"))
    if set(first_lines) - {path.name for path in paths}:
        raise ValueError("Every --start-line name must match a Q5 log in the directory.")
    for path in paths:
        active = {}
        for number, line in serial_lines(path, first_lines.get(path.name, 1)):
            match = LINE.search(line)
            if match is None:
                continue
            run, condition, trial, role, message = match.groups()
            key = (run, condition, trial, role)
            values = dict(FIELDS.findall(message))
            if message.startswith("RUN "):
                previous = active.get(role)
                if previous is not None and len(previous) == 3:
                    previous_key, _, previous_record = previous
                    sessions[previous_key].append(previous_record)
                active[role] = (key, values)
                continue
            if active.get(role, (None, None))[0] != key:
                continue
            if role == "AP" and message.startswith("Q5_AP ") and values.get("snapshot") == "final":
                record = (active[role][1], values, f"{path.name}:{number}")
            elif role == "Client" and message.startswith("Q5_CLIENT "):
                record = (active[role][1], values, f"{path.name}:{number}")
            else:
                continue
            # The AP may print a newer final snapshot before the next reset.
            active[role] = (key, active[role][1], record)
        for state in active.values():
            if len(state) == 3:
                key, _, record = state
                sessions[key].append(record)
    return sessions


def collect_trials(log_dir, first_lines=None):
    sessions = read_sessions(log_dir, first_lines or {})
    groups = {key[0].split("-Q5-", 1)[0] for key in sessions}
    if len(groups) != 1:
        raise ValueError("Expected final Q5 summaries from one group in Q5-*.txt files.")

    group = groups.pop()
    rows = []
    loss_seeds = set()
    for condition in "FSL":
        for trial in "123":
            run = f"{group}-Q5-{condition}{trial}"
            ap_records = sessions.get((run, condition, trial, "AP"), [])
            client_records = sessions.get((run, condition, trial, "Client"), [])
            if len(ap_records) != 1 or len(client_records) != 1:
                raise ValueError(
                    f"{run} needs one final AP summary and one client result "
                    f"(found {len(ap_records)} AP, {len(client_records)} client)."
                )
            ap_config, ap, ap_source = ap_records[0]
            client_config, client, client_source = client_records[0]
            config = {key: ap_config[key] for key in CONFIG_FIELDS}
            if any(client_config.get(key) != value for key, value in config.items()):
                raise ValueError(f"{run} has mismatched board configuration.")
            expected = {
                "condition": condition, "trial": trial, "messages": str(MESSAGES),
                "sender_slots": "8", "receiver_queue": "8", "initial_pause": "off",
                "retransmit_ms": "500", "window_repeat_ms": "500", "run_timeout_ms": "180000",
                "app_delay_ms": "100" if condition == "S" else "0",
                "loss_pct": "5" if condition == "L" else "0",
                "prng": "xorshift32" if condition == "L" else "none",
            }
            if any(config[key] != value for key, value in expected.items()):
                raise ValueError(f"{run} does not match the required trial settings.")
            seed = int(config["seed"])
            if condition == "L":
                if seed <= 0 or seed in loss_seeds:
                    raise ValueError(f"{run} needs a distinct positive loss seed.")
                loss_seeds.add(seed)
            elif seed != 0:
                raise ValueError(f"{run} should have loss injection disabled.")

            ap_counts = {key: int(ap[key]) for key in AP_COUNTS}
            client_counts = {key: int(client[key]) for key in CLIENT_COUNTS}
            if any(value < 0 for value in (*ap_counts.values(), *client_counts.values())):
                raise ValueError(f"{run} has a negative count.")
            if condition != "L" and ap_counts["deliberate_drops"] != 0:
                raise ValueError(f"{run} recorded a deliberate drop with loss disabled.")
            if ap_counts["peak_queue"] > int(config["receiver_queue"]):
                raise ValueError(f"{run} recorded a queue peak beyond the buffer capacity.")
            ap_pass = (ap_counts["started"] == 1 and 0 < ap_counts["elapsed_ms"] <= int(config["run_timeout_ms"]) and
                       ap_counts["accepted"] == ap_counts["delivered"] == ap_counts["verified"] == MESSAGES and
                       ap_counts["bytes"] == BYTES and ap_counts["order_errors"] == ap_counts["payload_errors"] == 0)
            client_pass = (client_counts["acked"] == client_counts["highest_sent"] == MESSAGES and
                           client_counts["sender_elapsed_ms"] <= int(config["run_timeout_ms"]))
            if (ap["status"] == "PASS") != ap_pass or (client["status"] == "PASS") != client_pass:
                raise ValueError(f"{run} has a result that disagrees with its counters.")
            success = ap_pass and client_pass
            goodput = BYTES * 1000 / ap_counts["elapsed_ms"] if success else None
            elapsed = ap_counts["elapsed_ms"] / 1000 if ap_counts["started"] else None

            rows.append({
                "run_id": run, **config, "success": "yes" if success else "no",
                "ap_status": ap["status"], "client_status": client["status"],
                "client_reason": client["reason"], "ap_elapsed_s": f"{elapsed:.3f}" if elapsed is not None else "N/A",
                "app_goodput_bytes_s": f"{goodput:.2f}" if goodput is not None else "N/A",
                **ap_counts, **client_counts, "ap_log": ap_source, "client_log": client_source,
            })
    return rows


def print_comparison(rows):
    print("| Condition | Successes | Median goodput (bytes/s) | Range (bytes/s) | Median DATA retries | Peak queue |")
    print("|---|---:|---:|---:|---:|---:|")
    for condition in "FSL":
        trials = [row for row in rows if row["condition"] == condition]
        goodputs = [BYTES * 1000 / row["elapsed_ms"] for row in trials if row["success"] == "yes"]
        middle = f"{median(goodputs):.2f}" if goodputs else "N/A"
        spread = f"{min(goodputs):.2f}–{max(goodputs):.2f}" if goodputs else "N/A"
        retries = median(row["retransmissions"] for row in trials)
        peak = max(row["peak_queue"] for row in trials)
        print(f"| {condition} | {len(goodputs)}/{len(trials)} | {middle} | {spread} | {retries} | {peak} |")


def main():
    parser = argparse.ArgumentParser(description="Build the Q5 trial CSV from paired raw board logs.")
    parser.add_argument("log_dir", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--start-line", action="append", default=[], metavar="LOG=LINE",
                        help="Start a log at this one-based line for the chosen trial series.")
    args = parser.parse_args()
    try:
        first_lines = {}
        for item in args.start_line:
            name, separator, line = item.partition("=")
            if not separator or not name or name in first_lines or not line.isdecimal() or int(line) < 1:
                raise ValueError(f"Invalid --start-line setting {item!r}. Use LOG=LINE.")
            first_lines[name] = int(line)
        rows = collect_trials(args.log_dir, first_lines)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    with args.output.open("w", encoding="utf-8", newline="") as report:
        writer = csv.DictWriter(report, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print_comparison(rows)


if __name__ == "__main__":
    main()
