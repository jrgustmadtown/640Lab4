import argparse
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


ENTRY = re.compile(r"\[(\d+) ms\] \[(G13-Q3-slow(?:-fill)?)\] \[AP\] (.*)")
DATA = re.compile(r"DATA_RX seq=(\d+) len=\d+ crc=PASS accepted queue=(\d+) window=(\d+)")
READ = re.compile(r"APP_READ seq=(\d+) len=\d+ queue=(\d+) window=(\d+)")
ACK = re.compile(r"ACK_TX ack=(\d+) window=(\d+) queue=(\d+) reason=\S+ result=sent")


def completed_runs(log):
    runs = []
    for line_number, line in enumerate(log.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
        match = ENTRY.search(line)
        if match is None:
            continue
        millis, run_id, message = match.groups()
        if message.startswith("RUN version="):
            runs.append((run_id, []))
        if runs:
            runs[-1][1].append((int(millis), line_number, message))
    return [(run_id, events) for run_id, events in runs
            if any(message.startswith("APP_RESULT PASS delivered=32 verified=32")
                   for _, _, message in events)]


def plot(run_id, events, output):
    queue, window, data, reads, sent_acks = [], [], [], [], []
    for millis, line_number, message in events:
        if match := DATA.match(message):
            sequence, occupancy, available = map(int, match.groups())
            data.append((sequence, millis, line_number))
        elif match := READ.match(message):
            sequence, occupancy, available = map(int, match.groups())
            reads.append((sequence, millis, line_number))
        elif match := ACK.match(message):
            acknowledgment, available, occupancy = map(int, match.groups())
            if occupancy + available != 8:
                raise ValueError(f"Invalid advertised capacity on line {line_number}")
            window.append((millis, line_number, available))
            sent_acks.append((acknowledgment, millis, line_number))
            continue
        else:
            continue
        if occupancy + available != 8:
            raise ValueError(f"Invalid queue snapshot on line {line_number}")
        queue.append((millis, line_number, occupancy))

    expected = list(range(1, 33))
    if [sequence for sequence, _, _ in data] != expected or [sequence for sequence, _, _ in reads] != expected:
        raise ValueError("The run must contain all 32 DATA acceptances and application reads")
    if not window or min(sample[2] for sample in window) != 0:
        raise ValueError("The run did not advertise a zero window")

    origin = data[0][1]
    end = max(queue[-1][0], max(sample[0] for sample in window))
    first_full_ack = next((millis, line, value) for millis, line, value in window if value == 0)
    full_ack_number = next(number for number, _, line in sent_acks if line == first_full_ack[1])
    read_marker = next((millis, line) for number, millis, line in reads if number == full_ack_number)
    if read_marker[0] <= first_full_ack[0]:
        raise ValueError("The marked application read must follow its ACK")

    def elapsed(millis):
        return (millis - origin) / 1000

    def series(samples, initial):
        ordered = sorted(samples)
        return ([0] + [elapsed(millis) for millis, _, _ in ordered] + [elapsed(end)],
                [initial] + [value for _, _, value in ordered] + [ordered[-1][2]])

    plt.rcParams.update({"font.size": 10, "pdf.fonttype": 42, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.labelcolor": "#172231"})
    fig, (queue_ax, window_ax) = plt.subplots(2, 1, figsize=(8.2, 4.7), sharex=True)
    fig.subplots_adjust(left=0.14, right=0.96, bottom=0.14, top=0.84, hspace=0.30)
    fig.suptitle("Receive queue and advertised window", x=0.14, y=0.96, ha="left",
                 fontsize=16, fontweight="bold", color="#172231")
    pause = "initial pause on" if run_id.endswith("-fill") else "initial pause off"
    fig.text(0.14, 0.89, f"{run_id}  |  100 ms application read delay  |  {pause}",
             fontsize=9, color="#46576b")

    for axis, samples, initial, label, color in (
        (queue_ax, queue, 0, "Queue Q (slots)", "#135e96"),
        (window_ax, window, 8, "Window W (slots)", "#ad4f11"),
    ):
        times, values = series(samples, initial)
        axis.step(times, values, where="post", linewidth=1.8, color=color)
        axis.set_ylabel(label)
        axis.set_ylim(-0.45, 8.55)
        axis.set_yticks([0, 2, 4, 6, 8])
        axis.grid(axis="y", linewidth=0.6, color="#dbe1e7")
        axis.set_axisbelow(True)
        for millis in (first_full_ack[0], read_marker[0]):
            axis.axvline(elapsed(millis), color="#66758a", linestyle="--", linewidth=0.85)

    queue_ax.annotate(f"Application reads DATA {full_ack_number}",
                      xy=(elapsed(read_marker[0]), 7), xytext=(9, -22),
                      textcoords="offset points", color="#46576b", fontsize=9)
    window_ax.annotate(f"ACK ({full_ack_number}, 0)",
                       xy=(elapsed(first_full_ack[0]), 0), xytext=(9, 13),
                       textcoords="offset points", color="#46576b", fontsize=9)
    window_ax.set_xlabel("Elapsed time on AP since DATA 1 acceptance (s)")
    window_ax.set_xlim(0, elapsed(end) + 0.04)
    fig.savefig(output)
    plt.close(fig)
    print(f"AP accepted DATA 1 at {origin} ms, peak Q={max(value for _, _, value in queue)}.")
    print(f"ACK ({full_ack_number}, 0) at {first_full_ack[0]} ms, log line {first_full_ack[1]}.")
    print(f"Application read DATA {full_ack_number} at {read_marker[0]} ms, log line {read_marker[1]}.")
    print(output.resolve())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Plot Q3 queue occupancy and successful ACK windows.")
    parser.add_argument("log", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--run", type=int, default=1, help="One-based index among completed runs")
    args = parser.parse_args()
    runs = completed_runs(args.log)
    if not 1 <= args.run <= len(runs):
        parser.error(f"Choose a completed run between 1 and {len(runs)}")
    plot(*runs[args.run - 1], args.output)
