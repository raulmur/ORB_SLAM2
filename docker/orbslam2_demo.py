"""Run ORB-SLAM2 without a display and compare it with Tables II and III of the paper (arXiv 1610.06475).

Without data: a synthetic stereo room, only to see that the program works.
With data in $DATA_DIR (default /data): every sequence found there, --runs times at the camera rate, one after another.
Trajectories, program output and results.csv go to $OUT_DIR. Runs that are already there are kept, not repeated.
"""
import argparse
import csv
import os
import re
import subprocess
import sys
import tempfile
import time

import numpy as np

import synthetic_room
import trajectory_error

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VOCABULARY = os.path.join(ROOT, "Vocabulary", "ORBvoc.txt")
# name: (kind, folder, time stamps or association file, settings, paper's RMSE [m])
SEQUENCES = [
    ("V1_01", "euroc", "V1_01_easy", "V101", "EuRoC", 0.035),
    ("V1_02", "euroc", "V1_02_medium", "V102", "EuRoC", 0.020),
    ("V1_03", "euroc", "V1_03_difficult", "V103", "EuRoC", 0.048),
    ("V2_01", "euroc", "V2_01_easy", "V201", "EuRoC", 0.037),
    ("V2_02", "euroc", "V2_02_medium", "V202", "EuRoC", 0.035),
    ("MH_01", "euroc", "MH_01_easy", "MH01", "EuRoC", 0.035),
    ("MH_02", "euroc", "MH_02_easy", "MH02", "EuRoC", 0.018),
    ("MH_03", "euroc", "MH_03_medium", "MH03", "EuRoC", 0.028),
    ("MH_04", "euroc", "MH_04_difficult", "MH04", "EuRoC", 0.119),
    ("MH_05", "euroc", "MH_05_difficult", "MH05", "EuRoC", 0.060),
    ("fr1/desk", "tum", "rgbd_dataset_freiburg1_desk", "fr1_desk", "TUM1", 0.016),
    ("fr1/desk2", "tum", "rgbd_dataset_freiburg1_desk2", "fr1_desk2", "TUM1", 0.022),
    ("fr1/room", "tum", "rgbd_dataset_freiburg1_room", "fr1_room", "TUM1", 0.047),
    ("fr2/desk", "tum", "rgbd_dataset_freiburg2_desk", "fr2_desk", "TUM2", 0.009),
    ("fr2/xyz", "tum", "rgbd_dataset_freiburg2_xyz", "fr2_xyz", "TUM2", 0.004),
    ("fr3/office", "tum", "rgbd_dataset_freiburg3_long_office_household", "fr3_office", "TUM3", 0.010),
    ("fr3/nst", "tum", "rgbd_dataset_freiburg3_nostructure_texture_near_withloop", "fr3_nstr_tex_near", "TUM3", 0.019),
]
PATTERNS = {"images": r"Images in the sequence: (\d+)", "median_ms": r"median tracking time: (\S+)",
            "mean_ms": r"mean tracking time: (\S+)", "late": r"late frames: (\d+)", "loop_s": r"loop time: (\S+)"}


def throttled():
    """Seconds that the CPU quota held the container's threads back (cgroup v2), 0 if unknown."""
    try:
        with open("/sys/fs/cgroup/cpu.stat") as stat:
            return int(dict(line.split() for line in stat).get("throttled_usec", 0)) * 1e-6
    except (IOError, ValueError):
        return 0.0


def run_program(command, folder, limit):
    """Run one example in its own folder; the output goes to run.log, the host load to load.txt."""
    os.makedirs(folder, exist_ok=True)
    before, start = throttled(), time.time()
    with open(os.path.join(folder, "run.log"), "w") as log:
        try:
            code = subprocess.call(command, cwd=folder, stdout=log, stderr=subprocess.STDOUT, timeout=limit)
        except subprocess.TimeoutExpired:
            code = -99
    with open(os.path.join(folder, "load.txt"), "w") as out:
        out.write("exit {}\nload {:.2f}\nthrottled_s {:.2f}\nwall_s {:.1f}\n".format(
            code, os.getloadavg()[0], throttled() - before, time.time() - start))
    return code


def read_run(folder):
    """Numbers of one finished run."""
    with open(os.path.join(folder, "run.log"), errors="replace") as log:
        text = log.read()
    with open(os.path.join(folder, "load.txt")) as load:
        row = dict(line.split() for line in load)
    for key, pattern in PATTERNS.items():
        match = re.search(pattern, text)
        row[key] = float(match.group(1)) * (1000.0 if key.endswith("_ms") else 1.0) if match else float("nan")
    row["resets"] = text.count("System Reseting")
    row["loops"] = text.count("Loop detected!")
    return row


def paths(sequence, data):
    """Program arguments and ground truth of a sequence."""
    _, kind, folder, stamps, settings, _ = sequence
    base = os.path.join(data, kind, folder)
    if kind == "euroc":
        mav, example = os.path.join(base, "mav0"), os.path.join(ROOT, "Examples", "Stereo")
        arguments = ["stereo_euroc", VOCABULARY, os.path.join(example, settings + ".yaml"),
                     os.path.join(mav, "cam0", "data"), os.path.join(mav, "cam1", "data"),
                     os.path.join(example, "EuRoC_TimeStamps", stamps + ".txt")]
        return arguments, os.path.join(mav, "state_groundtruth_estimate0", "data.csv")
    example = os.path.join(ROOT, "Examples", "RGB-D")
    arguments = ["rgbd_tum", VOCABULARY, os.path.join(example, settings + ".yaml"), base,
                 os.path.join(example, "associations", stamps + ".txt")]
    return arguments, os.path.join(base, "groundtruth.txt")


def command_of(arguments, with_viewer):
    """The program without viewer, or the authors' own program on a virtual display."""
    if with_viewer:
        folder = "Stereo" if arguments[0].startswith("stereo") else "RGB-D"
        return ["xvfb-run", "-a", "-s", "-screen 0 1280x1024x24",
                os.path.join(ROOT, "Examples", folder, arguments[0])] + arguments[1:]
    return [os.path.join(ROOT, "docker", "bin", arguments[0])] + arguments[1:]


def synthetic():
    """Check without data."""
    with tempfile.TemporaryDirectory() as work:
        centres = synthetic_room.write(os.path.join(work, "room"))
        arguments = ["stereo_kitti", VOCABULARY, os.path.join(work, "room", "settings.yaml"), os.path.join(work, "room")]
        code = run_program(command_of(arguments, False), os.path.join(work, "run"), 300)
        row = read_run(os.path.join(work, "run"))
        result = os.path.join(work, "run", "CameraTrajectory.txt")
        poses = np.loadtxt(result, ndmin=2) if code == 0 and os.path.exists(result) else np.zeros((0, 12))
    complete = len(poses) == len(centres)
    rmse = float("nan")
    if complete:
        errors, _ = trajectory_error.align(poses[:, [3, 7, 11]], centres)
        rmse = float(np.sqrt((errors ** 2).mean()))
    print("synthetic stereo room: {} of {} frames, RMSE {:.4f} m, path {:.1f} m, median tracking {:.1f} ms".format(
        len(poses), len(centres), rmse, np.linalg.norm(np.diff(centres, axis=0), axis=1).sum(), row["median_ms"]))
    passed = complete and rmse < 0.05
    print("[demo] RESULT: {} (synthetic check only; mount the data for the paper's tables)".format(
        "PASS" if passed else "FAIL"))
    return 0 if passed else 1


def summary(found, data, out, runs):
    """Evaluate every run, print the table and judge it."""
    rows = []
    for sequence in found:
        _, truth = paths(sequence, data)
        for number in range(1, runs + 1):
            folder = os.path.join(out, sequence[0].replace("/", "_"), "run{}".format(number))
            row = {"sequence": sequence[0], "run": number}
            row.update(read_run(folder))
            trajectory = os.path.join(folder, "CameraTrajectory.txt")
            good = os.path.exists(trajectory) and os.path.getsize(trajectory) > 0
            for frame in ("camera", "body"):
                values = trajectory_error.evaluate(truth, trajectory, frame) if good else {}
                row["rmse_" + frame] = values.get("rmse", float("inf"))
                row["sim3_" + frame] = values.get("rmse_scaled", float("inf"))
                if frame == "camera":
                    row.update(scale=values.get("scale"), max_error=values.get("max"), poses=values.get("poses", 0))
            rows.append(row)
    with open(os.path.join(out, "results.csv"), "w", newline="") as output:
        writer = csv.DictWriter(output, sorted(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    print("\nRMSE of the absolute translation [m], rigid alignment without scale; medians of {} runs".format(runs))
    head = "{:<11}{:>7}{:>8}{:>8}{:>8}  {:<36}{:>7}{:>7}{:>8}{:>7}{:>8}{:>7}{:>6}"
    print(head.format("sequence", "paper", "median", "min", "max", "", "body", "sim3", "poses%", "ms", "mean ms",
                      "late%", "load"))
    failed, medians, papers = [], [], []
    for name, kind, _, _, _, paper in found:
        mine = [row for row in rows if row["sequence"] == name]

        def middle(key, selection=mine):
            return float(np.median([float(row[key]) for row in selection]))
        errors = [row["rmse_camera"] for row in mine]
        share = 100.0 * np.median([row["poses"] / row["images"] for row in mine])
        limit = paper + max(0.010 if kind == "euroc" else 0.005, 0.25 * paper)
        passed = middle("rmse_camera") <= limit and share >= 90.0 and all(row["exit"] == "0" for row in mine)
        if not passed:
            failed.append(name)
        if kind == "euroc":
            medians.append(middle("rmse_camera"))
            papers.append(paper)
        print(head.format(
            name, "{:.3f}".format(paper), "{:.4f}".format(middle("rmse_camera")), "{:.4f}".format(min(errors)),
            "{:.4f}".format(max(errors)), "limit {:.4f} {}".format(limit, "ok" if passed else "FAIL"),
            "{:.4f}".format(middle("rmse_body")), "{:.4f}".format(middle("sim3_camera")), "{:.1f}".format(share),
            "{:.1f}".format(middle("median_ms")), "{:.1f}".format(middle("mean_ms")),
            "{:.1f}".format(100.0 * middle("late") / middle("images")), "{:.1f}".format(middle("load"))))
    if medians:
        ratio = np.mean(medians) / np.mean(papers)
        print("mean of the EuRoC medians {:.4f} m, paper {:.4f} m, ratio {:.2f}".format(
            np.mean(medians), np.mean(papers), ratio))
        if abs(ratio - 1.0) > 0.25:
            failed.append("EuRoC mean")
    print("[demo] RESULT: {} ({} sequences, {} runs each{})".format(
        "FAIL" if failed else "PASS", len(found), runs, "; outside the limits: " + ", ".join(failed) if failed else ""))
    return 1 if failed else 0


def main():
    """Command line."""
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=1)
    parser.add_argument("--only", nargs="*", help="names as in the tables, e.g. MH_01 fr1/desk")
    parser.add_argument("--viewer", action="store_true", help="the authors' unchanged programs on a virtual display")
    options = parser.parse_args()
    data, out = os.environ.get("DATA_DIR", "/data"), os.environ.get("OUT_DIR") or tempfile.mkdtemp()
    found = [s for s in SEQUENCES if os.path.isdir(os.path.join(data, s[1], s[2]))
             and (not options.only or s[0] in options.only)]
    if not found:
        return synthetic()
    for number in range(1, options.runs + 1):
        for sequence in found:
            folder = os.path.join(out, sequence[0].replace("/", "_"), "run{}".format(number))
            if os.path.exists(os.path.join(folder, "load.txt")):
                continue
            arguments, truth = paths(sequence, data)
            code = run_program(command_of(arguments, options.viewer), folder, 900)
            row = read_run(folder)
            trajectory = os.path.join(folder, "CameraTrajectory.txt")
            error = trajectory_error.evaluate(truth, trajectory)["rmse"] if code == 0 else float("nan")
            print("run {} {:<11} exit {} RMSE {:.4f} m, tracking median {:.1f} mean {:.1f} ms, late {:.0f} of {:.0f}, "
                  "loop {:.1f} s, resets {}, loops {}, load {}, throttled {} s".format(
                      number, sequence[0], code, error, row["median_ms"], row["mean_ms"], row["late"], row["images"],
                      row["loop_s"], row["resets"], row["loops"], row["load"], row["throttled_s"]), flush=True)
    return summary(found, data, out, options.runs)


if __name__ == "__main__":
    sys.exit(main())
