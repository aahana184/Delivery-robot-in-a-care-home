"""Calculate delivery metrics from task-manager event logs using run-clock seconds.

Writes summary.csv (one row per valid run), requests.csv (one row per request),
excluded_runs.csv (runs left out, and why), aggregate.csv (repeats of each setting)
and paired_differences.csv (adaptive minus fixed_order for each complete pair,
then per setting the mean, sd and n of the differences and how many pairs had
adaptive lower than, equal to or higher than fixed_order).

summary.csv also gives, per run: the ground-truth arrival checks from the
manifest's "arrivals" (arrivals_checked, delivered_inside_room,
mean_arrival_error_m, max_arrival_error_m), why each postponement happened
(postponed_detector, postponed_no_path, postponed_timeout,
postponed_nav2_timeout, postponed_other), what the blockage detector reported
(first_blockage_seconds, detector_blocked_reports, detector_false_alarms) and
the variant: the extra launch arguments from the manifest's "launch_args",
which keep runs with different arguments in separate aggregate and paired rows.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path
from statistics import mean, stdev

from experiments.scenario_input import BLOCKED_ROOMS


TERMINAL = {"DELIVERED", "FAILED", "REJECTED", "CANCELLED"}
# Event types from task_manager/core.py that are counted for each run.
COUNTED_EVENTS = {"request_postponed": "postponements", "cancellation_requested": "cancellations",
                  "goal_submitted": "goals_submitted", "staff_alert": "staff_alerts"}
# Why a request was postponed: the "reason" of its request_postponed event
# (task_manager/core.py, adaptive only), mapped to a summary.csv column.
#   persistent_blockage: the blockage detector reported BLOCKED for the whole
#       blockage threshold, so the task manager cancelled the goal.
#   NO_PATH: Nav2 aborted because its planner found no valid path
#       (ComputePathToPose NO_VALID_PATH, error code 208; nav2_bridge.py).
#   attempt_timeout: the task manager's own per-attempt timer (attempt_timeout_s) ran out.
#   NAVIGATION_TIMEOUT: Nav2's path follower gave up (FollowPath PATIENCE_EXCEEDED,
#       error code 104), which adaptive retries when the attempt timeout is enforced.
# Every other reason (readiness_revoked, path_unavailable, ...) counts as postponed_other,
# so the five columns always add up to postponements.
POSTPONEMENT_CAUSES = {"persistent_blockage": "postponed_detector", "NO_PATH": "postponed_no_path",
                       "attempt_timeout": "postponed_timeout",
                       "NAVIGATION_TIMEOUT": "postponed_nav2_timeout"}
POSTPONEMENT_COLUMNS = (*POSTPONEMENT_CAUSES.values(), "postponed_other")
# Run metrics summarised across repeats and compared within each pair.
COMPARED = ("success_rate", "delivery_completion_seconds", "last_delivery_seconds",
            "urgent_mean_delay_seconds", "closest_person_centre_m", "all_terminal_seconds",
            "urgent_success_rate", "postponements", "goals_submitted", "cancellations",
            "staff_alerts", "mean_arrival_error_m")
# Runs with the same values here are repeats of one setting. The backend keeps
# mock runs and Gazebo runs apart, even when an older manifest has no robot. The
# variant keeps runs started with different extra launch arguments apart.
SETTING = ("scenario", "backend", "robot", "doorway_look_first", "variant")
# Both runs of a pair must agree on these, or their difference means nothing.
PAIR_MATCH = SETTING + ("world", "seed")
# Gazebo runs also record these. The runner's pair check (ros_pair.verify_pair)
# rejects a pair whose two runs differ in any of them, and so does this summary.
PAIR_SETTINGS = ("pair_id", "scenario", "world", "requests", "seed", "detector", "tool_versions",
                 "git_revision", "git_dirty", "rendering", "robot", "doorway_look_first",
                 "trolley_clear_after_s")
# aggregate.csv has one row per value of these.
AGGREGATE_KEYS = ("scenario", "policy", "backend", "robot", "doorway_look_first", "variant")
# The variant column was added last, so it is written as the last column of
# aggregate.csv and paired_differences.csv and every older column keeps its place.
LAST_COLUMN = "variant"
# paired_differences.csv rows that count, per metric, the complete pairs of a
# setting by how the adaptive value compares with the fixed_order value.
COMPARISON_ROWS = (("adaptive_lower", lambda difference: difference < 0),
                   ("equal", lambda difference: difference == 0),
                   ("adaptive_higher", lambda difference: difference > 0))
EXCLUDED_FIELDS = ["folder", "pair_id", "scenario", "policy", "reason"]
# Problems that make one run unusable. That run is left out instead of stopping the summary.
READ_ERRORS = (OSError, ValueError, KeyError, TypeError, AttributeError)


def pair_settings(manifest):
    """What both runs of a Gazebo pair must share; ros_pair.verify_pair checks the same.

    Raises KeyError (or TypeError) for a manifest without the fields the Gazebo
    runner writes, for example a mock run. A manifest without launch_args (made
    before the runner recorded them) counts as having none.
    """
    policy = dict(manifest["policy"])
    policy.pop("mode", None)
    settings = {key: manifest[key] for key in PAIR_SETTINGS}
    settings["policy"] = policy
    settings["people"] = (manifest.get("people") or {}).get("walkers")
    settings["delivery_window_s"] = round(
        manifest["limit_seconds"] - (manifest["ready_at"] - manifest["started_at"]), 6)
    settings["launch_args"] = manifest.get("launch_args") or {}
    return settings


def variant(manifest):
    """The run's extra launch arguments as one text: "name:=value" items sorted by name.

    They come from the manifest's launch_args (the runner's --launch-arg). The
    result is "" when there are none, including older and mock manifests that
    do not have the field.
    """
    launch_args = manifest.get("launch_args") or {}
    if not isinstance(launch_args, dict):
        raise ValueError("manifest launch_args is not a JSON object")
    return " ".join(f"{name}:={value}" for name, value in sorted(launch_args.items()))


def arrival_check(arrivals, request_id):
    """(error in metres, inside the room) from a request's manifest arrival entry, or None.

    arrivals is the manifest's "arrivals" object: the simulator's ground-truth
    pose the first time the request became DELIVERED (written by
    ros_pair.run_single). No entry means the arrival was not checked.
    inside_room is None when the runner had no room bounds for that room. Raises
    ValueError for an entry without a finite, nonnegative error_m, or with an
    inside_room that is not true, false or null.
    """
    entry = arrivals.get(request_id)
    if entry is None:
        return None
    if not isinstance(entry, dict) or "inside_room" not in entry:
        raise ValueError(f"malformed arrival check for request {request_id}")
    error, inside = entry.get("error_m"), entry["inside_room"]
    if (not isinstance(error, (int, float)) or isinstance(error, bool) or not math.isfinite(error)
            or error < 0 or not (inside is None or isinstance(inside, bool))):
        raise ValueError(f"malformed arrival check for request {request_id}")
    return error, inside


def fraction(part, total):
    return part / total if total else None


def served_in_priority_order(order, postponements, accepted_line, picked_line):
    """Did the delivered requests come in the order the controllers' own rule picks them?

    order lists the delivered requests in delivery order. Each one must rank first by
    priority (high to low), then creation time, then request ID, among the delivered
    requests already admitted when it was first sent to navigation, so a request that
    arrives later (the urgent one in S5) does not count against it. Path cost is not
    used. Any postponement counts as reordering. None means nothing was delivered.
    """
    if not order:
        return None

    def rank(request):
        return -request["priority"], request["created_at"], request["request_id"]

    return postponements == 0 and all(
        rank(first) < rank(later)
        for i, first in enumerate(order) for later in order[i + 1:]
        if accepted_line[later["request_id"]] < picked_line[first["request_id"]])


def calculate(path):
    manifest_path = path.with_name("manifest.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
    if manifest.get("logging_error") or manifest.get("stop_reason") in ("running", "aborted"):
        raise ValueError(f"Incomplete run: {manifest.get('logging_error') or manifest['stop_reason']}")
    start = None
    ready = None
    last = None
    requests = {}
    counts = dict.fromkeys(COUNTED_EVENTS.values(), 0)
    causes = dict.fromkeys(POSTPONEMENT_COLUMNS, 0)
    # (time, request) of each detector BLOCKED report, and the first postponement time.
    blocked_reports = []
    first_postponed = None
    # Line numbers in the log record the order in which things happened.
    accepted_line, picked_line, delivered_line = {}, {}, {}
    stop = manifest.get("stopped_at")
    limit = manifest.get("limit_seconds")
    deadline = manifest["started_at"] + limit if limit is not None else None
    cutoff = min(t for t in (stop, deadline) if t is not None) if (stop is not None or deadline is not None) else None
    with path.open(encoding="utf-8") as stream:
        for number, line in enumerate(stream, start=1):
            try:
                event = json.loads(line)
            except ValueError as exc:
                raise ValueError(f"unreadable event on line {number} of {path.name}: {exc}") from exc
            kind = event["event_type"]
            if kind in COUNTED_EVENTS and (cutoff is None or event["timestamp"] <= cutoff):
                # Counted from every source: the ROS adapter raises its own staff alert on a fault.
                counts[COUNTED_EVENTS[kind]] += 1
                if kind == "request_postponed":
                    causes[POSTPONEMENT_CAUSES.get(event["details"].get("reason"), "postponed_other")] += 1
            if event["source"] != "task_manager":
                continue
            t = event["timestamp"]
            if cutoff is not None and t > cutoff:
                continue
            if last is not None and t < last:
                raise ValueError("timestamps moved backwards")
            last = t
            details = event["details"]
            key = event["request_id"]
            if kind == "run_started":
                if start is not None:
                    raise ValueError("multiple runs in one log")
                start = t
                run_id = event["run_id"]
                policy = details.get("policy_config", {}).get("mode", "")
            elif kind == "ownership_changed" and details["ready"] and ready is None:
                ready = t
            elif kind == "request_accepted" and key not in requests:
                requests[key] = dict(request_id=key, room=details["destination_id"],
                                     priority=details["priority"], created_at=details["created_at"],
                                     admitted_at=t, state="PENDING", terminal_at=None)
                accepted_line[key] = number
            elif kind == "goal_submitted":
                picked_line.setdefault(key, number)
            elif kind == "state_changed" and key in requests:
                state = details["new_state"]
                requests[key].update(state=state, terminal_at=t if state in TERMINAL else None)
                if state == "DELIVERED":
                    delivered_line[key] = number
            elif kind == "blockage_observed" and details["status"] == "BLOCKED":
                blocked_reports.append((t, key))
            elif kind == "request_postponed" and first_postponed is None:
                first_postponed = t
    if start is None:
        raise ValueError("missing run_started event")
    if manifest and manifest.get("run_id") != run_id:
        raise ValueError("manifest and event log have different run IDs")
    # Older Gazebo manifests used started_at for the readiness grant.
    if "ready_at" in manifest:
        start = manifest["started_at"]
    identity = dict(folder=path.parent.name, run_id=run_id, pair_id=manifest.get("pair_id", ""),
                    scenario=manifest.get("scenario", ""), policy=policy,
                    backend=manifest.get("backend", "mock" if run_id == "demo" else "unspecified"),
                    # Runs with different settings share a scenario name; keep them apart.
                    world=manifest.get("world"), robot=manifest.get("robot"),
                    doorway_look_first=manifest.get("doorway_look_first"), seed=manifest.get("seed"))
    expected = manifest.get("final_states")
    if expected is not None and {k: r["state"] for k, r in requests.items()} != expected:
        raise ValueError("Persisted request states do not match the run manifest")
    ready = manifest.get("ready_at", ready)
    # Older Gazebo runs and mock runs have no arrival checks: every request is "not checked".
    arrivals = manifest.get("arrivals") or {}
    if not isinstance(arrivals, dict):
        raise ValueError("manifest arrivals is not a JSON object")
    rows = []
    for request in requests.values():
        end = request["terminal_at"]
        observed_end = end if end is not None else (cutoff if cutoff is not None else last)
        elapsed = observed_end - request["created_at"]
        # Only a DELIVERED request has an arrival to check.
        check = arrival_check(arrivals, request["request_id"]) if request["state"] == "DELIVERED" else None
        rows.append(dict(**identity, **request, observed_seconds=elapsed,
                         completion_seconds=elapsed if request["state"] == "DELIVERED" else None,
                         arrival_error_m=check[0] if check else None,
                         inside_room=check[1] if check else None))
    delivered = [r for r in rows if r["state"] == "DELIVERED"]
    urgent = [r for r in rows if r["priority"] == 3]
    delays = [r["completion_seconds"] for r in urgent if r["state"] == "DELIVERED"]
    complete = bool(rows) and len(delivered) == len(rows)
    summary = dict(**identity, admitted=len(rows), delivered=len(delivered),
                   unfinished=sum(r["state"] not in TERMINAL for r in rows),
                   failed=sum(r["state"] == "FAILED" for r in rows),
                   rejected=sum(r["state"] == "REJECTED" for r in rows),
                   cancelled=sum(r["state"] == "CANCELLED" for r in rows), success_rate=fraction(len(delivered), len(rows)),
                   run_completion_seconds=max(r["terminal_at"] for r in delivered)-start if complete else None,
                   delivery_completion_seconds=(max(r["terminal_at"] for r in delivered) - ready
                                                if complete and ready is not None else None),
                   started_at=start, ready_at=ready, stopped_at=stop, last_event_at=last,
                   stop_reason=manifest.get("stop_reason", "unrecorded"),
                   urgent_admitted=len(urgent), urgent_delivered=len(delays),
                   urgent_success_rate=fraction(len(delays), len(urgent)),
                   urgent_mean_delay_seconds=mean(delays) if delays else None,
                   urgent_nonterminal=sum(r["state"] not in TERMINAL for r in urgent))
    people = manifest.get("people") or {}
    summary.update(closest_person_centre_m=people.get("closest_centre_m"),
                   closest_person_clearance_m=people.get("closest_clearance_m"),
                   person_waits=people.get("waits"))
    for state in ("FAILED", "REJECTED", "CANCELLED"):
        summary["urgent_" + state.lower()] = sum(r["state"] == state for r in urgent)
    # These two times also work when not everything is delivered (S4, S6).
    finished = bool(rows) and all(r["state"] in TERMINAL for r in rows)
    summary.update(last_delivery_seconds=(max(r["terminal_at"] for r in delivered) - ready
                                          if delivered and ready is not None else None),
                   all_terminal_seconds=(max(r["terminal_at"] for r in rows) - ready
                                         if finished and ready is not None else None),
                   **counts)
    order = sorted(delivered, key=lambda r: delivered_line[r["request_id"]])
    # A delivered request always has a goal_submitted event; old hand-made logs may not.
    picked = {r["request_id"]: picked_line.get(r["request_id"], delivered_line[r["request_id"]])
              for r in order}
    after_removal = manifest.get("room_2_delivered_after_removal")
    summary.update(delivery_order=">".join(r["room"] for r in order),
                   served_in_priority_order=served_in_priority_order(
                       order, counts["postponements"], accepted_line, picked),
                   # True only if every Room 2 request was delivered after the trolley was gone.
                   s3_room_2_after_removal=(all(value is True for value in after_removal.values())
                                            if isinstance(after_removal, dict) and after_removal else None))
    summary.update(arrival_summary(rows))
    summary.update(causes)
    summary.update(blockage_summary(blocked_reports, first_postponed, ready, policy, manifest.get("world"),
                                    {key: request["room"] for key, request in requests.items()}))
    summary["variant"] = variant(manifest)
    return summary, rows


def arrival_summary(rows):
    """summary.csv columns about where the robot really stopped for each delivery.

    arrivals_checked: DELIVERED requests with an arrival entry in the manifest.
    delivered_inside_room: how many of those ended inside the destination room
    (empty when no checked delivery had room bounds).
    mean_arrival_error_m, max_arrival_error_m: distance from the goal over those.
    All but arrivals_checked are empty when nothing was checked.
    """
    checked = [row for row in rows if row["arrival_error_m"] is not None]
    errors = [row["arrival_error_m"] for row in checked]
    known = [row["inside_room"] for row in checked if row["inside_room"] is not None]
    return dict(arrivals_checked=len(checked),
                delivered_inside_room=sum(known) if known else None,
                mean_arrival_error_m=mean(errors) if errors else None,
                max_arrival_error_m=max(errors) if errors else None)


def blockage_summary(blocked_reports, first_postponed, ready, policy, world, rooms):
    """summary.csv columns about the blockage detector, from events up to the cutoff.

    blocked_reports lists (time, request) for each task_manager blockage_observed
    event with status BLOCKED: one detector message the task manager accepted
    for the goal under way (the detector sends one about every period_s, 1 s in
    the Gazebo runs, so the count is roughly the seconds it said "blocked").

    first_blockage_seconds: readiness to the first BLOCKED report or the first
        postponement, whichever came first; empty if there was neither. Only
        adaptive runs record either, so it is always empty for fixed_order and
        baseline runs, even when the robot was blocked.
    detector_blocked_reports: the number of BLOCKED reports. Only adaptive runs
        record them: fixed_order ignores the detector and its log keeps only
        "blockage_ignored" without the status, so the column is empty there.
        Reports the adaptive task manager ignores (for example while a goal is
        being cancelled) are logged the same way and are not counted either.
    detector_false_alarms: BLOCKED reports while going to a room that is not
        blocked in the run's world (experiments.scenario_input.BLOCKED_ROOMS),
        so every report in care_home and care_home_people. Room 2 counts as
        blocked for the whole S3 run, also after its trolley is removed. Empty
        when the reports are not recorded or the world is unknown.
    """
    times = [t for t, _ in blocked_reports] + ([first_postponed] if first_postponed is not None else [])
    recorded = policy == "adaptive"
    blocked_rooms = BLOCKED_ROOMS.get(world) if isinstance(world, str) else None
    return dict(first_blockage_seconds=min(times) - ready if times and ready is not None else None,
                detector_blocked_reports=len(blocked_reports) if recorded else None,
                detector_false_alarms=(sum(rooms.get(key) is not None and rooms[key] not in blocked_rooms
                                           for _, key in blocked_reports)
                                       if recorded and blocked_rooms is not None else None))


def numbers(values):
    """The values that are real numbers; empty (None) and non-numeric values are skipped."""
    return [v for v in values
            if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)]


def describe(values):
    """How many values there are, then their mean, sample standard deviation, min and max."""
    present = numbers(values)
    return dict(n=len(present), mean=mean(present) if present else None,
                sd=stdev(present) if len(present) > 1 else None,
                min=min(present, default=None), max=max(present, default=None))


def sort_key(values):
    # Settings can be None (an older manifest), so compare them as text.
    return tuple("" if v is None else str(v) for v in values)


def last_column(row):
    """Move LAST_COLUMN to the end of a CSV row, after the columns that were there before it."""
    row[LAST_COLUMN] = row.pop(LAST_COLUMN)
    return row


def aggregate(summaries):
    """One row per setting and policy: the number of runs, then statistics of each compared metric.

    The variant (extra launch arguments) is part of the setting but is the last column.
    """
    keys = AGGREGATE_KEYS
    groups = {}
    for summary in summaries:
        groups.setdefault(tuple(summary[k] for k in keys), []).append(summary)
    rows = []
    for group in sorted(groups, key=sort_key):
        runs = groups[group]
        row = dict(zip(keys, group), n=len(runs))
        for metric in COMPARED:
            for name, value in describe([run[metric] for run in runs]).items():
                row[f"{metric}_{name}"] = value
        rows.append(last_column(row))
    return rows


def mixed_code_notes(summaries, settings):
    """A note for each aggregate.csv row whose Gazebo runs ran on more than one code version.

    Pairs check this between their two runs, but a batch whose code changed
    part-way through still puts runs of both versions into one aggregate row.
    A version is the git commit plus whether the checkout had uncommitted
    changes; two different sets of uncommitted changes look the same.
    """
    versions = {}
    for summary in summaries:
        found = settings.get(summary.get("run_id"))
        if found is not None:
            revision = (found["git_revision"] or "unknown")[:7]
            versions.setdefault(tuple(summary[k] for k in AGGREGATE_KEYS), set()).add(
                revision + (" with local changes" if found["git_dirty"] else ""))

    def name(group):
        # The variant is named only when there is one, so plain runs read as before.
        return ", ".join(f"{k}={v}" for k, v in zip(AGGREGATE_KEYS, group) if k != "variant" or v)

    return [f"aggregate.csv row {name(group)} mixes runs "
            f"from code versions {', '.join(sorted(found))}; run metrics on one version's outputs"
            for group, found in sorted(versions.items(), key=lambda item: sort_key(item[0]))
            if len(found) > 1]


def paired_differences(summaries, settings=None):
    """Adaptive minus fixed_order for each complete pair, then summary rows per setting.

    After a setting's "pair" rows come its "mean", "sd" and "n" rows (of the
    differences), then three count rows: "adaptive_lower", "equal" and
    "adaptive_higher" give, for each metric, in how many of those pairs the
    adaptive value was lower than, equal to or higher than the fixed_order
    value. A pair where either value is empty is not counted, so the three
    counts add up to the "n" row. Which direction is better depends on the metric.

    settings maps a run_id to pair_settings() of its manifest (None when the
    manifest cannot say, for example a mock run). A pair whose two Gazebo runs
    differ there is left out, as the runner's pair check would reject it.
    Returns the CSV rows and a note for each pair that was left out.
    """
    settings = settings or {}
    legs = {}
    for summary in summaries:
        legs.setdefault(summary["pair_id"], []).append(summary)
    pairs, notes = {}, []
    for pair_id in sorted(legs):
        policies = [leg["policy"] for leg in legs[pair_id]]
        if policies.count("fixed_order") != 1 or policies.count("adaptive") != 1:
            notes.append(f"Pair {pair_id} left out of paired differences: it needs one valid "
                         f"fixed_order and one valid adaptive run, found {', '.join(sorted(policies))}")
            continue
        fixed = next(leg for leg in legs[pair_id] if leg["policy"] == "fixed_order")
        adaptive = next(leg for leg in legs[pair_id] if leg["policy"] == "adaptive")
        different = [key for key in PAIR_MATCH if fixed[key] != adaptive[key]]
        first, second = settings.get(fixed.get("run_id")), settings.get(adaptive.get("run_id"))
        if not different and first is not None and second is not None:
            different = [key for key in first if first[key] != second.get(key)]
        if different:
            notes.append(f"Pair {pair_id} left out of paired differences: its runs have "
                         f"different {', '.join(different)}")
            continue
        row = dict(row_type="pair", **{key: fixed[key] for key in SETTING}, pair_id=pair_id)
        for metric in COMPARED:
            both = numbers([adaptive[metric], fixed[metric]])
            row[metric + "_difference"] = both[0] - both[1] if len(both) == 2 else None
        pairs.setdefault(tuple(fixed[key] for key in SETTING), []).append(last_column(row))
    rows = []
    for setting in sorted(pairs, key=sort_key):
        rows.extend(pairs[setting])
        # The differences that exist; their sign says whether adaptive was lower or higher.
        differences = {metric: numbers(row[metric + "_difference"] for row in pairs[setting])
                       for metric in COMPARED}
        stats = {metric: describe(values) for metric, values in differences.items()}
        values = {name: {metric: stats[metric][name] for metric in COMPARED} for name in ("mean", "sd", "n")}
        for name, test in COMPARISON_ROWS:
            values[name] = {metric: sum(map(test, found)) for metric, found in differences.items()}
        for name, by_metric in values.items():
            rows.append(last_column(dict(row_type=name, **dict(zip(SETTING, setting)), pair_id="",
                                         **{metric + "_difference": by_metric[metric] for metric in COMPARED})))
    return rows, notes


def exclusion_reason(error):
    """A short reason, for excluded_runs.csv, why a run could not be used."""
    if isinstance(error, KeyError):
        return f"missing field {error}"
    if isinstance(error, OSError):
        name = Path(error.filename).name if error.filename else "run files"
        return f"cannot read {name}: {error.strerror or error}"
    if isinstance(error, ValueError):
        return str(error)
    return f"malformed data ({type(error).__name__}: {error})"


def excluded_run(path, manifest, reason):
    """One excluded_runs.csv row; folder names fill in when the manifest cannot say."""
    run_folder = path.parent
    policy = manifest.get("policy")
    mode = policy.get("mode") if isinstance(policy, dict) else None
    if not mode and run_folder.parent.name in ("fixed_order", "adaptive", "baseline"):
        mode = run_folder.parent.name  # Gazebo pairs keep each leg in a folder named after its policy.
    pair_id = manifest.get("pair_id")
    if not pair_id:
        # Runners save runs in pair-<id>/run-* (mock) or pair-<id>/<policy>/run-* (Gazebo).
        pair_folder = next((p.name for p in (run_folder.parent, run_folder.parent.parent)
                            if p.name.startswith("pair-")), "")
        pair_id = pair_folder[len("pair-"):]
    return dict(folder=run_folder.name, pair_id=pair_id, scenario=manifest.get("scenario", ""),
                policy=mode or "", reason=reason)


def write_csv(path, fields, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--input", type=Path, default=Path(__file__).resolve().parent / "outputs",
                        help="folder searched for pair runs (run-*/manifest.json and events.jsonl); "
                             "default experiments/outputs")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "results",
                        help="folder the CSV files are written to; default experiments/results")
    args = parser.parse_args()
    paths = sorted(args.input.rglob("run-*/manifest.json"))
    if not paths:
        parser.exit(1, f"No experiment manifests found under {args.input}\n")
    summaries, requests, excluded, settings = [], [], [], {}
    for path in paths:
        try:
            manifest = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(manifest, dict):
                raise ValueError("not a JSON object")
        except (OSError, ValueError) as exc:
            manifest = {}
            reason = "unreadable manifest.json: " + exclusion_reason(exc)
        else:
            if not manifest.get("pair_id"):
                continue  # Standalone runs are not part of the paired experiments.
            try:
                summary, rows = calculate(path.with_name("events.jsonl"))
            except READ_ERRORS as exc:
                reason = exclusion_reason(exc)
            else:
                summaries.append(summary)
                requests.extend(rows)
                try:
                    settings[summary["run_id"]] = pair_settings(manifest)
                except (KeyError, TypeError, AttributeError):
                    settings[summary["run_id"]] = None  # not a Gazebo pair run: nothing more to check
                continue
        # One bad run must not stop the summary: record it and carry on.
        excluded.append(excluded_run(path, manifest, reason))
        print(f"Excluded {path.parent}: {reason}", file=sys.stderr)
    if not summaries:
        if excluded:
            args.output.mkdir(parents=True, exist_ok=True)
            write_csv(args.output / "excluded_runs.csv", EXCLUDED_FIELDS, excluded)
        parser.exit(1, f"No valid paired runs under {args.input}\n")
    args.output.mkdir(parents=True, exist_ok=True)
    fields = ["folder", "run_id", "pair_id", "scenario", "policy", "backend", "world", "robot",
              "doorway_look_first", "seed", "request_id",
              "room", "priority", "created_at", "admitted_at", "state", "terminal_at",
              "observed_seconds", "completion_seconds", "arrival_error_m", "inside_room"]
    write_csv(args.output / "requests.csv", fields, requests)
    write_csv(args.output / "summary.csv", list(summaries[0]), summaries)
    # Written even when empty, so an old list of exclusions is never left behind.
    write_csv(args.output / "excluded_runs.csv", EXCLUDED_FIELDS, excluded)
    groups = aggregate(summaries)
    write_csv(args.output / "aggregate.csv", list(groups[0]), groups)
    differences, notes = paired_differences(summaries, settings)
    for note in notes + mixed_code_notes(summaries, settings):
        print(note, file=sys.stderr)
    write_csv(args.output / "paired_differences.csv",
              ["row_type", *(key for key in SETTING if key != LAST_COLUMN), "pair_id",
               *(metric + "_difference" for metric in COMPARED), LAST_COLUMN],
              differences)
    pairs = sum(row["row_type"] == "pair" for row in differences)
    print(f"Valid runs: {len(summaries)}, excluded: {len(excluded)}, requests: {len(requests)}, "
          f"complete pairs: {pairs} -> {args.output.resolve()}")


if __name__ == "__main__":
    main()
