"""Calculate delivery metrics from task-manager event logs using run-clock seconds.

Writes summary.csv (one row per valid run), requests.csv (one row per request),
excluded_runs.csv (runs left out, and why), aggregate.csv (repeats of each setting)
and paired_differences.csv (adaptive minus fixed_order for each complete pair).
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path
from statistics import mean, stdev


TERMINAL = {"DELIVERED", "FAILED", "REJECTED", "CANCELLED"}
# Event types from task_manager/core.py that are counted for each run.
COUNTED_EVENTS = {"request_postponed": "postponements", "cancellation_requested": "cancellations",
                  "goal_submitted": "goals_submitted", "staff_alert": "staff_alerts"}
# Run metrics summarised across repeats and compared within each pair.
COMPARED = ("success_rate", "delivery_completion_seconds", "last_delivery_seconds",
            "urgent_mean_delay_seconds", "closest_person_centre_m")
# Runs with the same values here are repeats of one setting. The backend keeps
# mock runs and Gazebo runs apart, even when an older manifest has no robot.
SETTING = ("scenario", "backend", "robot", "doorway_look_first")
# Both runs of a pair must agree on these, or their difference means nothing.
PAIR_MATCH = SETTING + ("world", "seed")
# Gazebo runs also record these. The runner's pair check (ros_pair.verify_pair)
# rejects a pair whose two runs differ in any of them, and so does this summary.
PAIR_SETTINGS = ("pair_id", "scenario", "world", "requests", "seed", "detector", "tool_versions",
                 "git_revision", "git_dirty", "rendering", "robot", "doorway_look_first",
                 "trolley_clear_after_s")
# aggregate.csv has one row per value of these.
AGGREGATE_KEYS = ("scenario", "policy", "backend", "robot", "doorway_look_first")
EXCLUDED_FIELDS = ["folder", "pair_id", "scenario", "policy", "reason"]
# Problems that make one run unusable. That run is left out instead of stopping the summary.
READ_ERRORS = (OSError, ValueError, KeyError, TypeError, AttributeError)


def pair_settings(manifest):
    """What both runs of a Gazebo pair must share; ros_pair.verify_pair checks the same.

    Raises KeyError (or TypeError) for a manifest without the fields the Gazebo
    runner writes, for example a mock run.
    """
    policy = dict(manifest["policy"])
    policy.pop("mode", None)
    settings = {key: manifest[key] for key in PAIR_SETTINGS}
    settings["policy"] = policy
    settings["people"] = (manifest.get("people") or {}).get("walkers")
    settings["delivery_window_s"] = round(
        manifest["limit_seconds"] - (manifest["ready_at"] - manifest["started_at"]), 6)
    return settings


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
    rows = []
    for request in requests.values():
        end = request["terminal_at"]
        observed_end = end if end is not None else (cutoff if cutoff is not None else last)
        elapsed = observed_end - request["created_at"]
        rows.append(dict(**identity, **request, observed_seconds=elapsed,
                         completion_seconds=elapsed if request["state"] == "DELIVERED" else None))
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
    return summary, rows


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


def aggregate(summaries):
    """One row per setting and policy: the number of runs, then statistics of each compared metric."""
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
        rows.append(row)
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
    return [f"aggregate.csv row {', '.join(f'{k}={v}' for k, v in zip(AGGREGATE_KEYS, group))} mixes runs "
            f"from code versions {', '.join(sorted(found))}; run metrics on one version's outputs"
            for group, found in sorted(versions.items(), key=lambda item: sort_key(item[0]))
            if len(found) > 1]


def paired_differences(summaries, settings=None):
    """Adaptive minus fixed_order for each complete pair, then mean, sd and n per setting.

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
        pairs.setdefault(tuple(fixed[key] for key in SETTING), []).append(row)
    rows = []
    for setting in sorted(pairs, key=sort_key):
        rows.extend(pairs[setting])
        stats = {metric: describe([row[metric + "_difference"] for row in pairs[setting]])
                 for metric in COMPARED}
        for name in ("mean", "sd", "n"):
            rows.append(dict(row_type=name, **dict(zip(SETTING, setting)), pair_id="",
                             **{metric + "_difference": stats[metric][name] for metric in COMPARED}))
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path(__file__).resolve().parent / "outputs")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent / "results")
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
              "observed_seconds", "completion_seconds"]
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
              ["row_type", *SETTING, "pair_id", *(metric + "_difference" for metric in COMPARED)],
              differences)
    pairs = sum(row["row_type"] == "pair" for row in differences)
    print(f"Valid runs: {len(summaries)}, excluded: {len(excluded)}, requests: {len(requests)}, "
          f"complete pairs: {pairs} -> {args.output.resolve()}")


if __name__ == "__main__":
    main()
