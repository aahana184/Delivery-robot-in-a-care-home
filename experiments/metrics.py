"""Calculate delivery metrics from task-manager event logs using run-clock seconds."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean


TERMINAL = {"DELIVERED", "FAILED", "REJECTED", "CANCELLED"}


def fraction(part, total):
    return part / total if total else None


def calculate(path):
    manifest_path = path.with_name("manifest.json")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
    if manifest.get("logging_error") or manifest.get("stop_reason") in ("running", "aborted"):
        raise ValueError(f"Incomplete run: {manifest.get('logging_error') or manifest['stop_reason']}")
    start = None
    ready = None
    last = None
    requests = {}
    stop = manifest.get("stopped_at")
    limit = manifest.get("limit_seconds")
    deadline = manifest["started_at"] + limit if limit is not None else None
    cutoff = min(t for t in (stop, deadline) if t is not None) if (stop is not None or deadline is not None) else None
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            event = json.loads(line)
            if event["source"] != "task_manager":
                continue
            t = event["timestamp"]
            if cutoff is not None and t > cutoff:
                continue
            if last is not None and t < last:
                raise ValueError("timestamps moved backwards")
            last = t
            details = event["details"]
            kind = event["event_type"]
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
            elif kind == "state_changed" and key in requests:
                state = details["new_state"]
                requests[key].update(state=state, terminal_at=t if state in TERMINAL else None)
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
    return summary, rows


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
    summaries, requests = [], []
    for path in paths:
        try:
            if not json.loads(path.read_text(encoding="utf-8")).get("pair_id"):
                continue
            summary, rows = calculate(path.with_name("events.jsonl"))
        except (OSError, ValueError, KeyError) as exc:
            parser.exit(1, f"Cannot read {path}: {exc}\n")
        summaries.append(summary)
        requests.extend(rows)
    if not summaries:
        parser.exit(1, f"No paired runs under {args.input}\n")
    args.output.mkdir(parents=True, exist_ok=True)
    fields = ["folder", "run_id", "pair_id", "scenario", "policy", "backend", "world", "robot",
              "doorway_look_first", "seed", "request_id",
              "room", "priority", "created_at", "admitted_at", "state", "terminal_at",
              "observed_seconds", "completion_seconds"]
    write_csv(args.output / "requests.csv", fields, requests)
    write_csv(args.output / "summary.csv", list(summaries[0]), summaries)
    print(f"{len(summaries)} runs, {len(requests)} requests -> {args.output.resolve()}")


if __name__ == "__main__":
    main()
