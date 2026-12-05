"""Run matched fixed-order and adaptive experiments with deterministic navigation."""
import argparse
import json
import os
import platform
from collections import deque
from pathlib import Path

from experiments.scenario_input import BLOCKED_ROOMS, ROOM_COSTS, SCENARIO_NAMES, git_provenance, load
from dataclasses import asdict, replace
from uuid import uuid4

from task_manager.core import TaskManager
from task_manager.experiment_logger import ExperimentLogger
from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts
from task_manager.models import CostStatus, DeliveryRequest, NavigationOutcome, PathCost, RequestState
from task_manager.policy import BlockageObservation, BlockageStatus, PolicyConfig


ROOT = Path(__file__).resolve().parents[1]
REQUESTS = (("room_2", 3, 10), ("room_1", 2, 2), ("room_3", 1, 5))
SCENARIOS = {"clear": 0, "blocked-room-2": 55}
# Seconds a clear mock trip takes. The numbered scenarios (S1 to S6) use trip times
# close to clear Gazebo trips, so timings such as the S3 trolley removal at 180 s
# fall at the same point of the run as in Gazebo. (With 5 s trips adaptive used
# up all three Room 2 attempts before the removal, which no Gazebo run shows.)
# The legacy clear and blocked-room-2 controls keep their short 5 s trips.
GAZEBO_LIKE_TRIP_SECONDS = {"room_1": 50, "room_2": 80, "room_3": 145}
LEGACY_TRIP_SECONDS = 5
TERMINAL = {RequestState.DELIVERED, RequestState.FAILED, RequestState.REJECTED, RequestState.CANCELLED}


def run(pair_id, scenario, mode, policy, scenario_input=None, *, output=None):
    if scenario_input is None:
        requests = [DeliveryRequest(room, room, priority, 0) for room, priority, _ in REQUESTS]
        blocked_rooms = {"room_2"}
        block_until = SCENARIOS[scenario]
        run_limit = 180
        world = "legacy_mock"
        trip_seconds = dict.fromkeys(ROOM_COSTS, LEGACY_TRIP_SECONDS)
    else:
        data, requests = scenario_input
        world = data["world"]
        blocked_rooms = set(BLOCKED_ROOMS[world])
        policy = replace(policy, request_timeout_s=data["request_timeout_s"])
        run_limit = max(r.created_at for r in requests) + policy.request_timeout_s
        block_until = data.get("trolley_clear_after_s")
        trip_seconds = dict(GAZEBO_LIKE_TRIP_SECONDS)
    scheduled = deque(requests)
    clock = ManualClock()
    navigation = MockNavigation()
    costs = MockPathCosts({room: PathCost(CostStatus.KNOWN, cost) for room, cost in ROOM_COSTS.items()})
    output = Path(output or os.environ.get("CAREHOME_LOG_DIR") or ROOT / "experiments/outputs")
    logger = ExperimentLogger(output / ("pair-" + pair_id))
    manager = TaskManager(navigation, costs, clock=clock, run_id=f"{pair_id}-{mode}",
                          policy=replace(policy, mode=mode, enforce_adaptive_attempt_timeout=True), logger=logger)
    manager.set_readiness(True, "mock-owner")
    ready_at = clock()
    manifest = {
        "pair_id": pair_id, "run_id": manager.run_id, "scenario": scenario,
        "backend": "deterministic_mock", "policy": asdict(manager.policy),
        "initial_location": "nurse_station", "started_at": manager.events[0]["timestamp"], "ready_at": ready_at,
        "clock": "simulated seconds", "step_seconds": 1, "limit_seconds": run_limit,
        "world": world, "blocked_destinations": sorted(blocked_rooms), "blocked_from": 0, "blocked_until": block_until,
        "clear_travel_seconds": trip_seconds,  # per room
        "seed": None,  # The mock uses no random inputs.
        **git_provenance(ROOT),
        "tool_versions": {"python": platform.python_version()},
        "detector": {"source": "mock-detector", "sample_period_s": 1, "valid_for_s": 2},
        "sent_after_ready_s": {},
        "requests": [{"id": r.request_id, "room": r.destination_id, "priority": r.priority,
                      "cost": ROOM_COSTS[r.destination_id], "created_at": r.created_at}
                     for r in requests],
        "stop_reason": "running",
    }
    manifest_path = manager.logger.path.with_name("manifest.json")
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    while True:
        now = clock()
        while scheduled and scheduled[0].created_at <= now:
            request = scheduled.popleft()
            manifest["sent_after_ready_s"][request.request_id] = now - ready_at
            manager.add(request)
        active = manager.active
        if active:
            blocked = active.destination_id in blocked_rooms and (block_until is None or now < block_until)
            status = BlockageStatus.BLOCKED if blocked else BlockageStatus.PROGRESS
            manager.on_blockage(BlockageObservation(
                manager.run_id, active.attempt_id, active.destination_id, active.ownership_id,
                f"{active.attempt_id}-{now}", now, now + 2, status, source="mock-detector"))
            manager.tick()
            if active.attempt_id in navigation.cancel_requested:
                manager.on_cancel_response(active.attempt_id, True)
                manager.on_result(active.attempt_id, NavigationOutcome.CANCELLED)
            elif not blocked:
                clear_since = max(submitted_at, block_until) if active.destination_id in blocked_rooms else submitted_at
                if now - clear_since >= trip_seconds[active.destination_id]:
                    manager.on_result(active.attempt_id, NavigationOutcome.SUCCEEDED)
        manager.tick()
        if not scheduled and all(manager.state_of(r.request_id) in TERMINAL for r in requests):
            reason = "all_requests_terminal"
            break
        if now >= run_limit:
            reason = "run_limit"
            break
        attempt = manager.dispatch()
        if attempt:
            submitted_at = now
            manager.on_goal_response(attempt.attempt_id, True)
        clock.advance(1)
    if logger.error is not None:
        manifest.update(logging_error=str(logger.error), stop_reason="aborted")
        manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        raise OSError(f"Incomplete experiment log: {logger.path}") from logger.error
    manifest.update(stopped_at=now, stop_reason=reason,
                    final_states={r.request_id: manager.state_of(r.request_id).value for r in requests})
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manager.logger.path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=[*SCENARIOS, *SCENARIO_NAMES], default="blocked-room-2",
                        help="a legacy control (clear, blocked-room-2) or a numbered scenario; s3_60 and "
                             "s3_300 are S3 with the trolley removed after 60 s and 300 s, s7 is an "
                             "urgent request behind a blocked lower-priority room")
    parser.add_argument("--scenario-zip", type=Path, help="Aahana branch archive (before merge)")
    parser.add_argument("--attempt-timeout-s", type=float, default=PolicyConfig().attempt_timeout_s)
    parser.add_argument("--output", type=Path, help="directory for paired logs")
    args = parser.parse_args()
    if args.scenario_zip and args.scenario in SCENARIOS:
        parser.error("--scenario-zip requires a numbered scenario")
    try:
        source = None if args.scenario in SCENARIOS else load(args.scenario, args.scenario_zip, simulate_trolley=True)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))
    pair_id = uuid4().hex
    policy = PolicyConfig(attempt_timeout_s=args.attempt_timeout_s)
    print(f"Scenario: {args.scenario} | Pair: {pair_id}")
    for mode in ("fixed_order", "adaptive"):
        path = run(pair_id, args.scenario, mode, policy, source, output=args.output.resolve() if args.output else None)
        print(f"{mode}: {path}")


if __name__ == "__main__":
    main()
