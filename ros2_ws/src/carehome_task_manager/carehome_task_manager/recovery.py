"""S3 recovery verdict: was the blocked room delivered after the trolley was removed?

No ROS imports, so the rules can be unit-tested. The ROS node in
s3_recovery_check.py collects the task manager's delivery statuses and the
readiness grant time, then calls evaluate().

All times are run-clock seconds (relative to NavigationOwnership.clock_origin),
the same clock the task manager stamps statuses and events with.
"""

RUN_LIMIT_MARGIN_S = 60.0

TERMINAL = ('DELIVERED', 'FAILED', 'CANCELLED', 'REJECTED', 'ADMISSION_REJECTED')


def last_states(statuses):
    """Map request_id -> (state, timestamp, reason) of its latest status.

    statuses is a list of (request_id, state, timestamp, reason) in arrival order.
    """
    latest = {}
    for request_id, state, timestamp, reason in statuses:
        latest[request_id] = (state, timestamp, reason)
    return latest


def all_finished(statuses, requests):
    latest = last_states(statuses)
    for r in requests:
        if r.request_id not in latest:
            return False
        if latest[r.request_id][0] not in TERMINAL:
            return False
    return True


def run_time_limit(grant_time, request_timeout_s, margin_s=RUN_LIMIT_MARGIN_S):
    """Run-clock time after which the check stops waiting, or None if unknown.

    The task manager gives every request request_timeout_s seconds, counted
    from when it accepts the request. In S3 that is the grant, because every
    request is sent at send_at_s 0. So a healthy run is over by
    grant + request_timeout_s. The margin allows for the last status arriving
    a little late.
    """
    if grant_time is None or request_timeout_s is None:
        return None
    return grant_time + request_timeout_s + margin_s


def past_run_limit(grant_time, request_timeout_s, latest_time, margin_s=RUN_LIMIT_MARGIN_S):
    """True once the latest run-clock time seen is past the run-time limit.

    latest_time is the newest status or ownership timestamp of the run. If the
    limit or the latest time is unknown this is False, and only the
    wall-clock backstop can stop the check.
    """
    limit = run_time_limit(grant_time, request_timeout_s, margin_s)
    if limit is None or latest_time is None:
        return False
    return latest_time > limit


def evaluate(statuses, requests, blocked_room, grant_time, clear_after):
    """Return a report dict with 'passed' and a list of 'problems'.

    Passes only if every request ends DELIVERED and each request for the
    blocked room was delivered no earlier than the trolley removal
    (grant time + clear_after).

    The report also gives delivery_order (request ids in the order they were
    first delivered) and room_2_postponed (the blocked room was postponed
    before it was delivered). These two are for the results section only and
    do not change PASS or FAIL. room_2_postponed means the blocked room, even
    if it is not called room_2.
    """
    blocked = [r for r in requests if r.destination_id == blocked_room]
    if not blocked:
        raise ValueError(f'no request in the scenario goes to {blocked_room}')
    latest = last_states(statuses)
    problems = []
    if grant_time is None:
        removal_time = None
        problems.append('no readiness grant event seen, so the removal time is unknown')
    else:
        removal_time = grant_time + clear_after

    for request in requests:
        state = latest.get(request.request_id, (None, None, None))
        if state[0] != 'DELIVERED':
            ended = state[0] or 'with no status'
            reason = f' ({state[2]})' if state[2] else ''
            problems.append(f'{request.request_id} ({request.destination_id}) ended {ended}{reason}, '
                            'not DELIVERED')

    blocked_report = {}
    for request in blocked:
        delivered_at = None
        active_times = []
        postponed_times = []
        for rid, s, t, _ in statuses:
            if rid != request.request_id:
                continue
            if s == 'DELIVERED' and delivered_at is None:
                delivered_at = t
            if s == 'ACTIVE':
                active_times.append(t)
            if s == 'POSTPONED' and delivered_at is None:
                postponed_times.append(t)
        before = None
        after = None
        if removal_time is not None:
            before = len([t for t in active_times if t < removal_time])
            after = len(active_times) - before
            if delivered_at is not None and delivered_at < removal_time:
                problems.append(f'{request.request_id} was delivered at {delivered_at:.1f} s, before the '
                                f'trolley removal at {removal_time:.1f} s: the doorway was not blocked')
        blocked_report[request.request_id] = {
            'delivered_at': delivered_at,
            'attempts_before_removal': before,
            'attempts_after_removal': after,
            'postponed_before_delivery': bool(postponed_times),
        }

    final_states = {}
    for r in requests:
        final_states[r.request_id] = latest.get(r.request_id, (None,))[0]

    # Report only (it never changes PASS or FAIL): the order the requests were
    # first delivered in, and whether the blocked room was postponed first.
    delivered_first = {}
    for rid, s, t, _ in statuses:
        if s == 'DELIVERED' and rid not in delivered_first:
            delivered_first[rid] = t
    by_request = {r.request_id: r for r in requests}
    delivery_order = sorted(delivered_first, key=lambda rid: delivered_first[rid])
    delivery_order = [rid for rid in delivery_order if rid in by_request]

    return {
        'check': 's3_recovery',
        'blocked_room': blocked_room,
        'grant_time': grant_time,
        'removal_time': removal_time,
        'final_states': final_states,
        'blocked_requests': blocked_report,
        'delivery_order': delivery_order,
        'delivery_order_destinations': [by_request[rid].destination_id for rid in delivery_order],
        'room_2_postponed': any(b['postponed_before_delivery'] for b in blocked_report.values()),
        'problems': problems,
        'passed': not problems,
    }