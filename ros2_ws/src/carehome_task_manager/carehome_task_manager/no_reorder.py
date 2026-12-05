"""S2 check: people walking in the corridor must not change the delivery order.

Requests should be delivered highest priority first (ties broken by send
time). People may make the robot wait briefly, but no room may be reported
blocked.
"""

from carehome_task_manager.recovery import last_states

DELIVERED = 'DELIVERED'

def expected_order(requests):
    """Request IDs in the order they should be delivered."""
    ranked = sorted(requests, key=lambda r: (-r.priority, r.send_at_s))
    return [r.request_id for r in ranked]


def delivered_order(statuses):
    """Request IDs in the order they first reached DELIVERED."""
    order = []
    for request_id, state, _timestamp, _reason in statuses:
        if state == DELIVERED and request_id not in order:
            order.append(request_id)
    return order


def evaluate(statuses, requests, blocked_rooms):
    """Return a report dict with 'passed' and a list of 'problems'."""
    problems = []
    latest = last_states(statuses)
    for r in requests:
        state = latest.get(r.request_id, (None,))[0]
        if state != DELIVERED:
            problems.append(f'{r.request_id} ended {state}, not DELIVERED')

    expected = expected_order(requests)
    actual = [i for i in delivered_order(statuses) if i in expected]
    if not problems and actual != expected:
        problems.append(f'delivery order {actual} differs from expected {expected}')

    for room in sorted(set(blocked_rooms)):
        problems.append(f'{room} was reported blocked; people should only cause short waits')


    return dict(passed=not problems, problems=problems,
                expected_order=expected, delivered_order=actual)
                