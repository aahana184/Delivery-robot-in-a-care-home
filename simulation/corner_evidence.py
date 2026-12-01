"""Request-correlated controller evidence for the isolated corner diagnostic."""


def controller_states(messages, existing_ids, started):
    states = {}
    for message in messages:
        for entry in message['status_list']:
            info = entry['goal_info']
            uid = bytes(info['goal_id']['uuid']).hex()
            stamp = info['stamp']['sec'] + info['stamp']['nanosec'] / 1e9
            if uid not in existing_ids and stamp >= started:
                states[uid] = entry['status']
    return states


def terminal_controller_state(states):
    # No goal observed is distinct from a goal reaching a terminal result.
    return bool(states) and all(status in (4, 5, 6) for status in states.values())
