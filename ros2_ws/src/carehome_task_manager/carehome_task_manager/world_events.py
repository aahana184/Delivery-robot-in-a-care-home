"""Scenario world events in Gazebo, run through the gz command-line tool."""
import subprocess
import time

GZ_TIMEOUT_MS = 3000
LIST_TIMEOUT_S = 10
GONE_CHECKS = 10
GONE_INTERVAL_S = 0.3


def remove_model_command(world, model):
    return ['gz', 'service', '-s', f'/world/{world}/remove',
            '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
            '--timeout', str(GZ_TIMEOUT_MS),
            '--req', f'name: "{model}" type: MODEL']

def model_names():
    """Names of the models in the running world.

    Raises RuntimeError if gz cannot list them (for example the simulator is
    unreachable or the call times out), so a failed call is never mistaken for
    an empty world.
    """
    try:
        result = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True,
                                timeout=LIST_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f'gz model --list gave no answer within {LIST_TIMEOUT_S} s')
    output = (result.stdout + result.stderr).strip()
    if result.returncode != 0 or 'timed out' in output or 'failed' in output.lower():
        raise RuntimeError(output or f'gz model --list exited with code {result.returncode}')
    return {line.strip()[2:].strip() for line in result.stdout.splitlines()
            if line.strip().startswith('- ')}


def remove_model(world, model, state=None):
    """Return (ok, detail). ok is True only if the model is now gone.

    Gazebo's remove service answers 'data: true' even for a model that does
    not exist, so the world is checked before and after the call.

    state is an optional dict that the caller keeps between retries. When the
    remove call has answered 'data: true', remove_model sets
    state['remove_call_ok'] = True, adds one to state['accepted_calls'] and sets
    state['listed_after_accept'] = False; any later listing that still shows the
    model, in this call or a retry, sets it to True. If the 'is it gone?' checks could not
    confirm the removal, the caller retries with the same dict. The model may
    be gone by then, and that counts as success because the earlier call
    worked. Without state, a missing model is always a failure.
    """
    if state is None:
        state = {}
    try:
        try:
            names = model_names()
        except RuntimeError as error:
            return False, f'could not list models in world {world}: {error}'
        if model not in names:
            if state.get('remove_call_ok'):
                return True, f'{model} is already gone from world {world} after an earlier remove call'
            return False, f'model {model} not found in world {world}'
        if state.get('remove_call_ok'):
            state['listed_after_accept'] = True  # an earlier accepted call has not removed it
        result = subprocess.run(remove_model_command(world, model), capture_output=True,
                                text=True, timeout=GZ_TIMEOUT_MS / 1000 + 2)
        output = (result.stdout + result.stderr).strip()
        if result.returncode != 0 or 'data: true' not in output:
            return False, output or 'remove service gave no reply'
        state['remove_call_ok'] = True
        state['accepted_calls'] = state.get('accepted_calls', 0) + 1
        state['listed_after_accept'] = False
        last_error = None
        for _ in range(GONE_CHECKS):
            try:
                if model not in model_names():
                    return True, output
                state['listed_after_accept'] = True
                last_error = f'{model} still in world {world} after removal'
            except RuntimeError as error:
                last_error = f'could not list models in world {world}: {error}'
            time.sleep(GONE_INTERVAL_S)
        return False, last_error
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, str(error)
