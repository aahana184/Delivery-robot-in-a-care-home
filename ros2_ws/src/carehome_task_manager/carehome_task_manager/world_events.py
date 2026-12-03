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
    unreachable), so a failed call is never mistaken for an empty world.
    """
    result = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True,
                            timeout=LIST_TIMEOUT_S)
    output = (result.stdout + result.stderr).strip()
    if result.returncode != 0 or 'timed out' in output or 'failed' in output.lower():
        raise RuntimeError(output or f'gz model --list exited with code {result.returncode}')
    return {line.strip()[2:].strip()for line in result.stdout.splitlines() 
            if line.strip().startswith('- ')}


def remove_model(world, model):
    """Return (ok, detail), ok is True only if the model existed and is now gone.
    
    Gazebo's remove service answers 'data: true' even for a model does 
    not exist, so the world is checked before and after the call.
    """
    try:
        try:
            names = model_names()
        except RuntimeError as error:
            return False, f'could not list models in world {world}: {error}'
        if model not in names:
            return False, f'model {model} not found in world {world}'
        result = subprocess.run(remove_model_command(world, model), capture_output=True,
                                text=True, timeout=GZ_TIMEOUT_MS / 1000 + 2)
        output = (result.stdout + result.stderr).strip()
        if result.returncode != 0 or 'data: true' not in output:
            return False, output or 'remove service gave no reply'
        last_error = None
        for _ in range(GONE_CHECKS):
            try:
                if model not in model_names():
                    return True, output
                last_error = f'{model} still in world {world} after removal'
            except RuntimeError as error:
                last_error = f'could not list models in world {world}: {error}'
            time.sleep(GONE_INTERVAL_S)
        return False, last_error
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, str(error)

    