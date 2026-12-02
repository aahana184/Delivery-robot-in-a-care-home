"""Scenario world events in Gazebo, run theough the gz command-line tool."""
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
    result = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True,
                            timeout=LIST_TIMEOUT_S)
    return {line.strip()[2:].strip()for line in result.stdout.splitlines() 
    if line.strip().startswith('- ')}


def remove_model(world, model):
    """Return (ok, detail), ok is True only if the model existed and is now gone.
    
    Gazebo's remove service answers 'data: true' even for a model does 
    not exist, so the world is checked before and after the call.
    """
    try:
        if model not in model_names():
            return False, f'model {model} not found in world {world}'
        result = subprocess.run(remove_model_command(world, model), capture_output=True,
                                text=True, timeout=GZ_TIMEOUT_MS / 1000 + 2)
        output = (result.stdout + result.stderr).strip()
        if result.returncode != 0 or 'data: true' not in output:
            return False, output
        for _ in range(GONE_CHECKS):
            if model not in model_names():
                return True, output
            time.sleep(GONE_INTERVAL_S)
        return False, f'model {model} still in world {world} after removal'
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, str(error)

    