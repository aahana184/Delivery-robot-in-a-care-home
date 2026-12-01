"""Scenario world events in Gazebo, run theough the gz command-line tool."""
import subprocess

GZ_TIMEOUT_MS = 3000


def remove_model_command(world, model):
    return ['gz', 'service', '-s', f'/world/{world}/remove',
            '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
            '--timeout', str(GZ_TIMEOUT_MS),
            '--req', f'name: "{model}" type: MODEL']


def remove_model(world, model):
    """Return (ok, detail), ok is True only if Gazebo confirms the removal."""
    try:
        result = subprocess.run(remove_model_command(world, model), capture_output=True,
                                text=True, timeout=GZ_TIMEOUT_MS / 1000 + 2)
    except (OSError, subprocess.TimeoutExpired) as error:
        return False, str(error)
    output = (result.stdout + result.stderr).strip()
    return result.returncode == 0 and 'data: true' in output, output
    