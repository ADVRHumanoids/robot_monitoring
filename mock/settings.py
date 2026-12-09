"""Settings shared by the simulated robot and GUI smoke checks."""
import os


def _joint_count():
    value = os.environ.get('MOCK_NUM_JOINTS', '6')
    try:
        count = int(value)
    except ValueError:
        count = 0
    if count < 1:
        raise ValueError(f'MOCK_NUM_JOINTS must be a positive integer (got {value!r})')
    return count


NUM_JOINTS = _joint_count()
