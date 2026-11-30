import os

if os.environ.get('CONCERT_TEST_SSH_A'):
    from tests.integration.conftest import remote_a, remote_b, proxy_a, proxy_b
else:
    collect_ignore = ['test_launcher_live.py']
