"""A real, signal-aware process to demonstrate independent remote workloads."""
import signal
import sys
import time

running = True

def stop(signum, frame):
    global running
    running = False

signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
name = sys.argv[1]
print(f'MOCK {name} started', flush=True)
tick = 0
while running:
    print(f'MOCK {name} tick={tick} status=healthy', flush=True)
    tick += 1
    time.sleep(1)
print(f'MOCK {name} stopped cleanly', flush=True)
