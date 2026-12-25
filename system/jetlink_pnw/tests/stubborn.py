"""For test_lock.py: a process that does not end when manager asks."""
import signal
import time


def main():
  signal.signal(signal.SIGINT, signal.SIG_IGN)
  time.sleep(60)
