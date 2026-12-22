"""The owner's stop key: any key, read by its own thread, so that it works while the loop is busy."""
import os
import select
import threading
import time


class StopKey:
    """``fd``: a terminal. ``on_press`` runs in this thread at once; ``pressed`` is the time of the first key."""

    def __init__(self, fd, on_press=None, clock=time.monotonic):
        self.fd, self.on_press, self.clock = fd, on_press, clock
        self.pressed = None
        self.old = None
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._watch, name="stop-key", daemon=True)

    def __enter__(self):
        import termios
        import tty
        if not os.isatty(self.fd):
            raise RuntimeError("The stop key needs a terminal")
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)                      # single keys, Ctrl-C still works
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.thread.start()
        return self

    def _watch(self):
        while not self.done.is_set():
            if select.select([self.fd], [], [], .05)[0]:
                try:
                    key = os.read(self.fd, 64)
                except OSError:
                    key = b""                       # the terminal went away: treat it as a stop
                if self.pressed is None:
                    self.pressed = self.clock()
                    if self.on_press:
                        self.on_press()
                if not key:
                    return

    def __exit__(self, *_):
        import termios
        self.done.set()
        self.thread.join(1.)
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
