"""The owner's stop key: any key, read by its own thread, so that it works while the loop is busy.

Any key means any key: while this is active, Ctrl-C, Ctrl-Z, Ctrl-S and Ctrl-\\ are keys like the others and stop the arm, instead of
ending, freezing or silencing the program that has to do it. ``wait`` makes one exception: the next Enter alone means "go on"."""
import os
import select
import threading
import time

ENTER = (b"\n", b"\r")


class StopKey:
    """``fd``: a terminal. ``on_press`` runs in this thread at once; ``pressed`` is the time of the first key."""

    def __init__(self, fd, on_press=None, clock=time.monotonic):
        self.fd, self.on_press, self.clock = fd, on_press, clock
        self.pressed = None
        self.old = None
        self.waiting, self.enter = False, threading.Event()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._watch, name="stop-key", daemon=True)

    def wait(self):
        """From now on one Enter sets ``enter`` and stops nothing. The one after it stops the arm again, as every other key does."""
        self.enter.clear()
        self.waiting = True

    def __enter__(self):
        import termios
        if not os.isatty(self.fd):
            raise RuntimeError("The stop key needs a terminal")
        self.old = termios.tcgetattr(self.fd)
        new = termios.tcgetattr(self.fd)
        new[0] &= ~(termios.IXON | termios.IXOFF | termios.BRKINT)
        new[3] &= ~(termios.ICANON | termios.ECHO | termios.ISIG | termios.IEXTEN)
        new[6][termios.VMIN], new[6][termios.VTIME] = 1, 0
        termios.tcsetattr(self.fd, termios.TCSAFLUSH, new)      # what was typed before counts for nothing
        self.thread.start()
        return self

    def _watch(self):
        while not self.done.is_set():
            if select.select([self.fd], [], [], .05)[0]:
                try:
                    key = os.read(self.fd, 64)
                except OSError:
                    key = b""                       # the terminal went away: treat it as a stop
                if self.waiting and key in ENTER:
                    self.waiting = False
                    self.enter.set()
                    continue
                if self.pressed is None:
                    self.pressed = self.clock()
                if self.on_press:
                    self.on_press()                 # at every key: the first torque-off may have been lost
                if not key:
                    return

    def __exit__(self, *_):
        import termios
        self.done.set()
        self.thread.join(1.)
        try:
            termios.tcsetattr(self.fd, termios.TCSAFLUSH, self.old)     # a key pressed twice must not answer the next question
        except termios.error:
            pass                                    # no terminal any more
