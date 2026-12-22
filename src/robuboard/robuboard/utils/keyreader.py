"""Read keys immediately and restore the terminal with close()."""

import fcntl
import os
import select
import sys
import termios
import tty


class KeyReader:
    """Activate keyboard input on construction; call close() when finished."""

    def __init__(self) -> None:
        self.fd = sys.stdin.fileno()
        self.old_term = termios.tcgetattr(self.fd)
        self.old_flags = fcntl.fcntl(self.fd, fcntl.F_GETFL)
        self._closed = False

        try:
            tty.setraw(self.fd)

            new = termios.tcgetattr(self.fd)
            new[1] |= termios.OPOST | termios.ONLCR  # oflag: \n -> \r\n
            termios.tcsetattr(self.fd, termios.TCSADRAIN, new)

            fcntl.fcntl(self.fd, fcntl.F_SETFL, self.old_flags | os.O_NONBLOCK)
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        """Restore the original terminal settings; repeated calls are safe."""
        if self._closed:
            return
        try:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_term)
        finally:
            fcntl.fcntl(self.fd, fcntl.F_SETFL, self.old_flags)
        self._closed = True

    def __enter__(self) -> 'KeyReader':
        """Keep support for existing with statements without reinitializing."""
        return self

    def __exit__(self, exc_type: object, exc: object, tb: object) -> None:
        self.close()

    def read_available(self) -> str:
        buf = []
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0)
            if not r:
                break
            try:
                data = os.read(self.fd, 1024)
                if not data:
                    break
                buf.append(data.decode("utf-8", errors="ignore"))
            except BlockingIOError:
                break
        return "".join(buf)
