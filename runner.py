import os, signal, subprocess, threading


def _child_preexec():
    # New session so we can signal the whole group.
    os.setsid()
    # The server may run as a background job, which sets SIGINT to SIG_IGN;
    # that disposition is inherited across exec and would make CPython skip
    # installing its KeyboardInterrupt handler -> the script would ignore STOP.
    # SIG_DFL survives exec, so python2 installs its normal handler and the
    # experiment brakes cleanly on SIGINT.
    signal.signal(signal.SIGINT, signal.SIG_DFL)


class Runner:
    """Owns at most one experiment subprocess. Not GPIO-aware."""
    def __init__(self, command_for, log_path):
        self._command_for = command_for   # name -> list[str] | None
        self._log_path = log_path
        self._proc = None
        self._name = None
        self._logf = None
        self._lock = threading.Lock()

    def start(self, name):
        cmd = self._command_for(name)
        if cmd is None:
            return (False, "unknown experiment: %s" % name)
        with self._lock:
            self._reap()
            if self._proc is not None:
                return (False, "busy")
            self._logf = open(self._log_path, "wb")
            # New session so we can signal the whole group (sudo + python2).
            self._proc = subprocess.Popen(
                cmd, stdout=self._logf, stderr=subprocess.STDOUT,
                preexec_fn=_child_preexec)
            self._name = name
            return (True, None)

    def stop(self):
        # Server runs as root, so it owns the child group and can signal it
        # directly. SIGINT to the whole session group reaches the python2
        # experiment -> KeyboardInterrupt -> clean brake.
        with self._lock:
            if self._proc is not None:
                try:
                    os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
                except OSError:
                    pass
        return True

    def status(self):
        with self._lock:
            self._reap()
            running = self._name if self._proc is not None else None
        try:
            with open(self._log_path, "r") as f:
                output = "".join(f.readlines()[-20:])
        except IOError:
            output = ""
        return {"running": running, "output": output}

    def _reap(self):
        if self._proc is not None and self._proc.poll() is not None:
            self._proc = None
            self._name = None
            if self._logf is not None:
                self._logf.close()
                self._logf = None
