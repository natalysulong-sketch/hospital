import json, os, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from runner import Runner

HERE = os.path.dirname(os.path.abspath(__file__))
EXPERIMENTS = ("servo_rgb", "line", "avoid", "tcp", "slalom", "hospital", "patrol", "delivery")

# Most experiments are python2 scripts. The hospital mission is a python3 package
# (real Enum/type hints; OpenCV is available in python3 on the Pi), so it opts in
# to a different interpreter here. Everything else keeps the original behaviour.
INTERPRETER = {"hospital": "python3"}


def default_command_for(name):
    # Server runs as root (sudo python3 server.py), so no per-command sudo.
    if name not in EXPERIMENTS:
        return None
    interpreter = INTERPRETER.get(name, "python2")
    return [interpreter, "-u", os.path.join(HERE, "webui_%s.py" % name)]


def make_server(port, log_path, command_for=default_command_for):
    runner = Runner(command_for, log_path)

    class Handler(BaseHTTPRequestHandler):
        def _json(self, code, obj):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/status":
                self._json(200, runner.status())
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            if self.path.startswith("/run/"):
                name = self.path[len("/run/"):]
                if name not in EXPERIMENTS:
                    return self._json(404, {"error": "unknown experiment"})
                # free the GPIO from the mobile-app controller first
                os.system("pkill -x bluetooth_contro >/dev/null 2>&1 || "
                          "sudo pkill -x bluetooth_contro >/dev/null 2>&1")
                ok, err = runner.start(name)
                if not ok and err == "busy":
                    return self._json(409, {"error": "busy"})
                if not ok:
                    return self._json(400, {"error": err})
                return self._json(200, {"running": name})
            elif self.path == "/stop":
                runner.stop()
                return self._json(200, {"running": None})
            else:
                self._json(404, {"error": "not found"})

        def log_message(self, *a):
            pass  # quiet

    return ThreadingHTTPServer(("0.0.0.0", port), Handler)


def main():
    log_path = os.path.join(HERE, "run.log")
    try:
        httpd = make_server(8000, log_path)
    except OSError as e:
        print("Could not bind :8000 (%s). Is the server already running?" % e)
        sys.exit(1)
    print("Car control panel on http://0.0.0.0:8000  (open http://192.168.50.1:8000)")
    httpd.serve_forever()


if __name__ == "__main__":
    main()
