#-*- coding:UTF-8 -*-
# Smart Hospital Medicine Delivery Robot -- WebUI entry point.
#
# This is the file the WebUI framework launches for the "hospital" experiment
# (server.py -> runner.py). It is a thin launcher: all behaviour lives in the
# modular `hospital/` package (see docs/hospital-robot-design.md). Unlike the
# other experiments this one runs under PYTHON 3 (real Enum + type hints; OpenCV
# is available in python3 on the Pi) -- server.py selects the interpreter.
#
# Mission: charging station -> pharmacy (load) -> Room B (camera pickup-confirm)
# -> return home, following a black-tape road network by counting intersections
# and stop boxes, stopping-and-waiting for obstacles the whole way.
from hospital.mission import main

if __name__ == "__main__":
    main()
