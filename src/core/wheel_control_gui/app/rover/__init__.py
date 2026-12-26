"""Interplanetar rover control -- one package, one job per module.

    protocol.py    CAN protocol codec (frames in, replies out)
    config.py      configuration dataclasses, bindings, config.local.json
    kinematics.py  module solvers for every drive mode
    transport.py   SocketCAN bus, candump logger, backend selection
    sim.py         simulated bus and motors (--sim)
    canlink.py     `ip link` management (non-interactive sudo)
    system.py      sudo: ask once at start-up, never block afterwards
    preflight.py   start-up checks run by main.py before anything else
    state.py       motor / module / command / test-bench records
    rc.py          SIYI handset: Pixhawk MAVLink reader + channel mapper
    controller.py  control loop, safety chain, motor management
    api.py         HTTP + WebSocket API, serves web/
    web/           the GUI: index.html, style.css, app.js
    selftest.py    `python3 main.py --self-test`

Entry point: main.py, one level up.
"""
