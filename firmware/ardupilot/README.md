# ArduCopter build for IndoorScan-25

The normal SpeedyBeeF405AIO download has optical flow compiled out, so FLOW_TYPE is missing and Loiter cannot hold position.
Use the build in this folder. It has not been flown or bench tested yet.

- **arducopter-4.6.3-indoorscan25.apj**: ArduCopter 4.6.3 (GPLv3, [source](https://github.com/ArduPilot/ardupilot/tree/Copter-4.6.3)) with extra_hwdef.dat. Uses 901 KB of flash, 98 KB free.
- **extra_hwdef.dat**: the two options changed.
- **indoorscan25_hover.param**: parameters. Every name was checked against the 4.6.3 source.

**Flash:** take the props off, open Mission Planner, *Setup > Install Firmware > Load custom firmware*, pick the .apj. If the board
still runs Betaflight, first flash the ArduPilot bootloader file from firmware.ardupilot.org in DFU mode. Load the
parameters, reboot, load them again, reboot.

**Build it yourself:**

    git clone -b Copter-4.6.3 --recurse-submodules https://github.com/ArduPilot/ardupilot && cd ardupilot
    ./waf configure --board SpeedyBeeF405AIO --extra-hwdef=/path/to/extra_hwdef.dat && ./waf copter

The web builder at custom.ardupilot.org also works: pick 4.6, this board, and turn on Optical Flow and the MAVLink rangefinder.
