"""Writes real pymavlink frames for test_mavlink_min.cpp. With --check it decodes cmd.bin, the frame the firmware sends."""
import os, sys
os.environ["MAVLINK20"] = "1"
from pymavlink.dialects.v20 import ardupilotmega as m
mav = m.MAVLink(None, srcSystem=1, srcComponent=1)
if "--check" in sys.argv:
    msg = mav.parse_buffer(open("cmd.bin", "rb").read())[0]
    assert msg.get_type() == "COMMAND_LONG" and msg.command == 511 and msg.param1 == 32 and abs(msg.param2 - 40000) < 1
    assert msg.target_system == 1 and msg.target_component == 1 and msg.get_srcComponent() == 191
    print("pymavlink accepts:", msg); sys.exit()
w = sys.stdout.buffer.write
att = mav.attitude_encode(1000, 0.1, -0.2, 1.25, 0, 0, 0.3).pack(mav)
w(b"\x00\x12noise" + att)
w(att[:20] + bytes([att[20] ^ 0xFF]) + att[21:])                       # corrupted copy, must be dropped
w(mav.local_position_ned_encode(1010, 1.5, 0.0, 0.0, 0, 0, 0).pack(mav))   # trailing zeros are cut by MAVLink v2
w(mav.local_position_ned_encode(0, 0, 0, 0, 0, 0, 0).pack(mav))
w(mav.vfr_hud_encode(0, 0, 0, 0, 0, 0).pack(mav))                      # not used, skipped
w(mav.rc_channels_encode(1020, 16, *([1500] * 5 + [1900] + [1500] * 12), 200).pack(mav))
w(mav.distance_sensor_encode(1030, 2, 800, 123, 0, 0, 25, 0).pack(mav))
w(mav.heartbeat_encode(2, 3, 0x81 | 0x80, 5, 4).pack(mav))
