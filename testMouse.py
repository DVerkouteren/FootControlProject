#!/usr/bin/env python2
import os
import struct
from select import select

# Replace these with your actual event file paths
mouse1_path = '/dev/input/event16' #Nuvoton HID Mouse
mouse2_path = '/dev/input/event11'

# Open devices
mouse1 = os.open(mouse1_path, os.O_RDONLY)
mouse2 = os.open(mouse2_path, os.O_RDONLY)

devices = {mouse1: mouse1_path, mouse2: mouse2_path}

# Linux input_event struct format (timeval + type + code + value)
FORMAT = 'llHHI'  # long, long, unsigned short, unsigned short, unsigned int
EVENT_SIZE = struct.calcsize(FORMAT)

print("Reading raw data from:\n  {}\n  {}".format(mouse1_path, mouse2_path))

while True:
    # Wait until data is available on either device
    r, w, x = select(devices.keys(), [], [])
    for fd in r:
        event = os.read(fd, EVENT_SIZE)
        if event:
            tv_sec, tv_usec, ev_type, code, value = struct.unpack(FORMAT, event)

            if ev_type == 2:  # EV_REL (relative movement)
                if code == 0:  # REL_X
                    print("{}: Move X: {}".format(devices[fd], value))
                elif code == 1:  # REL_Y
                    print("{}: Move Y: {}".format(devices[fd], value))

            elif ev_type == 1:  # EV_KEY (button event)
                print("{}: Button code {} value {}".format(devices[fd], code, value))
