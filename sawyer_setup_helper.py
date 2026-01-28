#!/usr/bin/env python
# -*- coding: utf-8 -*-
# sawyer_setup_helper.py
# Auto-detect and configure Nuvoton HID mice for Sawyer control
# Works with Python 2.7 on Ubuntu

import subprocess, re, os, sys, time

def run(cmd):
    """Run a shell command and return its output."""
    try:
        out = subprocess.check_output(cmd, shell=True)
        return out.decode("utf-8", "ignore")
    except Exception as e:
        print("Command failed: %s" % cmd)
        print(e)
        return ""

def list_xinput():
    print("\nisting input devices (via xinput)...")
    out = run("xinput list")
    print(out)
    return out

def find_nuvoton_ids(xinput_out):
    ids = re.findall(r'Nuvoton HID Mouse.*id=(\d+)', xinput_out)
    if not ids:
        print("No Nuvoton HID Mouse found.")
    else:
        print("Found Nuvoton HID Mouse IDs: %s" % ", ".join(ids))
    return ids

def disable_xinput(ids):
    for i in ids:
        print("Disabling Nuvoton HID Mouse id=%s ..." % i)
        run("xinput disable %s" % i)
    print("Mice disabled as normal pointers.\n")

def find_events():
    print(" Searching for Nuvoton HID Mouse event devices (via evtest)...")
    out = run("sudo evtest")
    lines = out.splitlines()
    events = []
    current = None
    for l in lines:
        if "Nuvoton HID Mouse" in l:
            current = True
        elif current and "/dev/input/event" in l:
            ev = re.search(r'(/dev/input/event\d+)', l)
            if ev:
                events.append(ev.group(1))
            current = None
    if events:
        print("Found event devices: %s" % ", ".join(events))
    else:
        print("⚠️  No Nuvoton HID Mouse events detected.")
    return events

def grant_permissions():
    print("Granting read permission for /dev/input/event* ...")
    run("sudo chmod a+r /dev/input/event*")
    print("✅  Permissions updated.\n")

def main():
    print("=== Sawyer Mouse Setup Helper (Python 2.7) ===\n")

    # Step 1: list devices
    xout = list_xinput()
    ids = find_nuvoton_ids(xout)

    if not ids:
        print("No Nuvoton HID Mouse detected; aborting.")
        sys.exit(1)

    # Step 2: disable them
    disable_xinput(ids)
    grant_permissions()

    # Step 3: detect event paths
    events = find_events()

    print("\n--- Configuration Summary ---")
    for i, ev in enumerate(events):
        print("mouse%d_path = '%s'" % (i+1, ev))
    if len(events) >= 2:
        print("\n✅  Paste these into your control script:")
        print("mouse1_path = '%s'" % events[0])
        print("mouse2_path = '%s'" % events[1])
    print("\nDone.\n")

if __name__ == "__main__":
    main()
