"""Run Swift 2.0 wear calibration on the headset, retrying by itself.

Prints one event per line for calibrate-swift.ps1 to speak:
  READY         put the controllers out of sight, attempts start in 10 s
  FORWARD n     attempt n started, look straight ahead
  LOOKDOWN      step 1 passed, look at the trackers
  STILL         step 1 wants the user to stand still
  RETRY reason  this attempt failed, another follows
  OK / GIVEUP reason / ERROR text
Swift allows 5 s for step 2. Its later callbacks can still succeed, so step 1 warnings
(12, 13, 17) do not end an attempt.
"""
import json
import sys
import time
import urllib.request

API = "http://127.0.0.1:%s" % (sys.argv[1] if len(sys.argv) > 1 else "8181")
ATTEMPTS = int(sys.argv[2]) if len(sys.argv) > 2 else 4
READY_S = 10.0  # lit controller rings drown out the tracker lights
ATTEMPT_S = 15.0
WARNINGS = (0, 11, 12, 13, 17)


def call(path, post=False):
    req = urllib.request.Request(API + path, data=b"" if post else None)
    with urllib.request.urlopen(req, timeout=3) as r:
        return json.load(r)


def say(*words):
    print(*words, flush=True)


def attempt():
    """Return 'OK' or the reason this attempt failed."""
    call("/calibrate/start", post=True)
    time.sleep(0.3)  # the worker clears the previous result when it takes the command
    end = time.monotonic() + ATTEMPT_S
    looked = warned = False
    while time.monotonic() < end:
        st = call("/status")
        err = st["wear_calib_err"]
        if st["wear_calib_state"] == 1:
            return "OK"
        if err == 11 and not looked:
            looked = True
            say("LOOKDOWN")
        elif err in (12, 13) and not warned and not looked:
            warned = True
            say("STILL")
        elif err not in WARNINGS:
            return st["wear_calib_err_str"]
        time.sleep(0.1)
    return "timeout"


def main():
    st = call("/status")
    if st["connected_count"] != 3:
        say("ERROR", "%d of 3 trackers connected" % st["connected_count"])
        return 1
    if st["worker_ready"] != 1:
        say("ERROR", "Swift is still starting, try again in a few seconds")
        return 1
    say("READY")
    time.sleep(READY_S)
    for n in range(1, ATTEMPTS + 1):
        say("FORWARD", n)
        time.sleep(2.0)  # time to stand straight before step 1 starts judging
        why = attempt()
        if why == "OK":
            say("OK")
            return 0
        if n < ATTEMPTS:
            say("RETRY", why)
            time.sleep(1.5)
    call("/calibrate/stop", post=True)
    say("GIVEUP", why)
    return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except OSError as e:
        say("ERROR", "Swift tracking is not running (%s)" % e)
        sys.exit(1)
