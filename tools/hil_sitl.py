"""Private, disposable ArduCopter instance. No connection to a vehicle or existing SITL."""

import hashlib
import math
import socket
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

AP = Path.home() / "ardupilot"
BIN = AP / "build/sitl/bin/arducopter"
DEFAULTS = AP / "Tools/autotest/default_params/copter.parm"
PARAMS = {
    "AHRS_EKF_TYPE": 3,
    "EK3_ENABLE": 1,
    "EK3_SRC_OPTIONS": 0,
    "SIM_FLOW_ENABLE": 1,
    "FLOW_TYPE": 10,
    "RNGFND1_TYPE": 1,
    "RNGFND1_MIN": 0,
    "RNGFND1_MAX": 40,
    "RNGFND1_SCALING": 12.12,
    "RNGFND1_PIN": 0,
    "EK3_SRC1_POSXY": 3,
    "EK3_SRC1_VELXY": 3,
    "EK3_SRC2_POSXY": 0,
    "EK3_SRC2_VELXY": 5,
    "EK3_SRC2_POSZ": 1,
    "EK3_SRC2_VELZ": 0,
    "EK3_SRC2_YAW": 1,
    "SIM_GPS1_HZ": 10,
    "SIM_GPS1_GLTV_X": 0,
    "SIM_GPS1_GLTCH_X": 0,
    "LOG_DISARMED": 1,
}
STREAMS = (
    "ATTITUDE",
    "GPS_RAW_INT",
    "OPTICAL_FLOW",
    "LOCAL_POSITION_NED",
    "EKF_STATUS_REPORT",
    "RANGEFINDER",
)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def wait(link, kind, valid=lambda m: True, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        m = link.recv_match(type=[kind, "STATUSTEXT"], blocking=True, timeout=0.25)
        if m is None or (m.get_srcSystem(), m.get_srcComponent()) != (1, 1):
            continue
        if m.get_type() == "STATUSTEXT":
            print(m.text)
        if m.get_type() == kind and valid(m):
            return m
    raise TimeoutError(kind)


def command(link, cmd, *args):
    link.mav.command_long_send(1, 1, cmd, 0, *args, *([0] * (7 - len(args))))
    ack = wait(link, "COMMAND_ACK", lambda m: m.command == cmd)
    if ack.result:
        raise RuntimeError((cmd, ack.result))


@contextmanager
def hover(folder, log):
    # Use an unused instance; do not write to another simulator's EEPROM.
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", 5930))
    config = folder / "hil.parm"
    config.write_text("".join(f"{k} {v}\n" for k, v in PARAMS.items()))
    log(
        "provenance",
        binary=digest(BIN),
        defaults=digest(DEFAULTS),
        params=PARAMS,
        checkout=subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=AP, text=True
        ).strip(),
    )
    with (folder / "sitl.out").open("x") as out:
        proc = subprocess.Popen(
            [
                BIN,
                "-I17",
                "-S",
                "--model",
                "+",
                "--speedup",
                "6",
                "--defaults",
                f"{DEFAULTS},{config}",
            ],
            cwd=folder,
            stdout=out,
            stderr=subprocess.STDOUT,
        )
        link = None
        try:
            time.sleep(0.6)
            if proc.poll() is not None:
                raise RuntimeError("SITL startup failed")
            link = mavutil.mavlink_connection(
                "tcp:127.0.0.1:5930", source_system=255, source_component=190
            )
            hb = wait(link, "HEARTBEAT", timeout=12)
            if (
                proc.poll() is not None
                or hb.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA
            ):
                raise RuntimeError("unexpected simulator")
            for k, v in PARAMS.items():
                link.mav.param_request_read_send(1, 1, k.encode(), -1)
                actual = wait(
                    link, "PARAM_VALUE", lambda m, key=k: m.param_id == key
                ).param_value
                log("read", name=k, value=actual)
                if not math.isclose(actual, v, abs_tol=1e-5):
                    raise ValueError((k, actual, v))
            for name in STREAMS:
                command(
                    link,
                    mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                    getattr(mav, "MAVLINK_MSG_ID_" + name),
                    100000,
                )
            wait(
                link, "EKF_STATUS_REPORT", lambda m: m.flags & mav.EKF_POS_HORIZ_ABS, 60
            )
            link.mav.param_set_send(1, 1, b"SIM_SPEEDUP", 1, mav.MAV_PARAM_TYPE_REAL32)
            wait(
                link,
                "PARAM_VALUE",
                lambda m: m.param_id == "SIM_SPEEDUP" and m.param_value == 1,
            )
            link.set_mode("GUIDED")
            wait(link, "HEARTBEAT", lambda m: m.custom_mode == 4)
            command(link, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            wait(link, "HEARTBEAT", lambda m: m.base_mode & 128)
            command(link, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 12)
            wait(
                link,
                "LOCAL_POSITION_NED",
                lambda m: m.z < -11.5 and abs(m.vz) < 0.25,
                25,
            )
            for name in STREAMS:
                print(wait(link, name))
            yield link
        finally:
            if link:
                link.close()
            if proc.poll() is None:
                proc.terminate()
            proc.wait(timeout=5)
