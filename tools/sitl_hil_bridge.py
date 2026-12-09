#!/usr/bin/env python3
"""Hardware-in-the-Loop (HIL) bridge: real ArduPilot SITL <-> real STM32H753 NavPod.

3-phase deterministic EW spoof/failover test (28 s default):
  Phase 1 (0..8 s)   : Nominal — real SITL ATTITUDE + raw GPS_RAW_INT + body-frame OPTICAL_FLOW
                       Expected: ew_state=0 (Nominal), NIS < 2, LD3 Red OFF.
  Phase 2 (8..18 s)  : Spoof   — +6.0 m/s North GPS velocity spoof injected into GPS_RAW_INT
                       (body-frame OPTICAL_FLOW stays honest).
                       Expected: STM32H753 rotates flow body->NED using autopilot yaw, trips
                       ew_state=2 (GpsDenied) in 5 ticks, lights LD3 Red, emits
                       COMMAND_LONG(MAV_CMD_SET_EKF_SOURCE_SET=2) -> forwarded to ArduPilot SITL
                       -> SITL ACKs ACCEPTED (forwarded back to STM32) and switches EKF3 to SRC2.
  Phase 3 (18..28 s) : Recovery — spoof removed
                       Expected: STM32H753 counts 50 clean ticks, turns LD3 Red OFF,
                       emits COMMAND_LONG(42007, param1=1) -> SITL ACKs and switches EKF3 to SRC1.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
import serial
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav2

CMD_SET_EKF_SOURCE_SET = 42007


def set_param_verified(sitl: mavutil.mavfile, name: str, val: float, timeout: float = 2.0) -> bool:
    """Send PARAM_SET and wait for matching PARAM_VALUE confirmation."""
    sitl.mav.param_set_send(
        sitl.target_system,
        sitl.target_component,
        name.encode("ascii"),
        val,
        mavutil.mavlink.MAV_PARAM_TYPE_INT8,
    )
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = sitl.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
        if msg is None:
            continue
        if msg.param_id.rstrip("\x00") == name:
            return True
    return False


def configure_sitl_ekf3(sitl: mavutil.mavfile) -> None:
    """Configure EKF3 SRC2 for OpticalFlow velocity + enable SITL optical flow/rangefinder."""
    params = [
        ("SIM_FLOW_ENABLE", 1.0),
        ("FLOW_TYPE", 10.0),
        ("RNGFND1_TYPE", 100.0),
        ("EK3_SRC2_POSXY", 0.0),   # None (GPS-denied)
        ("EK3_SRC2_VELXY", 5.0),   # OpticalFlow
        ("EK3_SRC2_POSZ", 1.0),    # Baro
        ("EK3_SRC2_VELZ", 0.0),    # None
        ("EK3_SRC2_YAW", 1.0),     # Compass
    ]
    confirmed = []
    for name, val in params:
        ok = set_param_verified(sitl, name, val)
        confirmed.append(f"{name}={'OK' if ok else 'TIMEOUT'}")
    print("[BRIDGE] SITL params: " + ", ".join(confirmed))

    for msgid in (
        mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE,
        mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,
        mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
    ):
        sitl.mav.command_long_send(
            sitl.target_system,
            sitl.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msgid,
            100_000,  # 10 Hz
            0, 0, 0, 0, 0,
        )


def main() -> int:
    ap = argparse.ArgumentParser(description="NavPod STM32H753 <-> ArduPilot SITL HIL Bridge")
    ap.add_argument("--port", default="/dev/ttyACM0", help="STM32H753 VCP serial port")
    ap.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    ap.add_argument("--sitl", default="tcp:127.0.0.1:5760", help="ArduPilot SITL MAVLink endpoint")
    ap.add_argument("--nominal-s", type=float, default=8.0, help="Nominal phase duration (s)")
    ap.add_argument("--spoof-s", type=float, default=10.0, help="Spoof phase duration (s)")
    ap.add_argument("--recover-s", type=float, default=10.0, help="Recovery phase duration (s)")
    ap.add_argument("--spoof-vx", type=float, default=6.0, help="Injected GPS North velocity spoof (m/s)")
    args = ap.parse_args()

    print(f"[BRIDGE] Connecting to ArduPilot SITL at {args.sitl}...")
    sitl = mavutil.mavlink_connection(args.sitl, source_system=1, source_component=191)
    hb = sitl.wait_heartbeat(timeout=15)
    if hb is None:
        print("[BRIDGE] ERROR: timed out waiting for SITL heartbeat", file=sys.stderr)
        return 1
    print(f"[BRIDGE] SITL connected (sys={sitl.target_system}, comp={sitl.target_component})")
    configure_sitl_ekf3(sitl)

    print(f"[BRIDGE] Opening STM32H753 on {args.port} @ {args.baud} baud...")
    ser = serial.Serial(args.port, args.baud, timeout=0.01)
    ser.reset_input_buffer()

    stm_parser = mav2.MAVLink(None)
    stm_parser.robust_parsing = True
    tx_mav = mav2.MAVLink(None, srcSystem=1, srcComponent=1)

    t0 = time.monotonic()
    t_spoof_start = args.nominal_s
    t_spoof_end = args.nominal_s + args.spoof_s
    t_total = t_spoof_end + args.recover_s

    last_feed = 0.0
    last_status = 0.0
    last_phase = ""
    spoof_inject_t: float | None = None
    stm_trip_t: float | None = None
    sitl_ack_t: float | None = None

    true_vx_ned = 0.0
    true_vy_ned = 0.0
    ap_yaw_rad = 0.0
    metrics: dict[str, float] = {}
    stm_cmds_forwarded = 0
    sitl_acks_ok = 0
    ekf_src_changes: list[str] = []

    print(
        f"[BRIDGE] Running 3-phase HIL test: 0-{t_spoof_start:.0f}s Nominal | "
        f"{t_spoof_start:.0f}-{t_spoof_end:.0f}s Spoof (+{args.spoof_vx:.1f} m/s) | "
        f"{t_spoof_end:.0f}-{t_total:.0f}s Recovery"
    )

    try:
        while True:
            now = time.monotonic()
            elapsed = now - t0
            if elapsed >= t_total:
                break

            if elapsed < t_spoof_start:
                phase = "NOMINAL"
                spoof_vx = 0.0
            elif elapsed < t_spoof_end:
                phase = "SPOOF"
                spoof_vx = args.spoof_vx
                if spoof_inject_t is None:
                    spoof_inject_t = elapsed
            else:
                phase = "RECOVERY"
                spoof_vx = 0.0

            if phase != last_phase:
                print(f"\n=== [{elapsed:5.2f}s] PHASE -> {phase} (spoof_vx={spoof_vx:+.1f} m/s) ===")
                last_phase = phase

            # 1. Drain ArduPilot SITL messages
            while True:
                smsg = sitl.recv_match(blocking=False)
                if smsg is None:
                    break
                stype = smsg.get_type()
                if stype == "ATTITUDE":
                    ap_yaw_rad = smsg.yaw
                elif stype == "GLOBAL_POSITION_INT":
                    true_vx_ned = smsg.vx * 0.01
                    true_vy_ned = smsg.vy * 0.01
                elif stype == "COMMAND_ACK" and smsg.command == CMD_SET_EKF_SOURCE_SET:
                    # Forward SITL's COMMAND_ACK back to STM32 so its retry latch completes!
                    ack_msg = tx_mav.command_ack_encode(
                        command=smsg.command,
                        result=smsg.result,
                    )
                    ser.write(ack_msg.pack(tx_mav))
                    if smsg.result == 0:
                        sitl_acks_ok += 1
                        if sitl_ack_t is None and spoof_inject_t is not None:
                            sitl_ack_t = elapsed
                    print(
                        f"[{elapsed:5.2f}s] [SITL -> STM32 ACK] "
                        f"MAV_CMD_SET_EKF_SOURCE_SET(42007) result={smsg.result}"
                    )
                elif stype == "STATUSTEXT":
                    txt = smsg.text.rstrip("\x00")
                    if "EKF" in txt or "source" in txt.lower():
                        ekf_src_changes.append(txt)
                        print(f"[{elapsed:5.2f}s] [SITL] {txt}")

            # 2. Feed 10 Hz ATTITUDE + body-frame OPTICAL_FLOW + raw GPS_RAW_INT into STM32H753
            if (now - last_feed) >= 0.10:
                last_feed = now
                t_us = int(elapsed * 1_000_000)
                t_ms = int(elapsed * 1000)

                # Rotate true NED velocity into body frame by -ap_yaw_rad (tests STM32 body->NED!)
                cy = math.cos(ap_yaw_rad)
                sy = math.sin(ap_yaw_rad)
                flow_bx = true_vx_ned * cy + true_vy_ned * sy
                flow_by = -true_vx_ned * sy + true_vy_ned * cy

                # Raw GPS velocity = true NED + spoof_vx, encoded as (vel cm/s, cog cdeg)
                gps_vx = true_vx_ned + spoof_vx
                gps_vy = true_vy_ned
                gps_spd = math.hypot(gps_vx, gps_vy)
                gps_cog_deg = (math.degrees(math.atan2(gps_vy, gps_vx)) + 360.0) % 360.0

                att_msg = tx_mav.attitude_encode(
                    time_boot_ms=t_ms, roll=0.0, pitch=0.0, yaw=ap_yaw_rad,
                    rollspeed=0.0, pitchspeed=0.0, yawspeed=0.0,
                )
                of_msg = tx_mav.optical_flow_encode(
                    time_usec=t_us, sensor_id=0, flow_x=0, flow_y=0,
                    flow_comp_m_x=flow_bx, flow_comp_m_y=flow_by,
                    quality=220, ground_distance=5.0,
                )
                gps_msg = tx_mav.gps_raw_int_encode(
                    time_usec=t_us, fix_type=3, lat=340522000, lon=-1182437000,
                    alt=100000, eph=90, epv=120,
                    vel=int(round(gps_spd * 100.0)),
                    cog=int(round(gps_cog_deg * 100.0)),
                    satellites_visible=12,
                )
                ser.write(att_msg.pack(tx_mav) + of_msg.pack(tx_mav) + gps_msg.pack(tx_mav))

            # 3. Drain real STM32H753 telemetry & forward STM32 COMMAND_LONG -> SITL
            chunk = ser.read(256)
            for b in chunk:
                m = stm_parser.parse_char(bytes([b]))
                if m is None:
                    continue
                mtype = m.get_type()
                if mtype == "STATUSTEXT":
                    print(f"[{elapsed:5.2f}s] [STM32] {m.text.rstrip(chr(0))}")
                elif mtype == "NAMED_VALUE_FLOAT":
                    metrics[m.name.rstrip("\x00")] = m.value
                elif mtype == "COMMAND_LONG" and m.command == CMD_SET_EKF_SOURCE_SET:
                    src = int(round(m.param1))
                    stm_cmds_forwarded += 1
                    if stm_trip_t is None and src == 2 and spoof_inject_t is not None:
                        stm_trip_t = elapsed
                    print(
                        f"[{elapsed:5.2f}s] [STM32 -> SITL] COMMAND_LONG(MAV_CMD_SET_EKF_SOURCE_SET, "
                        f"param1={src}, confirm={m.confirmation})"
                    )
                    sitl.mav.command_long_send(
                        sitl.target_system,
                        sitl.target_component,
                        CMD_SET_EKF_SOURCE_SET,
                        m.confirmation,
                        m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7,
                    )

            # 4. Periodic 1 Hz status line
            if (now - last_status) >= 1.0:
                last_status = now
                print(
                    f"[{elapsed:5.2f}s] {phase:8s} | ew_state={metrics.get('ew_state', -1):.0f} "
                    f"ew_nis={metrics.get('ew_nis', 0.0):6.2f} "
                    f"spoof_us={metrics.get('spoof_us', 0.0):5.2f} "
                    f"rx={metrics.get('rx_frames', 0.0):.0f} "
                    f"rx_ovr={metrics.get('rx_ovr', 0.0):.0f} "
                    f"spi_avg={metrics.get('spi_avg_us', 0.0):.2f}us "
                    f"dr_wcet={metrics.get('dr_wcet_us', 0.0):.2f}us"
                )
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()

    print("\n=== HIL SUMMARY ===")
    print(f"STM32 EKF_SOURCE_SET commands forwarded : {stm_cmds_forwarded}")
    print(f"ArduPilot SITL ACCEPTED ACKs (res==0)   : {sitl_acks_ok}")
    print(f"ArduPilot SITL EKF status transitions   : {len(ekf_src_changes)}")
    if spoof_inject_t is not None and stm_trip_t is not None:
        print(f"Spoof inject -> STM32 trip latency      : {(stm_trip_t - spoof_inject_t)*1000:.1f} ms")
    if spoof_inject_t is not None and sitl_ack_t is not None:
        print(f"Spoof inject -> SITL EKF3 ACK latency   : {(sitl_ack_t - spoof_inject_t)*1000:.1f} ms")
    print(f"Final STM32 metrics                     : {metrics}")
    return 0 if (stm_cmds_forwarded >= 2 and sitl_acks_ok >= 2) else 1


if __name__ == "__main__":
    sys.exit(main())
