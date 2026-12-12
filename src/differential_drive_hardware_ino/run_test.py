#!/usr/bin/env python3
"""
run_test.py - runs one hardware test on the ESP32 and saves the log as CSV.

Firmware : full_lower_log.ino (tests T1-T6) or Rpm_calculation.ino (test T0)
Needs    : Python 3 and pyserial  ->  pip install pyserial

Examples
  python run_test.py --port COM5 --test T2 --trial 1 --battery 12.4
  python run_test.py --port /dev/ttyUSB0 --test T4 --trial 1 --battery 12.3 --duration 600
  python run_test.py --port COM5 --test T0 --baud 115200 --trial 1 --battery 12.4

Each run writes  logs/<test>_trial<k>_<date-time>.csv
The first lines of the file start with '#': test name, trial, battery voltage,
notes, every command sent (with its time), and the firmware's own messages
(gyro bias and noise). Then comes the CSV header and one row per 20 ms tick.

Press Ctrl+C at any time: the script sends '0' (stop motors) before it exits.
"""
import argparse, datetime, os, sys, threading, time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing: run  pip install pyserial")

HEADER = ("t_ms,mode,tgt_deg,ekf_deg,odom_deg,imu_deg,x_ekf,y_ekf,x_odom,y_odom,"
          "tgt_rpm_L,tgt_rpm_R,rpm_L,rpm_R,pwm_L,pwm_R,v_b,w_b,P22,slip")

# ---------------------------------------------------------------------------
# Command sequences. Each step is (command, seconds to wait after sending it).
# A command of None only waits. A string starting with '!' is NOT sent: it is
# printed in large letters as an instruction to the operator.
# ---------------------------------------------------------------------------
def t1_sequence():
    """PWM staircase, both wheels together, robot on a stand (wheels in the air)."""
    up = list(range(0, 21)) + list(range(25, 256, 15)) + [255]
    seq = [("!Robot on a stand, wheels OFF the ground", 3)]
    for p in up:                              # rising: finds breakaway PWM
        seq.append((f"p{p},{p}", 3.0))
    for p in reversed(up):                    # falling: finds the stall PWM
        seq.append((f"p{p},{p}", 3.0))
    seq.append(("0", 1.0))
    return seq

SEQUENCES = {
    "T0": [  # M vs T vs M/T, Rpm_calculation.ino, left motor only, wheel in the air
        ("!Rpm_calculation.ino flashed, LEFT wheel in the air", 3),
        ("12", 8), ("30", 8), ("80", 8), ("160", 8), ("255", 8), ("0", 2)],
    "T1": None,  # built by t1_sequence()
    "T2": [  # wheel-speed steps, inner PI loop only, robot on the floor, 2 m clear
        ("!Robot on the floor, 2 m clear in front", 3),
        ("z", 1), ("r10", 3), ("r31.2", 4), ("r46.8", 4), ("0", 2)],
    "T3": [  # side push while driving straight
        ("!Robot on the floor on the tape line, facing along it", 3),
        ("z", 1), ("v0.15,0.0", 2.5),
        ("!PUSH THE FRONT CORNER SIDEWAYS NOW (one firm push, then let go)", 4.5),
        ("0", 2)],
    "T4": [  # stationary drift; duration replaced by --duration
        ("!Robot still on the floor. Do not touch it.", 2),
        ("z", 1), (None, 120)],
    "T4b": [  # stopped robot rotated by hand: fast vs slow
        ("!Robot stopped. You will lift it slightly and rotate it in the air.", 3),
        ("z", 2), (None, 5),
        ("!ROTATE 90 deg LEFT QUICKLY (about 1 s), then hold still", 6),
        ("!ROTATE BACK 90 deg SLOWLY (about 20 s, steady)", 25),
        (None, 5)],
    "T5": [  # heading steps
        ("!Robot on the floor, nose on the tape line", 3),
        ("z", 2), ("h90", 5), ("h0", 5), ("h-90", 5), ("h0", 5), ("0", 2)],
    "T6ccw": [  # 1.2 m square, counter-clockwise
        ("!Robot on the start mark, facing along side 1", 3),
        ("z", 2),
        ("v0.15,0.0", 8), ("h90", 4),
        ("v0.15,0.0", 8), ("h180", 4),
        ("v0.15,0.0", 8), ("h-90", 4),
        ("v0.15,0.0", 8), ("h0", 4), ("0", 2),
        ("!MEASURE: x, y offset of the marker from the start mark and heading vs the tape", 1)],
    "T6cw": [  # 1.2 m square, clockwise
        ("!Robot on the start mark, facing along side 1", 3),
        ("z", 2),
        ("v0.15,0.0", 8), ("h-90", 4),
        ("v0.15,0.0", 8), ("h180", 4),
        ("v0.15,0.0", 8), ("h90", 4),
        ("v0.15,0.0", 8), ("h0", 4), ("0", 2),
        ("!MEASURE: x, y offset of the marker from the start mark and heading vs the tape", 1)],
}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="COM5, /dev/ttyUSB0, ...")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--test", required=True, choices=sorted(SEQUENCES))
    ap.add_argument("--trial", type=int, required=True)
    ap.add_argument("--battery", type=float, required=True,
                    help="battery voltage measured just before the run (V)")
    ap.add_argument("--notes", default="", help="floor type, anything unusual")
    ap.add_argument("--duration", type=float, default=None,
                    help="T4 only: logging time in seconds (default 120)")
    ap.add_argument("--wait-boot", type=float, default=12.0,
                    help="seconds to wait after opening the port (ESP32 resets "
                         "and calibrates the gyro; keep the robot still)")
    a = ap.parse_args()

    seq = t1_sequence() if a.test == "T1" else list(SEQUENCES[a.test])
    if a.test == "T4" and a.duration:
        seq[-1] = (None, a.duration)

    os.makedirs("logs", exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join("logs", f"{a.test}_trial{a.trial}_{stamp}.csv")
    f = open(path, "w", buffering=1)
    f.write(f"# test={a.test} trial={a.trial} battery_V={a.battery} "
            f"date={stamp} notes={a.notes}\n")

    ser = serial.serial_for_url(a.port, baudrate=a.baud, timeout=0.2)
    t0 = time.time()
    stop = threading.Event()
    header_written = [False]

    def reader():
        while not stop.is_set():
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode(errors="replace").strip()
            if not line:
                continue
            host_ms = int((time.time() - t0) * 1000)
            if line[0].isdigit() or line[0] == "-":
                if not header_written[0]:
                    f.write("host_ms," + HEADER + "\n")
                    header_written[0] = True
                f.write(f"{host_ms},{line}\n")
            elif ":" in line and "," in line and a.test == "T0":
                # Rpm_calculation.ino prints  PWM_Ref:..,RPM_M:..,RPM_T:..,RPM_MT:..
                parts = [p.split(":", 1) for p in line.split(",")]
                if not header_written[0]:
                    f.write("host_ms," + ",".join(k for k, _ in parts) + "\n")
                    header_written[0] = True
                f.write(f"{host_ms}," + ",".join(v for _, v in parts) + "\n")
            else:
                f.write(f"# fw {host_ms}: {line}\n")
                print("  [firmware]", line)

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    def send(cmd):
        ser.write((cmd + "\n").encode())
        f.write(f"# cmd {int((time.time() - t0) * 1000)} {cmd}\n")
        print(f"  -> {cmd}")

    try:
        print(f"Waiting {a.wait_boot:.0f} s for the ESP32 to boot and calibrate. "
              "Keep the robot STILL.")
        time.sleep(a.wait_boot)
        for cmd, wait in seq:
            if cmd and cmd.startswith("!"):
                print("\n" + "=" * 70 + "\n  " + cmd[1:] + "\n" + "=" * 70)
                f.write(f"# step {int((time.time() - t0) * 1000)} {cmd[1:]}\n")
            elif cmd:
                send(cmd)
            time.sleep(wait)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            send("0")
            time.sleep(0.5)
        finally:
            stop.set()
            th.join(timeout=1)
            ser.close()
            f.close()
    print(f"\nSaved {path}")


if __name__ == "__main__":
    main()
