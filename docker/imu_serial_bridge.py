"""Forward the Mac serial device to a PTY in the Compose ROS container."""

import argparse
import os
from pathlib import Path
import select
import subprocess

import serial


def bridge(device, baud):
    port = serial.Serial(baudrate=baud, timeout=0.2, write_timeout=2, exclusive=True)
    port.port = device
    port.dtr = False
    port.rts = False
    repo_root = Path(__file__).resolve().parent.parent
    command = [
        'docker', 'compose', 'exec', '-T', 'ros', 'socat', 'STDIO',
        'PTY,link=/tmp/hetra-imu,rawer,wait-slave',
    ]

    with port, subprocess.Popen(
        command, cwd=repo_root, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        start_new_session=True,
    ) as relay:
        print(f'Bridging {device} at {baud} baud to /tmp/hetra-imu in ros', flush=True)
        try:
            while True:
                readable, _, _ = select.select([port.fileno(), relay.stdout], [], [])
                if relay.stdout in readable:
                    data = os.read(relay.stdout.fileno(), 4096)
                    if not data:
                        return relay.wait()
                    port.write(data)
                if port.fileno() in readable:
                    data = port.read(port.in_waiting or 1)
                    if data:
                        relay.stdin.write(data)
                        relay.stdin.flush()
        finally:
            if relay.poll() is None:
                relay.terminate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('device', help='Mac serial port, such as /dev/cu.usbserial-0001')
    parser.add_argument('--baud', type=int, default=115200)
    args = parser.parse_args()
    try:
        return bridge(args.device, args.baud)
    except KeyboardInterrupt:
        return 0
    except (OSError, serial.SerialException) as error:
        parser.exit(1, f'IMU serial bridge failed: {error}\n')


if __name__ == '__main__':
    raise SystemExit(main())
