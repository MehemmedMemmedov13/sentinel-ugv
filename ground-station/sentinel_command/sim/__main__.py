"""Run the fake vehicle.

    python -m sentinel_command.sim [--loss 0.2] [--latency 80] [--battery 7.1]
        [--home LAT,LON] [--start-offset E,N] [--gps-hz 1|5] [--gps-cep 2.5] [--cold-start 35]
        [--gps-drop-at 60 --gps-drop-for 20] [--no-gps] [--no-compass] [--uncalibrated] [--seed N]

Without --start-offset the vehicle is in the 6 x 3.2 m room and its first good
GPS fix becomes home. With --start-offset it starts E,N metres from a preset
home (--home, default settings.SIM_HOME) in an open field.
All nav data is flagged "simulated"; the app shows SIMULATED NAV.
"""

from __future__ import annotations

import argparse
import time

from sentinel_command import settings
from sentinel_command.sim.fake_vehicle import FakeVehicle, SimNavConfig, SimServer


def _pair(text: str) -> tuple[float, float]:
    try:
        a, b = (float(x) for x in text.split(","))
    except ValueError as e:
        raise argparse.ArgumentTypeError("expected two numbers like 20,-10") from e
    return a, b


def main() -> None:
    ap = argparse.ArgumentParser(prog="python -m sentinel_command.sim", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--loss", type=float, default=0.0, help="fraction of packets to drop (0..1)")
    ap.add_argument("--latency", type=float, default=0.0, help="one-way latency in ms")
    ap.add_argument("--battery", type=float, default=8.2, help="start voltage")
    ap.add_argument("--port", type=int, default=settings.CONTROL_PORT, help="control port to listen on")
    ap.add_argument("--telemetry-port", type=int, default=settings.TELEMETRY_PORT)
    nav = ap.add_argument_group("navigation (simulated GPS + compass)")
    nav.add_argument("--home", type=_pair, default=settings.SIM_HOME, metavar="LAT,LON",
                     help="GPS reference / preset home")
    nav.add_argument("--start-offset", type=_pair, default=None, metavar="E,N",
                     help="start E,N metres from home in an open field (home preset)")
    nav.add_argument("--gps-hz", type=float, default=settings.SIM_GPS_HZ, choices=(1.0, 5.0))
    nav.add_argument("--gps-cep", type=float, default=settings.SIM_GPS_CEP_M, help="GPS CEP in metres")
    nav.add_argument("--cold-start", type=float, default=settings.SIM_GPS_COLD_START_S,
                     help="seconds without a fix at start")
    nav.add_argument("--gps-drop-at", type=float, default=None, help="GPS dropout starts this many s after start")
    nav.add_argument("--gps-drop-for", type=float, default=20.0, help="dropout length in s")
    nav.add_argument("--no-gps", action="store_true", help="GPS module not detected")
    nav.add_argument("--no-compass", action="store_true", help="compass not detected")
    nav.add_argument("--uncalibrated", action="store_true", help="compass present but not calibrated")
    nav.add_argument("--seed", type=int, default=None, help="random seed (repeatable runs)")
    args = ap.parse_args()

    cfg = SimNavConfig(home_ref=args.home, start_offset=args.start_offset, gps_hz=args.gps_hz,
                       gps_cep_m=args.gps_cep, cold_start_s=args.cold_start, gps_drop_at=args.gps_drop_at,
                       gps_drop_for=args.gps_drop_for if args.gps_drop_at is not None else 0.0,
                       no_gps=args.no_gps, no_compass=args.no_compass, uncalibrated=args.uncalibrated,
                       seed=args.seed)
    vehicle = FakeVehicle(battery_v=args.battery, now=time.monotonic(), nav=cfg)
    server = SimServer(vehicle, control_port=args.port, telemetry_port=args.telemetry_port,
                       loss=args.loss, latency_ms=args.latency, verbose=True, seed=args.seed)
    world = (f"open field, start {args.start_offset[0]:g} E, {args.start_offset[1]:g} N of home"
             if args.start_offset else "6 x 3.2 m room, first good fix becomes home")
    print(f"Fake Sentinel listening on UDP {server.control_port}, telemetry -> sender:{args.telemetry_port} "
          f"(loss {args.loss:.0%}, latency {args.latency:.0f} ms, battery {args.battery:.2f} V).", flush=True)
    print(f"Nav (SIMULATED): {world}; GPS {'off' if args.no_gps else f'{args.gps_hz:g} Hz CEP {args.gps_cep:g} m'}"
          f", cold start {args.cold_start:g} s; compass "
          f"{'off' if args.no_compass else 'uncalibrated' if args.uncalibrated else 'ok'}. Ctrl+C to quit.",
          flush=True)
    try:
        server.run()
    except KeyboardInterrupt:
        pass
    finally:
        server.sock.close()


if __name__ == "__main__":
    main()
