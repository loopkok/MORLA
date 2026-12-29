"""Standalone M1 read-only probe. Never enables motors or changes board settings."""
import argparse
import json
import time

from morla_core.plugins.registry import default_catalog

from .transport import GaiaHandTransport


def compare_limits(joints, limits):
    result = {}
    for joint in joints:
        name = joint['name']
        finger, number = name.split('_joint_')
        native = limits.get(finger, {}).get('JOINT' + number)
        result[name] = dict(urdf=joint['limits'], sdk=native,
                            delta=None if native is None else
                            [float(x) - y for x, y in zip(native, joint['limits'])])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--side', required=True, choices=['left', 'right'])
    parser.add_argument('--port', required=True)
    parser.add_argument('--connection-mode', choices=['serial', 'slcan'], required=True)
    parser.add_argument('--baudrate', type=int, choices=[230400, 500000, 921600])
    parser.add_argument('--has-main-board', action=argparse.BooleanOptionalAction, required=True)
    parser.add_argument('--samples', type=int, default=100)
    for key in ('slcan-tty-baudrate', 'slcan-arbitration-bitrate', 'slcan-data-bitrate'):
        parser.add_argument('--' + key, type=int)
    args = parser.parse_args()
    if args.connection_mode == 'serial' and not args.baudrate:
        parser.error('serial requires --baudrate')
    descriptor = default_catalog().get('morla.stellarobot.gaiahand20', '1.0.0')
    params = dict(descriptor['defaults'], **{k: v for k, v in vars(args).items() if v is not None})
    transport = GaiaHandTransport(params)
    try:
        limits = transport.hand.get_joint_limits()
        print(json.dumps(dict(side=args.side, port=args.port, limits=limits,
                              comparison=compare_limits(descriptor['joint_variants'][args.side], limits)),
                         allow_nan=False), flush=True)
        start = time.monotonic()
        received = 0
        for i in range(args.samples):
            before = time.monotonic()
            try:
                sample = transport.read()
            except (TimeoutError, ValueError) as exc:
                print(json.dumps(dict(attempt=i+1, error=str(exc))), flush=True)
                time.sleep(max(0, 1 / params['rate_hz'] - (time.monotonic()-before)))
                continue
            received += 1
            now = time.monotonic()
            print(json.dumps(dict(sample, elapsed_s=now-start, read_s=now-before,
                                  mean_hz=received/(now-start)), allow_nan=False), flush=True)
            if not all(sample['fields']['online']):
                raise ConnectionError('Offline motor')
            time.sleep(max(0, 1 / params['rate_hz'] - (now-before)))
        if not received:
            raise ConnectionError('No valid Gaia20 samples')
    finally:
        transport.close()


if __name__ == '__main__':
    main()
