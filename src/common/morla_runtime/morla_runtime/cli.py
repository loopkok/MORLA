"""A non-activating runtime launcher for compiled snapshots."""
import argparse
import json
import signal
import sys
import time
from pathlib import Path
from .session import RuntimeSession


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('resolved', nargs='?', help='Compiled resolved_system.json')
    parser.add_argument('--log-dir',default=None,help='Run diagnostic root (independent of dataset recording)')
    parser.add_argument('--inputs', action='store_true', help='Connect selected input components through the shared binding host')
    parser.add_argument('--once', action='store_true', help='Start disarmed, report, then stop')
    parser.add_argument('--preflight', action='store_true', help='Report installed backend metadata without connecting')
    parser.add_argument('--models', action='store_true', help='List statically declared robot models')
    parser.add_argument('--model-id', help='Filter --models by model ID')
    parser.add_argument('--model-format', choices=('urdf', 'mjcf'), help='Filter --models by format')
    parser.add_argument('--model-package', help='Filter --models by resource package')
    parser.add_argument('--model-plugin', help='Filter --models by plugin ID, optionally with @version')
    args = parser.parse_args(argv)
    if args.models:
        from morla_core.plugins.models import model_catalog
        from morla_core.plugins.registry import default_catalog
        report = model_catalog(default_catalog())
        report['models'] = [
            row for row in report['models']
            if (not args.model_id or row['model_id'] == args.model_id)
            and (not args.model_format or row['format'] == args.model_format)
            and (not args.model_package or row['package'] == args.model_package)
            and (not args.model_plugin or any(
                args.model_plugin in (plugin, plugin.split('@', 1)[0]) for plugin in row['plugins']))
        ]
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0
    if args.resolved is None:
        parser.error('resolved is required unless --models is specified')
    runtime = None
    started = False
    host = None
    try:
        runtime = RuntimeSession(json.loads(Path(args.resolved).read_text()),diagnostic_root=args.log_dir)
        if args.preflight:
            report = runtime.preflight()
            print(json.dumps(report, ensure_ascii=False), flush=True)
            return 0 if report['ready'] else 2
        if args.inputs:
            from morla_input.adapters.ingress import InputIngressAdapter
            runtime.adapters.update({key:InputIngressAdapter(instance,runtime.clock)
                for key,instance in runtime.instances.items() if instance['kind']=='input'})
        runtime.start()
        started = True
        if args.inputs:
            from morla_teleop.session import ControlHost
            host=ControlHost(runtime)
            host.connect()
        print(json.dumps(runtime.state(), ensure_ascii=False), flush=True)
        if not args.once:
            def interrupt(*_):
                raise KeyboardInterrupt
            signal.signal(signal.SIGTERM, interrupt)
            while True:
                runtime.tick()
                time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(json.dumps({'ok': False, 'error_code': str(exc).split(':', 1)[0], 'error': str(exc)},
                         ensure_ascii=False), file=sys.stderr, flush=True)
        return 2
    finally:
        if host is not None: host.close()
        if runtime is not None and started:
            runtime.stop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
