"""Local command line for twinlift."""
import argparse
import sqlite3
import sys
from pathlib import Path

from . import demo, inputs, store


class Parser(argparse.ArgumentParser):
    def error(self, message):
        raise inputs.Rejected('INPUT', message)


def parser():
    root = Parser(description='双坠刻度 · 无人曳引缩尺台')
    root.add_argument('--db', required=True, type=Path)
    commands = root.add_subparsers(dest='operation', required=True)
    commands.add_parser('init').add_argument('--seed', type=Path)
    commands.add_parser('demo')
    for op in ('show', 'audit'):
        commands.add_parser(op).add_argument('--scene', required=True)
    for op in inputs.COMMANDS:
        commands.add_parser(op).add_argument('--input', required=True, type=Path)
    return root


def main(argv=None):
    status, args, payload = 0, None, None
    try:
        args = parser().parse_args(argv)
        op = args.operation
        if op == 'init':
            payload = inputs.read(args.seed) if args.seed else None
            if args.seed:
                inputs.seed(payload)
            store.initialize(args.db)
            result = store.create(args.db, payload) if args.seed else dict(operation='init', result='ready', reasons=[])
        elif op == 'demo':
            result = demo.run(args.db)
        elif op in ('show', 'audit'):
            result = getattr(store, op)(args.db, args.scene)
        else:
            payload = inputs.read(args.input)
            result = store.write(args.db, op, payload)
    except inputs.Rejected as exc:
        status, result = 2, exc.result
    except (sqlite3.Error, OSError, ValueError) as exc:
        status, result = 3, dict(error='STORAGE', blocker=str(exc))
    if status and 'version' not in result and isinstance(payload, dict) and isinstance(payload.get('scene'), str):
        try:
            with store.session(args.db, readonly=True) as db:
                result['version'] = store.scene_row(db, payload['scene'])['version']
        except (sqlite3.Error, inputs.Rejected):
            pass
    print(inputs.dump(result))
    return status


if __name__ == '__main__':
    sys.exit(main())
