"""CLI renderer. It never remediates or changes the observed system."""

import argparse
import json
import sys

sys.dont_write_bytecode = True

from robot_ops.inspection import InspectionError, Inspector, error_report


class SafeParser(argparse.ArgumentParser):
    def error(self, message):
        # argparse's ordinary error includes arbitrary user-supplied arguments.
        raise InspectionError('INVALID_ARGUMENTS')


def main(argv=None, inspector=None, stdout=None, stderr=None):
    stdout = stdout if stdout is not None else sys.stdout
    stderr = stderr if stderr is not None else sys.stderr
    args = list(sys.argv[1:] if argv is None else argv)
    parser = SafeParser(description='Passive robot observations only; no startup, hardware access or remediation.')
    sub = parser.add_subparsers(dest='command', required=True, parser_class=SafeParser)
    for command in ('doctor', 'status', 'plan'):
        child = sub.add_parser(command, help={
            'doctor': 'Inspect known prerequisites and evidence limitations.',
            'status': 'Summarize observed capabilities without claiming readiness.',
            'plan': 'Describe review gates only; execute no plan actions.'}[command])
        child.add_argument('--json', action='store_true', help='Emit schema version 1.0 JSON.')
        child.add_argument('--profile', default=None, help='Observation-only profile name (default: observation).')
    options = None
    try:
        options = parser.parse_args(args)
        report = (inspector if inspector is not None else Inspector()).inspect(options.command, options.profile)
    except InspectionError as exc:
        code = exc.args[0] if exc.args and exc.args[0] in (
            'INVALID_ARGUMENTS', 'INVALID_PROFILES', 'UNKNOWN_PROFILE', 'INVALID_COMMAND') else 'INSPECTION_REJECTED'
        report = error_report(code, options.command if options else 'status')
        print('robot-ops: ' + code + '; use --help or review the profile file.', file=stderr)
    except Exception:
        # Keep unexpected exception text/tracebacks out of operational output.
        report = error_report('INTERNAL_INSPECTION_ERROR', options.command if options else 'status')
        report['exit_code'] = 70
        print('robot-ops: INTERNAL_INSPECTION_ERROR; no remediation attempted.', file=stderr)
    if '--json' in args:
        print(json.dumps(report, sort_keys=True, allow_nan=False), file=stdout)
    else:
        print('robot-ops {command}: {overall_status} (profile={profile})'.format(**report), file=stdout)
        for capability in report['capabilities']:
            print('  {name}: {status} [{requirement}]'.format(**capability), file=stdout)
        if options is not None and options.command == 'doctor':
            for evidence in report['evidence']:
                print('  {check_id}: {status}'.format(**evidence), file=stdout)
        for step in report['plan']:
            print('  review {order}: {action}'.format(**step), file=stdout)
        for warning in report['warnings']:
            print('  warning: ' + warning, file=stdout)
        print('PASS names a check only; physical and authenticated Backend readiness are unverified.', file=stdout)
    if report['exit_code'] in (1, 2, 3):
        print('robot-ops: ' + report['overall_status'] + '; inspect evidence; no remediation attempted.', file=stderr)
    return report['exit_code']


if __name__ == '__main__':
    sys.exit(main())
