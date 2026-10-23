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


def main(argv=None, inspector=None, stdout=None, stderr=None, supervisor=None):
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
    child = sub.add_parser('supervise', help='Assess passive ownership/singleton evidence; never recover processes.')
    child.add_argument('--json', action='store_true', help='Emit the separate passive supervision schema 1.0.')
    for command in ('up', 'down', 'bringup-status'):
        child = sub.add_parser(command, help='SB-01 offline plan/passive status only; lifecycle unavailable.')
        child.add_argument('--json', action='store_true', help='Emit the separate simple bringup schema 1.0.')
        selection = child.add_mutually_exclusive_group()
        selection.add_argument('--minimal', action='store_true', help='Select minimal non-motion E2E dependencies.')
        selection.add_argument('--profile', default=None, help='full (default) or minimal; no runtime activation.')
    options = None
    supervision_requested = bool(args and args[0] == 'supervise')
    bringup_requested = bool(args and args[0] in ('up', 'down', 'bringup-status'))
    try:
        options = parser.parse_args(args)
        if options.command == 'supervise':
            from robot_ops.supervision import Supervisor
            report = (supervisor if supervisor is not None else Supervisor()).inspect()
        elif bringup_requested:
            from robot_ops import bringup
            profile = 'minimal' if options.minimal else options.profile if options.profile is not None else 'full'
            report = bringup.inspect(options.command, profile, supervisor=supervisor)
        else:
            report = (inspector if inspector is not None else Inspector()).inspect(options.command, options.profile)
    except InspectionError as exc:
        code = exc.args[0] if exc.args and exc.args[0] in (
            'INVALID_ARGUMENTS', 'INVALID_PROFILES', 'UNKNOWN_PROFILE', 'INVALID_COMMAND') else 'INSPECTION_REJECTED'
        if supervision_requested:
            from robot_ops.supervision import error_report as supervision_error
            report = supervision_error(code)
        elif bringup_requested:
            from robot_ops.bringup import error_report as bringup_error
            report = bringup_error(code, args[0])
        else:
            report = error_report(code, options.command if options else 'status')
        print('robot-ops: ' + code + '; use --help or review the profile file.', file=stderr)
    except Exception:
        # Keep unexpected exception text/tracebacks out of operational output.
        if supervision_requested:
            from robot_ops.supervision import error_report as supervision_error
            report = supervision_error('INTERNAL_INSPECTION_ERROR', 70)
        elif bringup_requested:
            from robot_ops.bringup import error_report as bringup_error
            report = bringup_error('INTERNAL_INSPECTION_ERROR', args[0], exit_code=70)
        else:
            report = error_report('INTERNAL_INSPECTION_ERROR', options.command if options else 'status')
        report['exit_code'] = 70
        print('robot-ops: INTERNAL_INSPECTION_ERROR; no remediation attempted.', file=stderr)
    if '--json' in args:
        print(json.dumps(report, sort_keys=True, allow_nan=False), file=stdout)
    elif report.get('report_kind') == 'simple_bringup':
        print('robot-ops {command}: {overall_status} (profile={profile}); LIVE LIFECYCLE UNAVAILABLE'.format(**report), file=stdout)
        if report['dry_run']:
            print('DRY-RUN dependency review only. No processes started or stopped.', file=stdout)
        for row in report['components']:
            print('  {name}: {status} [{requirement}]; observed={observation_state}; {code}'.format(**row), file=stdout)
            if 'map_selection' in row:
                selected_map = row['map_selection']
                print('    Nav2 map: {docker_map_path}; {status} ({code}); runtime accessibility unverified'.format(
                    **selected_map), file=stdout)
        for row in report['gates']:
            print('  gate {name}: {status}; required_for_profile={required_for_profile}; {code}'.format(**row), file=stdout)
        for code in report['blockers']:
            print('  blocker: ' + code, file=stdout)
        print('FULL_READY=false; MINIMAL_READY=false; BACKEND_COMMAND_READY=false; control_authorized=false', file=stdout)
    elif report.get('report_kind') == 'passive_supervision':
        print('robot-ops supervise: ' + report['overall_status'], file=stdout)
        print('  gateway image: ' + report['image_state'], file=stdout)
        for role, row in report['processes'].items():
            print('  {role}: {state}; count={count}; ownership={ownership}; singleton={singleton}'.format(
                role=role, **row), file=stdout)
        for finding in report['findings']:
            print('  {check_id}: {status} ({code})'.format(**finding), file=stdout)
        print('Command readiness is unverified; no control authority or recovery actions.', file=stdout)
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
