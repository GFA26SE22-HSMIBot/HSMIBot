"""Explicit test-only WAIT boundary; pure validation and existing CONDITION code."""

import json

from robot_agent.models import StepResult
from robot_agent.steps.condition import ConditionStep


def _unique_object(pairs):
    value = {}
    for key, child in pairs:
        if key in value:
            raise ValueError('ISOLATED_WAIT_DUPLICATE_JSON_KEY')
        value[key] = child
    return value


def _invalid_constant(value):
    raise ValueError('ISOLATED_WAIT_NONFINITE_JSON')


def decode_request(raw):
    if not isinstance(raw, str) or len(raw) > 32768:
        raise ValueError('ISOLATED_WAIT_REQUEST_LIMIT')
    try:
        if len(raw.encode('utf-8')) > 32768:
            raise ValueError('ISOLATED_WAIT_REQUEST_LIMIT')
        return json.loads(raw, object_pairs_hook=_unique_object,
                          parse_constant=_invalid_constant)
    except (RecursionError, UnicodeError) as exc:
        raise ValueError('ISOLATED_WAIT_MALFORMED_JSON') from exc


def admission_error(request):
    if request.step_type != 'CONDITION' or request.action != 'WAIT':
        return 'ISOLATED_WAIT_ACTION_REJECTED'
    params = request.params
    if not isinstance(params, dict) or set(params) - {'duration_seconds', 'reason'}:
        return 'ISOLATED_WAIT_PARAMS_REJECTED'
    duration = params.get('duration_seconds')
    # Frozen WAIT accepts positive integers: the only allowed integer <= 1 is 1.
    if type(duration) is not int or duration != 1:
        return 'ISOLATED_WAIT_DURATION_MUST_BE_ONE_SECOND'
    reason = params.get('reason', 'DELAY')
    if not isinstance(reason, str) or reason not in ConditionStep.REASONS:
        return 'ISOLATED_WAIT_REASON_REJECTED'
    return None


class WaitOnlyTestStep(ConditionStep):
    """Defense in depth if dispatch is invoked without the ROS admission hook."""

    def execute(self, request, context):
        error = admission_error(request)
        if error is not None:
            return StepResult.failure(request.step_id, error)
        return super().execute(request, context)
