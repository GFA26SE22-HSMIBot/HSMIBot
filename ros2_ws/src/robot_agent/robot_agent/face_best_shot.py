"""Choose the best face frame from a bounded window of recognition results.

Inputs are validated worker results (metadata only, never images), oldest first. The
best shot is the highest quality score among single-face frames that passed the worker's
quality gate, wherever it falls in the window. An identity is reported only when every
accepted frame matched the same person on its own and the worker confirmed it; anything
else stays UNVERIFIED, so a second person in the window is never given the first's name.
"""
from __future__ import annotations

PER_FRAME = ('quality_gate', 'quality', 'frame_match', 'frame_seq', 'camera_stamp')


def _output(result):
    return {k: v for k, v in result.items() if k not in PER_FRAME and k != 'status'}


def _accepted(result):
    return result['face_count'] == 1 and bool((result.get('quality') or {}).get('passed'))


def select_best_shot(results, window_seconds):
    """Step output fields for FACE_RECOGNITION from results collected over one window."""
    if not results:
        raise ValueError('No recognition results to select from')
    latest = results[-1]
    accepted = [r for r in results if _accepted(r)]
    frames = {
        'considered': len(results),
        'accepted': len(accepted),
        'no_face': sum(r['face_count'] == 0 for r in results),
        'multiple_faces': sum(r['face_count'] > 1 for r in results),
        'insufficient_quality': sum(r['face_count'] == 1 and not _accepted(r) for r in results),
    }
    if not latest.get('quality_gate'):
        # A worker without the quality gate: keep the single-result behavior unchanged.
        return {**_output(latest), 'quality_status': 'NOT_ASSESSED', 'best_shot': None,
                'frames': frames, 'selection': None}

    if not accepted:
        singles = [r for r in results if r['face_count'] == 1]
        if singles:
            base, status = singles[-1], 'INSUFFICIENT_QUALITY'
        elif frames['multiple_faces']:
            base = next(r for r in reversed(results) if r['face_count'] > 1)
            status = 'MULTIPLE_FACES'
        else:
            base, status = latest, 'NO_FACE'
        out = _output(base)
        out.update(recognition_status='UNVERIFIED', person_id=None, reason=status)
        rejected = sorted({reason for r in singles
                           for reason in (r.get('quality') or {}).get('reasons', [])})
        return {**out, 'quality_status': status, 'best_shot': None, 'frames': frames,
                'selection': {'method': 'MAX_QUALITY_SCORE', 'window_seconds': window_seconds,
                              'explanation': f'no frame passed the quality gate ({status})',
                              'rejection_reasons': rejected}}

    ranked = sorted(accepted, reverse=True,
                    key=lambda r: (r['quality']['score'], r['quality']['metrics']['face_px']))
    best = ranked[0]
    matches = {r['frame_match'] for r in accepted}
    known_people = {r['candidate_person_id'] for r in accepted if r['frame_match'] == 'KNOWN'}
    confirmed = {(r['recognition_status'], r['person_id']) for r in accepted
                 if r['recognition_status'] in ('KNOWN', 'UNKNOWN')}

    status, person, reason = 'UNVERIFIED', None, best['reason']
    only = next(iter(known_people)) if len(known_people) == 1 else None
    if matches == {'KNOWN'} and only and confirmed == {('KNOWN', only)}:
        status, person, reason = 'KNOWN', only, 'EXPERIMENTAL_TEMPORAL_MATCH'
    elif matches == {'UNKNOWN'} and confirmed == {('UNKNOWN', None)}:
        status, reason = 'UNKNOWN', 'EXPERIMENTAL_TEMPORAL_NONMATCH'
    elif len(known_people) > 1 or {'KNOWN', 'UNKNOWN'} <= matches or len(confirmed) > 1:
        reason = 'IDENTITY_INCONSISTENT'

    out = _output(best)
    out.update(recognition_status=status, person_id=person, reason=reason)
    position = 'the latest' if best is accepted[-1] else 'not the latest'
    runner_up = ranked[1]['quality']['score'] if len(ranked) > 1 else None
    return {
        **out,
        'quality_status': 'OK',
        'best_shot': {
            'frame_seq': best.get('frame_seq'),
            'camera_stamp': best.get('camera_stamp'),
            'published_at_unix_ms': best['published_at_unix_ms'],
            'face_bbox': best['face_bbox'],
            'face_confidence': best['face_confidence'],
            'quality': best['quality'],
        },
        'frames': frames,
        'selection': {
            'method': 'MAX_QUALITY_SCORE',
            'window_seconds': window_seconds,
            'score': best['quality']['score'],
            'runner_up_score': runner_up,
            'explanation': (f"highest quality score {best['quality']['score']} of "
                            f"{len(accepted)} accepted frame(s); {position} accepted frame"),
        },
    }
