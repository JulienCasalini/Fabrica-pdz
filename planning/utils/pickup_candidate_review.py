"""Pure operator-decision flow for corrected pickup IK candidates.

Keeping this independent of ROS lets CI/offline tests exercise reject/accept ordering.
"""


def review_candidates(candidates, present, decide):
    """Present candidates in order until ``decide`` returns ``accept``.

    ``present(candidate)`` may perform plan-only visualization.  If it returns exactly
    ``False`` (for example because MoveIt could not plan that candidate), the candidate is
    skipped without asking the operator to accept an unseen path.  ``decide`` receives the
    candidate and its zero-based rank and returns ``accept`` or ``reject``.  The return is
    the accepted candidate; exhausting the list raises rather than silently selecting one.
    """
    for rank, candidate in enumerate(candidates):
        if present(candidate) is False:
            continue
        decision = decide(candidate, rank).strip().lower()
        if decision == 'accept':
            return candidate
        if decision != 'reject':
            raise ValueError(f'unsupported review decision {decision!r}; use accept or reject')
    raise RuntimeError('operator rejected every IK candidate')
