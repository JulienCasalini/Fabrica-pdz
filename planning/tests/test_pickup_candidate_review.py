import pytest

from planning.utils.pickup_candidate_review import review_candidates


def test_reject_then_accept_presents_ranked_candidates_in_order():
    candidates = [{'q_active': [1]}, {'q_active': [2]}, {'q_active': [3]}]
    shown = []
    decisions = iter(['reject', 'accept'])

    selected = review_candidates(
        candidates, shown.append, lambda _candidate, _rank: next(decisions))

    assert selected is candidates[1]
    assert shown == candidates[:2]


def test_all_rejected_fails_closed():
    with pytest.raises(RuntimeError, match='rejected every IK candidate'):
        review_candidates([{'q_active': [1]}], lambda _candidate: None,
                          lambda _candidate, _rank: 'reject')


def test_unexpected_reply_is_not_treated_as_acceptance():
    with pytest.raises(ValueError, match='unsupported review decision'):
        review_candidates([{'q_active': [1]}], lambda _candidate: None,
                          lambda _candidate, _rank: 'maybe')


def test_unplannable_candidate_is_skipped_without_operator_decision():
    candidates = [{'q_active': [1]}, {'q_active': [2]}]
    shown = []
    decisions = []

    def present(candidate):
        shown.append(candidate)
        return candidate is candidates[1]

    def decide(candidate, _rank):
        decisions.append(candidate)
        return 'accept'

    selected = review_candidates(candidates, present, decide)

    assert selected is candidates[1]
    assert shown == candidates
    assert decisions == [candidates[1]]
