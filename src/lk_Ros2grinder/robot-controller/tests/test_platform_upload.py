from sbkit.common.io.upload import (
    UploadAttemptState,
    accepted_all,
    is_accepted_response,
    is_permanent_client_error,
    response_message,
)


def test_attempt_state_resets_only_when_key_changes():
    state = UploadAttemptState()
    state.begin("a")
    assert state.claim_resign()
    assert not state.claim_resign()
    assert state.record_rejection(2) == (1, False)

    state.begin("a")
    assert state.failures == 1
    assert state.resigned

    state.begin("b")
    assert state.failures == 0
    assert not state.resigned


def test_attempt_state_reports_rejection_limit():
    state = UploadAttemptState()
    state.begin("batch")
    assert state.record_rejection(2) == (1, False)
    assert state.record_rejection(2) == (2, True)


def test_response_classification():
    assert is_accepted_response(200, {"success": True})
    assert not is_accepted_response(200, {"success": False})
    assert not is_accepted_response(201, {"success": True})
    assert not is_accepted_response(200, None)

    assert is_permanent_client_error(400)
    assert is_permanent_client_error(401)
    assert not is_permanent_client_error(429)
    assert not is_permanent_client_error(500)


def test_response_message_and_batch_acceptance():
    assert response_message({"message": "bad"}, "fallback") == "bad"
    assert response_message(None, "fallback") == "fallback"

    assert accepted_all({"success": True}, 3)
    assert accepted_all({"accepted": 3}, 3)
    assert not accepted_all({"accepted": 2}, 3)
    assert not accepted_all({"accepted": "bad"}, 3)
