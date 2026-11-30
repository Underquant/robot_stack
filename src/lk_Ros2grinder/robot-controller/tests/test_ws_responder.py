import json
import unittest

from app.routes.ws_responder import WsAction, WsResponder


class WsResponderTest(unittest.TestCase):
    def test_encode_ws_status_adds_action_and_reuses_frame(self):
        data = {"odom": {"x": 1.25}}

        payload = WsResponder.encode_ws_status(data)
        second_client_payload = WsResponder.encode_ws_status(data)

        self.assertEqual(payload, second_client_payload)
        decoded = json.loads(payload)
        self.assertEqual(decoded["action"], WsAction.WS_STATUS)
        self.assertEqual(decoded["odom"]["x"], 1.25)


if __name__ == "__main__":
    unittest.main()
