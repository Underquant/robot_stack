import json
import os
import tempfile
import unittest
from unittest import mock

from app.services import location_credentials


class LocationCredentialsTest(unittest.TestCase):

    def setUp(self):
        self.root = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.root.name, "platform_location.json")
        self.patches = [
            mock.patch.object(location_credentials, "_FILE", self.path),
            mock.patch.object(location_credentials, "_credentials", None),
        ]
        for item in self.patches:
            item.start()

    def tearDown(self):
        for item in reversed(self.patches):
            item.stop()
        self.root.cleanup()

    def _stored(self):
        with open(self.path, "r", encoding="utf-8") as handle:
            return json.load(handle)

    def test_applies_and_reloads_tencent_key(self):
        self.assertEqual(
            location_credentials.apply_from_sign({
                "location": {"provider": "tencent", "key": "platform-key"},
            }),
            "tencent",
        )
        self.assertEqual(location_credentials.get_key("tencent"), "platform-key")
        self.assertEqual(self._stored()["keys"]["tencent"], "platform-key")

        location_credentials._credentials = None
        self.assertEqual(location_credentials.get_key("tencent"), "platform-key")

    def test_missing_provider_defaults_to_tencent(self):
        self.assertEqual(
            location_credentials.apply_from_sign({
                "location": {"key": "platform-key"},
            }),
            "tencent",
        )
        self.assertEqual(location_credentials.get_key("tencent"), "platform-key")

    def test_legacy_tencent_key_is_still_accepted(self):
        location_credentials.apply_from_sign({
            "location": {"tencentKey": "legacy-key"},
        })
        self.assertEqual(location_credentials.get_key("tencent"), "legacy-key")

    def test_missing_location_keeps_existing_value(self):
        location_credentials.apply_from_sign({
            "location": {"provider": "tencent", "key": "old-key"},
        })
        self.assertEqual(location_credentials.apply_from_sign({"token": "token"}), "")
        self.assertEqual(location_credentials.get_key("tencent"), "old-key")

    def test_same_value_is_not_rewritten(self):
        location_credentials.apply_from_sign({
            "location": {"provider": "tencent", "key": "same-key"},
        })
        self.assertEqual(
            location_credentials.apply_from_sign({
                "location": {"provider": "tencent", "key": "same-key"},
            }),
            "",
        )

    def test_empty_value_clears_and_does_not_fall_back(self):
        location_credentials.apply_from_sign({
            "location": {"provider": "tencent", "key": "old-key"},
        })
        self.assertEqual(location_credentials.apply_from_sign({
            "location": {"provider": "tencent", "key": ""},
        }), "tencent")
        with mock.patch.object(location_credentials, "get_config", return_value="local-key"):
            self.assertEqual(location_credentials.get_key("tencent"), "")

    def test_active_provider_is_persisted(self):
        location_credentials.apply_from_sign({
            "location": {"provider": "tencent", "key": "tencent-key"},
        })
        self.assertEqual(location_credentials.get_active_provider(), "tencent")

    def test_amap_provider_is_ignored(self):
        self.assertEqual(
            location_credentials.apply_from_sign({
                "location": {"provider": "amap", "key": "some-key"},
            }),
            "",
        )
        self.assertFalse(os.path.exists(self.path))

    def test_unknown_provider_is_ignored(self):
        self.assertEqual(
            location_credentials.apply_from_sign({
                "location": {"provider": "baidu", "key": "some-key"},
            }),
            "",
        )
        self.assertFalse(os.path.exists(self.path))

    def test_invalid_key_is_rejected(self):
        with self.assertRaises(ValueError):
            location_credentials.apply_from_sign({
                "location": {"provider": "tencent", "key": "bad key"},
            })
        with self.assertRaises(ValueError):
            location_credentials.apply_from_sign({
                "location": {"provider": "tencent", "key": 123},
            })


if __name__ == "__main__":
    unittest.main()
