"""签到响应 `data.oss` 解析（协议 10 § 签到换令牌）

只测纯函数：不发网络，也不触发真实签到。
"""

import unittest
from unittest import mock

from app.services import platform_sign


class OssProfileTest(unittest.TestCase):

    def setUp(self):
        self._old = platform_sign._oss
        platform_sign._oss = {}

    def tearDown(self):
        platform_sign._oss = self._old

    def test_missing_or_invalid_returns_empty(self):
        self.assertEqual(platform_sign._parse_oss(None), {})
        self.assertEqual(platform_sign._parse_oss([]), {})
        self.assertEqual(platform_sign._parse_oss("oss"), {})

    def test_parse_full(self):
        profile = platform_sign._parse_oss({
            "enabled": True,
            "mode": " TICKET ",
            "provider": " aliyun ",
            "endpoint": " oss-cn-hangzhou.aliyuncs.com ",
            "bucket": " subei-prod ",
            "region": "cn-hangzhou",
            "path_prefix": "device/901/",
            "public_host": "https://cdn.subei88.com",
            "max_file_bytes": "134217728",
        })
        self.assertTrue(profile["enabled"])
        self.assertEqual(profile["mode"], "ticket")
        self.assertEqual(profile["provider"], "aliyun")
        self.assertEqual(profile["endpoint"], "oss-cn-hangzhou.aliyuncs.com")
        self.assertEqual(profile["bucket"], "subei-prod")
        self.assertEqual(profile["max_file_bytes"], 134217728)

    def test_missing_mode_defaults_to_ticket(self):
        profile = platform_sign._parse_oss({"enabled": True})
        self.assertEqual(profile["mode"], "ticket")
        self.assertEqual(profile["max_file_bytes"], 0)

    def test_bad_max_bytes_falls_back_to_zero(self):
        self.assertEqual(
            platform_sign._parse_oss({"enabled": True, "max_file_bytes": "abc"})["max_file_bytes"], 0)

    def test_profile_returns_copy(self):
        platform_sign._oss = {"enabled": True}
        copy = platform_sign.oss_profile()
        copy["enabled"] = False
        self.assertTrue(platform_sign.oss_profile()["enabled"])


class SignLocationPayloadTest(unittest.TestCase):

    def _sign(self, position):
        captured = {}
        old_token = platform_sign._token

        def fake_post(_url, payload):
            captured.update(payload)
            return 200, {"data": {"token": "test-token"}}

        try:
            with mock.patch.object(
                platform_sign, "http_host", return_value="https://example.invalid"
            ), mock.patch.object(
                platform_sign, "get_position", return_value=position
            ), mock.patch.object(
                platform_sign, "post_json", side_effect=fake_post
            ), mock.patch.object(platform_sign, "write_config_key"):
                self.assertEqual(platform_sign.sign_token(force=True), "test-token")
        finally:
            platform_sign._token = old_token
        return captured

    def test_location_is_added_to_sign_payload(self):
        payload = self._sign((31.230416, 121.473701))
        self.assertEqual(payload["lat"], 31.230416)
        self.assertEqual(payload["lng"], 121.473701)

    def test_missing_location_is_not_uploaded_as_zero(self):
        payload = self._sign(None)
        self.assertNotIn("lat", payload)
        self.assertNotIn("lng", payload)

    def test_platform_location_credentials_are_applied(self):
        old_token = platform_sign._token
        data = {
            "token": "test-token",
            "location": {"provider": "amap", "key": "platform-key"},
        }
        try:
            with mock.patch.object(
                platform_sign, "http_host", return_value="https://example.invalid"
            ), mock.patch.object(
                platform_sign, "get_position", return_value=None
            ), mock.patch.object(
                platform_sign, "post_json", return_value=(200, {"data": data})
            ), mock.patch.object(
                platform_sign, "write_config_key"
            ), mock.patch.object(
                platform_sign.location_credentials,
                "apply_from_sign",
                return_value="amap",
            ) as apply:
                self.assertEqual(platform_sign.sign_token(force=True), "test-token")
                apply.assert_called_once_with(data)
        finally:
            platform_sign._token = old_token


if __name__ == "__main__":
    unittest.main()
