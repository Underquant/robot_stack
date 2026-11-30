import gzip
import json
import unittest

from sbkit.common.io.http_cache import (
    accepts_gzip,
    build_response_cache_entry as build_nav_response_cache_entry,
)


class MapResponseCacheTest(unittest.TestCase):
    def test_nav_response_cache_is_deterministic_and_compressed(self):
        payload = {
            "available": True,
            "width": 4,
            "height": 4,
            "resolution": 0.1,
            "origin_x": -1.0,
            "origin_y": -2.0,
            "data": "AAE=",
            "name": "map_test",
        }

        first = build_nav_response_cache_entry(payload)
        second = build_nav_response_cache_entry(payload)

        self.assertEqual(first.etag, second.etag)
        self.assertEqual(first.json_body, second.json_body)
        self.assertEqual(first.gzip_body, second.gzip_body)
        self.assertLess(len(first.gzip_body), len(first.json_body))

        decoded = json.loads(gzip.decompress(first.gzip_body))
        self.assertEqual(decoded["status"], "success")
        self.assertEqual(decoded["data"], payload)
        self.assertEqual(first.payload, payload)

    def test_accepts_gzip_respects_q_zero(self):
        self.assertTrue(accepts_gzip("gzip, deflate"))
        self.assertTrue(accepts_gzip("br;q=1, gzip;q=0.5"))
        self.assertTrue(accepts_gzip("*;q=0.1"))
        self.assertFalse(accepts_gzip(None))
        self.assertFalse(accepts_gzip("identity"))
        self.assertFalse(accepts_gzip("gzip;q=0"))
        self.assertFalse(accepts_gzip("*;q=0.5, gzip;q=0"))


if __name__ == "__main__":
    unittest.main()
