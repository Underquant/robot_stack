import json
import os
import tempfile
import unittest
from unittest import mock

from app.services import location, location_credentials


CELL = {
    "mcc": 460,
    "mnc": 1,
    "tac": 21156,
    "cellid": 6334783,
    "signal": -82,
    "network": "LTE",
    "pci": 66,
    "earfcn": 1650,
    "band": 3,
}


def _sentence(body: str) -> str:
    """按 NMEA 规则补 `$` 与校验和。"""
    value = 0
    for ch in body:
        value ^= ord(ch)
    return "$%s*%02X" % (body, value)


class NmeaGpsTest(unittest.TestCase):
    """GNSS 直读 NMEA：GGA/RMC 解析与串口探测。"""

    def setUp(self):
        location._nmea_port = ""
        location._nmea_probe_at = 0.0
        location._gnss_state = ""

    def _gps_config(self):
        return mock.patch.object(
            location,
            "get_config",
            side_effect=lambda key, default=None, *_: {
                "gps_enabled": True,
                "gps_nmea_port": "",
            }.get(key, default),
        )

    def test_parses_gga_fix(self):
        line = _sentence(
            "GNGGA,074830.00,3502.54790,N,11827.06306,E,1,12,0.98,0.0,M,-8.6,M,,"
        ).encode()
        lat, lng = location._parse_nmea(line)
        self.assertAlmostEqual(lat, 35.042465, places=6)
        self.assertAlmostEqual(lng, 118.451051, places=6)

    def test_parses_rmc_fix_with_hemisphere(self):
        line = _sentence(
            "GNRMC,074830.00,A,3502.54790,S,11827.06306,W,0.004,0.0,251026,,,A"
        ).encode()
        lat, lng = location._parse_nmea(line)
        self.assertAlmostEqual(lat, -35.042465, places=6)
        self.assertAlmostEqual(lng, -118.451051, places=6)

    def test_rejects_unfixed_or_bad_sentences(self):
        cases = [
            "GNRMC,074830.00,V,3502.54790,N,11827.06306,E,0.004,0.0,251026,,,N",
            "GNGGA,074830.00,3502.54790,N,11827.06306,E,0,0,0.0,0.0,M,-8.6,M,,",
            "GNGGA,000000.00,0000.00000,N,00000.00000,E,1,12,0.98,0.0,M,-8.6,M,,",
        ]
        for body in cases:
            with self.subTest(body=body):
                self.assertIsNone(location._parse_nmea(_sentence(body).encode()))

    def test_rejects_checksum_mismatch(self):
        self.assertIsNone(location._parse_nmea(
            b"$GNRMC,074830.00,A,3502.54790,N,11827.06306,E,0.004,0.0,251026,,,A*00"
        ))

    def test_disabled_by_config(self):
        with mock.patch.object(
            location,
            "get_config",
            side_effect=lambda key, default=None, *_: (
                False if key == "gps_enabled" else default
            ),
        ), mock.patch.object(location, "_read_nmea_fix") as read:
            self.assertIsNone(location._from_gps())
            read.assert_not_called()

    def test_skips_unreadable_port_and_remembers_working_one(self):
        with self._gps_config(), mock.patch.object(
            location, "_configure_gnss"
        ), mock.patch.object(
            location,
            "_read_nmea_fix",
            side_effect=[OSError("no such device"), (35.0, 118.0)],
        ):
            self.assertEqual(location._from_gps(), (35.0, 118.0))
            self.assertEqual(location._nmea_port, "/dev/ttyUSB0")

    def test_unsupported_modem_is_cached(self):
        with self._gps_config(), mock.patch.object(
            location, "_at_exchange", return_value="AT+QGPS=1\r\nERROR\r\n"
        ) as exchange:
            self.assertFalse(location._configure_gnss())
            self.assertFalse(location._configure_gnss())
            self.assertEqual(exchange.call_count, len(location._CELL_PORTS))


class QuectelCellTest(unittest.TestCase):

    def test_parse_serving_cell(self):
        response = (
            'AT+QENG="servingcell"\r\n'
            '+QENG: "servingcell","LIMSRV","LTE","FDD",'
            "460,01,6334783,66,1650,3,5,5,52A4,-82,, -9,-53,6,39\r\n\r\nOK\r\n"
        )
        self.assertEqual(location._parse_quectel_servingcell(response), CELL)

    def test_rejects_invalid_cell(self):
        response = (
            '+QENG: "servingcell","LIMSRV","LTE","FDD",'
            "460,01,0,66,1650,3,5,5,52A4,-82,,,-53,6,39\r\n"
        )
        self.assertIsNone(location._parse_quectel_servingcell(response))


class FreeProviderTest(unittest.TestCase):

    def test_cell_key(self):
        self.assertEqual(location._cell_key(CELL), "460-01-21156-6334783")

    def test_active_platform_provider_is_inserted_after_local(self):
        with mock.patch.object(
            location,
            "get_config",
            side_effect=lambda key, default=None, *_: (
                "local,opencellid" if key == "network_location_provider" else default
            ),
        ), mock.patch.object(
            location_credentials,
            "get_active_provider",
            return_value="amap",
        ):
            self.assertEqual(
                location._provider_order(),
                ["local", "amap", "opencellid"],
            )

    def test_local_cell_table(self):
        with tempfile.TemporaryDirectory() as root:
            path = os.path.join(root, "cell_locations.json")
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(
                    {"cells": {"460-01-21156-6334783": {"lat": 31.2, "lng": 121.4}}},
                    handle,
                )
            with mock.patch.object(
                location,
                "get_config",
                side_effect=lambda key, default=None, *_: {
                    "cell_location_file": path,
                    "dir_data": root,
                }.get(key, default),
            ):
                self.assertEqual(location._from_local_cell(CELL), (31.2, 121.4))

    def test_opencellid_mapping(self):
        with mock.patch.object(
            location,
            "get_config",
            side_effect=lambda key, default=None, *_: (
                "key" if key == "opencellid_key" else default
            ),
        ), mock.patch.object(
            location,
            "_get_json",
            return_value={"lat": 31.2, "lon": 121.4, "range": 900},
        ) as query:
            self.assertEqual(location._from_opencellid(CELL), (31.2, 121.4))
            self.assertIn("mcc=460", query.call_args.args[0])
            self.assertIn("lac=21156", query.call_args.args[0])
            self.assertIn("cellid=6334783", query.call_args.args[0])

    def test_tencent_payload(self):
        payload = location._tencent_payload(
            "key",
            "device-1",
            CELL,
            "aa:bb:cc:dd:ee:ff,-42,connected,0",
            ["11:22:33:44:55:66,-70,neighbor,0"],
        )
        self.assertEqual(payload["cellinfo"][0]["lac"], 21156)
        self.assertEqual(payload["cellinfo"][0]["cellid"], 6334783)
        self.assertEqual(payload["cellinfo"][0]["rss"], -82)
        self.assertEqual(len(payload["wifiinfo"]), 2)

    def test_tencent_result_is_converted_to_wgs84(self):
        with mock.patch.object(
            location,
            "_tencent_key",
            return_value="key",
        ), mock.patch.object(
            location,
            "_post_json",
            return_value={
                "status": 0,
                "result": {"location": {"lat": 31.23, "lng": 121.47}},
            },
        ), mock.patch.object(
            location,
            "_gcj02_to_wgs84",
            return_value=(31.228, 121.466),
        ) as convert:
            self.assertEqual(location._from_tencent(CELL, "", []), (31.228, 121.466))
            convert.assert_called_once_with(31.23, 121.47)

    def test_beacondb_payload_combines_cell_and_wifi(self):
        payload = location._beacondb_payload(
            CELL,
            "aa:bb:cc:dd:ee:ff,-42,connected,0",
            ["11:22:33:44:55:66,-70,neighbor,0"],
        )
        self.assertEqual(payload["cellTowers"][0]["cellId"], 6334783)
        self.assertEqual(payload["cellTowers"][0]["locationAreaCode"], 21156)
        self.assertEqual(
            payload["wifiAccessPoints"],
            [
                {"macAddress": "aa:bb:cc:dd:ee:ff", "signalStrength": -42},
                {"macAddress": "11:22:33:44:55:66", "signalStrength": -70},
            ],
        )

    def test_collects_no_wifi_if_not_needed(self):
        with mock.patch.object(location, "_from_cell_modem", return_value=CELL), \
             mock.patch.object(location, "_provider_order", return_value=("local",)), \
             mock.patch.object(
                 location,
                 "_from_local_cell",
                 return_value=(31.2, 121.4),
             ), mock.patch.object(location, "_scan_wifi") as scan:
            self.assertEqual(location._from_network(), (31.2, 121.4))
            scan.assert_not_called()


class PositionReuseTest(unittest.TestCase):
    """服务小区未变化 → 复用上次结果，不再联网取位置。"""

    def _config(self, root):
        return mock.patch.object(
            location,
            "get_config",
            side_effect=lambda key, default=None, *_: {
                "dir_data": root,
                "network_location_provider": "local",
                "location_reuse_max_age_s": 3600,
            }.get(key, default),
        )

    def test_reuses_position_for_unchanged_cell(self):
        with tempfile.TemporaryDirectory() as root, self._config(root), \
             mock.patch.object(location, "_from_cell_modem", return_value=CELL), \
             mock.patch.object(location, "_provider_order", return_value=("local",)), \
             mock.patch.object(
                 location,
                 "_from_local_cell",
                 return_value=(31.2, 121.4),
             ) as lookup:
            self.assertEqual(location._from_network(), (31.2, 121.4))
            self.assertEqual(location._from_network(), (31.2, 121.4))
            lookup.assert_called_once()

    def test_refetches_when_cell_changes(self):
        moved = dict(CELL, cellid=6334784)
        with tempfile.TemporaryDirectory() as root, self._config(root), \
             mock.patch.object(
                 location,
                 "_from_cell_modem",
                 side_effect=[CELL, moved],
             ), mock.patch.object(
                 location,
                 "_provider_order",
                 return_value=("local",),
             ), mock.patch.object(
                 location,
                 "_from_local_cell",
                 return_value=(31.2, 121.4),
             ) as lookup:
            location._from_network()
            location._from_network()
            self.assertEqual(lookup.call_count, 2)

    def test_expired_record_is_refetched(self):
        with tempfile.TemporaryDirectory() as root, self._config(root):
            with open(os.path.join(root, "last_location.json"), "w", encoding="utf-8") as handle:
                json.dump(
                    {
                        "cell": location._cell_key(CELL),
                        "lat": 31.2,
                        "lng": 121.4,
                        "at": int(location.time.time()) - 7200,
                    },
                    handle,
                )
            self.assertIsNone(location._recall(CELL))


if __name__ == "__main__":
    unittest.main()
