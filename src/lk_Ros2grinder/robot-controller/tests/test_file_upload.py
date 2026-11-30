"""通用文件上传（协议 10 § 文件上传（通用））回归测试

覆盖：
  * 单遍摘要：sha256 / 原始字节 / 行数
  * gzip 压缩后入队，元信息（biz_type / ref_id / bytes / gzip_bytes / lines / sha256）一致
  * 同一业务对象、不同内容用不同文件名，互不覆盖
  * 超过原始体积上限时**不入队**（不能把大文件塞进队列拖垮收尾）
  * 上传成功后出队并删除本地副本
  * multipart 正文字段与文件内容完整、边界一致
  * OSS 直传：取票 → PUT 现签地址 → 可选完成确认；票据 proxy / 404 回落代理；非 HTTPS 拒传

跑法（在 robot-controller/ 目录下）：
    python -m unittest tests.test_file_upload -v
"""

import gzip
import hashlib
import os
import tempfile
import unittest

from app.services import file_upload as upload
from app.services.platform_http import build_multipart


class _UploadTestBase(unittest.TestCase):
    """隔离队列 / 暂存目录，并把票据探测状态复位"""

    ticket_unsupported = True

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.dir = self._tmp.name
        self._old_pending = upload._PENDING_DIR
        self._old_queue_file = upload._QUEUE_FILE
        self._old_ticket_flag = upload._proxy_only
        upload._PENDING_DIR = os.path.join(self.dir, "pending")
        upload._QUEUE_FILE = os.path.join(self.dir, "queue.json")
        upload._QUEUE = None
        upload._proxy_only = self.ticket_unsupported

    def tearDown(self):
        upload._PENDING_DIR = self._old_pending
        upload._QUEUE_FILE = self._old_queue_file
        upload._QUEUE = None
        upload._proxy_only = self._old_ticket_flag
        self._tmp.cleanup()

    def _write_src(self, lines: int, name: str = "job_20261020_160000.jsonl") -> str:
        path = os.path.join(self.dir, name)
        with open(path, "wb") as f:
            for i in range(lines):
                f.write(('{"t":"track","ts":%d,"x":%.3f}\n' % (1000 + i, i * 0.1)).encode())
        return path


class FileUploadTest(_UploadTestBase):

    def test_digest_counts_bytes_and_lines(self):
        path = self._write_src(10)
        digest, size, lines = upload._digest(path, 1024 * 1024)
        self.assertEqual(lines, 10)
        self.assertEqual(size, os.path.getsize(path))
        with open(path, "rb") as f:
            self.assertEqual(digest, hashlib.sha256(f.read()).hexdigest())

    def test_enqueue_job_log_gzips_and_records_metadata(self):
        path = self._write_src(200)
        meta = upload.enqueue_job_log("J20261020001", path,
                                      started_at="2026-10-20 16:00:00",
                                      ended_at="2026-10-20 16:30:00")

        self.assertEqual(meta["biz_type"], "job_log")
        self.assertEqual(meta["ref_id"], "J20261020001")
        self.assertEqual(meta["name"], "job_20261020_160000.jsonl")
        self.assertEqual(meta["encoding"], "gzip")
        self.assertEqual(meta["lines"], 200)
        self.assertEqual(meta["bytes"], os.path.getsize(path))
        self.assertEqual(meta["started_at"], "2026-10-20 16:00:00")

        gz_path = os.path.join(
            upload._PENDING_DIR, f"job_log_J20261020001_{meta['sha256'][:12]}.gz")
        self.assertTrue(os.path.isfile(gz_path))
        self.assertEqual(meta["gzip_bytes"], os.path.getsize(gz_path))
        with gzip.open(gz_path, "rb") as f:
            self.assertEqual(hashlib.sha256(f.read()).hexdigest(), meta["sha256"])

        self.assertEqual(upload.pending_count(), 1)
        os.remove(path)

    def test_same_ref_different_content_keeps_both_files(self):
        path = self._write_src(5, "a.jsonl")
        meta1 = upload.enqueue("evidence", "W1", path)
        path2 = self._write_src(6, "b.jsonl")
        meta2 = upload.enqueue("evidence", "W1", path2)
        self.assertNotEqual(meta1["sha256"], meta2["sha256"])
        self.assertEqual(upload.pending_count(), 2)

    def test_enqueue_skips_oversize_file(self):
        path = self._write_src(50)
        old = upload._limits
        upload._limits = lambda: (100, 16 * 1024 * 1024)   # 原始上限压到 100 字节
        try:
            self.assertEqual(upload.enqueue_job_log("J20261020002", path), {})
        finally:
            upload._limits = old
        self.assertEqual(upload.pending_count(), 0)
        self.assertFalse(os.path.exists(upload._PENDING_DIR)
                         and os.listdir(upload._PENDING_DIR))

    def test_enqueue_ignores_missing_file(self):
        self.assertEqual(
            upload.enqueue_job_log("J20261020003", os.path.join(self.dir, "nope.jsonl")), {})

    def test_send_once_uploads_then_clears(self):
        path = self._write_src(20)
        meta = upload.enqueue_job_log("J20261020004", path, started_at="2026-10-20 16:00:00")
        seen = {}

        def fake_post(url, fields, **kwargs):
            seen["url"] = url
            seen["fields"] = fields
            seen.update(kwargs)
            return 200, {"success": True}

        old_token, old_post = upload.current_token, upload.post_multipart
        upload.current_token = lambda: "tok"
        upload.post_multipart = fake_post
        try:
            self.assertEqual(upload._send_once(), "sent")
        finally:
            upload.current_token, upload.post_multipart = old_token, old_post

        self.assertTrue(seen["url"].endswith("/api/RosDeviceFile/upload"))
        self.assertEqual(seen["fields"]["biz_type"], "job_log")
        self.assertEqual(seen["fields"]["ref_id"], "J20261020004")
        self.assertEqual(seen["fields"]["lines"], "20")
        self.assertEqual(seen["fields"]["sha256"], meta["sha256"])
        self.assertEqual(seen["fields"]["bytes"], str(meta["bytes"]))
        self.assertEqual(len(seen["content"]), meta["gzip_bytes"])
        self.assertEqual(upload.pending_count(), 0)
        self.assertEqual(os.listdir(upload._PENDING_DIR), [])


class OssTicketTest(_UploadTestBase):
    """OSS 直传：取票 → PUT → 可选完成确认；不可用时回落代理"""

    ticket_unsupported = False

    OSS_URL = ("https://bucket.oss-cn-hangzhou.aliyuncs.com/device/job.gz"
               "?Expires=1&OSSAccessKeyId=k&Signature=x")

    def setUp(self):
        super().setUp()
        self._old_net = (upload.current_token, upload.post_json, upload.put_bytes,
                         upload.post_multipart, upload.oss_profile)

    def tearDown(self):
        (upload.current_token, upload.post_json, upload.put_bytes,
         upload.post_multipart, upload.oss_profile) = self._old_net
        super().tearDown()

    def _patch(self, ticket_resp, put_status=200):
        calls = {"json": [], "put": [], "multipart": 0}

        def fake_json(url, payload, **kwargs):
            calls["json"].append((url, payload))
            if url.endswith("/ticket"):
                return 200, ticket_resp
            return 200, {"success": True}

        def fake_put(url, content, **kwargs):
            calls["put"].append((url, content, kwargs))
            return put_status, None

        def fake_multipart(*args, **kwargs):
            calls["multipart"] += 1
            return 200, {"success": True}

        upload.current_token = lambda: "tok"
        upload.post_json = fake_json
        upload.put_bytes = fake_put
        upload.post_multipart = fake_multipart
        return calls

    def _oss_ticket(self, url=None, complete_url=""):
        upload_info = {"method": "PUT", "url": url or self.OSS_URL,
                       "headers": {"Content-Type": "application/gzip"}}
        if complete_url:
            upload_info["complete_url"] = complete_url
        return {"success": True, "data": {"mode": "oss", "upload": upload_info}}

    def test_ticket_then_put_then_complete(self):
        path = self._write_src(30)
        meta = upload.enqueue_job_log("J20261020010", path)
        calls = self._patch(self._oss_ticket(
            complete_url="https://z2.example.com/api/RosDeviceFile/complete"))

        self.assertEqual(upload._send_once(), "sent")

        self.assertEqual(calls["json"][0][0].rsplit("/", 1)[-1], "ticket")
        self.assertEqual(calls["json"][0][1]["biz_type"], "job_log")
        self.assertEqual(calls["json"][0][1]["gzip_bytes"], meta["gzip_bytes"])
        self.assertEqual(calls["put"][0][0], self.OSS_URL)
        self.assertEqual(len(calls["put"][0][1]), meta["gzip_bytes"])
        self.assertEqual(calls["put"][0][2]["headers"]["Content-Type"], "application/gzip")
        self.assertEqual(calls["json"][1][0], "https://z2.example.com/api/RosDeviceFile/complete")
        self.assertEqual(calls["json"][1][1]["sha256"], meta["sha256"])
        self.assertEqual(calls["multipart"], 0)
        self.assertEqual(upload.pending_count(), 0)
        self.assertEqual(os.listdir(upload._PENDING_DIR), [])

    def test_ticket_proxy_mode_uses_multipart(self):
        path = self._write_src(10)
        upload.enqueue_job_log("J20261020011", path)
        calls = self._patch({"success": True, "data": {"mode": "proxy"}})

        self.assertEqual(upload._send_once(), "sent")
        self.assertEqual(calls["put"], [])
        self.assertEqual(calls["multipart"], 1)

    def test_ticket_404_falls_back_and_stops_probing(self):
        path = self._write_src(10)
        upload.enqueue_job_log("J20261020012", path)

        calls = {"json": 0, "multipart": 0}

        def fake_json(url, payload, **kwargs):
            calls["json"] += 1
            return 404, None

        def fake_multipart(*args, **kwargs):
            calls["multipart"] += 1
            return 200, {"success": True}

        upload.current_token = lambda: "tok"
        upload.post_json = fake_json
        upload.post_multipart = fake_multipart

        self.assertEqual(upload._send_once(), "sent")
        self.assertTrue(upload._proxy_only)
        self.assertEqual(calls, {"json": 1, "multipart": 1})

        path2 = self._write_src(11, "job_20261020_160100.jsonl")
        upload.enqueue_job_log("J20261020013", path2)
        self.assertEqual(upload._send_once(), "sent")
        self.assertEqual(calls, {"json": 1, "multipart": 2})

    def test_put_forbidden_retries_without_proxy(self):
        path = self._write_src(10)
        upload.enqueue_job_log("J20261020014", path)
        calls = self._patch(self._oss_ticket(), put_status=403)

        self.assertEqual(upload._send_once(), "retry")
        self.assertEqual(len(calls["put"]), 1)
        self.assertEqual(calls["multipart"], 0)
        self.assertEqual(upload.pending_count(), 1)

    def test_http_upload_url_rejected(self):
        path = self._write_src(10)
        upload.enqueue_job_log("J20261020015", path)
        calls = self._patch(self._oss_ticket(url="http://bucket.example.com/a.gz?sig=x"))

        self.assertEqual(upload._send_once(), "retry")
        self.assertEqual(calls["put"], [])
        self.assertEqual(upload.pending_count(), 1)


    def test_sign_profile_disables_direct_upload(self):
        path = self._write_src(10)
        upload.enqueue_job_log("J20261020016", path)
        calls = self._patch(self._oss_ticket())
        upload.oss_profile = lambda: {"enabled": False}

        self.assertEqual(upload._send_once(), "sent")
        self.assertEqual(calls["json"], [])
        self.assertEqual(calls["put"], [])
        self.assertEqual(calls["multipart"], 1)
        self.assertTrue(upload._proxy_only)

    def test_platform_max_bytes_caps_raw_limit(self):
        upload.oss_profile = lambda: {"enabled": True, "max_file_bytes": 512}
        path = self._write_src(20)

        self.assertEqual(upload.enqueue_job_log("J20261020017", path), {})
        self.assertEqual(upload.pending_count(), 0)


class MultipartTest(unittest.TestCase):
    def test_fields_and_file_body(self):
        body, ctype = build_multipart({"task_id": "J1"}, "file", "job.jsonl.gz", b"\x1f\x8bDATA")
        boundary = ctype.split("boundary=", 1)[1].encode()
        self.assertTrue(ctype.startswith("multipart/form-data; boundary="))
        self.assertIn(b'name="task_id"', body)
        self.assertIn(b"J1", body)
        self.assertIn(b'filename="job.jsonl.gz"', body)
        self.assertIn(b"\x1f\x8bDATA", body)
        self.assertTrue(body.startswith(b"--" + boundary))
        self.assertTrue(body.endswith(b"--" + boundary + b"--\r\n"))


if __name__ == "__main__":
    unittest.main()
