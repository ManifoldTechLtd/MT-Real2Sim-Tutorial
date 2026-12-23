"""Automated tests for install.sh and scripts/setup_wizard.py."""
import json
import re
import subprocess
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "scripts"))

import setup_wizard as wiz  # noqa: E402

WIZ_PORT = 8769
BASE = "http://127.0.0.1:%d" % WIZ_PORT


class DriverVersionTests(unittest.TestCase):
    def test_exact_boundary(self):
        self.assertTrue(wiz.driver_meets_minimum("570.169"))

    def test_below_boundary(self):
        self.assertFalse(wiz.driver_meets_minimum("570.168"))

    def test_three_component_newer(self):
        self.assertTrue(wiz.driver_meets_minimum("575.51.03"))

    def test_newer_major(self):
        self.assertTrue(wiz.driver_meets_minimum("580.00"))

    def test_older_major(self):
        self.assertFalse(wiz.driver_meets_minimum("565.999"))

    def test_malformed_safe(self):
        self.assertFalse(wiz.driver_meets_minimum(""))
        self.assertFalse(wiz.driver_meets_minimum("n/a"))
        self.assertFalse(wiz.driver_meets_minimum("570"))


class InstallScriptTests(unittest.TestCase):
    def test_bash_syntax(self):
        r = subprocess.run(["bash", "-n", str(REPO / "install.sh")], capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr.decode()[:300])

    def test_help_exits_zero(self):
        r = subprocess.run(["bash", str(REPO / "install.sh"), "--help"], capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr.decode()[:300])
        self.assertIn("--dir", r.stdout.decode())

    def test_no_personal_paths(self):
        text = (REPO / "install.sh").read_text()
        self.assertNotIn("/home/yu", text)
        self.assertNotIn("/home/mt", text)


class WizardServerFixture(unittest.TestCase):
    proc = None

    @classmethod
    def setUpClass(cls):
        cls.proc = subprocess.Popen(
            [sys.executable, str(REPO / "scripts" / "setup_wizard.py"),
             "--port", str(WIZ_PORT), "--no-browser"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        for _ in range(40):
            try:
                urllib.request.urlopen(BASE + "/", timeout=1)
                return
            except Exception:
                time.sleep(0.25)
        raise RuntimeError("wizard server did not start")

    @classmethod
    def tearDownClass(cls):
        if cls.proc:
            cls.proc.terminate()
            try:
                cls.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                cls.proc.kill()

    def get(self, path):
        with urllib.request.urlopen(BASE + path, timeout=15) as r:
            return r.read().decode(), r.headers.get("Content-Type", "")

    def post(self, path, payload):
        req = urllib.request.Request(
            BASE + path, data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"}, method="POST",
        )
        with urllib.request.urlopen(req, timeout=15) as r:
            return json.loads(r.read().decode())


class WizardHttpTests(WizardServerFixture):
    def test_index_html_valid(self):
        html, ctype = self.get("/")
        self.assertIn("text/html", ctype)
        self.assertIn("MT-Real2Sim Setup Wizard", html)
        self.assertIn("stepper", html)
        self.assertTrue(html.strip().endswith("</html>"))

    def test_embedded_js_parses_with_node(self):
        html, _ = self.get("/")
        scripts = re.findall(r"<script>(.*?)</script>", html, re.S)
        self.assertTrue(scripts, "no inline script found")
        tmp = Path("/tmp/wizard_test_inline.js")
        tmp.write_text("\n".join(scripts))
        r = subprocess.run(["node", "--check", str(tmp)], capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr.decode()[:500])

    def test_preflight_schema(self):
        body, _ = self.get("/api/preflight")
        pf = json.loads(body)
        for key in ("os", "gpu", "disk", "docker", "display", "images", "assets",
                    "python", "webui", "desktop_shortcut", "saved_state", "summary"):
            self.assertIn(key, pf, "missing key " + key)
        self.assertIsInstance(pf["os"]["cpu_cores"], int)
        self.assertIsInstance(pf["gpu"]["detected"], bool)
        self.assertIsInstance(pf["gpu"]["driver_ok"], bool)
        self.assertIsInstance(pf["docker"]["installed"], bool)
        self.assertIsInstance(pf["docker"]["compose_v2"], bool)
        self.assertIsInstance(pf["disk"]["repo_free_gb"], (int, float))
        self.assertIn("mode", pf["display"])
        self.assertIn(pf["display"]["mode"], ("gui", "headless"))
        for k in ("r2s2r_isaac_62", "isaac_nav_ros2_jazzy"):
            self.assertIsInstance(pf["images"][k], bool)
        for k in ("inspection_rm_v2_gaussroot", "robomaster_visual", "rua_table_gaussroot",
                  "franka_62", "fast_rua_4b", "sam3"):
            self.assertIsInstance(pf["assets"][k], bool)
        for k in ("pass", "warn", "fail", "ready_to_launch"):
            self.assertIn(k, pf["summary"])

    def test_plan_computes_steps(self):
        plan = self.post("/api/plan", {
            "tracks": {"ons2": True, "rua": True, "converter": True},
            "mirror": "global", "assets_dir": "", "force_rebuild": False,
            "create_shortcut": True, "accept_data_license": True,
        })
        ids = [s["id"] for s in plan["steps"]]
        self.assertIn("python_deps", ids)
        self.assertIn("build_isaac", ids)
        self.assertIn("build_ros2", ids)
        self.assertIn("download_rua_models", ids)
        self.assertIn("x11_and_shortcut", ids)
        self.assertIsInstance(plan["total_download_gb"], (int, float))
        for st in plan["steps"]:
            self.assertIn(st["status"], ("will_run", "already_ready"))
            self.assertIn("title_en", st)
            self.assertIn("title_zh", st)

    def test_plan_license_blocker(self):
        plan = self.post("/api/plan", {
            "tracks": {"ons2": True, "rua": False, "converter": False},
            "mirror": "global", "assets_dir": "", "force_rebuild": False,
            "create_shortcut": False, "accept_data_license": False,
        })
        self.assertTrue(any(b["id"] == "license" for b in plan["blockers"]))

    def test_plan_license_ok_when_accepted(self):
        plan = self.post("/api/plan", {
            "tracks": {"ons2": True, "rua": False, "converter": False},
            "mirror": "global", "assets_dir": "", "force_rebuild": False,
            "create_shortcut": False, "accept_data_license": True,
        })
        self.assertFalse(any(b["id"] == "license" for b in plan["blockers"]))

    def test_plan_ons2_off_has_no_ros2_step(self):
        plan = self.post("/api/plan", {
            "tracks": {"ons2": False, "rua": False, "converter": False},
            "mirror": "china", "assets_dir": "", "force_rebuild": False,
            "create_shortcut": False, "accept_data_license": False,
        })
        ids = [s["id"] for s in plan["steps"]]
        self.assertNotIn("build_ros2", ids)
        self.assertNotIn("download_rua_models", ids)

    def test_plan_mirror_china_accepted(self):
        plan = self.post("/api/plan", {
            "tracks": {"ons2": False, "rua": False, "converter": False},
            "mirror": "china", "assets_dir": "", "force_rebuild": False,
            "create_shortcut": False, "accept_data_license": False,
        })
        self.assertIn("steps", plan)

    def test_diagnostics_sanitized(self):
        body, ctype = self.get("/api/diagnostics")
        self.assertIn("text/plain", ctype)
        self.assertIn("MT-Real2Sim Setup Diagnostics", body)
        self.assertNotIn("hf_token=", body)
        self.assertNotRegex(body, r"hf_[A-Za-z0-9]{8,}")

    def test_install_status_idle(self):
        body, _ = self.get("/api/install/status")
        st = json.loads(body)
        self.assertIn("running", st)
        self.assertIn("progress_pct", st)
        self.assertIn("logs", st)


class HeadlessChromeTests(WizardServerFixture):
    def test_chrome_smoke_en_zh(self):
        chrome = "/usr/bin/google-chrome"
        if not Path(chrome).exists():
            self.skipTest("google-chrome not installed")
        out_dir = Path("/tmp/wizard_verify")
        out_dir.mkdir(parents=True, exist_ok=True)
        errors = []
        for label, url in (("en", BASE + "/?lang=en"), ("zh", BASE + "/?lang=zh")):
            dom_file = out_dir / ("wizard_%s_dom.html" % label)
            shot = out_dir / ("wizard_%s.png" % label)
            r = subprocess.run(
                [chrome, "--headless=new", "--no-sandbox", "--disable-gpu",
                 "--window-size=1280,1600", "--virtual-time-budget=6000",
                 "--dump-dom", url],
                capture_output=True, text=True, timeout=60,
            )
            dom = r.stdout
            dom_file.write_text(dom)
            self.assertIn("step-pill", dom)
            self.assertNotIn("Traceback", dom)
            if label == "zh":
                self.assertIn("系统检查", dom)
            else:
                self.assertIn("System Check", dom)
            r2 = subprocess.run(
                [chrome, "--headless=new", "--no-sandbox", "--disable-gpu",
                 "--window-size=1280,1600", "--virtual-time-budget=6000",
                 "--screenshot=" + str(shot), url],
                capture_output=True, text=True, timeout=60,
            )
            self.assertTrue(shot.exists() and shot.stat().st_size > 5000, "screenshot missing for " + label)
            console_err = re.findall(r"ERROR:CONSOLE|Uncaught", r2.stderr + r.stderr)
            errors += console_err
        self.assertEqual(errors, [], "console errors detected")


if __name__ == "__main__":
    unittest.main(verbosity=2)


class AssetManifestTests(unittest.TestCase):
    def test_manifest_valid(self):
        data = json.loads((REPO / "scripts" / "assets_manifest.json").read_text())
        assets = data["assets"]
        self.assertEqual(len(assets), 3)
        for a in assets:
            self.assertRegex(a["sha256"], r"^[0-9a-f]{64}$")
            self.assertIn(a["track"], ("ons2", "rua"))
            self.assertTrue(a["github_url"].startswith("https://github.com/"))
            self.assertTrue(a["china_mirror_url"].startswith("https://"))
            self.assertGreater(a["size_mb"], 0)


class _MockAssetServer:
    """In-process HTTP server serving a payload with Range support."""

    def __init__(self, payload, status_for_paths=None):
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        payload_bytes = payload
        outer = self
        outer.range_requests = []

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/missing.bin":
                    self.send_response(404)
                    self.end_headers()
                    return
                rng = self.headers.get("Range")
                if rng:
                    outer.range_requests.append(rng)
                    start = int(rng.replace("bytes=", "").split("-")[0])
                    if start >= len(payload_bytes):
                        self.send_response(416)
                        self.end_headers()
                        return
                    body = payload_bytes[start:]
                    self.send_response(206)
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                self.send_response(200)
                self.send_header("Content-Length", str(len(payload_bytes)))
                self.end_headers()
                self.wfile.write(payload_bytes)

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def url(self, name="asset.bin"):
        return "http://127.0.0.1:%d/%s" % (self.port, name)

    def stop(self):
        self.server.shutdown()
        self.server.server_close()


class DownloadHelperTests(unittest.TestCase):
    def setUp(self):
        import hashlib
        import tempfile
        self.tmp = Path(tempfile.mkdtemp(prefix="wizdl_"))
        self.payload = bytes(range(256)) * 4096  # 1 MB deterministic payload
        self.sha = hashlib.sha256(self.payload).hexdigest()
        self.server = _MockAssetServer(self.payload)
        self.logs = []
        self.cancel = threading.Event()

    def tearDown(self):
        self.server.stop()
        import shutil as _sh
        _sh.rmtree(self.tmp, ignore_errors=True)

    def log(self, line):
        self.logs.append(line)

    def test_full_download_and_verify(self):
        dest = self.tmp / "a.bin"
        out = wiz.download_with_resume_and_verify([self.server.url()], dest, self.sha, self.log, self.cancel)
        self.assertEqual(out, str(dest))
        self.assertEqual(dest.read_bytes(), self.payload)
        self.assertFalse(Path(str(dest) + ".part").exists())

    def test_resume_from_part(self):
        dest = self.tmp / "b.bin"
        half = len(self.payload) // 2
        Path(str(dest) + ".part").write_bytes(self.payload[:half])
        wiz.download_with_resume_and_verify([self.server.url()], dest, self.sha, self.log, self.cancel)
        self.assertEqual(dest.read_bytes(), self.payload)
        self.assertTrue(self.server.range_requests, "expected a Range request")
        self.assertIn("bytes=%d-" % half, self.server.range_requests[0])

    def test_checksum_mismatch_rejected(self):
        dest = self.tmp / "c.bin"
        with self.assertRaises(RuntimeError) as ctx:
            wiz.download_with_resume_and_verify([self.server.url()], dest, "0" * 64, self.log, self.cancel)
        self.assertIn("checksum mismatch", str(ctx.exception).lower())
        self.assertFalse(dest.exists())
        self.assertFalse(Path(str(dest) + ".part").exists())

    def test_404_fallback_to_next_url(self):
        dest = self.tmp / "d.bin"
        urls = [self.server.url("missing.bin"), self.server.url()]
        wiz.download_with_resume_and_verify(urls, dest, self.sha, self.log, self.cancel)
        self.assertEqual(dest.read_bytes(), self.payload)

    def test_all_404_raises(self):
        dest = self.tmp / "e.bin"
        with self.assertRaises(RuntimeError) as ctx:
            wiz.download_with_resume_and_verify([self.server.url("missing.bin")], dest, self.sha, self.log, self.cancel)
        self.assertIn("HTTP 404", str(ctx.exception))


class DiskUsageAndCleanupTests(WizardServerFixture):
    def test_disk_usage_schema(self):
        data = json.loads(urllib.request.urlopen(BASE + "/api/disk-usage", timeout=15).read())
        self.assertIn("images", data)
        self.assertIn("volumes", data)
        self.assertIsInstance(data["dataset_gb"], (int, float))
        self.assertIsInstance(data["models_gb"], (int, float))
        names = [im["name"] for im in data["images"]]
        self.assertIn("r2s2r-isaac:6.2.0", names)
        self.assertIn("isaac_nav_ros2:jazzy", names)
        for im in data["images"]:
            self.assertIsInstance(im["present"], bool)

    def _post_cleanup(self, payload):
        req = urllib.request.Request(
            BASE + "/api/cleanup",
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"},
        )
        try:
            resp = urllib.request.urlopen(req, timeout=5)
            return resp.status, json.loads(resp.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_cleanup_rejects_missing_confirm(self):
        code, body = self._post_cleanup({"mode": "caches"})
        self.assertEqual(code, 400)

    def test_cleanup_rejects_false_confirm(self):
        code, body = self._post_cleanup({"mode": "caches", "confirm": False})
        self.assertEqual(code, 400)

    def test_cleanup_rejects_invalid_mode(self):
        code, body = self._post_cleanup({"mode": "everything", "confirm": True})
        self.assertEqual(code, 400)


class PublishScriptTests(unittest.TestCase):
    def test_publish_bash_syntax(self):
        r = subprocess.run(["bash", "-n", str(REPO / "scripts" / "publish_release_assets.sh")], capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr.decode()[:300])

    def test_setup_bash_syntax(self):
        r = subprocess.run(["bash", "-n", str(REPO / "scripts" / "setup.sh")], capture_output=True)
        self.assertEqual(r.returncode, 0, r.stderr.decode()[:300])

    def test_publish_no_personal_paths(self):
        text = (REPO / "scripts" / "publish_release_assets.sh").read_text()
        self.assertNotIn("/home/yu", text)
        self.assertNotIn("/home/mt", text)


class WorkflowFileTests(unittest.TestCase):
    def test_workflow_valid_yaml(self):
        try:
            import yaml
        except Exception:
            self.skipTest("pyyaml not installed")
        data = yaml.safe_load((REPO / ".github" / "workflows" / "publish-ros2-image.yml").read_text())
        self.assertIn("jobs", data)
        perms = data.get("permissions", {})
        self.assertEqual(perms.get("packages"), "write")
        text = (REPO / ".github" / "workflows" / "publish-ros2-image.yml").read_text()
        self.assertIn("ghcr.io/manifoldtechltd/isaac_nav_ros2", text)
        self.assertIn("docker/Dockerfile.ros2", text)


class WebuiFirstRunTests(unittest.TestCase):
    def test_webui_js_parses(self):
        html = (REPO / "webui" / "static" / "index.html").read_text()
        scripts = re.findall(r"<script>(.*?)</script>", html, re.S)
        self.assertTrue(scripts)
        probe = REPO / "tests" / "_webui_probe.js"
        probe.write_text("\n".join(scripts))
        try:
            r = subprocess.run(["node", "--check", str(probe)], capture_output=True)
            self.assertEqual(r.returncode, 0, r.stderr.decode()[:400])
        finally:
            probe.unlink(missing_ok=True)

    def test_webui_first_run_symbols(self):
        html = (REPO / "webui" / "static" / "index.html").read_text()
        for sym in ("btnFirstRunOns2", "btnFirstRunRua", "firstRunOns2Demo", "firstRunRuaDemo"):
            self.assertIn(sym, html)


def test_hf_cache_has_rejects_partial_download(tmp_path, monkeypatch):
    monkeypatch.setenv("HOME", str(tmp_path))
    cache = tmp_path / ".cache" / "huggingface" / "hub" / "models--org--demo"
    snap = cache / "snapshots" / "rev1"
    blobs = cache / "blobs"
    snap.mkdir(parents=True)
    blobs.mkdir(parents=True)
    # 1. Partial sharded checkpoint (missing shard 2) must return False
    (snap / "model.safetensors.index.json").write_text(json.dumps({
        "weight_map": {"a": "model-00001-of-00002.safetensors", "b": "model-00002-of-00002.safetensors"}
    }))
    (snap / "model-00001-of-00002.safetensors").write_bytes(b"x")
    assert wiz._hf_cache_has("org/demo") is False
    # 2. Complete shards but lingering .incomplete blob must return False
    (snap / "model-00002-of-00002.safetensors").write_bytes(b"y")
    inc = blobs / "abc.incomplete"
    inc.write_bytes(b"part")
    assert wiz._hf_cache_has("org/demo") is False
    # 3. Complete shards and no .incomplete blob returns True
    inc.unlink()
    assert wiz._hf_cache_has("org/demo") is True
