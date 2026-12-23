"""Automated tests for install.sh and scripts/setup_wizard.py."""
import json
import re
import subprocess
import sys
import time
import unittest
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
