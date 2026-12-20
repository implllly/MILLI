"""Offline report regressions. Render in memory without a simulator or a web server."""
from base64 import b64decode
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from milli_eval import protocol_v2, report
from milli_eval.common import load
from milli_eval.v2_rules import PUBLIC


HAN = re.compile(r"[\u3400-\u9fff]")
LOCALES = ["ja", "ko", "fr", "de", "es"]


class ReportUI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = protocol_v2.catalog()
        rows = []
        for task in cls.catalog:
            row = dict(task=task, media=dict(inputs={}, global_video=None), native_strict=False,
                       native_checks={"solver": False}, fault="solver_warning")
            protocol_v2.project(row, {"fault": "solver_warning"})
            rows.append(row)
        cls.page = report.html(rows, {"milli": {}})
        cls.payload = {name: json.loads(body) for name, body in re.findall(
            r'<script\b[^>]*\bid="(data|locale-data)"[^>]*>(.*?)</script>', cls.page, re.S)}
        cls.locale = cls.payload["locale-data"]

    def test_all_task_and_label_translations(self):
        self.assertEqual(len(self.catalog), 63)
        self.assertEqual(self.locale["tasks"].keys(), self.catalog.keys())
        labels = {s.split("|")[0].strip() for s in re.findall(r'data-(?:t|label)="([^"]+)"', self.page)}
        for name in ("app.js", "points.js", "language.js"):
            script = (report.WEB / name).read_text(encoding="utf8")
            # title() gets translations from the task catalog, keyed by task ID.
            script = re.sub(r"function title\(task\).*?\n}", "", script, flags=re.S)
            labels.update(s.strip() for s in re.findall(r'tr\("([^"]+)"', script))
            labels.update(s.strip() for s in re.findall(r'"([^"\n|]+)\|[\u3400-\u9fff]', script))
        self.assertFalse(labels - self.locale["labels"].keys())
        for name in ("tasks", "labels"):
            table = load(report.WEB / (name + ".json"))
            self.assertTrue(table)
            self.assertEqual(table, self.locale[name])
            for key, translations in table.items():
                with self.subTest(table=name, key=key):
                    self.assertIsInstance(translations, list)
                    self.assertEqual(len(translations), len(LOCALES))
                    for lang, text in zip(LOCALES, translations):
                        self.assertTrue(isinstance(text, str) and text.strip(), lang)

    def test_all_chinese_rule_fields_have_english_in_their_table_and_page(self):
        tables = {key: load(report.WEB / f"rules-{key}.json")
                  for key in ("precision", "assembly", "everyday")}
        self.assertEqual(self.payload["data"]["rules"].keys(), self.catalog.keys())
        embedded = self.locale["terms"]
        for task, info in self.catalog.items():
            native = info["native_id"]
            name = "everyday" if isinstance(native, str) else "precision" if native < 10 else "assembly"
            rules = protocol_v2.rules(task)
            public = {rule.key for rule in rules.values() if rule.group in PUBLIC}
            displayed = self.payload["data"]["rules"][task]
            with self.subTest(task=task):
                self.assertEqual({r["key"] for r in displayed}, public)
                self.assertTrue(all(r["group"] in PUBLIC for r in displayed))
            for rule in rules.values():
                for source in (rule.requirement, rule.window, rule.unit):
                    if not HAN.search(source):
                        continue
                    with self.subTest(task=task, rule=rule.key, source=source):
                        # Check each table independently. Global merging could hide a missing shared key.
                        sources = [tables[name].get(source)]
                        if rule.key in public:
                            sources.append(embedded.get(source))
                        for text in sources:
                            self.assertIsInstance(text, str)
                            self.assertTrue(text.strip())
                            self.assertNotRegex(text, HAN)

    def test_public_page_contains_only_result_and_safety_evidence(self):
        for row in self.payload["data"]["episodes"]:
            with self.subTest(task=row["task"]):
                self.assertTrue({"native_strict", "native_checks", "fault", "strict"}.isdisjoint(row))
                result = row["v2"]
                self.assertTrue({"strict", "diagnostics"}.isdisjoint(result))
                self.assertEqual(set(result["groups"]), set(PUBLIC))
                self.assertEqual(result["checks"].keys(), protocol_v2.public_rules(row["task"]).keys())
                self.assertEqual(row["failed_checks"], result["failed"])
        self.assertNotIn("solver_warning", self.page)
        self.assertNotIn("Strict SR", self.page)

    def test_offline_brand_assets(self):
        wordmark = (report.BRAND / "wordmark-small.svg").read_text(encoding="utf8").strip()
        self.assertTrue(wordmark.startswith("<svg"))
        self.assertIn(wordmark, self.page)
        icon = re.search(r'href="data:image/svg\+xml;base64,([^"]+)"', self.page)
        self.assertIsNotNone(icon)
        self.assertEqual(b64decode(icon[1], validate=True), (report.BRAND / "mark.svg").read_bytes())
        css = "\n".join(re.findall(r"<style\b[^>]*>(.*?)</style>", self.page, re.S))
        faces = re.findall(r"@font-face\s*\{([^}]+)\}", css)
        fonts = [p.read_bytes() for p in report.BRAND.glob("*.woff2")]
        self.assertGreaterEqual(len(fonts), 3)
        self.assertEqual(len(faces), len(fonts))
        for face in faces:
            src = re.search(r"""url\(\s*['"]?data:font/woff2;base64,([A-Za-z0-9+/=]+)""", face)
            self.assertIsNotNone(src)
            data = b64decode(src[1], validate=True)
            self.assertTrue(data.startswith(b"wOF2"))
            self.assertTrue(data in fonts, "Unexpected font in report")
            fonts.remove(data)

    def test_credit_formulas_have_english_labels(self):
        import ast
        words = sorted(load(report.WEB / "formulas.json").items(), key=lambda pair: -len(pair[0]))
        for module in ("precision", "assembly", "everyday"):
            path = report.WEB.parent / f"credit_{module}.py"
            for node in ast.walk(ast.parse(path.read_text(encoding="utf8"))):
                if not isinstance(node, ast.Constant) or not isinstance(node.value, str):
                    continue
                if not HAN.search(node.value):
                    continue
                text = node.value
                for source, target in words:
                    text = text.replace(source, target)
                self.assertNotRegex(text, HAN, f"{module} line {node.lineno}")

    def test_default_is_english_without_browser_language_detection(self):
        self.assertRegex(self.page, r'<html\b[^>]*\blang="en"')
        self.assertNotRegex(self.page, r"\bnavigator\s*\.\s*languages?\b")
        self.assertIn((report.WEB / "language.js").read_text(encoding="utf8").strip(), self.page)

    @unittest.skipUnless(shutil.which("node"), "Optional JS runtime check requires Node.js")
    def test_functional_badges_and_rates_ignore_developer_verdicts(self):
        script = (report.WEB / "app.js").read_text(encoding="utf8")
        # Run the actual display helpers. Skip only the initial DOM render.
        harness = r"""
        const code = require("fs").readFileSync(0, "utf8").replace(/setup\(\);\s*$/, "");
        const document = {
          getElementById: () => ({textContent: "{}"}), querySelectorAll: () => [], addEventListener: () => {}
        };
        const view = new Function("document", "window", "tr", code +
          "\nreturn {outcome, badge, rate, verdict};")(document, {addEventListener: () => {}}, en => en);
        const row = {score_status:"scored", functional:true, strict:false,
          v2:{functional:"PASS", strict:"FAIL", groups:{safety:"FAIL"}}};
        const missing = {...row, functional:null, v2:{functional:"UNKNOWN", strict:"FAIL"}};
        const failed = {...row, functional:false, strict:true, v2:{functional:"FAIL"}};
        const legacy = {score_status:"scored", strict:true};
        const values = [row, missing, failed, legacy].map(
          r => [view.verdict(r), view.badge(r), view.outcome(r)]);
        console.log(JSON.stringify([values, view.rate({functional_rate:null, strict_rate:1})]));
        """
        run = subprocess.run([shutil.which("node"), "-e", harness], input=script, encoding="utf8",
                             capture_output=True, timeout=10)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(json.loads(run.stdout), [
            [[True, "good", "Passed"], [None, "pill", "Unknown"], [False, "fail", "Failed"],
             [True, "good", "Passed"]], "—"])

    @unittest.skipUnless(shutil.which("node"), "Optional JS runtime check requires Node.js")
    def test_locale_selection_with_non_english_browser(self):
        # Run just the language selector with a Japanese browser and no persistent state.
        script = (report.WEB / "language.js").read_text(encoding="utf8")
        harness = """
        const code = require("fs").readFileSync(0, "utf8");
        const select = new Function("location", "navigator", "document",
                                    code + "\\nreturn [language, locales];");
        const browser = {language: "ja-JP", languages: ["ja-JP", "ja"]};
        const document = {getElementById: () => ({textContent: "{}"})};
        const results = ["", "?lang=invalid", "?lang=zh-CN", "?lang=de"].map(
            search => select({search}, browser, document));
        console.log(JSON.stringify(results));
        """
        run = subprocess.run([shutil.which("node"), "-e", harness], input=script, encoding="utf8",
                             capture_output=True, timeout=10)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(json.loads(run.stdout), [[lang, LOCALES] for lang in ("en", "en", "zh-CN", "de")])


if __name__ == "__main__":
    unittest.main()
