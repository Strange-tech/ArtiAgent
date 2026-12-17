"""Design references are advisory, read on demand and tied to a frozen session."""

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from generation import launch, session
from modeling.export import save


class Guides(unittest.TestCase):
    topics = {
        "local_repair",
        "joint_taxonomy",
        "retention_strategies",
        "assembly_strategies",
        "fdm_design_priors",
    }

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        base = Path(tmp.name).resolve()
        self.root = base / "experiment"
        self.seed = self.root / "seed"
        self.seed.mkdir(parents=True)
        save(self.seed / "constraints.json", {"compile_limit": 1})

    def freeze(self, physical=True):
        if physical:
            save(self.seed / "source.json", {"joints": []})
        manifest = dict(
            mode="fabrication" if physical else "virtual",
            seed=session.tree(self.seed),
            sdk=session.code(),
        )
        save(self.root / "manifest.json", manifest)
        self.anchor = session.key(manifest)

    def manual(self, **args):
        return session.call(self.root, self.anchor, "manual", args)["result"]

    def test_physical_index_and_separate_documents(self):
        self.freeze()
        docs = self.manual()
        self.assertEqual(docs["stage"], "fabrication")
        self.assertEqual(docs["contract"], {"compile_limit": 1})
        self.assertTrue(docs["joint_selection"])
        self.assertEqual(
            docs["optimization"], (session.ROOT / "skills/refinement.md").read_text(encoding="utf-8")
        )
        self.assertEqual(set(docs["references"]), self.topics)
        for topic in self.topics:
            with self.subTest(topic=topic):
                path = session.ROOT / "skills/references" / f"{topic}.md"
                content = path.read_text(encoding="utf-8")
                self.assertTrue(content.strip())
                self.assertNotIn(content, str(docs))
                self.assertEqual(
                    self.manual(reference=topic),
                    dict(reference=topic, content=content),
                )

    def test_virtual_modeling_has_no_fabrication_index_or_access(self):
        self.freeze(physical=False)
        docs = self.manual()
        self.assertEqual(docs["stage"], "virtual")
        self.assertTrue(docs["modeling"])
        self.assertNotIn("references", docs)
        self.assertNotIn("joint_selection", docs)
        for name in self.topics:
            with self.assertRaisesRegex(ValueError, "fabrication"):
                self.manual(reference=name)

    def test_only_exact_topic_ids_are_allowed(self):
        self.freeze()
        for name in (
            "../fabrication",
            "/etc/passwd",
            "joint_taxonomy.md",
            "Joint_Taxonomy",
            "optimization",
            "unknown",
            None,
            [],
        ):
            with (
                self.subTest(name=name),
                self.assertRaisesRegex(ValueError, "reference ID"),
            ):
                self.manual(reference=name)

    def test_read_records_topic_and_digest_without_editing_candidate(self):
        self.freeze()
        before = session.tree(self.seed)
        result = self.manual(reference="assembly_strategies")
        event = json.loads((self.root / "audit.jsonl").read_text())
        self.assertEqual(event["hash"], session.audit(self.root))
        self.assertEqual(event["arguments"], dict(reference="assembly_strategies"))
        self.assertEqual(event["result"], dict(response_sha256=session.key(result)))
        self.assertEqual(event["snapshots"], [])
        self.assertEqual(session.tree(self.seed), before)
        self.assertFalse((self.root / "current").exists())

    def test_wrong_anchor_and_changed_contract_rejected(self):
        self.freeze()
        with self.assertRaisesRegex(ValueError, "Frozen"):
            session.call(self.root, "wrong", "manual", {})
        save(self.seed / "constraints.json", {})
        with self.assertRaisesRegex(ValueError, "Frozen"):
            self.manual(reference="retention_strategies")

    def test_edited_or_linked_reference_invalidates_frozen_session(self):
        # Use a private SDK so the real experiment guides remain untouched.
        sdk = self.root.parent / "sdk"
        refs = sdk / "skills/references"
        refs.mkdir(parents=True)
        (sdk / "main.py").write_text("")
        path = refs / "joint_taxonomy.md"
        path.write_text("frozen text")
        with patch.object(session, "ROOT", sdk):
            self.freeze()
            self.assertEqual(
                self.manual(reference="joint_taxonomy")["content"], "frozen text"
            )
            path.write_text("altered")
            with self.assertRaisesRegex(ValueError, "Frozen"):
                self.manual(reference="joint_taxonomy")
            outside = sdk / "outside.md"
            outside.write_text("frozen text")
            path.unlink()
            try:
                path.symlink_to(outside)
            except OSError as exc:
                if getattr(exc, "winerror", None) != 1314:
                    raise
                path.hardlink_to(outside)
            with self.assertRaisesRegex(ValueError, "Symlinks"):
                self.manual(reference="joint_taxonomy")
            path.unlink()
            refs.rmdir()
            try:
                refs.symlink_to(sdk, target_is_directory=True)
            except OSError as exc:
                if getattr(exc, "winerror", None) != 1314:
                    raise
                # Junctions redirect a directory without the symlink privilege.
                import _winapi

                _winapi.CreateJunction(str(sdk), str(refs))
            with self.assertRaisesRegex(ValueError, "Symlinks"):
                self.manual(reference="joint_taxonomy")

    def test_old_advice_action_explains_migration(self):
        self.freeze()
        with self.assertRaisesRegex(ValueError, "joint_taxonomy"):
            session.call(self.root, self.anchor, "joint_options", {"joint": "pivot"})

    def test_launch_ignores_manual_reads_and_previous_actions(self):
        self.freeze(physical=False)

        def client(*args, **kwargs):
            self.manual()
            if act:
                session.call(self.root, self.anchor, "history", {})
            return SimpleNamespace(returncode=0)

        with (
            patch.object(launch.subprocess, "check_output", return_value="mock"),
            patch.object(launch.subprocess, "run", side_effect=client),
        ):
            # An empty history and a resumed session must both reject reads alone.
            for act in (False, True, False):
                result = launch.launch(self.root, self.anchor, "offline")
                if act:
                    self.assertEqual(result["exit_code"], 0)
                else:
                    self.assertEqual(result["exit_code"], 2)
                    self.assertEqual(result["reason"], "No generation actions recorded")
