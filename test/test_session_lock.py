import multiprocessing
import tempfile
import unittest
from pathlib import Path

from generation.session import _session_lock


def _contend(root, ready, acquired):
    ready.set()
    with _session_lock(root):
        acquired.set()


class SessionLock(unittest.TestCase):
    def test_process_waits_until_failed_call_releases_lock(self):
        ctx = multiprocessing.get_context("spawn")
        ready, acquired = ctx.Event(), ctx.Event()
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            process = ctx.Process(target=_contend, args=(root, ready, acquired))
            try:
                with self.assertRaisesRegex(RuntimeError, "failed call"):
                    with _session_lock(root):
                        process.start()
                        self.assertTrue(ready.wait(30))
                        self.assertFalse(acquired.wait(0.25))
                        raise RuntimeError("failed call")
                process.join(10)
                self.assertEqual(process.exitcode, 0)
                self.assertTrue(acquired.is_set())
            finally:
                if process.is_alive():
                    process.terminate()
                    process.join()
