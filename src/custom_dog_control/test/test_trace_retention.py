#!/usr/bin/env python3
from pathlib import Path
import runpy
import struct
import tempfile
import unittest

retention = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch/trace_retention.py'))
prune = retention['prune']


class TraceRetentionTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def run_dir(self, index, *, mode='real', data=True):
        run = self.root / f'2026-12-23-01-30-{index:02d}-123456-board-73'
        path = run / 'cycle-trace'
        path.mkdir(parents=True)
        (run / 'launch.log').write_text(f'Cycle trace: {path}; test')
        (run / 'real-controllers.yaml').write_text(
            'type: custom_dog_control/NmpcWbcController\n    hardware_mode: ' + mode + '\n')
        (run / 'control-diagnostics.jsonl').write_text('kept')
        for kind, name in enumerate(('controller', 'hardware', 'wbc_replay'), 1):
            record = struct.pack('<8sHHIII40x', b'DGCYCL01', 1, 64, 100, kind, 0x01020304)
            (path / f'{name}.00000.bin').write_bytes(record + (bytes(100) if data else b''))
        return path

    def test_preview_then_remove_only_old_real_traces(self):
        dirs = [self.run_dir(i) for i in range(5)]
        empty = self.run_dir(6, data=False)
        self.assertEqual(set(prune(self.root)), {dirs[0], dirs[1], empty})
        self.assertTrue(all(d.exists() for d in dirs))
        retention['finish'](dirs[-1])
        self.assertEqual([d.exists() for d in dirs], [False, False, True, True, True])
        self.assertFalse(empty.exists())
        for d in dirs:
            self.assertEqual((d.parent / 'control-diagnostics.jsonl').read_text(), 'kept')
            self.assertTrue((d.parent / 'real-controllers.yaml').exists())
            self.assertTrue((d.parent / 'launch.log').exists())
        self.assertFalse(prune(self.root, apply=True))

    def test_startup_catches_up_without_counting_new_empty_run(self):
        old = [self.run_dir(i) for i in range(5)]
        current = self.root / '2026-12-28-14-30-55-123456-board-92' / 'cycle-trace'
        current.mkdir(parents=True)
        retention['prepare'](current)
        self.assertTrue(current.is_dir())
        self.assertEqual([d.exists() for d in old], [False, False, True, True, True])
        self.assertTrue(all((d.parent / 'launch.log').exists() for d in old))

    def test_open_unknown_corrupt_simulation_and_symlinks_are_skipped(self):
        cases = [self.run_dir(i) for i in range(5)]
        sim = self.run_dir(5, mode='gazebo')
        (cases[1] / 'note').write_text('unowned')
        (cases[2] / 'controller.00000.bin').write_bytes(bytes(800))
        (cases[3] / 'controller.00001.bin').symlink_to(cases[0] / 'controller.00000.bin')
        (cases[4].parent / 'launch.log').write_text('another project')
        for i in range(6, 9):
            self.run_dir(i)
        with (cases[0] / 'controller.00000.bin').open('rb'):
            self.assertFalse(prune(self.root, apply=True))
        self.assertTrue(all(d.exists() for d in cases + [sim]))
        self.assertEqual(set(prune(self.root)), {cases[0]})
        (self.root / 'link').symlink_to(self.root)
        with self.assertRaises(ValueError):
            prune(self.root / 'link', apply=True)


if __name__ == '__main__':
    unittest.main()
