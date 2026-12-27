import importlib.util
import hashlib
import yaml
from pathlib import Path
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from map_helper import execute, read_map
from map_store import latest_map


class MapFiles(unittest.TestCase):
    def setUp(self):
        # Test caller may choose an artifact directory through TMPDIR.
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        (self.root / 'sample.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([0, 255, 80, 170]))
        (self.root / 'sample.yaml').write_text(
            'image: sample.pgm\nresolution: 0.05\norigin: [1.0, 2.0, 0.3]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')

    def tearDown(self):
        self.temp.cleanup()

    def test_compatibility_and_atomic_points(self):
        saved = read_map(self.root / 'sample.yaml')
        self.assertEqual(saved.map_id, latest_map(self.root).map_id)
        tasks = {'货架 A': {'x': 1.0, 'y': 2.0, 'yaw': 0.3}}
        result = execute(self.root, 'save_points', {'map_id': saved.map_id, 'tasks': tasks})
        self.assertEqual(result['tasks'], tasks)
        self.assertEqual(execute(self.root, 'get_points', {'map_id': saved.map_id})['tasks'], tasks)
        self.assertEqual(list(self.root.glob('*.tmp')), [])
        (self.root / 'sample.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([1, 255, 80, 170]))
        with self.assertRaises(ValueError):
            execute(self.root, 'save_points', {'map_id': saved.map_id, 'tasks': tasks})
        self.assertEqual(execute(self.root, 'get_points', {'map_id': read_map(self.root / 'sample.yaml').map_id})['tasks'], {})

    def test_default_interpretation_preserves_existing_id_and_normalizes_spelling(self):
        path = self.root / 'sample.yaml'
        saved = read_map(path)
        legacy = hashlib.sha256(bytes([0, 255, 80, 170]))
        legacy.update(repr((2, 2, .05, (1., 2., .3))).encode('ascii'))
        self.assertEqual(saved.map_id, legacy.hexdigest())
        document = yaml.safe_load(path.read_text())
        document.update(mode='TRINARY', negate=False, occupied_thresh=.650, free_thresh=.250)
        path.write_text(yaml.safe_dump(document))
        self.assertEqual(read_map(path).map_id, saved.map_id)
        self.assertEqual(latest_map(self.root, saved).map_id, saved.map_id)

    def test_each_interpretation_change_invalidates_cached_id_and_old_points(self):
        path = self.root / 'sample.yaml'
        original = yaml.safe_load(path.read_text())
        old = read_map(path)
        tasks = {'A': {'x': 1., 'y': 2., 'yaw': 0.}}
        execute(self.root, 'save_points', {'map_id': old.map_id, 'tasks': tasks})
        point_bytes = old.points_path.read_bytes()
        ids = set()
        for key, value in [('mode', 'scale'), ('mode', 'raw'), ('negate', 1),
                           ('occupied_thresh', .7), ('free_thresh', .2)]:
            with self.subTest(field=key, value=value):
                path.write_text(yaml.safe_dump(dict(original, **{key: value})))
                current = read_map(path)
                self.assertNotEqual(current.map_id, old.map_id)
                self.assertEqual(latest_map(self.root, old).map_id, current.map_id)
                self.assertEqual(execute(self.root, 'get_points', {'map_id': current.map_id})['tasks'], {})
                with self.assertRaisesRegex(ValueError, 'map_changed'):
                    execute(self.root, 'select_map', {'map_id': old.map_id})
                self.assertEqual(old.points_path.read_bytes(), point_bytes)
                ids.add(current.map_id)
        self.assertEqual(len(ids), 5)

    def test_invalid_interpretation_is_not_selectable(self):
        path = self.root / 'sample.yaml'
        original = yaml.safe_load(path.read_text())
        for change in [{'mode': 'unknown'}, {'free_thresh': .8}, {'occupied_thresh': float('nan')}]:
            with self.subTest(change=change):
                path.write_text(yaml.safe_dump(dict(original, **change)))
                with self.assertRaises(ValueError):
                    read_map(path)
                self.assertEqual(execute(self.root, 'list_maps', {})['maps'], [])
        original.pop('negate')
        path.write_text(yaml.safe_dump(original))
        self.assertEqual(execute(self.root, 'list_maps', {})['maps'], [])

    def test_overwrite_and_nonfinite(self):
        with self.assertRaises(ValueError):
            execute(self.root, 'save_target', {'name': 'sample'})
        self.assertEqual(execute(self.root, 'save_target', {'name': 'sample', 'overwrite': True})['target'],
                         str(self.root / 'sample'))
        with self.assertRaises(ValueError):
            execute(self.root, 'save_target', {'name': '../outside'})
        with self.assertRaises(ValueError):
            execute(self.root, 'save_points', {'map_id': latest_map(self.root).map_id,
                    'tasks': {'A': {'x': float('nan'), 'y': 0, 'yaw': 0}}})

    def test_saved_map_initializes_origin_once_and_preserves_user_points(self):
        result = execute(self.root, 'saved_map', {'name': 'sample', 'initialize_mapping_origin': True})
        self.assertEqual(result['tasks'], {'建图起点': {'x': 0., 'y': 0., 'yaw': 0.}})
        saved = read_map(self.root / 'sample.yaml')
        self.assertEqual(saved.origin, (1., 2., .3))  # Grid corner is not the robot origin.
        tasks = {'用户起点': {'x': .1, 'y': .2, 'yaw': .3}}
        execute(self.root, 'save_points', {'map_id': saved.map_id, 'tasks': tasks})
        self.assertEqual(execute(self.root, 'saved_map', {'name': 'sample', 'initialize_mapping_origin': True})['tasks'], tasks)

    def test_legacy_saved_map_does_not_invent_mapping_origin(self):
        result = execute(self.root, 'saved_map', {'name': 'sample'})
        self.assertEqual(result['tasks'], {})
        self.assertFalse(read_map(self.root / 'sample.yaml').points_path.exists())

    def test_select_map_returns_only_matching_point_snapshot(self):
        saved = read_map(self.root / 'sample.yaml')
        self.assertEqual(execute(self.root, 'select_map', {'map_id': saved.map_id})['tasks'], {})
        tasks = {'A': {'x': 1, 'y': 2, 'yaw': 0}}
        execute(self.root, 'save_points', {'map_id': saved.map_id, 'tasks': tasks})
        selected = execute(self.root, 'select_map', {'map_id': saved.map_id})
        self.assertEqual(selected['tasks'], tasks)
        self.assertEqual(selected['path'], str(self.root / 'sample.yaml'))
        saved.points_path.write_text('map_id: wrong-map\ntasks: {}\n')
        with self.assertRaises(ValueError):
            execute(self.root, 'select_map', {'map_id': saved.map_id})


if __name__ == '__main__':
    unittest.main()
