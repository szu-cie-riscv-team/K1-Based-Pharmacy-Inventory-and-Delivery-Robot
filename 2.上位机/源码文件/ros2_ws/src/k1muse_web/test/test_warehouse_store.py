"""P01 shared formats and P03 map-sidecar persistence, without ROS/hardware."""
import copy
import json
from pathlib import Path
import sys
import subprocess
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from warehouse_store import (parse_warehouse_document, validate_warehouse_document,
                             warehouse_path, parse_warehouse_arguments,
                             MAX_WAREHOUSE_BYTES)
from map_helper import execute, read_map

FIXTURE = json.loads((Path(__file__).resolve().parents[2] /
                     'k1muse_manager/test/data/warehouse_cases.json').read_text(encoding='utf-8'))


class WarehouseStoreTest(unittest.TestCase):
    def test_shared_invalid_documents(self):
        for case in FIXTURE['invalid_cases']:
            with self.subTest(case=case['name']):
                document = copy.deepcopy(FIXTURE['document'])
                keys = case['pointer'].lstrip('/').split('/')
                parent = document
                for key in keys[:-1]:
                    parent = parent[int(key)] if isinstance(parent, list) else parent[key]
                parent[keys[-1]] = case['value']
                with self.assertRaises(ValueError):
                    validate_warehouse_document(document)
        for text in FIXTURE['invalid_json']:
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_warehouse_document(text)
        text = json.dumps(FIXTURE['document'], ensure_ascii=False)
        with self.assertRaises(ValueError):
            parse_warehouse_document(text.replace('"revision": 1', '"revision": 1e999'))
        with self.assertRaises(ValueError):
            parse_warehouse_document(text.replace('"revision": 1', '"revision": 1,"revision":2'))
        with self.assertRaises(ValueError):
            parse_warehouse_document(text.replace('"x_m": 1', '"x_m": 1,"\\u0078_m":1'))

    def test_round_trip_preserves_identity_order_and_partial_values(self):
        document = copy.deepcopy(FIXTURE['document'])
        document['layout']['anchor'] = None
        levels = document['layout']['shelves'][0]['levels']
        levels.pop(0)
        levels[0]['qr'] = {'left': None, 'right': None}
        levels[0]['fetch'] = {key: None for key in levels[0]['fetch']}
        self.assertIs(validate_warehouse_document(document), document)
        loaded = parse_warehouse_document(json.dumps(document))
        self.assertEqual(loaded, document)
        self.assertEqual(loaded['layout']['shelves'][0]['levels'][0]['layer'], 12)



class WarehouseFilesTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        (self.root / 'sample.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([0, 255, 80, 170]))
        (self.root / 'sample.yaml').write_text('image: sample.pgm\nresolution: 0.05\norigin: [0,0,0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        self.saved = read_map(self.root / 'sample.yaml')
        self.document = copy.deepcopy(FIXTURE['document'])
        del self.document['revision']
        self.document['map_id'] = self.saved.map_id
        execute(self.root, 'save_points', {'map_id': self.saved.map_id,
                'tasks': {'货架 A': {'x': 1, 'y': 1, 'yaw': 1.5707963267948966}}})

    def tearDown(self):
        self.temp.cleanup()

    def sync(self, revision=0):
        return execute(self.root, 'warehouse_sync', {'map_id': self.saved.map_id,
                       'base_revision': revision, 'document': self.document})

    def test_saved_geometry_preview_does_not_need_manager(self):
        self.sync()
        config = self.root / 'fetch.yaml'
        config.write_text('geometry: {lift_zero_height_m: 0.222, color_optical_origin_xy_in_base_m: [0.14, 0.015]}\n'
                          'grasp: {mode: front, front: {calibration_confirmed: true}}\n')
        loaded = execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id}, str(config))
        self.assertEqual(loaded['configured_capabilities']['geometry']['lift_zero_height_m'], .222)
        self.assertEqual(loaded['configured_capabilities']['grasp']['mode'], 'front')
        self.assertNotIn('manager', loaded)
        config.write_text('geometry: {lift_zero_height_m: .nan}\n')
        loaded = execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id}, str(config))
        self.assertIn('configuration_error', loaded)
        self.assertEqual(loaded['document']['revision'], 1)
        self.assertNotIn('configured_capabilities', loaded)

    def test_round_trip_revision_and_selected_map_points_without_navigation(self):
        before = execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
        self.assertIsNone(before['document'])
        self.assertEqual(before['synced_revision'], 0)
        self.assertIn('货架 A', before['points'])
        self.assertEqual(self.sync(), {'map_id': self.saved.map_id,
                         'synced_revision': 1, 'restart_required': True})
        self.assertEqual(warehouse_path(self.saved).name,
                         'sample.' + self.saved.map_id[:12] + '.warehouse.json')
        loaded = execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
        self.assertEqual(loaded['document'], dict(self.document, revision=1))
        self.assertEqual(self.sync(1)['synced_revision'], 2)
        with self.assertRaisesRegex(ValueError, 'warehouse_revision_changed'):
            self.sync(1)

    def test_map_interpretation_change_does_not_rebind_existing_warehouse(self):
        self.sync()
        original = warehouse_path(self.saved).read_bytes()
        path = self.root / 'sample.yaml'
        path.write_text(path.read_text().replace('negate: 0', 'negate: 1'))
        current = read_map(path)
        self.assertNotEqual(current.map_id, self.saved.map_id)
        with self.assertRaisesRegex(ValueError, 'map_changed'):
            execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
        loaded = execute(self.root, 'warehouse_get', {'map_id': current.map_id})
        self.assertIsNone(loaded['document'])
        self.assertEqual(loaded['points'], {})
        self.assertEqual(warehouse_path(self.saved).read_bytes(), original)

    def test_legacy_read_is_editor_only_and_sync_preserves_original(self):
        legacy = dict(copy.deepcopy(self.document), schema_version=1, revision=4)
        for shelf in legacy['layout']['shelves']:
            for level in shelf['levels']:
                q = level['qr']['left']
                level['qr'] = dict(q, cell=shelf['id'] + '_' + str(level['layer']))
                if level['fetch'] is not None:
                    level['fetch']['color'] = 'red'
        original = json.dumps(legacy, ensure_ascii=False).encode('utf-8')
        path = warehouse_path(self.saved)
        path.write_bytes(original)
        with self.assertRaisesRegex(ValueError, 'schema_v1_requires_web_migration'):
            parse_warehouse_document(original.decode('utf-8'))
        loaded = execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
        self.assertTrue(loaded['migration_required'])
        self.assertEqual(path.read_bytes(), original)
        migrated = loaded['document']
        self.assertEqual(migrated['schema_version'], 2)
        self.assertIsNone(migrated['layout']['shelves'][0]['levels'][0]['qr']['right'])
        self.assertEqual(migrated['layout']['anchor'], legacy['layout']['anchor'])
        del migrated['revision']
        self.document = migrated
        self.assertEqual(self.sync(4)['synced_revision'], 5)
        self.assertEqual(path.with_name(path.name + '.v1-r4.bak').read_bytes(), original)
        self.assertFalse(execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})['migration_required'])

    def test_anchor_changes_and_map_mismatch_do_not_overwrite(self):
        self.sync()
        original = warehouse_path(self.saved).read_bytes()
        self.document['layout']['anchor']['point_pose']['x_m'] += .01
        with self.assertRaisesRegex(ValueError, 'warehouse_anchor_changed'):
            self.sync(1)
        self.document['map_id'] = '0' * 64
        with self.assertRaisesRegex(ValueError, 'map_changed'):
            self.sync(1)
        self.assertEqual(original, warehouse_path(self.saved).read_bytes())
        (self.root / 'sample.pgm').write_bytes(b'P5\n2 2\n255\n' + bytes([1, 255, 80, 170]))
        with self.assertRaisesRegex(ValueError, 'map_changed'):
            execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})

    def test_atomic_replace_and_fsync_failures_preserve_previous_document(self):
        self.sync()
        original = warehouse_path(self.saved).read_bytes()
        for operation in ('os.replace', 'os.fsync'):
            with self.subTest(operation=operation):
                with patch('warehouse_store.' + operation, side_effect=OSError('injected failure')):
                    with self.assertRaisesRegex(ValueError, 'warehouse_io_error'):
                        self.sync(1)
                self.assertEqual(original, warehouse_path(self.saved).read_bytes())
                self.assertEqual(list(self.root.glob('.*.tmp')), [])

    def test_bad_files_and_utf8_size_limit(self):
        path = warehouse_path(self.saved)
        for raw in (b'{"schema_version":1,"schema_version":1}', b'\xff'):
            path.write_bytes(raw)
            with self.assertRaisesRegex(ValueError, 'warehouse_invalid'):
                execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
        path.write_bytes(b' ' * (MAX_WAREHOUSE_BYTES + 1))
        with self.assertRaisesRegex(ValueError, 'warehouse_too_large'):
            execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
        path.unlink()
        self.document['layout']['anchor'] = None
        self.document['layout']['shelves'][0]['name'] = '药' * 22000
        with self.assertRaisesRegex(ValueError, 'warehouse_too_large'):
            self.sync()
        self.assertFalse(path.exists())
        self.assertEqual(parse_warehouse_arguments('{}' + ' ' * (MAX_WAREHOUSE_BYTES - 2)), {})
        with self.assertRaisesRegex(ValueError, 'warehouse_too_large'):
            parse_warehouse_arguments('"' + '药' * 22000 + '"')
        with self.assertRaisesRegex(ValueError, 'warehouse_invalid'):
            parse_warehouse_arguments('{"map_id":"a","map_id":"b"}')

    def test_unfinished_model_and_helper_cli_use_structured_arguments(self):
        self.document['layout']['anchor'] = None
        self.document['layout']['shelves'][0]['name'] = '$(false) `false` 测试货架'
        self.document['layout']['shelves'][0]['levels'][0]['fetch'] = None
        args = {'map_id': self.saved.map_id, 'base_revision': 0, 'document': self.document}
        result = subprocess.run([sys.executable, str(Path(__file__).parents[1] / 'scripts/map_helper.py'),
                                 str(self.root), 'warehouse_sync', json.dumps(args, ensure_ascii=False)],
                                capture_output=True, text=True, check=True)
        self.assertEqual(json.loads(result.stdout)['synced_revision'], 1)
        self.assertEqual(execute(self.root, 'warehouse_get', {'map_id': self.saved.map_id})
                         ['document']['layout']['shelves'][0]['name'],
                         '$(false) `false` 测试货架')


if __name__ == '__main__':
    unittest.main()
