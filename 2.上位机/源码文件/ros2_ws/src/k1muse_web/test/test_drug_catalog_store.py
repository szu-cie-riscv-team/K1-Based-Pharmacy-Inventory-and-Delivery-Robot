"""Catalog persistence and shared manager/web normalization, without ROS."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from drug_catalog_store import normalize, load_catalog, save_catalog, execute

CASES = json.loads((Path(__file__).resolve().parents[2] /
                   'k1muse_manager/test/data/drug_catalog_cases.json').read_text())


class DrugCatalogStoreTest(unittest.TestCase):
    def test_shared_documents(self):
        for case in CASES['valid']:
            self.assertEqual(normalize(case['input']), case['drugs'])
        for case in CASES['invalid']:
            with self.subTest(case=case), self.assertRaises(ValueError):
                normalize(case)

    def test_missing_file_reads_default_without_initialization(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'catalog.yaml'
            default = Path(directory) / 'catalog.default.yaml'
            default.write_text('drugs: [{name: 新药甲}]\n')
            self.assertEqual(load_catalog(target, default), [{'name': '新药甲', 'aliases': []}])
            self.assertFalse(target.exists())

    def test_save_empty_and_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'catalog.yaml'
            for case in CASES['valid']:
                self.assertEqual(save_catalog(target, case['input'])['drugs'], case['drugs'])
                self.assertEqual(load_catalog(target, ''), case['drugs'])

    def test_failed_save_keeps_previous_file(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'catalog.yaml'
            save_catalog(target, CASES['valid'][1]['input'])
            before = target.read_bytes()
            with patch('drug_catalog_store.os.replace', side_effect=OSError('test write failed')):
                with self.assertRaises(OSError):
                    save_catalog(target, {'drugs': []})
            self.assertEqual(target.read_bytes(), before)
            self.assertEqual(list(target.parent.iterdir()), [target])

    def test_broken_file_reports_error_and_explicit_save_repairs(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'catalog.yaml'
            target.write_text('drugs: []\ndrugs: []\n')
            result = execute(target, '', 'drug_catalog_get', {})
            self.assertIsNone(result['drugs'])
            self.assertIn('duplicate', result['error'])
            self.assertIn('drugs:', target.read_text())
            save_catalog(target, CASES['valid'][1]['input'])
            self.assertEqual(load_catalog(target, ''), CASES['valid'][1]['drugs'])


if __name__ == '__main__':
    unittest.main()
