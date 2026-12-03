#!/usr/bin/env python3
import argparse
import csv
import json
from pathlib import Path
import tempfile
import unittest
from calibrate_b2_auc import MATCH_KEYS, calibrate


class CalibrationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        metadata = {'auc_algorithm': 'depth_matched_auc_v1',
                    'B2.Geometry.MinMatchedFeatures': '10', 'B2.Geometry.MinMatchRatio': '.15',
                    'B2.Geometry.MinValidFeatures': '10', 'B2.Geometry.MinValidMatchRatio': '.4',
                    'B2.Geometry.MinDepthMeters': '.3', 'B2.Geometry.MaxDepthMeters': '5',
                    'B2.Geometry.BackgroundExclusionDilateRadius': '3',
                    'B2.Geometry.Decision.MinBackgroundSamples': '50', 'yolo_model_sha256': 'test'}
        metadata.update(zip(MATCH_KEYS, ['.1', '10', '.9', '10']))
        (self.root / 'b2_metadata.txt').write_text(''.join(f'{k}={v}\n' for k, v in metadata.items()))
        self.rows = [dict(frame_id=str(i), instance_id='0', auc_3d=str(.5 + i / 1000),
                          delta_3d_m=str(i / 100000), evidence_sufficient='1',
                          auc_geometry_state='GEOM_NOT_EVALUATED',
                          auc_reference_reliable='1', auc_matched_count='20', background_sample_count='60')
                     for i in range(101)]
        with (self.root / 'labels.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['evidence_csv', 'frame_id', 'instance_id', 'label'])
            writer.writerows(['evidence.csv', i, 0, 'static'] for i in range(101))
        self.args = argparse.Namespace(labels=self.root / 'labels.csv', output=self.root / 'thresholds.yaml',
                                       static_quantile=.95, moving_quantile=.99,
                                       minimum_delta_gap_m=.01, min_static_frames=100)

    def write_rows(self):
        with (self.root / 'evidence.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.rows[0]))
            writer.writeheader()
            writer.writerows(self.rows)

    def test_empirical_baseline_and_metres(self):
        self.write_rows()
        calibrate(self.args)
        report = json.loads(self.args.output.with_suffix('.json').read_text())
        t = report['thresholds']
        self.assertAlmostEqual(t['StaticThreshold'], .595)
        self.assertAlmostEqual(t['StaticDeltaMeters'], .00095)
        self.assertGreaterEqual(t['MovingDeltaMeters'] - t['StaticDeltaMeters'], .01 - 1e-12)
        self.assertEqual(report['static_instance_frames'], 101)

    def test_quality_exclusions(self):
        for row in self.rows[:2]:
            row['evidence_sufficient'] = '0'
        self.write_rows()
        with self.assertRaisesRegex(ValueError, 'Only 99'):
            calibrate(self.args)

    def test_saturated_null_rejected(self):
        for row in self.rows:
            row['auc_3d'] = '1'
        self.write_rows()
        with self.assertRaisesRegex(ValueError, 'saturates'):
            calibrate(self.args)

    def test_duplicate_labels_rejected(self):
        self.write_rows()
        with self.args.labels.open('a') as stream:
            stream.write('evidence.csv,0,0,static\n')
        with self.assertRaisesRegex(ValueError, 'Duplicate label'):
            calibrate(self.args)


if __name__ == '__main__':
    unittest.main()
