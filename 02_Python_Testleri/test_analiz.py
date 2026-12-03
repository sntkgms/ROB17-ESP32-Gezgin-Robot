import csv
import sqlite3
import tempfile
import unittest
from pathlib import Path
from analiz import percentile, load_csv, report


class AnalizTest(unittest.TestCase):
    def test_yuzdelikler(self):
        self.assertEqual(percentile([1, 2, 3, 4, 5], 50), 3)
        self.assertAlmostEqual(percentile([1, 2, 3, 4, 5], 95), 4.8)
        self.assertIsNone(percentile([], 95))

    def test_csv_sqlite(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / 'olcum.csv'
            with f.open('w', encoding='utf-8', newline='') as fp:
                w = csv.DictWriter(fp, fieldnames=['seq','timestamp','requested','applied','rtt_ms','process_ms','status'])
                w.writeheader()
                w.writerow(dict(seq=1,timestamp='2026-11-29T13:00:00Z',requested='F',applied='F',rtt_ms='25.5',process_ms='1',status='ACK'))
                w.writerow(dict(seq=2,timestamp='2026-11-29T13:00:01Z',requested='F',applied='',rtt_ms='',process_ms='',status='DROPPED_LOCAL'))
            db = Path(d) / 'test.sqlite3'
            self.assertEqual(load_csv(f, db), 2)
            conn = sqlite3.connect(db)
            try:
                self.assertEqual(conn.execute('SELECT COUNT(*) FROM commands').fetchone()[0], 2)
            finally:
                conn.close()  # Windows'ta test.sqlite3 kilitli kalmasin
            report(db)

if __name__=='__main__':
    unittest.main()
