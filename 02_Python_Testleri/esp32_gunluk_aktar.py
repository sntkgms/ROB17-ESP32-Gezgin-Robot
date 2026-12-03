"""ESP32 flash komut günlüğünü CSV'den SQLite'a aktarır
(motor olmayan kayıtlar açıkça etiketli)."""

from __future__ import annotations
import argparse
import csv
import sqlite3
from pathlib import Path

SCHEMA = """
CREATE TABLE IF NOT EXISTS esp32_journal (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    boot_id TEXT NOT NULL,
    seq INTEGER NOT NULL,
    requested TEXT,
    applied TEXT,
    status TEXT,
    esp_receive_us INTEGER,
    esp_ack_us INTEGER,
    pwm_applied TEXT,
    measurement_mode TEXT NOT NULL,
    UNIQUE(boot_id,seq,status,esp_receive_us)
);

CREATE INDEX IF NOT EXISTS idx_esp32_boot_seq
ON esp32_journal(boot_id,seq);

CREATE INDEX IF NOT EXISTS idx_esp32_status
ON esp32_journal(status);
"""


def optional_int(value):
    return int(value) if value is not None and str(value).strip() else None


def aktar(csv_filename: str | Path, sqlite_filename: str | Path):
    source = Path(csv_filename)

    if not source.is_file():
        raise FileNotFoundError(source)

    con = sqlite3.connect(sqlite_filename)

    try:
        con.executescript(SCHEMA)

        with source.open(newline='', encoding='utf-8-sig') as fp:
            reader = csv.DictReader(fp)

            required = {
                'boot_id',
                'seq',
                'requested',
                'applied',
                'status',
                'esp_receive_us',
                'esp_ack_us',
                'pwm_applied',
                'measurement_mode'
            }

            if not reader.fieldnames or not required.issubset(set(reader.fieldnames)):
                raise ValueError('Dosya ESP32 /gunluk.csv biçiminde değil.')

            before = con.total_changes

            for r in reader:
                con.execute("""
                    INSERT OR IGNORE INTO esp32_journal
                    (
                        boot_id,
                        seq,
                        requested,
                        applied,
                        status,
                        esp_receive_us,
                        esp_ack_us,
                        pwm_applied,
                        measurement_mode
                    )
                    VALUES (?,?,?,?,?,?,?,?,?)
                """, (
                    r['boot_id'],
                    int(r['seq']),
                    r['requested'],
                    r['applied'],
                    r['status'],
                    optional_int(r['esp_receive_us']),
                    optional_int(r['esp_ack_us']),
                    r['pwm_applied'] or None,
                    r['measurement_mode']
                ))

        con.commit()

        return con.total_changes - before

    finally:
        con.close()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)

    p.add_argument(
        'csv',
        help='Web sayfasından indirdiğiniz esp32_komut_gunlugu.csv'
    )

    p.add_argument(
        '--db',
        default='rob17_sunucu_gunlugu.sqlite3'
    )

    opts = p.parse_args()

    print('SQLite yeni satır sayısı:', aktar(opts.csv, opts.db))

    print(
        'NOT: Motor simulasyon modundaki bos PWM alani '
        'gercek motor ölçümü değildir.'
    )