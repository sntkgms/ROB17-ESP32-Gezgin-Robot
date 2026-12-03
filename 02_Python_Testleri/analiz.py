"""ESP32 web panelinden indirilen CSV'yi SQLite'a aktarır ve raporlar.
Yalnız Python standart kütüphanesini kullanır.
Kullanım: python analiz.py robot_komut_kayitlari.csv
"""
import argparse
import csv
import math
import sqlite3
from pathlib import Path

SCHEMA = """CREATE TABLE IF NOT EXISTS commands (
 id INTEGER PRIMARY KEY AUTOINCREMENT,
 seq INTEGER, timestamp TEXT, requested TEXT, applied TEXT,
 rtt_ms REAL, process_ms REAL, status TEXT,
 inject_delay_ms INTEGER, inject_loss_pct INTEGER,
 esp_receive_ms INTEGER, esp_ack_ms INTEGER,
 source_file TEXT
)"""


def percentile(values, p):
    if not values:
        return None
    v = sorted(values)
    x = (len(v) - 1) * p / 100
    lo, hi = math.floor(x), math.ceil(x)
    return v[lo] + (v[hi] - v[lo]) * (x - lo)


def to_float(value):
    try:
        return float(value) if value not in (None, "") else None
    except ValueError:
        return None


def to_int(value):
    try:
        return int(value) if value not in (None, "") else None
    except ValueError:
        return None


def load_csv(csv_file, db_file):
    db = sqlite3.connect(db_file)
    db.execute(SCHEMA)
    count = 0
    with open(csv_file, newline="", encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            db.execute("""INSERT INTO commands
                (seq,timestamp,requested,applied,rtt_ms,process_ms,status,
                inject_delay_ms,inject_loss_pct,esp_receive_ms,esp_ack_ms,source_file)
                VALUES (?,?,?,?,?,?,?,?,?,?,?,?)""", (
                to_int(row.get("seq")), row.get("timestamp"),
                row.get("requested"), row.get("applied"),
                to_float(row.get("rtt_ms")), to_float(row.get("process_ms")),
                row.get("status"), to_int(row.get("inject_delay_ms")),
                to_int(row.get("inject_loss_pct")),to_int(row.get("esp_receive_ms")),
                to_int(row.get("esp_ack_ms")), Path(csv_file).name))
            count += 1
    db.commit()
    db.close()
    return count


def report(db_file):
    db = sqlite3.connect(db_file)
    try:
        n = db.execute("SELECT COUNT(*) FROM commands").fetchone()[0]
        rows = db.execute("SELECT rtt_ms,process_ms FROM commands WHERE status IN ('ACK','BLOCKED') AND rtt_ms IS NOT NULL").fetchall()
        status = db.execute("SELECT status,COUNT(*) FROM commands GROUP BY status ORDER BY 2 DESC").fetchall()
    finally:
        db.close()  # Windows: baglantiyi kesin olarak kapat
    rt = [r[0] for r in rows]
    proc = [r[1] for r in rows if r[1] is not None]
    print(f'Toplam kayit: {n} | Onaylanan: {len(rt)}')
    print('Durumlar: ' + ', '.join(f'{s}: {c}' for s,c in status))
    if rt:
        print(f'RTT medyan: {percentile(rt,50):.2f} ms | RTT p95: {percentile(rt,95):.2f} ms')
    if proc:
        print(f'ESP32 onay hazirlama medyan: {percentile(proc,50):.2f} ms | p95: {percentile(proc,95):.2f} ms')
    if not rt:
        print('Gecerli onay olcumu yok.')
    print('UYARI: Bu metrikler tek yonlu ag gecikmesini veya motorun fiziksel tepkisini olcmez.')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('csv', type=Path)
    parser.add_argument('--db', type=Path, default=Path('robot_kayitlari.sqlite3'))
    args = parser.parse_args()
    if not args.csv.is_file():
        parser.error(f'CSV bulunamadi: {args.csv}')
    print(f'{load_csv(args.csv, args.db)} satir veritabanina eklendi: {args.db}')
    report(args.db)


if __name__ == '__main__':
    main()
