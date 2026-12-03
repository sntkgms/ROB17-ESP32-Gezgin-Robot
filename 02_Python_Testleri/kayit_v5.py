"""ROB-17 V5 CSV -> indexed SQLite (idempotent per session/sequence).

Usage: python kayit_v5.py robot_komut_kayitlari.csv
This is an offline import, not on-device persistent logging.
"""
from __future__ import annotations
import argparse
import csv
import sqlite3
from pathlib import Path
from statistics import median

CREATE = """
CREATE TABLE IF NOT EXISTS v5_commands (
  id INTEGER PRIMARY KEY,
  session_id TEXT NOT NULL,
  seq INTEGER NOT NULL,
  timestamp TEXT,
  client_sent_at TEXT,
  client_ack_at TEXT,
  requested TEXT,
  applied TEXT,
  pwm_applied INTEGER,
  status TEXT,
  rtt_ms REAL,
  process_ms REAL,
  esp_receive_ms INTEGER,
  esp_ack_ms INTEGER,
  browser_event_to_send_ms REAL,
  network_rtt_remainder_ms REAL,
  esp_process_us REAL,
  gpio_write_ms REAL,
  inject_delay_ms INTEGER,
  inject_loss_pct INTEGER,
  measurement_mode TEXT,
  source_file TEXT,
  UNIQUE(session_id, seq)
);
CREATE INDEX IF NOT EXISTS idx_v5_time ON v5_commands(timestamp);
CREATE INDEX IF NOT EXISTS idx_v5_session_time ON v5_commands(session_id,timestamp);
CREATE INDEX IF NOT EXISTS idx_v5_session_status ON v5_commands(session_id,status);
"""
FIELDS = ['session_id','seq','timestamp','client_sent_at','client_ack_at','requested','applied','pwm_applied','status','rtt_ms','process_ms','esp_receive_ms','esp_ack_ms','browser_event_to_send_ms','network_rtt_remainder_ms','esp_process_us','gpio_write_ms','inject_delay_ms','inject_loss_pct','measurement_mode','source_file']
INTS = {'seq','pwm_applied','esp_receive_ms','esp_ack_ms','esp_process_us','inject_delay_ms','inject_loss_pct'}
FLOATS = {'rtt_ms','process_ms','browser_event_to_send_ms','network_rtt_remainder_ms','gpio_write_ms'}

def convert(f, value):
    if value is None or value == '': return None
    try:
        if f in INTS: return int(value)
        if f in FLOATS: return float(value)
        return value
    except (ValueError, TypeError): return None

def import_csv(csv_path, db_path):
    csv_path, db_path = Path(csv_path), Path(db_path)
    if not csv_path.is_file(): raise FileNotFoundError(csv_path)
    db = sqlite3.connect(db_path)
    try:
        db.executescript(CREATE)
        before = db.total_changes
        with csv_path.open('r',newline='', encoding='utf-8-sig') as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames or 'seq' not in reader.fieldnames:
                raise ValueError('CSV icinde seq alani olmali')
            for row in reader:
                # Old V3/V4 CSV lacks session_id; use filename as legacy session.
                session = row.get('session_id') or 'LEGACY:'+csv_path.name
                values = {'session_id':session, 'source_file':csv_path.name}
                for col in FIELDS:
                    if col not in values: values[col] = convert(col,row.get(col))
                if values['seq'] is None: continue
                names = ','.join(FIELDS)
                placeholders = ','.join('?' for _ in FIELDS)
                db.execute(f'INSERT OR IGNORE INTO v5_commands ({names}) VALUES ({placeholders})',
                           [values[k] for k in FIELDS])
        db.commit()
        return db.total_changes-before
    finally: db.close()

def percentile(values, percent):
    if not values: return None
    x=sorted(values)
    position=(len(x)-1)*percent/100
    i=int(position);alpha=position-i
    return x[i] if i==len(x)-1 else x[i]*(1-alpha)+x[i+1]*alpha

def report(db_path):
    con=sqlite3.connect(db_path)
    try:
        count=con.execute('SELECT COUNT(*) FROM v5_commands').fetchone()[0]
        by_status=con.execute('SELECT status,COUNT(*) FROM v5_commands GROUP BY status ORDER BY 2 DESC').fetchall()
        rtt=[v[0] for v in con.execute("SELECT rtt_ms FROM v5_commands WHERE status IN ('ACK','BLOCKED') AND rtt_ms IS NOT NULL")]
        print('Veritabani toplam kayit:',count)
        print('Durumlar:',', '.join(f'{s}={n}' for s,n in by_status))
        if rtt: print(f'RTT n={len(rtt)}, medyan={median(rtt):.2f} ms, p95={percentile(rtt,95):.2f} ms')
        print('NOT: PWM/GPIO ve gercek tekerlek olcumleri motor baglanmadan eksik kalir.')
        return count
    finally: con.close()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path)
    p.add_argument('--db',type=Path,default=Path('robot_kayitlari_v5.sqlite3'))
    args=p.parse_args()
    print('Yeni kayit:',import_csv(args.csv,args.db))
    report(args.db)

if __name__=='__main__': main()
