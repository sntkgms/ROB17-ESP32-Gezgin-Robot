import csv
import sqlite3
from pathlib import Path
from kayit_v5 import import_csv, report, percentile

def test_1000_records_no_missing(tmp_path:Path):
    f=tmp_path/'r.csv'
    with f.open('w',newline='',encoding='utf-8') as h:
        w=csv.DictWriter(h,fieldnames=['session_id','seq','timestamp','status','rtt_ms','pwm_applied'])
        w.writeheader()
        for i in range(1,1001):
            w.writerow({'session_id':'session-demo','seq':i,'timestamp':f'T{i}', 'status':'ACK','rtt_ms':'12.5','pwm_applied':''})
    db=tmp_path/'out.sqlite3'
    assert import_csv(f,db)==1000
    assert import_csv(f,db)==0
    with sqlite3.connect(db) as con:
        assert con.execute('select count(*),min(seq),max(seq) from v5_commands').fetchone()==(1000,1,1000)
        assert con.execute('select count(*) from v5_commands where pwm_applied is not null').fetchone()[0]==0

def test_percentiles():
    assert percentile([10,20,30,40,50],50)==30
    assert percentile([],95) is None
