from pathlib import Path
import sqlite3
from esp32_gunluk_aktar import aktar

HEADER='boot_id,seq,requested,applied,status,esp_receive_us,esp_ack_us,pwm_applied,measurement_mode\n'

def test_journal_sqlite_1000_rows(tmp_path: Path):
    csv_path=tmp_path/'j.csv'
    csv_path.write_text(HEADER+''.join(
      f'123,{i},F,F,ACK,{i*1000},{i*1000+6},,MOTOR_SIMULASYON\n'
      for i in range(1,1001)),encoding='utf8')
    db=tmp_path/'d.sqlite3'
    assert aktar(csv_path,db)==1000
    assert aktar(csv_path,db)==0
    with sqlite3.connect(db) as con:
        assert con.execute('select count(*) from esp32_journal').fetchone()[0]==1000
        assert con.execute('select count(pwm_applied) from esp32_journal').fetchone()[0]==0

def test_journal_stop_event(tmp_path: Path):
    f=tmp_path/'x.csv'
    f.write_text(HEADER+'3,0,S,S,500MS_KOMUT_ZAMAN_ASIMI,100,101,,MOTOR_SIMULASYON\n',encoding='utf8')
    assert aktar(f,tmp_path/'db.sqlite')==1
