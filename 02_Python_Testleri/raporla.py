"""ROB-17 SQLite kayıtlarını analiz eder ve gerçek kayıtlar varsa grafik oluşturur.
Kullanım: python raporla.py [robot_kayitlari.sqlite3]
Grafik için: python -m pip install matplotlib
"""
import argparse
import csv
import sqlite3
from pathlib import Path
from collections import Counter
from analiz import percentile


def rapor_uret(db_yolu, cikti):
    if not db_yolu.is_file():
        raise FileNotFoundError(f"Veritabani yok: {db_yolu}")
    cikti.mkdir(parents=True, exist_ok=True)
    with sqlite3.connect(db_yolu) as con:
        con.execute("CREATE INDEX IF NOT EXISTS idx_commands_timestamp ON commands(timestamp)")
        con.execute("CREATE INDEX IF NOT EXISTS idx_commands_status ON commands(status)")
        con.execute("CREATE INDEX IF NOT EXISTS idx_commands_source ON commands(source_file)")
        rows = con.execute("""SELECT source_file, status, rtt_ms, process_ms,
                                  inject_delay_ms, inject_loss_pct
                            FROM commands ORDER BY id""").fetchall()
    if not rows:
        print('Veritabani bos. Gercek CSV verisi olmadan grafik uretilmez.')
        return
    status_counts = Counter(r[1] or 'BILINMIYOR' for r in rows)
    rtt = [float(r[2]) for r in rows if r[1] in ('ACK', 'BLOCKED') and r[2] is not None]
    summary = [
        ('Toplam kayit', str(len(rows))),
        ('RTT olcumu sayisi', str(len(rtt))),
        ('RTT medyan (ms)', f'{percentile(rtt, 50):.2f}' if rtt else 'yok'),
        ('RTT p95 (ms)', f'{percentile(rtt, 95):.2f}' if rtt else 'yok'),
        ('ACK', str(status_counts.get('ACK', 0))),
        ('BLOCKED', str(status_counts.get('BLOCKED', 0))),
        ('NOT_SENT', str(status_counts.get('NOT_SENT', 0))),
        ('DROPPED_LOCAL', str(status_counts.get('DROPPED_LOCAL', 0))),
    ]
    with (cikti/'ozet.csv').open('w', encoding='utf-8-sig', newline='') as f:
        w=csv.writer(f); w.writerow(['Olcut','Deger']); w.writerows(summary)
    with (cikti/'dosya_bazli_ozet.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f); w.writerow(['kaynak_dosya','kayit','RTT_olcumu','RTT_medyan_ms','RTT_p95_ms'])
        for name in sorted({r[0] or 'bilinmeyen' for r in rows}):
            group=[r for r in rows if (r[0] or 'bilinmeyen')==name]
            vals=[float(r[2]) for r in group if r[1] in ('ACK','BLOCKED') and r[2] is not None]
            w.writerow([name,len(group),len(vals),round(percentile(vals,50),2) if vals else '',round(percentile(vals,95),2) if vals else ''])
    print('Ozet:')
    for name,value in summary: print(f'  {name}: {value}')
    print('CSV tabloları:',cikti)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('PNG grafikler icin: python -m pip install matplotlib')
        return
    if rtt:
        fig,ax=plt.subplots(figsize=(8,4.5))
        ax.hist(rtt,bins=min(20,max(3,int(len(rtt)**0.5))),edgecolor='black')
        ax.axvline(percentile(rtt,50),linestyle='--',label='Medyan')
        ax.axvline(percentile(rtt,95),linestyle=':',label='p95')
        ax.set(title='WebSocket komut RTT dagilimi',xlabel='RTT (ms)',ylabel='Komut sayisi')
        ax.legend();fig.tight_layout();fig.savefig(cikti/'rtt_dagilimi.png',dpi=170);plt.close(fig)
    fig,ax=plt.subplots(figsize=(8,4.5))
    ax.bar(list(status_counts),list(status_counts.values()))
    ax.set(title='Komut durumlari',ylabel='Kayit sayisi')
    ax.tick_params(axis='x',labelrotation=25)
    fig.tight_layout();fig.savefig(cikti/'komut_durumlari.png',dpi=170);plt.close(fig)
    print('PNG grafikler kaydedildi:',cikti)
    print('UYARI: Bunlar mevcut kayitlarin RTT analizidir; gercek tekerlek / 4 parcali gecikme veya surus hatasi degildir.')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('veritabani',nargs='?',default='robot_kayitlari.sqlite3',type=Path)
    parser.add_argument('--cikti',type=Path,default=Path('rapor_ciktilari'))
    args=parser.parse_args()
    rapor_uret(args.veritabani,args.cikti)
