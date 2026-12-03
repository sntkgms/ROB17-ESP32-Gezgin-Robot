"""ROB-17 ölçüm alanlarını raporlar; fiziksel veri yoksa ölçüm üretmez.
Kullanım: python olcum_hazirlik.py robot_komut_kayitlari.csv
"""
import argparse
import csv
from pathlib import Path
from statistics import median

FIELDS = ("browser_event_to_send_ms", "network_rtt_remainder_ms", "esp_process_us", "gpio_write_ms")
def percentile(values, p):
    if not values: return None
    x=sorted(values); i=(len(x)-1)*p/100; k=int(i); t=i-k
    return x[k] if k==len(x)-1 else x[k]*(1-t)+x[k+1]*t

def summary(rows):
    out={}
    for field in FIELDS:
        vals=[]
        for row in rows:
            try:
                if row.get(field, '') != '': vals.append(float(row[field]))
            except (TypeError,ValueError): pass
        out[field]={"count":len(vals),"median":median(vals) if vals else None,"p95":percentile(vals,95)}
    return out

def main():
    parser=argparse.ArgumentParser();parser.add_argument("csv",type=Path)
    a=parser.parse_args()
    with a.csv.open(encoding="utf-8-sig",newline="") as f: rows=list(csv.DictReader(f))
    print("Toplam satir:",len(rows))
    for name,stats in summary(rows).items():
        print(f"{name}: n={stats['count']}, medyan={stats['median']}, p95={stats['p95']}")
    print("UYARI: network_rtt_remainder_ms tek yonlu ag gecikmesi DEGILDIR.")
    print("UYARI: gpio_write_ms ancak motor pinleri gercekte yazilinca olculebilir.")
    print("UYARI: 200 komut ve fiziksel parkur deneyleri tamamlanmis sayilmaz.")
if __name__=='__main__': main()
