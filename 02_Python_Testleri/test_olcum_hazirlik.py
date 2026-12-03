from olcum_hazirlik import percentile, summary

def test_percentile_empty():
    assert percentile([],95) is None

def test_percentile_median():
    assert percentile([10,30,20],50)==20

def test_measurement_missing_is_not_zero():
    x=summary([{'browser_event_to_send_ms':'4.2','network_rtt_remainder_ms':'12.5','esp_process_us':'120','gpio_write_ms':''}])
    assert x['gpio_write_ms']['count']==0
    assert x['gpio_write_ms']['median'] is None
    assert x['esp_process_us']['median']==120

def test_old_csv_compatible():
    x=summary([{'rtt_ms':'20'}])
    assert all(s['count']==0 for s in x.values())
