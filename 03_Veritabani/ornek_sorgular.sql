-- ROB-17 Örnek SQLite Sorguları

-- 1. Veritabanı bütünlük kontrolü
PRAGMA integrity_check;

-- 2. Toplam kayıt sayısı
SELECT COUNT(*) FROM esp32_journal;

-- 3. Gerçek motor ve simülasyon kayıtları
SELECT measurement_mode, COUNT(*)
FROM esp32_journal
GROUP BY measurement_mode;

-- 4. Hareket komutlarının dağılımı
SELECT requested, COUNT(*)
FROM esp32_journal
GROUP BY requested;

-- 5. Gerçek motor komutlarının sonuçları
SELECT status, COUNT(*)
FROM esp32_journal
WHERE measurement_mode = 'MOTOR_GERCEK'
GROUP BY status;

-- 6. Tekrarlanan kayıt kontrolü
SELECT boot_id, seq, status, esp_receive_us, COUNT(*)
FROM esp32_journal
GROUP BY boot_id, seq, status, esp_receive_us
HAVING COUNT(*) > 1;

-- 7. Eksik zorunlu alan kontrolü
SELECT COUNT(*)
FROM esp32_journal
WHERE measurement_mode = 'MOTOR_GERCEK'
AND (
    seq IS NULL
    OR esp_receive_us IS NULL
    OR esp_ack_us IS NULL
    OR pwm_applied IS NULL
    OR pwm_applied = ''
);

-- 8. Kesintisiz oturum ve eksik komut kontrolü
SELECT boot_id,
       COUNT(DISTINCT seq) AS komut_sayisi,
       MIN(seq) AS ilk_komut,
       MAX(seq) AS son_komut,
       MAX(seq)-MIN(seq)+1-COUNT(DISTINCT seq)
       AS eksik_komut
FROM esp32_journal
WHERE measurement_mode = 'MOTOR_GERCEK'
AND seq > 0
GROUP BY boot_id;