#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <LittleFS.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// V6 web arayuzu + kullanicinin sahada dogruladigi V1 gercek motor yonleri.
// F/B/L/R/S komutlari artik TB6612FNG surucusune uygulanir.
// Ilk testi tekerlekler havadayken yapin. Buzzer bagli degil.
const char* ssid = "WIFI_ADINIZ";
const char* password = "WIFI_SIFRENIZ";
constexpr uint8_t TRIG = 26, ECHO = 27;
constexpr uint8_t YESIL_LED = 18, KIRMIZI_LED = 17;
constexpr uint8_t PWMA = 25, AIN1 = 32, AIN2 = 33, STBY = 23;
constexpr uint8_t BIN1 = 21, BIN2 = 22, PWMB = 19;
constexpr uint8_t SOL_HIZ = 160, SAG_HIZ = 160;
constexpr float ENGEL_ESIGI_CM = 20.0f;
constexpr unsigned long OLCUM_MS = 120;
constexpr unsigned long YAYIN_MS = 250;
constexpr unsigned long WATCHDOG_MS = 500;
constexpr unsigned long HEARTBEAT_MS = 200; // Tarayici bu siklikta H gonderir
constexpr unsigned long WIFI_DENEME_MS = 10000; // Baglanti koparsa tekrar dene
constexpr unsigned long ECHO_TIMEOUT_US = 25000;
// ESP32 flash gunlugu: PWM komut degerleri kaydedilir; gercek RPM olculmez.
// LittleFS icin flash bolumu olan bir ESP32 partition secilmelidir.
const char* JOURNAL_FILE = "/komut_gunlugu.csv";
constexpr size_t JOURNAL_QUEUE_LIMIT = 24;
constexpr unsigned long JOURNAL_FLUSH_MS = 250;
 // Sensor yanit suresi siniri

WebServer http(80);
WebSocketsServer socketServer(81);
float mesafeCm = -1.0f;
bool engel = true; // olcum yoksa guvensiz kabul edilir
char hareket = 'S'; // F, B, L, R, S
int surucuIstemci = -1;
unsigned long sonOlcum = 0, sonYayin = 0, sonGecerliKomut = 0;
unsigned long komutSayisi = 0, engellenenKomut = 0, zamanAsimiSayisi = 0;
unsigned long sonKomutSirasi = 0, sonWifiDeneme = 0;
bool ilkKomut = true;
const char* sonDurmaNedeni = "BASLANGIC";
bool journalReady = false;
String journalQueue[JOURNAL_QUEUE_LIMIT];
size_t journalCount = 0;
unsigned long journalLost = 0, journalWritten = 0, lastJournalFlush = 0;
unsigned long bootId = 0;

// V8: independent safety task. Only STBY is written by the safety task.
// Shared STBY permission and timestamp are protected by the same lock.
portMUX_TYPE safetyMux = portMUX_INITIALIZER_UNLOCKED;
bool motorEnabled = false, safetyPending = false;
bool mekanikOlcumModu = false; // protected by safetyMux; reset returns normal
bool freezeTest = false;
unsigned long safetyLast = 0, freezeStart = 0, freezeArm = 0;
bool freezeArmed = false;
constexpr unsigned long SAFETY_LIMIT_MS = 480; // margin for task scheduling

void refreshSafety(unsigned long now) {
  sonGecerliKomut = now;
  portENTER_CRITICAL(&safetyMux);
  safetyLast = now;
  portEXIT_CRITICAL(&safetyMux);
}

void safetyTask(void*) {
  for (;;) {
    bool tripped = false, test = false;
    unsigned long elapsed = 0, sinceCommand = 0;
    portENTER_CRITICAL(&safetyMux);
    unsigned long now = millis();
    if (motorEnabled && now - safetyLast >= SAFETY_LIMIT_MS) {
      digitalWrite(STBY, LOW);
      if (mekanikOlcumModu) digitalWrite(YESIL_LED, LOW);
      motorEnabled = false;
      safetyPending = true;
      tripped = true;
      test = freezeTest;
      elapsed = now - freezeStart;
      sinceCommand = now - safetyLast;
    }
    portEXIT_CRITICAL(&safetyMux);
    if (tripped && test) {
      Serial.printf("SUNUCU_TESTI: STBY_LOW; kesmeden beri=%lu ms; son komuttan beri=%lu ms\n", elapsed, sinceCommand);
      Serial.println("Test kilitli. Yeniden baslatmak icin EN/RESET.");
    }
    vTaskDelay(1); // one RTOS tick
  }
}


void journalQueueRow(const String& row) {
  if(!journalReady) { journalLost++; return; }
  if(journalCount >= JOURNAL_QUEUE_LIMIT) { journalLost++; return; }
  journalQueue[journalCount++] = row;
}

// Flash yazma; hareket sirasinda kisa duraklamalar yaratabilir.
void journalFlush() {
  if(!journalReady || !journalCount) return;
  File f = LittleFS.open(JOURNAL_FILE, "a");
  if(!f) { journalLost += journalCount; journalCount=0; return; }
  size_t completed = 0;
  for(size_t i=0; i<journalCount; i++) {
    if(f.print(journalQueue[i]) != journalQueue[i].length()) break;
    ++completed;
  }
  f.flush(); f.close();
  journalWritten += completed;
  journalLost += journalCount-completed;
  journalCount=0;
}

void logCommand(unsigned long seq, char requested, char applied, const char* state,
                unsigned long rxUs, unsigned long ackUs) {
  // boot_id ve sirano birlikte tekil; zamanlar ESP32'nin kendi micros sayacidir.
  String pwm = applied == 'S' ? "0|0" : String(SOL_HIZ)+"|"+String(SAG_HIZ);
  String row = String(bootId)+","+String(seq)+","+String(requested)+","+
    String(applied)+","+String(state)+","+String(rxUs)+","+String(ackUs)+
    ","+pwm+",MOTOR_GERCEK\n";
  journalQueueRow(row);
}

void logSafety(const char* reason) {
  String row = String(bootId)+",0,S,S,"+String(reason)+","+
    String(micros())+","+String(micros())+",0|0,MOTOR_GERCEK\n";
  journalQueueRow(row);
}


void motorCikislariniKapat() {
  // Önce surucuyu pasif yap: komut/kablolama degisiminde istenmeyen hareketi onle.
  portENTER_CRITICAL(&safetyMux);
  digitalWrite(STBY, LOW);
  if (mekanikOlcumModu) digitalWrite(YESIL_LED, LOW);
  motorEnabled = false;
  portEXIT_CRITICAL(&safetyMux);
  analogWrite(PWMA, 0); analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
}

void durdur(const char* neden) {
  motorCikislariniKapat(); // Her zaman fiziksel cikislari kapat
  if (hareket != 'S') {
    Serial.printf("DUR: %s\n", neden);
    logSafety(neden);
  }
  hareket = 'S';
  sonDurmaNedeni = neden;
}

void hareketUygula(char yon) {
  if (yon == 'S') { durdur("DUR"); return; }
  if (yon == 'F' && engel) { durdur("ENGEL_VEYA_OLCUM_YOK"); return; }
  // Gercek robotta test edilmis yonler:
  // Sol: ileri AIN1=HIGH, sag: ileri BIN1=HIGH.
  // Donus testleri: L (sol ileri, sag geri), R (sol geri, sag ileri).
  int solYon = 0, sagYon = 0;
  if (yon == 'F') { solYon = 1; sagYon = 1; }
  else if (yon == 'B') { solYon = -1; sagYon = -1; }
  else if (yon == 'L') { solYon = 1; sagYon = -1; }
  else if (yon == 'R') { solYon = -1; sagYon = 1; }
  else { durdur("GECERSIZ_YON"); return; }
  motorCikislariniKapat();
  digitalWrite(AIN1, solYon > 0 ? HIGH : LOW);
  digitalWrite(AIN2, solYon < 0 ? HIGH : LOW);
  digitalWrite(BIN1, sagYon > 0 ? HIGH : LOW);
  digitalWrite(BIN2, sagYon < 0 ? HIGH : LOW);
  analogWrite(PWMA, SOL_HIZ);
  analogWrite(PWMB, SAG_HIZ);
  bool enabled = false;
  portENTER_CRITICAL(&safetyMux);
  if (!safetyPending && !freezeTest && millis() - safetyLast < SAFETY_LIMIT_MS) {
    digitalWrite(STBY, HIGH);
    if (mekanikOlcumModu) digitalWrite(YESIL_LED, HIGH);
    motorEnabled = true;
    enabled = true;
  }
  portEXIT_CRITICAL(&safetyMux);
  if (enabled) hareket = yon;
  else durdur("BAGIMSIZ_GUVENLIK");
}

void sensorOku() {
  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long echoUs = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (echoUs == 0) {
    mesafeCm = -1;
    engel = true;
  } else {
    float sonuc = echoUs * 0.0343f / 2.0f;
    if (sonuc < 2.0f || sonuc > 400.0f) {
      mesafeCm = -1;
      engel = true;
    } else {
      mesafeCm = sonuc;
      engel = (mesafeCm <= ENGEL_ESIGI_CM);
    }
  }
  digitalWrite(KIRMIZI_LED, engel && mesafeCm >= 0 ? HIGH : LOW);
  portENTER_CRITICAL(&safetyMux);
  if (!mekanikOlcumModu) digitalWrite(YESIL_LED, !engel ? HIGH : LOW);
  portEXIT_CRITICAL(&safetyMux);
  if (engel && hareket == 'F') durdur("ENGEL_VEYA_OLCUM_YOK");
}

String durumJson() {
  String j = "{\"mesafe\":";
  j += mesafeCm < 0 ? String("null") : String(mesafeCm, 1);
  j += ",\"engel\":"; j += engel ? "true" : "false";
  j += ",\"led\":"; j += (engel && mesafeCm >= 0) ? "true" : "false";
  j += ",\"hareket\":\""; j += hareket; j += "\"";
  j += ",\"uptime_ms\":"; j += String(millis());
  j += ",\"komut_sayisi\":"; j += String(komutSayisi);
  j += ",\"engellenen\":"; j += String(engellenenKomut);
  j += ",\"zaman_asimi\":"; j += String(zamanAsimiSayisi);
  j += ",\"journal_ready\":"; j += journalReady ? "true" : "false";
  j += ",\"journal_lost\":"; j += String(journalLost);
  j += ",\"journal_written\":"; j += String(journalWritten);
  j += ",\"durma_nedeni\":\""; j += sonDurmaNedeni; j += "\"}";
  return j;
}

// C|sira|yon biciminde komut; A|sira|istenen|gercek|esp_alim_ms|esp_onay_ms biciminde onay.
void socketOlay(uint8_t no, WStype_t tur, uint8_t* payload, size_t uzunluk) {
  if (tur == WStype_CONNECTED) {
    if (surucuIstemci == -1) {
      surucuIstemci = no;
      durdur("YENI_KONTROLCU");
      refreshSafety(millis());
      sonKomutSirasi = 0;
      ilkKomut = true;
      socketServer.sendTXT(no, "READY");
    } else socketServer.sendTXT(no, "BUSY");
    return;
  }
  if (tur == WStype_DISCONNECTED) {
    if (surucuIstemci == no) {
      durdur("BAGLANTI_KOPTU");
      surucuIstemci = -1;
    }
    return;
  }
  if (tur != WStype_TEXT || no != surucuIstemci) return;
  // Saat kalibrasyonu yankisi: T|id -> T|id|rx_micros|tx_micros
  // Fark iki cihaz arasindaki perf clock offset tahminidir, kesin tek yon ag gecikmesi DEGIL.
  if(uzunluk >= 3 && uzunluk <= 15 && payload[0]=='T' && payload[1]=='|') {
    unsigned long rx = micros();
    bool valid = true;
    for(size_t i=2;i<uzunluk;i++) if(payload[i]<'0'||payload[i]>'9') valid=false;
    if(valid) {
      String id;
      for(size_t i=2;i<uzunluk;i++) id += (char)payload[i];
      unsigned long tx = micros();
      socketServer.sendTXT(no, "T|"+id+"|"+String(rx)+"|"+String(tx));
    }
    return;
  }
  // H|S / H|F / H|B / H|L / H|R: tarayicinin HALEN istedigi yon.
  // Ozellikle DUR paketi kaybolsa bile H|S hareketi durdurur.
  if (uzunluk == 3 && payload[0] == 'H' && payload[1] == '|') {
    const char istenen = (char)payload[2];
    if (istenen == 'S') {
      if (hareket != 'S') durdur("KALP_ATISI_DUR");
      refreshSafety(millis());
    } else if (istenen == hareket &&
               (istenen == 'F' || istenen == 'B' || istenen == 'L' || istenen == 'R')) {
      refreshSafety(millis());
    }
    return;
  }
  if (uzunluk < 5 || uzunluk > 32) return;
  if (payload[0] != 'C' || payload[1] != '|') return;
  unsigned long espBaslangicUs = micros();
  String veri;
  for (size_t i = 0; i < uzunluk; i++) veri += (char)payload[i];
  int sonAyirac = veri.lastIndexOf('|');
  if (sonAyirac < 3 || sonAyirac != (int)veri.length() - 2) return;
  String sira = veri.substring(2, sonAyirac);
  if (sira.length() < 1 || sira.length() > 10) return;
  for (size_t i = 0; i < sira.length(); i++) if (!isDigit(sira[i])) return;
  // Siralama sayisi unsigned long sinirini asmamali.
  unsigned long komutSirasi = strtoul(sira.c_str(), nullptr, 10);
  if (String(komutSirasi) != sira) return;
  char komut = veri[veri.length() - 1];
  if (komut != 'F' && komut != 'B' && komut != 'L' && komut != 'R' && komut != 'S') return;
  unsigned long alindi = millis();
  komutSayisi++;
  // Eskiden gecikerek gelen komutlar, yeni DUR komutunu gecersiz kilamaz.
  if (!ilkKomut && komutSirasi <= sonKomutSirasi) {
    String eskiYanit = "A|" + sira + "|" + String(komut) + "|" + String(hareket) + "|" + String(alindi) + "|" + String(millis());
    socketServer.sendTXT(no, eskiYanit);
    logCommand(komutSirasi,komut,hareket,"STALE",espBaslangicUs,micros());
    return;
  }
  ilkKomut = false;
  sonKomutSirasi = komutSirasi;
  refreshSafety(alindi);
  unsigned long gpioBasUs = micros();
  if (komut == 'S') durdur("KULLANICI_DUR");
  else if (komut == 'F' && engel) {
    engellenenKomut++;
    durdur("ENGEL_VEYA_OLCUM_YOK");
  } else hareketUygula(komut);
  unsigned long gpioBitUs = micros();
  unsigned long onayHazir = millis();
  unsigned long espIslemUs = micros() - espBaslangicUs;
  // Sonda mikrosaniye sure; eski A protokolundeki ilk 6 alan degismedi.
  String yanit = "A|" + sira + "|" + String(komut) + "|" + String(hareket) + "|" + String(alindi) + "|" + String(onayHazir) + "|" + String(espIslemUs) + "|" + String(espBaslangicUs) + "|" + String(gpioBasUs) + "|" + String(gpioBitUs);
  socketServer.sendTXT(no, yanit);
  logCommand(komutSirasi,komut,hareket,
    (komut=='F' && engel) ? "BLOCKED" : "ACK",espBaslangicUs,micros());
}

const char SAYFA[] PROGMEM = R"ROBOTHTML(
<!doctype html><html lang="tr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Robot Kontrol</title><style>
*{box-sizing:border-box}body{margin:0;background:#101827;color:#eef5fb;font:15px system-ui,Arial;padding:16px}
main{max-width:850px;margin:auto}h1{font-size:22px;margin:12px 0 4px}.alt{color:#9fb3c8;font-size:13px}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:12px;margin:16px 0}
.card{background:#1d2a3c;border:1px solid #304359;border-radius:15px;padding:17px}
.kpi{font-size:32px;font-weight:800;color:#67d7d1;margin:10px 0}.bad{color:#fb93a1}.good{color:#79dcad}
.controls{text-align:center}.controls button{min-width:84px;margin:5px;padding:15px 10px;background:#267b8a;color:white;border:0;border-radius:10px;font-weight:700;font-size:16px;touch-action:none;user-select:none}
.controls button:active{background:#14515c}.controls button.stop{background:#b94350}
.bar{display:flex;gap:8px;align-items:center;flex-wrap:wrap}button.action{padding:9px 13px;border:1px solid #547c89;border-radius:8px;background:#284456;color:white;cursor:pointer}
label{color:#aebfd2}select{background:#101827;color:white;padding:7px;border-radius:7px;border:1px solid #60798d}
table{width:100%;border-collapse:collapse;font-size:12px}th,td{border-bottom:1px solid #36506a;padding:6px;text-align:left}
small{color:#aebfd2}
</style></head><body><main>
<h1>🤖 ESP32 Robot Kontrol Paneli</h1><div class="alt">V9.4 · Gerçek robot modu · WebSocket 81 / HTTP 80</div>
<div class="grid">
<section class="card"><b>Bağlantı</b><div id="baglanti" class="kpi">Bağlanıyor...</div><small>Kontrol kaybolunca ESP32 güvenli duruma geçer.</small></section>
<section class="card"><b>Mesafe</b><div id="mesafe" class="kpi">--</div><div id="engel">Ölçüm bekleniyor</div><div id="led">LED: --</div></section>
<section class="card"><b>Hareket</b><div class="kpi" id="hareket">S</div><div id="neden">Durduruldu</div><small>F ileri · B geri · L sol · R sağ · S dur</small></section>
<section class="card"><b>Son komut RTT</b><div id="rtt" class="kpi">-- ms</div><div id="son20">Son 20 RTT: medyan -- / en yüksek --</div><div id="islem">ESP32 işleme: -- ms</div><div id="saatDurum" class="alt">Saat yankisi: henüz ölçülmedi</div><div id="gunlukDurum" class="alt">ESP32 kalıcı günlük: kontrol ediliyor...</div><div id="olcumNotu">Ağ: saat yankısından yaklaşık tek yön; otomatik deney CSV dosyasında. GPIO aşaması motor sürücüsü çağrılarını kapsar.</div><small>Gerçek robot bağlı; tam fiziksel gecikme bütçesi ayrıca ölçülmelidir.</small></section>
</div>
<section class="card controls"><h2>Hareket kontrolü</h2><div><button data-yon="F">↑ İLERİ</button></div>
<div><button data-yon="L">← SOL</button><button data-yon="S" class="stop">■ DUR</button><button data-yon="R">SAĞ →</button></div>
<div><button data-yon="B">↓ GERİ</button></div>
<small>Butonu basılı tutun veya W/A/S/D ya da ok tuşlarını kullanın. Tuş bırakılınca DUR. Engel varsa İLERİ reddedilir.</small></section>
<div class="grid"><section class="card"><h2>Gerçek robot testi</h2><div class="bar"><label>Komut geciktirme</label><select id="gecikme"><option value="0">Kapalı (0 ms)</option><option value="50">50 ms</option><option value="150">150 ms</option><option value="300">300 ms</option></select>
<label>Komut atlama</label><select id="kayip"><option value="0">Kapalı (%0)</option><option value="5">%5</option><option value="20">%20</option></select></div>
<p class="alt">Yazılımsal deney: hareket komutları gönderilmeden önce geciktirilir veya rastgele atlanır. DUR, heartbeat ve güvenlik komutları etkilenmez. RTT yapay beklemeyi içermez; CSV dosyasında ayrı kaydedilir. Her deneyde yalnız bir ağ koşulu seçin.</p></section>
<section class="card"><h2>Kayıtlar</h2><div id="sayim">0 örnek</div><div id="kalicilik" class="alt">Yerel kayıt durumu kontrol ediliyor...</div><div class="bar"><button class="action" id="indir">CSV indir</button><button class="action" id="temizle">Kayıtları temizle</button><button class="action" id="oturum">Yeni oturum</button></div><p class="alt">Kayıtlar tarayıcı yerel alanına da kaydedilir; ESP32 alinan komutlari flash dosyasina yazar (http://CIHAZ_IP/gunluk.csv); kalıcı arşiv için CSV indirin. Gizli modda veya depolama doluysa otomatik kayıt yapılamayabilir. SQLite'a aktarmak için pakette Python aracı var.</p></section></div>
<section class="card"><h2>200 komutluk gecikme deneyi</h2><p class="alt">Yalnızca tekerlekler güvenli şekilde havadayken. Otomatik geri/dur darbeleri; gerçek klavye ve mekanik gecikme değildir.</p><div class="bar"><label><input type="checkbox" id="benchSafe"> Tekerlekler havada ve motor anahtarı erişilebilir.</label><button class="action" id="benchStart" disabled>200 ölçüm başlat</button><button class="action" id="benchStop">Testi durdur</button><button class="action" id="benchCsv" disabled>Ölçüm CSV indir</button></div><p id="benchStatus">Hazır değil: saat yankısı bekleniyor.</p><pre id="benchSummary" style="white-space:pre-wrap"></pre></section>
<section class="card"><h2>Son komut kayıtları</h2><div style="overflow-x:auto"><table><thead><tr><th>Sıra</th><th>Komut</th><th>Sonuç</th><th>RTT (ms)</th><th>İşleme (ms)</th><th>Durum</th></tr></thead><tbody id="kayitTablo"></tbody></table></div></section>
</main><script>
let ws=null, yetki=false, held='S', interval=null, activeSocket=null, hareketNesli=0;
const basiliTuslar=new Set();
// LocalStorage: tarayici sekmesi kapaninca kayitlar kaybolmasin.
// Tek bir aktif oturum saklanir. CSV indirip sonra 'Yeni oturum' kullanin.
const STORE_KEY='ROB17_V5_OTURUM_V1', MAX_LOCAL_ROWS=2000;
let sessionId=new Date().toISOString().replace(/[^0-9A-Za-z]/g,'_');
let seq=0;
const sonRtt=[];
let syncId=0;const syncPending=new Map(),syncSamples=[];
function saatYankisi(){
 if(!yetki||!ws||ws.readyState!==WebSocket.OPEN)return;
 const id=++syncId;
 syncPending.set(id,performance.now());
 ws.send('T|'+id);
 if(syncPending.size>15)syncPending.delete(syncPending.keys().next().value);
}
function saatYaniti(v){
 const id=Number(v[1]);
 if(v.length!==4||!syncPending.has(id))return;
 const start=syncPending.get(id);syncPending.delete(id);
 const end=performance.now();const t1=Number(v[2])/1000,t2=Number(v[3])/1000;
 if(!Number.isFinite(t1)||!Number.isFinite(t2)||t2<t1)return;
 // Orta nokta varsayimi; bekleme ve tek yon asimetri belirsizligi vardir.
 const rtt=Math.max(0,end-start-(t2-t1));
 const offset=(t1+t2)/2-(start+end)/2;
 syncSamples.push({rtt,offset});
 if(syncSamples.length>12)syncSamples.shift();
 const best=[...syncSamples].sort((a,b)=>a.rtt-b.rtt)[0];
 el('saatDurum').textContent='Saat yankısı: '+syncSamples.length+' örnek, en düşük RTT '+best.rtt.toFixed(1)+' ms; yaklaşık saat farkı '+best.offset.toFixed(1)+' ms (kesin tek yönlü süre değildir).';
 benchReady();
}
setInterval(saatYankisi,2000);

const bekleyen=new Map(), kayitlar=[];
let benchRunning=false, benchGeneration=0, benchRows=[], benchWait=null, benchExported=false;
function benchReady(){
 const connected=!!(yetki&&ws&&ws.readyState===WebSocket.OPEN);
 const safe=el('benchSafe').checked;
 const normal=Number(el('gecikme').value)===0&&Number(el('kayip').value)===0;
 el('benchStart').disabled=benchRunning||!connected||!syncSamples.length||!safe||document.hidden||!normal;
 el('gecikme').disabled=benchRunning;el('kayip').disabled=benchRunning;
 el('benchCsv').disabled=benchRunning||!benchRows.length;
 if(benchRunning)return;
 if(!connected)el('benchStatus').textContent='Hazır değil: WebSocket bekleniyor.';
 else if(!syncSamples.length)el('benchStatus').textContent='Hazır değil: saat yankısı bekleniyor.';
 else if(!normal)el('benchStatus').textContent='200 ölçüm için gecikme ve kayıp kapalı olmalı.';
 else if(!benchRows.length)el('benchStatus').textContent=safe?'Hazır: 200 ölçüm başlatabilirsiniz.':'Saat yankısı hazır. Güvenlik kutusunu işaretleyin.';
}
function benchCancel(){
 if(!benchRunning)return;
 benchRunning=false;benchGeneration++;
 if(benchWait){benchWait.resolve(null);benchWait=null;}
 el('benchStatus').textContent='Test durduruldu. Kısmi CSV indirilebilir.';
 benchSummary();benchReady();
}
function benchSummary(){
 const valid=benchRows.filter(r=>r.valid===true);
 const fields=['browser_ms','network_est_ms','server_ms','gpio_stage_ms','event_to_gpio_est_ms','rtt_ms'];
 el('benchSummary').textContent='Geçerli: '+valid.length+' / 200; toplam deneme: '+benchRows.length+'\n'+fields.map(k=>{
 const a=valid.map(r=>r[k]).sort((x,y)=>x-y);return k+': '+(a.length?'medyan '+medyan(a).toFixed(3)+' / p95 '+a[Math.ceil(a.length*.95)-1].toFixed(3)+' ms':'--');
 }).join('\n');
}
const pause=ms=>new Promise(r=>setTimeout(r,ms));
async function benchStart(){
 if(benchRunning||!yetki||!ws||ws.readyState!==WebSocket.OPEN||document.hidden)return;
 if(!syncSamples.length){el('benchStatus').textContent='Saat yankısı bekleniyor.';return;}
 if(!el('benchSafe').checked)return;
 if(Number(el('gecikme').value)!==0||Number(el('kayip').value)!==0)return;
 if(benchRows.length&&!benchExported){el('benchStatus').textContent='Önce mevcut ölçüm CSV dosyasını indirin.';return;}
 dur();basiliTuslar.clear();benchRows=[];benchExported=false;benchRunning=true;const gen=++benchGeneration;
 el('benchStatus').textContent='Deney başlatıldı: 0 / 200';benchReady();
 await pause(250);
 try{
 for(let i=1;i<=200&&benchRunning&&gen===benchGeneration;i++){
  if(!yetki||document.hidden)break;
  const best=[...syncSamples].sort((a,b)=>a.rtt-b.rtt)[0];
  const eventAt=performance.now();held='B';
  const result=await new Promise(resolve=>{
   const s=gonder('B',true,eventAt);
   if(s===undefined){resolve(null);return;}
   benchWait={s,resolve,best};
   setTimeout(()=>{if(benchWait&&benchWait.s===s){benchWait=null;resolve(null);}},1000);
  });
  if(gen!==benchGeneration||!benchRunning)break;
  held='S';gonder('S',true);
  benchRows.push(result?{attempt:i,...result}:{attempt:i,valid:false,status:'TIMEOUT'});
  el('benchStatus').textContent=i+' / 200 deneme';benchSummary();
  if(!result||!result.valid){el('benchStatus').textContent+=' — geçersiz örnek kaydedildi.';}
  await pause(250);
 }
 }finally{
 if(gen===benchGeneration){benchRunning=false;dur();el('benchStatus').textContent='Deney bitti: '+benchRows.length+' deneme. CSV indir.';benchSummary();benchReady();}
 }
}
function benchAck(v,p,rtt){
 if(!benchWait||benchWait.s!==Number(v[1]))return;
 const wait=benchWait;benchWait=null;
 const rx=Number(v[7])/1000, start=Number(v[8])/1000, end=Number(v[9])/1000;
 const browser=Number(p.rec.browser_event_to_send_ms), network=rx-wait.best.offset-p.t;
 const server=start-rx, gpio=end-start;
 const valid=v.length>=10&&v[2]==='B'&&v[3]==='B'&&[browser,network,server,gpio].every(Number.isFinite)&&network>=0&&server>=0&&gpio>=0;
 wait.resolve({seq:Number(v[1]),valid,status:v[3]==='B'?'ACK':'BLOCKED',browser_ms:browser,network_est_ms:network,server_ms:server,gpio_stage_ms:gpio,event_to_gpio_est_ms:browser+network+server+gpio,rtt_ms:rtt,sync_rtt_ms:wait.best.rtt,offset_ms:wait.best.offset,mode:'AUTO_BACKWARD_WHEELS_RAISED'});
}

function sakla(){
 try {
  localStorage.setItem(STORE_KEY, JSON.stringify({sessionId,seq,rows:kayitlar}));
  el('kalicilik').textContent='Yerel kayıt açık ('+kayitlar.length+'/'+MAX_LOCAL_ROWS+'); CSV ile yedekleyin.';
 } catch(e) {el('kalicilik').textContent='UYARI: Tarayıcıya kayıt yapılamadı! CSV indirip saklayın.';}
}
function yeniOturum(){
 if(kayitlar.length && !confirm('Önce CSV indirdiniz mi? Yeni oturum eski yerel kayıtları temizler.'))return;
 kayitlar.length=0;bekleyen.clear();sonRtt.length=0;
 sessionId=new Date().toISOString().replace(/[^0-9A-Za-z]/g,'_'); // seq korunur: ESP32 halen bagli olabilir
 el('kayitTablo').replaceChildren();el('sayim').textContent='0 örnek';
 el('son20').textContent='Son 20 RTT: medyan -- / en yüksek --';sakla();
}
function medyan(a){let v=[...a].sort((x,y)=>x-y);let n=v.length;return n ? (v[Math.floor((n-1)/2)]+v[Math.floor(n/2)])/2 : NaN;}
function gosterSon20(){
 el('son20').textContent=sonRtt.length ?
  'Son '+sonRtt.length+' RTT: medyan '+medyan(sonRtt).toFixed(1)+' ms / en yüksek '+Math.max(...sonRtt).toFixed(1)+' ms'
  : 'Son 20 RTT: medyan -- / en yüksek --';
}
function eskiyiYukle(){
 try {
  let d=JSON.parse(localStorage.getItem(STORE_KEY)||'null');
  if(!d||!Array.isArray(d.rows))return;
  sessionId=String(d.sessionId||sessionId);
  kayitlar.push(...d.rows.slice(-MAX_LOCAL_ROWS));
  seq=Math.max(Number(d.seq)||0,...kayitlar.map(r=>Number(r.seq)||0));
  const rt=kayitlar.filter(r=>['ACK','BLOCKED'].includes(r.status)&&Number.isFinite(Number(r.rtt_ms))&&r.rtt_ms!=='').slice(-20).map(r=>Number(r.rtt_ms));
  sonRtt.push(...rt);gosterSon20();
  kayitlar.slice(-12).forEach(k=>satirGoster(k));
  el('sayim').textContent=kayitlar.length+' örnek (geri yüklendi)';
 } catch(e){el('kalicilik').textContent='Önceki kayıt okunamadı; CSV yedeğini kontrol edin.';}
}

const el=id=>document.getElementById(id);
function etiket(s){return ({F:'İLERİ',B:'GERİ',L:'SOL',R:'SAĞ',S:'DUR'})[s]||s;}
function satirGoster(k){
 const tr=document.createElement('tr');[k.seq,k.requested,k.applied,k.rtt_ms,k.process_ms,k.status].forEach(v=>{let td=document.createElement('td');td.textContent=v;tr.appendChild(td)});el('kayitTablo').prepend(tr);
 while(el('kayitTablo').children.length>12)el('kayitTablo').lastChild.remove();
}
function kaydet(k){
 k.session_id=sessionId;
 if(kayitlar.length>=MAX_LOCAL_ROWS){
   el('kalicilik').textContent='SINIR: '+MAX_LOCAL_ROWS+' kayıt doldu. Önce CSV indir, sonra yeni oturum aç.';
   return;
 }
 kayitlar.push(k);el('sayim').textContent=kayitlar.length+' örnek';satirGoster(k);sakla();
}
function gonder(yon,kritik=false,olayZamani=null){
 if(!yetki||!ws||ws.readyState!==WebSocket.OPEN)return;
 const s=++seq, nesil=hareketNesli, sock=ws, exempt=kritik||yon==='S', delay=exempt?0:Number(el('gecikme').value), loss=exempt?0:Number(el('kayip').value), queuedAt=performance.now();
 const rec={seq:s,timestamp:new Date().toISOString(),session_id:sessionId,requested:yon,applied:'',rtt_ms:'',process_ms:'',status:'WAIT',inject_delay_ms:delay,inject_loss_pct:loss,actual_queue_ms:'',
  browser_event_to_send_ms:'',network_rtt_remainder_ms:'',gpio_write_ms:'',esp_process_us:'',measurement_mode:'MOTOR_GERCEK',pwm_applied:yon==='S'?'0|0':'160|160',client_sent_at:'',client_ack_at:''};
 if(Math.random()*100<loss){rec.status='DROPPED_LOCAL';kaydet(rec);return;}
 // RTT sifirlanmadan onceki yapay bekleme kayda ayrica yazilir.
 setTimeout(()=>{if(nesil!==hareketNesli || sock!==ws || !yetki||!ws||ws.readyState!==WebSocket.OPEN){rec.status='NOT_SENT';kaydet(rec);return;}
 rec.sent_at=Date.now();rec.client_sent_at=new Date().toISOString();const simdi=performance.now();
 rec.actual_queue_ms=(simdi-queuedAt).toFixed(3);
 rec.browser_event_to_send_ms=olayZamani===null?'':Math.max(0,simdi-olayZamani).toFixed(3);
 bekleyen.set(s,{t:simdi,rec});ws.send('C|'+s+'|'+yon);
 setTimeout(()=>{const p=bekleyen.get(s);if(p){bekleyen.delete(s);p.rec.status='ACK_TIMEOUT';kaydet(p.rec)}},2000);
 },delay);
 return s;
}
function dur(){benchCancel();hareketNesli++;if(interval!==null){clearInterval(interval);interval=null}held='S';gonder('S',true)}
function basla(yon,olayZamani=null){
 dur();
 if(yon==='S')return;
 held=yon;
 gonder(yon,false,olayZamani);
 interval=setInterval(()=>{if(held!=='S')gonder(held)},100);
}
function baglan(){
 syncSamples.length=0;syncPending.clear();
 const sock=new WebSocket('ws://'+location.hostname+':81/');ws=sock;activeSocket=sock;yetki=false;el('baglanti').textContent='Bağlanıyor';benchReady();
 sock.onmessage=ev=>{if(sock!==activeSocket)return;const m=String(ev.data);if(m==='READY'){basiliTuslar.clear();yetki=true;el('baglanti').textContent='BAĞLANDI';el('baglanti').className='kpi good';gonder('S',true);benchReady();saatYankisi();return;}
 if(m==='BUSY'){yetki=false;el('baglanti').textContent='MEŞGUL';benchReady();return;}
 const v=m.split('|');if(v[0]==='T'){saatYaniti(v);return;}if(v[0]==='A'){
 const p=bekleyen.get(Number(v[1]));if(!p)return;bekleyen.delete(Number(v[1]));
 const rtt=performance.now()-p.t;
 benchAck(v,p,rtt);
 if(v.length>=10)p.rec.gpio_write_ms=((Number(v[9])-Number(v[8]))/1000).toFixed(3);
 const procUs=v.length>=7 && Number.isFinite(Number(v[6])) ? Math.max(0,Number(v[6])) : NaN;
 const proc=Number.isFinite(procUs)?procUs/1000:Math.max(0,Number(v[5])-Number(v[4]));
 p.rec.esp_process_us=Number.isFinite(procUs)?procUs:'';
 // RTT'den ESP32 işleme cikarilir; kalan gidiş+DÖNÜŞ ag ve istemci maliyetleri icerir.
 // Bunun yarisini kesin tek-yon ag gecikmesi diye raporlamayin.
 p.rec.network_rtt_remainder_ms=Math.max(0,rtt-proc).toFixed(3);
 p.rec.client_ack_at=new Date().toISOString();sonRtt.push(rtt);if(sonRtt.length>20)sonRtt.shift();gosterSon20();p.rec.applied=v[3];p.rec.rtt_ms=rtt.toFixed(2);p.rec.process_ms=proc.toFixed(0);p.rec.status=v[2]===v[3]?'ACK':'BLOCKED';
 p.rec.esp_receive_ms=v[4];p.rec.esp_ack_ms=v[5];kaydet(p.rec);
 el('rtt').textContent=rtt.toFixed(1)+' ms';el('islem').textContent='ESP32 işleme: '+proc.toFixed(3)+' ms';el('hareket').textContent=etiket(v[3]);return;}
 if(v[0]==='D')try{let d=JSON.parse(m.slice(2));el('mesafe').textContent=d.mesafe===null?'Ölçülemedi':d.mesafe.toFixed(1)+' cm';
 el('engel').textContent=d.mesafe===null?'ÖLÇÜM YOK - UYARI':d.engel?'ENGEL VAR':'YOL AÇIK';el('engel').className=d.engel?'bad':'good';
 el('led').textContent='LED: '+(d.led?'AÇIK':'KAPALI');el('hareket').textContent=etiket(d.hareket);el('neden').textContent='Son durma nedeni: '+d.durma_nedeni;el('gunlukDurum').textContent='ESP32 flash günlük: '+(d.journal_ready?'AKTİF':'KAPALI')+', yazılan '+d.journal_written+', kayıp '+d.journal_lost+'; indirme: /gunluk.csv';}catch(e){};
 };
 sock.onclose=()=>{if(sock!==activeSocket)return;yetki=false;dur();for(const [,p] of bekleyen){p.rec.status='CONNECTION_LOST';kaydet(p.rec)}bekleyen.clear();el('baglanti').textContent='BAĞLANTI KESİLDİ';el('baglanti').className='kpi bad';el('hareket').textContent='BİLİNMİYOR';el('mesafe').textContent='--';el('rtt').textContent='-- ms';benchReady();setTimeout(()=>{if(sock===activeSocket)baglan()},1500)};
 sock.onerror=()=>{el('baglanti').textContent='BAĞLANTI HATASI'};
}
document.querySelectorAll('[data-yon]').forEach(b=>{
 b.addEventListener('pointerdown',e=>{
   e.preventDefault();
   basla(b.dataset.yon,performance.now());
   if(b.dataset.yon!=='S')b.setPointerCapture(e.pointerId);
 });
 b.addEventListener('pointerup',dur);
 b.addEventListener('pointercancel',dur);
 b.addEventListener('lostpointercapture',dur);
});
// Klavye: W/A/S/D ve ok tuslari (giris alanlarinda devre disi).
const tusYon={KeyW:'F',ArrowUp:'F',KeyS:'B',ArrowDown:'B',KeyA:'L',ArrowLeft:'L',KeyD:'R',ArrowRight:'R'};
function yaziAlaniAktif(){const a=document.activeElement;return a && (a.matches('input,textarea,select') || a.isContentEditable)}
window.addEventListener('keydown',e=>{
 if(e.code==='Escape'){basiliTuslar.clear();dur();return}
 if(yaziAlaniAktif() || !(e.code in tusYon) || e.ctrlKey || e.altKey || e.metaKey)return;
 e.preventDefault();
 if(e.repeat || basiliTuslar.has(e.code))return;
 basiliTuslar.add(e.code);
 basla(tusYon[e.code],performance.now());
});
window.addEventListener('keyup',e=>{
 if(!(e.code in tusYon))return;
 if(!basiliTuslar.has(e.code))return;
 e.preventDefault();
 basiliTuslar.delete(e.code);
 // Baska yon tusu basiliysa ona gec; aksi halde dur.
 if(basiliTuslar.size){const son=Array.from(basiliTuslar).at(-1);basla(tusYon[son])}else dur();
});
window.addEventListener('blur',()=>{basiliTuslar.clear();dur()});
document.addEventListener('visibilitychange',()=>{if(document.hidden){basiliTuslar.clear();dur()}benchReady()});
// ROB-17: 200 ms kalp atisi. Gizli sekmede H gonderilmez.
setInterval(()=>{
 if(yetki && ws && ws.readyState===WebSocket.OPEN && !document.hidden)ws.send('H|'+held);
},200);
el('indir').onclick=()=>{const cols=['session_id','seq','timestamp','client_sent_at','client_ack_at','pwm_applied','requested','applied','rtt_ms','process_ms','status','inject_delay_ms','inject_loss_pct','actual_queue_ms','esp_receive_ms','esp_ack_ms','browser_event_to_send_ms','network_rtt_remainder_ms','esp_process_us','gpio_write_ms','measurement_mode'];
const esc=v=>'"'+String(v??'').replaceAll('"','""')+'"';const csv=[cols.join(','),...kayitlar.map(k=>cols.map(c=>esc(k[c])).join(','))].join('\r\n');
const a=document.createElement('a');a.href=URL.createObjectURL(new Blob(['\ufeff'+csv],{type:'text/csv;charset=utf-8'}));a.download='robot_komut_kayitlari.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)};
el('benchSafe').onchange=()=>{if(!el('benchSafe').checked&&benchRunning)dur();benchReady();};
function agKosuluDegisti(e){
 dur();basiliTuslar.clear();
 // Tek bağımsız değişken: son seçilen koşul diğerini sıfırlar.
 if(Number(e.target.value)!==0){el(e.target.id==='gecikme'?'kayip':'gecikme').value='0';}
 benchReady();
}
el('gecikme').onchange=agKosuluDegisti;
el('kayip').onchange=agKosuluDegisti;
el('benchStart').onclick=benchStart;
el('benchStop').onclick=dur;
el('benchCsv').onclick=()=>{
 if(benchRunning||!benchRows.length)return;
 const cols=['attempt','seq','valid','status','browser_ms','network_est_ms','server_ms','gpio_stage_ms','event_to_gpio_est_ms','rtt_ms','sync_rtt_ms','offset_ms','mode'];
 const csv=[cols.join(','),...benchRows.map(r=>cols.map(k=>r[k]??'').join(','))].join('\r\n');
 const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([csv],{type:'text/csv'}));a.download='rob17_gecikme_200.csv';a.click();benchExported=true;setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
el('temizle').onclick=()=>{dur();yeniOturum();};
el('oturum').onclick=()=>{dur();yeniOturum();};
eskiyiYukle();sakla();gosterSon20();
baglan();
</script></body></html>
)ROBOTHTML";

void setup() {
  Serial.begin(115200);
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  motorCikislariniKapat();
  pinMode(TRIG, OUTPUT); pinMode(ECHO, INPUT);
  pinMode(YESIL_LED, OUTPUT); pinMode(KIRMIZI_LED, OUTPUT);
  digitalWrite(TRIG, LOW);
  digitalWrite(YESIL_LED, LOW); digitalWrite(KIRMIZI_LED, LOW);
  durdur("BASLANGIC");
  sensorOku();
  bootId = esp_random();
  journalReady = LittleFS.begin(true);
  if(journalReady) {
    if(!LittleFS.exists(JOURNAL_FILE)) {
      File f=LittleFS.open(JOURNAL_FILE,"w");
      if(f){f.print("boot_id,seq,requested,applied,status,esp_receive_us,esp_ack_us,pwm_applied,measurement_mode\n");f.close();}
      else journalReady=false;
    }
  }
  Serial.println(journalReady ? "Flash gunluk acildi" : "UYARI: LittleFS kullanilamiyor; gunluk yok");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_ADI, WIFI_SIFRE);
  sonWifiDeneme = millis();
  Serial.print("Wi-Fi baglaniyor");
  unsigned long bas = millis();
  while(WiFi.status() != WL_CONNECTED && millis()-bas < 15000) { delay(250); Serial.print('.'); }
  if(WiFi.status() == WL_CONNECTED) {
    Serial.print("\nIP: "); Serial.println(WiFi.localIP());
  } else {
    Serial.println("\nWi-Fi baglanamadi; ag erisimi gelene kadar robot DUR durumunda.");
  }
  http.on("/", HTTP_GET, [](){http.sendHeader("Cache-Control", "no-store");http.send_P(200, "text/html; charset=utf-8", SAYFA);});
  http.on("/durum", HTTP_GET, [](){http.send(200, "application/json", durumJson());});
  http.on("/gunluk.csv", HTTP_GET, [](){
    // Guvenlik: yerel ag erisimi olan herkes indirebilir; hotspot'u gizli tutun.
    journalFlush();
    if(!journalReady || !LittleFS.exists(JOURNAL_FILE)) {
      http.send(503,"text/plain; charset=utf-8","Kalici gunluk kullanilamiyor");return;
    }
    File f=LittleFS.open(JOURNAL_FILE,"r");
    if(!f){http.send(500,"text/plain","Gunluk acilamadi");return;}
    http.sendHeader("Content-Disposition","attachment; filename=esp32_komut_gunlugu.csv");
    http.streamFile(f,"text/csv");f.close();
  });
  if (xTaskCreate(safetyTask, "motorSafety", 3072, nullptr, 4, nullptr) != pdPASS) {
    motorCikislariniKapat();
    Serial.println("GUVENLIK GOREVI BASLATILAMADI; motorlar kilitli.");
    for (;;) delay(1000);
  }
  http.begin(); socketServer.begin(); socketServer.onEvent(socketOlay);
  sonOlcum = millis(); sonYayin = millis();
  Serial.println("Yazilim hazir: GERCEK_MOTOR_MODU (ilk testi tekerlekler havada)");
}
void loop() {
  bool pending;
  portENTER_CRITICAL(&safetyMux);
  pending = safetyPending;
  portEXIT_CRITICAL(&safetyMux);
  if (pending) {
    durdur("BAGIMSIZ_480MS_ZAMAN_ASIMI");
    zamanAsimiSayisi++;
    portENTER_CRITICAL(&safetyMux);
    safetyPending = false;
    portEXIT_CRITICAL(&safetyMux);
  }
  // Serial X arms a one-shot server-loop suspension after 8 seconds.
  // Use ONLY with wheels raised; reset is required after a successful test.
  while (Serial.available()) {
    int seriKomut = Serial.read();
    if (seriKomut == 'M') {
      bool degisti = false, mod = false;
      portENTER_CRITICAL(&safetyMux);
      if (!motorEnabled && hareket == 'S' && !freezeArmed && !freezeTest) {
        mekanikOlcumModu = !mekanikOlcumModu;
        mod = mekanikOlcumModu;
        digitalWrite(YESIL_LED, mod ? LOW : (!engel ? HIGH : LOW));
        degisti = true;
      }
      portEXIT_CRITICAL(&safetyMux);
      if (degisti) Serial.println(mod ? "MEKANIK_OLCUM: ACIK - yesil LED STBY isareti" : "MEKANIK_OLCUM: KAPALI - normal LED");
      else Serial.println("MEKANIK_OLCUM: once robotu durdurun.");
    } else if (seriKomut == 'X') {
      freezeArmed = true;
      freezeArm = millis();
      Serial.println("SUNUCU_TESTI: 8 saniye sonra kesilecek; tekerlekler havada olmali.");
    }
  }
  if (freezeArmed && millis() - freezeArm >= 8000) {
    freezeArmed = false;
    bool active;
    portENTER_CRITICAL(&safetyMux);
    active = motorEnabled && !safetyPending;
    if (active) { freezeStart = millis(); freezeTest = true; }
    portEXIT_CRITICAL(&safetyMux);
    if (active) {
      vTaskSuspend(nullptr); // suspend only Arduino loop, NOT the safety task
    } else Serial.println("SUNUCU_TESTI IPTAL: motor aktif degil.");
  }
  http.handleClient(); socketServer.loop();
  unsigned long simdi=millis();
  if (simdi-sonOlcum>=OLCUM_MS) {sonOlcum=simdi;sensorOku();}
  if (hareket!='S' && simdi-sonGecerliKomut>=WATCHDOG_MS) {
    zamanAsimiSayisi++;
    durdur("500MS_KOMUT_ZAMAN_ASIMI");
  }
  if(WiFi.status()!=WL_CONNECTED) {
    if(hareket!='S') durdur("WIFI_KOPTU");
    // Baglanti gelmediyse, aralikli yeniden baglanma denemesi yap.
    if(simdi-sonWifiDeneme>=WIFI_DENEME_MS) {
      sonWifiDeneme=simdi;
      WiFi.reconnect();
    }
  }
  if(simdi-lastJournalFlush>=JOURNAL_FLUSH_MS) {lastJournalFlush=simdi;journalFlush();}
  if(simdi-sonYayin>=YAYIN_MS) {
    sonYayin=simdi;
    String veri="D|"+durumJson();
    socketServer.broadcastTXT(veri);
  }
}
