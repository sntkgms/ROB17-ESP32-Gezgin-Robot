#include <WiFi.h>
#include <cstring>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// V9.9.9: Tum yonlerde kesintisiz surus, varsayilan sessiz buzzer, NVS kalici PWM,
// 4m parkura uyumlu sensor timeout, orantili dusuk PWM, LittleFS boyut korumasi
// ve fiziksel kanal isimlendirmesi (A=sag, B=sol).
// Ilk testi tekerlekler havadayken yapin. Buzzer GPIO16; AP + manuel/otonom mod.
const char* AP_ADI = "ROB-17";
const char* AP_SIFRE = "robot1234";
constexpr uint8_t TRIG = 26, ECHO = 27;
constexpr uint8_t YESIL_LED = 18, KIRMIZI_LED = 17;
constexpr uint8_t BUZZER = 16;
constexpr uint8_t BOOT_TUSU = 0; // DevKitC BOOT; sadece normal acilistan sonra kullanin
constexpr uint8_t PWMA = 25, AIN1 = 32, AIN2 = 33, STBY = 23;
constexpr uint8_t BIN1 = 21, BIN2 = 22, PWMB = 19;
// Ileri ve geri kalibrasyonu bagimsizdir. Ayarlar NVS (Preferences) uzerinde kalici saklanir.
constexpr uint8_t ILERI_SOL_VARSAYILAN = 110, ILERI_SAG_VARSAYILAN = 160; // Fiziksel sol=B, sag=A (saha testi)
constexpr uint8_t GERI_SOL_VARSAYILAN = 160, GERI_SAG_VARSAYILAN = 130; // Eski A=130, B=160 korunur
constexpr uint8_t PWM_MIN = 30, PWM_MAX = 255;
uint8_t ileriSol = ILERI_SOL_VARSAYILAN, ileriSag = ILERI_SAG_VARSAYILAN;
uint8_t geriSol = GERI_SOL_VARSAYILAN, geriSag = GERI_SAG_VARSAYILAN;
constexpr unsigned long FREN_MS = 300; // Normal manuel ileri/geri durus icin short-brake.
bool buzzerAcik = false; // Varsayilan sessiz; web panelinden acilip kapatilabilir.
constexpr uint8_t DONUS_HIZ = 175; // Zeminde rahat sag/sol donus hizi
// ECHO yokken sadece otonom ileri surus: orantili dusuk PWM ve sinirli sure.
constexpr uint8_t AUTO_ECHO_MIN_PWM = 95;
constexpr unsigned long AUTO_ECHO_MAX_MS = 8000;   // Genis salonda 8 sn kontrollu ilerleme
constexpr unsigned long SENSOR_STALE_MS = 600;     // Anlik dongu gecikmelerinde otonomu dusurmez
constexpr float ENGEL_ESIGI_CM = 20.0f;            // Manuel mod sert guvenlik esigi
constexpr float AUTO_ENGEL_CM = 25.0f;             // Otonom durma esigi
constexpr float AUTO_ACIK_CM = 32.0f;              // Histerezis: tekrar ileri cikma esigi
constexpr unsigned long OLCUM_MS = 150;
constexpr unsigned long YAYIN_MS = 250;
constexpr unsigned long WATCHDOG_MS = 500;
constexpr unsigned long HEARTBEAT_MS = 200; // Tarayici bu siklikta H gonderir
constexpr unsigned long AUTO_DUR_MS = 220;         // Engel sonrasi fren/bekleme
constexpr unsigned long AUTO_GERI_MS = 260;        // Engelle mesafe acmak icin kisa geri cekilme
constexpr unsigned long AUTO_GERI_DUR_MS = 150;    // Geriden donuse gecerken kisa bekleme
constexpr unsigned long AUTO_DON_MS = 380;         // ~45-60 derece net donus
constexpr unsigned long AUTO_SETTLE_MS = 220;      // Donus sonrasi taze sensor okumasi bekleme
constexpr unsigned long AUTO_BOOT_MS = 2000;
constexpr unsigned long ECHO_TIMEOUT_US = 28000; // ~4.8 m menzil; 4 m parkurda sahte ECHO_HATASI onlenir
// ESP32 flash gunlugu: PWM komut degerleri kaydedilir; gercek RPM olculmez.
// LittleFS icin flash bolumu olan bir ESP32 partition secilmelidir.
const char* JOURNAL_FILE = "/komut_gunlugu.csv";
const char* JOURNAL_BACKUP_FILE = "/komut_gunlugu_eski.csv";
const char* JOURNAL_HEADER = "boot_id,seq,requested,applied,status,esp_receive_us,esp_ack_us,pwm_applied,measurement_mode\n";
constexpr size_t JOURNAL_QUEUE_LIMIT = 40;
constexpr size_t JOURNAL_ROTATE_BYTES = 256 * 1024;       // Durusta otomatik dondurme (256 KB)
constexpr size_t JOURNAL_FORCE_ROTATE_BYTES = 300 * 1024; // Hic durmazsa zorunlu dondurme (300 KB)
constexpr unsigned long JOURNAL_FLUSH_MS = 250;

WebServer http(80);
WebSocketsServer socketServer(81);
Preferences prefs;
float mesafeCm = -1.0f;
unsigned long sonEchoUs = 0;
const char* sensorDurumu = "ECHO_YOK";
bool engel = true; // Manuel mod ve LED icin olcum yoksa guvensiz.
bool sensorDogrulandi = false, sensorOrnekHazir = false;
bool sonGecerliYolAcik = false;
unsigned long sonGecerliMesafe = 0, sonSensorSonuc = 0;
bool autoEchoSurus = false; // Motorun su anki dusuk PWM modu
char hareket = 'S'; // F, B, L, R, S
int surucuIstemci = -1;
unsigned long sonOlcum = 0, sonYayin = 0, sonGecerliKomut = 0;
unsigned long komutSayisi = 0, engellenenKomut = 0, zamanAsimiSayisi = 0;
unsigned long sonKomutSirasi = 0;
bool ilkKomut = true;
// Otonom mod acilista KAPALI. Web modu heartbeat ister; yerel mod BOOT ile acilir.
enum AutoMode { AUTO_OFF, AUTO_WEB, AUTO_LOCAL };
enum AutoPhase { AUTO_FORWARD, AUTO_PAUSE, AUTO_BACK, AUTO_BACK_PAUSE, AUTO_TURN, AUTO_SETTLE };
bool autoStart(AutoMode mode); // Arduino otomatik prototip olusturucusu icin
AutoMode autoMode = AUTO_OFF;
AutoPhase autoPhase = AUTO_FORWARD;
unsigned long autoSince = 0, bootSince = 0;
bool bootReady = false, bootHeld = false, bootConsumed = false;
bool autoRight = true;
uint8_t autoAttempts = 0;
bool apReady = false;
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
bool frenAktif = false; // safetyMux ile korunur; fren surus degildir.
unsigned long frenBaslangic = 0;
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
    // Freni bagimsiz gorev bitirir; loop takilsa bile STBY kapatilir.
    if (frenAktif && (now - frenBaslangic >= FREN_MS || now - safetyLast >= SAFETY_LIMIT_MS || safetyPending)) {
      digitalWrite(STBY, LOW);
      frenAktif = false;
    }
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

void kalibrasyonYukle() {
  // readOnly=false: ilk acilista alan yoksa hata basmadan olusturur.
  if (!prefs.begin("rob17", false)) return;
  uint8_t is = prefs.getUChar("iSol", ILERI_SOL_VARSAYILAN);
  uint8_t ia = prefs.getUChar("iSag", ILERI_SAG_VARSAYILAN);
  uint8_t gs = prefs.getUChar("gSol", GERI_SOL_VARSAYILAN);
  uint8_t ga = prefs.getUChar("gSag", GERI_SAG_VARSAYILAN);
  prefs.end();
  if (is >= PWM_MIN && is <= PWM_MAX) ileriSol = is;
  if (ia >= PWM_MIN && ia <= PWM_MAX) ileriSag = ia;
  if (gs >= PWM_MIN && gs <= PWM_MAX) geriSol = gs;
  if (ga >= PWM_MIN && ga <= PWM_MAX) geriSag = ga;
}

void kalibrasyonKaydet() {
  if (!prefs.begin("rob17", false)) return;
  prefs.putUChar("iSol", ileriSol);
  prefs.putUChar("iSag", ileriSag);
  prefs.putUChar("gSol", geriSol);
  prefs.putUChar("gSag", geriSag);
  prefs.end();
}

void journalQueueRow(const String& row) {
  if(!journalReady) { journalLost++; return; }
  if(journalCount >= JOURNAL_QUEUE_LIMIT) { journalLost++; return; }
  journalQueue[journalCount++] = row;
}

// Flash yazma; surus sirasinda duraklama yaratmamasi icin tercihen durusta cagirilir.
bool journalRotate() {
  if (!journalReady) return false;
  if (LittleFS.exists(JOURNAL_BACKUP_FILE)) LittleFS.remove(JOURNAL_BACKUP_FILE);
  if (LittleFS.exists(JOURNAL_FILE)) {
    if (!LittleFS.rename(JOURNAL_FILE, JOURNAL_BACKUP_FILE)) return false;
  }
  File f = LittleFS.open(JOURNAL_FILE, "w");
  if (!f) return false;
  bool ok = f.print(JOURNAL_HEADER) == strlen(JOURNAL_HEADER);
  f.flush();
  f.close();
  return ok;
}

// Flash yazma; surus sirasinda duraklama yaratmamasi icin tercihen durusta cagirilir.
void journalFlush() {
  if (!journalReady || !journalCount) return;
  File f = LittleFS.open(JOURNAL_FILE, "a");
  if (!f) { journalLost += journalCount; journalCount = 0; return; }
  size_t sz = f.size();
  if ((hareket == 'S' && sz >= JOURNAL_ROTATE_BYTES) || sz >= JOURNAL_FORCE_ROTATE_BYTES) {
    f.close();
    journalRotate();
    f = LittleFS.open(JOURNAL_FILE, "a");
    if (!f) { journalLost += journalCount; journalCount = 0; return; }
  }
  size_t completed = 0;
  for (size_t i = 0; i < journalCount; i++) {
    if (f.print(journalQueue[i]) != journalQueue[i].length()) break;
    ++completed;
  }
  f.flush();
  sz = f.size();
  f.close();
  journalWritten += completed;
  journalLost += journalCount - completed;
  journalCount = 0;
  if (hareket == 'S' && sz >= JOURNAL_ROTATE_BYTES) {
    journalRotate();
  }
}

// Otonom dusuk PWM hesabinda sol/sag kalibrasyon orani korunur ve olu bolge altina inilmez.
void motorPWMCifti(char yon, bool dusukPWM, uint8_t& solOut, uint8_t& sagOut) {
  if (yon == 'S') { solOut = 0; sagOut = 0; return; }
  if (yon == 'L' || yon == 'R') { solOut = DONUS_HIZ; sagOut = DONUS_HIZ; return; }
  uint8_t hSol = (yon == 'B') ? geriSol : ileriSol;
  uint8_t hSag = (yon == 'B') ? geriSag : ileriSag;
  if (!dusukPWM) { solOut = hSol; sagOut = hSag; return; }

  uint16_t sSol = (hSol * 3U + 2U) / 4U;
  uint16_t sSag = (hSag * 3U + 2U) / 4U;
  uint16_t minS = sSol < sSag ? sSol : sSag;
  if (minS > 0 && minS < AUTO_ECHO_MIN_PWM) {
    sSol = (sSol * AUTO_ECHO_MIN_PWM + minS / 2U) / minS;
    sSag = (sSag * AUTO_ECHO_MIN_PWM + minS / 2U) / minS;
    if (sSol > hSol) sSol = hSol;
    if (sSag > hSag) sSag = hSag;
  }
  if (sSol > PWM_MAX) sSol = PWM_MAX;
  if (sSag > PWM_MAX) sSag = PWM_MAX;
  solOut = (uint8_t)sSol;
  sagOut = (uint8_t)sSag;
}

String pwmMetni(char yon) {
  uint8_t sol = 0, sag = 0;
  motorPWMCifti(yon, autoEchoSurus, sol, sag);
  return String(sol) + "|" + String(sag);
}

void logCommand(unsigned long seq, char requested, char applied, const char* state,
                unsigned long rxUs, unsigned long ackUs) {
  // boot_id ve sirano birlikte tekil; zamanlar ESP32'nin kendi micros sayacidir.
  String pwm = pwmMetni(applied);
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


// ECHO yoklugu tek basina yolun acik oldugunu kanitlamaz.
// Once gecerli olcum gerekir; 5 saniye sonra yeni gecerli olcum zorunlu.
bool autoEchoIzinli(unsigned long now) {
  return sensorOrnekHazir && sensorDogrulandi && sonGecerliYolAcik && sonEchoUs == 0 &&
         strcmp(sensorDurumu, "ECHO_YOK") == 0 &&
         now - sonSensorSonuc <= SENSOR_STALE_MS &&
         now - sonGecerliMesafe < AUTO_ECHO_MAX_MS;
}
bool autoSensorHazir(unsigned long now) {
  return sensorOrnekHazir && now - sonSensorSonuc <= SENSOR_STALE_MS &&
         (mesafeCm >= 0 || autoEchoIzinli(now));
}
bool ileriEngelli() {
  return engel && !(autoMode != AUTO_OFF && autoEchoIzinli(millis()));
}

void motorCikislariniKapat() {
  autoEchoSurus = false;
  // Once surucuyu pasif yap: komut/kablolama degisiminde istenmeyen hareketi onle.
  portENTER_CRITICAL(&safetyMux);
  digitalWrite(STBY, LOW);
  if (mekanikOlcumModu) digitalWrite(YESIL_LED, LOW);
  motorEnabled = false;
  frenAktif = false;
  portEXIT_CRITICAL(&safetyMux);
  analogWrite(PWMA, 0); analogWrite(PWMB, 0);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
}

void durdur(const char* neden) {
  // Manuel ileri/geri durus ve otonom engel durusu: TB6612 short-brake (iki IN HIGH, PWM 0).
  // Kopma, watchdog ve olcum modu eski STBY kesmesini kullanir.
  const bool kullaniciDur = strcmp(neden, "KULLANICI_DUR") == 0;
  const bool otonomEngelDur = strcmp(neden, "OTONOM_ENGEL") == 0;
  const bool frenNedeni = kullaniciDur || otonomEngelDur;
  portENTER_CRITICAL(&safetyMux);
  const bool frenUygun = ((autoMode == AUTO_OFF && kullaniciDur) || (autoMode != AUTO_OFF && otonomEngelDur)) &&
                         !safetyPending && !mekanikOlcumModu && !freezeTest && !freezeArmed;
  const bool frenSuruyor = frenNedeni && frenUygun && hareket == 'S' && frenAktif &&
    millis() - frenBaslangic < FREN_MS && millis() - safetyLast < SAFETY_LIMIT_MS;
  const bool frenIste = frenNedeni && frenUygun && (hareket == 'F' || hareket == 'B') && motorEnabled;
  portEXIT_CRITICAL(&safetyMux);
  if (frenSuruyor) return;
  motorCikislariniKapat();
  if (frenIste) {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, HIGH);
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, HIGH);
    portENTER_CRITICAL(&safetyMux);
    if (!safetyPending && !freezeTest && millis() - safetyLast < SAFETY_LIMIT_MS) {
      frenBaslangic = millis();
      frenAktif = true;
      digitalWrite(STBY, HIGH);
    }
    portEXIT_CRITICAL(&safetyMux);
  }
  if (hareket != 'S') {
    Serial.printf("DUR: %s\n", neden);
    logSafety(neden);
  }
  hareket = 'S';
  sonDurmaNedeni = neden;
}

void hareketUygula(char yon) {
  if (yon == 'S') { durdur("DUR"); return; }
  if (yon == 'F' && ileriEngelli()) { durdur("ENGEL_VEYA_OLCUM_YOK"); return; }
  const bool dusukPWM = yon == 'F' && autoMode != AUTO_OFF && autoEchoIzinli(millis());
  // Ayni yon komutu (F, B, L, R) 100 ms arayla geldiginde motor cikislarini kesme.
  // Engel kontrolu yukarida; bagimsiz watchdog ve komut yenileme degismez.
  if (yon == hareket && autoEchoSurus == dusukPWM) {
    portENTER_CRITICAL(&safetyMux);
    bool surusDevam = motorEnabled && !frenAktif && !safetyPending && !freezeTest &&
                      millis() - safetyLast < SAFETY_LIMIT_MS;
    portEXIT_CRITICAL(&safetyMux);
    if (surusDevam) return;
  }
  // Fiziksel kanal eslemesi: Kanal A = sag motor, Kanal B = sol motor.
  int sagYon = 0, solYon = 0;
  if (yon == 'F') { sagYon = 1; solYon = 1; }
  else if (yon == 'B') { sagYon = -1; solYon = -1; }
  else if (yon == 'L') { sagYon = 1; solYon = -1; }  // Sag ileri, sol geri -> sola donus
  else if (yon == 'R') { sagYon = -1; solYon = 1; }  // Sag geri, sol ileri -> saga donus
  else { durdur("GECERSIZ_YON"); return; }
  uint8_t solPwm = 0, sagPwm = 0;
  motorPWMCifti(yon, dusukPWM, solPwm, sagPwm);
  motorCikislariniKapat();
  digitalWrite(AIN1, sagYon > 0 ? HIGH : LOW);
  digitalWrite(AIN2, sagYon < 0 ? HIGH : LOW);
  digitalWrite(BIN1, solYon > 0 ? HIGH : LOW);
  digitalWrite(BIN2, solYon < 0 ? HIGH : LOW);
  analogWrite(PWMA, sagPwm);
  analogWrite(PWMB, solPwm);
  bool enabled = false;
  portENTER_CRITICAL(&safetyMux);
  if (!safetyPending && !freezeTest && millis() - safetyLast < SAFETY_LIMIT_MS) {
    digitalWrite(STBY, HIGH);
    if (mekanikOlcumModu) digitalWrite(YESIL_LED, HIGH);
    motorEnabled = true;
    enabled = true;
  }
  portEXIT_CRITICAL(&safetyMux);
  if (enabled) { hareket = yon; autoEchoSurus = dusukPWM; }
  else durdur("BAGIMSIZ_GUVENLIK");
}

void buzzerGuncelle() {
  digitalWrite(BUZZER, (buzzerAcik && engel && mesafeCm >= 0) ? HIGH : LOW);
}

void sensorOku() {
  static uint8_t ardardaBosOkuma = 0;

  // Olcum baslamadan once ECHO hala HIGH ise sensor gercekten takili kalmistir.
  if (digitalRead(ECHO) == HIGH) {
    ardardaBosOkuma = 0;
    sonEchoUs = 0;
    sensorDurumu = "ECHO_HATASI";
    sensorDogrulandi = false;
    mesafeCm = -1;
    engel = true;
  } else {
    digitalWrite(TRIG, LOW); delayMicroseconds(2);
    digitalWrite(TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG, LOW);
    unsigned long echoUs = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
    sonEchoUs = echoUs;

    if (echoUs == 0) {
      // 28 ms sonunda yanki donmedi -> normal menzil disi.
      if (ardardaBosOkuma < 3) ardardaBosOkuma++;
      if (ardardaBosOkuma >= 3 || !sensorOrnekHazir) {
        sensorDurumu = "ECHO_YOK";
        mesafeCm = -1;
        // Sensor daha once gecerli olcum verdiyse ve son yol aciksa bos salonda ileri surusu kilitleme.
        engel = !(sensorDogrulandi && sonGecerliYolAcik);
      }
    } else {
      ardardaBosOkuma = 0;
      float sonuc = echoUs * 0.0343f / 2.0f;
      if (sonuc < 2.0f) {
        sensorDurumu = "MENZIL_DISI";
        sonGecerliYolAcik = false; // Kor bolgede arkasindan ECHO_YOK gelirse yol acik sayilmasin.
        mesafeCm = -1;
        engel = true;
      } else {
        if (sonuc > 400.0f) sonuc = 400.0f;
        sensorDurumu = "GECERLI";
        mesafeCm = sonuc;
        engel = (mesafeCm <= ENGEL_ESIGI_CM);
        sensorDogrulandi = true;
        sonGecerliYolAcik = !engel;
        sonGecerliMesafe = millis();
      }
    }
  }

  sonSensorSonuc = millis();
  sensorOrnekHazir = true;
  digitalWrite(KIRMIZI_LED, engel && mesafeCm >= 0 ? HIGH : LOW);
  portENTER_CRITICAL(&safetyMux);
  if (!mekanikOlcumModu) digitalWrite(YESIL_LED, !engel ? HIGH : LOW);
  portEXIT_CRITICAL(&safetyMux);
  if (ileriEngelli() && hareket == 'F') durdur("ENGEL_VEYA_OLCUM_YOK");
  buzzerGuncelle();
}

const char* autoModeText() {
  return autoMode == AUTO_WEB ? "WEB" : autoMode == AUTO_LOCAL ? "LOCAL" : "MANUAL";
}
void autoNotify() {
  if (surucuIstemci >= 0) { String msg = String("MODE|") + autoModeText(); socketServer.sendTXT((uint8_t)surucuIstemci, msg); }
}
void autoStop(const char* neden) {
  bool wasAuto = autoMode != AUTO_OFF;
  autoMode = AUTO_OFF;
  if (wasAuto) { durdur(neden); autoNotify(); }
}
bool autoStart(AutoMode mode) {
  portENTER_CRITICAL(&safetyMux);
  bool blocked = safetyPending || mekanikOlcumModu;
  portEXIT_CRITICAL(&safetyMux);
  if (autoMode != AUTO_OFF || hareket != 'S' || blocked || freezeArmed || freezeTest) return false;
  if (!autoSensorHazir(millis())) { durdur("OTONOM_OLCUM_YOK"); return false; }
  if (mode == AUTO_WEB && (surucuIstemci < 0 || !apReady)) return false;
  if (mode == AUTO_LOCAL && surucuIstemci >= 0) return false;
  autoMode = mode; autoPhase = AUTO_FORWARD; autoSince = millis(); autoAttempts = 0;
  refreshSafety(autoSince); autoNotify();
  return true;
}
void autoTick() {
  if (autoMode == AUTO_OFF) return;
  unsigned long now = millis();
  portENTER_CRITICAL(&safetyMux);
  bool tripped = safetyPending;
  portEXIT_CRITICAL(&safetyMux);
  if (tripped) { autoStop("OTONOM_GUVENLIK"); return; }
  if (!autoSensorHazir(now)) { autoStop("OTONOM_OLCUM_YOK"); return; }
  if (autoMode == AUTO_WEB && (surucuIstemci < 0 || !apReady || WiFi.softAPgetStationNum() == 0 || now - sonGecerliKomut >= SAFETY_LIMIT_MS)) {
    autoStop("OTONOM_BAGLANTI_KOPTU"); return;
  }
  if (autoMode == AUTO_LOCAL) refreshSafety(now);

  const bool echoIzin = autoEchoIzinli(now);
  const bool otonomEngel = (mesafeCm >= 0 && mesafeCm <= AUTO_ENGEL_CM) || (engel && !echoIzin);
  const bool yolAcik = echoIzin || (mesafeCm >= AUTO_ACIK_CM);

  switch (autoPhase) {
    case AUTO_FORWARD:
      if (otonomEngel) {
        durdur("OTONOM_ENGEL");
        autoPhase = AUTO_PAUSE;
        autoSince = now;
      } else {
        // 2 saniye boyunca sorunsuz ilerlediyse deneme sayacini sifirla (kosede pinponu onler).
        if (autoAttempts && now - autoSince >= 2000) autoAttempts = 0;
        if (hareket != 'F' || autoEchoSurus != echoIzin) hareketUygula('F');
      }
      break;
    case AUTO_PAUSE:
      if (now - autoSince >= AUTO_DUR_MS) {
        if (yolAcik) { autoPhase = AUTO_FORWARD; autoSince = now; break; }
        hareketUygula('B');
        autoPhase = AUTO_BACK;
        autoSince = now;
      }
      break;
    case AUTO_BACK:
      if (now - autoSince >= AUTO_GERI_MS) {
        durdur("OTONOM_GERI_BITTI");
        autoPhase = AUTO_BACK_PAUSE;
        autoSince = now;
      }
      break;
    case AUTO_BACK_PAUSE:
      if (now - autoSince >= AUTO_GERI_DUR_MS) {
        if (yolAcik) { autoPhase = AUTO_FORWARD; autoSince = now; break; }
        if (autoAttempts >= 6) { autoStop("OTONOM_YOL_BULUNAMADI"); break; }
        ++autoAttempts;
        hareketUygula(autoRight ? 'R' : 'L');
        autoPhase = AUTO_TURN;
        autoSince = now;
      }
      break;
    case AUTO_TURN:
      if (now - autoSince >= AUTO_DON_MS) {
        durdur("OTONOM_DONUS_BITTI");
        autoPhase = AUTO_SETTLE;
        autoSince = now;
      }
      break;
    case AUTO_SETTLE:
      if (now - autoSince >= AUTO_SETTLE_MS) {
        if (yolAcik) {
          autoPhase = AUTO_FORWARD;
          autoSince = now;
        } else {
          if (autoAttempts >= 6) { autoStop("OTONOM_YOL_BULUNAMADI"); break; }
          ++autoAttempts;
          hareketUygula(autoRight ? 'R' : 'L');
          autoPhase = AUTO_TURN;
          autoSince = now;
        }
      }
      break;
  }
}
void bootTick() {
  bool pressed = digitalRead(BOOT_TUSU) == LOW;
  unsigned long now = millis();
  if (!bootReady) { if (!pressed) bootReady = true; return; }
  if (pressed && !bootHeld) {
    bootHeld = true; bootSince = now; bootConsumed = false;
    if (autoMode != AUTO_OFF) { autoStop("BOOT_DUR"); bootConsumed = true; }
    else if (hareket != 'S') { durdur("BOOT_DUR"); bootConsumed = true; }
  }
  if (!pressed && bootHeld) {
    bootHeld = false;
    if (!bootConsumed && now - bootSince >= AUTO_BOOT_MS) autoStart(AUTO_LOCAL);
  }
}

String durumJson() {
  String j = "{\"mesafe\":";
  j += mesafeCm < 0 ? String("null") : String(mesafeCm, 1);
  j += ",\"engel\":"; j += engel ? "true" : "false";
  j += ",\"mode\":\""; j += autoModeText(); j += "\"";
  j += ",\"otonom_echo_izin\":"; j += (autoMode != AUTO_OFF && autoEchoIzinli(millis())) ? "true" : "false";
  j += ",\"led\":"; j += (engel && mesafeCm >= 0) ? "true" : "false"; // eski kirmizi LED alani korunur
  portENTER_CRITICAL(&safetyMux);
  bool mekanikMod = mekanikOlcumModu;
  bool yesilKomut = mekanikMod ? motorEnabled : !engel;
  portEXIT_CRITICAL(&safetyMux);
  j += ",\"yesil_led\":"; j += yesilKomut ? "true" : "false";
  j += ",\"mekanik_mod\":"; j += mekanikMod ? "true" : "false";
  j += ",\"echo_us\":"; j += String(sonEchoUs);
  j += ",\"sensor_durumu\":\""; j += sensorDurumu; j += "\"";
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

// Ayar komutlari yalniz yetkili WebSocket istemcisinden kabul edilir.
bool pwmOku(const uint8_t* p, size_t n, uint8_t& sonuc) {
  if (n < 2 || n > 3) return false;
  unsigned int deger = 0;
  for (size_t i = 0; i < n; ++i) {
    if (p[i] < '0' || p[i] > '9') return false;
    deger = deger * 10 + p[i] - '0';
  }
  if (deger < PWM_MIN || deger > PWM_MAX) return false;
  sonuc = (uint8_t)deger;
  return true;
}
bool kalibrasyonUygula(uint8_t is, uint8_t ia, uint8_t gs, uint8_t ga) {
  const uint8_t degerler[] = {is, ia, gs, ga};
  for (uint8_t deger : degerler) if (deger < PWM_MIN || deger > PWM_MAX) return false;
  portENTER_CRITICAL(&safetyMux);
  bool uygun = !motorEnabled && !safetyPending && !mekanikOlcumModu && !freezeTest;
  bool frenVar = frenAktif;
  portEXIT_CRITICAL(&safetyMux);
  if (!uygun || freezeArmed || hareket != 'S' || autoMode != AUTO_OFF) return false;
  // 300 ms short-brake sirasinda ayar gelirse freni temizce kapatip ayari kabul et.
  if (frenVar) motorCikislariniKapat();
  ileriSol = is; ileriSag = ia; geriSol = gs; geriSag = ga;
  kalibrasyonKaydet();
  return true; // Motoru baslatmaz, watchdog'u yenilemez.
}
void ayarYanit(uint8_t no, const char* sonuc) {
  String msg = String("K|") + sonuc + "|" + String(ileriSol) + "|" + String(ileriSag) + "|" + String(geriSol) + "|" + String(geriSag) + "|" + (buzzerAcik ? "1" : "0");
  socketServer.sendTXT(no, msg);
}

// C|sira|yon biciminde komut; A|sira|istenen|gercek|esp_alim_ms|esp_onay_ms biciminde onay.
void socketOlay(uint8_t no, WStype_t tur, uint8_t* payload, size_t uzunluk) {
  if (tur == WStype_CONNECTED) {
    if (surucuIstemci == -1) {
      autoStop("YENI_KONTROLCU");
      surucuIstemci = no;
      durdur("YENI_KONTROLCU");
      refreshSafety(millis());
      sonKomutSirasi = 0;
      ilkKomut = true;
      socketServer.sendTXT(no, "READY");
      ayarYanit(no, "STATE");
    } else socketServer.sendTXT(no, "BUSY");
    return;
  }
  if (tur == WStype_DISCONNECTED) {
    if (surucuIstemci == no) {
      surucuIstemci = -1;
      autoStop("BAGLANTI_KOPTU");
      durdur("BAGLANTI_KOPTU");
    }
    return;
  }
  if (tur != WStype_TEXT || no != surucuIstemci) return;
  // K|ileriSol|ileriSag|geriSol|geriSag: dururken PWM ayari (kalici NVS kaydi).
  if (uzunluk >= 2 && payload[0] == 'K' && payload[1] == '|') {
    uint8_t deger[4] = {0,0,0,0};
    size_t bas = 2, adet = 0;
    bool ok = uzunluk <= 18;
    for (size_t i = 2; ok && i <= uzunluk; ++i) {
      if (i == uzunluk || payload[i] == '|') {
        if (adet >= 4 || !pwmOku(payload + bas, i - bas, deger[adet])) { ok = false; break; }
        ++adet; bas = i + 1;
      }
    }
    ok = ok && adet == 4 && kalibrasyonUygula(deger[0], deger[1], deger[2], deger[3]);
    ayarYanit(no, ok ? "OK" : "REJECT");
    return;
  }
  if (uzunluk == 3 && payload[0] == 'B' && payload[1] == '|' && (payload[2] == '0' || payload[2] == '1')) {
    buzzerAcik = payload[2] == '1';
    buzzerGuncelle();
    socketServer.sendTXT(no, buzzerAcik ? "B|1" : "B|0");
    return;
  }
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
  // O|1: web otonom baslat; O|0: durdur. Manuel komutlar otonomu iptal eder.
  if (uzunluk == 3 && payload[0] == 'O' && payload[1] == '|') {
    if (payload[2] == '0') { autoStop("OTONOM_KULLANICI_DUR"); durdur("KULLANICI_DUR"); autoNotify(); }
    else if (payload[2] == '1') {
      if (autoMode == AUTO_OFF) { durdur("OTONOM_MOD_GECIS"); autoStart(AUTO_WEB); }
      autoNotify();
    }
    return;
  }
  // H|S / H|F / H|B / H|L / H|R: tarayicinin HALEN istedigi yon.
  // Ozellikle DUR paketi kaybolsa bile H|S hareketi durdurur.
  if (uzunluk == 3 && payload[0] == 'H' && payload[1] == '|') {
    const char istenen = (char)payload[2];
    if (autoMode == AUTO_WEB) {
      if (istenen == 'A') refreshSafety(millis());
      else autoStop("OTONOM_HEARTBEAT_DUR");
      return;
    }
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
  autoStop("MANUEL_KOMUT");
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
  String yanit = "A|" + sira + "|" + String(komut) + "|" + String(hareket) + "|" + String(alindi) + "|" + String(onayHazir) + "|" + String(espIslemUs) + "|" + String(espBaslangicUs) + "|" + String(gpioBasUs) + "|" + String(gpioBitUs) + "|" + pwmMetni(hareket);
  socketServer.sendTXT(no, yanit);
  logCommand(komutSirasi,komut,hareket,
    (komut=='F' && engel) ? "BLOCKED" : "ACK",espBaslangicUs,micros());
}

const char SAYFA[] PROGMEM = R"ROBOTHTML(
<!doctype html><html lang="tr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 Robot Kontrol</title><style>
:root{color-scheme:dark;--bg:#0f172a;--panel:#172438;--line:#30435e;--muted:#b6c7db;--accent:#22d3ee}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#f1f5ff;font:14px system-ui,Arial,sans-serif;padding:20px}main{max-width:1500px;margin:auto;display:grid;gap:15px}h1{font-size:clamp(20px,2.3vw,29px);margin:0;letter-spacing:-.3px}h2{font-size:18px;margin:0 0 14px}p{margin:8px 0}.alt,small{color:var(--muted);font-size:13px;line-height:1.5}.header{display:flex;align-items:center;justify-content:space-between;gap:16px;flex-wrap:wrap}.header .alt{margin-top:4px}.header-tools{display:flex;align-items:center;gap:12px;flex-wrap:wrap}.connection{display:flex;align-items:center}.connection #baglanti{font-size:14px;margin:0;padding:8px 12px;border:1px solid #3a5269;border-radius:999px;color:#cbd5e1;background:#1d293b;font-weight:700}.connection #baglanti:before{content:'●';margin-right:7px}.connection #baglanti.good{color:#6ee7b7;background:#12352e;border-color:#267d60}.connection #baglanti.bad{color:#fca5a5;background:#3d2029;border-color:#97424c}
.metrics{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:15px;align-items:start}.card{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:18px;min-width:0}.metrics>.card{min-height:145px}.metrics>.card:nth-child(1){border-top:3px solid #22d3ee}.metrics>.card:nth-child(2){border-top:3px solid #3b82f6}.metrics>.card:nth-child(3){border-top:3px solid #a78bfa}.card>b{color:#c7d6e7;font-size:14px}.kpi{font-size:clamp(27px,3vw,40px);font-weight:800;line-height:1.15;margin:9px 0;color:var(--accent);overflow-wrap:anywhere}.good{color:#6ee7b7}.bad{color:#fbbf24}#hareket{color:#93c5fd}#rtt{color:#c4b5fd}#engel{font-size:13px;font-weight:700}#neden,#islem,#son20,#led{font-size:13px;line-height:1.5}
.workspace{display:grid;grid-template-columns:1.05fr 1fr;gap:15px;align-items:stretch}.controls{text-align:center;display:flex;flex-direction:column;justify-content:center;min-height:350px;border-top:3px solid #3b82f6}.controls h2{font-size:22px;margin-bottom:18px}.controls>div:not(.keys):not(.safety-note){display:flex;justify-content:center;gap:10px;margin:5px 0}.controls button{width:clamp(85px,10vw,145px);min-height:65px;padding:12px 5px;background:#2563eb;color:#fff;border:1px solid #6398f5;border-radius:12px;font-size:clamp(16px,1.6vw,22px);font-weight:750;cursor:pointer;touch-action:none;user-select:none}.controls button:hover{background:#3478e8}.controls button:active{background:#1d4ed8;outline:3px solid #93c5fd}.controls button.stop{background:#dc2626;border-color:#f87171}.controls button.stop:hover,.controls button.stop:active{background:#b91c1c}.keys{display:flex;align-items:center;justify-content:center;gap:6px;margin:15px 0 8px;color:var(--muted);flex-wrap:wrap}kbd{background:#0f172a;border:1px solid #52647c;border-radius:5px;padding:3px 7px;color:#e2e8f0;font:600 13px system-ui}.safety-note{font-size:12px;color:#9cb4cc;margin-top:8px}.command-table{border-top:3px solid #22d3ee}.command-table>div{max-height:345px;overflow:auto}table{width:100%;border-collapse:collapse;font-size:13px}th,td{text-align:left;border-bottom:1px solid #30435e;padding:9px 8px;white-space:nowrap}th{position:sticky;top:0;background:#233650;z-index:1}tbody tr:nth-child(even){background:#ffffff04}
.analysis{position:relative;border:1px solid #526b8b;border-radius:11px;background:#20334f}.analysis>summary{padding:10px 15px;color:#e0ecff;font-weight:750;cursor:pointer;list-style:none}.analysis>summary::-webkit-details-marker{display:none}.analysis>summary:after{content:' ▾'}.analysis[open]>summary:after{content:' ▴'}.analysis-panel{position:absolute;right:0;top:calc(100% + 10px);z-index:5;width:min(760px,calc(100vw - 40px));padding:14px;background:#101b2d;border:1px solid #526b8b;border-radius:14px;box-shadow:0 14px 35px #0008;display:grid;grid-template-columns:1fr 1fr;gap:12px;max-height:75vh;overflow:auto}.analysis-panel>.card:last-child{grid-column:1/-1}.analysis-panel .card{padding:15px}.bar{display:flex;gap:8px;align-items:center;flex-wrap:wrap}.analysis-panel>.card:first-child .bar{display:grid;grid-template-columns:1fr}label{color:var(--muted);font-size:13px}select{background:#0f172a;color:white;padding:9px;border-radius:7px;border:1px solid #526b8b;font-size:14px}button.action{padding:9px 12px;border:1px solid #526b8b;border-radius:8px;background:#264369;color:white;font-size:13px;font-weight:650;cursor:pointer}button.action:disabled{opacity:.5;cursor:not-allowed}#benchStop{background:#852c39;border-color:#f87171}#benchStart:not(:disabled){background:#166534}button:focus-visible,summary:focus-visible,select:focus-visible,input:focus-visible{outline:2px solid #22d3ee;outline-offset:2px}input[type=checkbox]{accent-color:#3b82f6}details.help, .metrics details{margin-top:9px;font-size:13px;color:var(--muted)}summary{cursor:pointer;color:#a5d8fa}details[open]>summary{margin-bottom:6px}.warning{color:#fbbf24;font-weight:650}#benchSummary{font-size:12px;max-height:130px;overflow:auto}#gunlukDurum,#saatDurum{overflow-wrap:anywhere}footer{font-size:12px;text-align:center;color:#91a5bd;padding:4px}
@media(max-width:900px){.workspace{grid-template-columns:1fr}.controls{min-height:310px}.metrics{gap:9px}.card{padding:13px}.analysis-panel{position:static;width:100%;max-height:none}.analysis[open]{width:100%}.header-tools{width:100%}.analysis-panel{box-shadow:none}}@media(max-width:560px){body{padding:10px}.metrics{grid-template-columns:1fr}.metrics>.card{min-height:0}.analysis-panel{grid-template-columns:1fr}.controls button{width:29%;min-height:58px}.controls>div:not(.keys):not(.safety-note){gap:6px}.header-tools{gap:8px}.controls{min-height:0}}

/* V9.8: visual-only button polish; hit areas and layout unchanged. */
.controls button{background:linear-gradient(155deg,#3b82f6 0%,#2563eb 55%,#1d4ed8 100%);border:1px solid #79a9ff;border-radius:15px;box-shadow:0 4px 0 #173c91,0 7px 13px #0005,inset 0 1px 0 #ffffff32; text-shadow:0 1px 2px #0003;transition:background .12s,box-shadow .12s;}
@media(hover:hover){.controls button:hover{background:linear-gradient(155deg,#60a5fa,#2563eb);box-shadow:0 4px 0 #173c91,0 8px 18px #2563eb40,inset 0 1px 0 #ffffff45;}.controls button.stop:hover{background:linear-gradient(155deg,#fb7185,#dc2626);}}
.controls button:active{background:linear-gradient(155deg,#2563eb,#1e40af);box-shadow:inset 0 3px 6px #0004,0 1px 0 #173c91;outline:2px solid #93c5fd;outline-offset:1px;}
.controls button.stop{background:linear-gradient(155deg,#f43f5e,#dc2626 60%,#b91c1c);border-color:#fda4af;box-shadow:0 4px 0 #831d2c,0 7px 13px #0005,inset 0 1px 0 #ffffff32;}
.controls button.stop:active{background:linear-gradient(155deg,#dc2626,#991b1b);box-shadow:inset 0 3px 6px #0004,0 1px 0 #831d2c;outline-color:#fda4af;}
button.action,.analysis>summary{box-shadow:inset 0 1px 0 #ffffff14,0 2px 5px #0003;}
button.action:not(:disabled):active{box-shadow:inset 0 2px 4px #0005;}
@media(prefers-reduced-motion:reduce){.controls button{transition:none}}

/* V9.9: presentation only. Existing controls and hit areas preserved. */
:root{--bg:#081827;--panel:#102335;--line:#31546a;--muted:#bacddd;--accent:#56dce7}
body{background:radial-gradient(ellipse at 90% 0%,#163a50 0%,transparent 43%),radial-gradient(ellipse at 5% 100%,#10384a 0%,transparent 46%),#081827;min-height:100vh}
.card{background:linear-gradient(145deg,#142a3c,#0c2030);border-color:#31576c;box-shadow:inset 0 1px 0 #c6faff12,0 6px 20px #0003}
.metrics{align-items:stretch}.metrics>.card{position:relative;min-height:170px;overflow:hidden;border-top-width:1px;border-color:#427e99}.metrics>.card:nth-child(1),.metrics>.card:nth-child(2),.metrics>.card:nth-child(3){border-top:1px solid #4b9db5}
.metrics>.card:nth-child(-n+2){padding-right:clamp(80px,12vw,160px)}
#hareket{color:#f0f7ff}#rtt{color:#f0f7ff}#mesafe{color:#68dbe6}
.visual-meter{position:absolute;right:10px;top:50%;transform:translateY(-50%);width:clamp(72px,11vw,150px);height:auto;pointer-events:none;opacity:.94;color:#67dce8}
.visual-meter .track{stroke:#31556b;fill:none}.visual-meter .arc{stroke:currentColor;fill:none;stroke-linecap:round;transition:stroke-dashoffset .22s,stroke .22s}.visual-meter[data-state=near]{color:#f3b46d}.visual-meter[data-state=unknown]{color:#60788b}.visual-meter[data-state=moving]{color:#62dce8}.visual-meter[data-state=stopped]{color:#809caf}.visual-meter .arrow{fill:currentColor;transition:transform .2s;transform-origin:0 0}
.rtt-visual{display:block;width:100%;height:29px;margin:0 0 5px;pointer-events:none}.rtt-visual polyline{fill:none;stroke:#70dbe6;stroke-width:1.8;vector-effect:non-scaling-stroke;stroke-linejoin:round;stroke-linecap:round}.rtt-visual .gridline{stroke:#35576a;stroke-width:.6;stroke-dasharray:3 4}
.controls,.command-table{border-top:1px solid #57a6be}.controls h2{color:#f1f9ff}.controls button{background:linear-gradient(155deg,#2b607c 0%,#18415a 42%,#102d40 100%);border:1px solid #529fbe;border-radius:18px;box-shadow:inset 0 1px 1px #c6faff66,inset 0 -3px 13px #36b8d52c,0 5px 12px #0006,0 0 13px #23b6d51c;text-shadow:0 1px 3px #0008;color:#f5fbff}
.controls button.stop{background:linear-gradient(155deg,#a34b62,#742b40 48%,#481e30);border-color:#e37e92;box-shadow:inset 0 1px 1px #ffd4de66,inset 0 -3px 12px #e34a6226,0 5px 12px #0006,0 0 12px #e34a6224}
@media(hover:hover){.controls button:hover{background:linear-gradient(155deg,#397c94,#1e4e65 48%,#15394c);box-shadow:inset 0 1px 1px #c6faff77,0 0 16px #42d7e940,0 4px 12px #0006}.controls button.stop:hover{background:linear-gradient(155deg,#b65b71,#8a374e,#57273a)}}
.controls button:active{background:linear-gradient(155deg,#153648,#24647c);box-shadow:inset 0 3px 10px #0008,0 0 10px #55d6e64d;outline:2px solid #8ce4ef}.controls button.stop:active{background:linear-gradient(155deg,#542638,#9e435b);box-shadow:inset 0 3px 10px #0008,0 0 10px #e37e924d;outline-color:#f2a4b3}
.command-table th{background:#18394c}.command-table td{border-color:#294759}.analysis{background:#19394d}.analysis-panel{background:#0c2030}button.action{background:#20465b;border-color:#487991}#benchStop{background:#743345;border-color:#b66a7e}footer{color:#a6becd}
@media(max-width:560px){.metrics>.card{min-height:125px}.metrics>.card:nth-child(-n+2){padding-right:100px}.visual-meter{width:84px}.controls button{border-radius:14px}}
@media(prefers-reduced-motion:reduce){.visual-meter .arc,.visual-meter .arrow{transition:none}}
/* Mobilde uzun basma: hareket kontrolu kartinin tamaminda ve aksiyon butonlarinda secim/kopyalama menusunu engelle. */
.controls,.controls *,button.action,button.action *{
  -webkit-touch-callout:none;-webkit-user-select:none;-moz-user-select:none;user-select:none;
  -webkit-tap-highlight-color:transparent;
}
.controls{touch-action:manipulation;}
.controls button{touch-action:none;}
/* V9.9.5: kompakt ayarlar, mevcut kontrol yerlesimi korunur. */
.robot-settings{display:flex;align-items:center;gap:12px;flex-wrap:wrap;padding:12px 16px}
.robot-settings h2{font-size:15px;margin:0 4px 0 0}.robot-settings label{display:flex;align-items:center;gap:7px}
.robot-settings input[type=number]{width:75px;background:#0b1c2a;color:#f1f5ff;border:1px solid #427e99;border-radius:7px;padding:8px;font-size:16px}
.robot-settings .alt{flex-basis:100%;margin:0}.robot-settings #buzzerToggle[aria-pressed=true]{background:#155b53;border-color:#4a9e8e}
@media(max-width:560px){.robot-settings{gap:8px;padding:12px}.robot-settings h2{flex-basis:100%}}
</style></head><body><main>
<header class="header"><div><h1>🤖 ROB-17 · Akıllı Gezgin Robot</h1><div class="alt">V9.9.9 · ESP32 Robot Kontrol Paneli · WebSocket 81 / HTTP 80</div></div><div class="header-tools"><div class="connection"><div id="baglanti" class="kpi">Bağlanıyor...</div></div><button class="action" id="autoToggle" disabled>Otonom başlat</button><span id="autoState" class="alt">Manuel mod</span><button class="action" id="benchStop">Testi durdur</button><details class="analysis"><summary>⚙ Deney ve Analiz</summary><div class="analysis-panel"><section class="card"><h2>Gerçek robot testi</h2><div class="bar"><label>Komut geciktirme</label><select id="gecikme"><option value="0">Kapalı (0 ms)</option><option value="50">50 ms</option><option value="150">150 ms</option><option value="300">300 ms</option></select>
<label>Komut atlama</label><select id="kayip"><option value="0">Kapalı (%0)</option><option value="5">%5</option><option value="20">%20</option></select></div>
<details class="help"><summary>ⓘ Bilgi</summary><p class="alt">Yazılımsal deney: hareket komutları gönderilmeden önce geciktirilir veya rastgele atlanır. DUR, heartbeat ve güvenlik komutları etkilenmez. RTT yapay beklemeyi içermez; CSV dosyasında ayrı kaydedilir. Her deneyde yalnız bir ağ koşulu seçin.</p></details></section><section class="card"><h2>Kayıtlar</h2><div id="sayim">0 örnek</div><div id="gunlukDurum" class="alt">ESP32 kalıcı günlük: kontrol ediliyor...</div><div id="kalicilik" class="alt">Yerel kayıt durumu kontrol ediliyor...</div><div class="bar"><button class="action" id="indir">CSV indir</button><button class="action" id="temizle">Kayıtları temizle</button><button class="action" id="oturum">Yeni oturum</button></div><details class="help"><summary>ⓘ Bilgi</summary><p class="alt">Kayıtlar tarayıcı yerel alanına da kaydedilir; ESP32 alinan komutlari flash dosyasina yazar (http://CIHAZ_IP/gunluk.csv); kalıcı arşiv için CSV indirin. Gizli modda veya depolama doluysa otomatik kayıt yapılamayabilir. SQLite'a aktarmak için pakette Python aracı var.</p></details></section><section class="card"><h2>200 komutluk gecikme deneyi</h2><p class="warning">Yalnızca tekerlekler güvenli şekilde havadayken.</p><details class="help"><summary>ⓘ Ölçüm yöntemi</summary><p class="alt">Otomatik geri/dur darbeleri; gerçek klavye ve mekanik gecikme değildir.</p></details><div class="bar"><label><input type="checkbox" id="benchSafe"> Tekerlekler havada ve motor anahtarı erişilebilir.</label><button class="action" id="benchStart" disabled>200 ölçüm başlat</button><button class="action" id="benchCsv" disabled>Ölçüm CSV indir</button></div><p id="benchStatus">Hazır değil: saat yankısı bekleniyor.</p><pre id="benchSummary" style="white-space:pre-wrap"></pre></section></div></details></div></header>
<section class="card robot-settings" aria-label="Robot ayarları"><h2>⚙ Robot ayarları</h2>
<label>İleri sol <input id="solPwm" type="number" min="30" max="255" step="1" value="110" inputmode="numeric" disabled></label>
<label>İleri sağ <input id="sagPwm" type="number" min="30" max="255" step="1" value="160" inputmode="numeric" disabled></label>
<label>Geri sol <input id="geriSolPwm" type="number" min="30" max="255" step="1" value="160" inputmode="numeric" disabled></label>
<label>Geri sağ <input id="geriSagPwm" type="number" min="30" max="255" step="1" value="130" inputmode="numeric" disabled></label>
<button class="action" id="pwmApply" disabled>Ayarları uygula</button><button class="action" id="pwmReset" disabled>Varsayılana dön</button>
<button class="action" id="buzzerToggle" aria-pressed="false" disabled>🔇 Buzzer kapalı</button>
<label><input id="kisaIleri" type="checkbox" disabled> Kısa adımlı ileri (deneysel)</label>
<p class="alt" id="adimDurum" role="status">Kapalı · 800 ms ileri / en az 400 ms duruş.</p>
<p class="alt" id="ayarDurum" role="status">Bağlantı bekleniyor. PWM yalnızca robot dururken değişir.</p></section>
<div class="metrics"><section class="card"><b>Mesafe</b><div id="mesafe" class="kpi">--</div><div id="engel">Ölçüm bekleniyor</div><div id="led">LED: --</div><svg class="visual-meter" id="visualDistance" viewBox="0 0 120 120" aria-hidden="true" data-state="unknown"><circle class="track" cx="60" cy="60" r="49" stroke-width="1" stroke-dasharray="1 4"/><circle class="track" cx="60" cy="60" r="42" stroke-width="5"/><circle id="visualDistanceArc" class="arc" cx="60" cy="60" r="42" stroke-width="5" stroke-dasharray="263.894" stroke-dashoffset="263.894" transform="rotate(-90 60 60)"/><circle class="track" cx="60" cy="60" r="32" stroke-width="1"/><path d="M60 60 L60 32 M52 60 A8 8 0 1 0 68 60 A8 8 0 1 0 52 60" fill="none" stroke="currentColor" stroke-width="1.5" opacity=".75"/></svg></section><section class="card"><b>Hareket</b><div class="kpi" id="hareket">S</div><div id="neden">Durduruldu</div><small>F ileri · B geri · L sol · R sağ · S dur</small><svg class="visual-meter" id="visualMotion" viewBox="0 0 120 120" aria-hidden="true" data-state="stopped"><circle class="track" cx="60" cy="60" r="47" stroke-width="1" stroke-dasharray="2 5"/><circle class="track" cx="60" cy="60" r="38" stroke-width="1.5"/><path d="M60 8 V16 M60 104 V112 M8 60 H16 M104 60 H112" stroke="currentColor" stroke-width="2" opacity=".7"/><rect id="visualStop" x="47" y="47" width="26" height="26" rx="5" fill="currentColor"/><path id="visualArrow" class="arrow" d="M60 28 L78 51 H67 V87 H53 V51 H42 Z" visibility="hidden"/></svg></section><section class="card"><b>Son komut RTT</b><div id="rtt" class="kpi">-- ms</div><svg class="rtt-visual" viewBox="0 0 300 30" preserveAspectRatio="none" aria-hidden="true"><path class="gridline" d="M0 15 H300 M0 28 H300"/><polyline id="visualRttLine" points=""/></svg><div id="son20">Son 20 RTT: medyan -- / en yüksek --</div><div id="islem">ESP32 işleme: -- ms</div><details><summary>Teknik ölçüm ayrıntıları</summary><div id="saatDurum" class="alt">Saat yankisi: henüz ölçülmedi</div><div id="olcumNotu">Ağ: saat yankısından yaklaşık tek yön; otomatik deney CSV dosyasında. GPIO aşaması motor sürücüsü çağrılarını kapsar.</div><small>Gerçek robot bağlı; tam fiziksel gecikme bütçesi ayrıca ölçülmelidir.</small></details></section></div>
<div class="workspace"><section class="card controls"><h2>Hareket kontrolü</h2><div><button data-yon="F">↑ İLERİ</button></div>
<div><button data-yon="L">← SOL</button><button data-yon="S" class="stop">■ DUR</button><button data-yon="R">SAĞ →</button></div>
<div><button data-yon="B">↓ GERİ</button></div>
<div class="keys"><kbd>W</kbd> <kbd>A</kbd> <kbd>S</kbd> <kbd>D</kbd> <span>veya ok tuşları</span></div><small>Basılı tut: hareket · Bırak: dur · Engel varsa ileri engellenir.</small><div class="safety-note">Kontrol kaybolduğunda robot güvenli duruma geçer.</div></section><section class="card command-table"><h2>Son komut kayıtları</h2><div style="overflow-x:auto"><table><thead><tr><th>Sıra</th><th>Komut</th><th>Sonuç</th><th>RTT (ms)</th><th>İşleme (ms)</th><th>Durum</th></tr></thead><tbody id="kayitTablo"></tbody></table></div></section></div><footer>ROB-17 · Kayseri Üniversitesi · Robotik Projesi</footer>
</main><script>
let ws=null, yetki=false, held='S', interval=null, activeSocket=null, hareketNesli=0;
let autoRequested=false, autoMode='MANUAL';
// Yalniz manuel web kontrolu. Firmware watchdog, engel ve fren mantigi aynen kalir.
const ADIM_ILERI_MS=800, ADIM_DUR_MS=400, ADIM_ACK_LIMIT_MS=450;
let adimAktif=false, adimFaz='', adimBas=0, adimSonAck=0, adimIlkSeq=0, adimDurSeq=0, adimDurAck=0;
let sonDurum=null, sonDurumZamani=0, adimTimeoutSayisi=0;
function adimKosul(){return yetki&&ws&&ws.readyState===WebSocket.OPEN&&!document.hidden&&
 !autoRequested&&autoMode==='MANUAL'&&!benchRunning&&Number(el('gecikme').value)===0&&Number(el('kayip').value)===0;}
function adimIptal(metin){dur();el('adimDurum').textContent=metin+' · Yeniden basmak gerekir.';}
function adimBaslat(olayZamani){
 if(!adimKosul()||!sonDurum||performance.now()-sonDurumZamani>500||sonDurum.engel||sonDurum.mekanik_mod){
   adimIptal('Kısa adım başlatılmadı: yol, bağlantı veya test modu');return;
 }
 adimAktif=true;adimFaz='F';adimBas=adimSonAck=performance.now();adimTimeoutSayisi=sonDurum.zaman_asimi;
 adimIlkSeq=gonder('F',true,olayZamani);if(adimIlkSeq===undefined){adimIptal('Komut gönderilemedi');return;}
 el('adimDurum').textContent='Kısa adım: ileri';
 interval=setInterval(adimTick,100);
}
function adimTick(){
 const now=performance.now();
 if(!adimAktif)return;
 if(held!=='F'||!adimKosul()||!sonDurum||now-sonDurumZamani>500||sonDurum.engel||sonDurum.mekanik_mod||sonDurum.zaman_asimi!==adimTimeoutSayisi){adimIptal('Kısa adım güvenli duruş');return;}
 if(adimFaz==='F'){
   if(now-adimSonAck>ADIM_ACK_LIMIT_MS){adimIptal('İleri onayı alınamadı');return;}
   if(now-adimBas>=ADIM_ILERI_MS){
     hareketNesli++;adimFaz='S';adimBas=now;adimDurAck=0;
     adimDurSeq=gonder('S',true);if(adimDurSeq===undefined){adimIptal('Dur komutu gönderilemedi');return;}
     el('adimDurum').textContent='Kısa adım: duruş';
   }else gonder('F',true);
 }else if(adimFaz==='S'){
   if(!adimDurAck&&now-adimBas>ADIM_ACK_LIMIT_MS){adimIptal('Dur onayı alınamadı');return;}
   if(adimDurAck&&now-adimDurAck>=ADIM_DUR_MS){
     adimFaz='F';adimBas=adimSonAck=now;
     adimIlkSeq=gonder('F',true);if(adimIlkSeq===undefined){adimIptal('Komut gönderilemedi');return;}
     el('adimDurum').textContent='Kısa adım: ileri';
   }
 }
}
function adimOnay(v){
 if(!adimAktif)return;
 const s=Number(v[1]);
 if(v[2]==='F'&&s>=adimIlkSeq){
   if(v[3]!=='F'){adimIptal('İleri komutu engellendi');return;}
   if(adimFaz==='F')adimSonAck=performance.now();
 }
 if(adimFaz==='S'&&s===adimDurSeq){
   if(v[3]!=='S'){adimIptal('Duruş doğrulanamadı');return;}
   adimDurAck=performance.now();
 }
}
let ayarHazir=false, pwmBekliyor=false, buzzerBekliyor=false, buzzerAktif=false, gercekHareket='?';
let aktifSol=110, aktifSag=160, aktifGeriSol=160, aktifGeriSag=130;
function ayarUI(){
 const connected=yetki&&ayarHazir&&ws&&ws.readyState===WebSocket.OPEN;
 const uygun=connected&&!pwmBekliyor&&!benchRunning&&!autoRequested&&autoMode==='MANUAL'&&held==='S'&&gercekHareket==='S';
 ['solPwm','sagPwm','geriSolPwm','geriSagPwm','pwmApply','pwmReset'].forEach(id=>el(id).disabled=!uygun);
 el('buzzerToggle').disabled=!connected||buzzerBekliyor||benchRunning;
 el('kisaIleri').disabled=!uygun||!adimKosul()||!!(sonDurum&&sonDurum.mekanik_mod);
 el('buzzerToggle').textContent=buzzerAktif?'🔊 Buzzer açık':'🔇 Buzzer kapalı';
 el('buzzerToggle').setAttribute('aria-pressed',String(buzzerAktif));
}
function pwmGonder(vars=false){
 ayarUI();if(el('pwmApply').disabled)return;
 const degerler=vars?[110,160,160,130]:['solPwm','sagPwm','geriSolPwm','geriSagPwm'].map(id=>el(id).valueAsNumber);
 if(!degerler.every(v=>Number.isInteger(v)&&v>=30&&v<=255)){
   el('ayarDurum').textContent='PWM değerleri 30–255 arasında tam sayı olmalı.';return;
 }
 pwmBekliyor=true;ayarUI();el('ayarDurum').textContent='Ayar onayı bekleniyor...';
 ws.send('K|'+degerler.join('|'));
}
function ayarYaniti(v){
 if(v.length!==7||!['STATE','OK','REJECT'].includes(v[1]))return;
 aktifSol=Number(v[2]);aktifSag=Number(v[3]);aktifGeriSol=Number(v[4]);aktifGeriSag=Number(v[5]);buzzerAktif=v[6]==='1';
 ayarHazir=true;pwmBekliyor=false;
 el('solPwm').value=aktifSol;el('sagPwm').value=aktifSag;el('geriSolPwm').value=aktifGeriSol;el('geriSagPwm').value=aktifGeriSag;
 el('ayarDurum').textContent=(v[1]==='REJECT'?'Ayar reddedildi; robotu durdurup tekrar deneyin. ':v[1]==='OK'?'Ayar kalıcı olarak kaydedildi. ':'')+'Aktif PWM: İleri '+aktifSol+' / '+aktifSag+' · Geri '+aktifGeriSol+' / '+aktifGeriSag;
 ayarUI();
}
function buzzerDegistir(){
 ayarUI();if(el('buzzerToggle').disabled)return;
 buzzerBekliyor=true;ayarUI();ws.send('B|'+(buzzerAktif?'0':'1'));
}
function autoUI(){
  el('autoToggle').disabled=!yetki||benchRunning;
  el('autoToggle').textContent=autoRequested?'Otonom durdur':'Otonom başlat';
  el('autoState').textContent=autoMode==='WEB'?'Otonom mod':autoMode==='LOCAL'?'Yerel otonom':autoRequested?'Otonom bekleniyor':'Manuel mod';
  ayarUI();
}
function autoToggle(){
  if(!yetki||!ws||ws.readyState!==WebSocket.OPEN||benchRunning)return;
  if(autoRequested||autoMode==='WEB'){dur();return;}
  hareketNesli++;if(interval!==null){clearInterval(interval);interval=null;}
  basiliTuslar.clear();held='S';autoRequested=true;ws.send('O|1');autoUI();benchReady();
}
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
 el('benchStart').disabled=benchRunning||autoRequested||autoMode!=='MANUAL'||!connected||!syncSamples.length||!safe||document.hidden||!normal;
 autoUI();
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
 if(benchRunning||autoRequested||autoMode!=='MANUAL'||!yetki||!ws||ws.readyState!==WebSocket.OPEN||document.hidden)return;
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
  browser_event_to_send_ms:'',network_rtt_remainder_ms:'',gpio_write_ms:'',esp_process_us:'',measurement_mode:'MOTOR_GERCEK',pwm_applied:'',client_sent_at:'',client_ack_at:''};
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
function dur(){adimAktif=false;adimFaz='';el('adimDurum').textContent=el('kisaIleri').checked?'Hazır · 800 ms ileri / en az 400 ms duruş.':'Kapalı · 800 ms ileri / en az 400 ms duruş.';benchCancel();hareketNesli++;if(interval!==null){clearInterval(interval);interval=null}held='S';if(autoRequested||autoMode==='WEB'){autoRequested=false;if(yetki&&ws&&ws.readyState===WebSocket.OPEN)ws.send('O|0');}autoUI();gonder('S',true)}
function basla(yon,olayZamani=null){
 if(yon==='S'){dur();return;}
 adimAktif=false;adimFaz='';
 el('adimDurum').textContent=el('kisaIleri').checked?'Hazır · 800 ms ileri / en az 400 ms duruş.':'Kapalı · 800 ms ileri / en az 400 ms duruş.';
 benchCancel();hareketNesli++;
 if(interval!==null){clearInterval(interval);interval=null;}
 if(autoRequested||autoMode==='WEB'){autoRequested=false;if(yetki&&ws&&ws.readyState===WebSocket.OPEN)ws.send('O|0');}
 held=yon;autoUI();
 if(yon==='F'&&el('kisaIleri').checked){adimBaslat(olayZamani);return;}
 gonder(yon,false,olayZamani);
 interval=setInterval(()=>{if(held!=='S')gonder(held)},100);
}
function baglan(){
 syncSamples.length=0;syncPending.clear();sonDurum=null;sonDurumZamani=0;el('kisaIleri').checked=false;ayarHazir=false;pwmBekliyor=false;buzzerBekliyor=false;gercekHareket='?';
 const sock=new WebSocket('ws://'+location.hostname+':81/');ws=sock;activeSocket=sock;yetki=false;el('baglanti').textContent='Bağlanıyor';benchReady();
 sock.onmessage=ev=>{if(sock!==activeSocket)return;const m=String(ev.data);if(m==='READY'){basiliTuslar.clear();yetki=true;el('baglanti').textContent='BAĞLANDI';el('baglanti').className='kpi good';gonder('S',true);benchReady();saatYankisi();return;}
 if(m==='BUSY'){yetki=false;el('baglanti').textContent='MEŞGUL';benchReady();return;}
 const v=m.split('|');if(v[0]==='K'){ayarYaniti(v);return;}if(v[0]==='B'){buzzerAktif=v[1]==='1';buzzerBekliyor=false;ayarUI();return;}if(v[0]==='MODE'){autoMode=v[1];autoRequested=autoMode==='WEB';autoUI();benchReady();return;}if(v[0]==='T'){saatYaniti(v);return;}if(v[0]==='A'){
 const p=bekleyen.get(Number(v[1]));if(!p)return;bekleyen.delete(Number(v[1]));
 adimOnay(v);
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
 // PWM degerleri ESP32 onayindan alinir (V9.9.5: fiziksel sol|sag; eski surum A|B).
 if(v.length>=12)p.rec.pwm_applied=v[10]+'|'+v[11];
 else if(v[3]==='S')p.rec.pwm_applied='0|0';
 p.rec.esp_receive_ms=v[4];p.rec.esp_ack_ms=v[5];kaydet(p.rec);
 el('rtt').textContent=rtt.toFixed(1)+' ms';el('islem').textContent='ESP32 işleme: '+proc.toFixed(3)+' ms';el('hareket').textContent=etiket(v[3]);return;}
 if(v[0]==='D')try{let d=JSON.parse(m.slice(2));el('mesafe').textContent=d.mesafe===null?(!d.engel?'400+ cm':'Ölçülemedi'):d.mesafe.toFixed(1)+' cm';
 sonDurum=d;sonDurumZamani=performance.now();
 if(adimAktif&&(d.engel||d.mekanik_mod||d.zaman_asimi!==adimTimeoutSayisi||d.mode!=='MANUAL'))adimIptal('Kısa adım güvenli duruş');
 gercekHareket=d.hareket;ayarUI();
 if(d.mode&&d.mode!==autoMode){autoMode=d.mode;autoUI();benchReady();}
  el('engel').textContent=d.mesafe===null?(d.otonom_echo_izin?'ECHO YOK - KONTROLLÜ İLERLEME':!d.engel?'YOL AÇIK (MENZİL DIŞI)':d.sensor_durumu==='MENZIL_DISI'?'MENZİL DIŞI - DUR':d.sensor_durumu==='ECHO_HATASI'?'ECHO HATASI - DUR':'ECHO YOK - İLERİ ENGELLİ'):d.engel?'ENGEL VAR':'YOL AÇIK';el('engel').className=d.engel?'bad':'good';
 el('led').textContent='LED: '+(d.yesil_led?(d.led?'YEŞİL + KIRMIZI':'YEŞİL'):d.led?'KIRMIZI':'KAPALI')+(d.mekanik_mod?' (TEST)':'');el('hareket').textContent=etiket(d.hareket);el('neden').textContent='Son durma nedeni: '+d.durma_nedeni;el('gunlukDurum').textContent='ESP32 flash günlük: '+(d.journal_ready?'AKTİF':'KAPALI')+', yazılan '+d.journal_written+', kayıp '+d.journal_lost+'; indirme: /gunluk.csv';}catch(e){};
 };
 sock.onclose=()=>{if(sock!==activeSocket)return;yetki=false;autoRequested=false;autoMode='MANUAL';dur();for(const [,p] of bekleyen){p.rec.status='CONNECTION_LOST';kaydet(p.rec)}bekleyen.clear();el('baglanti').textContent='BAĞLANTI KESİLDİ';el('baglanti').className='kpi bad';el('hareket').textContent='BİLİNMİYOR';el('mesafe').textContent='--';el('rtt').textContent='-- ms';benchReady();setTimeout(()=>{if(sock===activeSocket)baglan()},1500)};
 sock.onerror=()=>{el('baglanti').textContent='BAĞLANTI HATASI'};
}
// iOS/Android: hareket kontrolu kartinin tamaminda ve butonlarda uzun basma menusu acilmasin.
document.querySelectorAll('.controls,button.action').forEach(b=>{
 ['contextmenu','selectstart','dragstart'].forEach(type=>{
   b.addEventListener(type,e=>{e.preventDefault();});
 });
});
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
 if(yetki && ws && ws.readyState===WebSocket.OPEN && !document.hidden)ws.send('H|'+(autoRequested?'A':adimAktif&&adimFaz==='S'?'S':held));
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
el('autoToggle').onclick=autoToggle;
el('pwmApply').onclick=()=>pwmGonder();
el('pwmReset').onclick=()=>pwmGonder(true);
el('buzzerToggle').onclick=buzzerDegistir;
el('kisaIleri').onchange=()=>{dur();basiliTuslar.clear();};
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
</script><script>
(()=>{
  'use strict';
  const byId=id=>document.getElementById(id);
  const dist=byId('mesafe'), motion=byId('hareket'), rtt=byId('rtt');
  const meter=byId('visualDistance'), arc=byId('visualDistanceArc');
  const compass=byId('visualMotion'), arrow=byId('visualArrow'), stop=byId('visualStop');
  const line=byId('visualRttLine');
  const samples=[];
  function drawDistance(){
    const raw=dist.textContent.trim(), n=parseFloat(raw);
    const valid=raw.endsWith('cm')&&Number.isFinite(n)&&n>=0;
    // Display-only proximity scale: full at zero, empty at 100 cm.
    const ratio=valid?1-Math.min(n,100)/100:0;
    arc.setAttribute('stroke-dashoffset',String(263.894*(1-ratio)));
    meter.dataset.state=!valid?'unknown':n<=20?'near':'clear';
  }
  function drawMotion(){
    const value=motion.textContent.trim();
    const angles={'İLERİ':0,'SAĞ':90,'GERİ':180,'SOL':270};
    const moving=Object.prototype.hasOwnProperty.call(angles,value);
    compass.dataset.state=moving?'moving':(value==='DUR'||value==='S'?'stopped':'unknown');
    arrow.setAttribute('visibility',moving?'visible':'hidden');
    stop.setAttribute('visibility',value==='DUR'||value==='S'?'visible':'hidden');
    if(moving)arrow.setAttribute('transform','rotate('+angles[value]+' 60 60)');
  }
  function drawRtt(){
    const raw=rtt.textContent.trim(), n=parseFloat(raw);
    if(!raw.endsWith('ms')||!Number.isFinite(n)||n<0){samples.length=0;line.setAttribute('points','');return;}
    samples.push(n);if(samples.length>20)samples.shift();
    const max=Math.max(1,...samples);
    line.setAttribute('points',samples.map((v,i)=>((i+20-samples.length)*300/19).toFixed(1)+','+(28-25*v/max).toFixed(1)).join(' '));
  }
  function watch(node,fn){new MutationObserver(fn).observe(node,{childList:true,characterData:true,subtree:true});}
  watch(dist,drawDistance);watch(motion,drawMotion);watch(rtt,drawRtt);
  drawDistance();drawMotion();drawRtt();
})();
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
  pinMode(BUZZER, OUTPUT);
  digitalWrite(BUZZER, LOW);
  pinMode(BOOT_TUSU, INPUT_PULLUP);
  digitalWrite(TRIG, LOW);
  digitalWrite(YESIL_LED, LOW); digitalWrite(KIRMIZI_LED, LOW);
  kalibrasyonYukle();
  durdur("BASLANGIC");
  sensorOku();
  bootId = esp_random();
  journalReady = LittleFS.begin(true);
  if(journalReady) {
    if(!LittleFS.exists(JOURNAL_FILE)) {
      File f=LittleFS.open(JOURNAL_FILE,"w");
      if(f){f.print(JOURNAL_HEADER);f.close();}
      else journalReady=false;
    }
  }
  Serial.println(journalReady ? "Flash gunluk acildi" : "UYARI: LittleFS kullanilamiyor; gunluk yok");
  // Modem gerekmez: ESP32 kendi sifreli agini kurar; IP sabittir.
  WiFi.mode(WIFI_AP);
  IPAddress apIP(192,168,4,1), apMask(255,255,255,0);
  apReady = WiFi.softAPConfig(apIP, apIP, apMask) && WiFi.softAP(AP_ADI, AP_SIFRE);
  if (apReady) {
    Serial.print("ROB-17 Wi-Fi hazir. IP: "); Serial.println(WiFi.softAPIP());
  } else Serial.println("UYARI: AP baslatilamadi; web kontrol yok.");
  http.on("/", HTTP_GET, [](){http.sendHeader("Cache-Control", "no-store");http.send_P(200, "text/html; charset=utf-8", SAYFA);});
  http.on("/durum", HTTP_GET, [](){http.send(200, "application/json", durumJson());});
  http.on("/gunluk.csv", HTTP_GET, [](){
    // Guvenlik: yerel ag erisimi olan herkes indirebilir; hotspot'u gizli tutun.
    journalFlush();
    auto fileNonEmpty = [](const char* path) {
      if (!LittleFS.exists(path)) return false;
      File f = LittleFS.open(path, "r");
      if (!f) return false;
      bool ok = f.size() > 0;
      f.close();
      return ok;
    };
    bool hasBackup = journalReady && fileNonEmpty(JOURNAL_BACKUP_FILE);
    bool hasCurrent = journalReady && fileNonEmpty(JOURNAL_FILE);
    if (!hasBackup && !hasCurrent) {
      http.send(503, "text/plain; charset=utf-8", "Kalici gunluk kullanilamiyor");
      return;
    }
    http.sendHeader("Content-Disposition", "attachment; filename=esp32_komut_gunlugu.csv");
    http.setContentLength(CONTENT_LENGTH_UNKNOWN);
    http.send(200, "text/csv; charset=utf-8", "");
    auto streamPart = [](const char* path, bool skipHeader) {
      File f = LittleFS.open(path, "r");
      if (!f) return;
      if (skipHeader) f.readStringUntil('\n');
      uint8_t buf[512];
      while (f.available()) {
        size_t n = f.read(buf, sizeof(buf));
        if (n > 0) http.sendContent((const char*)buf, n);
      }
      f.close();
    };
    if (hasBackup) streamPart(JOURNAL_BACKUP_FILE, false);
    if (hasCurrent) streamPart(JOURNAL_FILE, hasBackup);
    http.sendContent("");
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
    autoStop("BAGIMSIZ_480MS_ZAMAN_ASIMI");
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
    if (seriKomut == 'D') {
      // Teshis: motor calistirmaz, sadece son sensor verisini bildirir.
      portENTER_CRITICAL(&safetyMux);
      bool testModu = mekanikOlcumModu;
      bool yesilKomut = testModu ? motorEnabled : !engel;
      portEXIT_CRITICAL(&safetyMux);
      Serial.printf("SENSOR: %s | ECHO=%lu us | mesafe=%.1f cm | yesil komut=%s | mekanik mod=%s\n",
                    sensorDurumu, sonEchoUs, mesafeCm, yesilKomut ? "ACIK" : "KAPALI", testModu ? "ACIK" : "KAPALI");
    } else if (seriKomut == 'M') {
      bool degisti = false, mod = false;
      portENTER_CRITICAL(&safetyMux);
      if (autoMode == AUTO_OFF && !motorEnabled && !frenAktif && hareket == 'S' && !freezeArmed && !freezeTest) {
        mekanikOlcumModu = !mekanikOlcumModu;
        mod = mekanikOlcumModu;
        digitalWrite(YESIL_LED, mod ? LOW : (!engel ? HIGH : LOW));
        degisti = true;
      }
      portEXIT_CRITICAL(&safetyMux);
      if (degisti) Serial.println(mod ? "MEKANIK_OLCUM: ACIK - yesil LED STBY isareti" : "MEKANIK_OLCUM: KAPALI - normal LED");
      else Serial.println("MEKANIK_OLCUM: once robotu durdurun.");
    } else if (seriKomut == 'X' && autoMode == AUTO_OFF) {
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
    autoStop("500MS_KOMUT_ZAMAN_ASIMI");
    durdur("500MS_KOMUT_ZAMAN_ASIMI");
  }
  // AP modunda WL_CONNECTED kullanilmaz; web hareketi istemci/heartbeat ile korunur.
  if (surucuIstemci >= 0 && (!apReady || WiFi.softAPgetStationNum() == 0)) {
    autoStop("WIFI_KOPTU");
    if (hareket != 'S') durdur("WIFI_KOPTU");
  }
  bootTick();
  autoTick();
  if (journalCount > 0 && ((hareket == 'S' && simdi - lastJournalFlush >= JOURNAL_FLUSH_MS) || journalCount >= JOURNAL_QUEUE_LIMIT - 2)) {
    lastJournalFlush = simdi;
    journalFlush();
  }
  if(simdi-sonYayin>=YAYIN_MS) {
    sonYayin=simdi;
    String veri="D|"+durumJson();
    socketServer.broadcastTXT(veri);
  }
}