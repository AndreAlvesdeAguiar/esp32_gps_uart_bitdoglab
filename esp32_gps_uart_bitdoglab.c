// ==========================================================
// ESP32 + A7670SA — GPS automático (baud autoscan + FIX)
// UART2: ESP32 <-> A7670SA
// UART1: ESP32 -> BitDogLab (linha LAT/LON/SAT/ALT)
// Ligações modem:
//   ESP32 5V  -> VCC (EVB do A7670SA)  *ou* fonte 4.0–4.3 V estável
//   ESP32 GND -> GND
//   ESP32 GPIO17 (TX2) -> RXD do A7670SA
//   ESP32 GPIO16 (RX2) <- TXD do A7670SA
// Ligações BitDogLab:
//   ESP32 GPIO4  (TX1) -> BitDogLab GPIO1 (RX0)
//   ESP32 GPIO5  (RX1) <- BitDogLab GPIO0 (TX0) [opcional]
//   GND em comum
// Monitor Serial: 115200, Both NL & CR
// ==========================================================

#include <Arduino.h>

// --- UARTs ---
HardwareSerial Modem(2);        // UART2 do ESP32 (A7670SA)
static const int PIN_RX2 = 16;  // RX2
static const int PIN_TX2 = 17;  // TX2

HardwareSerial Out(1);          // UART1 do ESP32 (saida p/ BitDogLab)
static const int PIN_RX1 = 5;   // RX1 (opcional)
static const int PIN_TX1 = 4;   // TX1 (obrigatório para BitDog receber)

// Conjunto de bauds para tentativa automática
static const uint32_t kScanBauds[] = {115200, 460800, 230400, 57600, 38400, 9600, 921600};
static uint32_t currentBaud = 115200;

// ---------- Utilidades de UART ----------
void setModemBaud(uint32_t b) {
  currentBaud = b;
  Modem.begin(currentBaud, SERIAL_8N1, PIN_RX2, PIN_TX2);
  delay(120);
  Serial.print(F("[ESP] Serial2 baud -> "));
  Serial.println(currentBaud);
}

bool waitFor(const char* token, uint32_t timeoutMs, String* dump = nullptr) {
  uint32_t t0 = millis();
  String buf;
  while (millis() - t0 < timeoutMs) {
    while (Modem.available()) {
      char c = Modem.read();
      buf += c;
      if (dump) *dump += c;
      if (c == '\n') {
        String ln = buf;
        ln.trim();
        if (ln.length()) Serial.println(ln);
        buf = "";
      }
      if (strstr((dump ? dump->c_str() : buf.c_str()), token)) return true;
    }
    delay(5);
  }
  return false;
}

bool sendAT(const char* cmd, uint32_t timeoutMs = 1200, bool echo = true) {
  if (echo) { Serial.print(F(">> ")); Serial.println(cmd); }
  while (Modem.available()) Modem.read(); // flush
  Modem.print(cmd); Modem.print("\r\n");
  String dump;
  bool ok = waitFor("OK", timeoutMs, &dump);
  if (!ok && dump.indexOf("OK")    >= 0) ok = true;
  if (!ok && dump.indexOf("READY") >= 0) ok = true;
  if (!ok && dump.indexOf("ERROR") >= 0) return false;
  return ok;
}

bool detectAT(uint32_t tries = 3) {
  for (uint32_t i = 0; i < tries; i++) if (sendAT("AT", 500)) return true;
  return false;
}

bool autoScanBaud() {
  Serial.println(F("[ESP] Iniciando detecção de baud..."));
  for (uint32_t b : kScanBauds) {
    setModemBaud(b);
    if (detectAT()) return true;
  }
  return false;
}

// ---------- GNSS helpers ----------
bool enableGNSS() {
  if (sendAT("AT+CGNSSPWR=1", 1500) || sendAT("AT+CGNSPWR=1", 1500) || sendAT("AT+CGPS=1", 1500)) {
    // Ex: sendAT("AT+CGNSSMODE=3", 1500); // se suportar
    return true;
  }
  return false;
}

bool setFixedBaud115200() {
  if (!sendAT("AT+IPR=115200", 1200)) return false;
  setModemBaud(115200);
  sendAT("ATE1", 800);
  return detectAT();
}

// Parse simplificado do +CGNSSINFO
bool parseCGNSSINFO(const String& line, bool& hasFix, double& lat, double& lon, int& sats, String& utc, String& date, double& alt) {
  hasFix = false; lat = lon = NAN; sats = 0; alt = NAN; utc = ""; date = "";
  if (!line.startsWith("+CGNSSINFO:")) return false;
  String s = line; s.replace("+CGNSSINFO:", ""); s.trim();

  int field = 0, start = 0;
  auto next = [&](String& out)->bool{
    int comma = s.indexOf(',', start);
    if (comma < 0) { out = s.substring(start); start = s.length(); return true; }
    out = s.substring(start, comma); start = comma + 1; return true;
  };
  String tok;
  while (start <= (int)s.length()) {
    next(tok);
    switch (field) {
      case 2: if (tok.length()) sats = tok.toInt(); break;
      case 3: if (tok.length()) { int fx = tok.toInt(); hasFix = (fx >= 1); } break;
      case 5: if (tok.length()) lat = tok.toDouble(); break;
      case 6: if (tok == "S") lat = -lat; break;
      case 7: if (tok.length()) lon = tok.toDouble(); break;
      case 8: if (tok == "W") lon = -lon; break;
      case 9: date = tok; break;
      case 10: utc = tok; break;
      case 11: if (tok.length()) alt = tok.toDouble(); break;
    }
    field++;
    if (start >= (int)s.length()) break;
  }
  return true;
}

bool readLineFromModem(String& out, uint32_t timeoutMs = 1500) {
  out = "";
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (Modem.available()) {
      char c = Modem.read();
      if (c == '\n') { out.trim(); if (out.length()) return true; out = ""; }
      else if (c != '\r') out += c;
    } else {
      delay(5);
    }
  }
  return out.length() > 0;
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n=== ESP32 + A7670SA — GPS automático ==="));
  Serial.println(F("Dica: se não responder, verifique TX/RX invertidos, GND comum e PWRKEY."));

  // UARTs
  setModemBaud(currentBaud);                     // UART2 (modem)
  Out.begin(115200, SERIAL_8N1, PIN_RX1, PIN_TX1); // UART1 (BitDogLab)

  // 1) Detectar baud do modem
  if (!detectAT()) {
    if (!autoScanBaud()) {
      Serial.println(F("❌ Não encontrei baud. Cheque ligações e alimente a placa do modem."));
      while (true) delay(1000);
    }
  }
  Serial.println(F("✅ Modem responde AT."));

  // 2) Fixar 115200 (opcional)
  if (currentBaud != 115200) {
    Serial.println(F("Ajustando modem para 115200..."));
    if (!setFixedBaud115200()) Serial.println(F("⚠️ Não consegui fixar 115200 (seguindo mesmo assim)."));
    else                       Serial.println(F("✅ Baud fixado em 115200."));
  }

  // 3) Ligar GNSS
  Serial.println(F("Ligando GNSS..."));
  if (!enableGNSS()) {
    Serial.println(F("❌ Falha ao ligar GNSS (CGNSSPWR/CGNSPWR/CGPS). Verifique antena/alimentação."));
  } else {
    Serial.println(F("🛰️ GNSS ligado. Aguardando primeira posição (2–5 min céu aberto)."));
  }
}

// ---------- Loop ----------
void loop() {
  // Faz polling por posição
  Modem.print("AT+CGNSSINFO\r\n");

  String ln;
  bool gotLine = readLineFromModem(ln, 1200);
  if (!gotLine) { Serial.print('.'); delay(800); return; }

  if (!ln.startsWith("+CGNSSINFO:")) {
    if (ln.length()) Serial.println(ln);
    delay(500);
    return;
  }

  bool hasFix; double lat, lon, alt;
  int sats; String utc, date;
  if (parseCGNSSINFO(ln, hasFix, lat, lon, sats, utc, date, alt)) {
    if (!hasFix || isnan(lat) || isnan(lon)) {
      // Sem fix: informe satélites à BitDogLab também
      Out.printf("SAT=%d\n", sats);  // <- BitDogLab verá “sem fix (Sat: N)”
      Serial.print(F("Sem FIX (sats=")); Serial.print(sats); Serial.println(F(") ..."));
    } else {
      // Envie a linha no formato que a BitDogLab espera:
      // LAT=<float>,LON=<float>,SAT=<int>,ALT=<float>\n
      Out.printf("LAT=%.7f,LON=%.7f,SAT=%d,ALT=%.1f\n",
                 lat, lon, sats, isnan(alt) ? 0.0 : alt);

      // Logs locais no USB
      Serial.println(F("================================"));
      Serial.println(F("📡 FIX OBTIDO!"));
      Serial.print(F("Satélites: ")); Serial.println(sats);
      Serial.print(F("Latitude : "));  Serial.println(lat, 7);
      Serial.print(F("Longitude: "));  Serial.println(lon, 7);
      if (!isnan(alt)) { Serial.print(F("Altitude : ")); Serial.print(alt, 1); Serial.println(F(" m")); }
      if (utc.length())  { Serial.print(F("UTC     : ")); Serial.println(utc); }
      if (date.length()) { Serial.print(F("Data    : ")); Serial.println(date); }
      Serial.print(F("Maps URL: https://maps.google.com/?q=")); Serial.print(lat, 7); Serial.print(','); Serial.println(lon, 7);
      Serial.println(F("================================"));
    }
  }

  delay(1000);
}
