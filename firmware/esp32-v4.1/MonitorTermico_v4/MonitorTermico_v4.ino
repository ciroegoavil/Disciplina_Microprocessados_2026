// =====================================================================
// Monitor Termico v4.1 -- ESP32 + Wi-Fi + Telegram
// v4.1: trocar de rede SEM regravar: comando "wifi" no Serial ou pagina de
//       configuracao que o ESP32 abre sozinho quando nao acha o Wi-Fi
// v4.0: Wi-Fi; guarda 1 h de amostras e entrega ao servidor do notebook
//       (GET /api/leituras); mensagem no Telegram ao entrar no nivel 4,
//       lembrete a cada 10 min e aviso quando sai; pagina de status em /
// (historico abaixo)
// v3.1: o LCD se recupera sozinho de erros no I2C (reinicia e redesenha)
// v3.2: buzzers acionados por onda quadrada (funciona com buzzer passivo);
//       botao cala TUDO por 15 s; diagnostico do botao no Serial
// v3.3: silencio do botao nao e interrompido por mudanca de nivel;
//       LED pisca no nivel 3, fixo no 4, apagado durante o silencio
// ---------------------------------------------------------------------
// Placa : ESP32 DevKit (30 pinos)  ->  Arduino IDE: "ESP32 Dev Module"
// Sensor: TMP006 (infravermelho, I2C, 0x40..0x47)  barramento 0 (3,3 V)
// LCD   : 16x2 com modulo I2C PCF8574 (0x27/0x3F)   barramento 1 (5 V)
// Saidas: 3 buzzers (via BC337 da placa dos buzzers) e 1 LED na tampa
// Botao : silencia o alarme (interrupcao externa, borda de descida)
//
// NAO PRECISA DE NENHUMA BIBLIOTECA EXTERNA: o TMP006 e o LCD sao
// lidos/escritos direto pelos registradores, aqui mesmo no sketch.
//
// NIVEIS (limites ajustaveis logo abaixo)
//   1  abaixo do recomendado    T < 18 C        2 bipes curtos a cada 5 s
//   2  temperatura estavel      18 a 30 C       silencio
//   3  acima do recomendado     30 a 35 C       1 bipe (0,5 s) a cada 5 s
//   4  muito acima              T > 35 C        os 3 buzzers continuos
//   0  falha no sensor                          1 bipe curto a cada 5 s
//
// BOTAO (interrupcao): cala completamente os buzzers por SILENCIO_MS
//   (15 s), qualquer que seja o nivel, mesmo que a temperatura mude
//   nesse meio-tempo. Apertar de novo recomeca os 15 s. Depois disso,
//   se a temperatura continuar fora do normal, o alarme volta sozinho.
// LED: pisca nos niveis 0, 1 e 3; aceso fixo no nivel 4; apagado no
//   nivel 2 e durante o silencio do botao.
//
// SERIAL (115200, "Nova linha"), para testar sem esquentar nada:
//   sim 31.5  -> simula 31,5 C        real -> volta para o sensor
//   ip        -> mostra o endereco IP  tg   -> mensagem de teste no Telegram
//   wifi NOME|SENHA -> grava outra rede e reinicia   wifi -> mostra a rede
//   wifi apagar -> volta para a rede do segredos.h   portal -> abre a configuracao
//
// TROCAR DE REDE PELO CELULAR: se o ESP32 ficar 60 s sem conseguir entrar no
//   Wi-Fi, ele cria a rede "MonitorTermico" (senha monitor123). Conecte o
//   celular nela, abra http://192.168.4.1, escolha a rede nova e salve.
//
// REDE: preencha o segredos.h (mesma pasta). O ESP32 nao precisa saber o
//   IP do notebook: e o servidor do notebook que busca as leituras no
//   ESP32. O IP do ESP32 aparece no LCD e no Serial depois de conectar.
// =====================================================================

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "segredos.h"
#if defined(__has_include)
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

// ============================ AJUSTES ================================
const float LIM_BAIXO      = 18.0f;  // abaixo disto: nivel 1
const float LIM_ALTO       = 30.0f;  // acima disto : nivel 3
const float LIM_MUITO_ALTO = 35.0f;  // acima disto : nivel 4 (alarme maximo)
const float HISTERESE      = 0.5f;   // margem para "voltar ao normal"

const uint32_t SILENCIO_MS     = 15000; // botao: silencio total por 15 s
const uint32_t PERIODO_BIPE_MS = 5000;  // niveis 0, 1 e 3: um ciclo a cada 5 s
const uint32_t BIPE_LONGO_MS   = 500;   // nivel 3
const uint32_t BIPE_CURTO_MS   = 150;   // nivel 1 (dois destes)
const uint32_t BIPE_FALHA_MS   = 80;    // nivel 0

// TESTE: ligue UM buzzer direto entre 5 V e GND.
//   apita continuo -> ATIVO   -> BUZZER_PASSIVO 0 (nivel alto = volume maximo)
//   so da um estalo -> PASSIVO -> BUZZER_PASSIVO 1 (onda quadrada 50 % na
//                                 ressonancia; nivel 4 vira sirene)
// Sintoma de passivo com 0: bipes viram "estalos" e o nivel 4 fica mudo.
#define BUZZER_PASSIVO 1
const uint16_t FREQ_BUZZER = 2700;          // ressonancia tipica (Hz)
const uint16_t SIRENE_F1 = 2500, SIRENE_F2 = 3300, SIRENE_MS = 120;

#define BIPE_NA_PARTIDA 1        // 1 = bipe curto ao ligar (testa os buzzers)

// ---- rede ----
const uint32_t AMOSTRA_MS       = 5000;  // uma amostra guardada a cada 5 s
const uint32_t LEMBRETE_N4_MS   = 10UL * 60UL * 1000UL; // Telegram: lembrete no nivel 4
const uint32_t INTERVALO_N4_MS  = 60UL * 1000UL;  // minimo entre dois alertas de entrada no 4
#define AVISO_DE_PARTIDA 1        // 1 = manda "monitor online" no Telegram ao conectar
const char    *AP_NOME        = "MonitorTermico";   // rede de configuracao
const char    *AP_SENHA       = "monitor123";       // 8 caracteres ou mais
const uint32_t PORTAL_APOS_MS = 60000;              // sem Wi-Fi por 60 s: abre o portal
const uint32_t PORTAL_DURA_MS = 5UL * 60UL * 1000UL; // portal sem uso: tenta a rede de novo

const uint8_t  N_MEDIA      = 5;    // media movel (1 leitura por segundo)
const uint32_t LEITURA_MS   = 1000;
const uint32_t TROCA_MSG_MS = 1200; // alternancia das mensagens do LCD
const uint32_t LCD_I2C_HZ    = 50000; // I2C do LCD mais lento = mais tolerante a fios longos
const uint32_t LCD_RESYNC_MS = 30000; // re-sincroniza o LCD a cada 30 s (0 = nunca)

// ============================= PINOS =================================
const uint8_t PINO_TMP_SDA = 21, PINO_TMP_SCL = 22; // Wire  (TMP006, 3,3 V)
const uint8_t PINO_LCD_SDA = 19, PINO_LCD_SCL = 18; // Wire1 (LCD, 5 V)
const uint8_t PINO_BZ[3]   = {25, 26, 27};          // BZ1, BZ2, BZ3
const uint8_t PINO_BOTAO   = 32;                    // botao -> GND
const uint8_t PINO_LED     = 33;                    // LED + 330 ohm -> GND

// ============================= ESTADO ================================
const uint8_t NIVEL_INICIANDO = 255;
uint8_t  nivel = NIVEL_INICIANDO;
float    tMedia = NAN, tAmbiente = NAN, tUltima = NAN;
float    hist[N_MEDIA];
uint8_t  nHist = 0, iHist = 0, falhasSeguidas = 0;

bool     silenciado = false;
uint32_t tSilencio = 0, tInicioPadrao = 0;

bool     simAtivo = false;
float    simTemp = 25.0f;

volatile bool     botaoApertado = false;
volatile uint32_t tUltimoBotao  = 0;

// =====================================================================
//  TMP006 -- driver minimo (registradores do datasheet, SBOS518)
// =====================================================================
uint8_t tmpEnd = 0;   // 0 = nao encontrado

bool tmpLer16(uint8_t reg, uint16_t &v) {
  Wire.beginTransmission(tmpEnd);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)tmpEnd, (uint8_t)2) != 2) return false;
  uint8_t msb = Wire.read();
  uint8_t lsb = Wire.read();
  v = ((uint16_t)msb << 8) | lsb;
  return true;
}

bool tmpEscrever16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(tmpEnd);
  Wire.write(reg);
  Wire.write((uint8_t)(v >> 8));
  Wire.write((uint8_t)(v & 0xFF));
  return Wire.endTransmission() == 0;
}

bool tmpIniciar() {
  for (uint8_t a = 0x40; a <= 0x47; a++) {
    tmpEnd = a;
    uint16_t fab, dev;
    if (tmpLer16(0xFE, fab) && tmpLer16(0xFF, dev) && fab == 0x5449 && dev == 0x0067) {
      // 0x7400: modo continuo, 4 amostras por conversao (1 conversao/s)
      if (tmpEscrever16(0x02, 0x7400)) {
        Serial.printf("TMP006 encontrado em 0x%02X\n", a);
        return true;
      }
    }
  }
  tmpEnd = 0;
  return false;
}

// Temperatura do objeto pelo modelo do datasheet (S0 = 6,4e-14)
bool tmpLer(float &tObj, float &tDie) {
  if (tmpEnd == 0) return false;
  uint16_t rv, rt;
  if (!tmpLer16(0x00, rv) || !tmpLer16(0x01, rt)) return false;
  int16_t vRaw = (int16_t)rv;
  int16_t tRaw = (int16_t)rt / 4;                // 14 bits, 0,03125 C/LSB
  double Tdie  = tRaw * 0.03125 + 273.15;        // K
  double Vobj  = vRaw * 156.25e-9;               // V  (156,25 nV/LSB)
  double d     = Tdie - 298.15;
  double S     = 6.4e-14 * (1.0 + 1.75e-3 * d - 1.678e-5 * d * d);
  double Vos   = -2.94e-5 - 5.7e-7 * d + 4.63e-9 * d * d;
  double dv    = Vobj - Vos;
  double fV    = dv + 13.4 * dv * dv;
  double T4    = pow(Tdie, 4) + fV / S;
  if (T4 <= 0) return false;
  tObj = (float)(sqrt(sqrt(T4)) - 273.15);
  tDie = (float)(Tdie - 273.15);
  return (tObj > -40.0f && tObj < 125.0f);
}

// =====================================================================
//  LCD 16x2 via PCF8574 -- driver minimo em modo 4 bits
//  P0=RS  P1=RW  P2=EN  P3=luz de fundo  P4..P7=D4..D7
// =====================================================================
uint8_t lcdEnd = 0;
const uint8_t LCD_RS = 0x01, LCD_EN = 0x04, LCD_BL = 0x08;
char lcdCache[2][17];
bool lcdErro = false;        // algum byte do LCD foi recusado no I2C
uint32_t lcdErros = 0;       // contador (aparece no Serial)

void lcdNibble(uint8_t nib, uint8_t rs) {
  uint8_t d = (nib & 0xF0) | rs | LCD_BL;
  Wire1.beginTransmission(lcdEnd);
  Wire1.write(d);            // dados estaveis
  Wire1.write(d | LCD_EN);   // pulso em EN
  Wire1.write(d);            // EN desce: o LCD le o nibble
  if (Wire1.endTransmission() != 0) { lcdErro = true; lcdErros++; }
  delayMicroseconds(50);
}
void lcdCmd(uint8_t c) {
  lcdNibble(c, 0);
  lcdNibble((uint8_t)(c << 4), 0);
  if (c <= 0x03) delay(2);   // clear e home sao lentos
}
void lcdChar(uint8_t c) {
  lcdNibble(c, LCD_RS);
  lcdNibble((uint8_t)(c << 4), LCD_RS);
}

bool lcdProcurar() {
  const uint8_t cand[] = {0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                          0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E};
  for (uint8_t a : cand) {
    Wire1.beginTransmission(a);
    if (Wire1.endTransmission() == 0) { lcdEnd = a; return true; }
  }
  lcdEnd = 0;
  return false;
}

bool lcdIniciar() {
  if (!lcdProcurar()) return false;
  lcdErro = false;
  delay(50);
  lcdNibble(0x30, 0); delay(5);
  lcdNibble(0x30, 0); delay(1);
  lcdNibble(0x30, 0); delay(1);
  lcdNibble(0x20, 0);              // modo 4 bits
  lcdCmd(0x28);                    // 2 linhas, fonte 5x8
  lcdCmd(0x08);                    // display desligado
  lcdCmd(0x01);                    // limpa
  lcdCmd(0x06);                    // cursor avanca
  // caractere 1 da CGRAM = "A" com acento agudo
  const uint8_t aAgudo[8] = {0x02, 0x04, 0x0E, 0x11, 0x1F, 0x11, 0x11, 0x00};
  lcdCmd(0x40 | (1 << 3));
  for (uint8_t i = 0; i < 8; i++) lcdChar(aAgudo[i]);
  lcdCmd(0x0C);                    // display ligado, sem cursor
  memset(lcdCache, 0, sizeof(lcdCache));
  if (lcdErro) {
    Serial.printf("LCD em 0x%02X respondeu, mas houve erro no I2C durante o inicio\n", lcdEnd);
    lcdEnd = 0;
    return false;
  }
  static bool anunciado = false;
  if (!anunciado) { Serial.printf("LCD encontrado em 0x%02X\n", lcdEnd); anunciado = true; }
  return true;
}

// Escreve a linha inteira (completa com espacos) so se ela mudou
void lcdLinha(uint8_t lin, const char *txt) {
  if (lcdEnd == 0) return;
  char buf[17];
  uint8_t i = 0;
  for (; i < 16 && txt[i]; i++) buf[i] = txt[i];
  for (; i < 16; i++) buf[i] = ' ';
  buf[16] = 0;
  if (memcmp(buf, lcdCache[lin], 16) == 0) return;
  memcpy(lcdCache[lin], buf, 17);
  lcdCmd(0x80 | (lin ? 0x40 : 0x00));
  for (i = 0; i < 16; i++) lcdChar((uint8_t)buf[i]);
}

// =====================================================================
//  BUZZERS
// =====================================================================
void buzzersIniciar() {
  for (uint8_t i = 0; i < 3; i++) {
#if BUZZER_PASSIVO
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PINO_BZ[i], FREQ_BUZZER, 8);
    ledcWrite(PINO_BZ[i], 0);
#else
    ledcSetup(i, FREQ_BUZZER, 8);
    ledcAttachPin(PINO_BZ[i], i);
    ledcWrite(i, 0);
#endif
#else
    pinMode(PINO_BZ[i], OUTPUT);
    digitalWrite(PINO_BZ[i], LOW);
#endif
  }
}

void buzzers(bool liga, uint16_t freq) {
  static bool ligado = false;
  static uint16_t fAtual = 0;
  if (liga == ligado && (!liga || freq == fAtual)) return;   // nada mudou
  for (uint8_t i = 0; i < 3; i++) {
#if BUZZER_PASSIVO
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if (liga) { ledcChangeFrequency(PINO_BZ[i], freq, 8); ledcWrite(PINO_BZ[i], 128); }
    else      { ledcWrite(PINO_BZ[i], 0); }
#else
    if (liga) ledcWriteTone(i, freq);
    else      ledcWrite(i, 0);
#endif
#else
    (void)freq;
    digitalWrite(PINO_BZ[i], liga ? HIGH : LOW);
#endif
  }
  ligado = liga;
  fAtual = freq;
}

// Padrao de som de cada nivel; t = ms desde que o padrao comecou
bool padraoSom(uint8_t n, uint32_t t, uint16_t &freq) {
  freq = FREQ_BUZZER;
  uint32_t f = t % PERIODO_BIPE_MS;
  switch (n) {
    case 4:
#if BUZZER_PASSIVO
      freq = ((t / SIRENE_MS) % 2) ? SIRENE_F2 : SIRENE_F1;
#endif
      return true;                                           // continuo
    case 3: return f < BIPE_LONGO_MS;                        // 1 bipe
    case 1: return f < BIPE_CURTO_MS ||
                   (f >= 2 * BIPE_CURTO_MS && f < 3 * BIPE_CURTO_MS); // 2 bipes
    case 0: return f < BIPE_FALHA_MS;                        // bipe curto
    default: return false;                                   // 2 e iniciando
  }
}

// =====================================================================
//  NIVEIS
// =====================================================================
bool alarmeNoNivel(uint8_t n) { return n == 0 || n == 1 || n == 3 || n == 4; }


uint8_t nivelBruto(float t) {
  if (t < LIM_BAIXO)       return 1;
  if (t <= LIM_ALTO)       return 2;
  if (t <= LIM_MUITO_ALTO) return 3;
  return 4;
}

// Afastar-se do normal e imediato; voltar para o normal exige passar
// do limite com folga de HISTERESE (evita o alarme "piscar" no limite).
uint8_t nivelComHisterese(float t, uint8_t atual) {
  uint8_t n = nivelBruto(t);
  if (atual >= 3 && atual <= 4 && n < atual) n = nivelBruto(t + HISTERESE);
  else if (atual == 1 && n > 1)              n = nivelBruto(t - HISTERESE);
  return n;
}

const char *nomeNivel(uint8_t n) {
  switch (n) {
    case 0: return "FALHA NO SENSOR";
    case 1: return "ABAIXO DO RECOMENDADO";
    case 2: return "ESTAVEL";
    case 3: return "ACIMA DO RECOMENDADO";
    case 4: return "MUITO ACIMA DO RECOMENDADO";
    default: return "INICIANDO";
  }
}

// =====================================================================
//  REDE -- roda numa tarefa propria (nucleo 0) para nunca travar os
//  buzzers, o LCD e o botao enquanto espera o Wi-Fi ou o Telegram.
// =====================================================================
struct Amostra {
  uint32_t seq, ms;
  int16_t  obj10, med10, amb10;   // decimos de grau; INT16_MIN = sem valor
  uint8_t  nivel, sil;
};
const uint16_t BUF_N = 720;        // 720 x 5 s = 1 h guardada no ESP32
Amostra  amostras[BUF_N];
uint32_t seqProx = 1;
portMUX_TYPE muxAmostras = portMUX_INITIALIZER_UNLOCKED;
uint32_t bootId = 0;

struct MsgTg { char txt[320]; };
QueueHandle_t filaTg = nullptr;
WebServer web(80);
volatile bool wifiOk = false;
char ipTexto[16] = "";
volatile uint32_t tMostrarIP = 0;   // LCD mostra o IP por alguns segundos
char wifiSsid[33]  = WIFI_SSID;     // trocados pelo que estiver gravado na memoria
char wifiSenha[65] = WIFI_SENHA;
bool wifiDaMemoria = false;
volatile bool portalAtivo = false;
volatile bool reiniciarPedido = false;
volatile bool portalPedido = false;
String redesVistas;                 // <option> das redes encontradas (portal)

bool redeConfigurada() { return wifiSsid[0] && strcmp(wifiSsid, "NOME_DA_REDE") != 0; }

void carregarWifi() {
  Preferences pr;
  if (pr.begin("wifi", true)) {
    if (pr.isKey("ssid")) {
      pr.getString("ssid", wifiSsid, sizeof(wifiSsid));
      pr.getString("senha", wifiSenha, sizeof(wifiSenha));
      wifiDaMemoria = true;
    }
    pr.end();
  }
}

bool salvarWifi(const String &ssid, const String &senha) {
  if (ssid.length() < 1 || ssid.length() > 32 || senha.length() > 63) return false;
  if (senha.length() > 0 && senha.length() < 8) return false;   // WPA2 pede 8 ou mais
  Preferences pr;
  if (!pr.begin("wifi", false)) return false;
  pr.putString("ssid", ssid);
  pr.putString("senha", senha);
  pr.end();
  return true;
}

void apagarWifi() {
  Preferences pr;
  if (pr.begin("wifi", false)) { pr.clear(); pr.end(); }
}

int16_t paraDecimos(float t) { return isnan(t) ? INT16_MIN : (int16_t)lroundf(t * 10.0f); }

void guardarAmostra() {
  Amostra a;
  a.ms = millis();
  a.obj10 = paraDecimos(tUltima);
  a.med10 = paraDecimos(tMedia);
  a.amb10 = paraDecimos(tAmbiente);
  a.nivel = (nivel == NIVEL_INICIANDO) ? 9 : nivel;
  a.sil = silenciado ? 1 : 0;
  portENTER_CRITICAL(&muxAmostras);
  a.seq = seqProx++;
  amostras[a.seq % BUF_N] = a;
  portEXIT_CRITICAL(&muxAmostras);
}

void telegram(const char *fmt, ...) {
  if (!filaTg || strlen(TG_TOKEN) < 20 || strlen(TG_CHAT_ID) == 0) return;
  MsgTg m;
  va_list ap; va_start(ap, fmt);
  vsnprintf(m.txt, sizeof(m.txt), fmt, ap);
  va_end(ap);
  if (xQueueSend(filaTg, &m, 0) != pdTRUE) Serial.println("Telegram: fila cheia, mensagem descartada");
}

String jsonEsc(const char *s) {
  String o;
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += "\\n";
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}

bool enviarTelegram(const char *txt) {
  WiFiClientSecure cli;
  cli.setInsecure();                 // nao confere o certificado (simplifica)
  HTTPClient http;
  String url = String("https://api.telegram.org/bot") + TG_TOKEN + "/sendMessage";
  if (!http.begin(cli, url)) return false;
  http.setTimeout(8000);
  http.addHeader("Content-Type", "application/json");
  String corpo = String("{\"chat_id\":\"") + TG_CHAT_ID + "\",\"text\":\"" + jsonEsc(txt) + "\"}";
  int cod = http.POST(corpo);
  http.end();
  Serial.printf("Telegram: HTTP %d\n", cod);
  return cod == 200;
}

String fmtNum(int16_t v) {
  if (v == INT16_MIN) return "null";
  char b[12]; snprintf(b, sizeof(b), "%.1f", v / 10.0f); return String(b);
}

String cabecalhoJson() {
  char b[160];
  snprintf(b, sizeof(b), "{\"boot\":%lu,\"agora_ms\":%lu,\"ultimo\":%lu,\"rssi\":%d,",
           (unsigned long)bootId, (unsigned long)millis(), (unsigned long)(seqProx - 1), WiFi.RSSI());
  String j = b;
  j += "\"disp\":\"" + jsonEsc(DISPOSITIVO) + "\",\"alvo\":\"" + jsonEsc(ALVO) + "\",";
  j += "\"sensor\":\"TMP006 (infravermelho)\",";
  snprintf(b, sizeof(b), "\"limites\":[%.1f,%.1f,%.1f],\"nivel\":%u,\"silenciado\":%s,\"t_media\":%s",
           LIM_BAIXO, LIM_ALTO, LIM_MUITO_ALTO, (nivel == NIVEL_INICIANDO) ? 9 : nivel,
           silenciado ? "true" : "false", fmtNum(paraDecimos(tMedia)).c_str());
  j += b;
  return j;
}

// GET /api/leituras?desde=N  ->  ate 150 amostras com seq > N
void hLeituras() {
  uint32_t desde = web.hasArg("desde") ? strtoul(web.arg("desde").c_str(), nullptr, 10) : 0;
  static Amostra copia[150];
  uint16_t n = 0;
  uint32_t agora = millis();
  portENTER_CRITICAL(&muxAmostras);
  uint32_t ultimo = seqProx - 1;
  uint32_t maisAntigo = (ultimo >= BUF_N) ? ultimo - BUF_N + 1 : 1;
  uint32_t ini = max(desde + 1, maisAntigo);
  for (uint32_t s = ini; s <= ultimo && n < 150; s++) copia[n++] = amostras[s % BUF_N];
  portEXIT_CRITICAL(&muxAmostras);

  String j = cabecalhoJson();
  j.reserve(j.length() + n * 48 + 16);
  j += ",\"itens\":[";
  for (uint16_t i = 0; i < n; i++) {
    const Amostra &a = copia[i];
    char b[24];
    if (i) j += ',';
    snprintf(b, sizeof(b), "[%lu,%lu,", (unsigned long)a.seq, (unsigned long)(agora - a.ms));
    j += b;
    j += fmtNum(a.obj10) + "," + fmtNum(a.med10) + "," + fmtNum(a.amb10) + ",";
    snprintf(b, sizeof(b), "%u,%u]", a.nivel, a.sil);
    j += b;
  }
  j += "]}";
  web.sendHeader("Access-Control-Allow-Origin", "*");
  web.send(200, "application/json", j);
}

void hInfo() {
  web.sendHeader("Access-Control-Allow-Origin", "*");
  web.send(200, "application/json", cabecalhoJson() + "}");
}

String htmlEsc(const String &t) {
  String o;
  for (char c : t) {
    if (c == '<') o += "&lt;"; else if (c == '>') o += "&gt;";
    else if (c == '&') o += "&amp;"; else if (c == '"') o += "&quot;";
    else if (c == '\'') o += "&#39;"; else o += c;
  }
  return o;
}

void hPortal() {
  String h = F("<!doctype html><html lang=pt-BR><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'><title>Configurar Wi-Fi</title>"
    "<body style='font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 14px'>"
    "<h2>Monitor T&eacute;rmico &mdash; Wi-Fi</h2>"
    "<p style='color:#555'>Escolha a rede (2,4 GHz) e digite a senha. O monitor reinicia e entra na rede nova.</p>"
    "<form method=post action=/salvar>"
    "<p>Rede encontrada:<br><select name=lista style='width:100%;font-size:18px;padding:6px'>"
    "<option value=''>(digitar abaixo)</option>");
  h += redesVistas;
  h += F("</select></p><p>ou digite o nome:<br><input name=s style='width:100%;font-size:18px;padding:6px'></p>"
    "<p>Senha:<br><input name=p type=password style='width:100%;font-size:18px;padding:6px'></p>"
    "<p><button style='font-size:18px;padding:10px 18px'>Salvar e reiniciar</button></p></form>");
  h += "<p style='color:#777'>Rede atual: " + htmlEsc(String(wifiSsid)) + "</p>";
  web.send(200, "text/html; charset=utf-8", h);
}

void hSalvar() {
  String ssid = web.arg("s"); ssid.trim();
  if (ssid.length() == 0) ssid = web.arg("lista");
  String senha = web.arg("p");
  if (salvarWifi(ssid, senha)) {
    web.send(200, "text/html; charset=utf-8",
      "<meta charset=utf-8><body style='font-family:sans-serif;margin:24px'><h2>Salvo!</h2>"
      "<p>O monitor vai reiniciar e entrar em <b>" + htmlEsc(ssid) + "</b>. "
      "Volte o celular para a sua rede. O IP novo aparece no LCD.</p>");
    Serial.printf("Portal: rede \"%s\" gravada; reiniciando\n", ssid.c_str());
    reiniciarPedido = true;
  } else {
    web.send(400, "text/html; charset=utf-8",
      "<meta charset=utf-8><body style='font-family:sans-serif;margin:24px'><h2>Dados invalidos</h2>"
      "<p>O nome da rede precisa ter de 1 a 32 caracteres e a senha 8 ou mais (ou vazia, para rede aberta).</p>"
      "<p><a href=/>Voltar</a></p>");
  }
}

void abrirPortal() {
  if (portalAtivo) return;
  Serial.println("Procurando redes para o portal...");
  WiFi.disconnect();
  WiFi.mode(WIFI_AP_STA);
  int n = WiFi.scanNetworks();
  redesVistas = "";
  for (int i = 0; i < n && i < 20; i++) {
    String nome = WiFi.SSID(i);
    if (!nome.length() || redesVistas.indexOf(">" + htmlEsc(nome) + " (") >= 0) continue;
    redesVistas += "<option value=\"" + htmlEsc(nome) + "\">" + htmlEsc(nome) + " (" + String(WiFi.RSSI(i)) + " dBm)</option>";
  }
  WiFi.scanDelete();
  WiFi.softAP(AP_NOME, AP_SENHA);
  portalAtivo = true;
  Serial.printf("PORTAL DE CONFIGURACAO: conecte o celular na rede \"%s\" (senha %s) e abra http://192.168.4.1\n",
                AP_NOME, AP_SENHA);
}

void hRaiz() {
  if (portalAtivo) { hPortal(); return; }
  char b[900];
  snprintf(b, sizeof(b),
    "<!doctype html><html lang=pt-BR><meta charset=utf-8>"
    "<meta name=viewport content='width=device-width,initial-scale=1'>"
    "<meta http-equiv=refresh content=5><title>Monitor Termico</title>"
    "<body style='font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 12px'>"
    "<h2 style='margin:0'>Monitor T&eacute;rmico</h2><p style='color:#666;margin:4px 0 16px'>%s &middot; %s</p>"
    "<div style='font-size:56px;font-weight:700'>%s &deg;C</div>"
    "<p style='font-size:20px'>N&iacute;vel %u &mdash; %s%s</p>"
    "<p style='color:#666'>Hist&oacute;rico e gr&aacute;ficos: painel do notebook.<br>Esta p&aacute;gina atualiza a cada 5 s.</p>",
    ALVO, DISPOSITIVO, fmtNum(paraDecimos(tMedia)).c_str(),
    (nivel == NIVEL_INICIANDO) ? 9 : nivel, nomeNivel(nivel), silenciado ? " (silenciado)" : "");
  web.send(200, "text/html; charset=utf-8", b);
}

void tarefaRede(void *) {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("monitor-termico");
  WiFi.setAutoReconnect(true);
  if (redeConfigurada()) {
    Serial.printf("Wi-Fi: conectando em \"%s\" (%s)\n", wifiSsid,
                  wifiDaMemoria ? "gravada pelo comando wifi/portal" : "segredos.h");
    WiFi.begin(wifiSsid, wifiSenha);
  }
  web.on("/", hRaiz);
  web.on("/salvar", HTTP_POST, hSalvar);
  web.on("/api/leituras", hLeituras);
  web.on("/api/info", hInfo);
  web.onNotFound([]() { if (portalAtivo) hPortal(); else web.send(404, "text/plain", "nao encontrado"); });
  web.begin();
  bool servindo = true, avisouPartida = false;
  uint32_t tTentativa = 0, tSemWifi = millis(), tPortal = 0, tReiniciar = 0;
  if (!redeConfigurada()) { abrirPortal(); tPortal = millis(); }
  MsgTg pendente; bool temPendente = false; uint8_t tentativas = 0; uint32_t tProxTg = 0;

  for (;;) {
    bool ok = WiFi.status() == WL_CONNECTED;
    if (ok && !wifiOk) {
      WiFi.localIP().toString().toCharArray(ipTexto, sizeof(ipTexto));
      Serial.printf("Wi-Fi conectado: IP %s  (painel do ESP32: http://%s/)\n", ipTexto, ipTexto);
      if (MDNS.begin("monitor-termico")) MDNS.addService("http", "tcp", 80);
      if (!servindo) { web.begin(); servindo = true; }
      tMostrarIP = millis();
      wifiOk = true;
#if AVISO_DE_PARTIDA
      if (!avisouPartida) {
        avisouPartida = true;
        telegram("\xE2\x9C\x85 Monitor Termico online\n%s (%s)\nIP %s", ALVO, DISPOSITIVO, ipTexto);
      }
#endif
    } else if (!ok && wifiOk) {
      wifiOk = false;
      Serial.println("Wi-Fi caiu; tentando reconectar...");
    }
    if (ok) tSemWifi = millis();
    if (!portalAtivo && !ok && millis() - tTentativa > 15000) {   // reforco da reconexao
      tTentativa = millis();
      WiFi.disconnect();
      WiFi.begin(wifiSsid, wifiSenha);
    }
    // sem Wi-Fi por muito tempo (ou pedido "portal"): abre a configuracao
    if (!portalAtivo && (portalPedido || (!ok && millis() - tSemWifi > PORTAL_APOS_MS))) {
      portalPedido = false;
      abrirPortal();
      tPortal = millis();
    }
    // portal esquecido aberto: reinicia para tentar a rede gravada de novo
    if (portalAtivo && redeConfigurada() && !reiniciarPedido && millis() - tPortal > PORTAL_DURA_MS &&
        WiFi.softAPgetStationNum() == 0) {
      Serial.println("Portal sem uso: reiniciando para tentar a rede de novo");
      reiniciarPedido = true;
    }
    if (reiniciarPedido) {
      if (!tReiniciar) tReiniciar = millis();
      if (millis() - tReiniciar > 1500) ESP.restart();
    }

    if (servindo) web.handleClient();

    // Telegram: uma mensagem por vez, ate 3 tentativas
    if (ok && millis() >= tProxTg) {
      if (!temPendente && xQueueReceive(filaTg, &pendente, 0) == pdTRUE) { temPendente = true; tentativas = 0; }
      if (temPendente) {
        if (enviarTelegram(pendente.txt) || ++tentativas >= 3) temPendente = false;
        else tProxTg = millis() + 5000;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void iniciarRede() {
  bootId = esp_random();
  filaTg = xQueueCreate(8, sizeof(MsgTg));
  carregarWifi();
  if (!redeConfigurada())
    Serial.println("Wi-Fi nao configurado: abrindo o portal de configuracao");
  xTaskCreatePinnedToCore(tarefaRede, "rede", 16384, nullptr, 1, nullptr, 0);
}

// Mensagens do Telegram ligadas aos niveis
uint32_t tEntrou4 = 0, tLembrete4 = 0, tUltimoAlerta4 = 0;
bool alertou4 = false;

void avisarMudanca(uint8_t antigo, uint8_t novo) {
  uint32_t agora = millis();
  if (novo == 4) {
    tEntrou4 = agora; tLembrete4 = agora;
    if (!alertou4 || agora - tUltimoAlerta4 >= INTERVALO_N4_MS) {
      telegram("\xF0\x9F\x94\xA5 ALERTA: MUITO ACIMA DO RECOMENDADO\n%s (%s)\n"
               "Temperatura: %.1f \xC2\xB0""C (limite %.1f \xC2\xB0""C)\n"
               "Buzzers ligados. O botao cala por %lu s.",
               ALVO, DISPOSITIVO, tMedia, LIM_MUITO_ALTO, (unsigned long)(SILENCIO_MS / 1000));
      alertou4 = true; tUltimoAlerta4 = agora;
    }
  } else if (antigo == 4) {
    telegram("\xE2\x9C\x85 Saiu do nivel critico apos %lu min\n%s: %.1f \xC2\xB0""C (%s)",
             (unsigned long)((agora - tEntrou4) / 60000UL), ALVO, tMedia, nomeNivel(novo));
  } else if (novo == 0 && antigo != NIVEL_INICIANDO) {
    telegram("\xE2\x9A\xA0\xEF\xB8\x8F Falha no sensor TMP006 (%s). Confira os fios.", DISPOSITIVO);
  }
}

void lembreteNivel4() {
  if (nivel != 4) return;
  uint32_t agora = millis();
  if (agora - tLembrete4 >= LEMBRETE_N4_MS) {
    tLembrete4 = agora;
    telegram("\xF0\x9F\x94\xA5 Continua MUITO ACIMA ha %lu min\n%s: %.1f \xC2\xB0""C%s",
             (unsigned long)((agora - tEntrou4) / 60000UL), ALVO, tMedia,
             silenciado ? " (buzzers silenciados)" : "");
  }
}

void mudarNivel(uint8_t novo) {
  if (novo == nivel) return;
  uint8_t antigo = nivel;
  nivel = novo;
  tInicioPadrao = millis();             // o novo padrao comeca ja
  Serial.printf(">> nivel %u -> %u (%s)\n",
                antigo == NIVEL_INICIANDO ? 9 : antigo, novo, nomeNivel(novo));
  avisarMudanca(antigo, novo);
  guardarAmostra();                     // registra o instante exato da mudanca
}

// =====================================================================
//  BOTAO (interrupcao)
// =====================================================================
volatile uint32_t nBordas = 0;          // diagnostico: bordas vistas pela ISR

void IRAM_ATTR isrBotao() {
  nBordas++;
  uint32_t agora = millis();
  if (agora - tUltimoBotao > 200) {     // anti-repique
    tUltimoBotao = agora;
    botaoApertado = true;
  }
}

void tratarBotao() {
  static uint32_t bordasVistas = 0;
  static uint32_t tPresoBaixo = 0;
  static bool avisouPreso = false;

  // diagnostico: o pino deve ficar em 1 solto e ir a 0 quando apertado
  if (digitalRead(PINO_BOTAO) == LOW) {
    if (tPresoBaixo == 0) tPresoBaixo = millis();
    if (!avisouPreso && millis() - tPresoBaixo > 3000) {
      avisouPreso = true;
      Serial.println("!! BOTAO: D32 em 0 ha mais de 3 s. Botao sempre fechado? "
                     "Num botao de 4 pernas, use pernas em DIAGONAL.");
    }
  } else { tPresoBaixo = 0; avisouPreso = false; }

  if (!botaoApertado) return;
  botaoApertado = false;
  uint32_t b = nBordas;
  Serial.printf(">> botao apertado (%lu bordas desde o ultimo toque)\n",
                (unsigned long)(b - bordasVistas));
  bordasVistas = b;

  if (alarmeNoNivel(nivel)) {
    silenciado = true;
    tSilencio = millis();
    buzzers(false, FREQ_BUZZER);
    Serial.printf(">> buzzers calados por %lu s\n", (unsigned long)(SILENCIO_MS / 1000));
  } else {
    Serial.println(">> (nenhum alarme ativo: nada a calar)");
  }
}

// =====================================================================
//  LEITURA (1 vez por segundo)
// =====================================================================
void lerTemperatura() {
  float tObj = NAN, tDie = NAN;
  bool ok;
  if (simAtivo) {
    tObj = simTemp; tDie = NAN; ok = true;
  } else {
    if (tmpEnd == 0) tmpIniciar();
    ok = tmpLer(tObj, tDie);
    if (!ok) tmpEnd = 0;                // forca nova deteccao
  }

  if (!ok) {
    if (falhasSeguidas < 255) falhasSeguidas++;
    if (falhasSeguidas >= 3) {
      nHist = 0; iHist = 0; tMedia = NAN; tAmbiente = NAN; tUltima = NAN;
      mudarNivel(0);
    }
    Serial.println("Leitura falhou");
    return;
  }

  falhasSeguidas = 0;
  tAmbiente = tDie;
  tUltima = tObj;
  hist[iHist] = tObj;
  iHist = (iHist + 1) % N_MEDIA;
  if (nHist < N_MEDIA) nHist++;
  float soma = 0;
  for (uint8_t i = 0; i < nHist; i++) soma += hist[i];
  tMedia = soma / nHist;

  uint8_t base = (nivel == 0 || nivel == NIVEL_INICIANDO) ? nivelBruto(tMedia) : nivel;
  mudarNivel(nivelComHisterese(tMedia, base));

  Serial.printf("T=%.1f C (media %.1f, sensor %.1f)%s | nivel %u %s%s\n",
                tObj, tMedia, tAmbiente, simAtivo ? " [SIM]" : "",
                nivel, nomeNivel(nivel), silenciado ? " | SILENCIADO" : "");
}

// =====================================================================
//  LCD: o que mostrar
// =====================================================================
void atualizarLCD() {
  char l0[17], l1[17];
  if (tMostrarIP && millis() - tMostrarIP < 6000) {
    lcdLinha(0, "WI-FI CONECTADO");
    lcdLinha(1, ipTexto);
    return;
  }
  if (nivel == NIVEL_INICIANDO) {
    lcdLinha(0, "MONITOR TERMICO");
    lcdLinha(1, "AGUARDANDO...");
    return;
  }
  if (isnan(tMedia)) snprintf(l0, sizeof(l0), "Temp:  --.-%cC --", (char)0xDF);
  else               snprintf(l0, sizeof(l0), "Temp:%5.1f%cC  N%c", tMedia, (char)0xDF, (char)('0' + nivel));

  const char *msg[6];
  uint8_t n = 0;
  switch (nivel) {
    case 0: msg[n++] = "FALHA NO SENSOR"; msg[n++] = "VERIFIQUE TMP006"; break;
    case 1: msg[n++] = "ABAIXO DO RECOM."; break;
    case 2: msg[n++] = "TEMP. EST\x01VEL"; break;
    case 3: msg[n++] = "ACIMA DO RECOM."; break;
    case 4: msg[n++] = "MUITO ACIMA DO"; msg[n++] = "RECOMENDADO!!!"; break;
  }
  char sil[17];
  if (silenciado) {
    uint32_t resta = (SILENCIO_MS - (millis() - tSilencio) + 999) / 1000;
    snprintf(sil, sizeof(sil), "SILENCIO %2us", (unsigned)(resta % 100));
    msg[n++] = sil;
  }
  if (portalAtivo) { msg[n++] = "CONFIG WI-FI:"; msg[n++] = "MonitorTermico"; msg[n++] = "192.168.4.1"; }
  uint8_t k = (millis() / TROCA_MSG_MS) % n;
  snprintf(l1, sizeof(l1), "%s", msg[k]);

  lcdLinha(0, l0);
  lcdLinha(1, l1);
}

// =====================================================================
//  SERIAL: comandos de teste
// =====================================================================
void lerSerial() {
  static char buf[24];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c != '\n' && n < sizeof(buf) - 1) { buf[n++] = c; continue; }
    buf[n] = 0; n = 0;
    if (strncmp(buf, "sim ", 4) == 0) {
      simTemp = atof(buf + 4);
      simAtivo = true;
      nHist = 0; iHist = 0;               // media recomeca com o valor simulado
      Serial.printf(">> simulando %.1f C\n", simTemp);
    } else if (strcmp(buf, "real") == 0) {
      simAtivo = false;
      nHist = 0; iHist = 0;
      Serial.println(">> voltando ao sensor");
    } else if (strncmp(buf, "wifi ", 5) == 0 && strcmp(buf + 5, "apagar") != 0) {
      String arg = String(buf + 5);
      int sep = arg.indexOf('|');
      String ssid = sep >= 0 ? arg.substring(0, sep) : arg;
      String senha = sep >= 0 ? arg.substring(sep + 1) : "";
      if (salvarWifi(ssid, senha)) {
        Serial.printf(">> rede \"%s\" gravada; reiniciando...\n", ssid.c_str());
        reiniciarPedido = true;
        if (!redeConfigurada()) { delay(1000); ESP.restart(); }
      } else {
        Serial.println("Use: wifi NOME|SENHA   (senha com 8 ou mais caracteres)");
      }
    } else if (strcmp(buf, "wifi apagar") == 0) {
      apagarWifi();
      Serial.println(">> rede gravada apagada; volta a usar a do segredos.h. Reiniciando...");
      delay(1000); ESP.restart();
    } else if (strcmp(buf, "wifi") == 0) {
      Serial.printf("Rede: \"%s\" (%s) | %s\n", wifiSsid,
                    wifiDaMemoria ? "gravada" : "segredos.h",
                    portalAtivo ? "PORTAL ABERTO" : (wifiOk ? "conectado" : "desconectado"));
    } else if (strcmp(buf, "portal") == 0) {
      Serial.println(">> abrindo o portal de configuracao em instantes");
      portalPedido = true;
    } else if (strcmp(buf, "ip") == 0) {
      if (!redeConfigurada()) Serial.println("Wi-Fi nao configurado");
      else if (wifiOk) { Serial.printf("IP %s\n", ipTexto); tMostrarIP = millis(); }
      else if (portalAtivo) Serial.printf("Portal aberto: rede \"%s\", http://192.168.4.1\n", AP_NOME);
      else Serial.printf("Ainda conectando em \"%s\"...\n", wifiSsid);
    } else if (strcmp(buf, "tg") == 0) {
      if (strlen(TG_TOKEN) < 20 || strlen(TG_CHAT_ID) == 0) Serial.println("Telegram nao configurado no segredos.h");
      else { telegram("Mensagem de teste do %s (%s)", DISPOSITIVO, ALVO); Serial.println("Mensagem de teste na fila"); }
    } else if (buf[0]) {
      Serial.println("Comandos: sim <graus> | real | ip | tg | wifi | wifi NOME|SENHA | wifi apagar | portal");
    }
  }
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nMonitor Termico v4.1 (ESP32 + Wi-Fi + Telegram)");

  buzzersIniciar();
  pinMode(PINO_LED, OUTPUT);
  digitalWrite(PINO_LED, LOW);
  pinMode(PINO_BOTAO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PINO_BOTAO), isrBotao, FALLING);
  delay(5);
  Serial.printf("Botao (D32) em repouso = %d  (%s)\n", digitalRead(PINO_BOTAO),
                digitalRead(PINO_BOTAO) ? "ok" : "ERRADO: deveria ser 1 com o botao solto");
  Serial.printf("Buzzers: modo %s\n", BUZZER_PASSIVO ? "PASSIVO (onda quadrada)" : "ATIVO (nivel alto)");

  Wire.begin(PINO_TMP_SDA, PINO_TMP_SCL, 100000);
  Wire1.begin(PINO_LCD_SDA, PINO_LCD_SCL, LCD_I2C_HZ);

  if (!lcdIniciar()) Serial.println("LCD nao encontrado (confira SDA=19, SCL=18, 5 V)");
  lcdLinha(0, "MONITOR TERMICO");
  lcdLinha(1, "ESP32  v4.1");

  if (!tmpIniciar()) Serial.println("TMP006 nao encontrado (confira SDA=21, SCL=22, 3V3)");

#if BIPE_NA_PARTIDA
  buzzers(true, FREQ_BUZZER);
  digitalWrite(PINO_LED, HIGH);
  delay(120);
  buzzers(false, FREQ_BUZZER);
  digitalWrite(PINO_LED, LOW);
#endif
  iniciarRede();
  delay(1000);
}

void loop() {
  static uint32_t tLeitura = 0, tLCD = 0, tTentaLCD = 0, tResync = 0, tAmostra = 0;
  uint32_t agora = millis();

  lerSerial();
  tratarBotao();

  if (agora - tLeitura >= LEITURA_MS) {
    tLeitura = agora;
    lerTemperatura();
  }
  if (nivel != NIVEL_INICIANDO && agora - tAmostra >= AMOSTRA_MS) {
    tAmostra = agora;
    guardarAmostra();
  }
  lembreteNivel4();

  // fim dos 15 s de silencio: se ainda estiver fora do normal, volta a tocar
  if (silenciado && agora - tSilencio >= SILENCIO_MS) {
    silenciado = false;
    tInicioPadrao = agora;
    Serial.println(">> fim do silencio: alarme reativado");
  }

  // buzzers e LED
  bool alarme = alarmeNoNivel(nivel) && !silenciado;
  uint16_t freq = FREQ_BUZZER;
  bool som = alarme && padraoSom(nivel, agora - tInicioPadrao, freq);
  buzzers(som, freq);

  bool led;
  if (silenciado)                 led = false;                     // botao: apagado
  else if (!alarmeNoNivel(nivel)) led = false;                     // normal
  else if (nivel == 4)            led = true;                      // aceso fixo
  else                            led = ((agora / 500) % 2) == 0;  // pisca 1 Hz
  digitalWrite(PINO_LED, led ? HIGH : LOW);

  // LCD (e nova tentativa se ele nao respondeu na partida)
  // erro no I2C durante a escrita: o LCD pode ter perdido a sincronia
  // dos 4 bits (mostra lixo). Reinicia e redesenha.
  if (lcdErro && lcdEnd != 0) {
    Serial.printf("LCD: erro no I2C (total %lu), reiniciando\n", (unsigned long)lcdErros);
    lcdEnd = 0;
    tTentaLCD = agora - 5000;
  }
  if (lcdEnd == 0 && agora - tTentaLCD >= 1000) {
    tTentaLCD = agora;
    lcdIniciar();
    tResync = agora;
  }
  // re-sincronizacao periodica: corrige lixo causado por ruido que o
  // I2C nao detecta (ex.: picos quando os buzzers ligam)
  if (LCD_RESYNC_MS && lcdEnd != 0 && agora - tResync >= LCD_RESYNC_MS) {
    tResync = agora;
    lcdIniciar();
  }
  if (agora - tLCD >= 250) {
    tLCD = agora;
    atualizarLCD();
  }
}
