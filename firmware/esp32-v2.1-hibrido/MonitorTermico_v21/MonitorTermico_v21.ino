// =====================================================================
// Monitor Termico v2.1 -- ESP32 DevKit V1 + sensor infravermelho TMP006
//                         + banco de dados (InfluxDB Cloud) + avisos (Telegram)
// =====================================================================
// Tudo o que a v2.0 fazia continua igual: o ESP32 le o TMP006, classifica
// a temperatura em 4 niveis e manda ao PIC16F877A, a cada 1 s, o quadro
//
//     $N,<obj>,<amb>,<nivel>,<evento>*HH\r\n
//
//   obj, amb : temperatura do alvo e do proprio sensor, em decimos de grau
//   nivel    : 0 = falha do sensor
//              1 = abaixo do recomendado      (1 buzzer,  bipe lento)
//              2 = recomendado                (nenhum buzzer)
//              3 = acima do padrao            (2 buzzers, bipe rapido)
//              4 = muito acima: checar maquina (3 buzzers, continuo)
//   evento   : 0..255. Muda cada vez que um alarme novo deve tocar.
//   HH       : XOR dos caracteres entre '$' e '*', em hexadecimal
//
// O PIC responde quando um alarme termina:
//     $S,<evento>,<motivo>*HH     motivo: B = botao, T = 30 s, N = normalizou
// e ao ligar:
//     $P,2.0*HH
//
// NOVO NA v2.1
//   * Wi-Fi com reconexao automatica e relogio pela internet (NTP).
//   * A cada ENVIO_MS (10 s) uma linha vai para o InfluxDB Cloud com a
//     media e o maximo da temperatura do alvo, a ambiente, o nivel, o
//     evento e o sinal do Wi-Fi. Sem internet, as linhas ficam guardadas
//     (ate 30 min) e sobem quando a conexao volta, com o horario certo.
//   * Avisos no Telegram: alarme novo, alarme repetido, mudanca de nivel,
//     normalizacao, falha/retorno do sensor, alarme silenciado no botao e
//     aparelho ligado. Sem internet, ate 10 avisos esperam na fila.
//   * Toda a parte de rede roda numa tarefa separada (nucleo 0). O ciclo
//     de 1 s com o PIC nunca espera a internet: se o Wi-Fi cair, o LCD e
//     os buzzers continuam funcionando normalmente.
//
// Ligacoes (iguais as da placa):
//   TMP006 em 3V3 (NUNCA em 5 V):  VCC -> 3V3  GND -> GND
//                                  SDA -> GPIO21  SCL -> GPIO22  (0x40)
//   UART2 com o PIC (9600 8N1):    TX2 = GPIO17 -> Q2 -> RC7/RX
//                                  RX2 = GPIO16 <- divisor R5/R6 <- RC6/TX
//
// Serial Monitor: 115200, terminador "Newline"
//   sim 35.5 -> usa 35,5 C no lugar do sensor (para testar os niveis)
//   real     -> volta a usar o TMP006
//   status   -> mostra limiares, nivel e evento atuais
//   rede     -> mostra Wi-Fi, relogio e filas de envio
//   teste    -> manda uma mensagem de teste no Telegram
//   $...     -> envia a linha digitada direto ao PIC
//
// Bibliotecas: "Adafruit TMP006" (Gerenciador de Bibliotecas da IDE).
// WiFi, HTTPClient e WiFiClientSecure ja vem com o pacote do ESP32.
// Preencha o arquivo segredos.h (aba ao lado) antes de gravar.
// =====================================================================
#include <Wire.h>
#include <math.h>
#include <time.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Adafruit_TMP006.h>
#include "segredos.h"

HardwareSerial Pic(2);
Adafruit_TMP006 tmp006(0x40);            // ADR0 = ADR1 = GND

// ------------------------- limiares (graus C) -------------------------
// Padrao: faixa recomendada da ASHRAE TC 9.9 para a entrada de ar dos
// servidores (18 a 27 C) e limite permitido da classe A1 (32 C).
// Se o sensor mirar um componente (dissipador, carcaca), suba os valores.
const float LIM_FRIO  = 18.0f;           // abaixo disto: nivel 1
const float LIM_ALTA  = 27.0f;           // acima disto:  nivel 3
const float LIM_CRIT  = 32.0f;           // acima disto:  nivel 4
const float HISTERESE = 0.5f;            // margem para sair de um nivel
const uint8_t CONFIRMA = 2;              // leituras seguidas p/ aceitar nivel novo

// ------------------------- tempos (ms) -------------------------------
const uint32_t PERIODO_MS  = 1000;       // leitura + quadro ao PIC
const uint32_t REINICIO_MS = 5000;       // nova tentativa se o sensor sumir
// Re-alarme: se o nivel anormal continuar, um alarme novo toca este tempo
// depois do anterior (indice = nivel; 0 = nunca).
const uint32_t REALARME_MS[5] = { 0, 300000UL, 0, 150000UL, 60000UL };
const double T_MIN = -40.0, T_MAX = 125.0;   // faixa de objeto do TMP006

// ------------------------- rede ----------------------------------------
const uint32_t ENVIO_MS        = 10000;  // uma linha no banco a cada 10 s
const uint32_t WIFI_RETRY_MS   = 15000;  // nova tentativa de conectar ao Wi-Fi
const uint32_t REDE_RETRY_MS   = 15000;  // espera apos um envio que falhou
const uint16_t BUF_LINHAS      = 180;    // 180 x 10 s = 30 min sem internet
const uint8_t  LOTE_MAX        = 30;     // linhas por requisicao ao InfluxDB
const uint8_t  TG_FILA         = 10;     // avisos guardados sem internet
const time_t   EPOCA_VALIDA    = 1700000000;  // relogio acertado (apos 11/2023)

const uint8_t NIVEL_INDEF = 0xFF;
const char *const NOME_NIVEL[5] = {
  "falha do sensor", "abaixo do recomendado", "recomendado",
  "acima do padrao", "MUITO ACIMA - checar maquina"
};

// ------------------------- estado ------------------------------------
bool     sensorOk  = false;
bool     simulando = false;
float    tSim      = 25.0f;
uint8_t  nivel     = NIVEL_INDEF;        // nivel aceito
uint8_t  candidato = NIVEL_INDEF;        // nivel medido aguardando confirmacao
uint8_t  contConf  = 0;
uint8_t  evento    = 0;
uint32_t tEvento = 0, t0 = 0, tReinicio = 0;
int16_t  objDec = 0, ambDec = 0;         // ultimas leituras em decimos
float    tAtual = NAN;                   // ultima temperatura do alvo (para avisos)
char     linhaUSB[64]; uint8_t nUSB = 0;
char     linhaPic[64]; uint8_t nPic = 0;

// acumuladores da janela de ENVIO_MS
float    somaObj = 0, somaAmb = 0, maxObj = -1000;
uint16_t nAmostras = 0;
uint32_t tJanela = 0;

// ------------------------- fila main -> tarefa de rede ----------------
enum TipoMsg : uint8_t { MSG_INFLUX, MSG_TELEGRAM };
struct MsgRede { TipoMsg tipo; char txt[220]; };
QueueHandle_t filaRede = nullptr;

bool enfileira(TipoMsg tipo, const char *txt) {
  if (!filaRede) return false;
  MsgRede m;
  m.tipo = tipo;
  strlcpy(m.txt, txt, sizeof m.txt);
  if (xQueueSend(filaRede, &m, 0) != pdTRUE) {    // nunca espera
    Serial.println("(fila de rede cheia: mensagem descartada)");
    return false;
  }
  return true;
}

bool relogioOk() { return time(nullptr) > EPOCA_VALIDA; }

void horaLocal(char *b, size_t n) {
  time_t t = time(nullptr);
  if (t < EPOCA_VALIDA) { strlcpy(b, "--:--", n); return; }
  struct tm tm; localtime_r(&t, &tm);
  strftime(b, n, "%d/%m %H:%M:%S", &tm);
}

// monta o texto do aviso com cabecalho (aparelho e horario) e enfileira
void aviso(const char *fmt, ...) {
  char corpo[160], hora[20], txt[220];
  va_list ap; va_start(ap, fmt);
  vsnprintf(corpo, sizeof corpo, fmt, ap);
  va_end(ap);
  horaLocal(hora, sizeof hora);
  snprintf(txt, sizeof txt, "[%s | %s]\n%s", DISPOSITIVO, hora, corpo);
  Serial.printf("(aviso) %s\n", corpo);
  enfileira(MSG_TELEGRAM, txt);
}

// ------------------------- utilidades --------------------------------
bool anormal(uint8_t n) { return n == 1 || n == 3 || n == 4; }

uint8_t gravidade(uint8_t n) {           // 2 (normal) < 1 (frio) < 3 < 4
  switch (n) { case 1: return 1; case 3: return 2; case 4: return 3; default: return 0; }
}

// Classifica t em 1..4 com histerese: para sair do nivel atual a
// temperatura precisa passar HISTERESE alem da fronteira.
uint8_t classifica(float t, uint8_t atual) {
  const float lim[3] = { LIM_FRIO, LIM_ALTA, LIM_CRIT };   // fronteiras 1|2, 2|3, 3|4
  uint8_t n = 1;
  for (uint8_t i = 0; i < 3; i++) {
    float f = lim[i];
    if (atual >= 1 && atual <= 4)
      f += (atual >= i + 2) ? -HISTERESE : HISTERESE;
    bool acima = (i == 0) ? (t >= f) : (t > f);
    if (acima) n = i + 2;
  }
  return n;
}

void enviaLinha(const char *s) {
  Pic.print(s); Pic.print("\r\n");
}

// monta "$<corpo>*HH"
void enviaQuadro(const char *corpo) {
  uint8_t cs = 0;
  for (const char *p = corpo; *p; p++) cs ^= (uint8_t)*p;
  char quadro[64];
  snprintf(quadro, sizeof quadro, "$%s*%02X", corpo, cs);
  enviaLinha(quadro);
  Serial.print("-> "); Serial.println(quadro);
}

const char *emojiNivel(uint8_t n) {
  switch (n) { case 1: return "\xF0\x9F\xA5\xB6";      // rosto com frio
               case 3: return "\xE2\x9A\xA0\xEF\xB8\x8F"; // sinal de atencao
               case 4: return "\xF0\x9F\x94\xA5";      // fogo
               default: return "\xE2\x84\xB9\xEF\xB8\x8F"; }  // "i"
}

void novoEvento(uint32_t agora, bool repetido) {
  evento++;
  tEvento = agora;
  Serial.printf("*** ALARME: evento %u, nivel %u (%s)\n", (unsigned)evento, (unsigned)nivel, NOME_NIVEL[nivel]);
  if (repetido)
    aviso("%s ALARME CONTINUA - nivel %u (%s)\nTemperatura: %.1f C",
          emojiNivel(nivel), (unsigned)nivel, NOME_NIVEL[nivel], tAtual);
  else
    aviso("%s ALARME - nivel %u (%s)\nTemperatura: %.1f C",
          emojiNivel(nivel), (unsigned)nivel, NOME_NIVEL[nivel], tAtual);
}

void mudaNivel(uint8_t novo, uint32_t agora) {
  uint8_t antigo = nivel;
  nivel = novo;
  Serial.printf("nivel %u -> %u (%s)\n", (unsigned)(antigo == NIVEL_INDEF ? 0 : antigo), (unsigned)novo, NOME_NIVEL[novo]);
  // alarme novo ao entrar numa faixa anormal, ao piorar, ou ao trocar de
  // lado (frio <-> quente). Melhorar (4 -> 3) nao dispara alarme.
  bool ladoMudou = (novo == 1) != (antigo == 1);
  if (anormal(novo) && (!anormal(antigo) || gravidade(novo) > gravidade(antigo) || ladoMudou)) {
    novoEvento(agora, false);                               // aviso vai junto
    return;
  }
  // demais mudancas: so aviso remoto, sem alarme local
  if (novo == 0)
    aviso("\xE2\x9D\x8C Sensor TMP006 sem leitura valida. Confira o sensor e os jumpers.");
  else if (antigo == 0)
    aviso("\xE2\x9C\x85 Sensor voltou a ler: %.1f C (nivel %u, %s)", tAtual, (unsigned)novo, NOME_NIVEL[novo]);
  else if (novo == 2 && anormal(antigo))
    aviso("\xE2\x9C\x85 Temperatura normalizada: %.1f C (nivel 2, recomendado)", tAtual);
  else if (anormal(novo) && anormal(antigo))
    aviso("\xE2\x86\x98\xEF\xB8\x8F Melhorou para o nivel %u (%s): %.1f C", (unsigned)novo, NOME_NIVEL[novo], tAtual);
}

bool iniciaSensor() {
  // 4 amostras por conversao: 1 leitura nova por segundo
  sensorOk = tmp006.begin(TMP006_CFG_4SAMPLE);
  Serial.println(sensorOk ? "TMP006 encontrado (0x40)"
                          : "TMP006 NAO respondeu: confira VCC=3V3, SDA=21, SCL=22, ADR0/ADR1");
  return sensorOk;
}

// devolve false se nao ha leitura valida
bool leTemperaturas(float &obj, float &amb) {
  if (simulando) { obj = tSim; amb = 25.0f; return true; }
  if (!sensorOk) return false;
  Wire.beginTransmission(0x40);          // o sensor ainda responde?
  if (Wire.endTransmission() != 0) {
    sensorOk = false; tReinicio = millis();
    Serial.println("TMP006 parou de responder");
    return false;
  }
  double o = tmp006.readObjTempC();
  double d = tmp006.readDieTempC();
  if (isnan(o) || isnan(d) || o < T_MIN || o > T_MAX) {
    Serial.printf("leitura invalida (obj=%.2f, sensor=%.2f)\n", o, d);
    return false;
  }
  obj = (float)o; amb = (float)d;
  return true;
}

// ------------------------- banco de dados ------------------------------
// Uma linha no "line protocol" do InfluxDB, com horario em segundos:
//   monitor,disp=monitor1 obj=26.41,obj_max=26.90,amb=25.10,nivel=2i,evento=7i,rssi=-61i 1763712000
void fechaJanela() {
  if (!relogioOk()) {                     // sem horario certo nao grava
    somaObj = somaAmb = 0; maxObj = -1000; nAmostras = 0;
    return;
  }
  char linha[160];
  long ts = (long)time(nullptr);
  int  rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;
  unsigned nv = (nivel == NIVEL_INDEF) ? 0 : nivel;
  if (nAmostras > 0)
    snprintf(linha, sizeof linha,
             "monitor,disp=%s obj=%.2f,obj_max=%.2f,amb=%.2f,nivel=%ui,evento=%ui,rssi=%di %ld",
             DISPOSITIVO, somaObj / nAmostras, maxObj, somaAmb / nAmostras,
             nv, (unsigned)evento, rssi, ts);
  else                                    // janela inteira sem leitura valida
    snprintf(linha, sizeof linha, "monitor,disp=%s nivel=%ui,evento=%ui,rssi=%di %ld",
             DISPOSITIVO, nv, (unsigned)evento, rssi, ts);
  enfileira(MSG_INFLUX, linha);
  somaObj = somaAmb = 0; maxObj = -1000; nAmostras = 0;
}

// ------------------------- ciclo de 1 s --------------------------------
void ciclo(uint32_t agora) {
  float obj = 0, amb = 0;
  bool ok = leTemperaturas(obj, amb);
  if (ok) tAtual = obj;
  uint8_t medido = ok ? classifica(obj, nivel) : 0;

  // so aceita um nivel novo depois de CONFIRMA leituras iguais
  if (medido == candidato) { if (contConf < 255) contConf++; }
  else { candidato = medido; contConf = 1; }
  if (candidato != nivel && (contConf >= CONFIRMA || nivel == NIVEL_INDEF))
    mudaNivel(candidato, agora);

  // re-alarme enquanto o nivel anormal continuar
  if (anormal(nivel) && REALARME_MS[nivel] && agora - tEvento >= REALARME_MS[nivel])
    novoEvento(agora, true);

  if (ok) {
    objDec = (int16_t)lround(obj * 10.0f);
    ambDec = (int16_t)lround(amb * 10.0f);
    Serial.printf("obj %.1f C | amb %.1f C | N%u %s | ev %u%s\n", obj, amb, (unsigned)nivel,
                  NOME_NIVEL[nivel], (unsigned)evento, simulando ? " (simulado)" : "");
    somaObj += obj; somaAmb += amb; nAmostras++;
    if (obj > maxObj) maxObj = obj;
  }
  char corpo[48];
  if (nivel == 0) snprintf(corpo, sizeof corpo, "N,0,0,0,%u", (unsigned)evento);
  else snprintf(corpo, sizeof corpo, "N,%d,%d,%u,%u", objDec, ambDec, (unsigned)nivel, (unsigned)evento);
  enviaQuadro(corpo);

  if (agora - tJanela >= ENVIO_MS) { tJanela = agora; fechaJanela(); }
}

// =====================================================================
// TAREFA DE REDE (nucleo 0) -- tudo o que pode demorar fica aqui
// =====================================================================
// Estas variaveis so sao usadas dentro da tarefa de rede.
char     bufInflux[BUF_LINHAS][160];
uint16_t bufIni = 0, bufN = 0;
char     filaTg[TG_FILA][220];
uint8_t  tgIni = 0, tgN = 0;
volatile uint16_t pendInflux = 0;        // copias para o comando "rede"
volatile uint8_t  pendTg = 0;
volatile uint32_t enviadas = 0, falhas = 0;

void guardaInflux(const char *s) {
  if (bufN == BUF_LINHAS) { bufIni = (bufIni + 1) % BUF_LINHAS; bufN--; }   // perde a mais antiga
  strlcpy(bufInflux[(bufIni + bufN) % BUF_LINHAS], s, sizeof bufInflux[0]);
  bufN++;
}

void guardaTg(const char *s) {
  if (tgN == TG_FILA) { tgIni = (tgIni + 1) % TG_FILA; tgN--; }
  strlcpy(filaTg[(tgIni + tgN) % TG_FILA], s, sizeof filaTg[0]);
  tgN++;
}

String urlencode(const char *s) {
  String o; char h[4];
  for (; *s; s++) {
    uint8_t c = (uint8_t)*s;
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') o += (char)c;
    else { snprintf(h, sizeof h, "%%%02X", c); o += h; }
  }
  return o;
}

// envia ate LOTE_MAX linhas guardadas; true se o lote foi aceito
bool postInflux(WiFiClientSecure &cli) {
  uint16_t n = bufN < LOTE_MAX ? bufN : LOTE_MAX;
  String corpo; corpo.reserve(n * 120);
  for (uint16_t i = 0; i < n; i++) { corpo += bufInflux[(bufIni + i) % BUF_LINHAS]; corpo += '\n'; }

  String url = String(INFLUX_URL) + "/api/v2/write?org=" + urlencode(INFLUX_ORG) +
               "&bucket=" + urlencode(INFLUX_BUCKET) + "&precision=s";
  HTTPClient http;
  if (!http.begin(cli, url)) return false;
  http.setTimeout(8000);
  http.addHeader("Authorization", String("Token ") + INFLUX_TOKEN);
  http.addHeader("Content-Type", "text/plain; charset=utf-8");
  int code = http.POST(corpo);
  String resp = (code > 0 && code != 204) ? http.getString() : String();
  http.end();

  if (code == 204) {                      // 204 No Content = gravado
    bufIni = (bufIni + n) % BUF_LINHAS; bufN -= n;
    return true;
  }
  Serial.printf("(InfluxDB) HTTP %d %s\n", code, resp.c_str());
  if (code == 400 || code == 413 || code == 422) {   // dado rejeitado: nao adianta repetir
    bufIni = (bufIni + n) % BUF_LINHAS; bufN -= n;
  }
  return false;
}

bool postTelegram(WiFiClientSecure &cli, const char *txt) {
  String url = String("https://api.telegram.org/bot") + TG_TOKEN + "/sendMessage";
  HTTPClient http;
  if (!http.begin(cli, url)) return false;
  http.setTimeout(8000);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  int code = http.POST(String("chat_id=") + TG_CHAT_ID + "&text=" + urlencode(txt));
  String resp = (code > 0 && code != 200) ? http.getString() : String();
  http.end();
  if (code == 200) return true;
  Serial.printf("(Telegram) HTTP %d %s\n", code, resp.c_str());
  if (code == 400 || code == 401 || code == 403 || code == 404) {  // token/chat errado
    tgIni = (tgIni + 1) % TG_FILA; tgN--;                         // descarta este aviso
  }
  return false;
}

void tarefaRede(void *) {
  WiFiClientSecure cli;
  // Simplificacao: nao confere o certificado do servidor (a conexao continua
  // criptografada). Para conferir, troque por cli.setCACert(<certificado raiz>).
  cli.setInsecure();

  uint32_t tWifi = 0, tFalha = 0;
  bool conectado = false, falhou = false;
  MsgRede m;

  for (;;) {
    // 1) recebe o que o ciclo principal produziu (espera no maximo 200 ms)
    if (xQueueReceive(filaRede, &m, pdMS_TO_TICKS(200)) == pdTRUE) {
      do {
        if (m.tipo == MSG_INFLUX) guardaInflux(m.txt); else guardaTg(m.txt);
      } while (xQueueReceive(filaRede, &m, 0) == pdTRUE);
    }
    pendInflux = bufN; pendTg = tgN;

    // 2) Wi-Fi
    uint32_t agora = millis();
    if (WiFi.status() != WL_CONNECTED) {
      if (conectado) { conectado = false; Serial.println("(Wi-Fi) conexao perdida"); }
      if (agora - tWifi >= WIFI_RETRY_MS) {
        tWifi = agora;
        Serial.println("(Wi-Fi) tentando conectar...");
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_SENHA);
      }
      continue;
    }
    if (!conectado) {
      conectado = true; falhou = false;
      Serial.printf("(Wi-Fi) conectado: IP %s, sinal %d dBm\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI());
    }

    // 3) depois de uma falha, espera um pouco antes de tentar de novo
    if (falhou && agora - tFalha < REDE_RETRY_MS) continue;

    // 4) avisos tem prioridade sobre o banco
    if (!tgN && !bufN) continue;           // nada a enviar
    bool ok;
    if (tgN) {
      ok = postTelegram(cli, filaTg[tgIni]);
      if (ok) { tgIni = (tgIni + 1) % TG_FILA; tgN--; }
    } else {
      ok = postInflux(cli);
    }
    if (ok) { falhou = false; enviadas++; }
    else    { falhou = true; tFalha = agora; falhas++; }
    pendInflux = bufN; pendTg = tgN;
  }
}

// ------------------------- Serial Monitor ------------------------------
void mostraStatus() {
  Serial.printf("limiares: N1 < %.1f <= N2 <= %.1f < N3 <= %.1f < N4  (histerese %.1f C)\n",
                LIM_FRIO, LIM_ALTA, LIM_CRIT, HISTERESE);
  Serial.printf("fonte: %s | nivel %u (%s) | evento %u\n",
                simulando ? "simulada" : (sensorOk ? "TMP006" : "sem sensor"),
                (unsigned)(nivel == NIVEL_INDEF ? 0 : nivel),
                nivel == NIVEL_INDEF ? "-" : NOME_NIVEL[nivel], (unsigned)evento);
}

void mostraRede() {
  char hora[20]; horaLocal(hora, sizeof hora);
  if (WiFi.status() == WL_CONNECTED)
    Serial.printf("Wi-Fi: conectado a \"%s\", IP %s, sinal %d dBm\n", WIFI_SSID,
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  else
    Serial.printf("Wi-Fi: desconectado (rede \"%s\")\n", WIFI_SSID);
  Serial.printf("relogio: %s%s\n", hora, relogioOk() ? "" : " (ainda nao acertado pelo NTP)");
  Serial.printf("aguardando envio: %u linhas p/ InfluxDB, %u avisos p/ Telegram\n",
                (unsigned)pendInflux, (unsigned)pendTg);
  Serial.printf("requisicoes: %lu aceitas, %lu falharam\n",
                (unsigned long)enviadas, (unsigned long)falhas);
}

void trataComando(char *s) {
  while (*s == ' ') s++;
  if (!strncasecmp(s, "sim ", 4)) {
    tSim = atof(s + 4); simulando = true;
    Serial.printf("simulando %.1f C\n", tSim);
  } else if (!strcasecmp(s, "real")) {
    simulando = false; Serial.println("usando o TMP006");
    if (!sensorOk) iniciaSensor();
  } else if (!strcasecmp(s, "status")) {
    mostraStatus();
  } else if (!strcasecmp(s, "rede")) {
    mostraRede();
  } else if (!strcasecmp(s, "teste")) {
    aviso("\xF0\x9F\x93\xA1 Teste: o Monitor Termico esta falando com o Telegram.");
  } else if (s[0] == '$') {
    enviaLinha(s); Serial.print("-> "); Serial.println(s);
  } else {
    Serial.println("Comandos: sim 35.5 | real | status | rede | teste | $N,300,250,3,7*HH");
  }
}

// ------------------------- respostas do PIC ----------------------------
void trataPic(const char *s) {
  Serial.print("<- "); Serial.println(s);
  // confere o checksum
  const char *ast = strchr(s, '*');
  if (s[0] != '$' || !ast) return;
  uint8_t cs = 0;
  for (const char *p = s + 1; p < ast; p++) cs ^= (uint8_t)*p;
  if (strtol(ast + 1, nullptr, 16) != cs) { Serial.println("   (checksum errado)"); return; }
  unsigned ev; char motivo;
  if (sscanf(s, "$S,%u,%c", &ev, &motivo) == 2) {
    const char *txt = motivo == 'B' ? "pelo botao" : motivo == 'T' ? "apos 30 s"
                    : motivo == 'N' ? "porque a temperatura normalizou" : "(motivo ?)";
    Serial.printf("   PIC: alarme do evento %u encerrado %s\n", ev, txt);
    if (motivo == 'B')
      aviso("\xF0\x9F\x94\x95 Alarme silenciado no botao do aparelho (alguem esta no local). "
            "Temperatura: %.1f C", tAtual);
  } else if (!strncmp(s, "$P,", 3)) {
    Serial.println("   PIC ligado");
  }
}

// ------------------------- setup / loop --------------------------------
void setup() {
  Serial.begin(115200);
  Pic.begin(9600, SERIAL_8N1, 16, 17);   // RX = 16, TX = 17
  delay(200);
  Serial.println("\nMonitor Termico v2.1 - ESP32 + TMP006 + InfluxDB + Telegram");
  evento = (uint8_t)random(256);         // numero inicial aleatorio: um PIC que
                                         // ficou ligado nao confunde com o anterior
  iniciaSensor();                        // a biblioteca chama Wire.begin(): SDA 21, SCL 22
  mostraStatus();

  // rede: Wi-Fi em modo estacao, relogio pelo NTP no fuso local
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_SENHA);
  configTzTime(FUSO_POSIX, "pool.ntp.org", "a.st1.ntp.br", "time.google.com");

  filaRede = xQueueCreate(20, sizeof(MsgRede));
  xTaskCreatePinnedToCore(tarefaRede, "rede", 12288, nullptr, 1, nullptr, 0);
  aviso("\xF0\x9F\x9F\xA2 Monitor Termico ligado. Limiares: frio < %.1f C, alto > %.1f C, critico > %.1f C",
        LIM_FRIO, LIM_ALTA, LIM_CRIT);
  tJanela = millis();
}

void loop() {
  uint32_t agora = millis();

  // 1) sensor ausente: tenta de novo de tempos em tempos
  if (!sensorOk && !simulando && agora - tReinicio >= REINICIO_MS) {
    tReinicio = agora;
    iniciaSensor();
  }

  // 2) leitura, classificacao, quadro ao PIC e (a cada 10 s) linha ao banco
  if (agora - t0 >= PERIODO_MS) {
    t0 = agora;
    ciclo(agora);
  }

  // 3) Serial Monitor -> comandos
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (nUSB) { linhaUSB[nUSB] = '\0'; trataComando(linhaUSB); }
      nUSB = 0;
    } else if (nUSB < sizeof linhaUSB - 1) {
      linhaUSB[nUSB++] = c;
    }
  }

  // 4) PIC -> Serial Monitor
  while (Pic.available()) {
    char c = Pic.read();
    if (c == '\n') {
      linhaPic[nPic] = '\0';
      if (nPic) trataPic(linhaPic);
      nPic = 0;
    } else if (c != '\r' && nPic < sizeof linhaPic - 1) {
      linhaPic[nPic++] = c;
    }
  }
}
