/*
  Irrigador automatico - ESP32
  Sensor CWT-soil - RS485 / Modbus RTU
  Display OLED SSD1306 128x64 - I2C
  Rele + TIP41C
  Controle remoto - Blynk IoT
*/

// Os defines do Blynk devem vir ANTES do include
#define BLYNK_TEMPLATE_ID   "SEU_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "esp32"
#define BLYNK_AUTH_TOKEN    "SEU_TOKEN_DO_BLYNK"

#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <BlynkSimpleEsp32.h>
#include <ModbusMaster.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ======================= WIFI =======================
char ssid[] = "NOME_DA_REDE_WIFI";
char pass[] = "SENHA_DA_REDE_WIFI";

// ======================= SERVIDOR DE DADOS (GRAFICO + CSV) =======================
// IP do computador que roda servidor.py (veja o IP com ipconfig / ifconfig)
const char* SERVIDOR_URL   = "http://192.168.0.100:8000/api/dados";
const char* SERVIDOR_TOKEN = "troque-este-token";   // o mesmo valor de servidor.py
constexpr uint32_t INTERVALO_SERVIDOR_MS = 10UL * 1000UL;
constexpr uint32_t PAUSA_FALHA_SERVIDOR_MS = 60UL * 1000UL;  // evita travar o laco se o servidor estiver desligado
uint32_t servidorPausadoAte = 0;

// ======================= PINOS =======================
constexpr uint8_t PIN_RS485_RX    = 16;
constexpr uint8_t PIN_RS485_TX    = 17;
constexpr uint8_t PIN_RS485_DE_RE = 4;
constexpr uint8_t PIN_RELE        = 19;

// OLED
constexpr uint8_t PIN_OLED_SDA = 21;
constexpr uint8_t PIN_OLED_SCL = 22;

// ======================= DISPLAY =======================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C

Adafruit_SSD1306 display(
  SCREEN_WIDTH,
  SCREEN_HEIGHT,
  &Wire,
  OLED_RESET
);

// ======================= SENSOR =======================
constexpr uint8_t SENSOR_ADDR = 0x01;
constexpr uint32_t SENSOR_BAUD = 4800;

// ======================= CALIBRACAO DO SENSOR (solo argiloso) =======================
// Ajuste linear obtido no ensaio de umedecimento incremental:
//   umidade_calibrada = CAL_A * leitura_do_sensor + CAL_B   (R2 = 0,953; RMSE = 1,60 %)
// ATENCAO: valido apenas para a faixa ensaiada (cerca de 0 a 20 % de umidade).
// Para voltar a usar a leitura de fabrica, coloque USAR_CALIBRACAO = false.
constexpr bool  USAR_CALIBRACAO = true;
constexpr float CAL_A = 3.8363f;
constexpr float CAL_B = -76.0539f;

float aplicarCalibracao(float leitura) {
  if (!USAR_CALIBRACAO) return leitura;
  float u = CAL_A * leitura + CAL_B;
  if (u < 0.0f)   u = 0.0f;     // abaixo do ponto seco do ensaio
  if (u > 100.0f) u = 100.0f;
  return u;
}

// ======================= PERFIS DE PLANTA =======================
struct PerfilPlanta {
  const char* nome;
  float ligaAbaixo;
  float desligaAcima;
};

const PerfilPlanta PERFIS[] = {
  {"Samambaia",    40.0, 60.0},
  {"Lirio-da-paz", 35.0, 55.0},
  {"Dracaena",     25.0, 45.0},
};

constexpr uint8_t PERFIL_ATIVO = 0;

// ======================= TEMPOS E PROTECOES =======================
constexpr uint32_t INTERVALO_LEITURA_OCIOSO_MS =
  30UL * 1000UL;

constexpr uint32_t INTERVALO_LEITURA_IRRIGANDO_MS =
  2UL * 1000UL;

constexpr uint32_t TEMPO_MAX_IRRIGACAO_MS =
  2UL * 60UL * 1000UL;

constexpr uint32_t INTERVALO_MIN_ENTRE_CICLOS_MS =
  30UL * 60UL * 1000UL;

constexpr uint8_t LEITURAS_ABAIXO_PARA_LIGAR = 3;
constexpr uint8_t MAX_FALHAS_SENSOR = 5;

// ======================= ESTADO =======================
enum Estado {
  OCIOSO,
  IRRIGANDO
};

Estado estado = OCIOSO;

uint32_t ultimaLeitura = 0;
uint32_t inicioIrrigacao = 0;
uint32_t fimUltimaIrrigacao = 0;

uint8_t leiturasAbaixo = 0;
uint8_t falhasSensor = 0;
uint8_t ultimoErro = 0;

float umidadeAtual = 0.0;       // umidade usada no controle (calibrada)
float umidadeBrutaAtual = 0.0;  // leitura do sensor sem calibracao
float temperaturaAtual = 0.0;

bool leituraValida = false;
bool displayDisponivel = false;
bool modoAuto = true;  // controlado pelo switch V4 do Blynk

const char* mensagemDisplay = "INICIANDO";

ModbusMaster node;
BlynkTimer timer;

// ======================= DISPLAY OLED =======================
void atualizarDisplay() {

  if (!displayDisponivel) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // Cabecalho
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("IRRIGADOR AUTOMATICO");

  display.drawLine(0, 11, 127, 11, SSD1306_WHITE);

  // Planta
  const PerfilPlanta &p = PERFIS[PERFIL_ATIVO];

  display.setCursor(0, 16);
  display.print("Planta: ");
  display.println(p.nome);

  // Umidade
  display.setCursor(0, 28);
  display.print("Umidade: ");

  if (leituraValida) {
    display.print(umidadeAtual, 1);
    display.println("%");
  } else {
    display.println("--.-%");
  }

  // Temperatura
  display.setCursor(0, 39);
  display.print("Temperatura: ");

  if (leituraValida) {
    display.print(temperaturaAtual, 1);
    display.println(" C");
  } else {
    display.println("--.- C");
  }

  display.drawLine(0, 50, 127, 50, SSD1306_WHITE);

  display.setCursor(0, 63 - 8);
  display.print(mensagemDisplay);

  display.display();
}

// ======================= MODBUS =======================
void preTransmission() {
  digitalWrite(PIN_RS485_DE_RE, HIGH);
}

void postTransmission() {
  digitalWrite(PIN_RS485_DE_RE, LOW);
  while (Serial2.available()) Serial2.read();
}

const char *nomeErro(uint8_t r) {

  switch (r) {
    case 0x01: return "funcao ilegal";
    case 0x02: return "endereco ilegal";
    case 0x03: return "valor ilegal";
    case 0x04: return "falha do escravo";
    case 0xE0: return "endereco incorreto";
    case 0xE1: return "funcao invalida";
    case 0xE2: return "timeout";
    case 0xE3: return "CRC invalido";
    default:   return "erro desconhecido";
  }
}

// ======================= LEITURA DO SENSOR =======================
bool lerSensor(float &umidade, float &temperatura) {

  uint8_t r = node.readHoldingRegisters(0x0000, 4);

  if (r != node.ku8MBSuccess) {
    ultimoErro = r;
    return false;
  }

  umidade = node.getResponseBuffer(0) / 10.0f;

  temperatura =
    (int16_t)node.getResponseBuffer(1) / 10.0f;

  ultimoErro = 0;

  return (umidade >= 0.0f && umidade <= 100.0f);
}

// ======================= BLYNK: ENVIO DE DADOS =======================
void enviaDados() {

  if (!Blynk.connected()) return;

  if (leituraValida) {
    Blynk.virtualWrite(V0, umidadeAtual);
    Blynk.virtualWrite(V1, temperaturaAtual);
  }

  const int irrigando = (estado == IRRIGANDO) ? 1 : 0;
  Blynk.virtualWrite(V2, irrigando);
  Blynk.virtualWrite(V3, irrigando);  // mantem o switch manual sincronizado
  Blynk.virtualWrite(V5, mensagemDisplay);
}

// ======================= SERVIDOR: ENVIO HTTP (NAO BLOQUEIA POR MUITO TEMPO) =======================
void enviaServidor(const char* evento = "") {

  if (WiFi.status() != WL_CONNECTED) return;
  if ((int32_t)(millis() - servidorPausadoAte) < 0) return;

  char corpo[200];
  snprintf(corpo, sizeof(corpo),
    "{\"umidade\":%s,\"temperatura\":%s,\"estado\":\"%s\",\"modo\":\"%s\",\"evento\":\"%s\"}",
    leituraValida ? String(umidadeBrutaAtual, 1).c_str() : "null",   // bruta: serve para refazer a calibracao
    leituraValida ? String(temperaturaAtual, 1).c_str() : "null",
    (estado == IRRIGANDO) ? "irrigando" : "ocioso",
    modoAuto ? "auto" : "manual",
    evento
  );

  HTTPClient http;
  http.setConnectTimeout(1500);
  http.setTimeout(1500);

  if (!http.begin(SERVIDOR_URL)) return;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("X-Token", SERVIDOR_TOKEN);

  const int codigo = http.POST((uint8_t*)corpo, strlen(corpo));
  http.end();

  if (codigo != 200) {
    Serial.printf("Servidor: falha (%d), nova tentativa em 60 s\n", codigo);
    servidorPausadoAte = millis() + PAUSA_FALHA_SERVIDOR_MS;
  }
}

void enviaServidorPeriodico() { enviaServidor(""); }

// ======================= BLYNK: RECONEXAO (NAO BLOQUEANTE) =======================
void verificaConexao() {

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi desconectado, tentando reconectar...");
    WiFi.disconnect();
    WiFi.begin(ssid, pass);
    return;
  }

  if (!Blynk.connected()) {
    Serial.println("Conectando ao Blynk...");
    Blynk.connect(3000);
  }
}

// ======================= VALVULA =======================
void iniciarIrrigacao(float umidade) {

  digitalWrite(PIN_RELE, LOW);

  estado = IRRIGANDO;
  inicioIrrigacao = millis();
  leiturasAbaixo = 0;

  mensagemDisplay = "IRRIGANDO";

  Serial.printf(
    ">>> VALVULA ABERTA (umidade %.1f%%)\n",
    umidade
  );

  atualizarDisplay();
  enviaDados();
  enviaServidor("Valvula aberta");
}

void pararIrrigacao(const char *motivo) {

  digitalWrite(PIN_RELE, HIGH);

  estado = OCIOSO;
  fimUltimaIrrigacao = millis();
  leiturasAbaixo = 0;

  mensagemDisplay = motivo;

  Serial.printf(
    ">>> VALVULA FECHADA (%s)\n",
    motivo
  );

  atualizarDisplay();
  enviaDados();

  char ev[64];
  snprintf(ev, sizeof(ev), "Valvula fechada: %s", motivo);
  enviaServidor(ev);
}

// ======================= BLYNK: COMANDOS =======================

// V3: irrigacao manual (liga/desliga a valvula)
BLYNK_WRITE(V3) {

  const int valor = param.asInt();

  if (valor == 1 && estado == OCIOSO) {
    iniciarIrrigacao(umidadeAtual);       // ainda vale o tempo maximo
  } else if (valor == 0 && estado == IRRIGANDO) {
    pararIrrigacao("PARADO MANUAL");
  }
}

// V4: modo automatico (1 = auto, 0 = so manual)
BLYNK_WRITE(V4) {

  modoAuto = (param.asInt() == 1);
  leiturasAbaixo = 0;

  Serial.printf("Modo automatico: %s\n", modoAuto ? "LIGADO" : "DESLIGADO");

  if (estado == OCIOSO) {
    mensagemDisplay = modoAuto ? "MONITORANDO" : "MODO MANUAL";
    atualizarDisplay();
  }
}

// Ao conectar, recupera o ultimo valor do modo automatico salvo no servidor
BLYNK_CONNECTED() {
  Blynk.syncVirtual(V4);
  enviaDados();
}

// ======================= SETUP =======================
void setup() {

  // Valvula inicia FECHADA (HIGH fecha, LOW abre)
  digitalWrite(PIN_RELE, HIGH);
  pinMode(PIN_RELE, OUTPUT);

  // RS485
  pinMode(PIN_RS485_DE_RE, OUTPUT);
  digitalWrite(PIN_RS485_DE_RE, LOW);

  Serial.begin(115200);

  Serial2.begin(
    SENSOR_BAUD,
    SERIAL_8N1,
    PIN_RS485_RX,
    PIN_RS485_TX
  );

  // Inicializa Modbus
  node.begin(SENSOR_ADDR, Serial2);
  node.preTransmission(preTransmission);
  node.postTransmission(postTransmission);

  // Inicializa OLED
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);

  if (display.begin(
        SSD1306_SWITCHCAPVCC,
        OLED_ADDRESS
      )) {

    displayDisponivel = true;

    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(10, 20);
    display.println("IRRIGADOR");
    display.setCursor(10, 35);
    display.println("INICIALIZANDO...");
    display.display();

  } else {

    Serial.println("Erro ao inicializar OLED!");
  }

  const PerfilPlanta &p = PERFIS[PERFIL_ATIVO];

  Serial.printf(
    "\nIrrigador iniciado | planta: %s | liga < %.0f%% | desliga >= %.0f%%\n",
    p.nome,
    p.ligaAbaixo,
    p.desligaAcima
  );

  // WiFi + Blynk sem bloquear (o irrigador funciona mesmo sem internet)
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass);
  Blynk.config(BLYNK_AUTH_TOKEN);

  timer.setInterval(10000L, verificaConexao);  // tenta reconectar a cada 10 s
  timer.setInterval(5000L, enviaDados);        // envia dados a cada 5 s
  timer.setInterval(INTERVALO_SERVIDOR_MS, enviaServidorPeriodico);  // envia ao servidor a cada 10 s

  mensagemDisplay = "AGUARDANDO SENSOR";
  atualizarDisplay();

  delay(2000);

  // Permite primeira leitura e irrigacao
  // logo apos ligar o ESP32
  ultimaLeitura =
    millis() - INTERVALO_LEITURA_OCIOSO_MS;

  fimUltimaIrrigacao =
    millis() - INTERVALO_MIN_ENTRE_CICLOS_MS;
}

// ======================= LOOP =======================
void loop() {

  // Blynk so roda quando conectado (evita bloqueio na reconexao)
  if (Blynk.connected()) {
    Blynk.run();
  }
  timer.run();

  const uint32_t agora = millis();

  const PerfilPlanta &p = PERFIS[PERFIL_ATIVO];

  // Limite maximo de irrigacao
  if (
    estado == IRRIGANDO &&
    agora - inicioIrrigacao >= TEMPO_MAX_IRRIGACAO_MS
  ) {

    pararIrrigacao("TEMPO MAXIMO");
    return;
  }

  // Intervalo de leitura
  const uint32_t intervalo =
    (estado == IRRIGANDO)
    ? INTERVALO_LEITURA_IRRIGANDO_MS
    : INTERVALO_LEITURA_OCIOSO_MS;

  if (agora - ultimaLeitura < intervalo) {
    return;
  }

  ultimaLeitura = agora;

  float umidade;
  float temperatura;

  // Leitura do sensor
  if (!lerSensor(umidade, temperatura)) {

    falhasSensor++;

    mensagemDisplay = "FALHA SENSOR";

    Serial.printf(
      "Falha na leitura do sensor (%u/%u): 0x%02X %s\n",
      falhasSensor,
      MAX_FALHAS_SENSOR,
      ultimoErro,
      nomeErro(ultimoErro)
    );

    atualizarDisplay();

    if (
      estado == IRRIGANDO &&
      falhasSensor >= MAX_FALHAS_SENSOR
    ) {

      pararIrrigacao("FALHA DO SENSOR");
    }

    return;
  }

  falhasSensor = 0;

  // Calibracao: "umidade" passa a ser a umidade calibrada, usada em todo o controle
  umidadeBrutaAtual = umidade;
  umidade = aplicarCalibracao(umidade);

  umidadeAtual = umidade;
  temperaturaAtual = temperatura;
  leituraValida = true;

  Serial.printf(
    "Umidade: %.1f%% | Temp: %.1f C | Estado: %s | Modo: %s | Bruta: %.1f%%\n",
    umidade,
    temperatura,
    estado == IRRIGANDO ? "IRRIGANDO" : "ocioso",
    modoAuto ? "auto" : "manual",
    umidadeBrutaAtual
  );

  mensagemDisplay =
    estado == IRRIGANDO ? "IRRIGANDO"
    : (modoAuto ? "MONITORANDO" : "MODO MANUAL");

  // ===================== MODO OCIOSO =====================
  if (estado == OCIOSO) {

    if (modoAuto && umidade < p.ligaAbaixo) {

      leiturasAbaixo++;

      const bool cicloLiberado =
        (agora - fimUltimaIrrigacao) >=
        INTERVALO_MIN_ENTRE_CICLOS_MS;

      if (
        leiturasAbaixo >= LEITURAS_ABAIXO_PARA_LIGAR &&
        cicloLiberado
      ) {

        iniciarIrrigacao(umidade);

      } else if (!cicloLiberado) {

        Serial.println(
          "Solo seco, aguardando intervalo minimo entre irrigacoes"
        );

        mensagemDisplay = "AGUARDANDO CICLO";
      }

    } else {

      leiturasAbaixo = 0;
    }
  }

  // ===================== MODO IRRIGANDO =====================
  else {

    if (umidade >= p.desligaAcima) {

      pararIrrigacao("UMIDADE ATINGIDA");
    }
  }

  // Atualiza o OLED com os dados mais recentes
  atualizarDisplay();
}