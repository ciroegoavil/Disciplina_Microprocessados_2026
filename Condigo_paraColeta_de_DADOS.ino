#include <Wire.h>
#include <math.h>
#include <SPI.h>

// Bibliotecas de Rede e HTTPS para o Google Sheets
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

// Bibliotecas do Display ST7789
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// Bibliotecas para o Sensor Térmico DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>

// Biblioteca para o Módulo INA219
#include <Adafruit_INA219.h>

// =======================================================
// --- CONFIGURAÇÕES DE WI-FI E GOOGLE SHEETS ---
// =======================================================
const char* WIFI_SSID     = "IPHONE2";
const char* WIFI_PASSWORD = "99102767";

const char* GOOGLE_SCRIPT_URL = "https://script.google.com/macros/s/AKfycbwZcxyBcVoz3aU-_1K9Ae7FBSyczHR8nJUuZIUiwzKLz41P27jtg5Fa3nRLhPAyD9_SEg/exec";

// Intervalo de gravação na planilha (180000 ms = 3 minuto; use 15000 para testar rápido)
const unsigned long INTERVALO_ENVIO_SHEETS = 180000; 
unsigned long ultimoEnvioSheets = 0;

// =======================================================
// --- PINOS E CONFIGURAÇÃO DO DISPLAY ST7789 (VSPI) ---
// =======================================================
#define TFT_CS    15
#define TFT_RST   4
#define TFT_DC    2
#define TFT_MOSI  23 // SDA do Display
#define TFT_SCLK  18 // SCL do Display

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);

// Variáveis de cache para atualização sem cintilação (Flicker-Free)
int lastCE = -1, lastCD = -1, lastBE = -1, lastBD = -1;
float lastTemp = -999.0, lastCorrente = -999.0, lastPotencia = -999.0;
int lastModo = -1;

// Variáveis globais de telemetria para envio ao Sheets
float temperaturaAtual = 0.0;
float tensaoAtual      = 0.0;
float correnteAtual    = 0.0;
float potenciaAtual    = 0.0;

// =======================================================
// --- CONFIGURAÇÕES DO DS18B20 E INA219 ---
// =======================================================
const int pinTermico = 5; // GPIO 5 (Requer resistor pull-up de 4.7k para 3.3V)
OneWire oneWire(pinTermico);
DallasTemperature sensorTemp(&oneWire);

Adafruit_INA219 ina219;

// =======================================================
// --- CONFIGURAÇÕES DO MPU6050 ---
// =======================================================
const int MPU_ADDR = 0x68;
int16_t AcX, AcY, AcZ;
float anguloY;

// --- CONFIGURAÇÕES DE DESCANSO E LIMITES ---
unsigned long inicioEscuro = 0;
bool contandoEscuro = false;
bool repousoAtingido = false;

// 0 = Aguardando | 1 = Ir para 10° | 2 = Ir para 140°
int modoRepouso = 0; 
unsigned long inicioMovimentoDescanso = 0;
const unsigned long TIMEOUT_MOTOR = 20000; // 20 seg máx para a viagem

const unsigned long TEMPO_ESPERA = 900000UL; // 15 minutos no escuro (15 * 60 * 1000)
const int LIMITE_ESCURO = 200;               // Recalibrado para resistores de 800 ohms

unsigned long ultimoPrint = 0;

// =======================================================
// --- PINOS DOS 4 FOTODIODOS BPW34 (ADC1) ---
// =======================================================
const int pinCimaEsq  = 36; 
const int pinCimaDir  = 39;
const int pinBaixoEsq = 35;
const int pinBaixoDir = 34;

// =======================================================
// --- CALIBRAÇÃO PARA SOL PLENO (RESISTORES DE 800 OHMS) ---
// =======================================================
float fatorCE = 0.989; // Cima Esquerda (P36)
float fatorCD = 1.002; // Cima Direita  (P39)
float fatorBE = 0.994; // Baixo Esquerda (P35)
float fatorBD = 1.016; // Baixo Direita  (P34)

const float GANHO_SOL    = 1.00;
const float GANHO_NUVEM  = 2.20; 
const int   LIMIAR_NUVEM = 1000;

// --- PINOS DOS SENSORES MAGNÉTICOS DE EMERGÊNCIA ---
const int pinLimiteCima  = 32; 
const int pinLimiteBaixo = 33; // Atualizado para GPIO 33

// --- PINOS DO L298N ---
const int pinENA = 13; const int pinIN1 = 12; const int pinIN2 = 14; // VERTICAL
const int pinENB = 25; const int pinIN3 = 27; const int pinIN4 = 26; // BASE 360

// --- CONFIGURAÇÕES DE MOVIMENTO ---
const int zonaMorta = 70;        
const int velocidadeBase = 200;  
const int velocidadeVert = 230;  

// =======================================================
// --- LEITURA ESTÁVEL DO ADC (MÉDIA DE 16 AMOSTRAS) ---
// =======================================================
int lerBPW34(int pino) {
  long soma = 0;
  for (int i = 0; i < 16; i++) {
    soma += analogRead(pino);
  }
  return (int)(soma / 16);
}

// =======================================================
// --- FUNÇÃO DE NORMALIZAÇÃO DO MPU6050 ---
// =======================================================
float normalizarAnguloY(float leituraY) {
  if (leituraY <= -100.0 && leituraY >= -180.0) return abs(-100.0 - leituraY); 
  else if (leituraY <= 180.0 && leituraY >= 100.0) return 80.0 + (180.0 - leituraY); 
  else if (leituraY > -100.0 && leituraY < 0.0) return 0.0; 
  else if (leituraY < 100.0 && leituraY >= 0.0) return 160.0; 
  return -1; 
}

// =======================================================
// --- DESENHO DA INTERFACE FIXA DO DISPLAY ---
// =======================================================
void desenharInterfaceFixa() {
  tft.fillScreen(ST77XX_BLACK);
  
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(2);
  tft.setCursor(15, 6);
  tft.print("TRACKER SOLAR");
  tft.drawFastHLine(0, 26, 240, ST77XX_WHITE);

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(10, 32);
  tft.print("FOTODIODOS BPW34 (POSICAO / PINO)");

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10, 48);  tft.print("Cima Esq  (P36):");
  tft.setCursor(10, 66);  tft.print("Cima Dir  (P39):");
  tft.setCursor(10, 84);  tft.print("Baixo Esq (P35):");
  tft.setCursor(10, 102); tft.print("Baixo Dir (P34):");

  tft.drawFastHLine(0, 118, 240, ST77XX_WHITE);

  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(10, 124);
  tft.print("TELEMETRIA E GERACAO");

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(10, 142); tft.print("Temp (P5):");
  tft.setCursor(10, 164); tft.print("Corrente:");
  tft.setCursor(10, 186); tft.print("Potencia:");

  tft.drawFastHLine(0, 206, 240, ST77XX_WHITE);

  tft.setCursor(10, 218); tft.print("Estado:");
}

// =======================================================
// --- FUNÇÃO DE ENVIO PARA O GOOGLE SHEETS ---
// =======================================================
void enviarDadosSheets(float tensao, float corrente, float potencia, float temp) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[SHEETS] Wi-Fi desconectado. Tentando reconectar...");
    WiFi.reconnect();
    return;
  }

  // Pausa os motores durante a requisição HTTPS (~1.5s) para evitar movimento sem controle
  pararMotores();

  WiFiClientSecure client;
  client.setInsecure(); // Ignora verificação de certificado SSL

  HTTPClient http;
  // Monta a URL com ponto decimal padrão exigido pelo Number() do Apps Script
  String url = String(GOOGLE_SCRIPT_URL) +
               "?tensao="   + String(tensao, 2) +
               "&corrente=" + String(corrente, 1) +
               "&potencia=" + String(potencia, 1) +
               "&temp="     + String(temp, 1);

  Serial.println("[SHEETS] Enviando leitura para a planilha...");
  
  http.setTimeout(5000);
  // Obrigatório: Google Apps Script redireciona (HTTP 302) antes de entregar o "OK"
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

  if (http.begin(client, url)) {
    int httpCode = http.GET();
    if (httpCode > 0) {
      String resposta = http.getString();
      Serial.printf("[SHEETS] HTTP %d | Resposta: %s\n", httpCode, resposta.c_str());
    } else {
      Serial.printf("[SHEETS] Falha na requisicao: %s\n", http.errorToString(httpCode).c_str());
    }
    http.end();
  } else {
    Serial.println("[SHEETS] Nao foi possivel iniciar conexao HTTPS.");
  }
}

void setup() {
  Serial.begin(115200);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pinMode(pinENA, OUTPUT); pinMode(pinIN1, OUTPUT); pinMode(pinIN2, OUTPUT);
  pinMode(pinENB, OUTPUT); pinMode(pinIN3, OUTPUT); pinMode(pinIN4, OUTPUT);

  pinMode(pinLimiteCima, INPUT_PULLUP);
  pinMode(pinLimiteBaixo, INPUT_PULLUP);

  pararMotores();

  Wire.begin(); 
  
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); 
  Wire.write(0);    
  Wire.endTransmission(true);

  sensorTemp.begin();

  if (!ina219.begin()) {
    Serial.println("Falha ao encontrar o chip INA219");
  }

  // Inicializa o Display ST7789 (Sem usar setRotation!)
  tft.init(240, 240);
  desenharInterfaceFixa();

  // Conecta ao Wi-Fi (com limite de 10 segundos para não travar o rastreador caso esteja sem internet)
  Serial.printf("Conectando ao Wi-Fi: %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long inicioWifi = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - inicioWifi < 10000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi Conectado! IP: " + WiFi.localIP().toString());
  } else {
    Serial.println("\n[AVISO] Sem Wi-Fi no momento. O rastreador operara offline e tentara reconectar depois.");
  }
}

void loop() {
  // 1. LER O MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); 
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6, true); 

  AcX = Wire.read()<<8 | Wire.read();
  AcY = Wire.read()<<8 | Wire.read();
  AcZ = Wire.read()<<8 | Wire.read();
  
  anguloY = atan2(AcX, AcZ) * (180.0 / PI); 
  float anguloNormalizado = normalizarAnguloY(anguloY);

  // 2. LER OS FOTODIODOS COM FILTRO DE 16 AMOSTRAS
  int rawCE = lerBPW34(pinCimaEsq);
  int rawCD = lerBPW34(pinCimaDir);
  int rawBE = lerBPW34(pinBaixoEsq);
  int rawBD = lerBPW34(pinBaixoDir);

  // Comando 'C' no Monitor Serial para calibração solar
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'c' || cmd == 'C') {
      float mediaSol = (rawCE + rawCD + rawBE + rawBD) / 4.0;
      if (rawCE > 80 && rawCD > 80 && rawBE > 80 && rawBD > 80) {
        fatorCE = mediaSol / (float)rawCE;
        fatorCD = mediaSol / (float)rawCD;
        fatorBE = mediaSol / (float)rawBE;
        fatorBD = mediaSol / (float)rawBD;
        Serial.println("\n*** CALIBRACAO (800 OHMS) APLICADA COM SUCESSO! ***");
        Serial.printf("float fatorCE = %.3f;\n", fatorCE);
        Serial.printf("float fatorCD = %.3f;\n", fatorCD);
        Serial.printf("float fatorBE = %.3f;\n", fatorBE);
        Serial.printf("float fatorBD = %.3f;\n\n", fatorBD);
      } else {
        Serial.println("\n[ERRO] Leituras muito baixas para calibrar!");
      }
    }
  }

  int maiorBruto = max(max(rawCE, rawCD), max(rawBE, rawBD));
  float ganhoAtivo = (maiorBruto < LIMIAR_NUVEM) ? GANHO_NUVEM : GANHO_SOL;

  int valCimaEsq  = constrain((int)(rawCE * fatorCE * ganhoAtivo), 0, 4095);
  int valCimaDir  = constrain((int)(rawCD * fatorCD * ganhoAtivo), 0, 4095);
  int valBaixoEsq = constrain((int)(rawBE * fatorBE * ganhoAtivo), 0, 4095);
  int valBaixoDir = constrain((int)(rawBD * fatorBD * ganhoAtivo), 0, 4095);

  int mediaCima  = (valCimaEsq + valCimaDir) / 2;
  int mediaBaixo = (valBaixoEsq + valBaixoDir) / 2;
  int mediaEsq   = (valCimaEsq + valBaixoEsq) / 2;
  int mediaDir   = (valCimaDir + valBaixoDir) / 2;
  
  int picoLuzAcima  = max(valCimaEsq, valCimaDir);
  int picoLuzAbaixo = max(valBaixoEsq, valBaixoDir);
  int luzGeral      = max(picoLuzAcima, picoLuzAbaixo);

  // 3. LER OS SENSORES FÍSICOS DE FIM DE CURSO
  bool noLimiteCima  = (digitalRead(pinLimiteCima) == LOW);
  bool noLimiteBaixo = (digitalRead(pinLimiteBaixo) == LOW);

  // =======================================================
  // 4. MÁQUINA DE ESTADOS E CONTROLE PRINCIPAL
  // =======================================================
  if (luzGeral < LIMITE_ESCURO) {
    if (!contandoEscuro) {
      inicioEscuro = millis();
      contandoEscuro = true;
    } 
    
    if (millis() - inicioEscuro >= TEMPO_ESPERA) {
      pararBase(); 
      
      if (!repousoAtingido) {
        if (anguloNormalizado != -1) {
          
          if (modoRepouso == 0) {
            if (anguloNormalizado >= 90.0 && anguloNormalizado <= 160.0) {
              modoRepouso = 1; 
              inicioMovimentoDescanso = millis();
            } else if (anguloNormalizado >= 0.0 && anguloNormalizado <= 60.0) {
              modoRepouso = 2; 
              inicioMovimentoDescanso = millis();
            } else {
              pararVertical();
              repousoAtingido = true;
            }
          }

          if ((modoRepouso == 1 || modoRepouso == 2) && (millis() - inicioMovimentoDescanso >= TIMEOUT_MOTOR)) {
             pararMotores();
             repousoAtingido = true; 
             Serial.println("\n[ALERTA] TIMEOUT: Motor travado no descanso!\n");
          }
          else if (modoRepouso == 1) {
            if (anguloNormalizado > 10.0) {
              if (!noLimiteCima) moverVerticalCima(); 
              else { pararVertical(); repousoAtingido = true; }
            } else {
              pararVertical();
              repousoAtingido = true;
            }
          } 
          else if (modoRepouso == 2) {
            if (anguloNormalizado < 140.0) {
              if (!noLimiteBaixo) moverVerticalBaixo(); 
              else { pararVertical(); repousoAtingido = true; }
            } else {
              pararVertical();
              repousoAtingido = true;
            }
          }
        } else {
          pararVertical();
        }
      } else {
        pararMotores();
      }
    } else {
      executarRastreamentoDiario(mediaCima, mediaBaixo, mediaEsq, mediaDir, noLimiteCima, noLimiteBaixo);
    }
  } else {
    contandoEscuro = false;  
    repousoAtingido = false; 
    modoRepouso = 0; 

    executarRastreamentoDiario(mediaCima, mediaBaixo, mediaEsq, mediaDir, noLimiteCima, noLimiteBaixo);
  }

  // =======================================================
  // 5. ATUALIZAÇÃO DO DISPLAY E SERIAL (A cada 1 segundo)
  // =======================================================
  if (millis() - ultimoPrint >= 1000) {
    ultimoPrint = millis();

    sensorTemp.requestTemperatures();
    temperaturaAtual = sensorTemp.getTempCByIndex(0);
    tensaoAtual      = ina219.getBusVoltage_V();
    correnteAtual    = ina219.getCurrent_mA();
    potenciaAtual    = ina219.getPower_mW();

    // --- ATUALIZA OS 4 FOTODIODOS NO DISPLAY ---
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_GREEN);

    if (abs(valCimaEsq - lastCE) > 5) {
      tft.fillRect(130, 44, 100, 16, ST77XX_BLACK);
      tft.setCursor(130, 44);
      tft.print(valCimaEsq);
      lastCE = valCimaEsq;
    }
    if (abs(valCimaDir - lastCD) > 5) {
      tft.fillRect(130, 62, 100, 16, ST77XX_BLACK);
      tft.setCursor(130, 62);
      tft.print(valCimaDir);
      lastCD = valCimaDir;
    }
    if (abs(valBaixoEsq - lastBE) > 5) {
      tft.fillRect(130, 80, 100, 16, ST77XX_BLACK);
      tft.setCursor(130, 80);
      tft.print(valBaixoEsq);
      lastBE = valBaixoEsq;
    }
    if (abs(valBaixoDir - lastBD) > 5) {
      tft.fillRect(130, 98, 100, 16, ST77XX_BLACK);
      tft.setCursor(130, 98);
      tft.print(valBaixoDir);
      lastBD = valBaixoDir;
    }

    // --- ATUALIZA TEMPERATURA, CORRENTE E POTÊNCIA ---
    if (abs(temperaturaAtual - lastTemp) > 0.2) {
      tft.fillRect(95, 138, 140, 16, ST77XX_BLACK);
      tft.setCursor(95, 138);
      tft.setTextColor(ST77XX_YELLOW);
      tft.print(temperaturaAtual, 1);
      tft.print(" C");
      lastTemp = temperaturaAtual;
    }

    if (abs(correnteAtual - lastCorrente) > 1.0) {
      tft.fillRect(95, 160, 140, 16, ST77XX_BLACK);
      tft.setCursor(95, 160);
      tft.setTextColor(ST77XX_CYAN);
      tft.print(correnteAtual, 1);
      tft.print(" mA");
      lastCorrente = correnteAtual;
    }

    if (abs(potenciaAtual - lastPotencia) > 2.0) {
      tft.fillRect(95, 182, 140, 16, ST77XX_BLACK);
      tft.setCursor(95, 182);
      tft.setTextColor(ST77XX_MAGENTA);
      tft.print(potenciaAtual, 1);
      tft.print(" mW");
      lastPotencia = potenciaAtual;
    }

    // --- ATUALIZA STATUS DO DESCANSO NO RODAPÉ ---
    if (modoRepouso != lastModo) {
      tft.fillRect(60, 214, 175, 16, ST77XX_BLACK);
      tft.setCursor(60, 214);
      tft.setTextSize(1);
      if (modoRepouso == 0) {
        tft.setTextColor(ST77XX_WHITE);
        tft.print("Rastreando (Dia)");
      } else if (modoRepouso == 1) {
        tft.setTextColor(ST77XX_RED);
        tft.print("Descanso: Indo p/ 10g");
      } else if (modoRepouso == 2) {
        tft.setTextColor(ST77XX_RED);
        tft.print("Descanso: Indo p/ 140g");
      }
      lastModo = modoRepouso;
    }

    // --- MANTÉM O LOG NO MONITOR SERIAL ---
    Serial.println("\n=============================================");
    Serial.printf("BRUTO     | CE(P36): %d | CD(P39): %d | BE(P35): %d | BD(P34): %d\n", rawCE, rawCD, rawBE, rawBD);
    Serial.printf("CALIBRADO | CE(P36): %d | CD(P39): %d | BE(P35): %d | BD(P34): %d | Ganho: %.1fx\n", valCimaEsq, valCimaDir, valBaixoEsq, valBaixoDir, ganhoAtivo);
    Serial.printf("Temp(P5): %.1f C | Tensao: %.2f V | Corrente: %.1f mA | Potencia: %.1f mW\n", temperaturaAtual, tensaoAtual, correnteAtual, potenciaAtual);
    Serial.printf("Angulo Norm: %.1f | Modo Repouso: %d | Concluido: %s\n", anguloNormalizado, modoRepouso, repousoAtingido ? "SIM" : "NAO");
    Serial.println("=============================================");
  }

  // =======================================================
  // 6. ENVIO PERIÓDICO PARA O GOOGLE SHEETS (A cada 1 minuto)
  // =======================================================
  if (millis() - ultimoEnvioSheets >= INTERVALO_ENVIO_SHEETS) {
    ultimoEnvioSheets = millis();
    enviarDadosSheets(tensaoAtual, correnteAtual, potenciaAtual, temperaturaAtual);
  }

  delay(50);
}

// =======================================================
// === FUNÇÃO DE RASTREAMENTO ===
// =======================================================
void executarRastreamentoDiario(int mediaCima, int mediaBaixo, int mediaEsq, int mediaDir, bool noLimiteCima, bool noLimiteBaixo) {
  int difVertical = mediaCima - mediaBaixo;
  if (abs(difVertical) > zonaMorta) {
    if (mediaCima > mediaBaixo) {
      if (!noLimiteCima) moverVerticalCima();
      else pararVertical();
    } else {
      if (!noLimiteBaixo) moverVerticalBaixo();
      else pararVertical();
    }
  } else {
    pararVertical();
  }

  int difHorizontal = mediaEsq - mediaDir;
  if (abs(difHorizontal) > zonaMorta) {
    if (mediaEsq > mediaDir) moverBaseEsquerda();
    else moverBaseDireita();
  } else {
    pararBase();
  }
}

// =======================================================
// === FUNÇÕES DE MOVIMENTO ===
// =======================================================
void moverVerticalCima() {
  digitalWrite(pinIN1, LOW); digitalWrite(pinIN2, HIGH); analogWrite(pinENA, velocidadeVert);
}
void moverVerticalBaixo() {
  digitalWrite(pinIN1, HIGH); digitalWrite(pinIN2, LOW); analogWrite(pinENA, velocidadeVert);
}
void pararVertical() {
  digitalWrite(pinIN1, LOW); digitalWrite(pinIN2, LOW); analogWrite(pinENA, 0);
}
void moverBaseEsquerda() {
  digitalWrite(pinIN3, HIGH); digitalWrite(pinIN4, LOW); analogWrite(pinENB, velocidadeBase);
}
void moverBaseDireita() {
  digitalWrite(pinIN3, LOW); digitalWrite(pinIN4, HIGH); analogWrite(pinENB, velocidadeBase);
}
void pararBase() {
  digitalWrite(pinIN3, LOW); digitalWrite(pinIN4, LOW); analogWrite(pinENB, 0);
}
void pararMotores() {
  pararBase(); pararVertical();
}