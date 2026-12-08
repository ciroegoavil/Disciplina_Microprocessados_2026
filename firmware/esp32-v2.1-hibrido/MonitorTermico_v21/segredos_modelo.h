// =====================================================================
// segredos_modelo.h -- modelo do arquivo segredos.h (Monitor Termico v2.1)
// =====================================================================
// Copie este arquivo para segredos.h, na MESMA pasta do
// MonitorTermico_v21.ino, e preencha os campos abaixo (veja o README).
// NAO publique o segredos.h preenchido (ele esta no .gitignore): quem
// tiver os tokens consegue escrever no seu banco e falar pelo seu bot.
// =====================================================================
#pragma once

// ---- Wi-Fi (rede de 2,4 GHz; o ESP32 nao conecta em 5 GHz) ----------
#define WIFI_SSID      "NOME_DA_REDE"
#define WIFI_SENHA     "SENHA_DA_REDE"

// ---- InfluxDB Cloud  -------------------------------
// URL da regiao escolhida, SEM barra no final. Exemplo:
//   "https://us-east-1-1.aws.cloud2.influxdata.com"
#define INFLUX_URL     "https://us-east-1-1.aws.cloud2.influxdata.com"
#define INFLUX_ORG     "minha-org"            // nome da organizacao
#define INFLUX_BUCKET  "monitor_termico"      // nome do bucket (sem espacos)
#define INFLUX_TOKEN   "COLE_AQUI_O_TOKEN_DE_ESCRITA"

// ---- Telegram  -------------------------------------
#define TG_TOKEN       "123456789:COLE_AQUI_O_TOKEN_DO_BOT"
#define TG_CHAT_ID     "123456789"            // seu chat_id (numero)

// ---- identificacao e fuso -------------------------------------------
#define DISPOSITIVO    "monitor1"             // aparece no banco e nos avisos
#define FUSO_POSIX     "<-04>4"               // Porto Velho / Cuiaba (UTC-4)
