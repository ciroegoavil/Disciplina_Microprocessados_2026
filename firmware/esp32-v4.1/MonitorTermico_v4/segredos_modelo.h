// =====================================================================
// segredos_modelo.h -- modelo do arquivo segredos.h
// Copie este arquivo para segredos.h, na MESMA pasta do
// MonitorTermico_v4.ino, e preencha os dados da sua rede e do seu bot.
// NAO publique o segredos.h preenchido (ele esta no .gitignore):
// com o token, qualquer pessoa consegue falar pelo seu bot.
// =====================================================================
#pragma once

// ---- Wi-Fi (rede de 2,4 GHz; o ESP32 nao conecta em 5 GHz) ----------
// Deixe "NOME_DA_REDE" para usar o monitor sem Wi-Fi.
#define WIFI_SSID      "NOME_DA_REDE"
#define WIFI_SENHA     "SENHA_DA_REDE"

// ---- Telegram (veja o README) --------------------------------
// Deixe vazio ("") para nao enviar mensagens.
#define TG_TOKEN       ""          // ex.: "123456789:AAH..." (do @BotFather)
#define TG_CHAT_ID     ""          // ex.: "987654321" (o bot informa no /start)

// ---- identificacao --------------------------------------------------
#define DISPOSITIVO    "monitor1"                       // nome curto
#define ALVO           "Saida de ar do rack 1"          // o que esta sendo medido
