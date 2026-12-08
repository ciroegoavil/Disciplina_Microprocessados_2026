# Monitor Térmico de Máquinas em Data Centers

Monitor de baixo custo que mede, **sem contato**, a temperatura de superfície de um equipamento com o sensor infravermelho **TMP006**, classifica a condição térmica em quatro níveis em um **ESP32** e sinaliza o resultado no local (LCD 16×2, LED e três buzzers) e à distância (painel web e robô do Telegram).

Projeto final da disciplina **Sistemas Microprocessados (DAE01228)** do curso de Engenharia Elétrica da Universidade Federal de Rondônia (UNIR), 2026.

- **Autor:** Vitor Lima Calzolari
- **Orientador:** Prof. Dr. Ciro J. Egoavil Montero

O artigo completo, com a fundamentação, a metodologia e os resultados, foi entregue pelo SIGAA junto com estes arquivos.

![Painel web durante a operação contínua](docs/painel.png)

## Como funciona

| Nível | Faixa (média móvel) | Sinalização local |
|---|---|---|
| 1 – abaixo do recomendado | abaixo de 18 °C | 2 bipes curtos a cada 5 s, LED piscando |
| 2 – estável | 18 a 30 °C | silêncio, LED apagado |
| 3 – acima do recomendado | 30 a 35 °C | 1 bipe a cada 5 s, LED piscando |
| 4 – muito acima | acima de 35 °C | 3 buzzers em sirene, LED aceso e alerta no Telegram |
| 0 – falha no sensor | — | 1 bipe curto a cada 5 s |

- Leitura a cada 1 s, média móvel de 5 amostras e histerese de 0,5 °C.
- Botão tratado por interrupção: silencia o alarme por 15 s.
- O alarme local roda no núcleo 1 do ESP32 e a rede no núcleo 0 (FreeRTOS), então o alarme funciona mesmo sem Wi-Fi.
- O servidor em Python busca as leituras no ESP32 a cada 5 s, guarda tudo em SQLite e publica o painel em `http://localhost:8080`.

## Estrutura do repositório

```
monitor-termico-datacenter/
├── firmware/
│   ├── esp32-v4.1/MonitorTermico_v4/      versão final (somente ESP32)
│   │   ├── MonitorTermico_v4.ino
│   │   └── segredos_modelo.h             modelo das credenciais
│   ├── esp32-v2.1-hibrido/MonitorTermico_v21/   ESP32 da arquitetura com o PIC
│   │   ├── MonitorTermico_v21.ino
│   │   └── segredos_modelo.h
│   └── pic16f877a-rev3/
│       └── main.c                         firmware do PIC16F877A (MPLAB XC8)
├── servidor/
│   ├── servidor.py                        coleta, SQLite, painel e robô do Telegram
│   ├── config_modelo.json                 modelo da configuração
│   └── painel/
│       ├── index.html                     página do painel
│       └── chart.umd.min.js               Chart.js 4.6.3 (licença MIT)
└── docs/
    ├── esquematico_esp32.pdf / .png       esquema elétrico da versão final
    ├── painel.png                         captura do painel web
    └── termovisora_mtv120.png             imagem da comparação com a câmera termográfica
```

## Credenciais (importante)

Os arquivos com senha e token **não** fazem parte do repositório. Use os modelos:

| Modelo | Copie para | O que preencher |
|---|---|---|
| `firmware/.../segredos_modelo.h` | `segredos.h` (mesma pasta do `.ino`) | rede Wi-Fi de 2,4 GHz, token e chat_id do Telegram |
| `servidor/config_modelo.json` | `config.json` (mesma pasta do `servidor.py`) | IP do ESP32 e, se quiser, o token e o chat_id do Telegram |

Os arquivos `segredos.h` e `config.json` estão no `.gitignore` para não serem enviados ao GitHub por engano.

## Versão final (ESP32)

**Hardware:** ESP32 DevKit V1 (30 pinos), TMP006, LCD 16×2 com módulo I²C PCF8574, conversor de nível BSS138, 3 buzzers passivos 12085 com transistores BC337 e diodos 1N4148, LED, botão e fonte de 5 V. O esquema completo está em [`docs/esquematico_esp32.pdf`](docs/esquematico_esp32.pdf).

| Pino do ESP32 | Ligação |
|---|---|
| GPIO21 / GPIO22 | SDA / SCL do TMP006 (3,3 V) |
| GPIO19 / GPIO18 | SDA / SCL do LCD, via conversor BSS138 |
| GPIO25, 26, 27 | buzzers 1, 2 e 3 (base dos BC337) |
| GPIO33 | LED (resistor de 330 Ω) |
| GPIO32 | botão para o GND (com capacitor de 100 nF) |

**Gravação:**
1. Instale o **Arduino IDE 2** e, no Gerenciador de Placas, o pacote **esp32** (Espressif).
2. Abra a pasta `firmware/esp32-v4.1/MonitorTermico_v4`.
3. Copie `segredos_modelo.h` para `segredos.h` e preencha.
4. Escolha a placa **ESP32 Dev Module**, a porta COM do ESP32 e clique em **Carregar**.

Não é preciso instalar bibliotecas: o TMP006 e o LCD são acessados direto pelos registradores.

**Testes pelo Monitor Serial** (115200 baud, "Nova linha"): `sim 31.5` simula 31,5 °C, `real` volta ao sensor, `ip` mostra o endereço, `tg` envia uma mensagem de teste e `wifi NOME|SENHA` troca de rede.

## Servidor e painel web

Usa só a biblioteca padrão do Python 3.8 ou mais novo (não precisa de `pip`).

1. Copie `servidor/config_modelo.json` para `servidor/config.json`.
2. Em `esp_endereco`, coloque o IP que aparece no LCD do ESP32.
3. No terminal (no Windows, o Prompt de Comando), dentro da pasta `servidor`:
   ```
   python servidor.py
   ```
4. Abra `http://localhost:8080` no navegador. Pelo celular, na mesma rede, use o IP do computador.

O banco `monitor.db` é criado automaticamente na pasta do servidor.

## Telegram

1. No Telegram, converse com o **@BotFather**, crie um robô com `/newbot` e copie o token.
2. Coloque o token em `TG_TOKEN` (no `segredos.h`) e em `telegram_token` (no `config.json`).
3. Com o servidor rodando, mande `/start` para o seu robô: ele responde com o seu `chat_id`, que vai em `TG_CHAT_ID` e em `telegram_chat_id`.

Os alertas do nível 4 saem direto do ESP32. O servidor responde aos comandos `/status`, `/hoje` e `/ajuda`.

## Arquitetura híbrida (PIC16F877A + ESP32)

Primeira versão do projeto, validada em simulação no Proteus 8. O ESP32 lê o TMP006 e envia a temperatura ao PIC pela UART (9600 bit/s, 8N1), e o PIC aciona o LCD, os buzzers, o LED e o botão.

- `firmware/pic16f877a-rev3/main.c`: compile no **MPLAB** com o compilador **XC8** para o PIC16F877A (cristal de 4 MHz, modo XT) e grave com o **PICkit 3**.
- `firmware/esp32-v2.1-hibrido`: versão 2.1 do ESP32 para essa arquitetura. Precisa das bibliotecas **Adafruit TMP006** e **Adafruit BusIO** (instale pelo Gerenciador de Bibliotecas do Arduino IDE).

Cada versão do firmware do PIC conversa apenas com a versão correspondente do ESP32; a tabela de versões do protocolo está no artigo.

## Calibração

O TMP006 foi comparado com a câmera termográfica Minipa MTV-120: em um ponto de 39,7 °C na câmera, o sensor indicou 41,4 °C. O ajuste do coeficiente S0 de 6,4e-14 para cerca de 7,2e-14 elimina esse desvio. Para aplicá-lo, troque a constante `6.4e-14` no cálculo de `S` do `MonitorTermico_v4.ino`.

![Imagem da câmera termográfica](docs/termovisora_mtv120.png)
