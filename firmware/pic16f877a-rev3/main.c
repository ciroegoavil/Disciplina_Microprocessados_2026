/*
 * ============================================================================
 *  Monitor Termico de Servidores - firmware do PIC16F877A
 *  Esquematico: revisao 3 (PIC + ESP32 DevKit V1 + TMP006 + LCD 16x2 I2C)
 *  Vitor Lima Calzolari - UNIR - Sistemas Microprocessados
 *
 *  Compilador : MPLAB XC8 v2.x (ambiente MPLAB 8.5), dispositivo PIC16F877A
 *  Clock      : cristal de 4 MHz (Y1, C1/C2 = 22 pF) -> ciclo de 1 us
 * ----------------------------------------------------------------------------
 *  Ligacoes (conforme o esquematico)
 *    RC0 (15) -> R2 -> Q1 -> BZ1        RD0 (19) -> R11 -> Q3 -> BZ2
 *    RD1 (20) -> R12 -> Q4 -> BZ3       RC1 (16) -> R3  -> LED D2
 *    RB0/INT (33) <- SW1 (ativo em 0, pull-up R4, filtro C3)
 *    RC3/SCL (18), RC4/SDA (23) -> LCD 16x2 com PCF8574 (I2C, 100 kHz)
 *    RC6/TX (25) -> R5/R6 -> GPIO16 (RX2) do ESP32
 *    RC7/RX (26) <- Q2 <- GPIO17 (TX2) do ESP32
 * ----------------------------------------------------------------------------
 *  Protocolo UART: 9600 bps, 8N1
 *    ESP32 -> PIC : uma linha por leitura do TMP006, por exemplo
 *                   "T=31.25\n"  (tambem aceita "31.25\n", ponto ou virgula)
 *    PIC -> ESP32 : "E=<n>\n" sempre que o estado muda
 *                   0 sem dados | 1 abaixo | 2 estavel | 3 acima
 *                   4 muito acima | 5 interrupcao (alarme silenciado)
 * ----------------------------------------------------------------------------
 *  Comportamento
 *    abaixo do recomendado (< 18 C) : sem alarme
 *    estavel     (18 C a 30 C)      : sem alarme
 *    acima       (30 C a 35 C)      : bipe de 200 ms a cada 5 s, LED piscando
 *    muito acima (>= 35 C)          : buzzers continuos, LED aceso
 *    botao SW1 com alarme ativo     : silencia por 15 s (LED apagado); depois
 *                                     disso o alarme volta se ainda estiver quente
 *    sem leitura por 10 s           : "Aguardando ESP32", alarme desligado
 *  Para descer de nivel a temperatura precisa cair 0,5 C abaixo do limite
 *  (histerese), evitando que o alarme fique ligando e desligando.
 * ============================================================================
 */
#include <xc.h>
#include <stdint.h>

/* ---------------------------- bits de configuracao ------------------------ */
#pragma config FOSC = XT        /* cristal de 4 MHz                          */
#pragma config WDTE = OFF       /* watchdog desligado                        */
#pragma config PWRTE = ON       /* power-up timer                            */
#pragma config BOREN = ON       /* brown-out reset                           */
#pragma config LVP = OFF        /* RB3 como E/S comum (sem gravacao em baixa)*/
#pragma config CPD = OFF
#pragma config WRT = OFF
#pragma config CP = OFF

#define _XTAL_FREQ 4000000UL

/* ------------------------------- parametros ------------------------------- */
/* temperaturas em decimos de grau Celsius */
#define T_BAIXO        180      /* abaixo disto: "abaixo do recomendado"     */
#define T_ACIMA        300      /* a partir disto: "acima do recomendado"    */
#define T_MUITO        350      /* a partir disto: "muito acima"             */
#define HISTERESE        5      /* 0,5 C para descer de nivel                */

/* tempos em ticks de 10 ms (Timer2) */
#define SILENCIO_TICKS  1500u   /* 15 s de silencio apos o botao             */
#define TIMEOUT_TICKS   1000u   /* 10 s sem leitura -> sem dados             */
#define BIP_PERIODO      500u   /* um bipe a cada 5 s                        */
#define BIP_DURACAO       20u   /* bipe de 200 ms                            */
#define LED_MEIO_PER      50u   /* LED troca a cada 0,5 s (pisca a 1 Hz)     */
#define DEBOUNCE_TICKS    30u   /* 300 ms entre dois toques no botao         */
#define LCD_PERIODO       25u   /* LCD atualizado a cada 250 ms              */

#define LCD_ADDR       0x27     /* troque para 0x3F se o modulo for PCF8574A */

/* --------------------------------- pinos ---------------------------------- */
#define BZ1  PORTCbits.RC0
#define BZ2  PORTDbits.RD0
#define BZ3  PORTDbits.RD1
#define LED  PORTCbits.RC1

/* ------------------------------ estados/modos ----------------------------- */
enum { E_SEM_DADOS = 0, E_BAIXO, E_ESTAVEL, E_ACIMA, E_MUITO, E_INTERRUPCAO };
enum { M_DESLIGADO = 0, M_BIP, M_CONTINUO };

/* ------------------------- variaveis com a ISR ---------------------------- */
static volatile uint16_t ticks;         /* contador livre de 10 ms           */
static volatile uint16_t fase;          /* fase do padrao de bipe/LED        */
static volatile uint8_t  modo = M_DESLIGADO;
static volatile uint16_t silencio;      /* ticks restantes de silencio       */
static volatile uint8_t  botao_evento;
static volatile uint16_t ult_botao;

#define RX_TAM 16
static volatile char     rx_buf[RX_TAM];
static volatile uint8_t  rx_idx;
static volatile char     rx_linha[RX_TAM];
static volatile uint8_t  rx_pronta;

/* ============================== interrupcoes ============================== */
void __interrupt() isr(void)
{
    /* --- Timer2: base de tempo de 10 ms, aciona buzzers e LED --- */
    if (PIR1bits.TMR2IF) {
        uint8_t bz = 0, led = 0;
        PIR1bits.TMR2IF = 0;
        ticks++;
        if (silencio) silencio--;
        if (++fase >= BIP_PERIODO) fase = 0;

        if (modo == M_BIP) {
            bz  = (fase < BIP_DURACAO);
            led = (((fase / LED_MEIO_PER) & 1u) == 0u);
        } else if (modo == M_CONTINUO) {
            bz  = 1;
            led = 1;
        }
        BZ1 = bz;               /* os tres buzzers tocam juntos */
        BZ2 = bz;
        BZ3 = bz;
        LED = led;
    }

    /* --- RB0/INT: botao SW1 (borda de descida) --- */
    if (INTCONbits.INTE && INTCONbits.INTF) {
        INTCONbits.INTF = 0;
        if ((uint16_t)(ticks - ult_botao) > DEBOUNCE_TICKS) {
            botao_evento = 1;
            ult_botao = ticks;
        }
    }

    /* --- USART: recebe as linhas do ESP32 --- */
    if (PIR1bits.RCIF) {
        char c;
        if (RCSTAbits.OERR) {           /* estouro: reinicia a recepcao */
            RCSTAbits.CREN = 0;
            RCSTAbits.CREN = 1;
        }
        c = RCREG;
        if (c == '\n' || c == '\r') {
            if (rx_idx > 0u && !rx_pronta) {
                uint8_t i;
                for (i = 0; i < rx_idx; i++) rx_linha[i] = rx_buf[i];
                rx_linha[rx_idx] = '\0';
                rx_pronta = 1;
            }
            rx_idx = 0;
        } else if (rx_idx < (RX_TAM - 1u)) {
            rx_buf[rx_idx++] = c;
        } else {
            rx_idx = 0;                 /* linha longa demais: descarta */
        }
    }
}

/* ===================== leitura atomica de 16 bits ========================= */
static uint16_t agora(void)
{
    uint16_t v;
    INTCONbits.GIE = 0;
    v = ticks;
    INTCONbits.GIE = 1;
    return v;
}

static uint16_t le_silencio(void)
{
    uint16_t v;
    INTCONbits.GIE = 0;
    v = silencio;
    INTCONbits.GIE = 1;
    return v;
}

static void grava_silencio(uint16_t v)
{
    INTCONbits.GIE = 0;
    silencio = v;
    INTCONbits.GIE = 1;
}

static void muda_modo(uint8_t m)
{
    INTCONbits.GIE = 0;
    modo = m;
    fase = 0;                           /* o primeiro bipe sai na hora */
    INTCONbits.GIE = 1;
}

/* ================================= USART ================================== */
static void uart_init(void)
{
    SPBRG = 25;                         /* 4 MHz, BRGH = 1 -> 9615 bps (0,16 %) */
    TXSTA = 0x24;                       /* TXEN = 1, BRGH = 1, assincrono       */
    RCSTA = 0x90;                       /* SPEN = 1, CREN = 1                   */
    PIE1bits.RCIE = 1;
}

static void uart_tx(char c)
{
    while (!PIR1bits.TXIF) { }
    TXREG = c;
}

static void envia_estado(uint8_t e)
{
    uart_tx('E');
    uart_tx('=');
    uart_tx((char)('0' + e));
    uart_tx('\n');
}

/* ============================ I2C (MSSP mestre) =========================== */
static void i2c_init(void)
{
    SSPSTAT = 0x80;                     /* slew rate desligado (100 kHz)    */
    SSPADD  = (uint8_t)(_XTAL_FREQ / (4UL * 100000UL) - 1UL);   /* = 9     */
    SSPCON2 = 0x00;
    SSPCON  = 0x28;                     /* SSPEN = 1, I2C mestre            */
}

static void i2c_espera(void)
{
    while ((SSPCON2 & 0x1F) || (SSPSTAT & 0x04)) { }
}

static void i2c_start(void)
{
    i2c_espera();
    SSPCON2bits.SEN = 1;
}

static void i2c_stop(void)
{
    i2c_espera();
    SSPCON2bits.PEN = 1;
}

static void i2c_escreve(uint8_t d)
{
    i2c_espera();
    SSPBUF = d;
}

/* ===================== LCD 16x2 via PCF8574 (4 bits) ======================
 * Mapeamento do modulo comum: P0 = RS, P1 = RW, P2 = EN, P3 = luz de fundo,
 * P4..P7 = D4..D7.
 */
#define LCD_RS  0x01u
#define LCD_EN  0x04u
#define LCD_BL  0x08u

static void lcd_meio_byte(uint8_t nib)      /* usado so na inicializacao */
{
    uint8_t d = (uint8_t)((nib & 0xF0u) | LCD_BL);
    i2c_start();
    i2c_escreve((uint8_t)(LCD_ADDR << 1));
    i2c_escreve(d | LCD_EN);
    i2c_escreve(d);
    i2c_stop();
}

static void lcd_envia(uint8_t v, uint8_t rs)
{
    uint8_t hi = (uint8_t)((v & 0xF0u) | LCD_BL | rs);
    uint8_t lo = (uint8_t)((uint8_t)(v << 4) | LCD_BL | rs);
    i2c_start();
    i2c_escreve((uint8_t)(LCD_ADDR << 1));
    i2c_escreve(hi | LCD_EN);
    i2c_escreve(hi);
    i2c_escreve(lo | LCD_EN);
    i2c_escreve(lo);
    i2c_stop();
}

static void lcd_cmd(uint8_t c)
{
    lcd_envia(c, 0);
    if (c < 4u) __delay_ms(2);          /* limpar / home sao lentos */
    else        __delay_us(50);
}

static void lcd_init(void)
{
    __delay_ms(50);
    lcd_meio_byte(0x30); __delay_ms(5);
    lcd_meio_byte(0x30); __delay_us(150);
    lcd_meio_byte(0x30); __delay_us(150);
    lcd_meio_byte(0x20); __delay_us(150);   /* modo 4 bits            */
    lcd_cmd(0x28);                          /* 2 linhas, 5x8          */
    lcd_cmd(0x0C);                          /* display on, sem cursor */
    lcd_cmd(0x06);                          /* incrementa             */
    lcd_cmd(0x01);                          /* limpa                  */
}

/* escreve a linha inteira (16 colunas), completando com espacos */
static void lcd_linha(uint8_t lin, const char *s)
{
    uint8_t i;
    lcd_cmd(lin ? 0xC0 : 0x80);
    for (i = 0; i < 16u; i++) {
        char c = *s;
        if (c) s++;
        else   c = ' ';
        lcd_envia((uint8_t)c, LCD_RS);
    }
}

/* ============================ texto do display ============================ */
/* "Temp:  31.2 \xDFC" ; 0xDF e o simbolo de grau do HD44780 */
static void monta_temp(char *b, int16_t t, uint8_t valida)
{
    const char *p = "Temp: ";
    uint8_t i = 0;
    while (*p) b[i++] = *p++;

    if (!valida) {
        b[i++] = ' '; b[i++] = ' '; b[i++] = '-'; b[i++] = '-';
        b[i++] = '.'; b[i++] = '-';
    } else {
        uint16_t a = (uint16_t)(t < 0 ? -t : t);
        uint16_t inteiro = a / 10u;
        uint8_t  dec = (uint8_t)(a % 10u);
        b[i++] = (t < 0) ? '-' : ' ';
        b[i++] = (inteiro >= 100u) ? (char)('0' + inteiro / 100u) : ' ';
        b[i++] = (inteiro >= 10u)  ? (char)('0' + (inteiro / 10u) % 10u) : ' ';
        b[i++] = (char)('0' + inteiro % 10u);
        b[i++] = '.';
        b[i++] = (char)('0' + dec);
    }
    b[i++] = ' ';
    b[i++] = (char)0xDF;
    b[i++] = 'C';
    b[i]   = '\0';
}

static void monta_estado(char *b, uint8_t e, uint16_t sil)
{
    const char *p;
    uint8_t i = 0;
    switch (e) {
        case E_BAIXO:       p = "Abaixo recomend.";  break;
        case E_ESTAVEL:     p = "Estavel";           break;
        case E_ACIMA:       p = "Acima recomend.";   break;
        case E_MUITO:       p = "SUPERAQUECIMENTO";  break;
        case E_INTERRUPCAO: p = "Interrupcao ";      break;
        default:            p = "Aguardando ESP32";  break;
    }
    while (*p) b[i++] = *p++;
    if (e == E_INTERRUPCAO) {               /* contagem regressiva: "15s" */
        uint8_t s = (uint8_t)((sil + 99u) / 100u);
        b[i++] = (char)('0' + s / 10u);
        b[i++] = (char)('0' + s % 10u);
        b[i++] = 's';
    }
    b[i] = '\0';
}

/* ====================== interpretacao das leituras ======================== */
/* Converte "T=31.25", "T:31,2", "31.25" ou "-5" em decimos de grau.
 * Retorna 1 se a leitura for valida (-40,0 C a 125,0 C). */
static uint8_t interpreta(const char *s, int16_t *saida)
{
    int16_t v = 0;
    uint8_t neg = 0, nd = 0;

    if ((s[0] == 'T' || s[0] == 't') && (s[1] == '=' || s[1] == ':')) s += 2;
    while (*s == ' ') s++;
    if (*s == '-')      { neg = 1; s++; }
    else if (*s == '+') { s++; }
    if (*s < '0' || *s > '9') return 0;

    while (*s >= '0' && *s <= '9') {
        v = (int16_t)(v * 10 + (*s - '0'));
        s++;
        if (++nd > 3u) return 0;
    }
    v = (int16_t)(v * 10);
    if (*s == '.' || *s == ',') {
        s++;
        if (*s >= '0' && *s <= '9') {
            v = (int16_t)(v + (*s - '0'));
            s++;
            if (*s >= '5' && *s <= '9') v++;    /* arredonda o centesimo */
        }
    }
    if (neg) v = (int16_t)(-v);
    if (v < -400 || v > 1250) return 0;
    *saida = v;
    return 1;
}

/* Nivel novo a partir da temperatura, com histerese so para descer. */
static uint8_t classifica(int16_t t, uint8_t anterior)
{
    uint8_t n;
    int16_t lim;

    if (t < T_BAIXO)      n = E_BAIXO;
    else if (t < T_ACIMA) n = E_ESTAVEL;
    else if (t < T_MUITO) n = E_ACIMA;
    else                  n = E_MUITO;

    if (n < anterior && anterior >= E_ESTAVEL && anterior <= E_MUITO) {
        if (anterior == E_ESTAVEL)    lim = T_BAIXO;
        else if (anterior == E_ACIMA) lim = T_ACIMA;
        else                          lim = T_MUITO;
        if (t >= lim - HISTERESE) n = anterior;   /* ainda na faixa de histerese */
    }
    return n;
}

/* ================================ hardware ================================ */
static void portas_init(void)
{
    ADCON1 = 0x06;              /* PORTA e PORTE digitais (ADC nao usado)    */

    /* pinos sem ligacao ficam como saida em nivel baixo */
    PORTA = 0x00; TRISA = 0x00;
    PORTB = 0x00; TRISB = 0x01; /* RB0/INT entrada (botao)                   */
    PORTC = 0x00; TRISC = 0xD8; /* RC7/RC6 USART, RC4/RC3 I2C: entradas      */
    PORTD = 0x00; TRISD = 0x00; /* RD0, RD1 buzzers                          */
    PORTE = 0x00; TRISE = 0x00;

    OPTION_REG = 0x80;          /* pull-ups internos off (R4 externo);       */
                                /* INTEDG = 0: interrupcao na borda de descida */
}

static void timer2_init(void)
{
    /* 1 MHz / pre 4 / (PR2 + 1 = 250) / pos 10 = 100 Hz -> 10 ms */
    PR2   = 249;
    TMR2  = 0;
    T2CON = 0x4D;               /* pos-escala 1:10, TMR2ON, pre-escala 1:4 */
    PIR1bits.TMR2IF = 0;
    PIE1bits.TMR2IE = 1;
}

/* ================================== main ================================== */
void main(void)
{
    char     l1[17], l2[17];
    char     linha[RX_TAM];
    int16_t  temp = 0;
    uint8_t  tem_leitura = 0;
    uint8_t  nivel = E_SEM_DADOS;
    uint8_t  estado = 0xFF;             /* forca envio do primeiro estado */
    uint8_t  modo_atual = M_DESLIGADO;
    uint16_t ult_leitura = 0, ult_lcd = 0;

    portas_init();
    timer2_init();
    uart_init();
    i2c_init();

    INTCONbits.INTF = 0;
    INTCONbits.INTE = 1;
    INTCONbits.PEIE = 1;
    INTCONbits.GIE  = 1;

    lcd_init();
    lcd_linha(0, "Monitor Termico");
    lcd_linha(1, "Aguardando ESP32");

    for (;;) {
        uint8_t  novo_estado, novo_modo;
        uint16_t sil;

        /* 1) nova linha vinda do ESP32 */
        if (rx_pronta) {
            uint8_t i;
            INTCONbits.GIE = 0;
            for (i = 0; i < RX_TAM; i++) {
                linha[i] = rx_linha[i];
                if (linha[i] == '\0') break;
            }
            rx_pronta = 0;
            INTCONbits.GIE = 1;
            linha[RX_TAM - 1] = '\0';

            if (interpreta(linha, &temp)) {
                tem_leitura = 1;
                ult_leitura = agora();
                nivel = classifica(temp, nivel);
            }
        }

        /* 2) ESP32 parou de mandar dados */
        if (tem_leitura && (uint16_t)(agora() - ult_leitura) > TIMEOUT_TICKS) {
            tem_leitura = 0;
            nivel = E_SEM_DADOS;
        }

        /* 3) botao: silencia por 15 s so se houver alarme */
        if (botao_evento) {
            botao_evento = 0;
            if (nivel == E_ACIMA || nivel == E_MUITO)
                grava_silencio(SILENCIO_TICKS);
        }
        if (nivel < E_ACIMA) grava_silencio(0);   /* normalizou: cancela */
        sil = le_silencio();

        /* 4) estado mostrado e modo do alarme */
        novo_estado = (sil != 0u) ? E_INTERRUPCAO : nivel;
        if (novo_estado == E_MUITO)      novo_modo = M_CONTINUO;
        else if (novo_estado == E_ACIMA) novo_modo = M_BIP;
        else                             novo_modo = M_DESLIGADO;

        if (novo_modo != modo_atual) {
            modo_atual = novo_modo;
            muda_modo(novo_modo);
        }
        if (novo_estado != estado) {
            estado = novo_estado;
            envia_estado(estado);
        }

        /* 5) LCD a cada 250 ms */
        if ((uint16_t)(agora() - ult_lcd) >= LCD_PERIODO) {
            ult_lcd = agora();
            monta_temp(l1, temp, tem_leitura);
            monta_estado(l2, estado, sil);
            lcd_linha(0, l1);
            lcd_linha(1, l2);
        }
    }
}
