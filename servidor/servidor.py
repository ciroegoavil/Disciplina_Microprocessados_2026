#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Monitor Térmico — servidor do notebook (supervisório)
======================================================

O que faz:
  1. A cada 5 s busca as leituras novas no ESP32 (GET /api/leituras).
  2. Guarda tudo num banco SQLite (monitor.db, nesta pasta).
  3. Serve o painel com gráfico em http://localhost:8080 (e no celular,
     pelo IP do notebook, na mesma rede Wi-Fi).
  4. Opcional: responde no Telegram aos comandos /status, /hoje e /ajuda,
     e avisa se o ESP32 parar de responder.
     (Os alertas de temperatura saem direto do ESP32, então chegam mesmo
     com o notebook desligado.)

Só usa a biblioteca padrão do Python (3.8 ou mais novo): não precisa de pip.

Uso:   python servidor.py
Pare:  Ctrl+C
"""
import csv
import io
import json
import os
import socket
import sqlite3
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PASTA = os.path.dirname(os.path.abspath(__file__))
ARQ_CONFIG = os.path.join(PASTA, "config.json")
ARQ_BANCO = os.path.join(PASTA, "monitor.db")
PASTA_PAINEL = os.path.join(PASTA, "painel")

CONFIG_PADRAO = {
    "esp_endereco": "COLOQUE_O_IP_DO_ESP32",
    "porta_painel": 8080,
    "intervalo_coleta_s": 5,
    "monitorando": "Saída de ar do rack 1",
    "local": "Laboratório",
    "telegram_token": "",
    "telegram_chat_id": "",
    "avisar_esp_offline_s": 120,
}

NOMES_NIVEL = {
    0: "falha no sensor",
    1: "abaixo do recomendado",
    2: "temperatura estável",
    3: "acima do recomendado",
    4: "MUITO ACIMA do recomendado",
    9: "iniciando",
}


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def carregar_config():
    if not os.path.exists(ARQ_CONFIG):
        with open(ARQ_CONFIG, "w", encoding="utf-8") as f:
            json.dump(CONFIG_PADRAO, f, ensure_ascii=False, indent=2)
        log("config.json criado com valores padrão: preencha o esp_endereco")
    with open(ARQ_CONFIG, encoding="utf-8") as f:
        cfg = json.load(f)
    for k, v in CONFIG_PADRAO.items():
        cfg.setdefault(k, v)
    return cfg


def ip_local():
    """IP do notebook na rede (não envia nada; só consulta a rota)."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


# ======================================================================
#  BANCO
# ======================================================================
class Banco:
    def __init__(self, caminho):
        self.con = sqlite3.connect(caminho, check_same_thread=False)
        self.trava = threading.Lock()
        with self.trava:
            c = self.con
            c.execute("PRAGMA journal_mode=WAL")
            c.execute("""CREATE TABLE IF NOT EXISTS leituras(
                ts REAL, disp TEXT, t_obj REAL, t_media REAL, t_amb REAL,
                nivel INTEGER, silenciado INTEGER)""")
            c.execute("CREATE INDEX IF NOT EXISTS i_leit ON leituras(disp, ts)")
            c.execute("""CREATE TABLE IF NOT EXISTS eventos(
                ts REAL, disp TEXT, de INTEGER, para INTEGER, t_media REAL)""")
            c.execute("CREATE INDEX IF NOT EXISTS i_evt ON eventos(disp, ts)")
            c.execute("CREATE TABLE IF NOT EXISTS estado(chave TEXT PRIMARY KEY, valor TEXT)")
            c.commit()

    def get(self, chave, padrao=None):
        with self.trava:
            r = self.con.execute("SELECT valor FROM estado WHERE chave=?", (chave,)).fetchone()
        return json.loads(r[0]) if r else padrao

    def set(self, chave, valor):
        with self.trava:
            self.con.execute("INSERT OR REPLACE INTO estado VALUES(?,?)", (chave, json.dumps(valor)))
            self.con.commit()

    def inserir(self, linhas, eventos):
        with self.trava:
            self.con.executemany("INSERT INTO leituras VALUES(?,?,?,?,?,?,?)", linhas)
            if eventos:
                self.con.executemany("INSERT INTO eventos VALUES(?,?,?,?,?)", eventos)
            self.con.commit()

    def consulta(self, sql, args=()):
        with self.trava:
            return self.con.execute(sql, args).fetchall()


# ======================================================================
#  TELEGRAM (só biblioteca padrão)
# ======================================================================
class Telegram:
    def __init__(self, token, chat_id):
        self.token = token.strip()
        self.chat_id = str(chat_id).strip()

    @property
    def ativo(self):
        return len(self.token) > 20

    def chamar(self, metodo, dados=None, timeout=10):
        url = f"https://api.telegram.org/bot{self.token}/{metodo}"
        corpo = json.dumps(dados or {}).encode()
        req = urllib.request.Request(url, data=corpo, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode())

    def enviar(self, texto, chat_id=None):
        destino = chat_id or self.chat_id
        if not self.ativo or not destino:
            return
        try:
            self.chamar("sendMessage", {"chat_id": destino, "text": texto})
        except Exception as e:  # noqa: BLE001
            log(f"Telegram: falha ao enviar ({e})")


# ======================================================================
#  COLETOR: busca as leituras no ESP32
# ======================================================================
class Coletor(threading.Thread):
    def __init__(self, cfg, banco, tg):
        super().__init__(daemon=True)
        self.cfg, self.banco, self.tg = cfg, banco, tg
        self.status = {"online": False, "ultimo_contato": None, "erro": "ainda não conectou"}
        self.trava = threading.Lock()

    def base(self):
        e = self.cfg["esp_endereco"].strip().rstrip("/")
        return e if e.startswith("http") else "http://" + e

    def buscar(self, desde):
        url = f"{self.base()}/api/leituras?desde={desde}"
        with urllib.request.urlopen(url, timeout=5) as r:
            return json.loads(r.read().decode())

    def run(self):
        if "COLOQUE" in self.cfg["esp_endereco"]:
            log("!! Preencha o esp_endereco no config.json com o IP que aparece no LCD do ESP32")
        boot = self.banco.get("boot", None)
        seq = self.banco.get("seq", 0)
        ultimo_nivel = self.banco.get("ultimo_nivel", None)
        avisou_offline = False
        intervalo = max(1, float(self.cfg["intervalo_coleta_s"]))

        while True:
            try:
                pedido = seq if boot is not None else 0
                d = self.buscar(pedido)
                t_recv = time.time()
                if d.get("boot") != boot:
                    if boot is not None:
                        log("ESP32 reiniciou: recomeçando a contagem das amostras")
                    boot, seq = d.get("boot"), 0
                    if pedido != 0:           # pedimos a partir do seq antigo: refaz do zero
                        d = self.buscar(0)
                        t_recv = time.time()

                disp = d.get("disp", "esp32")
                linhas, eventos = [], []
                for seq_i, idade_ms, t_obj, t_med, t_amb, niv, sil in d.get("itens", []):
                    if seq_i <= seq:
                        continue
                    ts = t_recv - idade_ms / 1000.0
                    linhas.append((ts, disp, t_obj, t_med, t_amb, niv, sil))
                    if niv != 9 and niv != ultimo_nivel:
                        if ultimo_nivel is not None:
                            eventos.append((ts, disp, ultimo_nivel, niv, t_med))
                        ultimo_nivel = niv
                    seq = seq_i
                if linhas:
                    self.banco.inserir(linhas, eventos)
                    self.banco.set("seq", seq)
                    self.banco.set("boot", boot)
                    self.banco.set("ultimo_nivel", ultimo_nivel)

                with self.trava:
                    era_offline = not self.status.get("online")
                    self.status = dict(d, online=True, ultimo_contato=t_recv, erro=None)
                    self.status.pop("itens", None)
                if era_offline:
                    log(f"ESP32 conectado ({self.base()})  dispositivo: {disp}")
                    if avisou_offline:
                        self.tg.enviar(f"\u2705 O ESP32 ({disp}) voltou a responder.")
                        avisou_offline = False

                if len(d.get("itens", [])) >= 150:
                    continue  # ainda há amostras guardadas no ESP32: busca já
            except (urllib.error.URLError, socket.timeout, ConnectionError, OSError, ValueError) as e:
                with self.trava:
                    if self.status.get("online"):
                        log(f"ESP32 sem resposta: {e}")
                    self.status["online"] = False
                    self.status["erro"] = str(e)
                    ult = self.status.get("ultimo_contato")
                limite = float(self.cfg.get("avisar_esp_offline_s", 120))
                if ult and not avisou_offline and time.time() - ult > limite:
                    self.tg.enviar(f"\u26a0\ufe0f O ESP32 não responde há {int(limite // 60)} min. "
                                   "Confira a energia e o Wi-Fi do monitor.")
                    avisou_offline = True
            time.sleep(intervalo)

    def foto(self):
        with self.trava:
            return dict(self.status)


# ======================================================================
#  CONSULTAS PARA O PAINEL E PARA O BOT
# ======================================================================
def ultima_leitura(banco):
    r = banco.consulta("SELECT ts, disp, t_obj, t_media, t_amb, nivel, silenciado "
                       "FROM leituras ORDER BY ts DESC LIMIT 1")
    if not r:
        return None
    ts, disp, t_obj, t_med, t_amb, niv, sil = r[0]
    return {"ts": ts, "disp": disp, "t_obj": t_obj, "t_media": t_med, "t_amb": t_amb,
            "nivel": niv, "silenciado": bool(sil)}


def dados_periodo(banco, de, ate, maxp=1500):
    n = banco.consulta("SELECT COUNT(*) FROM leituras WHERE ts BETWEEN ? AND ?", (de, ate))[0][0]
    if n <= maxp:
        linhas = banco.consulta(
            "SELECT ts, t_media, t_obj, t_amb, nivel FROM leituras "
            "WHERE ts BETWEEN ? AND ? ORDER BY ts", (de, ate))
        passo = 5.0
    else:
        passo = (ate - de) / maxp
        linhas = banco.consulta(
            "SELECT MIN(ts), AVG(t_media), MAX(t_obj), AVG(t_amb), MAX(nivel) FROM leituras "
            "WHERE ts BETWEEN ? AND ? GROUP BY CAST((ts - ?) / ? AS INTEGER) ORDER BY 1",
            (de, ate, de, passo))
    # buracos (ESP32 desligado): None quebra a linha do gráfico
    buraco = max(30.0, 3 * passo)
    t, med, obj, amb, niv = [], [], [], [], []
    ant = None
    for ts, m, o, a, nv in linhas:
        if ant is not None and ts - ant > buraco:
            t.append(ant + 1); med.append(None); obj.append(None); amb.append(None); niv.append(None)
        t.append(round(ts * 1000))
        med.append(None if m is None else round(m, 2))
        obj.append(None if o is None else round(o, 2))
        amb.append(None if a is None else round(a, 2))
        niv.append(nv)
        ant = ts
    # estatísticas do período
    est = banco.consulta(
        "SELECT MIN(t_media), MAX(t_media), AVG(t_media), COUNT(*) FROM leituras "
        "WHERE ts BETWEEN ? AND ? AND t_media IS NOT NULL", (de, ate))[0]
    por_nivel = dict(banco.consulta(
        "SELECT nivel, COUNT(*) FROM leituras WHERE ts BETWEEN ? AND ? AND nivel != 9 "
        "GROUP BY nivel", (de, ate)))
    total = sum(por_nivel.values()) or 1
    alertas = banco.consulta(
        "SELECT COUNT(*) FROM eventos WHERE ts BETWEEN ? AND ? AND para = 4", (de, ate))[0][0]
    return {
        "t": t, "media": med, "obj": obj, "amb": amb, "nivel": niv,
        "agregado": n > maxp, "n_leituras": n,
        "estat": {
            "min": est[0], "max": est[1], "media": est[2], "n": est[3],
            "pct_nivel": {str(k): round(100.0 * v / total, 1) for k, v in por_nivel.items()},
            "alertas_n4": alertas,
        },
    }


def eventos_periodo(banco, de, ate, limite=300):
    r = banco.consulta("SELECT ts, de, para, t_media FROM eventos WHERE ts BETWEEN ? AND ? "
                       "ORDER BY ts DESC LIMIT ?", (de, ate, limite))
    return [{"ts": round(ts * 1000), "de": a, "para": b, "t_media": m} for ts, a, b, m in r]


def csv_periodo(banco, de, ate):
    buf = io.StringIO()
    w = csv.writer(buf, delimiter=";")
    w.writerow(["data_hora", "temperatura_media_C", "temperatura_alvo_C",
                "temperatura_sensor_C", "nivel", "nivel_descricao", "silenciado"])

    def num(x):
        return "" if x is None else f"{x:.2f}".replace(".", ",")

    for ts, m, o, a, nv, s in banco.consulta(
            "SELECT ts, t_media, t_obj, t_amb, nivel, silenciado FROM leituras "
            "WHERE ts BETWEEN ? AND ? ORDER BY ts", (de, ate)):
        w.writerow([datetime.fromtimestamp(ts).strftime("%d/%m/%Y %H:%M:%S"),
                    num(m), num(o), num(a), nv, NOMES_NIVEL.get(nv, ""), s])
    return "\ufeff" + buf.getvalue()  # BOM: o Excel abre com acentos certos


def resumo_hoje(banco):
    meia_noite = datetime.now().replace(hour=0, minute=0, second=0, microsecond=0).timestamp()
    d = dados_periodo(banco, meia_noite, time.time(), maxp=10)
    e = d["estat"]
    if not e["n"]:
        return "Ainda não há leituras hoje."
    linhas = [f"\U0001F4CA Hoje (desde 00:00): {e['n']} leituras",
              f"mín {e['min']:.1f} °C · máx {e['max']:.1f} °C · média {e['media']:.1f} °C".replace(".", ",")]
    for k in ("4", "3", "2", "1", "0"):
        if k in e["pct_nivel"]:
            linhas.append(f"  {NOMES_NIVEL[int(k)]}: {e['pct_nivel'][k]:.1f} % do tempo".replace(".", ","))
    linhas.append(f"Entradas no nível crítico: {e['alertas_n4']}")
    return "\n".join(linhas)


# ======================================================================
#  BOT DO TELEGRAM (comandos)
# ======================================================================
class Bot(threading.Thread):
    def __init__(self, cfg, banco, tg, coletor):
        super().__init__(daemon=True)
        self.cfg, self.banco, self.tg, self.coletor = cfg, banco, tg, coletor

    def texto_status(self):
        s = self.coletor.foto()
        u = ultima_leitura(self.banco)
        alvo = self.cfg["monitorando"]
        if not u:
            return f"{alvo}: ainda não há leituras."
        idade = int(time.time() - u["ts"])
        t = "--" if u["t_media"] is None else f"{u['t_media']:.1f} °C".replace(".", ",")
        estado = "online" if s.get("online") else f"SEM RESPOSTA ({s.get('erro')})"
        return (f"\U0001F321\ufe0f {alvo}\n{t} — {NOMES_NIVEL.get(u['nivel'], '?')}"
                f"{' (buzzers silenciados)' if u['silenciado'] else ''}\n"
                f"Última leitura há {idade} s · ESP32 {estado}\n"
                f"Painel: http://{ip_local()}:{self.cfg['porta_painel']}")

    def run(self):
        offset = None
        log("Bot do Telegram ativo: mande /start para ele")
        while True:
            try:
                args = {"timeout": 25}
                if offset is not None:
                    args["offset"] = offset
                r = self.tg.chamar("getUpdates", args, timeout=35)
                for upd in r.get("result", []):
                    offset = upd["update_id"] + 1
                    msg = upd.get("message") or {}
                    chat = str(msg.get("chat", {}).get("id", ""))
                    txt = (msg.get("text") or "").strip().lower().split("@")[0]
                    if not chat or not txt:
                        continue
                    autorizado = (not self.tg.chat_id) or chat == self.tg.chat_id
                    if txt in ("/start", "/id"):
                        log(f"Telegram: /start do chat_id {chat}")
                        self.tg.enviar(
                            f"Olá! Seu chat_id é {chat}\n"
                            "Coloque esse número no TG_CHAT_ID do segredos.h (ESP32) "
                            "e no telegram_chat_id do config.json (notebook).\n\n"
                            "Comandos: /status  /hoje  /ajuda", chat)
                    elif not autorizado:
                        self.tg.enviar("Este bot é privado.", chat)
                    elif txt == "/status":
                        self.tg.enviar(self.texto_status(), chat)
                    elif txt == "/hoje":
                        self.tg.enviar(resumo_hoje(self.banco), chat)
                    else:
                        self.tg.enviar(
                            "Comandos:\n/status — temperatura agora\n/hoje — resumo do dia\n"
                            "/id — mostra o seu chat_id\n\nOs alertas de nível crítico "
                            "chegam sozinhos, enviados pelo ESP32.", chat)
            except urllib.error.HTTPError as e:
                if e.code == 409:
                    log("Telegram: outro programa está lendo este bot (feche-o)")
                elif e.code in (401, 404):
                    log("Telegram: token inválido no config.json; bot desativado")
                    return
                time.sleep(10)
            except Exception as e:  # noqa: BLE001
                log(f"Telegram: sem conexão ({e}); tentando de novo em 15 s")
                time.sleep(15)


# ======================================================================
#  SERVIDOR WEB (painel + API)
# ======================================================================
def criar_handler(cfg, banco, coletor):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # silencia o log padrão de cada acesso
            pass

        def responder(self, codigo, corpo, tipo="application/json; charset=utf-8", extra=None):
            if isinstance(corpo, str):
                corpo = corpo.encode("utf-8")
            self.send_response(codigo)
            self.send_header("Content-Type", tipo)
            self.send_header("Content-Length", str(len(corpo)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(corpo)

        def json(self, obj):
            self.responder(200, json.dumps(obj, ensure_ascii=False))

        def periodo(self, q):
            agora = time.time()
            de = float(q.get("de", [agora - 3600])[0])
            ate = float(q.get("ate", [agora])[0])
            if de > ate:
                de, ate = ate, de
            return de, ate

        def do_GET(self):
            u = urllib.parse.urlparse(self.path)
            q = urllib.parse.parse_qs(u.query)
            try:
                if u.path in ("/", "/index.html"):
                    with open(os.path.join(PASTA_PAINEL, "index.html"), "rb") as f:
                        self.responder(200, f.read(), "text/html; charset=utf-8")
                elif u.path == "/chart.umd.min.js":
                    with open(os.path.join(PASTA_PAINEL, "chart.umd.min.js"), "rb") as f:
                        self.responder(200, f.read(), "application/javascript",
                                       {"Cache-Control": "max-age=86400"})
                elif u.path == "/api/status":
                    s = coletor.foto()
                    primeira = banco.consulta("SELECT MIN(ts) FROM leituras")[0][0]
                    self.json({
                        "esp": {k: s.get(k) for k in ("online", "erro", "ultimo_contato", "rssi",
                                                       "disp", "alvo", "sensor", "limites",
                                                       "nivel", "silenciado", "t_media")},
                        "esp_endereco": cfg["esp_endereco"],
                        "monitorando": cfg["monitorando"] or s.get("alvo"),
                        "local": cfg.get("local", ""),
                        "ultima": ultima_leitura(banco),
                        "primeira_ts": primeira,
                        "agora": time.time(),
                        "nomes_nivel": NOMES_NIVEL,
                    })
                elif u.path == "/api/dados":
                    de, ate = self.periodo(q)
                    maxp = int(q.get("max", [1500])[0])
                    self.json(dados_periodo(banco, de, ate, max(100, min(maxp, 5000))))
                elif u.path == "/api/eventos":
                    de, ate = self.periodo(q)
                    self.json(eventos_periodo(banco, de, ate))
                elif u.path == "/api/csv":
                    de, ate = self.periodo(q)
                    nome = "monitor_" + datetime.fromtimestamp(de).strftime("%Y%m%d_%H%M") + ".csv"
                    self.responder(200, csv_periodo(banco, de, ate), "text/csv; charset=utf-8",
                                   {"Content-Disposition": f'attachment; filename="{nome}"'})
                else:
                    self.responder(404, '{"erro":"não encontrado"}')
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:  # noqa: BLE001
                self.responder(500, json.dumps({"erro": str(e)}))

    return Handler


def main():
    cfg = carregar_config()
    banco = Banco(ARQ_BANCO)
    tg = Telegram(cfg.get("telegram_token", ""), cfg.get("telegram_chat_id", ""))
    coletor = Coletor(cfg, banco, tg)
    coletor.start()
    if tg.ativo:
        Bot(cfg, banco, tg, coletor).start()
    else:
        log("Telegram desativado (sem telegram_token no config.json)")

    porta = int(cfg["porta_painel"])
    srv = ThreadingHTTPServer(("0.0.0.0", porta), criar_handler(cfg, banco, coletor))
    log(f"Painel no notebook:  http://localhost:{porta}")
    log(f"Painel no celular:   http://{ip_local()}:{porta}   (mesma rede Wi-Fi)")
    log(f"Buscando o ESP32 em: {coletor.base()}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        log("Encerrado.")


if __name__ == "__main__":
    if sys.version_info < (3, 8):
        sys.exit("Use Python 3.8 ou mais novo.")
    main()
