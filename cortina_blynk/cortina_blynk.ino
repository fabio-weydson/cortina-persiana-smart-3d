/*
  Cortina motorizada: ESP32 + HW-039 (BTS7960) + motor DC de 2 fios
  Posicao estimada por TEMPO (nao ha encoder nem fim de curso).

  LIGACAO
    GPIO25 -> RPWM (abrir)      GPIO27 -> R_EN + L_EN
    GPIO26 -> LPWM (fechar)     GND do ESP32 -> GND do HW-039

  PINOS VIRTUAIS DO BLYNK (V0 a V3 e V5 a V7: Integer 0/1, botao modo PUSH)
    V0  ABRIR      V1  FECHAR      V2  PARAR
    V3  ALTERNAR (se estiver em movimento, para)
    V4  mensagens (String, widget Terminal)
    V5  CALIBRAR (entra e sai)
    V6  SALVAR ABERTA              V7  SALVAR FECHADA

  USO NORMAL
    Um toque em ABRIR ou FECHAR vai ate o ponto salvo. PARAR interrompe.
    Se a conexao cair no meio, o motor para e a posicao e mantida.
    Se faltar energia no meio, vale a posicao gravada a cada 2 s. O erro (ate
    2 s) se soma a cada queda: corrija salvando um dos limites na calibracao.

  ALEXA (via Sinric Pro, dispositivo do tipo Blinds)
    0% = fechada, 100% = aberta. Ligar abre, desligar fecha.
    Bloqueada na calibracao e com a posicao desconhecida.
    Para compilar sem a biblioteca SinricPro, use USAR_ALEXA 0.

  CALIBRACAO PELO APP (fique ao lado da cortina)
    1. Toque em CALIBRAR.
    2. SEGURE ABRIR ou FECHAR para mover; solte para parar.
       Cada aperto move no maximo 15 s; solte e aperte de novo.
    3. Leve ate FECHADA e toque em SALVAR FECHADA.
    4. Leve ate ABERTA e toque em SALVAR ABERTA    (mede o tempo de abrir).
    5. Volte ate FECHADA e toque em SALVAR FECHADA (mede o tempo de fechar).
    6. Toque em CALIBRAR para gravar e sair.
    Para so corrigir a posicao: entre, leve ate um limite, salve e saia.
    ATENCAO: na calibracao o motor nao conhece o fim do trilho.

  BOTOES FISICOS (opcionais, desligados por USAR_BOTOES = false)
    GPIO32 -> ABRIR -> GND      GPIO33 -> FECHAR -> GND
    Um toque move, outro para. Os dois por 5 s: calibrar. Na calibracao,
    segurar um deles por 2 s salva o ponto correspondente.

  LED (GPIO2)
    fixo = ponto salvo; rapido = calibrando; lento = posicao desconhecida
*/

// Credenciais: copie segredos.example.h para segredos.h e preencha.
// O segredos.h fica so no seu computador (esta no .gitignore).
#include "segredos.h"

#define USAR_ALEXA 1   // 0 compila sem a biblioteca SinricPro

#include <WiFi.h>
#if USAR_ALEXA
#include <SinricPro.h>
#include <SinricProBlinds.h>
#endif
#include <BlynkSimpleEsp32.h>
#include <Preferences.h>
#include <atomic>
#include <stdarg.h>

// ---------- Pinos ----------
const int PINO_RPWM = 25, PINO_LPWM = 26, PINO_EN = 27;
const int PINO_ABRIR = 32, PINO_FECHAR = 33, PINO_LED = 2;

// ---------- Ajustes ----------
const bool USAR_BOTOES = false;                // true quando instalar os botoes
const unsigned long JOG_APP_MS    = 15000;     // maximo por aperto na calibracao pelo app
const uint32_t PWM_HZ = 1000;
const int PWM_INICIAL = 80, PWM_MAXIMO = 255;
const unsigned long RAMPA_MS      = 500;
const unsigned long PAUSA_MS      = 500;       // entre parar e voltar a mover
const unsigned long GRAVAR_MS     = 2000;      // grava a posicao durante o movimento
const unsigned long FILTRO_MS     = 30;
const unsigned long SEGURAR_MS    = 2000;
const unsigned long DOIS_MS       = 5000;
const unsigned long CURSO_MIN_MS  = 1000;
const unsigned long CURSO_MAX_MS  = 600000UL;  // 10 min: limite de seguranca

struct Botao {
  int pino;
  bool bruto, apertado, usado, aoApertar, toque;
  unsigned long mudou, desde;
};
Botao btAbrir  = {PINO_ABRIR,  false, false, false, false, false, 0, 0};
Botao btFechar = {PINO_FECHAR, false, false, false, false, false, 0, 0};

Preferences memoria;

// ---------- Estado do motor (usado apenas pela tarefa do loop) ----------
double posicao = 0;                  // 0 = fechada, 1 = aberta
bool   conhecida = false;            // a posicao e confiavel?
unsigned long tAbrir = 0, tFechar = 0;
int    sentido = 0;                  // 1 abre, -1 fecha, 0 parado
int    pendente = 0;                 // movimento esperando a pausa
double alvo = 1;                     // onde o movimento atual deve parar
int    pwmAtual = 0;
bool   origemApp = false;            // o movimento atual veio do app?
bool   origemVoz = false;            // ou da Alexa?
unsigned long inicioMov = 0, ultimaConta = 0, paradoEm = 0, ultimaGravacao = 0;

bool   calibrando = false;
bool   temAncora = false;            // referencia valida na calibracao?
double ancora = 0;
int    ultimoPonto = -1;             // -1 nenhum, 0 fechada, 1 aberta
double desloc = 0;                   // ms desde a referencia (+ abre)
unsigned long doisDesde = 0, ledAte = 0;
bool   doisFeito = false;

// ---------- Troca de dados com a tarefa do Blynk ----------
enum { NADA = 0, CMD_ABRIR, CMD_FECHAR, CMD_ALTERNAR,
       CMD_CALIBRAR, CMD_SALVAR_ABERTA, CMD_SALVAR_FECHADA };
std::atomic<int>  cmdApp(NADA);
std::atomic<int>  segurado(0);      // botao mantido no app: 1 abrir, -1 fechar
std::atomic<bool> online(false);
std::atomic<int>  alvoVoz(-1);      // % pedida pela Alexa, -1 = nenhuma
std::atomic<int>  posPct(0);        // copia da posicao para a Alexa
std::atomic<bool> parado(true);
std::atomic<bool> prontoVoz(false); // calibrada, conhecida e fora da calibracao
std::atomic<bool> onlineVoz(false);
std::atomic<bool> pararApp(false);
std::atomic<bool> pedirStatus(false);
struct Mensagem { char texto[96]; };
QueueHandle_t filaMsg = nullptr;

// Mostra no Serial e deixa na fila do app. Nunca espera pela rede.
void registrar(const char *formato, ...) {
  Mensagem m;
  va_list args;
  va_start(args, formato);
  vsnprintf(m.texto, sizeof(m.texto), formato, args);
  va_end(args);
  Serial.println(m.texto);
  if (filaMsg) xQueueSend(filaMsg, &m, 0);   // fila cheia: descarta
}

void informarStatus() {
  if (calibrando) registrar("Calibrando");
  else if (!tAbrir || !tFechar) registrar("Sem calibracao: toque em CALIBRAR");
  else if (sentido) registrar(sentido > 0 ? "Abrindo" : "Fechando");
  else if (!conhecida) registrar("Posicao desconhecida: refaca a referencia na calibracao");
  else registrar("Parada em %d%%", (int)lround(constrain(posicao, 0.0, 1.0) * 100));
}

// ==================== Motor ====================
void aplicarPwm(int valor) {
  pwmAtual = valor;
  ledcWrite(PINO_RPWM, sentido > 0 ? valor : 0);
  ledcWrite(PINO_LPWM, sentido < 0 ? valor : 0);
}

// Soma o tempo realmente decorrido, ponderado pelo PWM (compensa a rampa).
void contarMovimento() {
  unsigned long agora = millis();
  double ms = (agora - ultimaConta) * (pwmAtual / (double)PWM_MAXIMO);
  ultimaConta = agora;
  if (calibrando) desloc += sentido * ms;
  else posicao += sentido * ms / (sentido > 0 ? tAbrir : tFechar);
}

void salvarPosicao() {
  memoria.putDouble("pos", posicao);
  memoria.putBool("ok", conhecida);
  memoria.putBool("mov", false);
}

void parar(const char *motivo) {
  pendente = 0;
  if (!sentido) return;
  contarMovimento();
  sentido = 0;
  aplicarPwm(0);                 // corta o motor antes de qualquer outra coisa
  paradoEm = millis();
  if (!calibrando) {
    conhecida = true;            // so inicia fora da calibracao se era conhecida
    salvarPosicao();
    registrar("%s em %d%%", motivo, (int)lround(constrain(posicao, 0.0, 1.0) * 100));
  } else {
    registrar("%s", motivo);
  }
}

void iniciar(int novo) {
  if (!calibrando) {
    if (!tAbrir || !tFechar || !conhecida) { informarStatus(); return; }
    if ((novo > 0 && posicao >= alvo) || (novo < 0 && posicao <= alvo)) {
      registrar("Ja esta na posicao pedida");
      return;
    }
  }
  // Grava ANTES de mover. Na calibracao, uma queda de energia deixa a posicao
  // desconhecida; no uso normal, vale a ultima posicao gravada (a cada 2 s).
  if (!(calibrando ? memoria.putBool("ok", false) : memoria.putBool("mov", true))) {
    registrar("ERRO na memoria: movimento cancelado");
    return;
  }
  sentido = novo;
  inicioMov = ultimaConta = ultimaGravacao = millis();
  aplicarPwm(PWM_INICIAL);
  registrar(novo > 0 ? "Abrindo" : "Fechando");
}

void atualizarMotor() {
  if (!sentido) {
    if (pendente && millis() - paradoEm >= PAUSA_MS) {
      int novo = pendente;
      pendente = 0;
      iniciar(novo);
    }
    return;
  }
  contarMovimento();
  unsigned long decorrido = millis() - inicioMov;

  if (calibrando) {
    if (decorrido >= (origemApp ? JOG_APP_MS : CURSO_MAX_MS)) {
      parar(origemApp ? "Limite de 15 s: solte e aperte de novo" : "Tempo maximo");
      return;
    }
  } else {
    if ((sentido > 0 && posicao >= alvo) || (sentido < 0 && posicao <= alvo)) {
      parar(alvo >= 1 ? "Aberta" : alvo <= 0 ? "Fechada" : "Parada");
      return;
    }
    // Segunda protecao, independente da conta de posicao
    unsigned long curso = sentido > 0 ? tAbrir : tFechar;
    if (decorrido > curso + curso / 4 + 5000) { parar("Tempo maximo"); return; }
    if (millis() - ultimaGravacao >= GRAVAR_MS) {
      ultimaGravacao = millis();
      memoria.putDouble("pos", posicao);
    }
  }
  int alvo = decorrido >= RAMPA_MS ? PWM_MAXIMO
           : PWM_INICIAL + (int)((PWM_MAXIMO - PWM_INICIAL) * decorrido / RAMPA_MS);
  if (alvo != pwmAtual) aplicarPwm(alvo);
}

// ==================== Calibracao ====================
void salvarPonto(int ponto) {
  if (ultimoPonto >= 0 && ultimoPonto != ponto) {
    double curso = ponto == 1 ? desloc : -desloc;
    if (curso < CURSO_MIN_MS || curso > CURSO_MAX_MS) {
      registrar("ERRO: curso invalido, ponto NAO salvo. Confira o sentido do motor");
      return;
    }
    (ponto == 1 ? tAbrir : tFechar) = (unsigned long)curso;
    registrar("Tempo para %s: %.1f s", ponto == 1 ? "abrir" : "fechar", curso / 1000);
  }
  ultimoPonto = ponto;
  ancora = ponto;
  temAncora = true;
  desloc = 0;
  ledAte = millis() + 1500;
  registrar(ponto == 1 ? "Ponto ABERTA salvo" : "Ponto FECHADA salvo");
}

void alternarCalibracao() {
  parar("Parada");
  if (!calibrando) {
    calibrando = true;
    temAncora = conhecida;
    ancora = posicao;
    ultimoPonto = -1;
    desloc = 0;
    registrar("CALIBRACAO iniciada");
    return;
  }
  if (!tAbrir)  tAbrir = tFechar;     // so um sentido medido: usa o mesmo tempo
  if (!tFechar) tFechar = tAbrir;
  conhecida = temAncora && tAbrir > 0;
  if (conhecida) posicao = ancora + desloc / (desloc > 0 ? tAbrir : tFechar);
  calibrando = false;
  memoria.putULong("tAbrir", tAbrir);
  memoria.putULong("tFechar", tFechar);
  salvarPosicao();
  registrar("CALIBRACAO encerrada");
  informarStatus();
}

// ==================== Botoes ====================
void lerBotao(Botao &b) {
  b.aoApertar = b.toque = false;
  bool r = digitalRead(b.pino) == LOW;
  if (r != b.bruto) { b.bruto = r; b.mudou = millis(); }
  if (r != b.apertado && millis() - b.mudou >= FILTRO_MS) {
    b.apertado = r;
    if (r) { b.desde = millis(); b.usado = false; b.aoApertar = true; }
    else if (!b.usado) b.toque = true;
  }
}

void tratarBotoes() {
  lerBotao(btAbrir);
  lerBotao(btFechar);

  // Qualquer botao para o motor, e esse aperto nao vale como novo comando
  if ((sentido || pendente) && (btAbrir.aoApertar || btFechar.aoApertar)) {
    if (btAbrir.aoApertar)  btAbrir.usado = true;
    if (btFechar.aoApertar) btFechar.usado = true;
    parar("Parada");
  }

  if (btAbrir.apertado && btFechar.apertado) {
    btAbrir.usado = btFechar.usado = true;
    if (!doisDesde) doisDesde = millis();
    if (!doisFeito && millis() - doisDesde >= DOIS_MS) {
      doisFeito = true;
      alternarCalibracao();
    }
    return;
  }
  doisDesde = 0;
  doisFeito = false;

  if (calibrando && !sentido) {
    if (btAbrir.apertado && !btAbrir.usado && millis() - btAbrir.desde >= SEGURAR_MS) {
      btAbrir.usado = true;
      salvarPonto(1);
    }
    if (btFechar.apertado && !btFechar.usado && millis() - btFechar.desde >= SEGURAR_MS) {
      btFechar.usado = true;
      salvarPonto(0);
    }
  }
  if (btAbrir.toque || btFechar.toque) {
    origemApp = origemVoz = false;
    pendente = btAbrir.toque ? 1 : -1;
    alvo = pendente > 0 ? 1 : 0;
  }
}

// ==================== Comandos da Alexa ====================
void irPara(int pct) {
  if (calibrando || !conhecida || !tAbrir || !tFechar) { informarStatus(); return; }
  double destino = constrain(pct, 0, 100) / 100.0;
  registrar("Alexa: ir para %d%%", pct);
  if (fabs(destino - posicao) < 0.01) { parar("Parada"); return; }
  int novo = destino > posicao ? 1 : -1;
  if (sentido && sentido != novo) parar("Invertendo");
  origemApp = false;
  origemVoz = true;
  alvo = destino;
  if (!sentido) pendente = novo;
}

// ==================== Comandos do app ====================
void tratarApp() {
  int cmd = cmdApp.exchange(NADA);
  int voz = alvoVoz.exchange(-1);       // PARAR e o app tem prioridade sobre a voz
  if (pararApp.exchange(false)) { parar("Parada pelo app"); return; }
  if (pedirStatus.exchange(false)) informarStatus();

  int movendo = sentido ? sentido : pendente;
  if (movendo && origemApp) {
    // Sem conexao nao ha como mandar PARAR: para por seguranca
    if (!online) { parar("Conexao perdida, parada"); return; }
    // Na calibracao so move enquanto o botao do app estiver pressionado
    if (calibrando && segurado != movendo) parar("Parada");
  }

  // Sem Blynk e sem Alexa nao ha nenhum comando remoto para parar
  if (movendo && origemVoz && !online && !onlineVoz) { parar("Conexao perdida, parada"); return; }

  switch (cmd) {
    case NADA:
      if (voz >= 0) irPara(voz);
      return;
    case CMD_CALIBRAR:
      alternarCalibracao();
      return;
    case CMD_SALVAR_ABERTA:
    case CMD_SALVAR_FECHADA:
      if (!calibrando) registrar("Toque em CALIBRAR antes de salvar");
      else if (sentido || pendente) registrar("Pare o motor antes de salvar");
      else salvarPonto(cmd == CMD_SALVAR_ABERTA ? 1 : 0);
      return;
    case CMD_ALTERNAR:
      if (calibrando) { registrar("ALTERNAR bloqueado na calibracao"); return; }
      if (sentido || pendente) { parar("Parada pelo app"); return; }
      origemApp = true;
      origemVoz = false;
      pendente = posicao >= 0.5 ? -1 : 1;
      alvo = pendente > 0 ? 1 : 0;
      return;
  }
  int novo = cmd == CMD_ABRIR ? 1 : -1;
  if (sentido && sentido != novo) parar("Invertendo");
  origemApp = true;
  origemVoz = false;
  alvo = novo > 0 ? 1 : 0;
  if (!sentido) pendente = novo;
}

// Rodam na tarefa da rede: so deixam o pedido para o loop, nunca mexem no motor
void botaoMover(int valor, int direcao) {
  if (valor == 1) {
    segurado = direcao;
    cmdApp = direcao > 0 ? CMD_ABRIR : CMD_FECHAR;
  } else if (segurado == direcao) {
    segurado = 0;
  }
}
BLYNK_CONNECTED() { pedirStatus = true; }
BLYNK_WRITE(V0) { botaoMover(param.asInt(), 1); }
BLYNK_WRITE(V1) { botaoMover(param.asInt(), -1); }
BLYNK_WRITE(V2) { if (param.asInt() == 1) { segurado = 0; pararApp = true; } }
BLYNK_WRITE(V3) { if (param.asInt() == 1) cmdApp = CMD_ALTERNAR; }
BLYNK_WRITE(V5) { if (param.asInt() == 1) cmdApp = CMD_CALIBRAR; }
BLYNK_WRITE(V6) { if (param.asInt() == 1) cmdApp = CMD_SALVAR_ABERTA; }
BLYNK_WRITE(V7) { if (param.asInt() == 1) cmdApp = CMD_SALVAR_FECHADA; }

// Rede em tarefa propria: Blynk.run() pode travar por varios segundos ao
// reconectar, e isso nao pode atrasar a parada do motor.
void tarefaRede(void *) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_NOME, WIFI_SENHA);
  Blynk.config(BLYNK_AUTH_TOKEN);
  unsigned long ultimoEnvio = 0;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      Blynk.run();
      online = Blynk.connected();
      Mensagem m;
      if (Blynk.connected() && millis() - ultimoEnvio >= 250 &&
          xQueueReceive(filaMsg, &m, 0) == pdTRUE) {
        Blynk.virtualWrite(V4, String(m.texto) + "\n");
        ultimoEnvio = millis();
      }
    } else {
      online = false;
    }
    if (!online) segurado = 0;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ==================== Alexa (Sinric Pro) ====================
#if USAR_ALEXA
// Rodam na tarefa da Alexa: so deixam o pedido para o loop.
// Retornar false faz a Alexa avisar que o dispositivo nao respondeu.
bool pedirVoz(int pct) {
  if (!prontoVoz) return false;
  alvoVoz = pct;
  return true;
}
bool alexaLigar(const String &, bool &ligar) { return pedirVoz(ligar ? 100 : 0); }
bool alexaPosicao(const String &, int &pct) {
  pct = constrain(pct, 0, 100);
  return pedirVoz(pct);
}
bool alexaAjustar(const String &, int &pct) {
  int destino = posPct + pct;
  pct = constrain(destino, 0, 100);     // devolve a posicao final
  return pedirVoz(pct);
}

// Tarefa separada: uma reconexao da Alexa nao atrasa o PARAR do Blynk.
void tarefaAlexa(void *) {
  while (WiFi.status() != WL_CONNECTED) vTaskDelay(pdMS_TO_TICKS(200));
  SinricProBlinds &persiana = SinricPro[SINRIC_ID];
  persiana.onPowerState(alexaLigar);
  persiana.onRangeValue(alexaPosicao);
  persiana.onAdjustRangeValue(alexaAjustar);
  SinricPro.begin(SINRIC_KEY, SINRIC_SECRET);
  int enviada = -1;
  unsigned long tentativa = 0;
  for (;;) {
    SinricPro.handle();
    onlineVoz = WiFi.status() == WL_CONNECTED && SinricPro.isConnected();
    // Ao parar, informa a posicao real (inclusive quando movida pelo Blynk)
    int atual = posPct;
    if (onlineVoz && prontoVoz && parado && atual != enviada && millis() - tentativa > 5000) {
      tentativa = millis();
      if (persiana.sendRangeValueEvent(atual)) enviada = atual;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
#endif

// ==================== LED ====================
void atualizarLed() {
  bool ligado = false;
  if ((long)(ledAte - millis()) > 0) ligado = true;
  else if (calibrando) ligado = (millis() / 150) % 2;
  else if (!sentido && (!conhecida || !tAbrir)) ligado = (millis() / 1000) % 2;
  digitalWrite(PINO_LED, ligado);
}

void setup() {
  pinMode(PINO_EN, OUTPUT);
  digitalWrite(PINO_EN, LOW);          // ponte desligada enquanto inicia
  Serial.begin(115200);

  bool pwmOk = ledcAttach(PINO_RPWM, PWM_HZ, 8) && ledcAttach(PINO_LPWM, PWM_HZ, 8);
  aplicarPwm(0);

  if (USAR_BOTOES) {
    pinMode(PINO_ABRIR, INPUT_PULLUP);
    pinMode(PINO_FECHAR, INPUT_PULLUP);
  }
  pinMode(PINO_LED, OUTPUT);

  if (!memoria.begin("cortina2", false)) Serial.println("ERRO ao abrir a memoria");
  tAbrir    = memoria.getULong("tAbrir", 0);
  tFechar   = memoria.getULong("tFechar", 0);
  posicao   = memoria.getDouble("pos", 0);
  conhecida = memoria.getBool("ok", false);
  if (tAbrir > CURSO_MAX_MS || tFechar > CURSO_MAX_MS) tAbrir = tFechar = 0;
  if (!(posicao > -1 && posicao < 2)) { posicao = 0; conhecida = false; }
  bool caiuEmMovimento = conhecida && memoria.getBool("mov", false);

  if (strcmp(WIFI_NOME, "SEU_WIFI") != 0) {
    filaMsg = xQueueCreate(16, sizeof(Mensagem));
    if (!filaMsg || xTaskCreatePinnedToCore(tarefaRede, "rede", 8192, nullptr, 1, nullptr, 0) != pdPASS)
      Serial.println("ERRO ao iniciar a rede: reinicie o ESP32");
#if USAR_ALEXA
    if (strcmp(SINRIC_KEY, "SUA_APP_KEY") == 0)
      Serial.println("Alexa desligada: preencha os dados do Sinric Pro");
    else if (xTaskCreatePinnedToCore(tarefaAlexa, "alexa", 12288, nullptr, 1, nullptr, 0) != pdPASS)
      Serial.println("ERRO ao iniciar a Alexa: reinicie o ESP32");
#endif
  } else {
    Serial.println("Preencha WIFI_NOME, WIFI_SENHA e os dados do Blynk");
  }

  if (pwmOk) digitalWrite(PINO_EN, HIGH);   // parado com EN alto = motor freado
  else Serial.println("ERRO no PWM: motor desabilitado");
  enableLoopWDT();                          // reinicia o ESP32 se o loop travar
  if (caiuEmMovimento)
    registrar("Faltou energia em movimento: posicao aproximada (ate 2 s de erro)");
  informarStatus();
}

void loop() {
  if (USAR_BOTOES) tratarBotoes();
  tratarApp();
  atualizarMotor();
  posPct = (int)lround(constrain(posicao, 0.0, 1.0) * 100);
  parado = !sentido && !pendente;
  prontoVoz = conhecida && !calibrando && tAbrir && tFechar;
  atualizarLed();
  delay(5);
}
