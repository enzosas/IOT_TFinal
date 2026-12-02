/*
  Modulo Labirinto (Grupo 6) - jogo cooperativo estilo Keep Talking and Nobody Explodes

  Plataforma: ESP32 TTGO T-Display (TFT 240x135) com acelerometro MPU6050.
  Dependencias: WiFi, PubSubClient (MQTT), TFT_eSPI, Adafruit_MPU6050, Adafruit_Sensor.

  Funcionamento:
  - Gera um labirinto aleatorio 8x7 com 4 bombas invisiveis e exatamente um caminho seguro.
  - O jogador inclina a placa para levar a bola de A1 ate a celula verde (G8).
  - A bola para ao encostar na parede; pisar em bomba envia ERROR (strike) e volta ao inicio.
  - Chegar ao objetivo acende o LED de status e envia SOLVED.
  - Comunica com a central via MQTT (protocolo RFC 001): presenca, estado da partida,
    modulo ativo e envio das posicoes das bombas como dicas para outros modulos.
  - Detecta a central sozinho: se ela responder, aguarda a vez do modulo; se nao houver
    central (ou ela cair), joga de forma independente. FORCAR_INDEPENDENTE obriga o
    jogo independente.
  - As configuracoes de jogabilidade ficam no bloco logo abaixo dos includes.
*/

// bibliotecas de rede, display, sensor e matematica
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>
#include <string.h>

// =====================================================
// configuracoes de jogabilidade (ajuste aqui)
// =====================================================

// true obriga o jogo independente (sem central), mesmo que exista uma central na rede
const bool FORCAR_INDEPENDENTE = false;

// exibe as bombas na tela para depuracao
const bool DEBUG_BOMBAS = false;

// quantidade de bombas invisiveis (cada uma cria um caminho alternativo e uma dica)
const int NUM_BOMBAS = 4;

// encostar na parede: false para a bola e desliza; true volta ao inicio
const bool PAREDE_REINICIA = false;

// raio da bola em pixels
const int R = 3;

// controle: a inclinacao (m/s^2) vezes GANHO define a velocidade alvo da bola (px/s)
const float GANHO = 25.0;
// rapidez com que a velocidade real alcanca a alvo (menor deixa a bola mais escorregadia)
const float RESPOSTA = 8.0;
// inclinacoes menores que isso (m/s^2) sao ignoradas
const float ZONA_MORTA = 0.3;
// velocidade maxima da bola em px/s
const float VELOCIDADE_MAX = 90.0;
// sentido dos eixos do sensor em relacao a tela (-1 inverte)
const float SINAL_X = -1.0;
const float SINAL_Y = -1.0;

// assistencia de curva em px/s (0 desliga; valores altos puxam a bola para aberturas vizinhas)
const float ASSISTENCIA = 0.0;

// imprime no Monitor Serial, a cada 250 ms, as leituras do sensor e o tempo do loop (diagnostico)
const bool DEBUG_SENSOR = false;

// instancias do display e do sensor de movimento
TFT_eSPI tela = TFT_eSPI();
Adafruit_MPU6050 mpu;

// dimensoes da tela e pino do backlight (GPIO4 na TTGO T-Display)
const int W = 240;
const int H = 135;
const int LED_PIN = 4;

// LED verde de status, aceso quando o modulo e resolvido
const int LED_VITORIA_PIN = 13;

// estado local do modulo
bool moduloResolvido = false;
int strikes = 0;

// no modo independente, o botao GPIO35 gera um labirinto novo
const int BTN_NOVO_LABIRINTO = 35;

// modo de operacao: detectando a central, seguindo a central ou jogando sozinho
enum ModoRede { DETECTANDO, CENTRAL, INDEPENDENTE };
ModoRede modo = DETECTANDO;

// tempos da deteccao da central (ms)
const unsigned long JANELA_RETIDAS_MS = 700;      // mensagens logo apos conectar sao retidas, nao provam presenca
const unsigned long ESCUTA_MS = 2500;             // escuta jogo/tempo (1 por segundo durante a partida)
const unsigned long ESPERA_RESPOSTA_MS = 3000;    // espera a central responder ao OFFLINE/ONLINE
const unsigned long SEM_CENTRAL_MS = 5000;        // partida sem jogo/tempo ou broker fora por esse tempo: central perdida
const unsigned long INTERVALO_SONDAGEM_MS = 20000; // reconfirma a central enquanto espera fora da partida

// estado da deteccao: etapa 0 nenhuma, 1 escutando, 2 aguardando resposta
int etapaSondagem = 0;
unsigned long etapaDesde = 0;
unsigned long conectadoEm = 0;
unsigned long desconectadoDesde = 0;
unsigned long ultimaMsgCentral = 0;
bool novaMsgCentral = false;

// ultimo estado anunciado pela central, guardado mesmo fora do modo central
char estadoCentral[10] = "";
int ativoCentral = 0;

// identificacao do grupo usada nos topicos MQTT
#define MODULO_ID  "6"
#define MODULO_NUM 6

// credenciais da rede e endereco do broker
const char* WIFI_SSID     = "iot2022";
const char* WIFI_PASSWORD = "S3nhab0@";
const char* MQTT_BROKER   = "192.168.2.100";
const int   MQTT_PORT     = 1883;

// cliente MQTT sobre a conexao Wi-Fi
WiFiClient espClient;
PubSubClient client(espClient);

// estado da partida recebido da central (resultadoFinal: 0 nenhum, 1 vitoria, 2 derrota)
bool jogoRodando = false;
bool minhaVez    = false;
int  resultadoFinal = 0;
char serialBomba[8] = "-----";

// ultima dica recebida de outro grupo
bool temDicaNova = false;
int  grupoOrigemDica = 0;
char conteudoDica[64] = "";

// controle para enviar as dicas das bombas apenas uma vez por partida
bool dicasEnviadas = false;

// sinalizacoes geradas no callback e tratadas no loop
bool novaPartida = false;
bool precisaRedesenhar = true;
unsigned long ultimaTentativaMqtt = 0;

// grade do labirinto: 8 colunas (1-8) e 7 linhas (A-G)
const int COLUNAS = 8;
const int LINHAS = 7;

// limites em pixels da area do labirinto
const int ESQ = 13;
const int DIR = 239;
const int TOPO = 9;
const int BASE = 134;

// tamanho de cada celula em pixels
const float CEL_W = (float)(DIR - ESQ) / COLUNAS;
const float CEL_H = (float)(BASE - TOPO) / LINHAS;

// celula objetivo fixa no canto inferior direito
const int OBJ_COL = COLUNAS - 1;
const int OBJ_LINHA = LINHAS - 1;

// paleta de cores
const uint16_t COR_FUNDO  = TFT_BLACK;
const uint16_t COR_GRADE  = 0x1082;
const uint16_t COR_PAREDE = 0xBDF7;
const uint16_t COR_BOLA   = TFT_CYAN;
const uint16_t COR_LABEL  = TFT_RED;

// estado fisico da bola e filtros do acelerometro
float bolaX = 0, bolaY = 0;
float velX = 0, velY = 0;
float refX = 0, refY = 0;
float filtroX = 0, filtroY = 0;

// inclinacao atual, usada pela assistencia de curva
float intencaoX = 0, intencaoY = 0;

// controle de tempo, calibracao e ultima posicao desenhada da bola
unsigned long tempoAnterior = 0;
unsigned long inicioCalibracao = 0;
bool calibrado = false;
float somaCalX = 0, somaCalY = 0;
int amostrasCal = 0;
int ultimaX = -1, ultimaY = -1;

// posicao inicial da bola: centro da celula A1
const float INICIO_X = ESQ + CEL_W * 0.5f;
const float INICIO_Y = TOPO + CEL_H * 0.5f;

// segmento de parede em coordenadas da grade
struct Parede {
  int x1, y1, x2, y2;
};

// limite de segmentos (labirinto perfeito 8x7 tem no maximo 42 paredes)
const int MAX_PAREDES = 60;

Parede paredes[MAX_PAREDES];
int numParedes = 0;

// mapa de paredes: hOcupada entre linhas, vOcupada entre colunas
bool hOcupada[LINHAS + 1][COLUNAS] = {};
bool vOcupada[LINHAS][COLUNAS + 1] = {};

// publica SOLVED/ERROR; no modo de teste usa um topico ignorado pela central
void publicarEvento(const char* evento) {
  if (modo != CENTRAL) client.publish("jogo/modulo/" MODULO_ID "/teste", evento);
  else            client.publish("jogo/modulo/" MODULO_ID "/evento", evento);
}

// posicao de uma bomba invisivel
struct Bomba {
  int coluna, linha;
};

// lista de bombas e matriz de consulta rapida por celula
Bomba bombas[NUM_BOMBAS];
bool matrizBombas[LINHAS][COLUNAS] = {false};

// conversao de coordenada da grade para pixel
float px(int x) { return ESQ + x * CEL_W; }
float py(int y) { return TOPO + y * CEL_H; }

// reconstroi a matriz de bombas a partir da lista
void atualizarMatrizBombas() {
  memset(matrizBombas, 0, sizeof(matrizBombas));
  for (int i = 0; i < NUM_BOMBAS; i++) {
    if (bombas[i].coluna != -1) {
      matrizBombas[bombas[i].linha][bombas[i].coluna] = true;
    }
  }
}

// consulta se a celula possui bomba
bool celulaTemBomba(int c, int l) {
  return matrizBombas[l][c];
}

// deslocamentos das 4 direcoes (cima, baixo, esquerda, direita)
const int DX[4] = {0, 0, -1, 1};
const int DY[4] = {-1, 1, 0, 0};
const int NUM_CELULAS = LINHAS * COLUNAS;

// verifica se nao ha parede entre duas celulas vizinhas
bool passagemLivre(int cx, int cy, int nx, int ny) {
  if (nx > cx) return !vOcupada[cy][nx];
  if (nx < cx) return !vOcupada[cy][cx];
  if (ny > cy) return !hOcupada[ny][cx];
  return !hOcupada[cy][cx];
}

// coloca ou remove a parede entre duas celulas vizinhas
void definirParede(int ax, int ay, int bx, int by, bool valor) {
  if (ax != bx) vOcupada[ay][max(ax, bx)] = valor;
  else          hOcupada[max(ay, by)][ax] = valor;
}

// busca em largura (BFS) entre duas celulas, com opcao de evitar bombas e proibir uma passagem
bool buscarCaminho(int oX, int oY, int dX, int dY, bool evitarBombas,
                   int eAx, int eAy, int eBx, int eBy,
                   int outX[], int outY[], int *outLen) {
  // estruturas da busca: visitados, pais para reconstruir o caminho e fila
  bool visitado[LINHAS][COLUNAS] = {};
  int8_t paiX[LINHAS][COLUNAS], paiY[LINHAS][COLUNAS];
  int8_t filaX[NUM_CELULAS], filaY[NUM_CELULAS];
  int ini = 0, fim = 0;

  filaX[fim] = oX; filaY[fim] = oY; fim++;
  visitado[oY][oX] = true;
  bool achou = false;

  // expande a fila ate encontrar o destino
  while (ini < fim) {
    int cx = filaX[ini], cy = filaY[ini]; ini++;
    if (cx == dX && cy == dY) { achou = true; break; }

    // avalia os 4 vizinhos e enfileira os que sao acessiveis
    for (int i = 0; i < 4; i++) {
      int nx = cx + DX[i], ny = cy + DY[i];
      if (nx < 0 || nx >= COLUNAS || ny < 0 || ny >= LINHAS) continue;
      if (visitado[ny][nx]) continue;
      if (!passagemLivre(cx, cy, nx, ny)) continue;
      if ((cx == eAx && cy == eAy && nx == eBx && ny == eBy) ||
          (cx == eBx && cy == eBy && nx == eAx && ny == eAy)) continue;
      if (evitarBombas && matrizBombas[ny][nx]) continue;

      visitado[ny][nx] = true;
      paiX[ny][nx] = cx; paiY[ny][nx] = cy;
      filaX[fim] = nx; filaY[fim] = ny; fim++;
    }
  }

  // reconstroi o caminho do destino ate a origem usando os pais
  if (achou && outX != nullptr) {
    int len = 0, cx = dX, cy = dY;
    while (true) {
      outX[len] = cx; outY[len] = cy; len++;
      if (cx == oX && cy == oY) break;
      int pxa = paiX[cy][cx];
      cy = paiY[cy][cx]; cx = pxa;
    }
    // inverte o vetor para ficar na ordem origem -> destino
    for (int i = 0; i < len / 2; i++) {
      int tx = outX[i]; outX[i] = outX[len - 1 - i]; outX[len - 1 - i] = tx;
      int ty = outY[i]; outY[i] = outY[len - 1 - i]; outY[len - 1 - i] = ty;
    }
    *outLen = len;
  }
  return achou;
}

// gera um labirinto perfeito (um unico caminho entre quaisquer celulas) por DFS iterativo
void gerarArvore() {
  // comeca com todas as paredes internas fechadas
  memset(hOcupada, 0, sizeof(hOcupada));
  memset(vOcupada, 0, sizeof(vOcupada));
  for (int y = 1; y < LINHAS; y++)
    for (int x = 0; x < COLUNAS; x++) hOcupada[y][x] = true;
  for (int y = 0; y < LINHAS; y++)
    for (int x = 1; x < COLUNAS; x++) vOcupada[y][x] = true;

  // pilha da DFS com as celulas em visita
  bool visitado[LINHAS][COLUNAS] = {};
  int8_t pilhaX[NUM_CELULAS], pilhaY[NUM_CELULAS];
  int sp = 0;

  visitado[0][0] = true;
  pilhaX[sp] = 0; pilhaY[sp] = 0; sp++;

  // mantem aberta a passagem logo abaixo da celula inicial
  definirParede(0, 0, 0, 1, false);
  visitado[1][0] = true;
  pilhaX[sp] = 0; pilhaY[sp] = 1; sp++;

  // avanca para um vizinho nao visitado aleatorio ou retrocede quando nao ha opcoes
  while (sp > 0) {
    int cx = pilhaX[sp - 1], cy = pilhaY[sp - 1];
    int opcoes[4], n = 0;
    for (int i = 0; i < 4; i++) {
      int nx = cx + DX[i], ny = cy + DY[i];
      if (nx >= 0 && nx < COLUNAS && ny >= 0 && ny < LINHAS && !visitado[ny][nx]) opcoes[n++] = i;
    }
    if (n == 0) { sp--; continue; }

    int d = opcoes[random(0, n)];
    int nx = cx + DX[d], ny = cy + DY[d];
    definirParede(cx, cy, nx, ny, false);
    visitado[ny][nx] = true;
    pilhaX[sp] = nx; pilhaY[sp] = ny; sp++;
  }
}

// abre desvios alternativos ate o objetivo e coloca uma bomba em cada um
bool criarDesviosComBombas() {
  // rota unica atual do inicio ate o objetivo
  int rotaX[NUM_CELULAS], rotaY[NUM_CELULAS], rotaLen = 0;
  buscarCaminho(0, 0, OBJ_COL, OBJ_LINHA, false, -1, -1, -1, -1, rotaX, rotaY, &rotaLen);

  bool naRota[LINHAS][COLUNAS] = {};
  for (int i = 0; i < rotaLen; i++) naRota[rotaY[i]][rotaX[i]] = true;

  // lista todas as paredes internas como pares de celulas candidatas
  int8_t cAx[100], cAy[100], cBx[100], cBy[100];
  int nc = 0;
  for (int y = 1; y < LINHAS; y++)
    for (int x = 0; x < COLUNAS; x++)
      if (hOcupada[y][x]) { cAx[nc] = x; cAy[nc] = y - 1; cBx[nc] = x; cBy[nc] = y; nc++; }
  for (int y = 0; y < LINHAS; y++)
    for (int x = 1; x < COLUNAS; x++)
      if (vOcupada[y][x]) { cAx[nc] = x - 1; cAy[nc] = y; cBx[nc] = x; cBy[nc] = y; nc++; }

  // embaralha as candidatas (Fisher-Yates) para variar o resultado
  for (int i = 0; i < nc; i++) {
    int r = random(i, nc);
    int8_t t;
    t = cAx[i]; cAx[i] = cAx[r]; cAx[r] = t;
    t = cAy[i]; cAy[i] = cAy[r]; cAy[r] = t;
    t = cBx[i]; cBx[i] = cBx[r]; cBx[r] = t;
    t = cBy[i]; cBy[i] = cBy[r]; cBy[r] = t;
  }

  // celulas fora da rota ja usadas por outro desvio
  bool usada[LINHAS][COLUNAS] = {};
  int escolhidas[NUM_BOMBAS];
  int nb = 0;

  // testa cada parede candidata ate posicionar todas as bombas
  for (int k = 0; k < nc && nb < NUM_BOMBAS; k++) {
    // caminho na arvore entre as duas celulas: forma o ciclo criado ao abrir a parede
    int cicX[NUM_CELULAS], cicY[NUM_CELULAS], cicLen = 0;
    buscarCaminho(cAx[k], cAy[k], cBx[k], cBy[k], false, -1, -1, -1, -1, cicX, cicY, &cicLen);

    int celulasNaRota = 0, fora[NUM_CELULAS], nf = 0;
    bool conflito = false;
    // separa celulas do ciclo que estao na rota e as que ficam fora dela
    for (int i = 0; i < cicLen; i++) {
      if (naRota[cicY[i]][cicX[i]]) celulasNaRota++;
      else {
        if (usada[cicY[i]][cicX[i]]) { conflito = true; break; }
        fora[nf++] = i;
      }
    }
    // exige trecho em comum com a rota, celula livre para a bomba e nenhuma sobreposicao com outro desvio
    if (conflito || celulasNaRota < 2 || nf == 0) continue;

    // reserva o desvio e sorteia a celula da bomba fora da rota
    for (int i = 0; i < nf; i++) usada[cicY[fora[i]]][cicX[fora[i]]] = true;
    int e = fora[random(0, nf)];
    bombas[nb] = {cicX[e], cicY[e]};
    escolhidas[nb] = k;
    nb++;
  }

  if (nb < NUM_BOMBAS) return false;

  // abre as paredes escolhidas, criando os caminhos alternativos
  for (int i = 0; i < NUM_BOMBAS; i++) {
    int k = escolhidas[i];
    definirParede(cAx[k], cAy[k], cBx[k], cBy[k], false);
  }
  atualizarMatrizBombas();
  return true;
}

// confirma que existe exatamente um caminho sem bombas ate o objetivo
bool validarMapaRigoroso() {
  int rotaX[NUM_CELULAS], rotaY[NUM_CELULAS], rotaLen = 0;
  if (!buscarCaminho(0, 0, OBJ_COL, OBJ_LINHA, true, -1, -1, -1, -1, rotaX, rotaY, &rotaLen)) return false;

  // se bloquear qualquer passo da rota ainda permitir chegar, existe um segundo caminho seguro
  for (int i = 0; i < rotaLen - 1; i++) {
    if (buscarCaminho(0, 0, OBJ_COL, OBJ_LINHA, true,
                      rotaX[i], rotaY[i], rotaX[i + 1], rotaY[i + 1],
                      nullptr, nullptr, nullptr)) return false;
  }
  return true;
}

// converte o mapa de paredes em segmentos, unindo paredes alinhadas consecutivas
void montarListaParedes() {
  numParedes = 0;
  // segmentos horizontais
  for (int y = 1; y < LINHAS; y++) {
    int x = 0;
    while (x < COLUNAS) {
      if (!hOcupada[y][x]) { x++; continue; }
      int ini = x;
      while (x < COLUNAS && hOcupada[y][x]) x++;
      if (numParedes < MAX_PAREDES) paredes[numParedes++] = {ini, y, x, y};
    }
  }
  // segmentos verticais
  for (int x = 1; x < COLUNAS; x++) {
    int y = 0;
    while (y < LINHAS) {
      if (!vOcupada[y][x]) { y++; continue; }
      int ini = y;
      while (y < LINHAS && vOcupada[y][x]) y++;
      if (numParedes < MAX_PAREDES) paredes[numParedes++] = {x, ini, x, y};
    }
  }
}

// gera labirinto e bombas ate obter um mapa valido
void gerarMapaValido() {
  unsigned long t0 = micros();
  int tentativas = 0;

  while (true) {
    tentativas++;
    gerarArvore();
    if (criarDesviosComBombas() && validarMapaRigoroso()) break;
    if (tentativas % 20 == 0) yield();
  }

  montarListaParedes();
  Serial.printf("Mapa gerado em %lu us (%d tentativa(s))\n", micros() - t0, tentativas);
}

// pinta a celula objetivo de verde
void desenharObjetivo() {
  int x = roundf(px(OBJ_COL));
  int y = roundf(py(OBJ_LINHA));
  tela.fillRect(x + 1, y + 1, CEL_W - 1, CEL_H - 1, TFT_GREEN);
}

// desenha as bombas apenas no modo de depuracao
void desenharBombasVisualmente() {
  if (!DEBUG_BOMBAS) return;
  for (int i = 0; i < NUM_BOMBAS; i++) {
    int cx = roundf(px(bombas[i].coluna) + CEL_W * 0.5f);
    int cy = roundf(py(bombas[i].linha) + CEL_H * 0.5f);
    tela.fillCircle(cx, cy, R + 2, TFT_RED);
  }
}

// desenha as linhas da grade e a borda
void desenharGrade() {
  for (int x = 1; x < COLUNAS; x++) tela.drawLine(roundf(px(x)), TOPO, roundf(px(x)), BASE, COR_GRADE);
  for (int y = 1; y < LINHAS; y++) tela.drawLine(ESQ, roundf(py(y)), DIR, roundf(py(y)), COR_GRADE);
  tela.drawRect(ESQ, TOPO, DIR - ESQ + 1, BASE - TOPO + 1, COR_GRADE);
}

// desenha os numeros das colunas e as letras das linhas
void desenharLabels() {
  tela.setTextColor(COR_LABEL, COR_FUNDO);
  tela.setTextDatum(MC_DATUM);
  tela.setTextSize(1);
  for (int c = 0; c < COLUNAS; c++) {
    char texto[3]; snprintf(texto, sizeof(texto), "%d", c + 1);
    tela.drawString(texto, roundf(ESQ + (c + 0.5f) * CEL_W), 4);
  }
  for (int l = 0; l < LINHAS; l++) {
    char texto[2] = {(char)('A' + l), '\0'};
    tela.drawString(texto, 5, roundf(TOPO + (l + 0.5f) * CEL_H));
  }
}

// desenha cada parede com 2 px de espessura
void desenharParedes() {
  for (int i = 0; i < numParedes; i++) {
    Parede& p = paredes[i];
    int x1 = roundf(px(p.x1)), y1 = roundf(py(p.y1));
    int x2 = roundf(px(p.x2)), y2 = roundf(py(p.y2));
    tela.drawLine(x1, y1, x2, y2, COR_PAREDE);
    if (p.x1 == p.x2) tela.drawLine(x1 + 1, y1, x2 + 1, y2, COR_PAREDE);
    else tela.drawLine(x1, y1 + 1, x2, y2 + 1, COR_PAREDE);
  }
}

// desenha os elementos fixos do mapa
void desenharEstaticos() {
  desenharGrade();
  desenharObjetivo();
  desenharBombasVisualmente();
  desenharParedes();
}

// redesenha a tela inteira do labirinto
void desenharMapa() {
  tela.fillScreen(COR_FUNDO);
  desenharEstaticos();
  desenharLabels();
}

// desenha a bola e guarda a posicao para apagar depois
void desenharBola() {
  int x = roundf(bolaX), y = roundf(bolaY);
  tela.fillCircle(x, y, R, COR_BOLA);
  tela.drawCircle(x, y, R, TFT_WHITE);
  ultimaX = x; ultimaY = y;
}

// apaga apenas a bola antiga e redesenha por cima, evitando limpar a tela inteira
void atualizarBola() {
  if (ultimaX >= 0) tela.fillCircle(ultimaX, ultimaY, R, COR_FUNDO);
  desenharEstaticos();
  desenharBola();
}

// volta a bola para o inicio e redesenha o mapa
void reiniciarBola() {
  bolaX = INICIO_X; bolaY = INICIO_Y;
  velX = 0; velY = 0;
  desenharMapa();
  desenharBola();
}

// pisca a tela em vermelho por 500 ms ao pisar em bomba
void animarExplosao() {
  unsigned long inicio = millis();
  while (millis() - inicio < 500) {
    tela.fillScreen(TFT_RED); delay(100);
    tela.fillScreen(TFT_BLACK); delay(100);
  }
}

// marca o modulo como resolvido, acende o LED e avisa a central
void resolverModulo() {
  moduloResolvido = true;
  velX = 0; velY = 0;
  digitalWrite(LED_VITORIA_PIN, HIGH);
  atualizarBola();
  publicarEvento("SOLVED");
  Serial.printf("MODULO RESOLVIDO (strikes: %d) -> SOLVED enviado\n", strikes);
}

// colisao entre a bola e um segmento de parede
bool colidiuComParede(float x, float y, const Parede& p) {
  float x1 = px(p.x1), y1 = py(p.y1), x2 = px(p.x2), y2 = py(p.y2);
  // projeta o centro da bola no segmento para achar o ponto mais proximo
  float dx = x2 - x1, dy = y2 - y1;
  float comprimento2 = dx * dx + dy * dy;
  if (comprimento2 <= 0.0f) return false;
  float t = constrain(((x - x1) * dx + (y - y1) * dy) / comprimento2, 0.0f, 1.0f);
  // compara a distancia ate esse ponto com o raio da bola mais 1 px de folga
  float distX = x - (x1 + t * dx), distY = y - (y1 + t * dy);
  float raio = R + 1.0f;
  return (distX * distX + distY * distY <= raio * raio);
}

// verifica colisao com as bordas da area e com todas as paredes
bool existeColisaoParede(float x, float y) {
  if (x - R < ESQ || x + R > DIR || y - R < TOPO || y + R > BASE) return true;
  for (int i = 0; i < numParedes; i++) if (colidiuComParede(x, y, paredes[i])) return true;
  return false;
}

// verifica se a bola esta na celula objetivo
bool verificarVitoria() {
  return ((int)((bolaX - ESQ) / CEL_W) == OBJ_COL && (int)((bolaY - TOPO) / CEL_H) == OBJ_LINHA);
}

// verifica se a bola esta em uma celula com bomba
bool verificarBomba() {
  int coluna = (int)((bolaX - ESQ) / CEL_W);
  int linha = (int)((bolaY - TOPO) / CEL_H);
  if (coluna < 0 || coluna >= COLUNAS || linha < 0 || linha >= LINHAS) return false;
  return celulaTemBomba(coluna, linha);
}

// verifica se existe passagem da celula para a vizinha indicada
bool temSaida(int c, int l, int dc, int dl) {
  int nc = c + dc, nl = l + dl;
  if (c < 0 || c >= COLUNAS || l < 0 || l >= LINHAS) return false;
  if (nc < 0 || nc >= COLUNAS || nl < 0 || nl >= LINHAS) return false;
  return passagemLivre(c, l, nc, nl);
}

// assistencia de curva: alinha a bola ao corredor que tem saida na direcao desejada
void assistirCurva(bool barradaEmX, int dir, float maximo) {
  // celula atual da bola
  int c = constrain((int)((bolaX - ESQ) / CEL_W), 0, COLUNAS - 1);
  int l = constrain((int)((bolaY - TOPO) / CEL_H), 0, LINHAS - 1);

  // barrada no eixo X: ajusta o Y para o centro da linha atual ou da vizinha com saida
  if (barradaEmX) {
    float centro = TOPO + (l + 0.5f) * CEL_H;
    int viz = (bolaY < centro) ? l - 1 : l + 1;
    int alvo = l;
    if (!temSaida(c, l, dir, 0) && temSaida(c, viz, dir, 0) && temSaida(c, l, 0, viz - l)) alvo = viz;
    // move ate o centro do alvo limitado ao passo maximo desta iteracao
    float p = constrain(TOPO + (alvo + 0.5f) * CEL_H - bolaY, -maximo, maximo);
    if (!existeColisaoParede(bolaX, bolaY + p)) bolaY += p;
  // barrada no eixo Y: ajusta o X para o centro da coluna atual ou da vizinha com saida
  } else {
    float centro = ESQ + (c + 0.5f) * CEL_W;
    int viz = (bolaX < centro) ? c - 1 : c + 1;
    int alvo = c;
    if (!temSaida(c, l, 0, dir) && temSaida(viz, l, 0, dir) && temSaida(c, l, viz - c, 0)) alvo = viz;
    float p = constrain(ESQ + (alvo + 0.5f) * CEL_W - bolaX, -maximo, maximo);
    if (!existeColisaoParede(bolaX + p, bolaY)) bolaX += p;
  }
}

// move a bola em sub-passos de ate 1.5 px para nao atravessar paredes
bool moverBola(float deslocX, float deslocY, float dt) {
  float distancia = sqrtf(deslocX * deslocX + deslocY * deslocY);
  int passos = max(1, (int)ceilf(distancia / 1.5f));
  float passoX = deslocX / passos;
  float passoY = deslocY / passos;
  float assist = ASSISTENCIA * dt / passos;

  // aplica cada sub-passo separando os eixos X e Y
  for (int i = 0; i < passos; i++) {
    // movimento no eixo X
    float novoX = bolaX + passoX;
    if (!existeColisaoParede(novoX, bolaY)) bolaX = novoX;
    else if (PAREDE_REINICIA) { reiniciarBola(); return true; }
    else {
      if (fabs(intencaoX) > fabs(intencaoY) && intencaoX != 0)
        assistirCurva(true, passoX > 0 ? 1 : -1, assist);
      velX = 0; passoX = 0;
    }

    // movimento no eixo Y
    float novoY = bolaY + passoY;
    if (!existeColisaoParede(bolaX, novoY)) bolaY = novoY;
    else if (PAREDE_REINICIA) { reiniciarBola(); return true; }
    else {
      if (fabs(intencaoY) > fabs(intencaoX) && intencaoY != 0)
        assistirCurva(false, passoY > 0 ? 1 : -1, assist);
      velY = 0; passoY = 0;
    }

    // chegou ao objetivo
    if (verificarVitoria()) {
      resolverModulo();
      return true;
    }

    // pisou em bomba: conta strike, avisa a central e volta ao inicio
    if (verificarBomba()) {
      strikes++;
      publicarEvento("ERROR");
      Serial.printf("STRIKE! Bomba pisada (total: %d) -> ERROR enviado\n", strikes);
      velX = 0; velY = 0;
      animarExplosao(); reiniciarBola();
      return true;
    }
  }
  return false;
}

// telas possiveis do modulo
enum Tela { T_NENHUMA, T_ESPERA, T_LABIRINTO, T_VITORIA, T_DERROTA };
Tela telaAtual = T_NENHUMA;

// tempo que a dica fica na tela
const unsigned long TEMPO_DICA_MS = 20000;

// controle da dica exibida em tela cheia
bool dicaNaTela = false;
unsigned long inicioDicaMs = 0;

// letreiro da dica: faixa de uma linha que rola o texto quando ele nao cabe na largura da tela
TFT_eSprite letreiro = TFT_eSprite(&tela);
const int LETREIRO_ALTURA = 9;
const unsigned long LETREIRO_INTERVALO = 30;
bool letreiroCriado = false;
bool letreiroRola = false;
int letreiroX = 0;
int letreiroY = 0;
unsigned long letreiroUltimoPasso = 0;

// desenha a dica no letreiro: centralizada se couber, deslocada em letreiroX se precisar rolar
void desenharLetreiro() {
  if (grupoOrigemDica == 0) return;
  char texto[80];
  snprintf(texto, sizeof(texto), "Dica de G%d: %s", grupoOrigemDica, conteudoDica);

  // sem memoria para o sprite: escreve direto na tela, sem rolagem
  if (!letreiroCriado) {
    letreiroRola = false;
    tela.setTextDatum(TL_DATUM);
    tela.setTextSize(1);
    tela.setTextColor(TFT_CYAN, COR_FUNDO);
    tela.drawString(texto, 2, letreiroY + 1);
    return;
  }

  // monta o quadro no sprite e envia de uma vez, evitando piscar
  letreiro.fillSprite(COR_FUNDO);
  letreiro.setTextDatum(TL_DATUM);
  letreiro.setTextSize(1);
  letreiro.setTextColor(TFT_CYAN, COR_FUNDO);
  int largura = letreiro.textWidth(texto);
  letreiroRola = largura > W - 4;
  if (!letreiroRola) {
    letreiro.drawString(texto, (W - largura) / 2, 1);
  } else {
    // desenha o texto duas vezes, separadas por 30 px, para a rolagem ser continua
    int ciclo = largura + 30;
    int x = -(letreiroX % ciclo);
    letreiro.drawString(texto, x, 1);
    letreiro.drawString(texto, x + ciclo, 1);
  }
  letreiro.pushSprite(0, letreiroY);
}

// avanca o letreiro 1 px a cada LETREIRO_INTERVALO ms nas telas em que a dica aparece
void atualizarLetreiro() {
  bool visivel = grupoOrigemDica != 0 && !dicaNaTela &&
                 (telaAtual == T_ESPERA || (telaAtual == T_LABIRINTO && moduloResolvido));
  if (!visivel || !letreiroRola) return;
  if (millis() - letreiroUltimoPasso < LETREIRO_INTERVALO) return;
  letreiroUltimoPasso = millis();
  letreiroX++;
  desenharLetreiro();
}

// =====================================================
// telas de dica recebidas de outros grupos (padrao do codigo comum)
// =====================================================
// a dica ocupa a tela inteira por TEMPO_DICA_MS e depois a tela anterior volta.
// nunca aparece durante a jogada ativa do labirinto: fica pendente ate a vez acabar.
// a tela do proprio G6 nao existe aqui, pois a central nao devolve a dica a origem.

// letreiro da tela generica: texto em fonte 4 que rola quando nao cabe na largura
TFT_eSprite letreiroDica = TFT_eSprite(&tela);
const int LETREIRO_DICA_ALTURA = 26;
const int LETREIRO_DICA_Y = 70;
const unsigned long LETREIRO_DICA_INTERVALO = 30;
bool letreiroDicaCriado = false;
bool letreiroDicaRola = false;
int letreiroDicaX = 0;
unsigned long letreiroDicaPasso = 0;

// desenha o texto da dica generica: centralizado se couber, deslocado em letreiroDicaX se precisar rolar
void desenharTextoDica() {
  // sem memoria para o sprite: escreve direto na tela, centralizado
  if (!letreiroDicaCriado) {
    letreiroDicaRola = false;
    tela.setTextColor(TFT_GREEN, COR_FUNDO);
    tela.drawCentreString(conteudoDica, W / 2, LETREIRO_DICA_Y, 4);
    return;
  }

  // monta o quadro no sprite e envia de uma vez, evitando piscar
  letreiroDica.fillSprite(COR_FUNDO);
  letreiroDica.setTextDatum(TL_DATUM);
  letreiroDica.setTextSize(1);
  letreiroDica.setTextColor(TFT_GREEN, COR_FUNDO);
  int largura = letreiroDica.textWidth(conteudoDica, 4);
  letreiroDicaRola = largura > W - 8;
  if (!letreiroDicaRola) {
    letreiroDica.drawString(conteudoDica, (W - largura) / 2, 0, 4);
  } else {
    // desenha o texto duas vezes, separadas por 40 px, para a rolagem ser continua
    int ciclo = largura + 40;
    int x = -(letreiroDicaX % ciclo);
    letreiroDica.drawString(conteudoDica, x, 0, 4);
    letreiroDica.drawString(conteudoDica, x + ciclo, 0, 4);
  }
  letreiroDica.pushSprite(0, LETREIRO_DICA_Y);
}

// avanca o texto da dica generica 2 px a cada LETREIRO_DICA_INTERVALO ms
void atualizarLetreiroDica() {
  if (!dicaNaTela || grupoOrigemDica == 5 || !letreiroDicaRola) return;
  if (millis() - letreiroDicaPasso < LETREIRO_DICA_INTERVALO) return;
  letreiroDicaPasso = millis();
  letreiroDicaX += 2;
  desenharTextoDica();
}

// desenha a tela da dica conforme o grupo de origem
void desenharDica() {
  // as fontes numeradas usam escala 1; outras telas deixam a escala em 2 ou 3
  tela.setTextSize(1);

  switch (grupoOrigemDica) {
    // radar do G5: payload "R1|..." com alvos no formato <id><E|A><xx><yy> em porcentagem
    case 5: {
      constexpr int HINT_RADAR_CX = 90;
      constexpr int HINT_RADAR_CY = 67;
      constexpr int HINT_RADAR_R = 60;
      constexpr int HINT_TARGET_RADIUS = 4;

      // fundo do radar: circulo, eixos e centro
      tela.fillScreen(TFT_BLACK);
      tela.setTextColor(TFT_YELLOW, TFT_BLACK);
      tela.drawCentreString("DICA DO RADAR G5", 120, 3, 2);
      tela.drawCircle(HINT_RADAR_CX, HINT_RADAR_CY, HINT_RADAR_R, TFT_WHITE);
      tela.drawLine(HINT_RADAR_CX - HINT_RADAR_R, HINT_RADAR_CY,
                    HINT_RADAR_CX + HINT_RADAR_R, HINT_RADAR_CY, TFT_DARKGREY);
      tela.drawLine(HINT_RADAR_CX, HINT_RADAR_CY - HINT_RADAR_R,
                    HINT_RADAR_CX, HINT_RADAR_CY + HINT_RADAR_R, TFT_DARKGREY);
      tela.fillCircle(HINT_RADAR_CX, HINT_RADAR_CY, 3, TFT_CYAN);

      // copia o payload para separar os campos sem alterar a dica original
      char payload[64];
      strncpy(payload, conteudoDica, sizeof(payload) - 1);
      payload[sizeof(payload) - 1] = '\0';
      char* save = nullptr;
      char* token = strtok_r(payload, "|", &save);
      if (token == nullptr || strcmp(token, "R1") != 0) {
        tela.setTextColor(TFT_RED, TFT_BLACK);
        tela.drawCentreString("DICA G5 INDISPONIVEL", 120, 60, 2);
        break;
      }

      // desenha cada alvo valido; descarta campos fora do formato
      while ((token = strtok_r(nullptr, "|", &save)) != nullptr) {
        if (strlen(token) != 6 || token[0] < '0' || token[0] > '9' ||
            (token[1] != 'E' && token[1] != 'A') ||
            token[2] < '0' || token[2] > '9' || token[3] < '0' || token[3] > '9' ||
            token[4] < '0' || token[4] > '9' || token[5] < '0' || token[5] > '9') continue;

        // converte a porcentagem (00-99) em pixel dentro do quadrado que envolve o radar
        const int xPercent = (token[2] - '0') * 10 + token[3] - '0';
        const int yPercent = (token[4] - '0') * 10 + token[5] - '0';
        const int x = HINT_RADAR_CX - HINT_RADAR_R + (xPercent * 2 * HINT_RADAR_R) / 99;
        const int y = HINT_RADAR_CY - HINT_RADAR_R + (yPercent * 2 * HINT_RADAR_R) / 99;
        if (token[1] == 'E') {
          tela.drawCircle(x, y, HINT_TARGET_RADIUS, TFT_RED);
          tela.drawPixel(x, y, TFT_RED);
        } else {
          tela.fillCircle(x, y, HINT_TARGET_RADIUS, TFT_CYAN);
        }
      }

      // legenda dos alvos
      tela.setTextColor(TFT_DARKGREY, TFT_BLACK);
      tela.drawString("INIMIGO", 8, 126, 1);
      tela.drawCircle(4, 130, 3, TFT_RED);
      tela.setTextColor(TFT_CYAN, TFT_BLACK);
      tela.drawString("ALIADO", 175, 126, 1);
      tela.fillCircle(170, 130, 3, TFT_CYAN);
      break;
    }

    // demais grupos: titulo, origem e o texto da dica (rolando se for longo)
    default: {
      tela.fillScreen(TFT_BLACK);
      tela.setTextColor(TFT_YELLOW, TFT_BLACK);
      tela.drawCentreString("DICA RECEBIDA", 120, 10, 2);

      char origem[20];
      snprintf(origem, sizeof(origem), "De: Grupo %d", grupoOrigemDica);
      tela.setTextColor(TFT_CYAN, TFT_BLACK);
      tela.drawCentreString(origem, 120, 35, 2);

      letreiroDicaX = 0;
      desenharTextoDica();
      break;
    }
  }
}

// tela de espera com titulo, mensagem, serial, conexao e ultima dica
void desenharEspera(const char* mensagem) {
  tela.fillScreen(COR_FUNDO);
  tela.setTextDatum(MC_DATUM);

  tela.setTextSize(2);
  tela.setTextColor(TFT_WHITE, COR_FUNDO);
  tela.drawString("LABIRINTO G" MODULO_ID, W / 2, 16);

  tela.setTextColor(TFT_YELLOW, COR_FUNDO);
  tela.drawString(mensagem, W / 2, 50);

  char sn[16];
  snprintf(sn, sizeof(sn), "SN: %s", serialBomba);
  tela.setTextColor(TFT_DARKGREY, COR_FUNDO);
  tela.drawString(sn, W / 2, 80);

  // indicador do estado da conexao
  tela.setTextSize(1);
  if (WiFi.status() != WL_CONNECTED)      { tela.setTextColor(TFT_RED, COR_FUNDO);   tela.drawString("Wi-Fi desconectado", W / 2, 104); }
  else if (!client.connected())           { tela.setTextColor(TFT_RED, COR_FUNDO);   tela.drawString("Sem conexao com a central", W / 2, 104); }
  else                                    { tela.setTextColor(TFT_GREEN, COR_FUNDO); tela.drawString("Conectado a central", W / 2, 104); }

  // ultima dica recebida, se houver, no letreiro da parte de baixo
  letreiroX = 0;
  letreiroY = 119;
  desenharLetreiro();
}

// tela final da partida (vitoria ou derrota)
void desenharFim(bool vitoria) {
  uint16_t fundo = vitoria ? TFT_DARKGREEN : TFT_RED;
  tela.fillScreen(fundo);
  tela.setTextDatum(MC_DATUM);
  tela.setTextColor(TFT_WHITE, fundo);
  tela.setTextSize(3);
  tela.drawString(vitoria ? "DESARMADA!" : "BOOM!", W / 2, H / 2 - 10);
  tela.setTextSize(1);
  tela.drawString(vitoria ? "Bomba desarmada" : "Bomba detonada", W / 2, H / 2 + 25);
}

// mostra a ultima dica na faixa superior, no lugar dos numeros das colunas
void desenharDicaNoTopo() {
  if (grupoOrigemDica == 0) return;
  letreiroX = 0;
  letreiroY = 0;
  desenharLetreiro();
}

// recebe mensagens MQTT; apenas atualiza variaveis, a tela e tratada no loop
void callbackMqtt(char* topic, byte* payload, unsigned int length) {
  // copia o payload para uma string e remove quebras de linha e espacos finais
  char msg[length + 1];
  memcpy(msg, payload, length);
  msg[length] = '\0';
  while (length > 0 && (msg[length - 1] == '\r' || msg[length - 1] == '\n' || msg[length - 1] == ' ')) {
    msg[--length] = '\0';
  }
  Serial.printf("[MQTT] %s = %s\n", topic, msg);

  // mensagem da central fora da janela de retidas: prova que ela esta ligada
  bool topicoCentral = strcmp(topic, "jogo/tempo") == 0 || strcmp(topic, "jogo/modulos") == 0 ||
                       strcmp(topic, "jogo/estado") == 0 || strcmp(topic, "jogo/modulo/ativo") == 0 ||
                       strcmp(topic, "jogo/serial") == 0;
  if (topicoCentral && millis() - conectadoEm > JANELA_RETIDAS_MS) {
    ultimaMsgCentral = millis();
    novaMsgCentral = true;
  }
  if (strcmp(topic, "jogo/tempo") == 0 || strcmp(topic, "jogo/modulos") == 0) return;

  // guarda o estado e o modulo ativo para aplicar quando entrar no modo central
  if (strcmp(topic, "jogo/estado") == 0) {
    strncpy(estadoCentral, msg, sizeof(estadoCentral) - 1);
    estadoCentral[sizeof(estadoCentral) - 1] = '\0';
  } else if (strcmp(topic, "jogo/modulo/ativo") == 0) {
    ativoCentral = atoi(msg);
  }

  // fora do modo central, o controle de partida nao e aplicado
  if (modo != CENTRAL && (strcmp(topic, "jogo/estado") == 0 || strcmp(topic, "jogo/modulo/ativo") == 0)) return;

  // estado global da partida
  if (strcmp(topic, "jogo/estado") == 0) {
    if (strcmp(msg, "START") == 0) {
      // START retido chega de novo ao reconectar; so inicia partida nova se nao estava rodando
      if (!jogoRodando) { jogoRodando = true; resultadoFinal = 0; novaPartida = true; }
    } else if (strcmp(msg, "RESET") == 0) {
      jogoRodando = false; minhaVez = false; resultadoFinal = 0;
      moduloResolvido = false;
      digitalWrite(LED_VITORIA_PIN, LOW);
    } else if (strcmp(msg, "VICTORY") == 0) {
      jogoRodando = false; minhaVez = false; resultadoFinal = 1;
    } else if (strcmp(msg, "DEFEAT") == 0) {
      jogoRodando = false; minhaVez = false; resultadoFinal = 2;
    }
    precisaRedesenhar = true;
  }
  // modulo ativo: libera o jogo apenas na vez deste grupo
  else if (strcmp(topic, "jogo/modulo/ativo") == 0) {
    minhaVez = (atoi(msg) == MODULO_NUM);
    precisaRedesenhar = true;
  }
  // numero de serie da bomba
  else if (strcmp(topic, "jogo/serial") == 0) {
    strncpy(serialBomba, msg, sizeof(serialBomba) - 1);
    serialBomba[sizeof(serialBomba) - 1] = '\0';
    precisaRedesenhar = true;
  }
  // dica enviada por outro grupo: extrai o grupo de origem do topico
  else {
    int origem = 0, pos = 0;
    if (sscanf(topic, "jogo/modulo/" MODULO_ID "/dica/%d%n", &origem, &pos) == 1 && topic[pos] == '\0') {
      grupoOrigemDica = origem;
      strncpy(conteudoDica, msg, sizeof(conteudoDica) - 1);
      conteudoDica[sizeof(conteudoDica) - 1] = '\0';
      temDicaNova = true;
    }
  }
}

// conecta ao broker com LWT (OFFLINE automatico se cair) e assina os topicos
bool conectarMqtt() {
  if (!client.connect("Modulo_" MODULO_ID, "jogo/modulo/" MODULO_ID "/status", 0, true, "OFFLINE")) {
    Serial.printf("[MQTT] falha ao conectar (rc=%d)\n", client.state());
    return false;
  }
  // independente obrigatorio: fica OFFLINE para a central nao incluir o modulo na partida
  client.publish("jogo/modulo/" MODULO_ID "/status", FORCAR_INDEPENDENTE ? "OFFLINE" : "ONLINE", true);
  client.subscribe("jogo/estado");
  client.subscribe("jogo/serial");
  client.subscribe("jogo/modulo/ativo");
  client.subscribe("jogo/modulo/" MODULO_ID "/dica/+");
  client.subscribe("jogo/tempo");
  client.subscribe("jogo/modulos");

  // reinicia a deteccao: primeiro escuta, depois sonda se nada chegar
  conectadoEm = millis();
  etapaSondagem = 1;
  etapaDesde = conectadoEm;
  novaMsgCentral = false;
  Serial.println("[MQTT] conectado");
  return true;
}

// passa a jogar sozinho: comeca uma partida local imediatamente
void entrarModoIndependente() {
  modo = INDEPENDENTE;
  jogoRodando = true; minhaVez = true; resultadoFinal = 0;
  novaPartida = true;
  Serial.println("*** modo INDEPENDENTE: jogando sem central ***");
}

// passa a seguir a central, aplicando o ultimo estado e modulo ativo anunciados
void entrarModoCentral() {
  modo = CENTRAL;
  jogoRodando = false; resultadoFinal = 0;
  moduloResolvido = false;
  digitalWrite(LED_VITORIA_PIN, LOW);
  minhaVez = (ativoCentral == MODULO_NUM);
  if (strcmp(estadoCentral, "START") == 0)        { jogoRodando = true; novaPartida = true; }
  else if (strcmp(estadoCentral, "VICTORY") == 0) resultadoFinal = 1;
  else if (strcmp(estadoCentral, "DEFEAT") == 0)  resultadoFinal = 2;
  telaAtual = T_NENHUMA;
  precisaRedesenhar = true;
  Serial.println("*** modo CENTRAL: aguardando a vez do modulo ***");
}

// decide entre central e independente conforme as mensagens recebidas
void gerenciarCentral() {
  if (FORCAR_INDEPENDENTE) return;
  unsigned long agora = millis();
  bool conectado = (WiFi.status() == WL_CONNECTED) && client.connected();

  // sem broker por SEM_CENTRAL_MS: nao ha como seguir a central, joga sozinho
  if (!conectado) {
    if (desconectadoDesde == 0) desconectadoDesde = agora;
    if (modo != INDEPENDENTE && agora - desconectadoDesde > SEM_CENTRAL_MS) entrarModoIndependente();
    return;
  }
  desconectadoDesde = 0;

  // a central se manifestou: segue a central
  if (novaMsgCentral) {
    novaMsgCentral = false;
    etapaSondagem = 0;
    if (modo != CENTRAL) entrarModoCentral();
  }

  // partida em andamento sem jogo/tempo: a central caiu
  if (modo == CENTRAL && jogoRodando && agora - ultimaMsgCentral > SEM_CENTRAL_MS) {
    entrarModoIndependente();
    return;
  }

  // etapa 1 sem resposta: sai e entra de novo para a central publicar jogo/modulos
  if (etapaSondagem == 1 && agora - etapaDesde > ESCUTA_MS) {
    client.publish("jogo/modulo/" MODULO_ID "/status", "OFFLINE", true);
    client.publish("jogo/modulo/" MODULO_ID "/status", "ONLINE", true);
    etapaSondagem = 2;
    etapaDesde = agora;
  }

  // etapa 2 sem resposta: nao ha central, joga sozinho
  if (etapaSondagem == 2 && agora - etapaDesde > ESPERA_RESPOSTA_MS) {
    etapaSondagem = 0;
    if (modo != INDEPENDENTE) entrarModoIndependente();
  }

  // esperando fora da partida sem noticias da central: reconfirma se ela ainda esta ligada
  if (etapaSondagem == 0 && modo == CENTRAL && !jogoRodando && agora - ultimaMsgCentral > INTERVALO_SONDAGEM_MS) {
    etapaSondagem = 1;
    etapaDesde = agora;
  }
}

// mantem Wi-Fi e MQTT ativos; cada tentativa de conexao pode travar o loop por alguns segundos,
// entao durante a jogada as tentativas ficam espacadas (30 s) para a bola nao engasgar
void manterConexao() {
  static bool estavaConectado = false;
  bool conectado = (WiFi.status() == WL_CONNECTED) && client.connected();
  bool jogando = jogoRodando && minhaVez && !moduloResolvido;
  unsigned long intervalo = jogando ? 30000 : 3000;

  if (!conectado && WiFi.status() == WL_CONNECTED && millis() - ultimaTentativaMqtt > intervalo) {
    ultimaTentativaMqtt = millis();
    conectado = conectarMqtt();
  }
  if (conectado) client.loop();

  // atualiza o indicador de conexao na tela de espera
  if (conectado != estavaConectado) {
    estavaConectado = conectado;
    if (telaAtual == T_ESPERA) precisaRedesenhar = true;
  }
}

// converte coluna/linha no nome da celula (ex.: B4)
void nomeCelula(int coluna, int linha, char* out) {
  out[0] = 'A' + linha;
  snprintf(out + 1, 3, "%d", coluna + 1);
}

// envia as 4 posicoes das bombas para a central distribuir como dicas
void enviarDicasBombas() {
  dicasEnviadas = true;
  for (int i = 0; i < NUM_BOMBAS; i++) {
    char cel[4];
    nomeCelula(bombas[i].coluna, bombas[i].linha, cel);
    if (modo != CENTRAL) {
      char m[24];
      snprintf(m, sizeof(m), "dica: %s", cel);
      client.publish("jogo/modulo/" MODULO_ID "/teste", m);
    } else {
      client.publish("jogo/modulo/" MODULO_ID "/dica", cel);
    }
    Serial.printf("[DICA] bomba %s%s\n", cel, modo != CENTRAL ? " (independente, nao enviada a central)" : " -> central");
  }
}

// configura o MPU6050 no I2C (SDA 21, SCL 22); retorna false se o sensor nao responder
bool iniciarSensor() {
  Wire.begin(21, 22);
  if (!mpu.begin()) return false;
  // faixas do acelerometro e giroscopio e filtro passa-baixa interno
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  return true;
}

// leituras identicas seguidas indicam que o I2C parou (mau contato); reinicia o sensor
// um sensor real sempre tem um pouco de ruido, entao valores exatamente iguais nao acontecem
const int LEITURAS_CONGELADAS = 100;
int sensorReinicios = 0;

void vigiarSensor(const sensors_event_t& a) {
  static float ultX = 0, ultY = 0, ultZ = 0;
  static int repetidas = 0;
  if (a.acceleration.x == ultX && a.acceleration.y == ultY && a.acceleration.z == ultZ) repetidas++;
  else repetidas = 0;
  ultX = a.acceleration.x; ultY = a.acceleration.y; ultZ = a.acceleration.z;

  if (repetidas < LEITURAS_CONGELADAS) return;
  repetidas = 0;
  sensorReinicios++;
  Serial.printf("[SENSOR] leituras congeladas: reiniciando o MPU6050 (vez %d)\n", sensorReinicios);
  Wire.end();
  if (!iniciarSensor()) Serial.println("[SENSOR] MPU6050 nao respondeu; nova tentativa em seguida");
}

// reinicia a media de calibracao do sensor
void iniciarCalibracao() {
  calibrado = false;
  somaCalX = 0; somaCalY = 0; amostrasCal = 0;
  inicioCalibracao = millis();
}

// maquina de estados: aplica os pedidos do callback e define a tela atual
void atualizarEstado() {
  // nova partida: reseta o estado e gera um novo labirinto
  if (novaPartida) {
    novaPartida = false;
    moduloResolvido = false;
    strikes = 0;
    dicasEnviadas = false;
    digitalWrite(LED_VITORIA_PIN, LOW);
    gerarMapaValido();
    bolaX = INICIO_X; bolaY = INICIO_Y; velX = 0; velY = 0;
    telaAtual = T_NENHUMA;
  }

  // escolhe a tela de acordo com o estado da partida
  Tela desejada;
  const char* mensagem = "";
  if (resultadoFinal == 1)      desejada = T_VITORIA;
  else if (resultadoFinal == 2) desejada = T_DERROTA;
  else if (modo == DETECTANDO)  { desejada = T_ESPERA; mensagem = "PROCURANDO CENTRAL"; }
  else if (!jogoRodando)        { desejada = T_ESPERA; mensagem = "AGUARDANDO INICIO"; }
  else if (moduloResolvido)     desejada = T_LABIRINTO;
  else if (minhaVez)            desejada = T_LABIRINTO;
  else                          { desejada = T_ESPERA; mensagem = "AGUARDE SUA VEZ"; }

  // a vez do labirinto comecou com uma dica na tela: a dica sai para o jogo aparecer
  bool vaiJogar = (desejada == T_LABIRINTO && !moduloResolvido);
  if (dicaNaTela && vaiJogar) {
    dicaNaTela = false;
    telaAtual = T_NENHUMA;
  }

  // redesenha apenas quando a tela muda ou a tela de espera precisa ser atualizada (nunca por cima da dica)
  if (!dicaNaTela && (desejada != telaAtual || (precisaRedesenhar && desejada == T_ESPERA))) {
    if (desejada == T_ESPERA) desenharEspera(mensagem);
    else if (desejada == T_VITORIA) desenharFim(true);
    else if (desejada == T_DERROTA) desenharFim(false);
    // ao entrar no labirinto: inicia a calibracao e envia as dicas, ou exibe a dica se ja resolvido
    else if (desejada == T_LABIRINTO && telaAtual != T_LABIRINTO) {
      desenharMapa();
      desenharBola();
      if (moduloResolvido) desenharDicaNoTopo();
      else {
        iniciarCalibracao();
        if (!dicasEnviadas) enviarDicasBombas();
      }
    }
    telaAtual = desejada;
  }
  precisaRedesenhar = false;

  // dica nova: mostra em tela cheia, exceto durante a jogada (fica pendente ate a vez acabar)
  if (temDicaNova && !vaiJogar) {
    temDicaNova = false;
    Serial.printf("Dica recebida de G%d: %s\n", grupoOrigemDica, conteudoDica);
    dicaNaTela = true;
    inicioDicaMs = millis();
    desenharDica();
  }

  // fim do tempo da dica: forca o redesenho da tela anterior
  if (dicaNaTela && millis() - inicioDicaMs >= TEMPO_DICA_MS) {
    dicaNaTela = false;
    telaAtual = T_NENHUMA;
  }
}

// inicializacao do hardware, da rede e do modo de jogo
void setup() {
  Serial.begin(115200);
  // liga o backlight e deixa o LED de status apagado
  pinMode(LED_PIN, OUTPUT); digitalWrite(LED_PIN, HIGH);
  pinMode(LED_VITORIA_PIN, OUTPUT); digitalWrite(LED_VITORIA_PIN, LOW);
  tela.init();
  tela.setRotation(3);

  // cria o sprite do letreiro da dica (largura da tela x uma linha de texto)
  letreiroCriado = (letreiro.createSprite(W, LETREIRO_ALTURA) != nullptr);
  letreiroDicaCriado = (letreiroDica.createSprite(W, LETREIRO_DICA_ALTURA) != nullptr);

  // tela de carregamento
  tela.fillScreen(COR_FUNDO);
  tela.setTextColor(TFT_WHITE, COR_FUNDO);
  tela.setTextDatum(MC_DATUM);
  tela.setTextSize(2);
  tela.drawString("Conectando...", W / 2, H / 2);

  // inicializa o MPU6050 no I2C (SDA 21, SCL 22) e trava com aviso se nao encontrar
  if (!iniciarSensor()) {
    Serial.println("MPU6050 nao encontrado!");
    tela.fillScreen(COR_FUNDO);
    tela.setTextColor(TFT_RED, COR_FUNDO);
    tela.drawString("MPU6050 nao", W / 2, H / 2 - 12);
    tela.drawString("encontrado!", W / 2, H / 2 + 12);
    while (true) delay(500);
  }

  // semente aleatoria a partir do gerador de hardware do ESP32
  randomSeed(esp_random());

  // conecta ao Wi-Fi aguardando ate 10 s
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
  Serial.println(WiFi.status() == WL_CONNECTED ? "Wi-Fi conectado" : "Wi-Fi ainda nao conectou");

  // configura o broker e tenta a primeira conexao MQTT
  client.setServer(MQTT_BROKER, MQTT_PORT);
  // limita a espera pela resposta do broker (padrao da biblioteca e 15 s)
  client.setSocketTimeout(2);
  client.setCallback(callbackMqtt);
  if (WiFi.status() == WL_CONNECTED) conectarMqtt();
  ultimaTentativaMqtt = millis();

  // independente obrigatorio ou sem Wi-Fi: joga sozinho; senao procura a central
  pinMode(BTN_NOVO_LABIRINTO, INPUT);
  if (FORCAR_INDEPENDENTE || WiFi.status() != WL_CONNECTED) entrarModoIndependente();
  else modo = DETECTANDO;
}

// laco principal: rede, estado da partida, leitura do sensor e fisica da bola
void loop() {
  manterConexao();
  gerenciarCentral();

  // modo independente: botao GPIO35 gera labirinto novo (com intervalo minimo de 500 ms)
  static unsigned long ultimoBotao = 0;
  if (modo == INDEPENDENTE && digitalRead(BTN_NOVO_LABIRINTO) == LOW && millis() - ultimoBotao > 500) {
    ultimoBotao = millis();
    novaPartida = true;
  }

  atualizarEstado();
  atualizarLetreiro();
  atualizarLetreiroDica();

  // so processa o jogo durante a vez deste modulo e antes de resolver
  if (!(jogoRodando && minhaVez && !moduloResolvido)) {
    delay(10);
    return;
  }

  // leitura do acelerometro
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  vigiarSensor(a);

  // intervalo desde o ultimo quadro, limitado para evitar saltos
  unsigned long agora = millis();
  float dt = (agora - tempoAnterior) / 1000.0f;
  tempoAnterior = agora;

  if (dt > 0.05f) dt = 0.05f;
  if (dt <= 0.0f) dt = 0.001f;

  // mapeia os eixos do sensor para os eixos da tela
  float leituraX = SINAL_X * a.acceleration.y;
  float leituraY = SINAL_Y * a.acceleration.x;

  // filtro passa-baixa exponencial para suavizar o ruido
  filtroX += 0.15f * (leituraX - filtroX);
  filtroY += 0.15f * (leituraY - filtroY);

  // calibracao: media das leituras por 2 s define a referencia de nivel
  if (!calibrado) {
    somaCalX += filtroX; somaCalY += filtroY; amostrasCal++;
    if (agora - inicioCalibracao >= 2000) {
      refX = somaCalX / amostrasCal; refY = somaCalY / amostrasCal;
      filtroX = refX; filtroY = refY;
      calibrado = true; tempoAnterior = agora;
    }
    delay(5);
    return;
  }

  // inclinacao relativa a referencia, com zona morta para ignorar pequenas variacoes
  float inclinacaoX = filtroX - refX;
  float inclinacaoY = filtroY - refY;

  if (fabs(inclinacaoX) < ZONA_MORTA) inclinacaoX = 0;
  if (fabs(inclinacaoY) < ZONA_MORTA) inclinacaoY = 0;

  intencaoX = inclinacaoX;
  intencaoY = inclinacaoY;

  // velocidade alvo proporcional a inclinacao; a velocidade real converge de forma exponencial
  float alvoX = constrain(inclinacaoX * GANHO, -VELOCIDADE_MAX, VELOCIDADE_MAX);
  float alvoY = constrain(inclinacaoY * GANHO, -VELOCIDADE_MAX, VELOCIDADE_MAX);
  float k = 1.0f - expf(-RESPOSTA * dt);
  velX += (alvoX - velX) * k;
  velY += (alvoY - velY) * k;

  // zera velocidades residuais quando nao ha inclinacao
  if (alvoX == 0 && fabs(velX) < 1.0f) velX = 0;
  if (alvoY == 0 && fabs(velY) < 1.0f) velY = 0;

  // diagnostico: maior intervalo entre quadros, aceleracao bruta, inclinacao e velocidade
  if (DEBUG_SENSOR) {
    static unsigned long ultimoPrint = 0, ultimoQuadro = 0, maiorIntervalo = 0;
    unsigned long intervaloQuadro = agora - ultimoQuadro;
    ultimoQuadro = agora;
    if (intervaloQuadro > maiorIntervalo) maiorIntervalo = intervaloQuadro;
    if (agora - ultimoPrint >= 250) {
      ultimoPrint = agora;
      Serial.printf("[SENSOR] loop max %lu ms | acel x=%.2f y=%.2f z=%.2f | incl X=%.2f Y=%.2f | vel X=%.0f Y=%.0f | mqtt=%d\n",
                    maiorIntervalo, a.acceleration.x, a.acceleration.y, a.acceleration.z,
                    inclinacaoX, inclinacaoY, velX, velY, client.connected());
      maiorIntervalo = 0;
    }
  }

  int antigoX = roundf(bolaX), antigoY = roundf(bolaY);

  // move a bola; retorna true se houve reinicio, vitoria ou bomba
  if (moverBola(velX * dt, velY * dt, dt)) {
    delay(5);
    return;
  }

  // redesenha apenas se a posicao em pixels mudou
  if (roundf(bolaX) != antigoX || roundf(bolaY) != antigoY) {
    atualizarBola();
  }

  delay(5);
}