/*
 * ROBÔ MECANUM 4WD — INTERFACE DE BAIXO NÍVEL PARA ROS 2
 *
 * Hardware:
 * - Arduino Mega 2560
 * - 4 drivers BTS7960 / IBT-2
 * - 4 encoders ópticos de canal único (somente diagnóstico)
 * - LiDAR Delta-2D / STYTJ02YM na Serial2
 *
 * O Arduino NÃO executa navegação autônoma. Ele:
 * 1) recebe velocidades do notebook;
 * 2) aplica a cinemática mecanum;
 * 3) controla os quatro motores por PWM aberto, sem PI e sem encoder;
 * 4) lê os encoders apenas para telemetria, sem fechar o controle;
 * 5) decodifica o LiDAR em 360 graus;
 * 6) envia scan e odometria ao ROS 2.
 *
 * Comandos ASCII recebidos pela USB Serial (115200 baud):
 *   V,<vx_mm_s>,<vy_mm_s>,<wz_mrad_s>\n
 *   P\n  parada imediata
 *   Z\n  zera os encoders
 *
 * Convenção ROS:
 *   +X = frente
 *   +Y = esquerda
 *   +Z = giro anti-horário / esquerda
 *
 * IMPORTANTE:
 * - Inicia sempre parado.
 * - Watchdog para em 300 ms sem comando.
 * - Firmware de TESTE BRUTO: cada roda ativa recebe no mínimo 180 PWM.
 * - Primeiro teste curto no chão, em área livre, com parada acessível.
 * - A posição global é corrigida pelo LiDAR/SLAM no notebook.
 */

#include <math.h>
#include <string.h>

// ============================================================
// COMUNICAÇÃO
// ============================================================

const unsigned long BAUD_USB = 115200;
const unsigned long BAUD_LIDAR = 115200;
const unsigned long TIMEOUT_COMANDO_MS = 300;

// ============================================================
// LIDAR
// ============================================================

const uint8_t PINO_MOTOR_LIDAR = 44;
const uint8_t PWM_PARTIDA_LIDAR = 255;
const uint8_t PWM_TRABALHO_LIDAR = 200;
const unsigned long TEMPO_PARTIDA_LIDAR_MS = 2000;

// LiDAR TX/T -> Mega pino 17 (RX2)
// Mega pino 16 (TX2) desconectado.

const uint8_t LIDAR_CABECALHO = 0xAA;
const uint8_t LIDAR_TIPO = 0x61;
const uint8_t LIDAR_COMANDO_MEDICAO = 0xAD;
const uint8_t LIDAR_COMANDO_RPM = 0xAE;
const uint16_t TAMANHO_MAXIMO_QUADRO_LIDAR = 160;
const uint16_t TAMANHO_MINIMO_QUADRO_LIDAR = 11;

const uint16_t LIDAR_DISTANCIA_MIN_MM = 80;
const uint16_t LIDAR_DISTANCIA_MAX_MM = 6000;
const uint16_t LIDAR_SETORES = 180;
const float LIDAR_RESOLUCAO_GRAUS = 2.0f;

// Calibração já encontrada na montagem atual.
// O eixo frontal do robô corresponde a 270 graus do sensor.
float frenteSensorGraus = 270.0f;
bool inverterAngulosLidar = false;
const bool APLICAR_OFFSET_PACOTE = false;

uint8_t quadroLidar[TAMANHO_MAXIMO_QUADRO_LIDAR];
uint16_t indiceQuadroLidar = 0;
uint16_t tamanhoEsperadoLidar = 0;

uint16_t scanConstruindo[LIDAR_SETORES];
uint16_t scanPronto[LIDAR_SETORES];
uint16_t pontosScanConstruindo = 0;
bool scanDisponivelParaEnvio = false;
uint32_t sequenciaScan = 0;
float ultimoAnguloInicialPacote = -1.0f;
float rpmLidar = 0.0f;
unsigned long ultimoQuadroLidarMs = 0;
uint32_t errosChecksumLidar = 0;
uint32_t errosEstruturaLidar = 0;

// ============================================================
// MOTORES — BTS7960 / IBT-2
// ============================================================

// Pinagem validada no programa de bancada em 01/09/2026.

// M1 = dianteiro direito
const uint8_t M1_RPWM = 12;
const uint8_t M1_LPWM = 11;

// M2 = dianteiro esquerdo
const uint8_t M2_RPWM = 10;
const uint8_t M2_LPWM = 9;

// M3 = traseiro direito
const uint8_t M3_RPWM = 8;
const uint8_t M3_LPWM = 7;

// M4 = traseiro esquerdo
const uint8_t M4_RPWM = 6;
const uint8_t M4_LPWM = 5;

// Ordem lógica usada no ROS: FL, FR, RL, RR.
enum IndiceRoda {
  RODA_FL = 0,
  RODA_FR = 1,
  RODA_RL = 2,
  RODA_RR = 3
};

// ============================================================
// GEOMETRIA E CONTROLE MECANUM
// ============================================================

// Mesmos valores usados pela odometria e pela simulacao final.
const float RAIO_RODA_M = 0.055f;
const float ROBO_COMPRIMENTO_M = 0.551f;
const float ROBO_LARGURA_M = 0.430f;
const float K_MECANUM_M =
  ROBO_COMPRIMENTO_M * 0.5f + ROBO_LARGURA_M * 0.5f;

// Roda fonica no proprio eixo da roda: 23 furos, leitura em RISING.
// Uma volta da roda = uma volta do disco = 23 pulsos.
const float PULSOS_POR_VOLTA = 23.0f;

// Controle aberto escolhido para retirar os encoders da malha de velocidade.
const float VELOCIDADE_MAX_RODA_RAD_S = 10.0f;
const int PWM_MAX_MOVIMENTO = 215;
// Teste bruto solicitado: toda roda ativa recebe pelo menos 180 PWM.
// A partida continua suave pela rampa: 0 -> 180 em aproximadamente 0,9 s.
// Acima do piso, a velocidade solicitada acrescenta uma pequena parcela.
const int PWM_MINIMO_MOVIMENTO = 180;
const float GANHO_PWM_ABERTO_POR_RAD_S = 8.0f;
const int PASSO_RAMPA_PWM = 4;
const unsigned long INTERVALO_CONTROLE_MS = 20;
const unsigned long INTERVALO_VELOCIDADE_MS = 50;

// Sem compensação obtida por encoder neste teste bruto.
float fatorPwmRoda[4] = {
  1.00f,  // FL = M2
  1.00f,  // FR = M1
  1.00f,  // RL = M4
  1.00f   // RR = M3
};

float alvoRodaRadS[4] = {0, 0, 0, 0};
float medidaRodaRadS[4] = {0, 0, 0, 0};
int pwmAlvoRoda[4] = {0, 0, 0, 0};
int pwmAtualRoda[4] = {0, 0, 0, 0};
volatile int8_t direcaoEncoder[4] = {0, 0, 0, 0};

float comandoVxMps = 0.0f;
float comandoVyMps = 0.0f;
float comandoWzRadS = 0.0f;
unsigned long ultimoComandoMs = 0;
bool paradaPorWatchdog = true;

// ============================================================
// ENCODERS
// ============================================================

// M1 FR = pino 3
// M2 FL = pino 2
// M3 RR = pino 18
// M4 RL = pino 19
const uint8_t ENC_FR = 3;
const uint8_t ENC_FL = 2;
const uint8_t ENC_RR = 18;
const uint8_t ENC_RL = 19;

const unsigned long FILTRO_ENCODER_US = 1500;
const unsigned long TIMEOUT_PULSO_ENCODER_US = 1500000UL;
const float ALFA_VELOCIDADE_ENCODER = 0.25f;
volatile int32_t ticksEncoder[4] = {0, 0, 0, 0};
volatile unsigned long ultimoPulsoEncoderUs[4] = {0, 0, 0, 0};
volatile unsigned long periodoPulsoEncoderUs[4] = {0, 0, 0, 0};
volatile int8_t direcaoUltimoPulso[4] = {0, 0, 0, 0};
int32_t ticksVelocidadeAnterior[4] = {0, 0, 0, 0};
unsigned long ultimaAtualizacaoVelocidadeMs = 0;

// ============================================================
// PROTOCOLO BINÁRIO MEGA -> NOTEBOOK
// ============================================================

const uint8_t TX_CABECALHO_1 = 0xA5;
const uint8_t TX_CABECALHO_2 = 0x5A;
const uint8_t TX_TIPO_SCAN = 0x01;
const uint8_t TX_TIPO_ODOM = 0x02;
const uint8_t TX_VERSAO = 0x01;
// Bit exclusivo desta versão. Em repouso com LiDAR ativo, /base_status = 259.
const uint16_t ASSINATURA_FIRMWARE_PWM180 = 0x0100;

const uint16_t TX_MAX = 460;
uint8_t txBuffer[TX_MAX];
uint16_t txTamanho = 0;
uint16_t txIndice = 0;

uint32_t sequenciaOdom = 0;
unsigned long ultimoEnvioOdomMs = 0;
const unsigned long INTERVALO_ODOM_MS = 50;

// ============================================================
// PARSER DE COMANDOS ASCII
// ============================================================

char linhaComando[64];
uint8_t indiceLinhaComando = 0;

// ============================================================
// FUNÇÕES AUXILIARES
// ============================================================

uint16_t lerU16BE(const uint8_t *dados, uint16_t posicao) {
  return ((uint16_t)dados[posicao] << 8) | dados[posicao + 1];
}

int16_t lerI16BE(const uint8_t *dados, uint16_t posicao) {
  return (int16_t)lerU16BE(dados, posicao);
}

float normalizar360(float angulo) {
  while (angulo < 0.0f) angulo += 360.0f;
  while (angulo >= 360.0f) angulo -= 360.0f;
  return angulo;
}

float normalizarAssinado(float angulo) {
  angulo = normalizar360(angulo);
  if (angulo >= 180.0f) angulo -= 360.0f;
  return angulo;
}

float anguloSensorParaRobo(float anguloSensor) {
  float relativo = anguloSensor - frenteSensorGraus;
  if (inverterAngulosLidar) relativo = -relativo;
  return normalizarAssinado(relativo);
}

int aproximarInteiro(int atual, int alvo, int passo) {
  if (atual < alvo) {
    atual += passo;
    if (atual > alvo) atual = alvo;
  } else if (atual > alvo) {
    atual -= passo;
    if (atual < alvo) atual = alvo;
  }
  return atual;
}

int8_t sinalInteiro(int valor) {
  if (valor > 0) return 1;
  if (valor < 0) return -1;
  return 0;
}

// ============================================================
// MOTORES
// ============================================================

void aplicarPonteH(uint8_t pinoFrente, uint8_t pinoRe, int pwm) {
  pwm = constrain(pwm, -255, 255);
  analogWrite(pinoFrente, 0);
  analogWrite(pinoRe, 0);

  if (pwm > 0) {
    analogWrite(pinoFrente, pwm);
  } else if (pwm < 0) {
    analogWrite(pinoRe, -pwm);
  }
}

void aplicarRoda(uint8_t roda, int pwm) {
  pwm = constrain(pwm, -255, 255);

  switch (roda) {
    case RODA_FL:
      // M2: frente física em RPWM.
      aplicarPonteH(M2_RPWM, M2_LPWM, pwm);
      break;

    case RODA_FR:
      // M1: frente física em LPWM.
      aplicarPonteH(M1_LPWM, M1_RPWM, pwm);
      break;

    case RODA_RL:
      // M4: frente fisica em RPWM.
      aplicarPonteH(M4_RPWM, M4_LPWM, pwm);
      break;

    case RODA_RR:
      // M3: frente fisica em LPWM.
      aplicarPonteH(M3_LPWM, M3_RPWM, pwm);
      break;
  }
}

void pararMotoresImediatamente() {
  comandoVxMps = 0.0f;
  comandoVyMps = 0.0f;
  comandoWzRadS = 0.0f;

  for (uint8_t i = 0; i < 4; i++) {
    alvoRodaRadS[i] = 0.0f;
    medidaRodaRadS[i] = 0.0f;
    pwmAlvoRoda[i] = 0;
    pwmAtualRoda[i] = 0;
    direcaoEncoder[i] = 0;
    aplicarRoda(i, 0);
  }

  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) {
    ultimoPulsoEncoderUs[i] = 0;
    periodoPulsoEncoderUs[i] = 0;
    direcaoUltimoPulso[i] = 0;
  }
  interrupts();
}

void calcularAlvosMecanum() {
  const float vx = comandoVxMps;
  const float vy = comandoVyMps;
  const float wz = comandoWzRadS;
  const float k = K_MECANUM_M;
  const float r = RAIO_RODA_M;

  // Configuração mecanum em X.
  alvoRodaRadS[RODA_FL] = (vx - vy - k * wz) / r;
  alvoRodaRadS[RODA_FR] = (vx + vy + k * wz) / r;
  alvoRodaRadS[RODA_RL] = (vx + vy - k * wz) / r;
  alvoRodaRadS[RODA_RR] = (vx - vy + k * wz) / r;

  float maior = 0.0f;
  for (uint8_t i = 0; i < 4; i++) {
    maior = max(maior, fabs(alvoRodaRadS[i]));
  }

  if (maior > VELOCIDADE_MAX_RODA_RAD_S) {
    float escala = VELOCIDADE_MAX_RODA_RAD_S / maior;
    for (uint8_t i = 0; i < 4; i++) {
      alvoRodaRadS[i] *= escala;
    }
  }
}

int calcularPwmRoda(uint8_t roda) {
  float alvo = alvoRodaRadS[roda];
  float moduloAlvo = fabs(alvo);

  if (moduloAlvo < 0.12f) {
    return 0;
  }

  // Encoder deliberadamente fora da malha. A leitura continua disponível
  // na telemetria para diagnóstico, mas não aumenta nem reduz o PWM.
  float pwmBase =
    (float)PWM_MINIMO_MOVIMENTO +
    GANHO_PWM_ABERTO_POR_RAD_S * moduloAlvo;
  float pwmCorrigido = pwmBase;
  pwmCorrigido *= fatorPwmRoda[roda];

  int pwm = (int)round(constrain(
    pwmCorrigido,
    (float)PWM_MINIMO_MOVIMENTO,
    (float)PWM_MAX_MOVIMENTO
  ));

  return alvo > 0.0f ? pwm : -pwm;
}

void atualizarControleMotores() {
  static unsigned long ultimaAtualizacaoMs = 0;
  unsigned long agoraMs = millis();

  if (agoraMs - ultimaAtualizacaoMs < INTERVALO_CONTROLE_MS) {
    return;
  }
  ultimaAtualizacaoMs = agoraMs;

  bool comandoExpirou =
    ultimoComandoMs == 0 ||
    agoraMs - ultimoComandoMs > TIMEOUT_COMANDO_MS;

  if (comandoExpirou) {
    if (!paradaPorWatchdog) {
      paradaPorWatchdog = true;
      pararMotoresImediatamente();
    }
    return;
  }

if (
  fabs(comandoVxMps) < 0.001f &&
  fabs(comandoVyMps) < 0.001f &&
  fabs(comandoWzRadS) < 0.001f
) {
  ultimoComandoMs = 0;
  paradaPorWatchdog = true;
  pararMotoresImediatamente();
  return;
}
  paradaPorWatchdog = false;
  calcularAlvosMecanum();

  for (uint8_t i = 0; i < 4; i++) {
    pwmAlvoRoda[i] = calcularPwmRoda(i);
    pwmAtualRoda[i] = aproximarInteiro(
      pwmAtualRoda[i],
      pwmAlvoRoda[i],
      PASSO_RAMPA_PWM
    );

    direcaoEncoder[i] = sinalInteiro(pwmAtualRoda[i]);
    aplicarRoda(i, pwmAtualRoda[i]);
  }
}

// ============================================================
// ENCODERS
// ============================================================

void registrarPulsoEncoder(uint8_t roda) {
  unsigned long agoraUs = micros();
  unsigned long periodoUs = 0;
  int8_t direcao = direcaoEncoder[roda];

  // Encoder de canal unico: o sinal vem do comando aplicado ao motor.
  // Pulsos com a ponte parada sao ignorados para nao criar odometria falsa.
  if (direcao == 0) {
    return;
  }

  if (ultimoPulsoEncoderUs[roda] != 0) {
    periodoUs = agoraUs - ultimoPulsoEncoderUs[roda];
    if (periodoUs < FILTRO_ENCODER_US) {
      return;
    }
    if (direcaoUltimoPulso[roda] == direcao) {
      periodoPulsoEncoderUs[roda] = periodoUs;
    } else {
      periodoPulsoEncoderUs[roda] = 0;
    }
  }

  ultimoPulsoEncoderUs[roda] = agoraUs;
  direcaoUltimoPulso[roda] = direcao;

  if (direcao > 0) {
    ticksEncoder[roda]++;
  } else if (direcao < 0) {
    ticksEncoder[roda]--;
  }
}

void ISR_FL() { registrarPulsoEncoder(RODA_FL); }
void ISR_FR() { registrarPulsoEncoder(RODA_FR); }
void ISR_RL() { registrarPulsoEncoder(RODA_RL); }
void ISR_RR() { registrarPulsoEncoder(RODA_RR); }

void copiarTicks(int32_t copia[4]) {
  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) copia[i] = ticksEncoder[i];
  interrupts();
}

void copiarEstadoEncoders(
  int32_t ticks[4],
  unsigned long ultimosPulsosUs[4],
  unsigned long periodosUs[4],
  int8_t direcoes[4]
) {
  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) {
    ticks[i] = ticksEncoder[i];
    ultimosPulsosUs[i] = ultimoPulsoEncoderUs[i];
    periodosUs[i] = periodoPulsoEncoderUs[i];
    direcoes[i] = direcaoUltimoPulso[i];
  }
  interrupts();
}

void zerarEncoders() {
  noInterrupts();
  for (uint8_t i = 0; i < 4; i++) {
    ticksEncoder[i] = 0;
    ultimoPulsoEncoderUs[i] = 0;
    periodoPulsoEncoderUs[i] = 0;
    direcaoUltimoPulso[i] = 0;
  }
  interrupts();

  for (uint8_t i = 0; i < 4; i++) {
    ticksVelocidadeAnterior[i] = 0;
    medidaRodaRadS[i] = 0.0f;
  }
}

void atualizarVelocidadeRodas() {
  unsigned long agoraMs = millis();
  unsigned long dtMs = agoraMs - ultimaAtualizacaoVelocidadeMs;

  if (dtMs < INTERVALO_VELOCIDADE_MS) {
    return;
  }

  int32_t atuais[4];
  unsigned long ultimosPulsosUs[4];
  unsigned long periodosUs[4];
  int8_t direcoes[4];
  copiarEstadoEncoders(
    atuais,
    ultimosPulsosUs,
    periodosUs,
    direcoes
  );

  unsigned long agoraUs = micros();
  const float radPorPulso = (2.0f * PI) / PULSOS_POR_VOLTA;

  for (uint8_t i = 0; i < 4; i++) {
    int32_t delta = atuais[i] - ticksVelocidadeAnterior[i];
    ticksVelocidadeAnterior[i] = atuais[i];

    float velocidadeBruta = 0.0f;
    bool pulsoRecente =
      ultimosPulsosUs[i] != 0 &&
      agoraUs - ultimosPulsosUs[i] <= TIMEOUT_PULSO_ENCODER_US;

    if (pulsoRecente && periodosUs[i] > 0 && direcoes[i] != 0) {
      float moduloPorPeriodo =
        radPorPulso * 1000000.0f / (float)periodosUs[i];
      velocidadeBruta = direcoes[i] * moduloPorPeriodo;
    } else if (delta != 0) {
      // Primeiro pulso apos a partida: a janela de 50 ms seria muito
      // quantizada com apenas 23 pulsos/volta. Usa o alvo como estimativa
      // provisoria ate existir um periodo entre dois pulsos validos.
      int8_t sinalDelta = delta > 0 ? 1 : -1;
      velocidadeBruta = sinalDelta * fabs(alvoRodaRadS[i]);
    }

    velocidadeBruta = constrain(
      velocidadeBruta,
      -VELOCIDADE_MAX_RODA_RAD_S,
      VELOCIDADE_MAX_RODA_RAD_S
    );

    if (!pulsoRecente && pwmAtualRoda[i] == 0) {
      medidaRodaRadS[i] = 0.0f;
    } else {
      medidaRodaRadS[i] +=
        ALFA_VELOCIDADE_ENCODER *
        (velocidadeBruta - medidaRodaRadS[i]);
    }
  }

  ultimaAtualizacaoVelocidadeMs = agoraMs;
}

// ============================================================
// LIDAR — PARSER E SCAN 360°
// ============================================================

void limparScanConstruindo() {
  memset(scanConstruindo, 0, sizeof(scanConstruindo));
  pontosScanConstruindo = 0;
}

void finalizarVoltaSeNecessario(float anguloInicialSensor) {
  bool houveVolta =
    ultimoAnguloInicialPacote >= 300.0f &&
    anguloInicialSensor < 60.0f;

  if (houveVolta) {
    if (pontosScanConstruindo >= 25) {
      memcpy(scanPronto, scanConstruindo, sizeof(scanPronto));
      sequenciaScan++;
      scanDisponivelParaEnvio = true;
    }
    limparScanConstruindo();
  }

  ultimoAnguloInicialPacote = anguloInicialSensor;
}

void inserirPontoScan(float anguloSensor, uint16_t distanciaMm) {
  float anguloRobo = anguloSensorParaRobo(anguloSensor);
  int16_t indice = (int16_t)floor((anguloRobo + 180.0f) / LIDAR_RESOLUCAO_GRAUS);

  if (indice < 0 || indice >= (int16_t)LIDAR_SETORES) {
    return;
  }

  if (
    scanConstruindo[indice] == 0 ||
    distanciaMm < scanConstruindo[indice]
  ) {
    if (scanConstruindo[indice] == 0) pontosScanConstruindo++;
    scanConstruindo[indice] = distanciaMm;
  }
}

void resetarParserLidar() {
  indiceQuadroLidar = 0;
  tamanhoEsperadoLidar = 0;
}

bool checksumLidarValido(const uint8_t *quadro, uint16_t tamanho) {
  if (tamanho < 3) return false;

  uint32_t soma = 0;
  for (uint16_t i = 0; i < tamanho - 2; i++) soma += quadro[i];

  uint16_t calculado = soma & 0xFFFF;
  uint16_t recebido =
    ((uint16_t)quadro[tamanho - 2] << 8) |
    quadro[tamanho - 1];

  return calculado == recebido;
}

void processarQuadroLidar(const uint8_t *quadro, uint16_t tamanho) {
  if (tamanho < TAMANHO_MINIMO_QUADRO_LIDAR) {
    errosEstruturaLidar++;
    return;
  }

  if (
    quadro[0] != LIDAR_CABECALHO ||
    (quadro[3] != 0x00 && quadro[3] != 0x01) ||
    quadro[4] != LIDAR_TIPO
  ) {
    errosEstruturaLidar++;
    return;
  }

  uint16_t comprimentoInformado = lerU16BE(quadro, 1);
  uint16_t tamanhoPayload = lerU16BE(quadro, 6);

  if (
    tamanho != comprimentoInformado + 2 ||
    tamanho != tamanhoPayload + 10
  ) {
    errosEstruturaLidar++;
    return;
  }

  if (!checksumLidarValido(quadro, tamanho)) {
    errosChecksumLidar++;
    return;
  }

  uint8_t comando = quadro[5];
  const uint8_t *payload = &quadro[8];

  if (comando == LIDAR_COMANDO_RPM) {
    if (tamanhoPayload >= 1) rpmLidar = payload[0] * 3.0f;
    return;
  }

  if (comando != LIDAR_COMANDO_MEDICAO || tamanhoPayload < 8) {
    return;
  }

  uint16_t bytesAmostras = tamanhoPayload - 5;
  if (bytesAmostras % 3 != 0) {
    errosEstruturaLidar++;
    return;
  }

  uint16_t numeroAmostras = bytesAmostras / 3;
  if (numeroAmostras == 0 || numeroAmostras > 32) {
    errosEstruturaLidar++;
    return;
  }

  rpmLidar = payload[0] * 3.0f;
  int16_t offsetBruto = lerI16BE(payload, 1);
  uint16_t anguloInicialBruto = lerU16BE(payload, 3);
  float offsetGraus = offsetBruto * 0.01f;
  float anguloInicial = anguloInicialBruto * 0.01f;
  float passoAngular = 22.5f / numeroAmostras;

  finalizarVoltaSeNecessario(anguloInicial);

  uint16_t posicao = 5;
  for (uint16_t i = 0; i < numeroAmostras; i++) {
    uint8_t qualidade = payload[posicao];
    uint16_t distanciaBruta = lerU16BE(payload, posicao + 1);
    uint16_t distanciaMm = (uint16_t)(distanciaBruta * 0.25f);
    float angulo = anguloInicial + i * passoAngular;

    if (APLICAR_OFFSET_PACOTE) angulo += offsetGraus;
    angulo = normalizar360(angulo);

    if (
      qualidade > 0 &&
      distanciaMm >= LIDAR_DISTANCIA_MIN_MM &&
      distanciaMm <= LIDAR_DISTANCIA_MAX_MM
    ) {
      inserirPontoScan(angulo, distanciaMm);
    }

    posicao += 3;
  }

  ultimoQuadroLidarMs = millis();
}

void processarByteLidar(uint8_t valor) {
  if (indiceQuadroLidar == 0) {
    if (valor != LIDAR_CABECALHO) return;
    quadroLidar[indiceQuadroLidar++] = valor;
    return;
  }

  if (indiceQuadroLidar >= TAMANHO_MAXIMO_QUADRO_LIDAR) {
    resetarParserLidar();
    return;
  }

  quadroLidar[indiceQuadroLidar++] = valor;

  if (indiceQuadroLidar == 3) {
    uint16_t comprimento = lerU16BE(quadroLidar, 1);
    tamanhoEsperadoLidar = comprimento + 2;

    if (
      tamanhoEsperadoLidar < TAMANHO_MINIMO_QUADRO_LIDAR ||
      tamanhoEsperadoLidar > TAMANHO_MAXIMO_QUADRO_LIDAR
    ) {
      errosEstruturaLidar++;
      resetarParserLidar();
      return;
    }
  }

  if (
    tamanhoEsperadoLidar > 0 &&
    indiceQuadroLidar == tamanhoEsperadoLidar
  ) {
    processarQuadroLidar(quadroLidar, tamanhoEsperadoLidar);
    resetarParserLidar();
  }
}

void receberLidar() {
  while (Serial2.available() > 0) {
    int valor = Serial2.read();
    if (valor >= 0) processarByteLidar((uint8_t)valor);
  }
}

// ============================================================
// TRANSMISSÃO BINÁRIA NÃO BLOQUEANTE
// ============================================================

void adicionarU8(uint16_t &p, uint8_t valor) {
  txBuffer[p++] = valor;
}

void adicionarU16LE(uint16_t &p, uint16_t valor) {
  txBuffer[p++] = (uint8_t)(valor & 0xFF);
  txBuffer[p++] = (uint8_t)((valor >> 8) & 0xFF);
}

void adicionarI16LE(uint16_t &p, int16_t valor) {
  adicionarU16LE(p, (uint16_t)valor);
}

void adicionarU32LE(uint16_t &p, uint32_t valor) {
  txBuffer[p++] = (uint8_t)(valor & 0xFF);
  txBuffer[p++] = (uint8_t)((valor >> 8) & 0xFF);
  txBuffer[p++] = (uint8_t)((valor >> 16) & 0xFF);
  txBuffer[p++] = (uint8_t)((valor >> 24) & 0xFF);
}

void adicionarI32LE(uint16_t &p, int32_t valor) {
  adicionarU32LE(p, (uint32_t)valor);
}

bool transmissaoOcupada() {
  return txIndice < txTamanho;
}

void finalizarQuadroTx(uint16_t &p) {
  uint16_t checksum = 0;
  for (uint16_t i = 2; i < p; i++) checksum += txBuffer[i];
  adicionarU16LE(p, checksum);
  txTamanho = p;
  txIndice = 0;
}

void iniciarQuadroTx(uint8_t tipo, uint16_t tamanhoPayload, uint16_t &p) {
  p = 0;
  adicionarU8(p, TX_CABECALHO_1);
  adicionarU8(p, TX_CABECALHO_2);
  adicionarU8(p, tipo);
  adicionarU16LE(p, tamanhoPayload);
}

bool montarQuadroScan() {
  if (!scanDisponivelParaEnvio || transmissaoOcupada()) return false;

  const uint16_t tamanhoPayload =
    1 + 4 + 4 + 2 + 2 + 4 + 2 + LIDAR_SETORES * 2;

  uint16_t p;
  iniciarQuadroTx(TX_TIPO_SCAN, tamanhoPayload, p);
  adicionarU8(p, TX_VERSAO);
  adicionarU32LE(p, sequenciaScan);
  adicionarU32LE(p, millis());
  adicionarU16LE(p, (uint16_t)constrain((int)round(rpmLidar * 10.0f), 0, 65535));
  adicionarU16LE(p, LIDAR_SETORES);
  adicionarI32LE(p, -180000L);
  adicionarU16LE(p, 2000);

  for (uint16_t i = 0; i < LIDAR_SETORES; i++) {
    adicionarU16LE(p, scanPronto[i]);
  }

  finalizarQuadroTx(p);
  scanDisponivelParaEnvio = false;
  return true;
}

bool montarQuadroOdom() {
  unsigned long agoraMs = millis();
  if (transmissaoOcupada()) return false;
  if (agoraMs - ultimoEnvioOdomMs < INTERVALO_ODOM_MS) return false;

  ultimoEnvioOdomMs = agoraMs;
  sequenciaOdom++;

  const uint16_t tamanhoPayload = 1 + 4 + 4 + 16 + 8 + 8 + 2;
  uint16_t p;
  iniciarQuadroTx(TX_TIPO_ODOM, tamanhoPayload, p);
  adicionarU8(p, TX_VERSAO);
  adicionarU32LE(p, sequenciaOdom);
  adicionarU32LE(p, agoraMs);

  int32_t ticks[4];
  copiarTicks(ticks);
  for (uint8_t i = 0; i < 4; i++) adicionarI32LE(p, ticks[i]);

  for (uint8_t i = 0; i < 4; i++) {
    int16_t mrad = (int16_t)constrain(
      (long)round(medidaRodaRadS[i] * 1000.0f),
      -32768L,
      32767L
    );
    adicionarI16LE(p, mrad);
  }

  for (uint8_t i = 0; i < 4; i++) {
    adicionarI16LE(p, (int16_t)pwmAtualRoda[i]);
  }

  uint16_t status = ASSINATURA_FIRMWARE_PWM180;
  if (paradaPorWatchdog) status |= 0x0001;
  if (millis() - ultimoQuadroLidarMs <= 400) status |= 0x0002;
  adicionarU16LE(p, status);

  finalizarQuadroTx(p);
  return true;
}

void atenderTransmissaoUsb() {
  if (!transmissaoOcupada()) {
    if (!montarQuadroScan()) montarQuadroOdom();
  }

  if (!transmissaoOcupada()) return;

  int disponivel = Serial.availableForWrite();
  if (disponivel <= 0) return;

  uint16_t restante = txTamanho - txIndice;
  uint16_t bloco = min((uint16_t)disponivel, restante);
  bloco = min(bloco, (uint16_t)32);

  size_t enviados = Serial.write(&txBuffer[txIndice], bloco);
  txIndice += enviados;

  if (txIndice >= txTamanho) {
    txIndice = 0;
    txTamanho = 0;
  }
}

// ============================================================
// COMANDOS DO NOTEBOOK
// ============================================================

void processarLinhaComando(char *linha) {
  if (strcmp(linha, "P") == 0 || strcmp(linha, "p") == 0) {
    ultimoComandoMs = 0;
    paradaPorWatchdog = true;
    pararMotoresImediatamente();
    return;
  }

  if (strcmp(linha, "Z") == 0 || strcmp(linha, "z") == 0) {
    zerarEncoders();
    return;
  }

  if (linha[0] != 'V' && linha[0] != 'v') return;

  char *token = strtok(linha, ",");
  token = strtok(NULL, ",");
  if (!token) return;
  long vxMmS = atol(token);

  token = strtok(NULL, ",");
  if (!token) return;
  long vyMmS = atol(token);

  token = strtok(NULL, ",");
  if (!token) return;
  long wzMradS = atol(token);

  float vxRecebidoMps = vxMmS / 1000.0f;
  float vyRecebidoMps = vyMmS / 1000.0f;
  float wzRecebidoRadS = wzMradS / 1000.0f;

  comandoVxMps = constrain(vxRecebidoMps, -0.70f, 0.70f);
  comandoVyMps = constrain(vyRecebidoMps, -0.55f, 0.55f);
  comandoWzRadS = constrain(wzRecebidoRadS, -1.40f, 1.40f);
  ultimoComandoMs = millis();
  paradaPorWatchdog = false;
}

void receberComandosUsb() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      linhaComando[indiceLinhaComando] = '\0';
      if (indiceLinhaComando > 0) processarLinhaComando(linhaComando);
      indiceLinhaComando = 0;
      continue;
    }

    if (indiceLinhaComando < sizeof(linhaComando) - 1) {
      linhaComando[indiceLinhaComando++] = c;
    } else {
      indiceLinhaComando = 0;
    }
  }
}

// ============================================================
// SETUP E LOOP
// ============================================================

void configurarMotores() {
  pinMode(M1_LPWM, OUTPUT);
  pinMode(M1_RPWM, OUTPUT);
  pinMode(M2_LPWM, OUTPUT);
  pinMode(M2_RPWM, OUTPUT);
  pinMode(M3_LPWM, OUTPUT);
  pinMode(M3_RPWM, OUTPUT);
  pinMode(M4_LPWM, OUTPUT);
  pinMode(M4_RPWM, OUTPUT);
  pararMotoresImediatamente();
}

void configurarEncoders() {
  pinMode(ENC_FL, INPUT_PULLUP);
  pinMode(ENC_FR, INPUT_PULLUP);
  pinMode(ENC_RL, INPUT_PULLUP);
  pinMode(ENC_RR, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENC_FL), ISR_FL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_FR), ISR_FR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RL), ISR_RL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RR), ISR_RR, RISING);
}

void iniciarMotorLidar() {
  pinMode(PINO_MOTOR_LIDAR, OUTPUT);
  analogWrite(PINO_MOTOR_LIDAR, 0);
  delay(400);
  analogWrite(PINO_MOTOR_LIDAR, PWM_PARTIDA_LIDAR);
  delay(TEMPO_PARTIDA_LIDAR_MS);
  analogWrite(PINO_MOTOR_LIDAR, PWM_TRABALHO_LIDAR);
}

void setup() {
  Serial.begin(BAUD_USB);
  Serial2.begin(BAUD_LIDAR);

  configurarMotores();
  configurarEncoders();
  limparScanConstruindo();
  memset(scanPronto, 0, sizeof(scanPronto));
  zerarEncoders();
  iniciarMotorLidar();

  while (Serial2.available() > 0) Serial2.read();
  ultimoComandoMs = 0;
  paradaPorWatchdog = true;
}

void loop() {
  receberLidar();
  receberComandosUsb();
  atualizarVelocidadeRodas();
  atualizarControleMotores();
  analogWrite(PINO_MOTOR_LIDAR, PWM_TRABALHO_LIDAR);
  atenderTransmissaoUsb();
}
