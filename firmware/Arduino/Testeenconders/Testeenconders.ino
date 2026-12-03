// ==========================================================
// CONTROLE PI DE 4 MOTORES + ENCODERS
// Arduino Mega 2560
//
// M1: RPWM 12 | LPWM 11 | Encoder 3
// M2: RPWM 10 | LPWM  9 | Encoder 2
// M3: RPWM  8 | LPWM  7 | Encoder 18
// M4: RPWM  6 | LPWM  5 | Encoder 19
//
// SENTIDO FISICO DE FRENTE:
//
// M1 -> LPWM 11
// M2 -> RPWM 10
// M3 -> LPWM 7
// M4 -> RPWM 6
//
// CONTROLE:
// PI individual + referencia comum robusta
//
// VISUALIZACAO:
// - tabela a cada 1 segundo
// - velocidade instantanea
// - velocidade filtrada
// - meta
// - erro
// - PWM
// - resumo final completo
// ==========================================================


// ==========================================================
// ENCODERS
// ==========================================================

const byte ENC_M1 = 3;
const byte ENC_M2 = 2;
const byte ENC_M3 = 18;
const byte ENC_M4 = 19;

volatile unsigned long pulsosM1 = 0;
volatile unsigned long pulsosM2 = 0;
volatile unsigned long pulsosM3 = 0;
volatile unsigned long pulsosM4 = 0;


// ==========================================================
// MOTORES
// ==========================================================

const byte M1_RPWM = 12;
const byte M1_LPWM = 11;

const byte M2_RPWM = 10;
const byte M2_LPWM = 9;

const byte M3_RPWM = 8;
const byte M3_LPWM = 7;

const byte M4_RPWM = 6;
const byte M4_LPWM = 5;


// ==========================================================
// PWM
// ==========================================================

int pwmM1 = 180;
int pwmM2 = 180;
int pwmM3 = 180;
int pwmM4 = 180;

const int PWM_INICIAL = 180;

const int PWM_MIN = 0;
const int PWM_MAX = 255;

const int PASSO_PWM_MANUAL = 10;


// ==========================================================
// CONTROLE PI
// ==========================================================

float Kp = 0.55;
float Ki = 0.05;

// Pequena tolerancia antes de corrigir
const float ZONA_MORTA = 1.5;

// Controle a cada 500 ms
const unsigned long INTERVALO_CONTROLE = 500;

// Mostra tabela a cada 1 segundo
const unsigned long INTERVALO_DISPLAY = 1000;

// Teste automático
const unsigned long TEMPO_AUTOMATICO = 15000;

// Teste individual
const unsigned long TEMPO_INDIVIDUAL = 5000;

// Máxima alteração permitida por ciclo
const int AJUSTE_MAXIMO = 8;


// ==========================================================
// FILTRO DAS VELOCIDADES
// ==========================================================

// Guardamos as últimas 5 leituras de cada motor

const byte TAMANHO_FILTRO = 5;

float historicoM1[TAMANHO_FILTRO] = {0};
float historicoM2[TAMANHO_FILTRO] = {0};
float historicoM3[TAMANHO_FILTRO] = {0};
float historicoM4[TAMANHO_FILTRO] = {0};

byte indiceFiltro = 0;
byte amostrasFiltro = 0;


// ==========================================================
// INTEGRAIS
// ==========================================================

float integralM1 = 0;
float integralM2 = 0;
float integralM3 = 0;
float integralM4 = 0;

const float INTEGRAL_MAX = 40.0;


// ==========================================================
// ESTADO
// ==========================================================

byte motorSelecionado = 0;

bool motorRodando = false;
bool testeAutomatico = false;

unsigned long inicioTeste = 0;
unsigned long ultimoControle = 0;
unsigned long ultimoDisplay = 0;


// ==========================================================
// PULSOS INICIAIS
// ==========================================================

unsigned long inicioP1 = 0;
unsigned long inicioP2 = 0;
unsigned long inicioP3 = 0;
unsigned long inicioP4 = 0;


// ==========================================================
// PULSOS DO ULTIMO CICLO
// ==========================================================

unsigned long controleP1 = 0;
unsigned long controleP2 = 0;
unsigned long controleP3 = 0;
unsigned long controleP4 = 0;


// ==========================================================
// VELOCIDADE INSTANTANEA
// ==========================================================

float velocidadeM1 = 0;
float velocidadeM2 = 0;
float velocidadeM3 = 0;
float velocidadeM4 = 0;


// ==========================================================
// VELOCIDADE FILTRADA
// ==========================================================

float filtradaM1 = 0;
float filtradaM2 = 0;
float filtradaM3 = 0;
float filtradaM4 = 0;


// ==========================================================
// META
// ==========================================================

float metaAtual = 0;


// ==========================================================
// INTERRUPCOES
// ==========================================================

void ISR_M1() {
  pulsosM1++;
}

void ISR_M2() {
  pulsosM2++;
}

void ISR_M3() {
  pulsosM3++;
}

void ISR_M4() {
  pulsosM4++;
}


// ==========================================================
// LEITURA SEGURA DOS ENCODERS
// ==========================================================

void lerTodosPulsos(
  unsigned long &p1,
  unsigned long &p2,
  unsigned long &p3,
  unsigned long &p4
) {

  noInterrupts();

  p1 = pulsosM1;
  p2 = pulsosM2;
  p3 = pulsosM3;
  p4 = pulsosM4;

  interrupts();
}


unsigned long lerPulsoMotor(byte motor) {

  unsigned long valor = 0;

  noInterrupts();

  switch (motor) {

    case 1:
      valor = pulsosM1;
      break;

    case 2:
      valor = pulsosM2;
      break;

    case 3:
      valor = pulsosM3;
      break;

    case 4:
      valor = pulsosM4;
      break;
  }

  interrupts();

  return valor;
}


// ==========================================================
// LIMITAR PWM
// ==========================================================

int limitarPWM(int valor) {

  if (valor > PWM_MAX)
    valor = PWM_MAX;

  if (valor < PWM_MIN)
    valor = PWM_MIN;

  return valor;
}


// ==========================================================
// PARAR TODOS
// ==========================================================

void pararTodosMotores() {

  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, 0);

  analogWrite(M2_RPWM, 0);
  analogWrite(M2_LPWM, 0);

  analogWrite(M3_RPWM, 0);
  analogWrite(M3_LPWM, 0);

  analogWrite(M4_RPWM, 0);
  analogWrite(M4_LPWM, 0);
}


// ==========================================================
// APLICAR PWM NOS QUATRO
// ==========================================================

void aplicarPWMTodos() {

  // M1
  analogWrite(M1_RPWM, 0);
  analogWrite(M1_LPWM, pwmM1);

  // M2
  analogWrite(M2_LPWM, 0);
  analogWrite(M2_RPWM, pwmM2);

  // M3
  analogWrite(M3_RPWM, 0);
  analogWrite(M3_LPWM, pwmM3);

  // M4
  analogWrite(M4_LPWM, 0);
  analogWrite(M4_RPWM, pwmM4);
}


// ==========================================================
// ACIONAR MOTOR INDIVIDUAL
// ==========================================================

void acionarMotor(byte motor) {

  pararTodosMotores();

  switch (motor) {

    case 1:
      analogWrite(M1_RPWM, 0);
      analogWrite(M1_LPWM, pwmM1);
      break;

    case 2:
      analogWrite(M2_LPWM, 0);
      analogWrite(M2_RPWM, pwmM2);
      break;

    case 3:
      analogWrite(M3_RPWM, 0);
      analogWrite(M3_LPWM, pwmM3);
      break;

    case 4:
      analogWrite(M4_LPWM, 0);
      analogWrite(M4_RPWM, pwmM4);
      break;
  }
}


// ==========================================================
// META ROBUSTA
//
// Usa os dois valores centrais entre os 4 motores.
// Exemplo:
//
// 60, 67, 68, 80
//
// Meta = (67 + 68) / 2
//
// Isso reduz a influência de um valor muito alto
// ou muito baixo.
// ==========================================================

float calcularMetaRobusta(
  float a,
  float b,
  float c,
  float d
) {

  float valores[4] = {a, b, c, d};

  for (int i = 0; i < 3; i++) {

    for (int j = i + 1; j < 4; j++) {

      if (valores[j] < valores[i]) {

        float temp = valores[i];

        valores[i] = valores[j];
        valores[j] = temp;
      }
    }
  }

  return (valores[1] + valores[2]) / 2.0;
}


// ==========================================================
// FILTRO DE MEDIA MOVEL
// ==========================================================

float calcularMediaFiltro(float historico[]) {

  if (amostrasFiltro == 0)
    return 0;

  float soma = 0;

  for (byte i = 0; i < amostrasFiltro; i++) {

    soma += historico[i];
  }

  return soma / amostrasFiltro;
}


void atualizarFiltro() {

  historicoM1[indiceFiltro] = velocidadeM1;
  historicoM2[indiceFiltro] = velocidadeM2;
  historicoM3[indiceFiltro] = velocidadeM3;
  historicoM4[indiceFiltro] = velocidadeM4;


  indiceFiltro++;

  if (indiceFiltro >= TAMANHO_FILTRO) {

    indiceFiltro = 0;
  }


  if (amostrasFiltro < TAMANHO_FILTRO) {

    amostrasFiltro++;
  }


  filtradaM1 = calcularMediaFiltro(historicoM1);
  filtradaM2 = calcularMediaFiltro(historicoM2);
  filtradaM3 = calcularMediaFiltro(historicoM3);
  filtradaM4 = calcularMediaFiltro(historicoM4);
}


// ==========================================================
// RESET DO FILTRO
// ==========================================================

void resetarFiltro() {

  for (byte i = 0; i < TAMANHO_FILTRO; i++) {

    historicoM1[i] = 0;
    historicoM2[i] = 0;
    historicoM3[i] = 0;
    historicoM4[i] = 0;
  }

  indiceFiltro = 0;
  amostrasFiltro = 0;

  filtradaM1 = 0;
  filtradaM2 = 0;
  filtradaM3 = 0;
  filtradaM4 = 0;
}


// ==========================================================
// LIMITAR INTEGRAL
// ==========================================================

float limitarIntegral(float valor) {

  if (valor > INTEGRAL_MAX)
    valor = INTEGRAL_MAX;

  if (valor < -INTEGRAL_MAX)
    valor = -INTEGRAL_MAX;

  return valor;
}


// ==========================================================
// CONTROLE PI
// ==========================================================

int corrigirPWM(
  int pwmAtual,
  float velocidade,
  float meta,
  float &integral
) {

  float erro = meta - velocidade;


  if (abs(erro) <= ZONA_MORTA) {

    integral *= 0.90;

    return pwmAtual;
  }


  integral += erro;

  integral = limitarIntegral(integral);


  float correcao =
    Kp * erro +
    Ki * integral;


  int ajuste =
    (int)round(correcao);


  if (ajuste == 0) {

    if (erro > 0)
      ajuste = 1;

    else
      ajuste = -1;
  }


  if (ajuste > AJUSTE_MAXIMO)
    ajuste = AJUSTE_MAXIMO;

  if (ajuste < -AJUSTE_MAXIMO)
    ajuste = -AJUSTE_MAXIMO;


  return limitarPWM(
    pwmAtual + ajuste
  );
}


// ==========================================================
// MOSTRAR TABELA DURANTE O TESTE
// ==========================================================

void mostrarTabelaControle() {

  float tempo =
    (millis() - inicioTeste) / 1000.0;


  Serial.println();
  Serial.println("==============================================================");

  Serial.print("TEMPO: ");
  Serial.print(tempo, 1);
  Serial.print(" s");

  Serial.print("     META: ");
  Serial.print(metaAtual, 1);
  Serial.println(" p/s");

  Serial.println("--------------------------------------------------------------");

  Serial.println(
    "MOTOR | INST. | FILTRADA | ERRO | PWM"
  );

  Serial.println(
    "--------------------------------------------------------------"
  );


  Serial.print(" M1   | ");

  Serial.print(velocidadeM1, 1);
  Serial.print(" |   ");

  Serial.print(filtradaM1, 1);
  Serial.print("   | ");

  Serial.print(metaAtual - filtradaM1, 1);
  Serial.print(" | ");

  Serial.println(pwmM1);


  Serial.print(" M2   | ");

  Serial.print(velocidadeM2, 1);
  Serial.print(" |   ");

  Serial.print(filtradaM2, 1);
  Serial.print("   | ");

  Serial.print(metaAtual - filtradaM2, 1);
  Serial.print(" | ");

  Serial.println(pwmM2);


  Serial.print(" M3   | ");

  Serial.print(velocidadeM3, 1);
  Serial.print(" |   ");

  Serial.print(filtradaM3, 1);
  Serial.print("   | ");

  Serial.print(metaAtual - filtradaM3, 1);
  Serial.print(" | ");

  Serial.println(pwmM3);


  Serial.print(" M4   | ");

  Serial.print(velocidadeM4, 1);
  Serial.print(" |   ");

  Serial.print(filtradaM4, 1);
  Serial.print("   | ");

  Serial.print(metaAtual - filtradaM4, 1);
  Serial.print(" | ");

  Serial.println(pwmM4);


  Serial.println(
    "=============================================================="
  );
}


// ==========================================================
// ATUALIZAR CONTROLE
// ==========================================================

void atualizarControleAutomatico() {

  unsigned long agora = millis();


  if (
    agora - ultimoControle <
    INTERVALO_CONTROLE
  ) {

    return;
  }


  unsigned long tempoDecorrido =
    agora - ultimoControle;


  unsigned long p1;
  unsigned long p2;
  unsigned long p3;
  unsigned long p4;


  lerTodosPulsos(
    p1,
    p2,
    p3,
    p4
  );


  unsigned long d1 =
    p1 - controleP1;

  unsigned long d2 =
    p2 - controleP2;

  unsigned long d3 =
    p3 - controleP3;

  unsigned long d4 =
    p4 - controleP4;


  float fator =
    1000.0 /
    (float)tempoDecorrido;


  // ========================================================
  // VELOCIDADE INSTANTANEA
  // ========================================================

  velocidadeM1 = d1 * fator;
  velocidadeM2 = d2 * fator;
  velocidadeM3 = d3 * fator;
  velocidadeM4 = d4 * fator;


  // ========================================================
  // ATUALIZA FILTRO
  // ========================================================

  atualizarFiltro();


  // ========================================================
  // META
  //
  // O controle ainda usa a leitura atual.
  // O filtro é principalmente para visualização.
  // ========================================================

  metaAtual =
    calcularMetaRobusta(
      velocidadeM1,
      velocidadeM2,
      velocidadeM3,
      velocidadeM4
    );


  // ========================================================
  // PI
  // ========================================================

  pwmM1 =
    corrigirPWM(
      pwmM1,
      velocidadeM1,
      metaAtual,
      integralM1
    );


  pwmM2 =
    corrigirPWM(
      pwmM2,
      velocidadeM2,
      metaAtual,
      integralM2
    );


  pwmM3 =
    corrigirPWM(
      pwmM3,
      velocidadeM3,
      metaAtual,
      integralM3
    );


  pwmM4 =
    corrigirPWM(
      pwmM4,
      velocidadeM4,
      metaAtual,
      integralM4
    );


  aplicarPWMTodos();


  controleP1 = p1;
  controleP2 = p2;
  controleP3 = p3;
  controleP4 = p4;

  ultimoControle = agora;


  // ========================================================
  // DISPLAY A CADA 1 SEGUNDO
  // ========================================================

  if (
    agora - ultimoDisplay >=
    INTERVALO_DISPLAY
  ) {

    mostrarTabelaControle();

    ultimoDisplay = agora;
  }
}


// ==========================================================
// INICIAR AUTOMATICO
// ==========================================================

void iniciarAutomatico() {

  if (motorRodando)
    return;


  // ========================================================
  // RESET PWM
  // ========================================================

  pwmM1 = PWM_INICIAL;
  pwmM2 = PWM_INICIAL;
  pwmM3 = PWM_INICIAL;
  pwmM4 = PWM_INICIAL;


  // ========================================================
  // RESET PI
  // ========================================================

  integralM1 = 0;
  integralM2 = 0;
  integralM3 = 0;
  integralM4 = 0;


  // ========================================================
  // RESET VELOCIDADES
  // ========================================================

  velocidadeM1 = 0;
  velocidadeM2 = 0;
  velocidadeM3 = 0;
  velocidadeM4 = 0;

  metaAtual = 0;


  // ========================================================
  // RESET FILTRO
  // ========================================================

  resetarFiltro();


  // ========================================================
  // PULSOS
  // ========================================================

  lerTodosPulsos(
    inicioP1,
    inicioP2,
    inicioP3,
    inicioP4
  );


  controleP1 = inicioP1;
  controleP2 = inicioP2;
  controleP3 = inicioP3;
  controleP4 = inicioP4;


  inicioTeste = millis();

  ultimoControle = inicioTeste;
  ultimoDisplay = inicioTeste;


  testeAutomatico = true;
  motorRodando = true;


  Serial.println();
  Serial.println("==============================================================");
  Serial.println("                 CONTROLE PI INICIADO");
  Serial.println("==============================================================");

  Serial.print("PWM inicial: ");
  Serial.println(PWM_INICIAL);

  Serial.print("Kp: ");
  Serial.println(Kp, 2);

  Serial.print("Ki: ");
  Serial.println(Ki, 2);

  Serial.print("Controle: ");
  Serial.print(INTERVALO_CONTROLE);
  Serial.println(" ms");

  Serial.print("Filtro: ultimas ");
  Serial.print(TAMANHO_FILTRO);
  Serial.println(" amostras");

  Serial.print("Tempo: ");
  Serial.print(TEMPO_AUTOMATICO / 1000);
  Serial.println(" s");

  Serial.println();
  Serial.println("C = CANCELAR");

  Serial.println("==============================================================");


  aplicarPWMTodos();
}


// ==========================================================
// FINALIZAR AUTOMATICO
// ==========================================================

void finalizarAutomatico(bool cancelado) {

  pararTodosMotores();


  unsigned long fim = millis();


  unsigned long p1;
  unsigned long p2;
  unsigned long p3;
  unsigned long p4;


  lerTodosPulsos(
    p1,
    p2,
    p3,
    p4
  );


  unsigned long total1 =
    p1 - inicioP1;

  unsigned long total2 =
    p2 - inicioP2;

  unsigned long total3 =
    p3 - inicioP3;

  unsigned long total4 =
    p4 - inicioP4;


  float tempo =
    (fim - inicioTeste) / 1000.0;


  motorRodando = false;
  testeAutomatico = false;


  float media1 = total1 / tempo;
  float media2 = total2 / tempo;
  float media3 = total3 / tempo;
  float media4 = total4 / tempo;


  // ========================================================
  // MAIOR E MENOR MEDIA
  // ========================================================

  float maiorMedia = media1;
  float menorMedia = media1;


  if (media2 > maiorMedia)
    maiorMedia = media2;

  if (media3 > maiorMedia)
    maiorMedia = media3;

  if (media4 > maiorMedia)
    maiorMedia = media4;


  if (media2 < menorMedia)
    menorMedia = media2;

  if (media3 < menorMedia)
    menorMedia = media3;

  if (media4 < menorMedia)
    menorMedia = media4;


  float mediaGeral =
    (
      media1 +
      media2 +
      media3 +
      media4
    ) / 4.0;


  float diferencaMedia =
    maiorMedia - menorMedia;


  float diferencaPercentual = 0;


  if (mediaGeral > 0) {

    diferencaPercentual =
      (
        diferencaMedia /
        mediaGeral
      ) * 100.0;
  }


  // ========================================================
  // MAIOR E MENOR FILTRADA
  // ========================================================

  float maiorFiltrada = filtradaM1;
  float menorFiltrada = filtradaM1;


  if (filtradaM2 > maiorFiltrada)
    maiorFiltrada = filtradaM2;

  if (filtradaM3 > maiorFiltrada)
    maiorFiltrada = filtradaM3;

  if (filtradaM4 > maiorFiltrada)
    maiorFiltrada = filtradaM4;


  if (filtradaM2 < menorFiltrada)
    menorFiltrada = filtradaM2;

  if (filtradaM3 < menorFiltrada)
    menorFiltrada = filtradaM3;

  if (filtradaM4 < menorFiltrada)
    menorFiltrada = filtradaM4;


  // ========================================================
  // RELATORIO
  // ========================================================

  Serial.println();
  Serial.println();
  Serial.println("==============================================================");

  if (cancelado) {

    Serial.println(
      "                 TESTE AUTOMATICO CANCELADO"
    );
  }

  else {

    Serial.println(
      "                 TESTE AUTOMATICO FINALIZADO"
    );
  }

  Serial.println("==============================================================");


  Serial.print("Tempo total: ");
  Serial.print(tempo, 2);
  Serial.println(" s");


  // ========================================================
  // PULSOS
  // ========================================================

  Serial.println();
  Serial.println("-------------------- PULSOS TOTAIS --------------------------");

  Serial.print("M1: ");
  Serial.println(total1);

  Serial.print("M2: ");
  Serial.println(total2);

  Serial.print("M3: ");
  Serial.println(total3);

  Serial.print("M4: ");
  Serial.println(total4);


  // ========================================================
  // VELOCIDADE MEDIA
  // ========================================================

  Serial.println();
  Serial.println("---------------- VELOCIDADE MEDIA ---------------------------");

  Serial.print("M1: ");
  Serial.print(media1, 2);
  Serial.println(" p/s");

  Serial.print("M2: ");
  Serial.print(media2, 2);
  Serial.println(" p/s");

  Serial.print("M3: ");
  Serial.print(media3, 2);
  Serial.println(" p/s");

  Serial.print("M4: ");
  Serial.print(media4, 2);
  Serial.println(" p/s");


  Serial.println();

  Serial.print("Media geral: ");
  Serial.print(mediaGeral, 2);
  Serial.println(" p/s");


  Serial.print("Maior-menor: ");
  Serial.print(diferencaMedia, 2);
  Serial.println(" p/s");


  Serial.print("Diferenca percentual: ");
  Serial.print(diferencaPercentual, 2);
  Serial.println(" %");


  // ========================================================
  // VELOCIDADE FILTRADA FINAL
  // ========================================================

  Serial.println();
  Serial.println("------------- VELOCIDADE FILTRADA FINAL --------------------");

  Serial.print("M1: ");
  Serial.print(filtradaM1, 2);
  Serial.println(" p/s");

  Serial.print("M2: ");
  Serial.print(filtradaM2, 2);
  Serial.println(" p/s");

  Serial.print("M3: ");
  Serial.print(filtradaM3, 2);
  Serial.println(" p/s");

  Serial.print("M4: ");
  Serial.print(filtradaM4, 2);
  Serial.println(" p/s");


  Serial.println();

  Serial.print("Diferenca filtrada maior-menor: ");

  Serial.print(
    maiorFiltrada - menorFiltrada,
    2
  );

  Serial.println(" p/s");


  // ========================================================
  // PWM FINAL
  // ========================================================

  Serial.println();
  Serial.println("--------------------- PWM FINAL -----------------------------");

  Serial.print("M1: ");
  Serial.println(pwmM1);

  Serial.print("M2: ");
  Serial.println(pwmM2);

  Serial.print("M3: ");
  Serial.println(pwmM3);

  Serial.print("M4: ");
  Serial.println(pwmM4);


  // ========================================================
  // ULTIMA LEITURA BRUTA
  // ========================================================

  Serial.println();
  Serial.println("---------------- ULTIMA LEITURA BRUTA -----------------------");

  Serial.print("M1: ");
  Serial.print(velocidadeM1, 1);
  Serial.println(" p/s");

  Serial.print("M2: ");
  Serial.print(velocidadeM2, 1);
  Serial.println(" p/s");

  Serial.print("M3: ");
  Serial.print(velocidadeM3, 1);
  Serial.println(" p/s");

  Serial.print("M4: ");
  Serial.print(velocidadeM4, 1);
  Serial.println(" p/s");


  Serial.println();

  Serial.print("Meta final: ");
  Serial.print(metaAtual, 1);
  Serial.println(" p/s");


  // ========================================================
  // DIAGNOSTICO AUTOMATICO
  // ========================================================

  Serial.println();
  Serial.println("-------------------- DIAGNOSTICO ----------------------------");


  if (diferencaPercentual <= 2.0) {

    Serial.println(
      "RESULTADO: EXCELENTE SINCRONIZACAO"
    );
  }

  else if (diferencaPercentual <= 5.0) {

    Serial.println(
      "RESULTADO: BOA SINCRONIZACAO"
    );
  }

  else if (diferencaPercentual <= 10.0) {

    Serial.println(
      "RESULTADO: SINCRONIZACAO ACEITAVEL"
    );
  }

  else {

    Serial.println(
      "RESULTADO: NECESSARIO AJUSTAR CONTROLE"
    );
  }


  Serial.println("==============================================================");
}


// ==========================================================
// TESTE INDIVIDUAL
// ==========================================================

void iniciarIndividual() {

  if (motorSelecionado == 0) {

    Serial.println();
    Serial.println(
      "Selecione M1, M2, M3 ou M4."
    );

    return;
  }


  if (motorRodando)
    return;


  switch (motorSelecionado) {

    case 1:
      inicioP1 = lerPulsoMotor(1);
      break;

    case 2:
      inicioP2 = lerPulsoMotor(2);
      break;

    case 3:
      inicioP3 = lerPulsoMotor(3);
      break;

    case 4:
      inicioP4 = lerPulsoMotor(4);
      break;
  }


  inicioTeste = millis();

  motorRodando = true;
  testeAutomatico = false;


  Serial.println();
  Serial.println("=================================");

  Serial.print("TESTE INDIVIDUAL M");
  Serial.println(motorSelecionado);

  Serial.println("Tempo: 5 segundos");
  Serial.println("C = cancelar");

  Serial.println("=================================");


  acionarMotor(motorSelecionado);
}


// ==========================================================
// FINALIZAR INDIVIDUAL
// ==========================================================

void finalizarIndividual(bool cancelado) {

  pararTodosMotores();

  unsigned long pulsos = 0;


  switch (motorSelecionado) {

    case 1:

      pulsos =
        lerPulsoMotor(1) -
        inicioP1;

      break;


    case 2:

      pulsos =
        lerPulsoMotor(2) -
        inicioP2;

      break;


    case 3:

      pulsos =
        lerPulsoMotor(3) -
        inicioP3;

      break;


    case 4:

      pulsos =
        lerPulsoMotor(4) -
        inicioP4;

      break;
  }


  float tempo =
    (millis() - inicioTeste) /
    1000.0;


  motorRodando = false;


  Serial.println();
  Serial.println("=================================");

  if (cancelado)
    Serial.println("TESTE CANCELADO");

  else
    Serial.println("TESTE FINALIZADO");


  Serial.print("Motor: M");
  Serial.println(motorSelecionado);


  Serial.print("Pulsos: ");
  Serial.println(pulsos);


  if (tempo > 0) {

    Serial.print("Pulsos/s: ");

    Serial.println(
      pulsos / tempo,
      2
    );
  }


  Serial.println("=================================");
}


// ==========================================================
// MOSTRAR PULSOS
// ==========================================================

void mostrarPulsos() {

  unsigned long p1;
  unsigned long p2;
  unsigned long p3;
  unsigned long p4;


  lerTodosPulsos(
    p1,
    p2,
    p3,
    p4
  );


  Serial.println();
  Serial.println("=================================");
  Serial.println("         PULSOS ATUAIS");
  Serial.println("=================================");

  Serial.print("M1: ");
  Serial.println(p1);

  Serial.print("M2: ");
  Serial.println(p2);

  Serial.print("M3: ");
  Serial.println(p3);

  Serial.print("M4: ");
  Serial.println(p4);

  Serial.println("=================================");
}


// ==========================================================
// ZERAR PULSOS
// ==========================================================

void zerarPulsos() {

  if (motorRodando) {

    Serial.println();
    Serial.println(
      "Pare os motores antes de zerar."
    );

    return;
  }


  noInterrupts();

  pulsosM1 = 0;
  pulsosM2 = 0;
  pulsosM3 = 0;
  pulsosM4 = 0;

  interrupts();


  Serial.println();
  Serial.println("Pulsos zerados.");
}


// ==========================================================
// PWM SELECIONADO
// ==========================================================

int *PWMSelecionado() {

  switch (motorSelecionado) {

    case 1:
      return &pwmM1;

    case 2:
      return &pwmM2;

    case 3:
      return &pwmM3;

    case 4:
      return &pwmM4;
  }

  return NULL;
}


// ==========================================================
// AUMENTAR PWM
// ==========================================================

void aumentarPWM() {

  int *pwm = PWMSelecionado();


  if (pwm == NULL) {

    Serial.println(
      "Selecione um motor primeiro."
    );

    return;
  }


  *pwm += PASSO_PWM_MANUAL;

  *pwm = limitarPWM(*pwm);


  Serial.print("PWM M");
  Serial.print(motorSelecionado);
  Serial.print(" = ");
  Serial.println(*pwm);
}


// ==========================================================
// DIMINUIR PWM
// ==========================================================

void diminuirPWM() {

  int *pwm = PWMSelecionado();


  if (pwm == NULL) {

    Serial.println(
      "Selecione um motor primeiro."
    );

    return;
  }


  *pwm -= PASSO_PWM_MANUAL;

  *pwm = limitarPWM(*pwm);


  Serial.print("PWM M");
  Serial.print(motorSelecionado);
  Serial.print(" = ");
  Serial.println(*pwm);
}


// ==========================================================
// STATUS
// ==========================================================

void mostrarStatus() {

  Serial.println();
  Serial.println("========================================");
  Serial.println("                 STATUS");
  Serial.println("========================================");


  Serial.println("PWM:");

  Serial.print("M1: ");
  Serial.println(pwmM1);

  Serial.print("M2: ");
  Serial.println(pwmM2);

  Serial.print("M3: ");
  Serial.println(pwmM3);

  Serial.print("M4: ");
  Serial.println(pwmM4);


  Serial.println();

  Serial.print("Kp: ");
  Serial.println(Kp, 2);

  Serial.print("Ki: ");
  Serial.println(Ki, 2);


  Serial.println();

  Serial.println("VELOCIDADE FILTRADA:");

  Serial.print("M1: ");
  Serial.println(filtradaM1, 2);

  Serial.print("M2: ");
  Serial.println(filtradaM2, 2);

  Serial.print("M3: ");
  Serial.println(filtradaM3, 2);

  Serial.print("M4: ");
  Serial.println(filtradaM4, 2);


  Serial.println();

  Serial.print("Meta atual: ");
  Serial.print(metaAtual, 1);
  Serial.println(" p/s");


  Serial.print("Automatico: ");

  if (testeAutomatico)
    Serial.println("ATIVO");

  else
    Serial.println("PARADO");


  Serial.println("========================================");
}


// ==========================================================
// MENU
// ==========================================================

void mostrarMenu() {

  Serial.println();
  Serial.println("==========================================");
  Serial.println("   CONTROLE MOTORES + ENCODERS");
  Serial.println("==========================================");

  Serial.println();

  Serial.println("1 = selecionar M1");
  Serial.println("2 = selecionar M2");
  Serial.println("3 = selecionar M3");
  Serial.println("4 = selecionar M4");

  Serial.println();

  Serial.println(
    "G = teste individual por 5 s"
  );

  Serial.println(
    "A = controle automatico dos 4 por 15 s"
  );

  Serial.println();

  Serial.println("C = cancelar / parar");

  Serial.println();

  Serial.println(
    "+ = aumentar PWM selecionado"
  );

  Serial.println(
    "- = diminuir PWM selecionado"
  );

  Serial.println();

  Serial.println("P = mostrar pulsos");
  Serial.println("R = zerar pulsos");
  Serial.println("S = status");
  Serial.println("H = menu");

  Serial.println();

  Serial.print("PWM inicial = ");
  Serial.println(PWM_INICIAL);

  Serial.print("Kp = ");
  Serial.println(Kp, 2);

  Serial.print("Ki = ");
  Serial.println(Ki, 2);

  Serial.print("Filtro = ");
  Serial.print(TAMANHO_FILTRO);
  Serial.println(" amostras");

  Serial.println("==========================================");
}


// ==========================================================
// SETUP
// ==========================================================

void setup() {

  Serial.begin(115200);


  // Encoders

  pinMode(ENC_M1, INPUT_PULLUP);
  pinMode(ENC_M2, INPUT_PULLUP);
  pinMode(ENC_M3, INPUT_PULLUP);
  pinMode(ENC_M4, INPUT_PULLUP);


  attachInterrupt(
    digitalPinToInterrupt(ENC_M1),
    ISR_M1,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC_M2),
    ISR_M2,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC_M3),
    ISR_M3,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC_M4),
    ISR_M4,
    RISING
  );


  // Motores

  pinMode(M1_RPWM, OUTPUT);
  pinMode(M1_LPWM, OUTPUT);

  pinMode(M2_RPWM, OUTPUT);
  pinMode(M2_LPWM, OUTPUT);

  pinMode(M3_RPWM, OUTPUT);
  pinMode(M3_LPWM, OUTPUT);

  pinMode(M4_RPWM, OUTPUT);
  pinMode(M4_LPWM, OUTPUT);


  pararTodosMotores();

  delay(500);

  mostrarMenu();
}


// ==========================================================
// LOOP
// ==========================================================

void loop() {

  // ========================================================
  // TESTE EM ANDAMENTO
  // ========================================================

  if (motorRodando) {

    if (testeAutomatico) {

      atualizarControleAutomatico();


      if (
        millis() - inicioTeste >=
        TEMPO_AUTOMATICO
      ) {

        finalizarAutomatico(false);
      }
    }

    else {

      if (
        millis() - inicioTeste >=
        TEMPO_INDIVIDUAL
      ) {

        finalizarIndividual(false);
      }
    }
  }


  // ========================================================
  // SERIAL
  // ========================================================

  if (Serial.available() > 0) {

    char comando =
      Serial.read();


    if (
      comando == '\n' ||
      comando == '\r'
    ) {

      return;
    }


    if (
      comando >= 'a' &&
      comando <= 'z'
    ) {

      comando -= 32;
    }


    switch (comando) {


      case '1':

        if (!motorRodando) {

          motorSelecionado = 1;

          Serial.println();
          Serial.println("M1 selecionado.");

          Serial.print("PWM M1 = ");
          Serial.println(pwmM1);
        }

        break;


      case '2':

        if (!motorRodando) {

          motorSelecionado = 2;

          Serial.println();
          Serial.println("M2 selecionado.");

          Serial.print("PWM M2 = ");
          Serial.println(pwmM2);
        }

        break;


      case '3':

        if (!motorRodando) {

          motorSelecionado = 3;

          Serial.println();
          Serial.println("M3 selecionado.");

          Serial.print("PWM M3 = ");
          Serial.println(pwmM3);
        }

        break;


      case '4':

        if (!motorRodando) {

          motorSelecionado = 4;

          Serial.println();
          Serial.println("M4 selecionado.");

          Serial.print("PWM M4 = ");
          Serial.println(pwmM4);
        }

        break;


      case 'G':

        iniciarIndividual();

        break;


      case 'A':

        iniciarAutomatico();

        break;


      case 'C':

        if (motorRodando) {

          if (testeAutomatico)
            finalizarAutomatico(true);

          else
            finalizarIndividual(true);
        }

        else {

          pararTodosMotores();

          Serial.println(
            "Motores parados."
          );
        }

        break;


      case '+':

        if (!motorRodando)
          aumentarPWM();

        break;


      case '-':

        if (!motorRodando)
          diminuirPWM();

        break;


      case 'P':

        mostrarPulsos();

        break;


      case 'R':

        zerarPulsos();

        break;


      case 'S':

        mostrarStatus();

        break;


      case 'H':

        mostrarMenu();

        break;


      default:

        Serial.print(
          "Comando desconhecido: "
        );

        Serial.println(comando);

        break;
    }
  }
}