// Teste do motor por temporizador: ESP32 + HW-039 (BTS7960), sem botoes.
// Espera 5 s, faz 3 ciclos (abre 3 s, pausa 2 s, fecha 3 s, pausa 2 s) e desliga.
// Para repetir, aperte EN/RST no ESP32.

const int RPWM = 25;
const int LPWM = 26;
const int EN   = 27;   // R_EN + L_EN
const int LED  = 2;

const int VELOCIDADE = 150;             // 0 a 255
const unsigned long T_MOTOR = 3000;     // ms
const unsigned long T_PAUSA = 2000;     // ms
const int CICLOS = 3;

void parar() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
  digitalWrite(LED, LOW);
}

void girar(int pino, const char *nome) {
  Serial.printf("%s por %lu ms\n", nome, T_MOTOR);
  digitalWrite(LED, HIGH);
  unsigned long inicio = millis();
  for (int v = 0; v <= VELOCIDADE; v += 5) {   // partida suave
    analogWrite(pino, v);
    delay(10);
  }
  while (millis() - inicio < T_MOTOR) delay(10);
  parar();
  Serial.println("PARADO");
  delay(T_PAUSA);
}

void setup() {
  pinMode(EN, OUTPUT);
  digitalWrite(EN, LOW);                // ponte desligada durante o inicio
  pinMode(LED, OUTPUT);
  parar();

  Serial.begin(115200);
  for (int s = 5; s > 0; s--) {
    Serial.printf("Comeca em %d s\n", s);
    delay(1000);
  }

  digitalWrite(EN, HIGH);
  for (int i = 1; i <= CICLOS; i++) {
    Serial.printf("--- Ciclo %d de %d ---\n", i, CICLOS);
    girar(RPWM, "ABRIR");
    girar(LPWM, "FECHAR");
  }
  digitalWrite(EN, LOW);
  Serial.println("FIM. Aperte EN/RST para repetir.");
}

void loop() {}
