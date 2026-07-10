//  Comunicación: SoftwareSerial (pines 10=RX, 11=TX)
//  Baudrate: 57600


#include <SoftwareSerial.h>
#include <EEPROM.h>

SoftwareSerial maestro(10, 11);

const int CW_PIN   = 3;
const int CCW_PIN  = 5;
const int ENC_A    = 2;
const int ENC_B    = 4;
const int LS_NEG   = 6;
const int LS_POS   = 7;


const float GRADOS_BASE_POR_VUELTA_MOTOR = 45.0;

const float PULSOS_REV_MOTOR = 11.0;  
const float CUADRATURA       = 2.0;    
const float RELACION_CAJA    = 200.0;  

long PULSOS_180  = 0;   // Se mide tocando el switch de +90
long PULSOS_CERO = 0;   // PULSOS_180 / 2

enum Estado { HOMING_NEG90, HOMING_POS90, HOMING_CERO, NORMAL };
Estado estadoHoming = HOMING_NEG90;

volatile long pulsos = 0;

const int PWM_MAX = 180;
const int PWM_MAX_HOMING = 170;

float kp = 2.5;
float ki = 0.0005;
float kd = 3.0;

const unsigned long TS_MS = 10;
unsigned long t_anterior  = 0;

float rT, yT, eT, iT, dT, uT;
float iT0 = 0.0;
float eT0 = 0.0;
const float UPPER =  255.0;
const float LOWER = -255.0;

int  data_in  = 90;
int  data_out = 90;
int  CW, CCW;

unsigned long t_tx = 0;
const unsigned long PERIODO_TX = 50;

String rx_buffer = "";

const bool DEBUG = false;
bool motor_parado = false;
const int DATA_MIN = 1;
const int DATA_MAX = 179;

void contarPulso()
{
  if (digitalRead(ENC_B) == HIGH)
    pulsos--;
  else
    pulsos++;
}


int pulsosAData(long p)
{
  float grados = (p * 180.0 / PULSOS_180) - 90.0;   // -90° a +90°
  int d = (int)(grados + 90.5);                     // +0.5 = redondeo
  return constrain(d, 0, 180);
}

long dataAPulsos(int d)
{
  float grados = d - 90.0;                          // -90° a +90°
  return (long)((grados + 90.0) * PULSOS_180 / 180.0);
}

void aplicarPID(long pulsos_objetivo, bool saturar, int pwm_max)
{
  long pulsos_actual;
  noInterrupts();
    pulsos_actual = pulsos;
  interrupts();

  if (saturar)
    pulsos_actual = constrain(pulsos_actual, 0L, PULSOS_180);

  yT = (float)pulsos_actual;
  rT = (float)pulsos_objetivo;

  if (saturar)
    data_out = pulsosAData(pulsos_actual);

  eT = rT - yT;
  iT = iT0 + ki * eT;
  dT = kd * (eT - eT0);
  uT = kp * eT + iT + dT;

  if (uT > UPPER) { uT = UPPER; iT = iT0; }
  else if (uT < LOWER) { uT = LOWER; iT = iT0; }

  float pwm_salida = constrain(abs(uT), 0, pwm_max);

  if (uT > 0)      { CCW = (int)pwm_salida; CW = 0; }
  else if (uT < 0) { CCW = 0; CW = (int)pwm_salida; }
  else             { CW = 0; CCW = 0; }

  analogWrite(CW_PIN,  CW);
  analogWrite(CCW_PIN, CCW);

  iT0 = iT;
  eT0 = eT;
}

void detenerMotor()
{
  analogWrite(CW_PIN,  0);
  analogWrite(CCW_PIN, 0);
  iT0 = 0.0;
  eT0 = 0.0;
}

void setup()
{
  Serial.begin(9600);
  Serial.print("Grados base / vuelta motor (ref.): "); Serial.println(GRADOS_BASE_POR_VUELTA_MOTOR);

  pinMode(CW_PIN,  OUTPUT);
  pinMode(CCW_PIN, OUTPUT);
  detenerMotor();
  // --- Encoder ---
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), contarPulso, RISING);

  pinMode(LS_NEG, INPUT_PULLUP);
  pinMode(LS_POS, INPUT_PULLUP);

  maestro.begin(57600);

  noInterrupts();
    pulsos = 0;
  interrupts();
  estadoHoming = HOMING_NEG90;
  Serial.println("[HOMING] Fase 1: buscando -90° ");
}

void loop()
{
  unsigned long t_actual = millis();

  leerMaestro();

  switch (estadoHoming)
  {
    case HOMING_NEG90:
      if (digitalRead(LS_NEG) == LOW)
      {
        detenerMotor();
        delay(1000);
        noInterrupts();
          pulsos = 0;          // Cero de referencia en -90°
        interrupts();
        iT0 = 0.0; eT0 = 0.0;
        estadoHoming = HOMING_POS90;
        Serial.println("[HOMING] -90° encontrado. Fase 2: buscando +90°...");
      }
      else
      {
        if (t_actual - t_anterior >= TS_MS)
        {
          t_anterior = t_actual;
          aplicarPID(-100000L, false, PWM_MAX);
          if (DEBUG) { Serial.print("Pulsos: "); Serial.println(pulsos); }
        }
      }
      break;

    case HOMING_POS90:
      if (digitalRead(LS_POS) == LOW)
      {
        detenerMotor();
        delay(1000);

        long pulsos_max;
        noInterrupts(); pulsos_max = pulsos; interrupts();

        PULSOS_180  = pulsos_max;
        PULSOS_CERO = PULSOS_180 / 2;

        EEPROM.put(0, PULSOS_CERO);

        iT0 = 0.0; eT0 = 0.0;
        estadoHoming = HOMING_CERO;

        Serial.println("[HOMING] +90° encontrado.");
        Serial.print("PULSOS_180 medido:  "); Serial.println(PULSOS_180);
        Serial.print("PULSOS_CERO calculado: "); Serial.println(PULSOS_CERO);
      }
      else
      {
        if (t_actual - t_anterior >= TS_MS)
        {
          t_anterior = t_actual;
          aplicarPID(100000L, false, PWM_MAX);
          if (DEBUG) { Serial.print("Pulsos: "); Serial.println(pulsos); }
        }
      }
      break;

    case HOMING_CERO:
    {
      long pulsos_ahora;
      noInterrupts(); pulsos_ahora = pulsos; interrupts();

      if (abs(pulsos_ahora - PULSOS_CERO) <= 30)
      {
        detenerMotor();
        iT0 = 0.0; eT0 = 0.0;
        t_anterior = millis(); 
        data_in  = 90;
        data_out = pulsosAData(pulsos_ahora);
        estadoHoming = NORMAL;
      }
      else
      {
        if (t_actual - t_anterior >= TS_MS)
        {
          t_anterior = t_actual;
          aplicarPID(PULSOS_CERO, true, PWM_MAX_HOMING);
        }
      }
      break;
    }

    case NORMAL:
      if (motor_parado)
      {
        detenerMotor();

        long pulsos_paro;
        noInterrupts(); pulsos_paro = pulsos; interrupts();
        data_out = pulsosAData(constrain(pulsos_paro, 0L, PULSOS_180));

        t_anterior = t_actual;
      }
      else if (t_actual - t_anterior >= TS_MS)
      {
        t_anterior = t_actual;
        ejecutarPID();
      }

      if (t_actual - t_tx >= PERIODO_TX)
      {
        t_tx = t_actual;
        maestro.println(data_out);
      }
      break;
  }
}

bool esNumero(const String &s)
{
  if (s.length() == 0) return false;
  for (unsigned int i = 0; i < s.length(); i++)
    if (!isDigit(s.charAt(i))) return false;
  return true;
}

void leerMaestro()
{
  while (maestro.available())
  {
    char c = (char)maestro.read();
    if (c == '\n')
    {
      rx_buffer.trim();
      if (rx_buffer.equalsIgnoreCase("P"))
      {
        motor_parado = true;
      }
      else if (esNumero(rx_buffer))
      {
        data_in      = constrain(rx_buffer.toInt(), DATA_MIN, DATA_MAX);
        motor_parado = false;   
      }
      rx_buffer = "";
    }
    else
    {
      rx_buffer += c;
    }
  }
}

void ejecutarPID()
{
  long pulsos_actual;
  noInterrupts();
    pulsos_actual = pulsos;
  interrupts();

  pulsos_actual = constrain(pulsos_actual, 0L, PULSOS_180);

  aplicarPID(dataAPulsos(data_in), true, PWM_MAX);

  static unsigned long t_eeprom = 0;
  if (millis() - t_eeprom >= 2000)
  {
    t_eeprom = millis();
    EEPROM.put(0, pulsos_actual);
  }

  if (DEBUG)
  {
    Serial.print("REF: "); Serial.print(data_in);
    Serial.print("  |  RET: "); Serial.println(data_out);
  }
}
