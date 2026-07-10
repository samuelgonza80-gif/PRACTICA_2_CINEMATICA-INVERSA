// ============================================================
//  ESCLAVO 3 — Control PID Articulación 3
//  Retroalimentación: encoder magnético AS5600 (I2C)
//  Comunicación maestro: SoftwareSerial (pines 10=RX, 11=TX)
//  Baudrate maestro: 57600
//
//  CONEXIÓN AS5600 (Nano):
//    SDA -> A4    SCL -> A5    VCC -> 5V del Nano    GND -> GND
//    Pull-ups externas 4.7k de SDA y SCL a 5V, del lado del Arduino
//    100 nF + 10 uF entre VCC y GND, pegados al módulo
//
//  CALIBRACIÓN:
//    1) Poner MODO_CALIBRAR = true, cargar, abrir Monitor Serie (115200)
//    2) Verificar MD=1 (imán detectado), AGC entre ~30 y ~220
//    3) Mover la articulación A MANO a su centro físico (data = 90)
//    4) Anotar el valor RAW mostrado -> copiarlo en RAW_CENTRO
//    5) Mover hacia el lado positivo: si "grados" baja en vez de subir,
//       cambiar SENTIDO a -1.0
//    6) Si hay reducción mecánica entre el eje medido y la articulación,
//       ajustar RELACION = grados_reales_articulacion / grados_del_sensor
//    7) Poner MODO_CALIBRAR = false y volver a cargar
// ============================================================

#include <SoftwareSerial.h>
#include <Wire.h>

// ---------- MODO DE CALIBRACIÓN ----------
const bool MODO_CALIBRAR = false;   // true = imprime datos por USB, motor deshabilitado

// ---------- CALIBRACIÓN AS5600 (ajustar según pasos de arriba) ----------
const int   RAW_CENTRO    = 3000;   // lectura RAW con la articulación en el centro físico
const float SENTIDO       = 1.0;    // 1.0 o -1.0 según el sentido de montaje del imán
const float RELACION      = 1.0;    // grados de articulación por grado del sensor
const float GRADOS_CENTRO = 125.0;  // centro físico en la escala 0–250 (data=90)

// Segundo punto de calibración (corrección del lado NEGATIVO):
// RAW medido con la articulación llevada A MANO al -90° FÍSICO real
// (verificado con escuadra). Dejar en -1 para desactivar la corrección.
const int   RAW_NEG90     = 1880;     // <-- MEDIR en modo CALIBRAR y colocar aquí

// ---------- REGISTROS AS5600 ----------
const uint8_t AS5600_ADDR  = 0x36;
const uint8_t REG_STATUS   = 0x0B;
const uint8_t REG_RAWANGLE = 0x0C;
const uint8_t REG_AGC      = 0x1A;

// ---------- FAILSAFE ----------
const int MAX_FALLOS_I2C = 5;       // lecturas fallidas consecutivas antes de parar motor
int  fallos_i2c   = 0;
bool sensor_ok    = false;
float ret_ultimo  = 512.0;          // última lectura válida (equivalente ADC)

// RX=10, TX=11
SoftwareSerial maestro(10, 11);

unsigned long t_tx = 0;
const unsigned long PERIODO_TX = 50;

const int CW_PIN  = 3;
const int CCW_PIN = 5;

float kp = 5.0;
float ki = 0.0001;
float kd = 2.0;

const float DEADBAND       = 3.0;    // en unidades de yT (~1.1°); subir si sigue temblando
const float DECAY_INTEGRAL = 0.95;   // disuelve el integral dentro de la banda
const int   PWM_MIN        = 15;     // PWM menor a esto no mueve el motor, solo zumba

const unsigned long TS_MS = 10;
unsigned long t_anterior  = 0;

float rT, yT, eT, iT, dT, uT;
float iT0 = 0.0;
float eT0 = 0.0;
const float UPPER =  255.0;
const float LOWER = -255.0;

int   data_in  = 0;
int   data_out = 0;
float grados_in, grados_out;
float Ref, Ret;
int   CW, CCW;
bool motor_parado = true;

String rx_buffer = "";

void setup()
{
  pinMode(CW_PIN,  OUTPUT);
  pinMode(CCW_PIN, OUTPUT);

  analogWrite(CW_PIN,  0);
  analogWrite(CCW_PIN, 0);

  // --- I2C robusto para cable largo (~60 cm) ---
  Wire.begin();
  Wire.setClock(100000);            // 100 kHz; bajar a 50000 si hay lecturas erráticas
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);  // evita que un fallo del bus congele el programa
#endif

  maestro.begin(57600);

  if (MODO_CALIBRAR)
  {
    Serial.begin(115200);
    Serial.println(F("=== MODO CALIBRACION AS5600 ==="));
  }
}

void loop()
{
  if (MODO_CALIBRAR)
  {
    ejecutarCalibracion();
    return;
  }

  leerMaestro();

  unsigned long t_actual = millis();
  if (t_actual - t_anterior >= TS_MS)
  {
    t_anterior = t_actual;
    ejecutarPID();

    if (millis() - t_tx >= PERIODO_TX)
    {
      t_tx = millis();
      maestro.println(data_out);
    }
  }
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
      else if (rx_buffer.length() > 0)
      {
        data_in      = constrain(rx_buffer.toInt(), 0, 180);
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

// ============================================================
//  LECTURA AS5600
// ============================================================

// Lee un registro de 16 bits (se usan los 12 bits bajos)
bool leerRegistro12(uint8_t reg, uint16_t &val)
{
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;   // repeated start
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) return false;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  val = ((hi << 8) | lo) & 0x0FFF;
  return true;
}

bool leerRegistro8(uint8_t reg, uint8_t &val)
{
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(AS5600_ADDR, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

uint16_t mediana3(uint16_t a, uint16_t b, uint16_t c)
{
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { uint16_t t = a; a = b; b = t; }
  return b;
}

// Convierte RAW (0–4095) a la escala interna 0–250.
// Lado POSITIVO: escala nominal del AS5600 (ya verificada precisa a +90).
// Lado NEGATIVO: si RAW_NEG90 está medido, se reescala con las cuentas
// reales entre el centro y el -90 físico, corrigiendo la no linealidad
// residual del montaje del imán.
float rawAGrados(uint16_t raw)
{
  int16_t delta = (int16_t)raw - (int16_t)RAW_CENTRO;
  if (delta >  2047) delta -= 4096;
  if (delta < -2048) delta += 4096;

  // Unidades internas nominales, ya con signo de articulación
  float unidades = SENTIDO * delta * (360.0 / 4096.0) * (250.0 / 180.0);

  // Corrección de dos puntos, solo en el lado negativo
  if (RAW_NEG90 >= 0 && unidades < 0.0)
  {
    int16_t deltaN = (int16_t)RAW_NEG90 - (int16_t)RAW_CENTRO;
    if (deltaN >  2047) deltaN -= 4096;
    if (deltaN < -2048) deltaN += 4096;

    // Lectura nominal (con signo) en el punto -90 físico
    float uN = SENTIDO * deltaN * (360.0 / 4096.0) * (250.0 / 180.0);

    // El -90 físico debe reportar exactamente -125 unidades
    if (uN < -1.0) unidades *= (125.0 / -uN);
  }

  return GRADOS_CENTRO + RELACION * unidades;
}

// Devuelve la posición en la MISMA escala que devolvía analogRead del pot
// (equivalente ADC 0–1023), para no tocar el resto de la lógica original.
bool leerSensor(float &ret_equiv)
{
  static uint16_t h0 = 0, h1 = 0;
  static byte n = 0;

  uint16_t r;
  if (!leerRegistro12(REG_RAWANGLE, r)) return false;

  uint16_t raw;
  if (n >= 2) raw = mediana3(h0, h1, r);
  else { raw = r; n++; }
  h0 = h1;
  h1 = r;

  float grados = rawAGrados(raw);
  grados = constrain(grados, 0.0, 250.0);

  ret_equiv = (grados + 85.0) * 676.0 / 250.0;
  return true;
}

// ============================================================
//  PID (lógica original intacta; solo cambia la fuente de Ret)
// ============================================================
void ejecutarPID()
{
  grados_in = data_in * 250.0 / 180.0;
  Ref       = (grados_in + 85.0) * 676.0 / 250.0;
  rT        = Ref * 1000.0 / 1023.0;

  // --- Lectura del AS5600 (sustituye a analogRead(POT_PIN)) ---
  float lectura;
  if (leerSensor(lectura))
  {
    fallos_i2c = 0;
    sensor_ok  = true;
    ret_ultimo = lectura;
  }
  else
  {
    fallos_i2c++;
    if (fallos_i2c >= MAX_FALLOS_I2C) sensor_ok = false;
#if defined(WIRE_HAS_TIMEOUT)
    Wire.clearWireTimeoutFlag();
#endif
  }
  Ret = ret_ultimo;   // ante fallo puntual, conserva la última lectura válida

  yT         = Ret * 1000.0 / 1023.0;
  grados_out = (Ret * 250.0 / 676.0) - 85.0;
  grados_out = constrain(grados_out, 0.0, 250.0);
  data_out   = (int)(grados_out * 180.0 / 250.0);

  // Failsafe: sin sensor confiable, el motor no se mueve
  if (motor_parado || !sensor_ok)
  {
    analogWrite(CW_PIN,  0);
    analogWrite(CCW_PIN, 0);
    iT0 = 0.0;
    eT0 = 0.0;
    return;
  }

  eT = rT - yT;
if (fabs(eT) < DEADBAND)
{
  eT = 0.0;
  iT0 = iT0 * DECAY_INTEGRAL;   // evita que el integral acumule y empuje el brazo
}

  iT = iT0 + ki * eT;
  dT = kd * (eT - eT0);
  uT = kp * eT + iT + dT;

  if (uT > UPPER)
  {
    uT = UPPER;
    iT = iT0;
  }
  else if (uT < LOWER)
  {
    uT = LOWER;
    iT = iT0;
  }

  if (uT > 0)
  {
    CW  = (int)uT;
    CCW = 0;
  }
  else if (uT < 0)
  {
    CW  = 0;
    CCW = (int)abs(uT);
  }
  else
  {
    CW  = 0;
    CCW = 0;
  }

  analogWrite(CW_PIN,  CW);
  analogWrite(CCW_PIN, CCW);

  if (data_in > data_out)
    analogWrite(6, 255);
  if (data_in < data_out)
    analogWrite(6, 80);

  iT0 = iT;
  eT0 = eT;
}

// ============================================================
//  MODO CALIBRAR: imprime RAW, grados, data_out y diagnóstico
//  del imán por USB cada 200 ms. Motor deshabilitado.
// ============================================================
void ejecutarCalibracion()
{
  analogWrite(CW_PIN,  0);
  analogWrite(CCW_PIN, 0);

  static unsigned long t_cal = 0;
  if (millis() - t_cal < 200) return;
  t_cal = millis();

  uint16_t raw;
  uint8_t  status, agc;

  bool ok_raw    = leerRegistro12(REG_RAWANGLE, raw);
  bool ok_status = leerRegistro8(REG_STATUS, status);
  bool ok_agc    = leerRegistro8(REG_AGC, agc);

  if (!ok_raw || !ok_status || !ok_agc)
  {
    Serial.println(F("ERROR I2C: revisar cableado, pull-ups y alimentacion"));
#if defined(WIRE_HAS_TIMEOUT)
    Wire.clearWireTimeoutFlag();
#endif
    return;
  }

  bool MD = status & 0x20;   // imán detectado
  bool ML = status & 0x10;   // imán demasiado débil / lejos
  bool MH = status & 0x08;   // imán demasiado fuerte / cerca

  float grados = rawAGrados(raw);
  int   d_out  = (int)(constrain(grados, 0.0, 250.0) * 180.0 / 250.0);

  Serial.print(F("RAW="));    Serial.print(raw);
  Serial.print(F("  grados=")); Serial.print(grados, 2);
  Serial.print(F("  data="));   Serial.print(d_out);
  Serial.print(F("  MD="));     Serial.print(MD);
  Serial.print(F("  ML="));     Serial.print(ML);
  Serial.print(F("  MH="));     Serial.print(MH);
  Serial.print(F("  AGC="));    Serial.println(agc);

  if (!MD) Serial.println(F("  >> IMAN NO DETECTADO: revisar montaje/entrehierro"));
  else if (ML) Serial.println(F("  >> Iman debil: acercar el iman al chip"));
  else if (MH) Serial.println(F("  >> Iman fuerte: alejar el iman del chip"));
}
