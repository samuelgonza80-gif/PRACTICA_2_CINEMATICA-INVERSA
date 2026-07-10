//  ============================================================
//  ARDUINO MAESTRO — Robot Angular PRÁCTICA 2
//  Control de posición por CINEMÁTICA INVERSA y espacio de trabajo
//
//  - Serial0 (USB)  -> MATLAB   115200
//  - Serial1        -> ART_1    57600
//  - Serial2        -> ART_2    57600
//  - Serial3        -> ART_3    57600
//
//  LEDs (activo-bajo): Verde(RUN)=7, Rojo(STOP)=6, Ámbar(MOV)=5,
//                      Blanco(COM)=4, Azul(SINGULAR)=2  << NUEVO
//
//  TECLADO 4x4:
//    [1 RUN ][2 px+ ][3 py+ ][A pz+ ]
//    [4 STOP][5 px- ][6 py- ][B pz- ]
//    [7 H123][8 HQ1 ][9 HQ2 ][C HQ3 ]
//    [* CODO][0 --- ][# --- ][D --- ]
//
//  Trama a MATLAB (CSV, 50 ms):
//    px,py,pz,ref1,ref2,ref3,ret1,ret2,ret3,estado,codo,singular
//    px..pz  : cm, 1 decimal — ÚLTIMO INTENTO tecleado (válido o no).
//              Si fue rechazado, difiere de la posición real del robot
//              y la bandera 'singular' va en 1 (bloqueo activo).
//    ref1..3 : escala data 0-180 con 1 decimal (data = grados + 90)
//    ret1..3 : escala data 0-180 (enteros, de los esclavos)
//    estado  : 1=CORRIENDO 0=PARADO
//    codo    : 1=arriba 0=abajo
//    singular: 1=bloqueo activo (intento rechazado por espacio de
//              trabajo, límite articular o singularidad) o
//              configuración actual singular
//  ============================================================

#include <Servo.h>
#include <Keypad.h>
#include <math.h>

Servo gripper;
const int SERVO_PIN = 13;
int servo_pos = 60;

const int LED_VERDE  = 7;
const int LED_ROJO   = 6;
const int LED_AMBAR  = 5;
const int LED_BLANCO = 4;
const int LED_AZUL   = 2;     // NUEVO: configuración singular

const int PIN_PARO = 3;
bool paro_activo = false;
unsigned long t_paro_debounce = 0;
const unsigned long DEBOUNCE_PARO = 50;
int lectura_paro_anterior = HIGH;

const byte ROWS = 4;
const byte COLS = 4;

char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};

byte rowPins[ROWS] = {30, 31, 32, 33};
byte colPins[COLS] = {34, 35, 36, 37};

Keypad teclado = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

enum Estado { PARADO, CORRIENDO };
Estado estadoSistema = PARADO;

// ------------------- GEOMETRÍA (cm) -------------------
const float L0 = 7.5;
const float L1 = 16.5;
const float L2 = 22.0;
const float L3 = 23.0;
const float H_HOMBRO = L0 + L1;          // altura del eje de Q2

// Límites articulares en GRADOS (data = grados + 90)
const float Q_MIN[3] = { -89.0, -45.0, -90.0 };
const float Q_MAX[3] = {  89.0,  90.0,  90.0 };

// ------------------- MODO CALIBRACIÓN -------------------
const bool  MODO_CALIBRACION = false;
const float Q_CALIB[3] = { 0.0, 90.0, 0.0 };
const float Q_HOME[3] = { 0.0, 45.0, -45.0 };

// Umbral de singularidad sobre |det(J)| (cm^3)
const float UMBRAL_SING = 100.0;

// Restricciones del espacio de trabajo (ref.: prog13_LETang del profesor)
const float PZ_MIN     = 5.0;   // altura mínima sobre la superficie (alt_min)
const float RADIO_BASE = 6.0;   // radio de exclusión alrededor de la columna
                                // (alr_rob), aplica por debajo del hombro

const float PASO_CM = 1.0;               // incremento por tecla

// Topes de captura del objetivo tecleado (el usuario puede teclear más
// allá del alcance, pero no infinitamente lejos)
const float INT_XY_MAX = 50.0;
const float INT_Z_MIN  = 0.0;
const float INT_Z_MAX  = 75.0;

// ------------------- ESTADO CINEMÁTICO -------------------
float qref[3];                 // referencias articulares en GRADOS
float px, py, pz;              // posición VÁLIDA del efector (la del robot)
float pxi, pyi, pzi;           // último INTENTO tecleado (se muestra en MATLAB)
bool  codoArriba     = true;   // el reposo tiene q3 negativo (codo arriba)
bool  singularActual = false;  // el reposo operativo NO es singular
bool  alertaSingular = false;  // BLOQUEO: el último intento fue rechazado
                               // (espacio de trabajo, límite o singularidad);
                               // se libera al aceptar una coordenada válida

int ret1 = 90, ret2 = 180, ret3 = 90;   // retroalimentación (data 0-180)

String buf1 = "", buf2 = "", buf3 = "";

const unsigned long PERIODO_ENVIO    = 50;
const unsigned long PERIODO_INTERFAZ = 50;
unsigned long t_envio    = 0;
unsigned long t_interfaz = 0;

bool interfaz_conectada = false;
unsigned long t_ultimo_rx = 0;
const unsigned long TIMEOUT_INTERFAZ = 2000;

const bool DEBUG = false;

// ============================================================
//  CINEMÁTICA
// ============================================================

// Cinemática directa: q[°] -> (x, y, z) del efector
void cinematicaDirecta(const float q[3], float &x, float &y, float &z)
{
  float q1 = radians(q[0]);
  float q2 = radians(q[1]);
  float q3 = radians(q[2]);

  float r = L2 * cos(q2) + L3 * cos(q2 + q3);   // alcance horizontal
  x = r * cos(q1);
  y = r * sin(q1);
  z = H_HOMBRO + L2 * sin(q2) + L3 * sin(q2 + q3);
}

// Determinante de la matriz jacobiana de posición (cm^3)
// det(J) = L2*L3*sin(q3) * ( L2*cos(q2) + L3*cos(q2+q3) )
float jacobiano(const float q[3])
{
  float q2 = radians(q[1]);
  float q3 = radians(q[2]);
  return L2 * L3 * sin(q3) * (L2 * cos(q2) + L3 * cos(q2 + q3));
}

bool esSingular(const float q[3])
{
  return fabs(jacobiano(q)) < UMBRAL_SING;
}

// Cinemática inversa geométrica.
// Devuelve false si (x,y,z) es inalcanzable. qout en GRADOS.
// codoArr: false = codo abajo (q3 > 0), true = codo arriba (q3 < 0)
bool cinematicaInversa(float x, float y, float z, bool codoArr, float qout[3])
{
  float r  = sqrt(x * x + y * y);
  float zp = z - H_HOMBRO;
  float d2 = r * r + zp * zp;

  float dmax = L2 + L3;
  float dmin = fabs(L2 - L3);
  if (d2 > dmax * dmax + 1e-6) return false;   // fuera de alcance
  if (d2 < dmin * dmin - 1e-6) return false;   // dentro del hueco interno

  // q1: sobre el eje Z (r≈0) el giro de base es indefinido -> conservar actual
  if (r < 0.01)
    qout[0] = qref[0];
  else
    qout[0] = degrees(atan2(y, x));

  float cq3 = (d2 - L2 * L2 - L3 * L3) / (2.0 * L2 * L3);
  cq3 = constrain(cq3, -1.0, 1.0);
  float q3 = acos(cq3);                        // magnitud [0, pi]
  if (codoArr) q3 = -q3;

  float q2 = atan2(zp, r) - atan2(L3 * sin(q3), L2 + L3 * cos(q3));

  qout[1] = degrees(q2);
  qout[2] = degrees(q3);
  return true;
}

bool dentroLimites(const float q[3])
{
  for (int i = 0; i < 3; i++)
    if (q[i] < Q_MIN[i] - 0.5 || q[i] > Q_MAX[i] + 0.5) return false;
  return true;
}

// Valida un objetivo completo y devuelve el motivo:
//   0 = OK   1 = fuera del espacio de trabajo   2 = límite articular
//   3 = singularidad
// Regla de singularidad: se bloquea ENTRAR a una singularidad desde una
// configuración no singular; moverse estando ya en una sí se permite.
int validarObjetivo(float x, float y, float z, bool codoArr, float qout[3])
{
  // Restricciones físicas del espacio de trabajo (prog13 del profesor)
  if (z < PZ_MIN) return 1;                              // colisión con la superficie
  if (sqrt(x * x + y * y) < RADIO_BASE && z < H_HOMBRO + 2.0)
    return 1;                                            // colisión con la columna

  if (!cinematicaInversa(x, y, z, codoArr, qout)) return 1;   // inalcanzable
  if (!dentroLimites(qout))                       return 2;   // límite articular
  if (esSingular(qout) && !singularActual)        return 3;   // singularidad
  return 0;
}

// Fija la posición REAL del robot (referencias a esclavos).
// No toca el objetivo tecleado (pxi, pyi, pzi).
void adoptarPos(float x, float y, float z, const float qnuevo[3])
{
  px = x;  py = y;  pz = z;
  for (int i = 0; i < 3; i++) qref[i] = qnuevo[i];
  singularActual = esSingular(qref);
}

// Intenta llevar el robot al objetivo tecleado (pxi, pyi, pzi).
// - Si el objetivo completo es válido: va hasta él y libera la alerta.
// - Si no lo es: avanza en línea recta hacia él hasta el ÚLTIMO punto
//   válido ("hasta donde alcance"), deja la alerta encendida, y el
//   objetivo queda pendiente: si el usuario luego lo vuelve alcanzable
//   modificando otro eje, el robot completará el movimiento.
void actualizarObjetivo()
{
  float qn[3];

  if (validarObjetivo(pxi, pyi, pzi, codoArriba, qn) == 0)
  {
    adoptarPos(pxi, pyi, pzi, qn);
    alertaSingular = false;               // objetivo alcanzado
    return;
  }

  alertaSingular = true;                  // objetivo no alcanzable (aún)

  // Avance parcial: buscar sobre el segmento actual->objetivo, en pasos
  // de 0.5 cm, el último punto que pase todas las validaciones. No se
  // salta por encima de zonas no válidas.
  float dx = pxi - px, dy = pyi - py, dz = pzi - pz;
  float dist = sqrt(dx * dx + dy * dy + dz * dz);
  if (dist < 0.01) return;

  const float PASO_BUSQ = 0.5;
  int n = (int)(dist / PASO_BUSQ);
  float bx = px, by = py, bz = pz, bq[3];
  bool hay = false;

  for (int k = 1; k <= n; k++)
  {
    float t = (k * PASO_BUSQ) / dist;
    float x = px + t * dx, y = py + t * dy, z = pz + t * dz;
    if (validarObjetivo(x, y, z, codoArriba, qn) == 0)
    {
      bx = x;  by = y;  bz = z;
      for (int i = 0; i < 3; i++) bq[i] = qn[i];
      hay = true;
    }
    else break;
  }

  if (hay) adoptarPos(bx, by, bz, bq);
}

// El teclado SIEMPRE modifica el objetivo (nunca se bloquea la captura);
// el robot lo persigue hasta donde el espacio de trabajo lo permita.
void moverEfector(float dx, float dy, float dz)
{
  if (MODO_CALIBRACION) return;          // en calibración no hay movimiento
  if (estadoSistema != CORRIENDO) return;

  pxi = constrain(pxi + dx, -INT_XY_MAX, INT_XY_MAX);
  pyi = constrain(pyi + dy, -INT_XY_MAX, INT_XY_MAX);
  pzi = constrain(pzi + dz,  INT_Z_MIN,  INT_Z_MAX);

  actualizarObjetivo();

  if (DEBUG)
  {
    Serial.print(F("[OBJ] ("));
    Serial.print(pxi); Serial.print(','); Serial.print(pyi); Serial.print(','); Serial.print(pzi);
    Serial.print(F(") robot=("));
    Serial.print(px);  Serial.print(',');  Serial.print(py); Serial.print(',');  Serial.print(pz);
    Serial.print(F(") "));
    Serial.println(alertaSingular ? F("BLOQUEADO") : F("OK"));
  }
}

// Cambio de configuración de codo: se voltea el codo en la posición
// actual del robot y luego se persigue de nuevo el objetivo tecleado.
void cambiarCodo()
{
  if (MODO_CALIBRACION) return;          // en calibración no aplica
  if (estadoSistema != CORRIENDO) return;

  float qn[3];
  bool nuevoCodo = !codoArriba;
  int res = validarObjetivo(px, py, pz, nuevoCodo, qn);

  if (res == 0)
  {
    codoArriba = nuevoCodo;
    adoptarPos(px, py, pz, qn);
    actualizarObjetivo();                // re-perseguir el objetivo con el nuevo codo
    if (DEBUG) { Serial.print(F("[CODO] ")); Serial.println(codoArriba ? F("ARRIBA") : F("ABAJO")); }
  }
  else
  {
    alertaSingular = true;   // rama de codo no válida en la posición actual
    if (DEBUG) { Serial.print(F("[CODO] IGNORADO, motivo ")); Serial.println(res); }
  }
}

// Home articular (i = 0,1,2) o total (i = -1).
// Tras el home se recalcula (px,py,pz) por cinemática directa
// para que el estado cartesiano quede consistente.
void homeArticulacion(int i)
{
  if (estadoSistema != CORRIENDO) return;

  const float *h = MODO_CALIBRACION ? Q_CALIB : Q_HOME;

  if (i < 0)
    for (int k = 0; k < 3; k++) qref[k] = h[k];
  else
    qref[i] = h[i];

  cinematicaDirecta(qref, px, py, pz);
  px = lround(px);  py = lround(py);  pz = lround(pz);   // cm ENTEROS
  pxi = px;  pyi = py;  pzi = pz;
  singularActual = esSingular(qref);
  alertaSingular = false;
  if (qref[2] >= 0) codoArriba = false; else codoArriba = true;
}

// Reposo total (arranque y liberación de paro): no exige CORRIENDO
void irAReposo()
{
  const float *h = MODO_CALIBRACION ? Q_CALIB : Q_HOME;
  for (int k = 0; k < 3; k++) qref[k] = h[k];
  cinematicaDirecta(qref, px, py, pz);
  px = lround(px);  py = lround(py);  pz = lround(pz);   // cm ENTEROS
  pxi = px;  pyi = py;  pzi = pz;
  codoArriba     = (h[2] < 0);        // derivado del signo de q3 en reposo
  singularActual = esSingular(qref);
  alertaSingular = false;
}

// ============================================================
//  SETUP / LOOP
// ============================================================
void setup()
{
  Serial.begin(115200);
  Serial1.begin(57600);
  Serial2.begin(57600);
  Serial3.begin(57600);

  // Banner de versión: visible en el Monitor Serie; MATLAB lo ignora
  // (toda línea que no tenga 12 campos numéricos se descarta).
  Serial.println(F("MAESTRO_P2_v5"));

  gripper.attach(SERVO_PIN);
  gripper.write(servo_pos);

  pinMode(LED_VERDE,  OUTPUT); digitalWrite(LED_VERDE,  HIGH);
  pinMode(LED_ROJO,   OUTPUT); digitalWrite(LED_ROJO,   HIGH);
  pinMode(LED_AMBAR,  OUTPUT); digitalWrite(LED_AMBAR,  HIGH);
  pinMode(LED_BLANCO, OUTPUT); digitalWrite(LED_BLANCO, HIGH);
  pinMode(LED_AZUL,   OUTPUT); digitalWrite(LED_AZUL,   HIGH);
  pinMode(PIN_PARO, INPUT);

  irAReposo();
  actualizarLEDs();
}

void loop()
{
  unsigned long ahora = millis();

  procesarParoEmergencia(ahora);
  procesarTeclado();

  leerEsclavo(Serial1, buf1, ret1);
  leerEsclavo(Serial2, buf2, ret2);
  leerEsclavo(Serial3, buf3, ret3);

  if (ahora - t_envio >= PERIODO_ENVIO)
  {
    t_envio = ahora;
    if (estadoSistema == CORRIENDO)
      enviarReferencias();
    else
      enviarParoMotores();
  }

  if (ahora - t_interfaz >= PERIODO_INTERFAZ)
  {
    t_interfaz = ahora;
    enviarMATLAB();
  }

  if (Serial.available())
  {
    Serial.read();
    t_ultimo_rx = ahora;
    interfaz_conectada = true;
  }
  if (ahora - t_ultimo_rx > TIMEOUT_INTERFAZ)
    interfaz_conectada = false;

  digitalWrite(LED_BLANCO, interfaz_conectada ? LOW : HIGH);

  int d1 = dataDe(qref[0]), d2 = dataDe(qref[1]), d3 = dataDe(qref[2]);
  bool en_movimiento = (abs(d1 - ret1) > 3) ||
                       (abs(d2 - ret2) > 3) ||
                       (abs(d3 - ret3) > 3);
  digitalWrite(LED_AMBAR, en_movimiento ? LOW : HIGH);

  // LED AZUL: configuración singular actual O intento de posición singular
  digitalWrite(LED_AZUL, (singularActual || alertaSingular) ? LOW : HIGH);
}

// ============================================================
//  TECLADO
// ============================================================
void procesarTeclado()
{
  char tecla = teclado.getKey();
  if (paro_activo) return;
  if (!tecla) return;

  switch (tecla)
  {
    case '1':  estadoSistema = CORRIENDO; actualizarLEDs(); break;   // RUN
    case '4':  estadoSistema = PARADO;    actualizarLEDs(); break;   // STOP

    case '2':  moverEfector(+PASO_CM, 0, 0); break;   // px+
    case '5':  moverEfector(-PASO_CM, 0, 0); break;   // px-
    case '3':  moverEfector(0, +PASO_CM, 0); break;   // py+
    case '6':  moverEfector(0, -PASO_CM, 0); break;   // py-
    case 'A':  moverEfector(0, 0, +PASO_CM); break;   // pz+
    case 'B':  moverEfector(0, 0, -PASO_CM); break;   // pz-

    case '7':  homeArticulacion(-1); break;   // HQ123
    case '8':  homeArticulacion(0);  break;   // HQ1
    case '9':  homeArticulacion(1);  break;   // HQ2
    case 'C':  homeArticulacion(2);  break;   // HQ3

    case '*':  cambiarCodo(); break;          // Cambio codo arriba/abajo

    default: break;
  }
}

// ============================================================
//  COMUNICACIÓN
// ============================================================
int dataDe(float grados)                 // grados -> data 0-180
{
  return constrain((int)lround(grados + 90.0), 0, 180);
}

void enviarReferencias()
{
  Serial1.println(dataDe(qref[0]));
  Serial2.println(dataDe(qref[1]));
  Serial3.println(dataDe(qref[2]));
}

void enviarParoMotores()
{
  Serial1.println('P');
  Serial2.println('P');
  Serial3.println('P');
}

void leerEsclavo(HardwareSerial &puerto, String &buf, int &ret)
{
  while (puerto.available())
  {
    char c = (char)puerto.read();
    if (c == '\n')
    {
      buf.trim();
      if (buf.length() > 0)
        ret = constrain(buf.toInt(), 0, 180);
      buf = "";
    }
    else
    {
      buf += c;
    }
  }
}

void enviarMATLAB()
{
  Serial.print(pxi, 1);             Serial.print(',');   // intento tecleado
  Serial.print(pyi, 1);             Serial.print(',');
  Serial.print(pzi, 1);             Serial.print(',');
  Serial.print(qref[0] + 90.0, 1);  Serial.print(',');
  Serial.print(qref[1] + 90.0, 1);  Serial.print(',');
  Serial.print(qref[2] + 90.0, 1);  Serial.print(',');
  Serial.print(ret1);               Serial.print(',');
  Serial.print(ret2);               Serial.print(',');
  Serial.print(ret3);               Serial.print(',');
  Serial.print(estadoSistema == CORRIENDO ? 1 : 0); Serial.print(',');
  Serial.print(codoArriba ? 1 : 0); Serial.print(',');
  Serial.println((singularActual || alertaSingular) ? 1 : 0);
}

// ============================================================
//  LEDs Y PARO DE EMERGENCIA
// ============================================================
void actualizarLEDs()
{
  if (estadoSistema == CORRIENDO)
  {
    digitalWrite(LED_VERDE, LOW);
    digitalWrite(LED_ROJO,  HIGH);
  }
  else
  {
    digitalWrite(LED_VERDE, HIGH);
    digitalWrite(LED_ROJO,  LOW);
  }
}

void procesarParoEmergencia(unsigned long ahora)
{
  int lectura = digitalRead(PIN_PARO);

  if (lectura != lectura_paro_anterior)
  {
    t_paro_debounce = ahora;
    lectura_paro_anterior = lectura;
    return;
  }
  if (ahora - t_paro_debounce < DEBOUNCE_PARO) return;

  if (lectura == LOW && !paro_activo)
  {
    paro_activo = true;
    estadoSistema = PARADO;
    actualizarLEDs();
  }
  else if (lectura == HIGH && paro_activo)
  {
    paro_activo = false;
    irAReposo();          // rearme: referencias al reposo, sigue PARADO
    actualizarLEDs();     // los actuadores permanecen inactivos hasta RUN
  }
}
