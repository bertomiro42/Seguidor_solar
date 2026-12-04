/*
 * SEGUIDOR SOLAR - RECEPTOR (ESP32 de los motores)
 * Manual (joystick) + Automático (cálculo astronómico) + RTC DS1302 + memoria de posición
 * + página web con los datos del Monitor Serial.
 * Core ESP32 Arduino 3.x
 *
 * LIBRERÍAS (Gestor de bibliotecas de Arduino IDE): "Rtc by Makuna" (trae ThreeWire y RtcDS1302).
 * El resto (WiFi, WebServer, Preferences, ESP-NOW) viene con el core de ESP32.
 *
 * MODOS
 *   MANUAL      joystick: izquierda/derecha = NEMA, arriba/abajo = motor DC
 *   AUTOMATICO  sigue al sol; de noche regresa a la posición 0
 *   PARQUEO     va a la posición 0 y luego pasa a MANUAL (se cancela moviendo el joystick)
 *   Botón del joystick: MANUAL <-> AUTOMATICO.  LED (GPIO2) encendido = automático.
 *
 * HORA
 *   Al encender intenta sincronizar por WiFi (NTP) y actualiza el RTC.
 *   Si no hay WiFi, usa la hora del RTC (guardada en UTC).
 *   Sin ninguna de las dos, el modo automático no se puede activar.
 *
 * POSICIÓN
 *   La posición estimada del panel (y la corrección de los LDR) se guarda en dos lugares:
 *   - RAM del DS1302 (31 bytes con pila): hasta una vez por segundo, sin desgaste.
 *   - Flash del ESP32 (respaldo): cada 2 min mientras se mueve y 3 s después de detenerse.
 *   Al encender usa la RAM del RTC si es válida; si no, la flash. Tras un corte de luz
 *   continúa desde ahí. Si mueves el panel a mano con los motores apagados, o cambias el
 *   microstepping, usa el botón "Fijar posición actual como 0" de la página web.
 *
 * LDR (corrección fina en modo automático)
 *   El cálculo astronómico lleva el panel cerca del sol; los 4 LDR corrigen el error
 *   restante (desalineación, error acumulado del motor DC). La corrección es lenta,
 *   está limitada a ±CORR_MAX grados, se ignora con poca luz o nublado, y se guarda
 *   en flash. En manual y en parqueo los LDR solo se leen (se ven en la página).
 *
 * PÁGINA WEB
 *   El ESP32 crea su propia red WiFi (AP_SSID / AP_PASS). Conecta el celular y abre
 *   http://192.168.4.1
 *
 * CONEXIONES
 *   L298N:  ENA -> GPIO25 (sin jumper), IN1 -> GPIO26, IN2 -> GPIO27, GND común
 *   TB6600: PUL+ -> GPIO18, DIR+ -> GPIO19, ENA+ -> GPIO21 (PUL-, DIR-, ENA- a GND)
 *   RTC (módulo verde DS1302): VCC -> 3V3, GND -> GND,
 *           CLK -> GPIO16, DAT -> GPIO17, RST -> GPIO4  (RST es la selección del chip, no un reinicio)
 *   LDR (cada uno: 3V3 -> LDR -> nodo -> 10k -> GND, y el nodo va al pin):
 *           arriba-izquierda (TL) -> GPIO32     arriba-derecha (TR) -> GPIO33
 *           abajo-izquierda  (BL) -> GPIO34     abajo-derecha  (BR) -> GPIO35
 *           Con una cruz opaca entre los 4, vistos desde el frente del panel.
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ThreeWire.h>
#include <RtcDS1302.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <time.h>
#include <sys/time.h>
#include <math.h>
#include <driver/gpio.h>
#include <esp_rom_sys.h>

// Debe ir ANTES de cualquier función: Arduino IDE genera prototipos automáticos arriba
// del archivo y las funciones que usan "Modo" fallarían si el tipo se declara después.
enum Modo { MANUAL, AUTOMATICO, PARQUEO };

// =================== CONFIGURACIÓN (EDITA ESTO) ===================
// WiFi de tu casa: solo se usa al encender para obtener la hora (NTP)
const char* WIFI_SSID = "TU_WIFI";
const char* WIFI_PASS = "TU_PASSWORD";

// Red propia del ESP32 para la página web (la contraseña debe tener 8 caracteres o más)
const char* AP_SSID = "SeguidorSolar";
const char* AP_PASS = "solar1234";

// Tus coordenadas (grados decimales; sur y oeste son negativos). Ejemplo: CDMX
const double LATITUD  = 19.491232;
const double LONGITUD = -98.893116;
const char*  TZ_STRING = "CST6";   // solo para mostrar la hora local (México centro = UTC-6)

// Posición 0 (la posición de reposo / inicial)
const double AZ_INICIAL = 180.0;   // 180 = sur, 90 = este, 270 = oeste, 0 = norte
const double EL_INICIAL = 0.0;     // inclinación en la posición 0 (0 = horizontal, 90 = vertical)

const bool INICIAR_EN_AUTO = false; // false = siempre arranca en manual (recomendado)

// ---- Eje horizontal (NEMA) ----
const double PASOS_REV_MOTOR = 1600.0;   // 200 pasos x microstepping (según tus DIP)
const double RELACION_REDUCTOR = 1.0;    // vueltas del motor por vuelta del eje (ej. 20 si hay reductor 20:1)
const double AZ_MAX_DESVIO = 720.0;      // máximo giro desde AZ_INICIAL, en grados (protege cables)
const bool   INVERTIR_NEMA = false;

// ---- Eje vertical (motor DC) ----
const double EL_MIN = 0.0;               // límite mecánico inferior (grados)
const double EL_MAX = 90.0;              // límite mecánico superior (grados)
const double GRADOS_POR_SEG_DC = 5.0;    // °/s a PWM 255. ¡CALIBRA! (mide cuánto se mueve en 5 s)
const double TOL_EL = 1.0;               // tolerancia de elevación (grados)
const bool   INVERTIR_DC = false;

// ---- RTC ----
const int RTC_CLK = 16;
const int RTC_DAT = 17;
const int RTC_RST = 4;     // CE del DS1302

// ---- LDR ----
const bool   USAR_LDR = true;            // false = los LDR solo se muestran, no corrigen
const int    LDR_TL = 32, LDR_TR = 33, LDR_BL = 34, LDR_BR = 35;
const int    LDR_UMBRAL_SOL = 1200;      // promedio mínimo (0-4095) para considerar sol directo. ¡AJUSTA mirando los valores!
const double LDR_EL_MIN = 10.0;          // solo corrige si el sol está a más de estos grados de elevación
const double LDR_TOL = 0.05;             // desbalance relativo mínimo (5 %) para corregir
const double LDR_PASO_GRADOS = 0.1;      // cuánto corrige en cada ajuste
const unsigned long LDR_PERIODO_CORR_MS = 2000;   // un ajuste cada 2 s como máximo
const double CORR_MAX = 5.0;             // corrección máxima acumulada (grados) en cada eje
const bool   LDR_INVERTIR_AZ = false;    // pon true si el panel se aleja del sol en horizontal
const bool   LDR_INVERTIR_EL = false;    // pon true si se aleja en vertical

// Automático: el NEMA se mueve si falta al menos este número de pasos para llegar al objetivo
const int PASOS_UMBRAL_AUTO = 4;
// ====================================================================

const double PASOS_POR_GRADO = PASOS_REV_MOTOR * RELACION_REDUCTOR / 360.0;
const long   LIMITE_PASOS = (long)(AZ_MAX_DESVIO * PASOS_POR_GRADO);

// ---------- Pines ----------
const int ENA_PIN = 25, IN1_PIN = 26, IN2_PIN = 27;
const int PUL_PIN = 18, DIR_PIN = 19, ENA_TB_PIN = 21;
const int LED_PIN = 2;

const int PWM_FREQ = 1000, PWM_RES = 8;
const int PWM_MIN  = 90;     // PWM mínimo para que el motor DC arranque
const int PWM_AUTO = 220;    // PWM usado en automático y parqueo

// ---------- NEMA: pasos generados por un temporizador (sin vibración por irregularidades) ----------
// Una interrupción a 20 kHz (cada 50 µs) genera los pulsos con tiempos exactos, aunque el
// loop esté ocupado con WiFi, LDR, RTC, etc. Los periodos se dan en "ticks" de 50 µs.
const int      TICK_US       = 50;
const uint16_t PER_ARRANQUE  = 50;   // 2500 µs entre pasos (400 pasos/s): velocidad a la que arranca y se detiene
const uint16_t PER_LENTO     = 40;   // joystick apenas inclinado (2000 µs, 500 pasos/s)
const uint16_t PER_RAPIDO    = 14;   // joystick a fondo (700 µs, ~1430 pasos/s). Súbelo si pierde pasos o se traba
const uint16_t PER_AUTO      = 20;   // automático y parqueo (1000 µs, 1000 pasos/s)
const uint16_t RAMPA_PASOS   = 4;    // la velocidad cambia 1 tick cada este número de pasos (mayor = rampa más suave)

// ---------- Objetos ----------
ThreeWire rtcWire(RTC_DAT, RTC_CLK, RTC_RST);   // IO, SCLK, CE
RtcDS1302<ThreeWire> Rtc(rtcWire);
const uint32_t EPOCH_2000 = 946684800UL;        // segundos entre 1970 y 2000 (el RTC cuenta desde 2000)
WebServer server(80);
Preferences prefs;

// ---------- Datos del joystick ----------
struct __attribute__((packed)) Paquete {
  int16_t x;     // -100..100 -> NEMA
  int16_t y;     // -100..100 -> motor DC
  uint8_t btn;   // 1 = botón presionado
};

volatile int16_t joyX = 0, joyY = 0;
volatile uint8_t joyBtn = 0;
volatile unsigned long ultimoPaquete = 0;
const unsigned long TIMEOUT_MS = 500;

void onRecibir(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Paquete)) return;
  Paquete p;
  memcpy(&p, data, sizeof(p));
  joyX = p.x;
  joyY = p.y;
  joyBtn = p.btn;
  ultimoPaquete = millis();
}

// ---------- Estado ----------
Modo modo = MANUAL;

volatile long posNema = 0;         // pasos desde AZ_INICIAL (+ = azimut creciente); lo actualiza la interrupción
double elActual = EL_INICIAL;      // elevación estimada del panel (grados)

double objAz = 0, objEl = 0;       // posición del sol
long   objPasos = 0;
double objElClamp = 0;
bool   solArriba = false;
unsigned long ultimoCalculoSol = 0;

double corrAz = 0, corrEl = 0;     // corrección fina acumulada por los LDR (grados)
int    ldr[4] = {0, 0, 0, 0};      // TL, TR, BL, BR (0-4095, más alto = más luz)
const char* ldrEstado = "inactivo";
float  guardadoCAz = 0, guardadoCEl = 0;
unsigned long ultimoGuardadoCorr = 0;

bool rtcOk = false;
const char* fuenteHora = "ninguna";
unsigned long parqueoInicio = 0;
unsigned long ultimoMov = 0;

// Posición guardada en flash
long   guardadoNema = 0;
float  guardadoEl = 0;
unsigned long ultimoGuardado = 0;

const char* nombreModo() {
  switch (modo) {
    case AUTOMATICO: return "AUTOMATICO";
    case PARQUEO:    return "PARQUEO";
    default:         return "MANUAL";
  }
}

// ---------- Hora ----------
bool horaOk() { return time(nullptr) >= 1700000000; }

void ponerHoraSistema(time_t t) {
  struct timeval tv;
  tv.tv_sec = t;
  tv.tv_usec = 0;
  settimeofday(&tv, nullptr);
}

bool cargarHoraRTC() {
  if (!rtcOk || !Rtc.GetIsRunning() || !Rtc.IsDateTimeValid()) return false;
  RtcDateTime n = Rtc.GetDateTime();
  if (n.Year() < 2024) return false;      // RTC sin hora válida (pila agotada)
  ponerHoraSistema((time_t)(n.TotalSeconds() + EPOCH_2000));
  return true;
}

bool sincronizarNTP() {
  if (strcmp(WIFI_SSID, "TU_WIFI") == 0) {
    Serial.println("WiFi no configurado: se omite NTP.");
    return false;
  }
  Serial.print("Conectando a WiFi para sincronizar la hora");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  bool ok = false;
  if (WiFi.status() == WL_CONNECTED) {
    ponerHoraSistema(0);   // para saber con certeza que la hora nueva viene de NTP
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    t0 = millis();
    while (!horaOk() && millis() - t0 < 10000) delay(250);
    ok = horaOk();
  }
  WiFi.disconnect(true);
  delay(100);
  return ok;
}

String horaLocal() {
  time_t t = time(nullptr);
  struct tm tmv;
  localtime_r(&t, &tmv);
  char b[32];
  strftime(b, sizeof(b), "%Y-%m-%d %H:%M:%S", &tmv);
  return String(b);
}

// ---------- Posición del sol ----------
void posicionSolar(time_t t, double &azGrados, double &elGrados) {
  const double D2R = M_PI / 180.0;
  double jd = (double)t / 86400.0 + 2440587.5;
  double n = jd - 2451545.0;

  double L = fmod(280.460 + 0.9856474 * n, 360.0);
  if (L < 0) L += 360.0;
  double g = fmod(357.528 + 0.9856003 * n, 360.0) * D2R;
  double lam = (L + 1.915 * sin(g) + 0.020 * sin(2 * g)) * D2R;
  double eps = (23.439 - 0.0000004 * n) * D2R;

  double ra  = atan2(cos(eps) * sin(lam), cos(lam));
  double dec = asin(sin(eps) * sin(lam));

  double gmst = fmod(280.46061837 + 360.98564736629 * n, 360.0);
  double ha = (gmst + LONGITUD) * D2R - ra;
  ha = atan2(sin(ha), cos(ha));   // normaliza a -pi..pi

  double lat = LATITUD * D2R;
  double sinEl = sin(lat) * sin(dec) + cos(lat) * cos(dec) * cos(ha);
  elGrados = asin(sinEl) / D2R;

  double az = atan2(sin(ha), cos(ha) * sin(lat) - tan(dec) * cos(lat)) / D2R + 180.0;
  azGrados = fmod(az + 360.0, 360.0);   // 0 = norte, 90 = este, 180 = sur
}

void calcularObjetivo() {
  posicionSolar(time(nullptr), objAz, objEl);
  solArriba = objEl > 0.0;

  // El objetivo del panel = posición del sol + corrección fina de los LDR
  double diff = (objAz + corrAz) - AZ_INICIAL;
  while (diff > 180.0) diff -= 360.0;
  while (diff < -180.0) diff += 360.0;
  diff = constrain(diff, -AZ_MAX_DESVIO, AZ_MAX_DESVIO);
  objPasos = lround(diff * PASOS_POR_GRADO);

  objElClamp = constrain(objEl + corrEl, EL_MIN, EL_MAX);
}

// ---------- Memoria de posición ----------
void guardarPosicion(bool forzar = false) {
  unsigned long ahora = millis();
  if (!forzar && ahora - ultimoGuardado < 120000UL) return;
  ultimoGuardado = ahora;
  if (posNema == guardadoNema && fabs(elActual - guardadoEl) < 0.01) return;
  prefs.putLong("nema", posNema);
  prefs.putFloat("el", (float)elActual);
  guardadoNema = posNema;
  guardadoEl = (float)elActual;
}

// ---------- RAM del RTC (DS1302: 31 bytes respaldados por la pila) ----------
// Formato (18 bytes): [0]=marca, [1..4]=pasos NEMA, [5..8]=elevación, [9..12]=corr. az,
// [13..16]=corr. el, [17]=verificación (XOR). Si la escritura se interrumpe, la
// verificación falla y se usa la flash.
const uint8_t RAM_MARCA = 0xA5;
const int RAM_LEN = 18;
uint8_t ramCache[RAM_LEN];
bool ramCacheValido = false;

void ramEmpaquetar(uint8_t *b) {
  int32_t p = (int32_t)posNema;
  float e = (float)elActual, ca = (float)corrAz, ce = (float)corrEl;
  b[0] = RAM_MARCA;
  memcpy(b + 1, &p, 4);
  memcpy(b + 5, &e, 4);
  memcpy(b + 9, &ca, 4);
  memcpy(b + 13, &ce, 4);
  uint8_t x = 0x5C;
  for (int i = 0; i < RAM_LEN - 1; i++) x ^= b[i];
  b[RAM_LEN - 1] = x;
}

bool leerRam() {
  if (!rtcOk) return false;
  uint8_t b[RAM_LEN];
  for (int i = 0; i < RAM_LEN; i++) b[i] = Rtc.GetMemory((uint8_t)i);
  uint8_t x = 0x5C;
  for (int i = 0; i < RAM_LEN - 1; i++) x ^= b[i];
  if (b[0] != RAM_MARCA || b[RAM_LEN - 1] != x) return false;

  int32_t p;
  float e, ca, ce;
  memcpy(&p, b + 1, 4);
  memcpy(&e, b + 5, 4);
  memcpy(&ca, b + 9, 4);
  memcpy(&ce, b + 13, 4);
  if (!isfinite(e) || !isfinite(ca) || !isfinite(ce)) return false;

  posNema  = constrain((long)p, -LIMITE_PASOS, LIMITE_PASOS);
  elActual = constrain((double)e, EL_MIN, EL_MAX);
  corrAz   = constrain((double)ca, -CORR_MAX, CORR_MAX);
  corrEl   = constrain((double)ce, -CORR_MAX, CORR_MAX);
  memcpy(ramCache, b, RAM_LEN);
  ramCacheValido = true;
  return true;
}

void guardarRam(bool forzar = false) {
  static unsigned long ult = 0;
  if (!rtcOk) return;
  unsigned long ahora = millis();
  if (!forzar && ahora - ult < 1000) return;   // como máximo una vez por segundo
  ult = ahora;

  uint8_t b[RAM_LEN];
  ramEmpaquetar(b);
  if (ramCacheValido && memcmp(b, ramCache, RAM_LEN) == 0) return;   // nada cambió
  for (int i = 0; i < RAM_LEN; i++) {
    if (!ramCacheValido || b[i] != ramCache[i]) Rtc.SetMemory((uint8_t)i, b[i]);
  }
  memcpy(ramCache, b, RAM_LEN);
  ramCacheValido = true;
}

void guardarCorreccion(bool forzar = false) {
  unsigned long ahora = millis();
  if (!forzar && ahora - ultimoGuardadoCorr < 600000UL) return;   // máximo una vez cada 10 min
  ultimoGuardadoCorr = ahora;
  if (fabs(corrAz - guardadoCAz) < 0.05 && fabs(corrEl - guardadoCEl) < 0.05) return;
  prefs.putFloat("caz", (float)corrAz);
  prefs.putFloat("cel", (float)corrEl);
  guardadoCAz = (float)corrAz;
  guardadoCEl = (float)corrEl;
}

// ---------- LDR: lectura y corrección fina ----------
void leerLDR() {
  const int pines[4] = {LDR_TL, LDR_TR, LDR_BL, LDR_BR};
  for (int k = 0; k < 4; k++) {
    long s = 0;
    for (int i = 0; i < 16; i++) s += analogRead(pines[k]);
    ldr[k] = (int)(s / 16);
  }
}

void actualizarCorreccionLDR(unsigned long ahora) {
  static unsigned long ultLectura = 0, ultCorreccion = 0;
  if (ahora - ultLectura < 250) return;
  ultLectura = ahora;
  leerLDR();

  if (!USAR_LDR) { ldrEstado = "desactivado"; return; }

  long suma = (long)ldr[0] + ldr[1] + ldr[2] + ldr[3];
  long prom = suma / 4;

  if (modo != AUTOMATICO)               { ldrEstado = "en espera (no está en automático)"; return; }
  if (!solArriba || objEl < LDR_EL_MIN) { ldrEstado = "ignorado (sol bajo)"; return; }
  if (prom < LDR_UMBRAL_SOL)            { ldrEstado = "ignorado (poca luz / nublado)"; return; }
  if (ahora - ultimoMov < 1500)         { ldrEstado = "esperando (motores en movimiento)"; return; }

  ldrEstado = "activo";
  if (ahora - ultCorreccion < LDR_PERIODO_CORR_MS) return;
  ultCorreccion = ahora;

  double errX = (double)((ldr[1] + ldr[3]) - (ldr[0] + ldr[2])) / suma;   // + = más luz a la derecha
  double errY = (double)((ldr[0] + ldr[1]) - (ldr[2] + ldr[3])) / suma;   // + = más luz arriba
  if (LDR_INVERTIR_AZ) errX = -errX;
  if (LDR_INVERTIR_EL) errY = -errY;

  if (fabs(errX) > LDR_TOL) corrAz += (errX > 0 ? LDR_PASO_GRADOS : -LDR_PASO_GRADOS);
  if (fabs(errY) > LDR_TOL) corrEl += (errY > 0 ? LDR_PASO_GRADOS : -LDR_PASO_GRADOS);
  corrAz = constrain(corrAz, -CORR_MAX, CORR_MAX);
  corrEl = constrain(corrEl, -CORR_MAX, CORR_MAX);

  if (fabs(corrAz) >= CORR_MAX || fabs(corrEl) >= CORR_MAX) {
    ldrEstado = "activo (corrección al límite: revisa la alineación)";
  }
}

// ---------- Motor DC ----------
void dcParar() {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  ledcWrite(ENA_PIN, 0);
}

void dcMover(int dir, int pwm, unsigned long dt) {   // dir: +1 sube, -1 baja
  if ((dir > 0 && elActual >= EL_MAX) || (dir < 0 && elActual <= EL_MIN)) {
    dcParar();
    return;
  }
  bool sube = (dir > 0) != INVERTIR_DC;
  digitalWrite(IN1_PIN, sube ? HIGH : LOW);
  digitalWrite(IN2_PIN, sube ? LOW : HIGH);
  ledcWrite(ENA_PIN, pwm);
  elActual += dir * (dt / 1000.0) * GRADOS_POR_SEG_DC * (pwm / 255.0);
  ultimoMov = millis();
}

// ---------- NEMA: generador de pasos con rampa (interrupción de temporizador) ----------
// Dos formas de ordenarle al motor:
//   nemaVelocidad(dir, periodo): gira en el sentido dir (-1, 0, +1) hasta que se pida otra cosa.
//   nemaPosicion(destino, periodo): va hasta el destino (en pasos) y se detiene.
// En ambos casos arranca a PER_ARRANQUE, acelera suavemente hasta el periodo pedido, y
// frena antes de parar. Respeta los límites de ±LIMITE_PASOS.
hw_timer_t* timerPaso = nullptr;
portMUX_TYPE nemaMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool     stMoviendo = false;
volatile bool     stModoPos = false;
volatile int8_t   stDir = 0;          // sentido pedido (modo velocidad)
volatile int8_t   stDirAct = 0;       // sentido en que se mueve ahora
volatile long     stDestino = 0;      // destino (modo posición)
volatile uint16_t stPerObj = PER_ARRANQUE;
volatile uint16_t stPer = PER_ARRANQUE;
volatile uint16_t stCont = 0;
volatile uint16_t stRampa = 0;

void IRAM_ATTR isrPaso() {
  if (!stMoviendo) {
    // Parado: decide si hay que arrancar
    int8_t d;
    if (stModoPos) {
      long e = stDestino - posNema;
      d = (e > 0) - (e < 0);
    } else {
      d = stDir;
    }
    if ((d > 0 && posNema >= LIMITE_PASOS) || (d < 0 && posNema <= -LIMITE_PASOS)) d = 0;
    if (d == 0) return;
    stDirAct = d;
    gpio_set_level((gpio_num_t)DIR_PIN, ((d > 0) != INVERTIR_NEMA) ? 1 : 0);
    stPer = PER_ARRANQUE;
    stCont = 0;
    stRampa = 0;
    stMoviendo = true;
    return;
  }

  if (++stCont < stPer) return;
  stCont = 0;

  // Pulso de paso (4 µs de ancho)
  gpio_set_level((gpio_num_t)PUL_PIN, 1);
  esp_rom_delay_us(4);
  gpio_set_level((gpio_num_t)PUL_PIN, 0);
  posNema = posNema + stDirAct;

  // Tope mecánico
  if ((stDirAct > 0 && posNema >= LIMITE_PASOS) || (stDirAct < 0 && posNema <= -LIMITE_PASOS)) {
    stMoviendo = false;
    return;
  }

  // ¿Hay que seguir en este sentido?
  bool seguir;
  long resto = 0;
  if (stModoPos) {
    resto = (stDestino - posNema) * stDirAct;
    seguir = resto > 0;
  } else {
    seguir = (stDir == stDirAct);
  }

  // Frenar si ya no hay que seguir, o si se acerca al destino
  bool frenar = !seguir;
  if (seguir && stModoPos && stPer < PER_ARRANQUE) {
    long pasosFreno = (long)(PER_ARRANQUE - stPer) * RAMPA_PASOS;
    if (resto <= pasosFreno) frenar = true;
  }

  // Rampa: el periodo cambia 1 tick cada RAMPA_PASOS pasos
  if (++stRampa >= RAMPA_PASOS) {
    stRampa = 0;
    if (frenar) {
      if (stPer < PER_ARRANQUE) stPer = stPer + 1;
    } else if (stPer > stPerObj) {
      stPer = stPer - 1;
    } else if (stPer < stPerObj) {
      stPer = stPer + 1;
    }
  }

  if (!seguir && (stModoPos || stPer >= PER_ARRANQUE)) stMoviendo = false;
}

void nemaVelocidad(int dir, uint16_t periodo) {
  portENTER_CRITICAL(&nemaMux);
  stModoPos = false;
  stDir = (int8_t)dir;
  if (dir != 0) stPerObj = periodo;
  portEXIT_CRITICAL(&nemaMux);
}

void nemaPosicion(long destino, uint16_t periodo) {
  portENTER_CRITICAL(&nemaMux);
  stModoPos = true;
  stDestino = destino;
  stPerObj = periodo;
  portEXIT_CRITICAL(&nemaMux);
}

bool nemaMoviendo() { return stMoviendo; }

void nemaFijarPos(long p) {
  portENTER_CRITICAL(&nemaMux);
  posNema = p;
  stDestino = p;
  portEXIT_CRITICAL(&nemaMux);
}

// ---------- Cambio de modo ----------
bool cambiarModo(Modo m) {
  if (m == AUTOMATICO && !horaOk()) {
    Serial.println("Sin hora válida: no se puede activar el modo automático");
    return false;
  }
  modo = m;
  dcParar();
  if (m == AUTOMATICO) calcularObjetivo();
  if (m == PARQUEO) parqueoInicio = millis();
  digitalWrite(LED_PIN, modo == AUTOMATICO);
  guardarPosicion(true);
  guardarCorreccion(true);
  guardarRam(true);
  Serial.printf("-> Modo %s\n", nombreModo());
  return true;
}

// ---------- Modos ----------
void modoManual(unsigned long dt, int x, int y) {
  if (y == 0) dcParar();
  else dcMover(y > 0 ? +1 : -1, map(abs(y), 1, 100, PWM_MIN, 255), dt);

  if (x == 0) nemaVelocidad(0, PER_LENTO);
  else nemaVelocidad(x > 0 ? +1 : -1, (uint16_t)map(abs(x), 1, 100, PER_LENTO, PER_RAPIDO));
}

void modoAutomatico(unsigned long dt) {
  // De día sigue al sol; de noche regresa a la posición 0
  long   destinoPasos = solArriba ? objPasos : 0;
  double destinoEl    = solArriba ? objElClamp : EL_INICIAL;

  // Si ya se mueve, mantiene el destino actualizado; si está parado, solo arranca
  // cuando falta al menos PASOS_UMBRAL_AUTO pasos (evita arrancar por errores diminutos)
  if (nemaMoviendo() || labs(destinoPasos - posNema) >= PASOS_UMBRAL_AUTO) {
    nemaPosicion(destinoPasos, PER_AUTO);
  }

  double errEl = destinoEl - elActual;
  if (fabs(errEl) > TOL_EL) dcMover(errEl > 0 ? +1 : -1, PWM_AUTO, dt);
  else dcParar();
}

void modoParqueo(unsigned long dt) {
  nemaPosicion(0, PER_AUTO);
  bool nemaListo = !nemaMoviendo() && labs(posNema) <= 1;

  double errEl = EL_INICIAL - elActual;
  bool elListo = fabs(errEl) <= TOL_EL;
  if (!elListo) dcMover(errEl > 0 ? +1 : -1, PWM_AUTO, dt);
  else dcParar();

  if ((nemaListo && elListo) || millis() - parqueoInicio > 300000UL) {
    cambiarModo(MANUAL);
  }
}

// ---------- Página web ----------
const char PAGINA[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Seguidor solar</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--tx:#1b1f24;--mut:#667085;--ac:#e08a00;--bd:#e3e6ea}
@media(prefers-color-scheme:dark){:root{--bg:#14171a;--card:#1d2125;--tx:#e8eaed;--mut:#9aa3ad;--bd:#2b3036}}
*{box-sizing:border-box}
body{margin:0;padding:16px;background:var(--bg);color:var(--tx);font:16px system-ui,sans-serif;max-width:560px;margin:auto}
h1{font-size:1.25rem;margin:4px 0 12px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.c{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:12px}
.c small{display:block;color:var(--mut);font-size:.75rem;margin-bottom:2px}
.c b{font-size:1.2rem;font-variant-numeric:tabular-nums}
.w{grid-column:1/-1}
.modo{font-size:1.5rem;color:var(--ac)}
button{font:inherit;padding:12px;border-radius:10px;border:1px solid var(--bd);background:var(--card);color:var(--tx);cursor:pointer}
button.p{background:var(--ac);color:#fff;border-color:var(--ac)}
.b{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:12px}
#msg{margin-top:10px;color:var(--mut);font-size:.85rem;min-height:1.2em}
input{font:inherit;padding:10px;border-radius:10px;border:1px solid var(--bd);background:var(--card);color:var(--tx);width:100%}
.h{margin-top:16px}.h small{display:block;color:var(--mut);margin-bottom:6px}
</style></head><body>
<h1>Seguidor solar</h1>
<div class="grid">
<div class="c w"><small>Modo</small><b class="modo" id="modo">-</b></div>
<div class="c"><small>Sol: azimut</small><b id="solAz">-</b></div>
<div class="c"><small>Sol: elevación</small><b id="solEl">-</b></div>
<div class="c"><small>Panel: azimut</small><b id="panAz">-</b></div>
<div class="c"><small>Panel: elevación</small><b id="panEl">-</b></div>
<div class="c"><small>Pasos NEMA</small><b id="pasos">-</b></div>
<div class="c"><small>Joystick</small><b id="joy">-</b></div>
<div class="c w"><small>LDR (arriba-izq, arriba-der, abajo-izq, abajo-der)</small><b id="ldr">-</b></div>
<div class="c"><small>Corrección LDR (az / el)</small><b id="corr">-</b></div>
<div class="c"><small>Estado LDR</small><b id="ldrE" style="font-size:.9rem">-</b></div>
<div class="c w"><small>Hora local</small><b id="hora">-</b></div>
<div class="c"><small>Fuente de la hora</small><b id="fuente">-</b></div>
<div class="c"><small>RTC</small><b id="rtc">-</b></div>
</div>
<div class="b">
<button class="p" onclick="act('/modo?m=auto')">Automático</button>
<button onclick="act('/modo?m=manual')">Manual</button>
<button onclick="act('/parquear')">Ir a posición 0</button>
<button onclick="if(confirm('¿El panel está físicamente en la posición 0?'))act('/cero')">Fijar posición actual como 0</button>
<button style="grid-column:1/-1" onclick="act('/corr0')">Reiniciar corrección de los LDR</button>
</div>
<div class="c h">
<small>Ajustar la hora del seguidor</small>
<div class="b" style="margin-top:0">
<button class="p" style="grid-column:1/-1" onclick="horaDispositivo()">Usar la hora de este dispositivo</button>
<input type="datetime-local" step="1" id="hm">
<button onclick="horaManual()">Fijar esta hora</button>
</div>
</div>
<div id="msg"></div>
<script>
const $=i=>document.getElementById(i);
const f=(v,d)=>Number(v).toFixed(d)+'°';
function horaDispositivo(){act('/hora?t='+Math.floor(Date.now()/1000));}
function horaManual(){
  const v=$('hm').value;
  const t=Math.floor(new Date(v).getTime()/1000);
  if(!v||isNaN(t)){$('msg').textContent='Elige una fecha y hora válidas';return;}
  act('/hora?t='+t);
}
(function(){const d=new Date();d.setMinutes(d.getMinutes()-d.getTimezoneOffset());$('hm').value=d.toISOString().slice(0,19);})();
async function act(u){
  try{const r=await fetch(u,{method:'POST'});$('msg').textContent=await r.text();}
  catch(e){$('msg').textContent='Sin conexión';}
  tick();
}
async function tick(){
  try{
    const d=await (await fetch('/datos')).json();
    $('modo').textContent=d.modo;
    $('solAz').textContent=d.horaOk?f(d.solAz,1):'-';
    $('solEl').textContent=d.horaOk?f(d.solEl,1):'-';
    $('panAz').textContent=f(d.panelAz,1);
    $('panEl').textContent=f(d.panelEl,1);
    $('pasos').textContent=d.pasos;
    $('joy').textContent=d.joy?('x '+d.joyX+'  y '+d.joyY):'sin señal';
    $('ldr').textContent=d.ldr.join('  ');
    $('corr').textContent=f(d.corrAz,1)+' / '+f(d.corrEl,1);
    $('ldrE').textContent=d.ldrEstado;
    $('hora').textContent=d.horaOk?d.hora:'sin hora válida';
    $('fuente').textContent=d.fuente;
    $('rtc').textContent=d.rtc;
  }catch(e){$('modo').textContent='Sin conexión';}
}
setInterval(tick,1000);tick();
</script></body></html>
)rawliteral";

void hRaiz() {
  server.send(200, "text/html; charset=utf-8", PAGINA);
}

void hDatos() {
  bool senalOk = (millis() - ultimoPaquete) <= TIMEOUT_MS;
  double panelAz = fmod(AZ_INICIAL + posNema / PASOS_POR_GRADO, 360.0);
  if (panelAz < 0) panelAz += 360.0;
  const char* estadoRtc = !rtcOk ? "no detectado" : (Rtc.GetIsRunning() ? "ok" : "detenido");

  char buf[800];
  snprintf(buf, sizeof(buf),
    "{\"modo\":\"%s\",\"horaOk\":%s,\"hora\":\"%s\",\"fuente\":\"%s\",\"rtc\":\"%s\","
    "\"solAz\":%.2f,\"solEl\":%.2f,\"panelAz\":%.2f,\"panelEl\":%.2f,\"pasos\":%ld,"
    "\"joy\":%s,\"joyX\":%d,\"joyY\":%d,"
    "\"ldr\":[%d,%d,%d,%d],\"corrAz\":%.2f,\"corrEl\":%.2f,\"ldrEstado\":\"%s\"}",
    nombreModo(), horaOk() ? "true" : "false", horaLocal().c_str(), fuenteHora, estadoRtc,
    objAz, objEl, panelAz, elActual, posNema,
    senalOk ? "true" : "false", (int)joyX, (int)joyY,
    ldr[0], ldr[1], ldr[2], ldr[3], corrAz, corrEl, ldrEstado);
  server.send(200, "application/json", buf);
}

void hModo() {
  String m = server.arg("m");
  if (m == "auto") {
    if (cambiarModo(AUTOMATICO)) server.send(200, "text/plain; charset=utf-8", "Modo automático activado");
    else server.send(409, "text/plain; charset=utf-8", "No hay hora válida: no se puede activar el automático");
  } else if (m == "manual") {
    cambiarModo(MANUAL);
    server.send(200, "text/plain; charset=utf-8", "Modo manual activado");
  } else {
    server.send(400, "text/plain; charset=utf-8", "Modo desconocido");
  }
}

void hParquear() {
  cambiarModo(PARQUEO);
  server.send(200, "text/plain; charset=utf-8", "Yendo a la posición 0...");
}

void hCero() {
  if (modo != MANUAL) {
    server.send(409, "text/plain; charset=utf-8", "Cambia a modo manual primero");
    return;
  }
  nemaFijarPos(0);
  elActual = EL_INICIAL;
  guardarPosicion(true);
  guardarRam(true);
  server.send(200, "text/plain; charset=utf-8", "Posición actual fijada como 0");
}

// Fija la hora desde la página. El navegador manda la hora como segundos UTC (epoch),
// así que la zona horaria del celular no afecta el cálculo del sol.
void hHora() {
  long long t = atoll(server.arg("t").c_str());
  if (t < 1700000000LL || t > 4102444800LL) {
    server.send(400, "text/plain; charset=utf-8", "Hora no válida");
    return;
  }
  ponerHoraSistema((time_t)t);
  if (rtcOk) {
    Rtc.SetIsWriteProtected(false);
    Rtc.SetDateTime(RtcDateTime((uint32_t)t - EPOCH_2000));   // el RTC guarda UTC
    Rtc.SetIsRunning(true);
  }
  fuenteHora = "Manual (web)";
  ultimoCalculoSol = 0;   // recalcula la posición del sol de inmediato
  char msg[100];
  snprintf(msg, sizeof(msg), "Hora actualizada: %s%s", horaLocal().c_str(),
           rtcOk ? " (guardada en el RTC)" : " (sin RTC: se perderá al reiniciar)");
  Serial.println(msg);
  server.send(200, "text/plain; charset=utf-8", msg);
}

void hCorr0() {
  corrAz = 0;
  corrEl = 0;
  prefs.putFloat("caz", 0.0f);
  prefs.putFloat("cel", 0.0f);
  guardadoCAz = 0;
  guardadoCEl = 0;
  guardarRam(true);
  server.send(200, "text/plain; charset=utf-8", "Corrección de los LDR reiniciada");
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  ledcAttach(ENA_PIN, PWM_FREQ, PWM_RES);
  dcParar();

  pinMode(PUL_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_TB_PIN, OUTPUT);
  digitalWrite(ENA_TB_PIN, LOW);   // driver habilitado: mantiene posición (si se calienta, baja la corriente en los DIP)

  pinMode(LED_PIN, OUTPUT);

  // Temporizador que genera los pasos del NEMA (interrupción cada TICK_US microsegundos)
  timerPaso = timerBegin(1000000);                 // base de 1 MHz
  timerAttachInterrupt(timerPaso, &isrPaso);
  timerAlarm(timerPaso, TICK_US, true, 0);         // cada 50 µs, con recarga automática

  prefs.begin("solar", false);
  analogReadResolution(12);

  // RTC DS1302 (no tiene detección propia: se comprueba escribiendo y leyendo su RAM)
  Rtc.Begin();
  Rtc.SetIsWriteProtected(false);
  Rtc.SetMemory((uint8_t)30, (uint8_t)0x5A);
  bool prueba1 = (Rtc.GetMemory((uint8_t)30) == 0x5A);
  Rtc.SetMemory((uint8_t)30, (uint8_t)0xA5);
  bool prueba2 = (Rtc.GetMemory((uint8_t)30) == 0xA5);
  rtcOk = prueba1 && prueba2;
  Serial.println(rtcOk ? "RTC DS1302 detectado" : "RTC NO responde (revisa CLK/DAT/RST y la alimentación)");

  // Posición guardada: primero la RAM del RTC; si no es válida, la flash
  long   flNema = constrain(prefs.getLong("nema", 0), -LIMITE_PASOS, LIMITE_PASOS);
  double flEl   = constrain((double)prefs.getFloat("el", (float)EL_INICIAL), EL_MIN, EL_MAX);
  double flCAz  = constrain((double)prefs.getFloat("caz", 0.0f), -CORR_MAX, CORR_MAX);
  double flCEl  = constrain((double)prefs.getFloat("cel", 0.0f), -CORR_MAX, CORR_MAX);
  guardadoNema = flNema;                 // lo que hay en flash, para actualizarla si difiere
  guardadoEl   = (float)flEl;
  guardadoCAz  = (float)flCAz;
  guardadoCEl  = (float)flCEl;
  if (leerRam()) {
    Serial.println("Posición recuperada de la RAM del RTC");
  } else {
    posNema = flNema;
    elActual = flEl;
    corrAz = flCAz;
    corrEl = flCEl;
    Serial.println("Posición recuperada de la flash (la RAM del RTC no era válida)");
  }
  Serial.printf("Posición: nema=%ld pasos, elevación=%.1f° | corrección LDR: az=%.1f° el=%.1f°\n",
                posNema, elActual, corrAz, corrEl);

  // Hora: NTP -> RTC
  if (sincronizarNTP()) {
    fuenteHora = "NTP";
    if (rtcOk) {
      Rtc.SetIsWriteProtected(false);
      Rtc.SetDateTime(RtcDateTime((uint32_t)time(nullptr) - EPOCH_2000));   // el RTC guarda UTC
      Rtc.SetIsRunning(true);
      Serial.println("RTC actualizado desde NTP");
    }
  } else if (cargarHoraRTC()) {
    fuenteHora = "RTC";
  }
  setenv("TZ", TZ_STRING, 1);
  tzset();
  if (horaOk()) Serial.printf("Hora (%s): %s\n", fuenteHora, horaLocal().c_str());
  else Serial.println("SIN HORA VÁLIDA: el modo automático está deshabilitado");

  // WiFi propio (página web) + ESP-NOW, ambos en canal 1
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);
  Serial.printf("Página web: red '%s' -> http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  Serial.printf("MAC de este ESP32: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error al iniciar ESP-NOW");
  } else {
    esp_now_register_recv_cb(onRecibir);
  }

  server.on("/", HTTP_GET, hRaiz);
  server.on("/datos", HTTP_GET, hDatos);
  server.on("/modo", HTTP_POST, hModo);
  server.on("/parquear", HTTP_POST, hParquear);
  server.on("/cero", HTTP_POST, hCero);
  server.on("/corr0", HTTP_POST, hCorr0);
  server.on("/hora", HTTP_POST, hHora);
  server.begin();

  if (INICIAR_EN_AUTO) cambiarModo(AUTOMATICO);
  Serial.printf("Modo %s\n", nombreModo());
}

// ---------- Loop ----------
void loop() {
  static unsigned long ultimoLoop = millis();
  static uint8_t btnPrev = 0;
  static unsigned long ultimoToggle = 0;
  static unsigned long ultimoPrint = 0;
  static unsigned long ultimoRtc = 0;

  server.handleClient();

  unsigned long ahora = millis();
  unsigned long dt = ahora - ultimoLoop;
  ultimoLoop = ahora;

  bool senalOk = (ahora - ultimoPaquete) <= TIMEOUT_MS;
  int x = senalOk ? joyX : 0;
  int y = senalOk ? joyY : 0;
  uint8_t btn = senalOk ? joyBtn : 0;

  // Posición del sol (cada segundo, en cualquier modo, para mostrarla)
  if (horaOk() && ahora - ultimoCalculoSol >= 1000) {
    ultimoCalculoSol = ahora;
    calcularObjetivo();
  }

  // LDR: lectura y corrección fina (solo corrige en modo automático)
  actualizarCorreccionLDR(ahora);

  // Corrige el reloj interno con el RTC cada 10 minutos
  if (ahora - ultimoRtc > 600000UL) {
    ultimoRtc = ahora;
    cargarHoraRTC();
  }

  // Botón del joystick: MANUAL <-> AUTOMATICO
  if (btn && !btnPrev && ahora - ultimoToggle > 400) {
    ultimoToggle = ahora;
    cambiarModo(modo == MANUAL ? AUTOMATICO : MANUAL);
  }
  btnPrev = btn;

  // Mover el joystick cancela el parqueo
  if (modo == PARQUEO && (x != 0 || y != 0)) cambiarModo(MANUAL);

  switch (modo) {
    case MANUAL:     modoManual(dt, x, y); break;
    case AUTOMATICO: modoAutomatico(dt);   break;
    case PARQUEO:    modoParqueo(dt);      break;
  }

  if (nemaMoviendo()) ultimoMov = millis();

  // Guardado de posición: 3 s después de detenerse, o cada 2 min si sigue moviéndose
  if (ahora - ultimoMov > 3000) guardarPosicion(true);
  else guardarPosicion();
  guardarCorreccion();
  guardarRam();

  if (ahora - ultimoPrint > 2000) {
    ultimoPrint = ahora;
    Serial.printf("%s | %s | sol az=%.1f el=%.1f | nema=%ld (%.1f°) | panel el=%.1f° | joy=%s\n",
                  nombreModo(), horaOk() ? horaLocal().c_str() : "sin hora", objAz, objEl, posNema,
                  AZ_INICIAL + posNema / PASOS_POR_GRADO, elActual, senalOk ? "ok" : "sin señal");
    Serial.printf("   LDR TL=%d TR=%d BL=%d BR=%d | corr az=%.1f el=%.1f | %s\n",
                  ldr[0], ldr[1], ldr[2], ldr[3], corrAz, corrEl, ldrEstado);
  }
}