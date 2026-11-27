/*
 * RECEPTOR SOLAR: modo MANUAL (joystick por ESP-NOW) + modo AUTOMÁTICO (cálculo astronómico)
 * ESP32 + TB6600 (NEMA = azimut) + L298N (motor DC = elevación)
 * Core ESP32 Arduino 3.x
 *
 * MODOS
 *   - Botón del joystick (SW): alterna MANUAL <-> AUTOMÁTICO.
 *   - MANUAL: izquierda/derecha = NEMA, arriba/abajo = motor DC.
 *   - AUTOMÁTICO: calcula la posición del sol (azimut y elevación) con la hora
 *     y tus coordenadas, y mueve los motores hasta apuntar al sol.
 *   - LED (GPIO2): encendido = automático.
 *
 * HORA: se obtiene por WiFi (NTP) una sola vez al encender y después corre con el reloj
 * interno. Si no hay WiFi al arrancar, el modo automático queda deshabilitado.
 *
 * ¡PASO OBLIGATORIO ANTES DE ACTIVAR EL AUTOMÁTICO!
 * Los motores no tienen sensores de posición: el sistema asume que AL ENCENDER el panel
 * apunta a AZ_INICIAL (azimut) y EL_INICIAL (inclinación). Con el joystick (modo manual),
 * deja el panel en esa posición ANTES de pulsar el botón para pasar a automático.
 *
 * CONEXIONES
 *   L298N:  ENA -> GPIO25 (sin jumper), IN1 -> GPIO26, IN2 -> GPIO27, GND común
 *   TB6600: PUL+ -> GPIO18, DIR+ -> GPIO19, ENA+ -> GPIO21 (PUL-, DIR-, ENA- a GND)
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <time.h>
#include <math.h>

// =================== CONFIGURACIÓN (EDITA ESTO) ===================
const char* WIFI_SSID = "Chapingo 2.0";
const char* WIFI_PASS = "Chapingo"; 

// Tus coordenadas (grados decimales; sur y oeste son negativos). Ejemplo: CDMX
const double LATITUD  = 19.4326;
const double LONGITUD = -99.1332;
const long   GMT_OFFSET_S = -6 * 3600;     // México (zona centro) = UTC-6

// Posición al encender
const double AZ_INICIAL = 180.0;   // 180 = sur, 90 = este, 270 = oeste, 0 = norte
const double EL_INICIAL = 0.0;     // inclinación del panel al encender (0 = horizontal, 90 = vertical)

const bool INICIAR_EN_AUTO = false; // false = siempre arranca en manual (recomendado)

// ---- Eje horizontal (NEMA) ----
const double PASOS_REV_MOTOR = 1600.0;   // 200 pasos x microstepping (según tus DIP)
const double RELACION_REDUCTOR = 1.0;    // vueltas del motor por vuelta del eje (ej. 20 si hay reductor 20:1)
const double AZ_MAX_DESVIO = 150.0;      // máximo giro desde AZ_INICIAL, en grados (protege cables)
const bool   INVERTIR_NEMA = false;

// ---- Eje vertical (motor DC) ----
const double EL_MIN = 0.0;               // límite mecánico inferior (grados)
const double EL_MAX = 90.0;              // límite mecánico superior (grados)
const double GRADOS_POR_SEG_DC = 5.0;    // °/s a PWM 255. ¡CALIBRA! (mide cuánto se mueve en 5 s)
const double TOL_EL = 1.0;               // tolerancia de elevación en modo automático (grados)
const bool   INVERTIR_DC = false;
// ====================================================================

const double PASOS_POR_GRADO = PASOS_REV_MOTOR * RELACION_REDUCTOR / 360.0;
const long   LIMITE_PASOS = (long)(AZ_MAX_DESVIO * PASOS_POR_GRADO);

// ---------- Pines ----------
const int ENA_PIN = 25, IN1_PIN = 26, IN2_PIN = 27;
const int PUL_PIN = 18, DIR_PIN = 19, ENA_TB_PIN = 21;
const int LED_PIN = 2;

const int PWM_FREQ = 1000, PWM_RES = 8;
const int PWM_MIN  = 90;     // PWM mínimo para que el motor DC arranque
const int PWM_AUTO = 220;    // PWM usado en modo automático

// Manual NEMA: intervalo entre pasos (µs)
const unsigned long INTERVALO_LENTO_US = 2000, INTERVALO_RAPIDO_US = 300;
// Automático NEMA
const int PASOS_POR_BLOQUE = 20;
const int PULSO_US = 600;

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
enum Modo { MANUAL, AUTOMATICO };
Modo modo = MANUAL;
bool horaValida = false;

long   posNema = 0;                // pasos desde AZ_INICIAL (+ = azimut creciente)
double elActual = EL_INICIAL;      // elevación estimada del panel (grados)

double objAz = 0, objEl = 0;       // posición del sol
long   objPasos = 0;
double objElClamp = 0;
bool   solArriba = false;
unsigned long ultimoCalculoSol = 0;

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

  double diff = objAz - AZ_INICIAL;
  while (diff > 180.0) diff -= 360.0;
  while (diff < -180.0) diff += 360.0;
  diff = constrain(diff, -AZ_MAX_DESVIO, AZ_MAX_DESVIO);
  objPasos = lround(diff * PASOS_POR_GRADO);

  objElClamp = constrain(objEl, EL_MIN, EL_MAX);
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
}

// ---------- NEMA ----------
bool nemaPaso(int dir, unsigned int altoUs, unsigned int bajoUs) {   // dir: +1 azimut crece
  if ((dir > 0 && posNema >= LIMITE_PASOS) || (dir < 0 && posNema <= -LIMITE_PASOS)) return false;
  digitalWrite(DIR_PIN, ((dir > 0) != INVERTIR_NEMA) ? HIGH : LOW);
  delayMicroseconds(5);
  digitalWrite(PUL_PIN, HIGH);
  delayMicroseconds(altoUs);
  digitalWrite(PUL_PIN, LOW);
  if (bajoUs) delayMicroseconds(bajoUs);
  posNema += dir;
  return true;
}

// ---------- Modo manual ----------
unsigned long ultimoPasoUs = 0;

void modoManual(unsigned long dt, int x, int y) {
  if (y == 0) dcParar();
  else dcMover(y > 0 ? +1 : -1, map(abs(y), 1, 100, PWM_MIN, 255), dt);

  if (x != 0) {
    unsigned long intervalo = map(abs(x), 1, 100, INTERVALO_LENTO_US, INTERVALO_RAPIDO_US);
    unsigned long ahora = micros();
    if (ahora - ultimoPasoUs >= intervalo) {
      ultimoPasoUs = ahora;
      nemaPaso(x > 0 ? +1 : -1, 10, 0);
    }
  }
}

// ---------- Modo automático ----------
void modoAutomatico(unsigned long dt) {
  if (millis() - ultimoCalculoSol >= 1000) {
    ultimoCalculoSol = millis();
    calcularObjetivo();
  }

  // De noche: regresa a la posición 0 (AZ_INICIAL y EL_INICIAL) y espera al amanecer
  long destinoPasos = solArriba ? objPasos : 0;
  double destinoEl  = solArriba ? objElClamp : EL_INICIAL;

  long errPasos = destinoPasos - posNema;
  if (labs(errPasos) >= PASOS_POR_BLOQUE) {
    for (int i = 0; i < PASOS_POR_BLOQUE; i++) nemaPaso(errPasos > 0 ? +1 : -1, PULSO_US, PULSO_US);
  }

  double errEl = destinoEl - elActual;
  if (fabs(errEl) > TOL_EL) dcMover(errEl > 0 ? +1 : -1, PWM_AUTO, dt);
  else dcParar();
}

// ---------- Hora por WiFi ----------
bool sincronizarHora() {
  Serial.print("Conectando a WiFi para sincronizar la hora");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("No se pudo conectar al WiFi. Modo automático deshabilitado.");
    return false;
  }

  configTime(GMT_OFFSET_S, 0, "pool.ntp.org", "time.google.com");
  t0 = millis();
  while (time(nullptr) < 1700000000 && millis() - t0 < 15000) delay(250);
  bool ok = time(nullptr) >= 1700000000;

  // Desconecta del router para que ESP-NOW use el canal 1 (igual que el transmisor)
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);

  if (ok) {
    struct tm info;
    getLocalTime(&info);
    Serial.println(&info, "Hora sincronizada: %Y-%m-%d %H:%M:%S");
  } else {
    Serial.println("No se pudo obtener la hora. Modo automático deshabilitado.");
  }
  return ok;
}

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

  horaValida = sincronizarHora();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  Serial.printf("MAC de este ESP32: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Error al iniciar ESP-NOW");
  } else {
    esp_now_register_recv_cb(onRecibir);
  }

  if (INICIAR_EN_AUTO && horaValida) modo = AUTOMATICO;
  digitalWrite(LED_PIN, modo == AUTOMATICO);
  Serial.println(modo == AUTOMATICO ? "Modo AUTOMATICO" : "Modo MANUAL");
}

void loop() {
  static unsigned long ultimoLoop = millis();
  static uint8_t btnPrev = 0;
  static unsigned long ultimoToggle = 0;
  static unsigned long ultimoPrint = 0;

  unsigned long ahora = millis();
  unsigned long dt = ahora - ultimoLoop;
  ultimoLoop = ahora;

  bool senalOk = (ahora - ultimoPaquete) <= TIMEOUT_MS;
  int x = senalOk ? joyX : 0;
  int y = senalOk ? joyY : 0;
  uint8_t btn = senalOk ? joyBtn : 0;

  // Botón: alterna manual / automático
  if (btn && !btnPrev && ahora - ultimoToggle > 400) {
    ultimoToggle = ahora;
    if (modo == MANUAL) {
      if (horaValida) {
        modo = AUTOMATICO;
        ultimoCalculoSol = 0;
        dcParar();
        Serial.println("-> Modo AUTOMATICO");
      } else {
        Serial.println("Sin hora válida: no se puede activar el modo automático");
      }
    } else {
      modo = MANUAL;
      dcParar();
      Serial.println("-> Modo MANUAL");
    }
    digitalWrite(LED_PIN, modo == AUTOMATICO);
  }
  btnPrev = btn;

  if (modo == MANUAL) modoManual(dt, x, y);
  else modoAutomatico(dt);

  if (ahora - ultimoPrint > 2000) {
    ultimoPrint = ahora;
    Serial.printf("%s | sol az=%.1f el=%.1f | nema=%ld (%.1f°) | panel el=%.1f° | joy=%s\n",
                  modo == AUTOMATICO ? "AUTO" : "MANUAL", objAz, objEl, posNema,
                  AZ_INICIAL + posNema / PASOS_POR_GRADO, elActual, senalOk ? "ok" : "sin señal");
  }
}