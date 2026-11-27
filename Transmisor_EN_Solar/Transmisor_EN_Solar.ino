/*
 * ESP32-C3 Super Mini - TRANSMISOR (joystick) -> envía por ESP-NOW
 * Core ESP32 Arduino 3.x
 *
 * En Arduino IDE: placa "ESP32C3 Dev Module" y "USB CDC On Boot: Enabled"
 * (si no, el Monitor Serial no muestra nada).
 *
 * CONEXIONES JOYSTICK
 *   VRx -> GPIO3
 *   VRy -> GPIO4
 *   (evita GPIO2, 8 y 9: son pines de arranque; y GPIO5 es ADC2, que falla con WiFi/ESP-NOW)
 *   VCC -> 3V3  (NO usar 5V: los ADC del ESP32 aceptan máx. 3.3 V)
 *   GND -> GND
 *   SW  -> GPIO10 (el otro lado del botón a GND): alterna manual / automático
 *
 * ANTES DE SUBIR: pon abajo la MAC del ESP32 receptor
 * (el receptor la imprime en el Monitor Serial al arrancar).
 */

#include <WiFi.h>
#include <esp_now.h>

// >>> CAMBIA ESTA MAC por la de tu ESP32 receptor <<<
uint8_t macReceptor[] = {0xF4, 0x65, 0x0B, 0xBF, 0xAC, 0x80};

const int VRX_PIN = 3;   // ESP32-C3 Super Mini: GPIO3 (ADC1)
const int VRY_PIN = 4;   // ESP32-C3 Super Mini: GPIO4 (ADC1)
const int SW_PIN  = 10;  // botón del joystick

// Si un eje queda al revés, cambia a true
const bool INVERTIR_X = false;
const bool INVERTIR_Y = false;

struct __attribute__((packed)) Paquete {
  int16_t x;     // -100 .. 100  (izquierda / derecha)  -> NEMA
  int16_t y;     // -100 .. 100  (abajo / arriba)       -> L298N
  uint8_t btn;   // 1 = botón presionado (alterna manual / automático)
};

Paquete datos;

int centroX = 2048;
int centroY = 2048;
const int ZONA_MUERTA = 150;   // en cuentas ADC (de 0 a 4095)

int leerEje(int pin, int centro, bool invertir) {
  long suma = 0;
  for (int i = 0; i < 8; i++) suma += analogRead(pin);   // promedio para reducir ruido
  int v = suma / 8 - centro;

  if (abs(v) < ZONA_MUERTA) return 0;

  int maxRango = (v > 0) ? (4095 - centro) : centro;
  int pct = constrain((int)((long)v * 100 / (maxRango - ZONA_MUERTA)), -100, 100);
  return invertir ? -pct : pct;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(SW_PIN, INPUT_PULLUP);

  // Calibra el centro con el joystick en reposo
  delay(500);
  long sx = 0, sy = 0;
  for (int i = 0; i < 50; i++) {
    sx += analogRead(VRX_PIN);
    sy += analogRead(VRY_PIN);
    delay(5);
  }
  centroX = sx / 50;
  centroY = sy / 50;

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error al iniciar ESP-NOW");
    return;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, macReceptor, 6);
  peer.channel = 0;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Error al agregar el receptor");
  }
  Serial.println("Transmisor listo");
}

void loop() {
  datos.x = leerEje(VRX_PIN, centroX, INVERTIR_X);
  datos.y = leerEje(VRY_PIN, centroY, INVERTIR_Y);
  datos.btn = (digitalRead(SW_PIN) == LOW) ? 1 : 0;

  esp_now_send(macReceptor, (uint8_t *)&datos, sizeof(datos));

  Serial.printf("x=%d  y=%d\n", datos.x, datos.y);
  delay(20);   // 50 envíos por segundo
}