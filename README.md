#  Seguidor Solar de Doble Eje (Astronómico + LDR + Control Remoto ESP-NOW)

Sistema de seguimiento solar automatizado de dos ejes basado en **ESP32**. Combina el cálculo de efemérides astronómicas (posición exacta del sol según fecha, hora y coordenadas) con un sistema de corrección óptica fina mediante cuatro sensores **LDR**. 

Incluye un control remoto inalámbrico basado en **ESP32-C3** (mediante el protocolo de baja latencia **ESP-NOW**), memoria de posición no volátil resistente a cortes de energía y una interfaz web local para monitoreo y calibración en tiempo real.

---

## Características Principales

* **Seguimiento Híbrido (Astronómico + Óptico):**
  * **Cálculo Solar:** Calcula el azimut y la elevación del sol en tiempo real usando la hora UTC y las coordenadas geográficas configuradas.
  * **Corrección Fina por LDR:** 4 fotorresistencias separadas por una cruz opaca ajustan desviaciones mecánicas o errores acumulados (limitado a $\pm 5^\circ$ para evitar que las nubes desvíen el panel).
  * **Retorno Nocturno:** Al ocultarse el sol, el panel regresa automáticamente a su posición de reposo (Posición 0).
* **Control Inalámbrico (ESP-NOW):** Mando a distancia con joystick analógico y botón físico para alternar entre modo **Manual** y **Automático** sin necesidad de router WiFi.
* **Control Suave de Motores:**
  * **Eje Horizontal (Azimut):** Motor paso a paso (NEMA) controlado mediante interrupciones de temporizador por hardware ($20\text{ kHz}$) con rampas de aceleración y desaceleración para evitar pérdida de pasos y vibraciones.
  * **Eje Vertical (Elevación):** Motor DC controlado por PWM.
* **Gestión de Hora Redundante:** Sincronización inicial por internet (NTP) con respaldo en un reloj de tiempo real (**RTC DS1302**). También permite ajustar la hora desde el celular.
* **Memoria Anti-Apagones:** Guarda la posición actual y las correcciones de los LDR tanto en la RAM respaldada por batería del RTC (cada segundo, sin desgaste) como en la memoria Flash del ESP32.
* **Interfaz Web Integrada:** El ESP32 crea su propio punto de acceso WiFi (`SeguidorSolar`) con un panel de control accesible desde cualquier navegador en `http://192.168.4.1`.

---

##  Hardware Necesario

### Unidad Receptora (Panel Solar)
* **Microcontrolador:** ESP32 (Core Arduino 3.x)
* **Eje Azimutal:** Motor paso a paso NEMA + Driver **TB6600**
* **Eje Elevación:** Motor DC (actuador lineal o motorreductor) + Puente H **L298N**
* **Reloj:** Módulo RTC **DS1302** 
* **Sensores:** 4x Fotorresistencias (LDR) + 4x Resistencias de $10\text{ k}\Omega$ + Estructura en cruz opaca.

### Unidad Transmisora (Control Remoto)
* **Microcontrolador:** ESP32-C3 Super Mini
* **Control:** Módulo Joystick analógico de 2 ejes con pulsador (SW)

---

##  Diagrama de Conexiones (Pinout)

### 1. Receptor (ESP32 Principal)

| Componente | Pin del Módulo | Pin ESP32 | Notas |
| :--- | :--- | :--- | :--- |
| **Driver TB6600** | `PUL+` | `GPIO 18` | `PUL-`, `DIR-`, `ENA-` van a `GND` |
| *(Motor NEMA)* | `DIR+` | `GPIO 19` | |
| | `ENA+` | `GPIO 21` | |
| **Driver L298N** | `ENA` | `GPIO 25` | **Retirar el jumper** de ENA |
| *(Motor DC)* | `IN1` | `GPIO 26` | |
| | `IN2` | `GPIO 27` | Compartir `GND` con ESP32 |
| **RTC DS1302** | `CLK` | `GPIO 16` | Alimentar con `3V3` y `GND` |
| | `DAT` | `GPIO 17` | |
| | `RST` (CE) | `GPIO 4` | |
| **Sensores LDR** | Arriba-Izq (`TL`) | `GPIO 32` | Divisor de tensión: `3V3` $\rightarrow$ LDR $\rightarrow$ Pin $\rightarrow$ $10\text{ k}\Omega$ $\rightarrow$ `GND` |
| *(Vistos de frente)*| Arriba-Der (`TR`) | `GPIO 33` | |
| | Abajo-Izq (`BL`) | `GPIO 34` | |
| | Abajo-Der (`BR`) | `GPIO 35` | |
| **Indicador** | LED integrado | `GPIO 2` | Encendido = Modo Automático |

### 2. Transmisor (ESP32-C3 Super Mini)

| Pin Joystick | Pin ESP32-C3 | Notas |
| :--- | :--- | :--- |
| `VCC` | `3V3` | **NO usar 5V** (dañará los pines ADC) |
| `GND` | `GND` | |
| `VRx` | `GPIO 3` | Controla eje horizontal (NEMA) |
| `VRy` | `GPIO 4` | Controla eje vertical (Motor DC) |
| `SW` | `GPIO 10` | Botón para alternar Manual / Automático |

---

## Instalación y Configuración

1. **Librerías requeridas:**
   Instala las siguientes librerías desde el Gestor de Librerías del IDE de Arduino (asegúrate de usar **ESP32 Board Core 3.x**):
   * `Rtc by Makuna` (para el DS1302)

2. **Emparejamiento ESP-NOW (Paso obligatorio):**
   * Carga primero el código del **Receptor** en el ESP32 principal.
   * Abre el Monitor Serial a `115200` baudios y copia la dirección MAC que imprime al iniciar (ej. `F4:65:0B:BF:AC:80`).
   * Abre el código del **Transmisor**, pega esa dirección en la línea:
     ```cpp
     uint8_t macReceptor[] = {0xF4, 0x65, 0x0B, 0xBF, 0xAC, 0x80};
     ```
   * Carga el código en el **ESP32-C3**.

3. **Ajuste de Parámetros (En el código del Receptor):**
   Modifica las constantes en la sección `CONFIGURACIÓN` según tu ubicación y mecánica:
   * `WIFI_SSID` / `WIFI_PASS`: Credenciales de tu red local (opcional, solo para sincronizar la hora NTP al arrancar).
   * `LATITUD` / `LONGITUD` / `TZ_STRING`: Coordenadas geográficas de instalación.
   * `PASOS_REV_MOTOR` y `RELACION_REDUCTOR`: Configura según los microsteps de tu TB6600 y tu caja reductora.
   * `GRADOS_POR_SEG_DC`: Mide cuántos grados se mueve el eje vertical en 5 segundos a máxima velocidad para calibrar la estimación de ángulo.
   * `LDR_UMBRAL_SOL`: Ajusta este valor observando las lecturas de los LDR en la página web durante un día soleado vs. nublado.

---

##  Uso y Operación

### Modos de Funcionamiento
* **MANUAL:** El panel responde únicamente al joystick inalámbrico.
* **AUTOMATICO:** Sigue la trayectoria solar calculada y aplica micro-ajustes con los LDR. Al anochecer, vuelve a la posición `0` y espera hasta el amanecer. *(Nota: Requiere que el sistema tenga una hora válida).*
* **PARQUEO:** Lleva ambos ejes a la posición `0` (reposo) y cambia automáticamente a modo `MANUAL`. Se cancela si se mueve el joystick.

### Panel de Control Web
1. Conéctate desde tu teléfono o PC a la red WiFi creada por el panel:
   * **Red:** `SeguidorSolar`
   * **Contraseña:** `solar1234`
2. Abre un navegador y entra a **`http://192.168.4.1`**.
3. Desde la web podrás:
   * Monitorear ángulos del sol, posición estimada del panel, lecturas crudas de los 4 LDR y estado del joystick.
   * Cambiar entre modos o enviar el panel a **Posición 0**.
   * **Calibrar el cero:** Si moviste el panel manualmente con los motores apagados, colócalo en su posición inicial física y pulsa *"Fijar posición actual como 0"*.
   * **Sincronizar hora:** Si no hay internet ni batería en el RTC, puedes enviar la hora exacta de tu teléfono con un clic.
