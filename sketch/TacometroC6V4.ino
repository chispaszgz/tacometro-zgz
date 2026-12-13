// =====================================================================
//  TACOMETRO VMP  -  version para ESP32-C6 SuperMini (MakerGO)
// =====================================================================
//  Diferencias frente a la version original de ESP32 clasico:
//
//  1) BLUETOOTH. El C6 NO tiene Bluetooth Clasico (solo BLE 5.0), asi que
//     BluetoothSerial/SPP no existe. La impresora termica se ataca ahora por
//     BLE escribiendo los mismos bytes ESC/POS en una caracteristica GATT.
//     La clase ImpresoraBLE hereda de Print, de modo que el codigo de
//     impresion sigue usando write()/print()/println() sin cambios.
//  2) UART DEL GPS. En el C6 el "Serial2" del core es el LP-UART, con pines
//     fijos. El GPS pasa a Serial1, que si admite pines libres.
//  3) PINES. Los GPIO 32/27/23/16/17/2/15 del ESP32 clasico no existen o no
//     son utilizables en el C6; el mapa se ha rehecho evitando los pines de
//     strapping (4, 5, 8, 9) y los de USB (12, 13). GPIO15 si se usa, pero
//     solo como salida de LED: su condicion de strapping se lee al arrancar,
//     cuando el pin aun es entrada, asi que no interfiere.
//
//  IDE  -> Placa: "MakerGO ESP32 C6 SuperMini"
//       -> USB CDC On Boot: Enabled   (para ver el Monitor Serie por USB)
//       -> Partition Scheme: el que ofrezca >= 1,3 MB de app (BLE ocupa)
// =====================================================================

#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <TinyGPSPlus.h>
#include <U8g2lib.h>
#include <Wire.h>

// Pila BLE (sustituye a BluetoothSerial.h)
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLESecurity.h>
#include "host/ble_gap.h"   // NimBLE: estado de cifrado de la conexion
#include <esp_mac.h>

#if !defined(CONFIG_IDF_TARGET_ESP32C6)
#error "Este sketch es para ESP32-C6. Selecciona 'MakerGO ESP32 C6 SuperMini' en Herramientas > Placa."
#endif

// Declarado aqui arriba a proposito: el preprocesador de Arduino vuelca todos
// los prototipos justo despues de los #include, y nombreTipoImpresora() lo usa
// en su firma. Si el enum se declarase mas abajo, el prototipo no compilaria.
enum TipoImpresora : uint8_t { IMP_BLUETOOTH = 0, IMP_CABLE = 1 };

// --- DISPLAY ---
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// =====================================================================
//  MAPA DE PINES DEL ESP32-C6 SUPERMINI
// =====================================================================
//  Libres tras este reparto: 16(TX), 17(RX), 21, 22, 23
//  De la placa en uso:       8 (LED RGB), 15 (LED integrado)
//  Reservados:               9 (BOOT), 12/13 (USB)
//  GPIO16/17 se dejan libres aposta: por ahi sale el log de arranque de la ROM.
// ---------------------------------------------------------------------
// I2C del OLED: coinciden con los pines por defecto de la variante, asi
// que U8g2 los usa aunque vuelva a llamar internamente a Wire.begin().
#define PIN_SDA 20
#define PIN_SCL 19

// --- GPS (Serial1) ---
// Al modulo GPS no se le envia ninguna orden, asi que su RX no se cablea y el
// TX del UART se deja sin asignar (-1). El core solo pone pines por defecto si
// RX y TX son negativos a la vez, de modo que GPIO7 queda realmente libre.
#define GPS_RX  6      // entra el TX del modulo GPS
#define GPS_TX  -1     // sin usar: libera GPIO7
#define GPS_BAUD 9600
#define SerialGPS Serial1

TinyGPSPlus gps;

double gpsLat  = 0.0;
double gpsLon  = 0.0;
uint8_t gpsHora = 0;
uint8_t gpsMin  = 0;
uint8_t gpsSeg  = 0;
uint8_t  gpsDia  = 0;
uint8_t  gpsMes  = 0;
uint16_t gpsAnio = 0;
bool    gpsFix  = false;

// --- HORA DEL SISTEMA (UTC) ---
// Se separa de la posicion: puede haber hora valida sin fix. La fuente es el
// GPS cuando llega hora fresca; si no, el RTC DS3231 del bus I2C, que a su vez
// se sincroniza con el GPS cuando lo hay. calcularHoraLocal() parte de aqui.
enum FuenteHora : uint8_t { HORA_NINGUNA, HORA_RTC, HORA_GPS };
FuenteHora fuenteHora = HORA_NINGUNA;
bool horaValida = false;
int  utcAnio = 0, utcMes = 0, utcDia = 0, utcHora = 0, utcMin = 0, utcSeg = 0;
bool rtcPresente = false;

// --- HORA LOCAL (España) ---
int localDia = 0, localMes = 0, localAnio = 0;
int localHora = 0, localMin = 0, localSeg = 0;
int localDiaSemana = 0;  // 0=Domingo ... 6=Sabado

// --- PINES ---
const byte pinSensor   = 1;    // sensor de pulsos del rodillo (interrupcion)
const byte pinEmpezar  = 2;    // boton rojo
const byte pinImprimir = 3;    // boton azul
const byte pinMotor     = 0;   // puerta del MOSFET del motor de arranque (PWM)
const byte pinLedVerde  = 18;
const byte pinLedRojo   = 7;   // antes GPS_TX, libre al no cablear el RX del GPS
const byte pinLedAzul   = 14;
const byte pinLedSensor = 15;  // LED integrado: destella con cada pulso del sensor

// Si el LED de la placa luciera al reves (encendido en reposo), poner a 1.
#define LED_PLACA_INVERTIDO 0

inline void ledPlaca(bool encendido) {
  digitalWrite(pinLedSensor, LED_PLACA_INVERTIDO ? !encendido : encendido);
}

const float DIAMETRO_RODILLO = 6.0;

// --- FILTRO ANTIPICOS DEL SENSOR ---
// Un rebote del sensor o un pulso de ruido genera un intervalo minusculo y,
// por tanto, una velocidad disparada (miles de km/h). Cualquier lectura por
// encima de esta velocidad se considera espuria y se descarta en la
// interrupcion, de modo que ni siquiera contamina velMaxPico.
const float velMaxPlausible = 90.0;   // km/h: por encima se descarta como ruido
// Intervalo minimo coherente con velMaxPlausible (misma formula que
// leerVelocidad): kmh = (60e6/intervalo) * 3.14159 * D * 60 / 100000.
const unsigned long INTERVALO_MIN_US =
    (unsigned long)((60000000.0 * 3.14159 * DIAMETRO_RODILLO * 60.0 / 100000.0)
                    / velMaxPlausible);

// --- PARAMETROS DE LA PRUEBA ---
const float velocidadComienzo = 6.0;   // km/h: al superarse, se apaga el motor y arranca la prueba
const float velocidadColocado = 2.0;   // km/h: por encima, hay un VMP sobre el rodillo libre
const int   tiempoMaxColocar  = 60;    // segundos esperando a que coloquen el VMP
const int   tiempoPrueba      = 30;    // segundos que dura la prueba
const float margenVelMax      = 2.0;   // km/h: margen +- para la velocidad maxima mantenida 5 s
const int   tiempoArranque    = 4;     // segundos de rampa de aceleracion del motor de arranque
const int   tiempoMaxArranque = 15;    // segundos esperando velocidadComienzo; si no se alcanza, vuelve a ESPERA

// --- PWM DEL MOTOR (MOSFET) ---
const int pwmFreqMotor = 20000;  // Hz (>20 kHz: fuera del rango audible, sin pitido)
const int pwmResMotor  = 8;      // bits de resolucion -> duty 0..255
const int pwmMaxMotor  = 255;    // duty maximo (100 %)
const int pwmMinMotor  = 200;    // duty inicial de la rampa (~80 %)

// --- ESTADO ---
// El flujo es: BIENVENIDA -> ESPERA -> ARRANQUE -> MEDICION -> RESULTADO
// Desde ESPERA, el azul abre el arbol de menus:
//   MENU -> DATOS | HISTORICO | PERIFERICOS
// Dentro del arbol los papeles de los botones son:
//   AZUL corto = mover cursor   AZUL largo = entrar/actuar   ROJO = a ESPERA
enum Estado { BIENVENIDA, ESPERA, MENU, DATOS, HISTORICO, PERIFERICOS,
              ARRANQUE, MEDICION, RESULTADO };
Estado estadoActual = BIENVENIDA;

// --- DATOS DE LA PRUEBA ---
unsigned long tiempoInicioArranque = 0;
bool          vmpColocado    = false;  // el rodillo libre gira: hay un VMP encima
unsigned long tiempoColocado = 0;      // instante en que se detecto
unsigned long tiempoInicioPrueba = 0;
float velMaxPico = 0;       // pico absoluto alcanzado
float velMaxMantenida = 0;  // mayor velocidad sostenida 5 s (dentro del margen)

#define N_MUESTRAS 20        // 5 s con una mediana cada 250 ms
float muestras[N_MUESTRAS];
int   idxMuestra  = 0;
int   numMuestras = 0;

// --- SUAVIZADO POR MEDIANA (cada 500 ms) ---
// Durante la prueba se sub-muestrea rapido y, cada 500 ms, se toma la mediana
// de esas sub-muestras como valor oficial. La mediana ignora un pico aislado
// (aunque caiga dentro del rango plausible), de modo que la subida es
// progresiva y velMaxPico no registra esos picos.
#define VENTANA_MS       250 // periodo de consolidacion: 4 muestras/s
#define SUB_INTERVALO_MS 25  // cada cuanto se sub-muestrea dentro de la ventana
#define SUB_N            12   // capacidad del buffer (VENTANA_MS/SUB_INTERVALO_MS + margen)

// --- HISTORICO COMPLETO PARA LA GRAFICA DEL TICKET ---
#define MAX_PUNTOS 120       // tiempoPrueba (30 s) / 250 ms
float histVel[MAX_PUNTOS];
int   nPuntos = 0;
// Segundos entre puntos. Normalmente VENTANA_MS; al cargar una prueba antigua
// se toma del propio archivo, para que la grafica salga a escala.
float histDt = VENTANA_MS / 1000.0f;

// Bitmap monocromo de la grafica (1 bit = 1 px). Ancho multiplo de 8.
#define G_W 384              // ancho en px (todo el papel de 58 mm)
#define G_H 200              // alto en px
#define G_BYTES (G_W / 8)    // bytes por fila
uint8_t bmp[G_BYTES * G_H];  // 9600 bytes

// Tamano del buffer de la carga del QR de datos (ver construirCargaQR)
#define TAM_CARGA_QR 320

volatile unsigned long intervalo = 0;
volatile unsigned long tiempoUltimoPulso = 0;

// =====================================================================
//  AVISOS LUMINOSOS
// =====================================================================
// --- LED RGB DE LA PLACA (WS2812 en GPIO8): un color por pantalla ---
// Brillo bajo aposta: a plena potencia este LED deslumbra.
#define BRILLO_RGB 24

struct ColorRGB { uint8_t r, g, b; };
static const ColorRGB COLOR_ESTADO[] = {
  {BRILLO_RGB, BRILLO_RGB, BRILLO_RGB},   // BIENVENIDA:  blanco
  {0,          BRILLO_RGB, 0},            // ESPERA:      verde
  {0,          BRILLO_RGB, BRILLO_RGB},   // MENU:        cian
  {BRILLO_RGB / 2, 0,      BRILLO_RGB},   // DATOS:       violeta
  {BRILLO_RGB, BRILLO_RGB, 0},            // HISTORICO:   amarillo
  {BRILLO_RGB, 0,          BRILLO_RGB},   // PERIFERICOS: magenta
  {BRILLO_RGB, BRILLO_RGB / 3, 0},        // ARRANQUE:    naranja
  {BRILLO_RGB, 0,          0},            // MEDICION:    rojo
  {0,          0,          BRILLO_RGB},   // RESULTADO:   azul
};
static_assert(sizeof(COLOR_ESTADO) / sizeof(COLOR_ESTADO[0]) == RESULTADO + 1,
              "Falta un color: la tabla debe cubrir todos los estados");

// Solo se escribe al cambiar de pantalla: el protocolo del WS2812 es sensible
// al tiempo y no conviene repetirlo en cada vuelta del loop.
void actualizarLedRGB() {
  static int ultimo = -1;
  if ((int)estadoActual == ultimo) return;
  ultimo = (int)estadoActual;
  const ColorRGB& c = COLOR_ESTADO[estadoActual];
  rgbLedWrite(PIN_RGB_LED, c.r, c.g, c.b);
}

// --- DESTELLO DEL LED INTEGRADO CON CADA PULSO DEL SENSOR ---
// No se toca el LED dentro de la interrupcion: basta con vigilar la marca de
// tiempo del ultimo pulso. Por encima de unas 2000 rpm los pulsos se solapan y
// el LED se ve fijo, que es justo la indicacion util de "rodillo girando".
#define DESTELLO_SENSOR_MS 30

void actualizarLedSensor() {
  static unsigned long ultimoVisto = 0;
  static unsigned long apagarEn    = 0;

  noInterrupts();
  unsigned long t = tiempoUltimoPulso;
  interrupts();

  if (t != ultimoVisto) {              // ha entrado un pulso nuevo
    ultimoVisto = t;
    ledPlaca(true);
    apagarEn = millis() + DESTELLO_SENSOR_MS;
  } else if (apagarEn != 0 && (long)(millis() - apagarEn) >= 0) {
    ledPlaca(false);
    apagarEn = 0;
  }
}

// =====================================================================
//  IMPRESORA TERMICA POR BLE
// =====================================================================
// Sustituto de BluetoothSerial. Al heredar de Print se conservan write(),
// print() y println(), asi que las funciones imprimir(), imprimirQR() e
// imprimirGrafica() son identicas a las del sketch original salvo el nombre
// del objeto (SerialBT -> impresora).

// Diagnostico por el Monitor Serie al arrancar. Se puede forzar desde las
// opciones de compilacion (-DDIAGNOSTICO_BLE=2) sin tocar este archivo.
//   0 = desactivado (funcionamiento normal)
//   1 = lista los dispositivos BLE al alcance
//   2 = ademas conecta con la impresora y vuelca su arbol de servicios GATT
//   3 = ademas imprime un ticket de prueba con datos ficticios
#ifndef DIAG_MANDO
#define DIAG_MANDO 0       // 1: vuelca el mapa HID y cada informe del mando
#endif
#ifndef DIAGNOSTICO_BLE
#define DIAGNOSTICO_BLE 0
#endif

// Nombre anunciado por la impresora; basta con que aparezca como subcadena.
const char* NOMBRE_IMPRESORA = "MP210";

// Direccion BLE de la impresora. Si se deja vacia se busca solo por nombre y
// por perfil de servicio. Verificada por rastreo el 03/08/2026: en esta MP210
// la direccion BLE coincide con la MAC de Bluetooth Clasico que usaba el
// sketch antiguo. Si cambias de impresora, averiguala con DIAGNOSTICO_BLE = 1.
const char* MAC_IMPRESORA = "dc:0d:51:0f:f2:df";

// Perfiles GATT habituales en impresoras ESC/POS de 58 mm. Se busca cualquiera
// de ellos y, si no aparece ninguno, se usa la primera caracteristica que
// admita escritura.
struct PerfilImpresora { const char* servicio; const char* escritura; };
static const PerfilImpresora PERFILES[] = {
  {"000018f0-0000-1000-8000-00805f9b34fb", "00002af1-0000-1000-8000-00805f9b34fb"},
  {"0000ff00-0000-1000-8000-00805f9b34fb", "0000ff02-0000-1000-8000-00805f9b34fb"},
  {"0000ae30-0000-1000-8000-00805f9b34fb", "0000ae01-0000-1000-8000-00805f9b34fb"},
  {"49535343-fe7d-4ae5-8fa9-9fafd205e455", "49535343-8841-43f4-a8d4-ecbe34729bb3"},
  {"0000ffe0-0000-1000-8000-00805f9b34fb", "0000ffe1-0000-1000-8000-00805f9b34fb"},
};
static const int N_PERFILES = sizeof(PERFILES) / sizeof(PERFILES[0]);

// Interfaz comun a las dos impresoras. El codigo de impresion trabaja siempre
// contra este tipo, asi que cambiar de modelo no le afecta.
class Impresora : public Print {
public:
  virtual bool conectar()  = 0;   // deja la impresora lista para recibir bytes
  virtual bool conectado() = 0;
};

class ImpresoraBLE : public Impresora {
public:
  void begin();
  bool conectar() override { return conectarCon(12000); }
  bool conectar(uint32_t timeoutMs) { return conectarCon(timeoutMs); }
  bool conectado() override;
  void desconectar();

  size_t write(uint8_t b) override;
  size_t write(const uint8_t* datos, size_t len) override;
  void   flush() override;

private:
  bool conectarCon(uint32_t timeoutMs);
  BLEClient*               _cli = nullptr;
  BLERemoteCharacteristic* _chr = nullptr;
  bool     _conRespuesta = true;   // escritura con ACK: sirve de control de flujo
  uint16_t _tam = 20;              // bytes utiles por escritura GATT
  uint8_t  _buf[244];
  size_t   _n = 0;

  void enviarBloque();
  bool localizarCaracteristica();
};

// --- IMPRESORA POR CABLE (TTL serie) ---
// Modulo termico de 58 mm con interfaz USB/TTL/RS232; se usa la TTL, que es
// UART pura. El C6 solo tiene dos UART de alta velocidad: la 1 la ocupa el GPS,
// asi que la impresora va en la 0 (Serial0) reasignada a GPIO4/GPIO5.
// No se usan GPIO16/17 aposta: son los pines por defecto de UART0 y por ahi
// sale el log de arranque de la ROM, que la impresora imprimiria como basura.
#define IMP_TX      4        // ESP32 TX -> RX de la impresora
#define IMP_RX      5        // ESP32 RX <- TX de la impresora (opcional)
#define IMP_BAUD    9600     // ver la hoja de autotest de la impresora
#define IMP_BLOQUE  64       // bytes por rafaga
#define IMP_PAUSA   0        // ms entre rafagas; subir si pierde datos

class ImpresoraSerie : public Impresora {
public:
  void begin();
  bool conectar()  override { return true; }   // no hay enlace que negociar
  bool conectado() override { return true; }

  size_t write(uint8_t b) override;
  size_t write(const uint8_t* datos, size_t len) override;
  void   flush() override;
};

ImpresoraBLE   impresoraBLE;
ImpresoraSerie impresoraSerie;

// --- SELECCION DE IMPRESORA (pantalla de opciones, se recuerda en la NVS) ---
// El enum TipoImpresora esta declarado arriba del todo, junto a los #include.
TipoImpresora tipoImpresora = IMP_CABLE;
Impresora*    impresora     = &impresoraBLE;
Preferences   prefs;

void aplicarTipoImpresora() {
  impresora = (tipoImpresora == IMP_CABLE) ? (Impresora*)&impresoraSerie
                                           : (Impresora*)&impresoraBLE;
}

const char* nombreTipoImpresora(TipoImpresora t) {
  return (t == IMP_CABLE) ? "Cable (serie TTL)" : "Bluetooth (BLE)";
}

// --- AGENTE QUE REALIZA LA PRUEBA (se teclea en OPCIONES, sale en el ticket) ---
#define MAX_AGENTE 16
#define MAX_NOTA   22
char nombreAgente[MAX_AGENTE + 1] = "";
char notaPrueba[MAX_NOTA + 1]     = "";

// --- IDENTIDAD DEL APARATO ---
// FW_VERSION la cambias tu en cada version publicada; PROTO_VERSION solo
// cuando el formato de las respuestas JSON deje de ser compatible, para que
// la webapp pueda avisar en vez de fallar de forma rara.
#define FW_VERSION    "1.7.1"
#define PROTO_VERSION 1
#define MAX_ID_DISP   20
char idDispositivo[MAX_ID_DISP + 1] = "";

// Almacen de pruebas en LittleFS (ver guardarPrueba(), mas abajo)
bool fsListo = false;

// Solo se escribe en la NVS si el valor ha cambiado, para no gastar la flash.
void guardarOpciones() {
  if (prefs.getUChar("impresora", 0xFF) != (uint8_t)tipoImpresora) {
    prefs.putUChar("impresora", (uint8_t)tipoImpresora);
  }
  if (prefs.getString("agente", "") != String(nombreAgente)) {
    prefs.putString("agente", nombreAgente);
  }
  if (prefs.getString("nota", "") != String(notaPrueba)) {
    prefs.putString("nota", notaPrueba);
  }
}

void ImpresoraSerie::begin() {
  Serial0.begin(IMP_BAUD, SERIAL_8N1, IMP_RX, IMP_TX);
}

size_t ImpresoraSerie::write(uint8_t b) {
  return Serial0.write(b);
}

// Se trocea el envio y se espera a que cada rafaga salga por el cable: asi el
// buffer de la impresora no se desborda al mandar el bitmap de la grafica.
size_t ImpresoraSerie::write(const uint8_t* datos, size_t len) {
  size_t restan = len;
  while (restan > 0) {
    size_t n = (restan > IMP_BLOQUE) ? IMP_BLOQUE : restan;
    Serial0.write(datos, n);
    Serial0.flush();
    datos  += n;
    restan -= n;
#if IMP_PAUSA > 0
    delay(IMP_PAUSA);
#endif
  }
  return len;
}

void ImpresoraSerie::flush() {
  Serial0.flush();
}

void ImpresoraBLE::begin() {
  BLEDevice::init("TacometroVMP");
  BLEDevice::setMTU(247);          // hay que pedirlo antes de conectar
  _cli = BLEDevice::createClient();
}

bool ImpresoraBLE::conectado() {
  return _cli != nullptr && _cli->isConnected() && _chr != nullptr;
}

void ImpresoraBLE::desconectar() {
  if (_cli && _cli->isConnected()) _cli->disconnect();
  _chr = nullptr;
  _n = 0;
}

// Busca la impresora, se conecta y localiza la caracteristica de escritura.
bool ImpresoraBLE::conectarCon(uint32_t timeoutMs) {
  if (conectado()) return true;
  if (_cli == nullptr) return false;
  _chr = nullptr;
  _n = 0;

  // --- Rastreo ---
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);       // pide el nombre completo en el scan response
  scan->setInterval(100);
  scan->setWindow(99);

  uint32_t segundos = timeoutMs / 1000;
  if (segundos < 3) segundos = 3;
  BLEScanResults* res = scan->start(segundos, false);

  bool encontrada = false;
  BLEAddress dir;
  uint8_t tipoDir = 0;

  for (int i = 0; res != nullptr && i < res->getCount(); i++) {
    BLEAdvertisedDevice d = res->getDevice(i);
    String nombre = d.getName();
    String mac    = d.getAddress().toString();
    bool coincide = false;

    if (strlen(MAC_IMPRESORA) > 0) {
      coincide = mac.equalsIgnoreCase(MAC_IMPRESORA);
    } else {
      if (nombre.length() > 0 && strlen(NOMBRE_IMPRESORA) > 0 &&
          nombre.indexOf(NOMBRE_IMPRESORA) >= 0) {
        coincide = true;
      }
      for (int k = 0; !coincide && k < N_PERFILES; k++) {
        if (d.isAdvertisingService(BLEUUID(String(PERFILES[k].servicio)))) coincide = true;
      }
    }

    if (coincide) {
      dir        = d.getAddress();
      tipoDir    = d.getAddressType();
      encontrada = true;
      Serial.printf("[BLE] Impresora: %s  (%s)\n", nombre.c_str(), mac.c_str());
      break;
    }
  }
  scan->stop();
  scan->clearResults();

  if (!encontrada) {
    Serial.println("[BLE] No se ha encontrado la impresora");
    return false;
  }

  // --- Conexion ---
  if (!_cli->connect(dir, tipoDir, timeoutMs)) {
    Serial.println("[BLE] Fallo al conectar");
    return false;
  }
  // Intervalo de conexion corto: acelera el envio del bitmap de la grafica.
  _cli->updateConnParams(12, 24, 0, 500);   // 15-30 ms, timeout 5 s
  delay(300);                               // margen para que la impresora se asiente

  if (!localizarCaracteristica()) {
    Serial.println("[BLE] No hay caracteristica de escritura");
    _cli->disconnect();
    return false;
  }

  uint16_t mtu = _cli->getMTU();
  _tam = (mtu > 23) ? (mtu - 3) : 20;       // 3 bytes de cabecera ATT
  if (_tam > sizeof(_buf)) _tam = sizeof(_buf);
  if (_tam < 20) _tam = 20;
  Serial.printf("[BLE] Conectada. MTU=%u, bloque=%u B, %s\n",
                mtu, _tam, _conRespuesta ? "con ACK" : "sin ACK");
  return true;
}

// Recorre el arbol GATT una sola vez y elige la mejor candidata:
//   3 = servicio y caracteristica de un perfil conocido
//   2 = caracteristica de un perfil conocido
//   1 = cualquier caracteristica escribible
bool ImpresoraBLE::localizarCaracteristica() {
  std::map<std::string, BLERemoteService*>* servicios = _cli->getServices();
  if (servicios == nullptr) return false;

  BLERemoteCharacteristic* mejor = nullptr;
  int mejorPunt = 0;

  for (auto& s : *servicios) {
    BLERemoteService* svc = s.second;
    BLEUUID uuidSvc = svc->getUUID();

    int idxPerfil = -1;
    for (int k = 0; k < N_PERFILES; k++) {
      if (uuidSvc.equals(BLEUUID(String(PERFILES[k].servicio)))) { idxPerfil = k; break; }
    }

    std::map<std::string, BLERemoteCharacteristic*>* cars = svc->getCharacteristics();
    if (cars == nullptr) continue;

    for (auto& c : *cars) {
      BLERemoteCharacteristic* chr = c.second;
      if (!chr->canWrite() && !chr->canWriteNoResponse()) continue;

      BLEUUID uuidChr = chr->getUUID();
      int punt = 1;
      if (idxPerfil >= 0 && uuidChr.equals(BLEUUID(String(PERFILES[idxPerfil].escritura)))) {
        punt = 3;
      } else {
        for (int k = 0; k < N_PERFILES; k++) {
          if (uuidChr.equals(BLEUUID(String(PERFILES[k].escritura)))) { punt = 2; break; }
        }
      }
      Serial.printf("[BLE]   svc %s / chr %s  (punt %d)\n",
                    uuidSvc.toString().c_str(), uuidChr.toString().c_str(), punt);
      if (punt > mejorPunt) { mejorPunt = punt; mejor = chr; }
    }
  }

  if (mejor == nullptr) return false;
  _chr = mejor;
  // Con ACK la propia impresora marca el ritmo; sin ACK hay que espaciar.
  _conRespuesta = _chr->canWrite();
  return true;
}

void ImpresoraBLE::enviarBloque() {
  if (_n == 0) return;
  if (_chr != nullptr && _cli != nullptr && _cli->isConnected()) {
    _chr->writeValue(_buf, _n, _conRespuesta);
    if (!_conRespuesta) delay(12);   // sin ACK: dar tiempo al buffer de la impresora
  }
  _n = 0;
}

size_t ImpresoraBLE::write(uint8_t b) {
  _buf[_n++] = b;
  if (_n >= _tam) enviarBloque();
  return 1;
}

size_t ImpresoraBLE::write(const uint8_t* datos, size_t len) {
  size_t restan = len;
  while (restan > 0) {
    size_t hueco = _tam - _n;
    if (hueco > restan) hueco = restan;
    memcpy(_buf + _n, datos, hueco);
    _n     += hueco;
    datos  += hueco;
    restan -= hueco;
    if (_n >= _tam) enviarBloque();
  }
  return len;
}

void ImpresoraBLE::flush() {
  enviarBloque();
  delay(50);   // margen para que la impresora vacie su cola
}

// Lista por el Monitor Serie todo lo que se anuncia por BLE.
void escanearBLE() {
  Serial.println("\n[BLE] Rastreando 8 s...");
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  BLEScanResults* res = scan->start(8, false);
  for (int i = 0; res != nullptr && i < res->getCount(); i++) {
    BLEAdvertisedDevice d = res->getDevice(i);
    Serial.printf("  %-24s %s  RSSI %d\n",
                  d.getName().length() ? d.getName().c_str() : "(sin nombre)",
                  d.getAddress().toString().c_str(), d.getRSSI());
  }
  scan->clearResults();
  Serial.println("[BLE] Fin del rastreo\n");
}

// =====================================================================

void iniciarArranque();
void ejecutarArranque();
void iniciarMedida();
void ejecutarMedida();
void ejecutarResultado();
// =====================================================================
//  TECLADO BLE (HID sobre GATT)
// =====================================================================
// Verificado con el M7 el 04/08/2026: admite emparejamiento Just Works con
// bonding y entrega informes de 8 bytes en el formato estandar de teclado:
//   [modificadores][reservado][6 codigos HID]
// No hay evento de "tecla soltada": cada informe es el estado completo, asi
// que las teclas nuevas se detectan comparando con el informe anterior.
//
// Solo se traducen letras, digitos y espacio (siempre en MAYUSCULAS, lo que
// evita tener que seguir el estado de Shift y de Bloq Mayus, que este teclado
// reporta como tecla mantenida). No hay ñ ni acentos: sus codigos dependen de
// la distribucion y el OLED tampoco los tiene en esta fuente.
const char* NOMBRE_TECLADO = "M7";
const char* MAC_TECLADO    = "54:25:54:9b:00:02";
#define UUID_HID_SVC    "00001812-0000-1000-8000-00805f9b34fb"
#define UUID_HID_REPORT "00002a4d-0000-1000-8000-00805f9b34fb"

// Codigos que devuelve leer() ademas de los caracteres imprimibles
#define TEC_NADA     -1
#define TEC_ACEPTAR  '\n'
#define TEC_BORRAR   '\b'
#define TEC_CANCELAR 27

class TecladoBLE {
public:
  bool conectar(uint32_t timeoutMs = 12000);
  void desconectar();
  bool conectado() { return _cli != nullptr && _cli->isConnected(); }
  int  leer();                     // TEC_NADA si no hay nada pendiente
  static void alRecibir(BLERemoteCharacteristic* chr, uint8_t* datos,
                        size_t len, bool);
private:
  BLEClient* _cli = nullptr;
};

TecladoBLE teclado;

// Cola circular entre la tarea BLE (que rellena) y el loop (que consume)
static volatile char  colaTec[16];
static volatile uint8_t colaCab = 0, colaCol = 0;
static uint8_t ultimasTeclas[6] = {0};

static void encolarTecla(char c) {
  uint8_t sig = (colaCab + 1) % sizeof(colaTec);
  if (sig == colaCol) return;            // cola llena: se descarta
  colaTec[colaCab] = c;
  colaCab = sig;
}

// Codigo HID -> caracter. Siempre mayusculas.
static char traducirHID(uint8_t k) {
  if (k >= 0x04 && k <= 0x1D) return 'A' + (k - 0x04);   // A..Z
  if (k >= 0x1E && k <= 0x26) return '1' + (k - 0x1E);   // 1..9
  if (k == 0x27) return '0';
  if (k == 0x2C) return ' ';
  if (k == 0x28) return TEC_ACEPTAR;                      // Intro
  if (k == 0x2A) return TEC_BORRAR;                       // Retroceso
  if (k == 0x29) return TEC_CANCELAR;                     // Esc
  return 0;                                               // resto: se ignora
}

void TecladoBLE::alRecibir(BLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
  if (len < 8) return;
  for (int i = 2; i < 8; i++) {
    uint8_t k = d[i];
    if (k == 0) continue;
    bool yaEstaba = false;
    for (int j = 0; j < 6; j++) if (ultimasTeclas[j] == k) yaEstaba = true;
    if (!yaEstaba) {
      char c = traducirHID(k);
      if (c) encolarTecla(c);
    }
  }
  memcpy(ultimasTeclas, d + 2, 6);
}

int TecladoBLE::leer() {
  if (colaCol == colaCab) return TEC_NADA;
  char c = colaTec[colaCol];
  colaCol = (colaCol + 1) % sizeof(colaTec);
  return (int)c;
}

bool TecladoBLE::conectar(uint32_t timeoutMs) {
  if (conectado()) return true;

  // Just Works con bonding: sin cifrado el teclado no envia ninguna tecla
  BLESecurity::setCapability(ESP_IO_CAP_NONE);
  BLESecurity::setAuthenticationMode(true, false, true);

  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  BLEScanResults* res = scan->start(timeoutMs / 1000, false);

  bool hallado = false;
  BLEAddress dir;
  uint8_t tipo = 0;
  for (int i = 0; res != nullptr && i < res->getCount(); i++) {
    BLEAdvertisedDevice d = res->getDevice(i);
    if (d.getAddress().toString().equalsIgnoreCase(MAC_TECLADO) ||
        d.getName().indexOf(NOMBRE_TECLADO) >= 0) {
      dir = d.getAddress(); tipo = d.getAddressType(); hallado = true;
      break;
    }
  }
  scan->stop();
  scan->clearResults();
  if (!hallado) return false;

  if (_cli == nullptr) _cli = BLEDevice::createClient();
  if (!_cli->connect(dir, tipo, timeoutMs)) return false;
  if (!_cli->secureConnection()) { _cli->disconnect(); return false; }

  BLERemoteService* svc = _cli->getService(BLEUUID(String(UUID_HID_SVC)));
  if (svc == nullptr) { _cli->disconnect(); return false; }

  // Suscribirse a todos los informes de entrada del teclado
  int n = 0;
  std::map<std::string, BLERemoteCharacteristic*>* cars = svc->getCharacteristics();
  if (cars != nullptr) {
    for (auto& c : *cars) {
      if (c.second->getUUID().equals(BLEUUID(String(UUID_HID_REPORT))) &&
          c.second->canNotify()) {
        c.second->registerForNotify(TecladoBLE::alRecibir);
        n++;
      }
    }
  }
  if (n == 0) { _cli->disconnect(); return false; }

  memset(ultimasTeclas, 0, sizeof(ultimasTeclas));
  colaCab = colaCol = 0;
  return true;
}

void TecladoBLE::desconectar() {
  if (_cli && _cli->isConnected()) _cli->disconnect();
}

// =====================================================================

// =====================================================================
//  MANDO BLE "AB Shutter3" (disparador de camara para movil, dos botones)
// =====================================================================
// Se anuncia como "AB Shutter3" y es un dispositivo HID sobre GATT. Con el
// movil, el boton GRANDE sube el volumen y el PEQUEÑO lo baja: son los usos
// Consumer Control 0xE9 (Volume Increment) y 0xEA (Volume Decrement).
//   Boton GRANDE (volumen +)  -> ROJO
//   Boton PEQUEÑO (volumen -) -> AZUL
//
// Como hay variantes de este mando con informes distintos, no se asume un
// formato fijo: al conectar se lee el Report Map (0x2A4B) y se localiza en
// que informe y en que bits van los usos 0xE9/0xEA. Si el mapa no se puede
// interpretar se usa una heuristica (valor de 16 bits 0xE9/0xEA o mapa de
// bits con bit0 = subir y bit1 = bajar).
//
// Pulsacion larga del AZUL: si el mando informa de cuanto se mantiene
// pulsado (pulsado ... soltado), basta con mantenerlo. Si envia "pulsado" y
// "soltado" seguidos por larga que sea la pulsacion, se usa el doble clic:
//   un clic                 -> AZUL corto (emitido al cerrar la ventana de
//                              doble clic, ~350 ms de retardo)
//   dos clics en < 350 ms   -> AZUL largo (750 ms, por encima del umbral
//                              de leerAzul(), que asi la clasifica larga)
// Las pantallas consultan rojoActivo()/azulActivo(), que miran el pin fisico
// y el mando a la vez, asi que la logica de corto/largo no cambia.
//
// Direccion: si no hay ninguna guardada (o se manda "SETMANDO auto"), se
// busca por nombre y la que se encuentra se guarda en la NVS junto con su
// tipo (publica/aleatoria); a partir de ahi se conecta directamente.
// OJO: el mando solo atiende a un equipo a la vez. Hay que olvidarlo en el
// movil (o apagar alli el Bluetooth) para que el tacometro pueda usarlo.
//
// Cada report ID va en su propia caracteristica 0x2A4D: hay que recorrerlas
// POR HANDLE, porque el mapa por UUID de la libreria colapsa las repetidas.
const char* NOMBRE_MANDO = "AB Shutter3";
#define MAC_MANDO_DEFECTO    ""     // vacia: se busca por nombre
#define TIPO_DIR_DESCONOCIDO 0xFF
char    macMando[18] = MAC_MANDO_DEFECTO;   // editable por USB (SETMANDO), en la NVS
uint8_t tipoDirMando = TIPO_DIR_DESCONOCIDO; // 0 publica, 1 aleatoria
#define MANDO_USO_SUBIR      0xE9   // Consumer: Volume Increment (boton grande)
#define MANDO_USO_BAJAR      0xEA   // Consumer: Volume Decrement (boton pequeño)
#define MANDO_MANTENER_MS    300    // pulsado mas que esto: es una pulsacion real mantenida
#define MANDO_DOBLE_MS       350    // ventana para el doble clic del azul
#define MANDO_PULSO_CORTO_MS 150    // duracion virtual de una pulsacion corta
#define MANDO_PULSO_LARGO_MS 750    // > PULSACION_LARGA_MS: leerAzul() la ve larga
#define MANDO_REINTENTO_MS   8000   // entre intentos de reconexion
#define MANDO_TIMEOUT_MS     4000   // espera maxima por intento (en su propia tarea)
#define MANDO_SCAN_S         3
#define MANDO_CIFRADO_MS     5000   // espera maxima a que termine el emparejamiento      // rastreo por nombre cuando no hay direccion

// Donde van los botones dentro de los informes, segun el Report Map
#define MANDO_MAX_CAMPOS   6
#define MANDO_MAPA_MAX     256    // Report Map que se guarda en la NVS
#define MANDO_MAX_INFORMES 8
#define BOTON_SUBIR 1
#define BOTON_BAJAR 2
struct CampoMando {
  uint8_t  id;      // report ID (0 si el descriptor no usa IDs)
  uint16_t bit;     // desplazamiento del primer bit en el informe (sin el ID)
  uint8_t  tam;     // bits por elemento
  uint8_t  cuenta;  // elementos (solo en arrays)
  int32_t  base;    // uso = base + valor (solo en arrays)
  uint8_t  boton;   // BOTON_SUBIR / BOTON_BAJAR, o 0 si es un array de usos
};

class MandoBLE {
public:
  bool conectado() { return _cli != nullptr && _cli->isConnected(); }
  bool rojo() { return _rojoPulsado || (long)(_rojoHasta - millis()) > 0; }
  bool azul();
  bool conectar(uint32_t timeoutMs);
  void desconectar() { if (_cli && _cli->isConnected()) _cli->disconnect(); }
  static void alRecibir(BLERemoteCharacteristic* chr, uint8_t* d, size_t len, bool);
private:
  bool localizar(BLEAddress& dir, uint8_t& tipo);
  static void analizarMapa(const uint8_t* p, size_t len);
  static void anadirCampo(const CampoMando& c);
  static void cambiarSubir(bool pulsado);
  static void cambiarBajar(bool pulsado);
  static void reiniciarEstado();

  BLEClient* _cli = nullptr;
  static CampoMando _campos[MANDO_MAX_CAMPOS];
  static uint8_t  _nCampos;
  static uint16_t _handles[MANDO_MAX_INFORMES];  // caracteristica -> report ID
  static uint8_t  _ids[MANDO_MAX_INFORMES];
  static uint8_t  _nInformes;
  static volatile bool _rojoPulsado, _azulPulsado, _azulMantenido;
  static volatile unsigned long _rojoHasta, _azulHasta, _tAzulPulsado;
  static volatile uint8_t _clicsAzul;            // clics del azul pendientes de resolver
  static volatile unsigned long _ultimoClicAzul;
};

CampoMando MandoBLE::_campos[MANDO_MAX_CAMPOS];
uint8_t  MandoBLE::_nCampos = 0;
uint16_t MandoBLE::_handles[MANDO_MAX_INFORMES];
uint8_t  MandoBLE::_ids[MANDO_MAX_INFORMES];
uint8_t  MandoBLE::_nInformes = 0;
volatile bool MandoBLE::_rojoPulsado = false;
volatile bool MandoBLE::_azulPulsado = false;
volatile bool MandoBLE::_azulMantenido = false;
volatile unsigned long MandoBLE::_rojoHasta = 0;
volatile unsigned long MandoBLE::_azulHasta = 0;
volatile unsigned long MandoBLE::_tAzulPulsado = 0;
volatile uint8_t MandoBLE::_clicsAzul = 0;
volatile unsigned long MandoBLE::_ultimoClicAzul = 0;

MandoBLE mando;

// Los botones fisicos y los del mando se consultan siempre por aqui
bool rojoActivo() { return digitalRead(pinEmpezar)  == LOW || mando.rojo(); }
bool azulActivo() { return digitalRead(pinImprimir) == LOW || mando.azul(); }

void MandoBLE::reiniciarEstado() {
  _rojoPulsado = _azulPulsado = _azulMantenido = false;
  _rojoHasta = _azulHasta = 0;
  _clicsAzul = 0;
}

// Boton grande. Se ve en cuanto llega el "pulsado"; el pulso virtual minimo
// garantiza que el loop lo vea aunque el "soltado" llegue enseguida.
void MandoBLE::cambiarSubir(bool p) {
  if (p && !_rojoPulsado) _rojoHasta = millis() + MANDO_PULSO_CORTO_MS;
  _rojoPulsado = p;
}

// Boton pequeño. Una pulsacion breve cuenta como clic (para el doble clic);
// una mantenida la resuelve azul() mientras dure.
void MandoBLE::cambiarBajar(bool p) {
  unsigned long t = millis();
  if (p && !_azulPulsado) {
    _tAzulPulsado = t;
    _azulMantenido = false;
  } else if (!p && _azulPulsado && !_azulMantenido) {
    _ultimoClicAzul = t;
    if (_clicsAzul < 2) _clicsAzul++;
  }
  _azulPulsado = p;
}

// Se llama desde el loop. Si el boton lleva pulsado mas de MANDO_MANTENER_MS,
// el mando informa de la duracion real y el azul dura lo que el dedo. Si no,
// se resuelven los clics: dos dentro de la ventana son una pulsacion larga;
// uno solo, al cerrarse la ventana sin segundo clic, una corta. La comparacion
// con signo sobrevive al desborde de millis().
bool MandoBLE::azul() {
  unsigned long t = millis();
  if (_azulPulsado && !_azulMantenido && t - _tAzulPulsado >= MANDO_MANTENER_MS) {
    _azulMantenido = true;
    _clicsAzul = 0;
  }
  if (_azulMantenido) return _azulPulsado;

  if (_clicsAzul >= 2) {
    _clicsAzul = 0;
    _azulHasta = t + MANDO_PULSO_LARGO_MS;
  } else if (_clicsAzul == 1 && t - _ultimoClicAzul > MANDO_DOBLE_MS) {
    _clicsAzul = 0;
    _azulHasta = t + MANDO_PULSO_CORTO_MS;
  }
  return (long)(_azulHasta - t) > 0;
}

void MandoBLE::anadirCampo(const CampoMando& c) {
  if (_nCampos < MANDO_MAX_CAMPOS) _campos[_nCampos++] = c;
}

// Interprete minimo de descriptores HID: solo sigue lo necesario para saber
// en que informe y en que bits caen los usos de volumen de la pagina
// Consumer (0x0C). Push/Pop y usos extendidos de 32 bits no se contemplan.
void MandoBLE::analizarMapa(const uint8_t* p, size_t len) {
  _nCampos = 0;
  uint16_t pagina = 0;
  uint8_t  id = 0, tam = 0, cuenta = 0;
  int32_t  logMin = 0;
  uint16_t usos[16]; uint8_t nUsos = 0;
  uint16_t usoMin = 0; bool hayRango = false;
  uint8_t  tabId[MANDO_MAX_INFORMES]; uint16_t tabBit[MANDO_MAX_INFORMES]; uint8_t nTab = 0;

  size_t i = 0;
  while (i < len) {
    uint8_t pre = p[i++];
    if (pre == 0xFE) { if (i < len) i += 2 + p[i]; continue; }   // item largo
    uint8_t n = pre & 0x03; if (n == 3) n = 4;
    if (i + n > len) break;
    uint32_t v = 0;
    for (uint8_t k = 0; k < n; k++) v |= (uint32_t)p[i + k] << (8 * k);
    int32_t sv = (int32_t)v;                                       // con signo
    if (n == 1) sv = (int8_t)v; else if (n == 2) sv = (int16_t)v;
    i += n;
    uint8_t tipo = (pre >> 2) & 0x03, tag = pre >> 4;

    if (tipo == 1) {                     // global
      if      (tag == 0) pagina = v;
      else if (tag == 1) logMin = sv;
      else if (tag == 7) tam    = v;
      else if (tag == 8) id     = v;
      else if (tag == 9) cuenta = v;
    } else if (tipo == 2) {              // local
      if      (tag == 0) { if (nUsos < 16) usos[nUsos++] = v & 0xFFFF; }
      else if (tag == 1) { usoMin = v & 0xFFFF; hayRango = true; }
    } else if (tipo == 0) {              // main
      if (tag == 8) {                    // Input
        // Desplazamiento acumulado dentro del informe de este ID
        int t = -1;
        for (int k = 0; k < nTab; k++) if (tabId[k] == id) t = k;
        if (t < 0 && nTab < MANDO_MAX_INFORMES) { t = nTab++; tabId[t] = id; tabBit[t] = 0; }
        uint16_t off = (t >= 0) ? tabBit[t] : 0;
        bool constante = v & 0x01, variable = v & 0x02;
        if (pagina == 0x0C && !constante && tam > 0) {
          if (variable) {                // un bit/campo por uso
            for (uint8_t f = 0; f < cuenta; f++) {
              uint16_t u = nUsos ? usos[f < nUsos ? f : nUsos - 1]
                                 : (hayRango ? usoMin + f : 0);
              uint8_t b = (u == MANDO_USO_SUBIR) ? BOTON_SUBIR :
                          (u == MANDO_USO_BAJAR) ? BOTON_BAJAR : 0;
              if (b) anadirCampo({id, (uint16_t)(off + f * tam), tam, 1, 0, b});
            }
          } else {                       // array: cada elemento lleva un uso
            anadirCampo({id, off, tam, cuenta,
                         (int32_t)(hayRango ? usoMin : 0) - logMin, 0});
          }
        }
        if (t >= 0) tabBit[t] = off + tam * cuenta;
      }
      nUsos = 0; hayRango = false; usoMin = 0;   // los locales caducan en cada main
    }
  }
}

static uint32_t leerBitsHID(const uint8_t* d, size_t len, uint16_t bit, uint8_t tam) {
  uint32_t v = 0;
  for (uint8_t k = 0; k < tam && k < 32; k++) {
    uint16_t b = bit + k;
    if (b / 8 >= len) break;
    if ((d[b / 8] >> (b % 8)) & 1) v |= 1UL << k;
  }
  return v;
}

void MandoBLE::alRecibir(BLERemoteCharacteristic* chr, uint8_t* d, size_t len, bool) {
  uint16_t h = chr->getHandle();
  int id = -1;
  for (int k = 0; k < _nInformes; k++) if (_handles[k] == h) id = _ids[k];

#if DIAGNOSTICO_BLE >= 1 || DIAG_MANDO
  Serial.printf("[MANDO] informe h%u id %d:", h, id);
  for (size_t k = 0; k < len; k++) Serial.printf(" %02X", d[k]);
  Serial.println();
#endif

  bool subir = false, bajar = false, tocaSubir = false, tocaBajar = false;
  for (int k = 0; k < _nCampos; k++) {
    const CampoMando& c = _campos[k];
    if (c.id != id) continue;
    if (c.boton) {
      bool on = leerBitsHID(d, len, c.bit, c.tam) != 0;
      if (c.boton == BOTON_SUBIR) { tocaSubir = true; subir |= on; }
      else                        { tocaBajar = true; bajar |= on; }
    } else {
      tocaSubir = tocaBajar = true;
      for (uint8_t e = 0; e < c.cuenta; e++) {
        uint32_t val = leerBitsHID(d, len, c.bit + e * c.tam, c.tam);
        if (val == 0) continue;                    // 0 = ningun uso
        int32_t u = c.base + (int32_t)val;
        if (u == MANDO_USO_SUBIR) subir = true;
        if (u == MANDO_USO_BAJAR) bajar = true;
      }
    }
  }

  // Sin mapa interpretable: heuristica sobre informes cortos (los de teclado,
  // de 8 bytes, se ignoran). Mapas de bits conocidos: bit0/bit1 (generico) y
  // bit5 = subir / bit4 = bajar (AB Shutter3, verificado el 13/12/2026:
  // informe ID 3 de 1 byte, 0x20 boton grande, 0x10 boton pequeño).
  if (_nCampos == 0 && len >= 1 && len <= 4) {
    tocaSubir = tocaBajar = true;
    uint16_t v16 = d[0] | (len >= 2 ? d[1] << 8 : 0);
    if      (v16 == MANDO_USO_SUBIR) subir = true;
    else if (v16 == MANDO_USO_BAJAR) bajar = true;
    else { subir = d[0] & 0x21; bajar = d[0] & 0x12; }
  }

  if (tocaSubir) cambiarSubir(subir);
  if (tocaBajar) cambiarBajar(bajar);
}

// Averigua direccion y tipo: con direccion y tipo guardados no hace falta
// rastrear; si falta algo, se rastrea buscando la direccion o el nombre.
bool MandoBLE::localizar(BLEAddress& dir, uint8_t& tipo) {
  if (macMando[0] && tipoDirMando != TIPO_DIR_DESCONOCIDO) {
    dir = BLEAddress(String(macMando));
    tipo = tipoDirMando;
    return true;
  }
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  BLEScanResults* res = scan->start(MANDO_SCAN_S, false);
  bool hallado = false;
  Serial.printf("[MANDO] rastreo: %d dispositivos, buscando %s\n",
                res ? res->getCount() : -1, macMando[0] ? macMando : NOMBRE_MANDO);
  for (int i = 0; res != nullptr && i < res->getCount(); i++) {
    BLEAdvertisedDevice d = res->getDevice(i);
    Serial.printf("[MANDO]   %s  tipo %u  rssi %d  \"%s\"\n", d.getAddress().toString().c_str(),
                  d.getAddressType(), d.getRSSI(), d.getName().c_str());
    bool porMac    = macMando[0] && d.getAddress().toString().equalsIgnoreCase(macMando);
    bool porNombre = !macMando[0] && d.getName().indexOf(NOMBRE_MANDO) >= 0;
    if (porMac || porNombre) {
      dir = d.getAddress(); tipo = d.getAddressType(); hallado = true;
      break;
    }
  }
  scan->stop();
  scan->clearResults();
  if (!hallado) return false;

  // Se guarda para conectar directamente la proxima vez
  String mac = dir.toString(); mac.toLowerCase();
  mac.toCharArray(macMando, sizeof(macMando));
  tipoDirMando = tipo;
  prefs.putString("shutter", macMando);
  prefs.putUChar("shutterT", tipoDirMando);
  Serial.printf("[MANDO] %s encontrado en %s (dir. %s)\n", NOMBRE_MANDO, macMando,
                tipo ? "aleatoria" : "publica");
  return true;
}

bool MandoBLE::conectar(uint32_t timeoutMs) {
  if (conectado()) return true;
  reiniciarEstado();
  _nInformes = 0;
  _nCampos = 0;

  BLEAddress dir;
  uint8_t tipo = 0;
  if (!localizar(dir, tipo)) return false;
  if (_cli == nullptr) _cli = BLEDevice::createClient();

  // Emparejamiento clasico (legacy) Just Works con bonding: el AB Shutter3
  // es BLE 4.0. La libreria lo inicia sola al conectar.
  BLESecurity::setCapability(ESP_IO_CAP_NONE);
  BLESecurity::setAuthenticationMode(true, false, false);

  // Si el mando esta dormido, connect() agota el tiempo y se vuelve a
  // intentar mas tarde (se despierta al pulsar cualquiera de sus botones).
  Serial.printf("[MANDO] conectando a %s (tipo %u)...\n", dir.toString().c_str(), tipo);
  if (!_cli->connect(dir, tipo, timeoutMs)) { Serial.println("[MANDO] fallo en connect()"); return false; }
  // No se usa secureConnection(): en NimBLE espera SIN limite de tiempo y,
  // si el mando no completa el emparejamiento, la tarea se queda colgada para
  // siempre. Se espera el cifrado un tiempo acotado y se sigue igualmente: si
  // el mando lo exige, la suscripcion a los informes lo vuelve a pedir.
  Serial.println("[MANDO] enlace establecido, emparejando...");
  bool cifrado = false;
  for (unsigned long t0 = millis(); _cli->isConnected() && millis() - t0 < MANDO_CIFRADO_MS; ) {
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(_cli->getConnId(), &desc) == 0 && desc.sec_state.encrypted) {
      cifrado = true; break;
    }
    delay(50);
  }
  if (!_cli->isConnected()) { Serial.println("[MANDO] el mando corto la conexion"); return false; }
  Serial.printf("[MANDO] %s\n", cifrado ? "emparejado (cifrado)" : "sin cifrar, se sigue igualmente");

  BLERemoteService* svc = _cli->getService(BLEUUID(String(UUID_HID_SVC)));
  if (svc == nullptr) { Serial.println("[MANDO] sin servicio HID"); _cli->disconnect(); return false; }

  // Report Map: se reintenta, porque justo tras emparejar la lectura puede
  // volver vacia. Si aun asi falla, se usa el ultimo bueno guardado en la NVS
  // para esta misma direccion; sin el, los botones no se reconocerian.
  BLERemoteCharacteristic* mapa = svc->getCharacteristic(BLEUUID((uint16_t)0x2A4B));
  if (mapa) {
    String v;
    for (int intento = 0; intento < 3 && _nCampos == 0; intento++) {
      if (intento) delay(300);
      v = mapa->readValue();
      analizarMapa((const uint8_t*)v.c_str(), v.length());
    }
    bool yaGuardado = prefs.getString("shutterMapDe", "") == String(macMando) &&
                      prefs.getBytesLength("shutterMap") == v.length();
    if (_nCampos > 0 && v.length() <= MANDO_MAPA_MAX && !yaGuardado) {
      prefs.putBytes("shutterMap", v.c_str(), v.length());
      prefs.putString("shutterMapDe", macMando);
    } else if (_nCampos == 0 && prefs.getString("shutterMapDe", "") == String(macMando)) {
      uint8_t copia[MANDO_MAPA_MAX];
      size_t n = prefs.getBytes("shutterMap", copia, sizeof(copia));
      analizarMapa(copia, n);
      Serial.printf("[MANDO] mapa HID no legible: se usa el guardado (%d campos)\n", _nCampos);
    }
#if DIAG_MANDO
    Serial.printf("[MANDO] report map %u B:", v.length());
    for (size_t k = 0; k < v.length(); k++) Serial.printf(" %02X", (uint8_t)v[k]);
    Serial.println();
    for (int k = 0; k < _nCampos; k++)
      Serial.printf("[MANDO] campo id %u bit %u tam %u cuenta %u base %ld boton %u\n", _campos[k].id,
                    _campos[k].bit, _campos[k].tam, _campos[k].cuenta, (long)_campos[k].base, _campos[k].boton);
#endif
  }

  std::map<uint16_t, BLERemoteCharacteristic*>* cars = svc->getCharacteristicsByHandle();
  if (cars == nullptr) { _cli->disconnect(); return false; }
  for (auto& c : *cars) {
    BLERemoteCharacteristic* chr = c.second;
    if (!chr->getUUID().equals(BLEUUID(String(UUID_HID_REPORT))) || !chr->canNotify()) continue;
    if (_nInformes >= MANDO_MAX_INFORMES) break;
    // El descriptor Report Reference (0x2908) dice el ID de cada informe
    uint8_t id = 0;
    BLERemoteDescriptor* ref = chr->getDescriptor(BLEUUID((uint16_t)0x2908));
    if (ref) { String r = ref->readValue(); if (r.length() >= 1) id = (uint8_t)r[0]; }
    _handles[_nInformes] = chr->getHandle();
    _ids[_nInformes] = id;
#if DIAG_MANDO
    Serial.printf("[MANDO] informe h%u -> id %u (ref %s)\n", chr->getHandle(), id, ref ? "si" : "no");
#endif
    _nInformes++;
    chr->registerForNotify(MandoBLE::alRecibir);
  }
  if (_nInformes == 0) { Serial.println("[MANDO] sin informes notificables"); _cli->disconnect(); return false; }
  Serial.printf("[MANDO] conectado: %d informes, %d campos de volumen%s\n",
                _nInformes, _nCampos, _nCampos ? "" : " (se usa la heuristica)");
  return true;
}

// --- Tarea del mando ---------------------------------------------------
// Toda la conexion BLE del mando vive en una tarea FreeRTOS aparte: sus
// esperas (que pueden ser largas si el mando esta apagado) no tocan nunca la
// pantalla ni el muestreo. La tarea solo lo intenta en pantallas sin exigencia
// de tiempo real, y se aparta mientras la impresora usa el BLE.
volatile bool mandoPermitido = true;   // lo baja imprimir() mientras conecta la impresora
volatile bool mandoOcupado   = false;  // true mientras hay un intento en curso

void tareaMando(void*) {
  vTaskDelay(pdMS_TO_TICKS(6000));     // que la bienvenida salga sin competencia
  for (;;) {
    bool pantallaTranquila = (estadoActual == ESPERA || estadoActual == HISTORICO ||
                              estadoActual == RESULTADO);
    if (!mando.conectado() && mandoPermitido && pantallaTranquila) {
      mandoOcupado = true;
      mando.conectar(MANDO_TIMEOUT_MS);
      mandoOcupado = false;
    }
    vTaskDelay(pdMS_TO_TICKS(mando.conectado() ? 1000 : MANDO_REINTENTO_MS));
  }
}

// Para que la impresora conecte sin solaparse con un intento del mando
void apartarMando() {
  mandoPermitido = false;
  unsigned long t0 = millis();
  while (mandoOcupado && millis() - t0 < MANDO_TIMEOUT_MS + 2000) delay(10);
}
void liberarMando() { mandoPermitido = true; }

void imprimir();
void imprimirQR(const char* datos, uint8_t modulo, uint8_t nivelEC);
void imprimirGrafica();
#if DIAGNOSTICO_BLE >= 3
void pruebaImpresion();
#endif

void IRAM_ATTR detectarPulso() {
  unsigned long tiempoActual = micros();
  unsigned long delta = tiempoActual - tiempoUltimoPulso;
  if (delta < INTERVALO_MIN_US) return;   // tope absoluto: mas de 90 km/h es ruido
  // Filtro fisico: entre dos vueltas el VMP no puede acelerar tanto como para
  // acortar el intervalo por debajo del 75 % del anterior. Un pulso falso que
  // cae en mitad de una vuelta produce justo eso, y se descarta sin mover la
  // marca de tiempo, de modo que la vuelta real siguiente se mide bien.
  // Solo actua con el rodillo ya girando deprisa (intervalo < 100 ms, unos
  // 7 km/h): a velocidades bajas la aceleracion legitima si puede ser brusca.
  if (intervalo > 0 && intervalo < 100000UL && delta < (intervalo * 3UL) / 4UL) return;
  intervalo = delta;
  tiempoUltimoPulso = tiempoActual;
}

void actualizarGPS() {
  while (SerialGPS.available()) {
    if (gps.encode(SerialGPS.read())) {
      if (gps.location.isValid() && gps.location.isUpdated()) {
        gpsLat = gps.location.lat();
        gpsLon = gps.location.lng();
        gpsFix = true;
      }
      if (gps.time.isValid() && gps.time.isUpdated()) {
        gpsHora = gps.time.hour();
        gpsMin  = gps.time.minute();
        gpsSeg  = gps.time.second();
      }
      if (gps.date.isValid() && gps.date.isUpdated()) {
        gpsDia  = gps.date.day();
        gpsMes  = gps.date.month();
        gpsAnio = gps.date.year();
      }
    }
  }
  // Si hace mas de 5 s que no llega una posicion valida, se pierde el fix
  if (gps.location.age() > 5000) gpsFix = false;
}


// =====================================================================
//  RTC DS3231 (I2C 0x68, comparte bus con el OLED)
// =====================================================================
// Driver minimo: siete registros BCD para la hora y el bit OSF del registro
// de estado, que avisa de que el oscilador se paro (pila agotada o primera
// puesta en marcha) y la hora guardada no es de fiar. Guarda UTC.
#define RTC_DIR 0x68

static uint8_t bcd2dec(uint8_t b) { return (b >> 4) * 10 + (b & 0x0F); }
static uint8_t dec2bcd(uint8_t d) { return ((d / 10) << 4) | (d % 10); }

static bool rtcLeerReg(uint8_t reg, uint8_t* dest, uint8_t n) {
  Wire.beginTransmission(RTC_DIR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)RTC_DIR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dest[i] = Wire.read();
  return true;
}

bool rtcDetectar() {
  Wire.beginTransmission(RTC_DIR);
  return Wire.endTransmission() == 0;
}

// false si no responde, si el oscilador se paro o si la fecha no es plausible
bool rtcLeer(int& anio, int& mes, int& dia, int& hora, int& min, int& seg) {
  uint8_t r[7], estado;
  if (!rtcLeerReg(0x00, r, 7) || !rtcLeerReg(0x0F, &estado, 1)) return false;
  if (estado & 0x80) return false;                    // OSF: hora no fiable
  seg  = bcd2dec(r[0] & 0x7F);
  min  = bcd2dec(r[1] & 0x7F);
  hora = (r[2] & 0x40) ? (bcd2dec(r[2] & 0x1F) % 12 + ((r[2] & 0x20) ? 12 : 0))
                       : bcd2dec(r[2] & 0x3F);
  dia  = bcd2dec(r[4] & 0x3F);
  mes  = bcd2dec(r[5] & 0x1F);
  anio = 2000 + bcd2dec(r[6]) + ((r[5] & 0x80) ? 100 : 0);
  return anio >= 2024 && mes >= 1 && mes <= 12 && dia >= 1 && dia <= 31 &&
         hora < 24 && min < 60 && seg < 60;
}

bool rtcEscribir(int anio, int mes, int dia, int hora, int min, int seg) {
  Wire.beginTransmission(RTC_DIR);
  Wire.write((uint8_t)0x00);
  Wire.write(dec2bcd(seg));
  Wire.write(dec2bcd(min));
  Wire.write(dec2bcd(hora));                          // modo 24 h
  Wire.write((uint8_t)1);                             // dia de la semana: no se usa
  Wire.write(dec2bcd(dia));
  Wire.write(dec2bcd(mes));                           // sin bit de siglo: 2000-2099
  Wire.write(dec2bcd(anio - 2000));
  if (Wire.endTransmission() != 0) return false;
  uint8_t estado;                                     // limpiar OSF
  if (!rtcLeerReg(0x0F, &estado, 1)) return false;
  Wire.beginTransmission(RTC_DIR);
  Wire.write((uint8_t)0x0F);
  Wire.write((uint8_t)(estado & 0x7F));
  return Wire.endTransmission() == 0;
}

// Elige la fuente de hora y mantiene el RTC al dia. Llamar en cada loop.
void actualizarHora() {
  static unsigned long ultimaLectura = 0, ultimaSinc = 0;
  static bool sincronizado = false;
  if (millis() - ultimaLectura < 250) return;
  ultimaLectura = millis();

  // Hora GPS fresca y plausible (antes del primer satelite el modulo no da
  // hora, y las fechas de relleno tipo 1980/2080 se descartan por el anio)
  bool gpsHoraOk = gps.time.isValid() && gps.date.isValid() &&
                   gps.time.age() < 2000 && gpsAnio >= 2024;
  if (gpsHoraOk) {
    utcAnio = gpsAnio; utcMes = gpsMes; utcDia = gpsDia;
    utcHora = gpsHora; utcMin = gpsMin; utcSeg = gpsSeg;
    horaValida = true;
    fuenteHora = HORA_GPS;
    // El RTC se pone en hora con el primer GPS valido y luego una vez por hora
    if (rtcPresente && (!sincronizado || millis() - ultimaSinc > 3600000UL)) {
      if (rtcEscribir(utcAnio, utcMes, utcDia, utcHora, utcMin, utcSeg)) {
        sincronizado = true;
        ultimaSinc = millis();
        Serial.println("[RTC] puesto en hora con el GPS");
      }
    }
    return;
  }
  if (rtcPresente && rtcLeer(utcAnio, utcMes, utcDia, utcHora, utcMin, utcSeg)) {
    horaValida = true;
    fuenteHora = HORA_RTC;
    return;
  }
  horaValida = false;
  fuenteHora = HORA_NINGUNA;
}

// --- CONVERSION DE FECHA <-> DIAS DESDE EPOCA (algoritmo de H. Hinnant) ---
// Permite sumar el desfase horario gestionando automaticamente los cambios
// de dia, mes y anio.
long diasCivil(int y, int m, int d) {
  y -= m <= 2;
  long era = (y >= 0 ? y : y - 399) / 400;
  long yoe = y - era * 400;
  long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

void civilDias(long z, int &y, int &m, int &d) {
  z += 719468;
  long era = (z >= 0 ? z : z - 146096) / 146097;
  long doe = z - era * 146097;
  long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  y = (int)(yoe + era * 400);
  long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  long mp = (5 * doy + 2) / 153;
  d = (int)(doy - (153 * mp + 2) / 5 + 1);
  m = (int)(mp + (mp < 10 ? 3 : -9));
  y += (m <= 2);
}

int diaSemana(int y, int m, int d) {  // 0=Domingo ... 6=Sabado
  long z = diasCivil(y, m, d);
  int w = (int)(((z % 7) + 4) % 7);
  return w < 0 ? w + 7 : w;
}

// Horario de verano en la UE: del ultimo domingo de marzo al ultimo
// domingo de octubre (cambios a las 01:00 UTC).
bool esHorarioVerano(int y, int mes, int dia, int horaUTC) {
  if (mes < 3 || mes > 10) return false;
  if (mes > 3 && mes < 10) return true;
  int ultimoDom = 31 - diaSemana(y, mes, 31);  // ultimo domingo del mes
  if (mes == 3) {
    if (dia != ultimoDom) return dia > ultimoDom;
    return horaUTC >= 1;
  } else {  // octubre
    if (dia != ultimoDom) return dia < ultimoDom;
    return horaUTC < 1;
  }
}

// Convierte la hora UTC del sistema (GPS o RTC) a la hora oficial de España.
void calcularHoraLocal() {
  long dias = diasCivil(utcAnio, utcMes, utcDia);
  long unix = dias * 86400L + utcHora * 3600L + utcMin * 60L + utcSeg;
  int offset = esHorarioVerano(utcAnio, utcMes, utcDia, utcHora) ? 2 : 1;
  unix += offset * 3600L;

  long z = unix / 86400L;
  long resto = unix % 86400L;
  localHora = (int)(resto / 3600);
  localMin  = (int)((resto % 3600) / 60);
  localSeg  = (int)(resto % 60);
  civilDias(z, localAnio, localMes, localDia);
  localDiaSemana = (int)(((z % 7) + 4) % 7);
  if (localDiaSemana < 0) localDiaSemana += 7;
}

const char* nombreDiaSemana(int d) {
  static const char* dias[7] = {"Domingo", "Lunes", "Martes", "Miercoles",
                                "Jueves", "Viernes", "Sabado"};
  return (d >= 0 && d <= 6) ? dias[d] : "";
}

void mostrarEspera() {
  static unsigned long ultimaActualizacion = 0;
  if (millis() - ultimaActualizacion < 250) return;   // refresco cada 250 ms
  ultimaActualizacion = millis();

  u8g2.clearBuffer();
  char buf[40], lat[12], lon[12];
  int puntos = 1 + (millis() / 400) % 3;              // animacion "..."

  // --- CABECERA ---
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("TACOMETRO VMP")) / 2, 9, "TACOMETRO VMP");
  u8g2.drawFrame(0, 11, 128, 1);

  // --- FECHA y HORA (del GPS o del RTC) ---
  // "FECHA: Miercoles 23/02/26" son 25 caracteres: el maximo que entra en 5x7.
  u8g2.setFont(u8g2_font_5x7_tf);
  if (horaValida) {
    calcularHoraLocal();
    snprintf(buf, sizeof(buf), "FECHA: %s %02d/%02d/%02d",
             nombreDiaSemana(localDiaSemana), localDia, localMes, localAnio % 100);
    u8g2.drawStr(0, 21, buf);
    snprintf(buf, sizeof(buf), "HORA:  %02d:%02d:%02d", localHora, localMin, localSeg);
    u8g2.drawStr(0, 30, buf);
  } else {
    u8g2.drawStr(0, 21, "FECHA: --/--/--");
    u8g2.drawStr(0, 30, "HORA:  --:--:--");
  }

  // --- GPS ---
  if (gpsFix) {
    dtostrf(gpsLat, 0, 5, lat);
    dtostrf(gpsLon, 0, 5, lon);
    snprintf(buf, sizeof(buf), "GPS: %s , %s", lat, lon);
  } else {
    snprintf(buf, sizeof(buf), "GPS: buscando%.*s", puntos, "...");
  }
  u8g2.drawStr(0, 39, buf);

  // --- MANDO AUXILIAR ---
  if (mando.conectado()) {
    u8g2.drawStr(0, 48, "MANDO AUX: conectado");
  } else {
    snprintf(buf, sizeof(buf), "MANDO AUX: conectando%.*s", puntos, "...");
    u8g2.drawStr(0, 48, buf);
  }

  // --- BOTONERA: abajo del todo, cada boton pegado a su borde ---
  u8g2.drawFrame(0, 54, 128, 1);
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(0, 63, "VERDE=PRUEBA");
  u8g2.drawStr(128 - u8g2.getStrWidth("AZUL=HIST"), 63, "AZUL=HIST");

  u8g2.sendBuffer();
}

// =====================================================================
//  ARBOL DE MENUS
// =====================================================================
//  ESPERA --azul--> MENU --> DATOS | HISTORICO | PERIFERICOS
//
//  Con solo dos botones y el rojo reservado para volver al principio, el
//  azul tiene que hacer doble papel: pulsacion corta mueve el cursor y
//  pulsacion larga entra o actua. La larga se emite sin esperar a soltar,
//  para que la respuesta sea inmediata.
#define PULSACION_LARGA_MS 700
#define PULSA_NADA  0
#define PULSA_CORTA 1
#define PULSA_LARGA 2

int leerAzul() {
  static bool estaba = false, largaEmitida = false;
  static unsigned long t0 = 0;
  bool ahora = (azulActivo());

  if (ahora && !estaba) { estaba = true; largaEmitida = false; t0 = millis(); }
  else if (ahora && !largaEmitida && millis() - t0 >= PULSACION_LARGA_MS) {
    largaEmitida = true;
    return PULSA_LARGA;
  }
  else if (!ahora && estaba) {
    estaba = false;
    if (!largaEmitida) return PULSA_CORTA;
  }
  return PULSA_NADA;
}

bool rojoPulsado() {
  static bool estaba = false;
  bool ahora = (rojoActivo());
  if (ahora && !estaba) { estaba = true; return true; }
  if (!ahora) estaba = false;
  return false;
}

// Evita que el boton que acaba de cerrar una pantalla dispare la siguiente
void esperarSoltar(byte pin) {
  // Espera tambien a que se suelte el boton equivalente del mando
  if (pin == pinEmpezar) { while (rojoActivo()) delay(10); }
  else                   { while (azulActivo()) delay(10); }
  delay(40);
}

// --- Estado de navegacion ---
int menuCursor  = 0;      // 0=Datos 1=Historico 2=Perifericos
int datosCursor = 0;      // 0=Agente 1=Nota
int histCursor  = 0;
int histDetalle = -1;     // -1 = lista; si no, indice de la prueba abierta

// Campo de texto en edicion (apunta a nombreAgente o a notaPrueba)
char*       editCampo  = nullptr;
size_t      editMax    = 0;
const char* editTitulo = "";

void volverAEspera() {
  guardarOpciones();
  digitalWrite(pinLedRojo, 0);
  digitalWrite(pinLedAzul, 0);
  editCampo = nullptr;
  histDetalle = -1;
  teclado.desconectar();
  estadoActual = ESPERA;
  esperarSoltar(pinEmpezar);
}

// ---------------------------------------------------------------- MENU
void mostrarMenu() {
  static unsigned long ult = 0;
  if (millis() - ult < 200) return;
  ult = millis();

  static const char* ENTRADAS[3] = {"Datos", "Historico", "Perifericos"};

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("MENU")) / 2, 9, "MENU");
  u8g2.drawFrame(0, 11, 128, 1);

  u8g2.setFont(u8g2_font_6x10_tf);
  for (int i = 0; i < 3; i++) {
    int y = 24 + i * 11;
    if (i == menuCursor) {
      u8g2.drawBox(0, y - 8, 128, 10);
      u8g2.setDrawColor(0);
    }
    u8g2.drawStr(6, y, ENTRADAS[i]);
    u8g2.setDrawColor(1);
  }

  u8g2.setFont(u8g2_font_4x6_tf);
  const char* pie = "AZUL CORTO=MOVER LARGO=ENTRAR";
  u8g2.drawStr((128 - u8g2.getStrWidth(pie)) / 2, 63, pie);
  u8g2.sendBuffer();
}

// --------------------------------------------------------- EDICION TEXTO
void mostrarEdicionTexto() {
  static unsigned long ult = 0;
  if (millis() - ult < 200) return;
  ult = millis();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth(editTitulo)) / 2, 9, editTitulo);
  u8g2.drawFrame(0, 11, 128, 1);

  u8g2.setFont(u8g2_font_5x7_tf);
  if (!teclado.conectado()) {
    u8g2.drawStr(0, 26, "Teclado M7 sin conectar.");
    u8g2.drawStr(0, 36, "Pulsa una tecla del M7 y");
    u8g2.drawStr(0, 46, "luego AZUL para enlazar.");
  } else {
    char linea[40];
    snprintf(linea, sizeof(linea), "%s%s", editCampo,
             ((millis() / 400) % 2) ? "_" : "");
    u8g2.drawStr(2, 30, linea);
    u8g2.drawFrame(0, 33, 128, 1);
    u8g2.drawStr(0, 45, "Escribe en el teclado");
  }

  u8g2.setFont(u8g2_font_4x6_tf);
  const char* pie = "INTRO=OK  ESC=CANCELAR  ROJO=SALIR";
  u8g2.drawStr((128 - u8g2.getStrWidth(pie)) / 2, 63, pie);
  u8g2.sendBuffer();
}

void procesarTeclado() {
  int c;
  while ((c = teclado.leer()) != TEC_NADA) {
    if (editCampo == nullptr) return;
    size_t n = strlen(editCampo);
    if (c == TEC_ACEPTAR || c == TEC_CANCELAR) {
      if (c == TEC_CANCELAR) {
        // Esc restaura lo ultimo guardado
        String previo = prefs.getString(editCampo == nombreAgente ? "agente" : "nota", "");
        previo.toCharArray(editCampo, editMax + 1);
      }
      editCampo = nullptr;
      teclado.desconectar();
    } else if (c == TEC_BORRAR) {
      if (n > 0) editCampo[n - 1] = '\0';
    } else if (n < editMax) {
      editCampo[n]     = (char)c;
      editCampo[n + 1] = '\0';
    }
  }
}

void iniciarEdicion(char* campo, size_t maxLen, const char* titulo) {
  editCampo  = campo;
  editMax    = maxLen;
  editTitulo = titulo;
  mostrarEdicionTexto();
  teclado.conectar();     // el enlace solo vive mientras se edita
}

// --------------------------------------------------------------- DATOS
void mostrarDatos() {
  if (editCampo) { mostrarEdicionTexto(); return; }

  static unsigned long ult = 0;
  if (millis() - ult < 250) return;
  ult = millis();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("DATOS")) / 2, 9, "DATOS");
  u8g2.drawFrame(0, 11, 128, 1);

  u8g2.setFont(u8g2_font_5x7_tf);
  u8g2.drawStr(0, 24, datosCursor == 0 ? ">" : " ");
  u8g2.drawStr(8, 24, "Agente:");
  u8g2.drawStr(8, 33, nombreAgente[0] ? nombreAgente : "(vacio)");

  u8g2.drawStr(0, 47, datosCursor == 1 ? ">" : " ");
  u8g2.drawStr(8, 47, "Nota:");
  u8g2.drawStr(8, 56, notaPrueba[0] ? notaPrueba : "(vacio)");

  u8g2.setFont(u8g2_font_4x6_tf);
  const char* pie = "LARGO=EDITAR  ROJO=SALIR";
  u8g2.drawStr((128 - u8g2.getStrWidth(pie)) / 2, 63, pie);
  u8g2.sendBuffer();
}

// ----------------------------------------------------------- HISTORICO
#define MAX_LISTA   40
#define LISTA_FILAS 4
char listaPruebas[MAX_LISTA][22];
int  nPruebas = 0;

void cargarListaPruebas() {
  nPruebas = 0;
  histCursor = 0;
  if (!fsListo) return;
  File dir = LittleFS.open("/");
  if (!dir) return;
  File f = dir.openNextFile();
  while (f && nPruebas < MAX_LISTA) {
    if (!f.isDirectory()) {
      const char* n = f.name();
      if (*n == '/') n++;                       // el core puede devolver la ruta
      strncpy(listaPruebas[nPruebas], n, sizeof(listaPruebas[0]) - 1);
      listaPruebas[nPruebas][sizeof(listaPruebas[0]) - 1] = '\0';
      nPruebas++;
    }
    f = dir.openNextFile();
  }
}

// Lee del CSV solo las lineas de cabecera que interesan para el detalle
void mostrarDetallePrueba() {
  static unsigned long ult = 0;
  if (millis() - ult < 400) return;
  ult = millis();

  char ruta[32];
  snprintf(ruta, sizeof(ruta), "/%s", listaPruebas[histDetalle]);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(0, 7, listaPruebas[histDetalle]);
  u8g2.drawFrame(0, 9, 128, 1);

  File f = LittleFS.open(ruta, FILE_READ);
  if (!f) {
    u8g2.setFont(u8g2_font_5x7_tf);
    u8g2.drawStr(0, 30, "No se puede abrir");
  } else {
    u8g2.setFont(u8g2_font_5x7_tf);
    int y = 20;
    while (f.available() && y < 56) {
      String l = f.readStringUntil('\n');
      l.trim();
      int coma = l.indexOf(',');
      if (coma < 0) continue;
      String clave = l.substring(0, coma), valor = l.substring(coma + 1);
      char buf[34];
      if      (clave == "agente")        snprintf(buf, sizeof(buf), "Agente: %s", valor.c_str());
      else if (clave == "hora")          snprintf(buf, sizeof(buf), "Hora:   %s", valor.c_str());
      else if (clave == "vmax_pico_kmh") snprintf(buf, sizeof(buf), "V.pico: %s km/h", valor.c_str());
      else if (clave == "vmax_5s_kmh")   snprintf(buf, sizeof(buf), "V.5s:   %s km/h", valor.c_str());
      else if (clave == "t_s")           break;      // empieza la curva
      else continue;
      u8g2.drawStr(0, y, buf);
      y += 9;
    }
    f.close();
  }

  u8g2.drawFrame(0, 55, 128, 1);
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(0, 63, "ROJO=VOLVER");
  const char* pie = "AZUL=IMPRIMIR";
  u8g2.drawStr(128 - u8g2.getStrWidth(pie), 63, pie);
  u8g2.sendBuffer();
}

// --- IMPRIMIR UNA PRUEBA GUARDADA ---
// imprimir() trabaja sobre las variables globales de la ultima prueba. Para
// reimprimir una guardada se vuelcan sus datos en esas mismas variables, se
// imprime con el codigo de siempre y despues se restaura lo que habia. Asi el
// ticket de una prueba antigua sale identico al que se imprimio en su dia.
bool imprimiendoGuardada = false;

struct CopiaPrueba {
  float  pico, sost, hist[MAX_PUNTOS], dt;
  int    n;
  char   agente[MAX_AGENTE + 1], nota[MAX_NOTA + 1];
  double lat, lon;
  bool   fix;
  int    dia, mes, anio, hora, min, seg, dsem;
};
static CopiaPrueba copiaPrueba;   // estatica: ~330 B que no conviene en la pila
// Sin el struct en la firma: el preprocesador de Arduino inyecta los prototipos
// antes de que este definido y no compilaria.

void guardarEstadoPrueba() {
  CopiaPrueba& c = copiaPrueba;
  c.pico = velMaxPico; c.sost = velMaxMantenida; c.n = nPuntos; c.dt = histDt;
  memcpy(c.hist, histVel, sizeof(histVel));
  strncpy(c.agente, nombreAgente, sizeof(c.agente));
  strncpy(c.nota, notaPrueba, sizeof(c.nota));
  c.lat = gpsLat; c.lon = gpsLon; c.fix = gpsFix;
  c.dia = localDia; c.mes = localMes; c.anio = localAnio;
  c.hora = localHora; c.min = localMin; c.seg = localSeg; c.dsem = localDiaSemana;
}

void restaurarEstadoPrueba() {
  const CopiaPrueba& c = copiaPrueba;
  velMaxPico = c.pico; velMaxMantenida = c.sost; nPuntos = c.n; histDt = c.dt;
  memcpy(histVel, c.hist, sizeof(histVel));
  strncpy(nombreAgente, c.agente, sizeof(nombreAgente));
  strncpy(notaPrueba, c.nota, sizeof(notaPrueba));
  gpsLat = c.lat; gpsLon = c.lon; gpsFix = c.fix;
  localDia = c.dia; localMes = c.mes; localAnio = c.anio;
  localHora = c.hora; localMin = c.min; localSeg = c.seg; localDiaSemana = c.dsem;
}

// Vuelca el CSV en las variables globales. Devuelve false si no se pudo leer.
bool cargarPruebaGuardada(const char* nombre) {
  char ruta[32];
  snprintf(ruta, sizeof(ruta), "/%s", nombre);
  File f = LittleFS.open(ruta, FILE_READ);
  if (!f) return false;

  nPuntos = 0; velMaxPico = 0; velMaxMantenida = 0;
  gpsFix = false; nombreAgente[0] = '\0'; notaPrueba[0] = '\0';
  localDia = localMes = localAnio = localHora = localMin = localSeg = 0;
  localDiaSemana = -1;                     // sin fecha, sin nombre de dia
  histDt = VENTANA_MS / 1000.0f;
  bool enCurva = false;
  float t0Curva = 0;

  while (f.available()) {
    String l = f.readStringUntil('\n');
    l.trim();
    int c = l.indexOf(',');
    if (c < 0) continue;
    String k = l.substring(0, c), v = l.substring(c + 1);
    if (enCurva) {
      if (nPuntos < MAX_PUNTOS) {
        float t = k.toFloat();
        if (nPuntos == 0) t0Curva = t;
        if (nPuntos == 1 && t > t0Curva) histDt = t - t0Curva;   // paso real del archivo
        histVel[nPuntos++] = v.toFloat();
      }
      continue;
    }
    if      (k == "t_s")           enCurva = true;
    else if (k == "agente")        v.toCharArray(nombreAgente, sizeof(nombreAgente));
    else if (k == "nota")          v.toCharArray(notaPrueba, sizeof(notaPrueba));
    else if (k == "vmax_pico_kmh") velMaxPico = v.toFloat();
    else if (k == "vmax_5s_kmh")   velMaxMantenida = v.toFloat();
    else if (k == "lat" && v.length()) { gpsLat = v.toDouble(); gpsFix = true; }
    else if (k == "lon" && v.length()) gpsLon = v.toDouble();
    else if (k == "fecha" && v.length() >= 10) {
      localDia  = v.substring(0, 2).toInt();
      localMes  = v.substring(3, 5).toInt();
      localAnio = v.substring(6, 10).toInt();
      localDiaSemana = diaSemana(localAnio, localMes, localDia);
    }
    else if (k == "hora" && v.length() >= 8) {
      localHora = v.substring(0, 2).toInt();
      localMin  = v.substring(3, 5).toInt();
      localSeg  = v.substring(6, 8).toInt();
    }
  }
  f.close();
  return true;
}

void imprimirPruebaGuardada(const char* nombre) {
  guardarEstadoPrueba();
  if (cargarPruebaGuardada(nombre)) {
    imprimiendoGuardada = true;
    imprimir();
    imprimiendoGuardada = false;
  } else {
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr((128 - u8g2.getStrWidth("No se puede leer")) / 2, 35, "No se puede leer");
    u8g2.sendBuffer();
    delay(1200);
  }
  restaurarEstadoPrueba();
}

void mostrarHistorico() {
  if (histDetalle >= 0) { mostrarDetallePrueba(); return; }

  static unsigned long ult = 0;
  if (millis() - ult < 250) return;
  ult = millis();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  char titulo[24];
  snprintf(titulo, sizeof(titulo), "HISTORICO (%d)", nPruebas);
  u8g2.drawStr((128 - u8g2.getStrWidth(titulo)) / 2, 9, titulo);
  u8g2.drawFrame(0, 11, 128, 1);

  u8g2.setFont(u8g2_font_5x7_tf);
  if (nPruebas == 0) {
    u8g2.drawStr(0, 30, "No hay pruebas guardadas");
  } else {
    // Ventana deslizante centrada en el cursor
    int primera = histCursor - LISTA_FILAS / 2;
    if (primera < 0) primera = 0;
    if (primera > nPruebas - LISTA_FILAS) primera = nPruebas - LISTA_FILAS;
    if (primera < 0) primera = 0;

    for (int i = 0; i < LISTA_FILAS && primera + i < nPruebas; i++) {
      int idx = primera + i;
      int y = 21 + i * 9;
      if (idx == histCursor) {
        u8g2.drawBox(0, y - 7, 128, 9);
        u8g2.setDrawColor(0);
      }
      u8g2.drawStr(2, y, listaPruebas[idx]);
      u8g2.setDrawColor(1);
    }
  }

  // Botonera: rojo a la izquierda; el azul lleva un rotulo encima y sus dos
  // pulsaciones debajo, a la derecha.
  u8g2.drawFrame(0, 52, 128, 1);
  u8g2.setFont(u8g2_font_4x6_tf);
  // Tres columnas de 4x6: ROJO 0-40 px, CORTO 44-88, LARGO 92-128, con el
  // rotulo AZUL centrado sobre cada una de sus dos pulsaciones.
  u8g2.drawStr(44, 58, "AZUL");                     // sobre CORTO
  u8g2.drawStr(92, 58, "AZUL");                     // sobre LARGO
  u8g2.drawStr(0,  64, "ROJO=SALIR");
  u8g2.drawStr(44, 64, "CORTO=BAJAR");
  u8g2.drawStr(92, 64, "LARGO=VER");
  u8g2.sendBuffer();
}

// --------------------------------------------------------- PERIFERICOS
void mostrarPerifericos() {
  static unsigned long ult = 0;
  if (millis() - ult < 250) return;
  ult = millis();

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("PERIFERICOS")) / 2, 9, "PERIFERICOS");
  u8g2.drawFrame(0, 11, 128, 1);

  u8g2.setFont(u8g2_font_5x7_tf);
  u8g2.drawStr(0, 26, "Tipo de impresora:");
  for (uint8_t i = 0; i <= 1; i++) {
    TipoImpresora t = (TipoImpresora)i;
    int y = 38 + i * 10;
    bool sel = (t == tipoImpresora);
    u8g2.drawStr(4, y, sel ? ">" : " ");
    u8g2.drawStr(12, y, nombreTipoImpresora(t));
  }

  u8g2.setFont(u8g2_font_4x6_tf);
  const char* pie = "AZUL=CAMBIAR  ROJO=SALIR";
  u8g2.drawStr((128 - u8g2.getStrWidth(pie)) / 2, 63, pie);
  u8g2.sendBuffer();
}

// =====================================================================
//  PROTOCOLO POR USB (para la webapp de Chrome via Web Serial)
// =====================================================================
// Ordenes en texto plano, una por linea, para poder probarlas a mano desde el
// Monitor Serie. Respuestas en JSON de una sola linea, para que el navegador
// haga JSON.parse() directamente.
//
// Toda respuesta empieza por '{'. Los mensajes de depuracion del programa
// ([FS], [BLE]...) salen por el mismo puerto, asi que la webapp debe ignorar
// cualquier linea que no parsee como JSON. Es mas robusto que silenciarlos.
//
//   PING              comprobacion de vida
//   INFO              identidad, version y estado
//   LIST              pruebas guardadas, con tamano
//   GET <nombre>      contenido del CSV, en base64
//   DEL <nombre>      borra una prueba
//   CFG               agente, nota y tipo de impresora
//   SETID <texto>     cambia el identificador del aparato
//   SETAG <texto>     cambia el agente
//   SETNOTA <texto>   cambia la nota
//   SETIMP <tipo>     cambia la impresora: "cable" o "bluetooth"
//   SCANMANDO         rastrea 5 s y lista los dispositivos BLE al alcance;
//                     "hid" marca los que son botones/teclados (HID)
//   SETMANDO <mac> [tipo]  cambia la direccion BLE del mando auxiliar; tipo
//                     0 publica, 1 aleatoria ("auto" o vacio: buscarlo por
//                     nombre, "AB Shutter3")
//   I2C               rastrea el bus I2C y lista las direcciones que responden
#define MAX_CMD 96

static const char B64[] =
  "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

void jsonCadena(const char* s) {
  Serial.write('"');
  for (; *s; s++) {
    if (*s == '"' || *s == '\\') { Serial.write('\\'); Serial.write(*s); }
    else if ((uint8_t)*s < 0x20)  Serial.printf("\\u%04X", (unsigned)*s);
    else Serial.write(*s);
  }
  Serial.write('"');
}

void respError(const char* cmd, const char* msg) {
  Serial.print("{\"ok\":false,\"cmd\":"); jsonCadena(cmd);
  Serial.print(",\"error\":");            jsonCadena(msg);
  Serial.println("}");
}

// Los campos de texto se normalizan a mayusculas y sin '*' para no romper la
// codificacion compacta del QR, que usa el juego alfanumerico y ese separador.
void copiarCampo(char* dest, size_t maxLen, const char* src) {
  size_t n = 0;
  while (*src && n < maxLen) {
    char c = *src++;
    if ((uint8_t)c < 0x20 || c == '*') continue;
    dest[n++] = toupper((unsigned char)c);
  }
  dest[n] = '\0';
}

bool macValida(const char* m) {
  if (strlen(m) != 17) return false;
  for (int i = 0; i < 17; i++) {
    if (i % 3 == 2) { if (m[i] != ':') return false; }
    else if (!isxdigit((unsigned char)m[i])) return false;
  }
  return true;
}

void macBase(char* dest, size_t tam) {
  uint8_t m[6];
  if (esp_read_mac(m, ESP_MAC_BASE) == ESP_OK)
    snprintf(dest, tam, "%02X:%02X:%02X:%02X:%02X:%02X",
             m[0], m[1], m[2], m[3], m[4], m[5]);
  else
    snprintf(dest, tam, "");
}

// Sin identificador guardado se genera uno a partir de la MAC, que es unica
// por chip. Asi ningun aparato sale de fabrica sin identidad.
void asegurarIdDispositivo() {
  prefs.getString("id", "").toCharArray(idDispositivo, sizeof(idDispositivo));
  if (idDispositivo[0] == '\0') {
    uint8_t m[6];
    if (esp_read_mac(m, ESP_MAC_BASE) == ESP_OK)
      snprintf(idDispositivo, sizeof(idDispositivo), "TACO-%02X%02X%02X",
               m[3], m[4], m[5]);
    else
      strncpy(idDispositivo, "TACO-SINMAC", MAX_ID_DISP);
    prefs.putString("id", idDispositivo);
  }
}

int contarPruebas() {
  if (!fsListo) return 0;
  int n = 0;
  File dir = LittleFS.open("/");
  if (!dir) return 0;
  File f = dir.openNextFile();
  while (f) { if (!f.isDirectory()) n++; f = dir.openNextFile(); }
  return n;
}

// Base64 al vuelo: se emite segun se lee, sin reservar buffer para el archivo.
void enviarBase64(File& f) {
  uint8_t in[3];
  while (true) {
    int n = f.read(in, 3);
    if (n <= 0) break;
    Serial.write(B64[in[0] >> 2]);
    Serial.write(B64[((in[0] & 0x03) << 4) | (n > 1 ? (in[1] >> 4) : 0)]);
    Serial.write(n > 1 ? B64[((in[1] & 0x0F) << 2) | (n > 2 ? (in[2] >> 6) : 0)] : '=');
    Serial.write(n > 2 ? B64[in[2] & 0x3F] : '=');
    if (n < 3) break;
  }
}

void cmdInfo() {
  char mac[18];
  macBase(mac, sizeof(mac));

  Serial.print("{\"ok\":true,\"cmd\":\"INFO\"");
  Serial.printf(",\"proto\":%d", PROTO_VERSION);
  Serial.print(",\"fw\":");    jsonCadena(FW_VERSION);
  Serial.print(",\"build\":"); jsonCadena(__DATE__ " " __TIME__);
  Serial.print(",\"id\":");    jsonCadena(idDispositivo);
  Serial.print(",\"mac\":");   jsonCadena(mac);
  Serial.print(",\"chip\":");  jsonCadena(ESP.getChipModel());
  Serial.printf(",\"rev\":%d", (int)ESP.getChipRevision());
  Serial.printf(",\"cpuMHz\":%u", (unsigned)ESP.getCpuFreqMHz());
  Serial.printf(",\"flash\":%u", (unsigned)ESP.getFlashChipSize());
  Serial.printf(",\"heap\":%u", (unsigned)ESP.getFreeHeap());
  Serial.printf(",\"fsTotal\":%u", fsListo ? (unsigned)LittleFS.totalBytes() : 0);
  Serial.printf(",\"fsUsado\":%u", fsListo ? (unsigned)LittleFS.usedBytes() : 0);
  Serial.printf(",\"pruebas\":%d", contarPruebas());
  Serial.printf(",\"estado\":%d", (int)estadoActual);
  Serial.printf(",\"rtc\":%s", rtcPresente ? "true" : "false");
  Serial.print(",\"reloj\":");
  jsonCadena(fuenteHora == HORA_GPS ? "gps" : fuenteHora == HORA_RTC ? "rtc" : "ninguno");
  Serial.println("}");
}

void cmdList() {
  Serial.print("{\"ok\":true,\"cmd\":\"LIST\",\"pruebas\":[");
  if (fsListo) {
    File dir = LittleFS.open("/");
    if (dir) {
      File f = dir.openNextFile();
      bool primero = true;
      while (f) {
        if (!f.isDirectory()) {
          const char* n = f.name();
          if (*n == '/') n++;
          if (!primero) Serial.print(',');
          primero = false;
          Serial.print("{\"n\":"); jsonCadena(n);
          Serial.printf(",\"b\":%u}", (unsigned)f.size());
        }
        f = dir.openNextFile();
      }
    }
  }
  Serial.println("]}");
}

void cmdGet(const char* nombre) {
  if (!fsListo)    { respError("GET", "sin sistema de ficheros"); return; }
  if (!*nombre)    { respError("GET", "falta el nombre");         return; }
  char ruta[48];
  snprintf(ruta, sizeof(ruta), "/%s", nombre);
  File f = LittleFS.open(ruta, FILE_READ);
  if (!f)          { respError("GET", "no existe");               return; }

  Serial.print("{\"ok\":true,\"cmd\":\"GET\",\"n\":"); jsonCadena(nombre);
  Serial.printf(",\"b\":%u,\"b64\":\"", (unsigned)f.size());
  enviarBase64(f);
  f.close();
  Serial.println("\"}");
}

void cmdDel(const char* nombre) {
  if (!fsListo) { respError("DEL", "sin sistema de ficheros"); return; }
  if (!*nombre) { respError("DEL", "falta el nombre");         return; }
  char ruta[48];
  snprintf(ruta, sizeof(ruta), "/%s", nombre);
  if (!LittleFS.exists(ruta)) { respError("DEL", "no existe"); return; }
  if (!LittleFS.remove(ruta)) { respError("DEL", "no se pudo borrar"); return; }
  Serial.print("{\"ok\":true,\"cmd\":\"DEL\",\"n\":"); jsonCadena(nombre);
  Serial.println("}");
}

// Rastreo de dispositivos BLE para elegir el mando desde la consola web.
// Bloquea el loop unos MANDO_SCAN_WEB_S segundos: solo se usa desde la web.
#define MANDO_SCAN_WEB_S 5
#define MANDO_SCAN_MAX   24
void cmdScanMando() {
  apartarMando();                          // que la tarea del mando no rastree a la vez
  BLEScan* scan = BLEDevice::getScan();
  scan->setActiveScan(true);
  BLEScanResults* res = scan->start(MANDO_SCAN_WEB_S, false);
  Serial.print("{\"ok\":true,\"cmd\":\"SCANMANDO\",\"actual\":"); jsonCadena(macMando);
  Serial.printf(",\"conectado\":%s,\"disp\":[", mando.conectado() ? "true" : "false");
  int n = 0;
  for (int i = 0; res != nullptr && i < res->getCount() && n < MANDO_SCAN_MAX; i++) {
    BLEAdvertisedDevice d = res->getDevice(i);
    uint16_t ap = d.haveAppearance() ? d.getAppearance() : 0;
    // HID: apariencia de la categoria 0x03C0-0x03CF o servicio 0x1812 anunciado
    bool hid = (ap >= 0x03C0 && ap <= 0x03CF) ||
               d.isAdvertisingService(BLEUUID((uint16_t)0x1812));
    String mac = d.getAddress().toString(); mac.toLowerCase();
    Serial.print(n ? ",{\"mac\":" : "{\"mac\":"); jsonCadena(mac.c_str());
    Serial.print(",\"nombre\":"); jsonCadena(d.haveName() ? d.getName().c_str() : "");
    Serial.printf(",\"tipo\":%u,\"rssi\":%d,\"hid\":%s}", d.getAddressType(), d.getRSSI(),
                  hid ? "true" : "false");
    n++;
  }
  Serial.println("]}");
  scan->stop();
  scan->clearResults();
  liberarMando();
}

void cmdCfg() {
  Serial.print("{\"ok\":true,\"cmd\":\"CFG\",\"id\":"); jsonCadena(idDispositivo);
  Serial.print(",\"agente\":"); jsonCadena(nombreAgente);
  Serial.print(",\"nota\":");   jsonCadena(notaPrueba);
  Serial.print(",\"impresora\":");
  jsonCadena(tipoImpresora == IMP_CABLE ? "cable" : "bluetooth");
  Serial.print(",\"mando\":"); jsonCadena(macMando);
  Serial.printf(",\"mandoConectado\":%s", mando.conectado() ? "true" : "false");
  Serial.println("}");
}

void ejecutarComando(char* linea) {
  // Separa la orden de su argumento
  char* arg = strchr(linea, ' ');
  if (arg) { *arg = '\0'; arg++; while (*arg == ' ') arg++; }
  else     { arg = linea + strlen(linea); }
  for (char* p = linea; *p; p++) *p = toupper((unsigned char)*p);

  if      (!strcmp(linea, "PING")) Serial.println("{\"ok\":true,\"cmd\":\"PING\"}");
  else if (!strcmp(linea, "INFO")) cmdInfo();
  else if (!strcmp(linea, "LIST")) cmdList();
  else if (!strcmp(linea, "GET"))  cmdGet(arg);
  else if (!strcmp(linea, "DEL"))  cmdDel(arg);
  else if (!strcmp(linea, "CFG"))  cmdCfg();
  else if (!strcmp(linea, "SETID")) {
    copiarCampo(idDispositivo, MAX_ID_DISP, arg);
    prefs.putString("id", idDispositivo);
    cmdCfg();
  }
  else if (!strcmp(linea, "SETAG")) {
    copiarCampo(nombreAgente, MAX_AGENTE, arg);
    prefs.putString("agente", nombreAgente);
    cmdCfg();
  }
  else if (!strcmp(linea, "SETNOTA")) {
    copiarCampo(notaPrueba, MAX_NOTA, arg);
    prefs.putString("nota", notaPrueba);
    cmdCfg();
  }
  else if (!strcmp(linea, "I2C")) {
    // Diagnostico de cableado: el OLED debe salir en 0x3C y el DS3231 en 0x68
    Serial.print("{\"ok\":true,\"cmd\":\"I2C\",\"dirs\":[");
    bool primero = true;
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) {
        Serial.printf("%s\"0x%02X\"", primero ? "" : ",", a);
        primero = false;
      }
    }
    Serial.println("]}");
  }
  else if (!strcmp(linea, "SCANMANDO")) cmdScanMando();
  else if (!strcmp(linea, "SETMANDO")) {
    // Formato xx:xx:xx:xx:xx:xx; se guarda en minusculas. "auto" o vacio
    // borra la direccion y el mando se vuelve a buscar por nombre.
    for (char* q = arg; *q; q++) *q = tolower((unsigned char)*q);
    if (!strcmp(arg, "auto")) *arg = '\0';
    // Tipo de direccion opcional tras la MAC (lo da SCANMANDO): asi se conecta
    // directamente sin tener que rastrear
    uint8_t tipoNuevo = TIPO_DIR_DESCONOCIDO;
    char* sep = strchr(arg, ' ');
    if (sep) {
      *sep = '\0';
      int t = atoi(sep + 1);
      if (t == 0 || t == 1) tipoNuevo = (uint8_t)t;
    }
    if (*arg && !macValida(arg)) { respError("SETMANDO", "formato: xx:xx:xx:xx:xx:xx [0|1] o auto"); return; }
    bool cambia = strcmp(arg, macMando) != 0;
    strncpy(macMando, arg, sizeof(macMando) - 1);
    macMando[sizeof(macMando) - 1] = 0;
    tipoDirMando = *arg ? tipoNuevo : TIPO_DIR_DESCONOCIDO;  // desconocido: se averigua rastreando
    prefs.putString("shutter", macMando);
    prefs.putUChar("shutterT", tipoDirMando);
    if (cambia) mando.desconectar();     // la tarea reconectara con la nueva
    cmdCfg();
  }
  else if (!strcmp(linea, "SETIMP")) {
    for (char* q = arg; *q; q++) *q = tolower((unsigned char)*q);
    if      (!strcmp(arg, "cable"))     tipoImpresora = IMP_CABLE;
    else if (!strcmp(arg, "bluetooth")) tipoImpresora = IMP_BLUETOOTH;
    else { respError("SETIMP", "usa 'cable' o 'bluetooth'"); return; }
    aplicarTipoImpresora();
    prefs.putUChar("impresora", (uint8_t)tipoImpresora);
    cmdCfg();
  }
  else respError(linea, "orden desconocida");
}

// No bloquea: se llama en cada vuelta del loop y consume lo que haya llegado.
void atenderPuertoSerie() {
  static char linea[MAX_CMD + 1];
  static uint8_t n = 0;
  // Vale cualquier fin de linea: \n, \r o \r\n. Al terminar una orden el
  // contador se pone a cero, asi que el segundo caracter del par no repite.
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) { linea[n] = '\0'; ejecutarComando(linea); n = 0; }
      continue;
    }
    if (n < MAX_CMD) linea[n++] = c;
  }
}

// --- GENERADOR TEMPORAL DE PRUEBAS DE EJEMPLO (quitar cuando sobre) ---
// Se dejo a 0 tras generar los ejemplos. Ponerlo a 1 vuelve a crearlos, pero
// respeta los que ya existan: no machaca ninguna prueba real.
#define GENERAR_PRUEBAS_DEMO 0
#if GENERAR_PRUEBAS_DEMO
void crearPruebaDemo(const char* nombre, const char* agente, const char* nota,
                     const char* fecha, const char* hora, float pico, float sost) {
  char ruta[40], num[12];
  snprintf(ruta, sizeof(ruta), "/%s", nombre);
  if (LittleFS.exists(ruta)) { Serial.printf("[FS] %s ya existia\n", ruta); return; }

  File f = LittleFS.open(ruta, FILE_WRITE);
  if (!f) { Serial.printf("[FS] no se pudo crear %s\n", ruta); return; }

  f.printf("agente,%s\n", agente);
  f.printf("nota,%s\n", nota);
  f.printf("fecha,%s\n", fecha);
  f.printf("hora,%s\n", hora);
  f.println("lat,41.64880");
  f.println("lon,-0.88910");
  f.printf("duracion_s,%d\n", tiempoPrueba);
  dtostrf(pico, 0, 1, num); f.printf("vmax_pico_kmh,%s\n", num);
  dtostrf(sost, 0, 1, num); f.printf("vmax_5s_kmh,%s\n", num);
  f.println("t_s,vel_kmh");
  for (int i = 0; i < MAX_PUNTOS; i++) {
    float t = (float)i / (float)(MAX_PUNTOS - 1);
    dtostrf(pico * (1.0 - exp(-4.0 * t)), 0, 1, num);
    int centesimas = i * VENTANA_MS / 10;   // 250 ms -> 25 centesimas por punto
    f.printf("%d.%02d,%s\n", centesimas / 100, centesimas % 100, num);
  }
  f.close();
  Serial.printf("[FS] creada %s\n", ruta);
}

void generarPruebasDemo() {
  crearPruebaDemo("20260223-111023.csv", "MANOLITO 23453", "RODILLO SECO",
                  "23/02/2026", "11:10:23", 27.4, 24.8);
  crearPruebaDemo("20260223-113512.csv", "MANOLITO 23453", "SEGUNDA VUELTA",
                  "23/02/2026", "11:35:12", 31.2, 29.0);
  crearPruebaDemo("20260224-092740.csv", "LAURA 10233", "",
                  "24/02/2026", "09:27:40", 22.9, 21.5);
}
#endif

void setup() {
  Serial.begin(115200);
  SerialGPS.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);

  Wire.begin(PIN_SDA, PIN_SCL);
  u8g2.setI2CAddress(0x78);
  u8g2.begin();

  rtcPresente = rtcDetectar();
  Serial.printf("[RTC] DS3231 %s", rtcPresente ? "detectado" : "NO detectado");
  Serial.println();

  pinMode(pinSensor,   INPUT_PULLUP);
  pinMode(pinEmpezar,  INPUT_PULLUP);
  pinMode(pinImprimir, INPUT_PULLUP);
  // PWM para el MOSFET del motor de arranque (ESP32 core 3.x).
  ledcAttach(pinMotor, pwmFreqMotor, pwmResMotor);
  ledcWrite(pinMotor, 0);   // motor parado
  pinMode(pinLedAzul,   OUTPUT);
  pinMode(pinLedVerde,  OUTPUT);
  pinMode(pinLedRojo,   OUTPUT);
  pinMode(pinLedSensor, OUTPUT);
  ledPlaca(false);
  rgbLedWrite(PIN_RGB_LED, 0, 0, 0);   // LED RGB apagado hasta la primera pantalla

  attachInterrupt(digitalPinToInterrupt(pinSensor), detectarPulso, FALLING);

  // Tipo de impresora elegido la ultima vez (se conserva entre encendidos)
  prefs.begin("taco", false);
  uint8_t guardado = prefs.getUChar("impresora", (uint8_t)IMP_CABLE);
  tipoImpresora = (guardado == (uint8_t)IMP_CABLE) ? IMP_CABLE : IMP_BLUETOOTH;
  aplicarTipoImpresora();
  prefs.getString("agente", "").toCharArray(nombreAgente, sizeof(nombreAgente));
  prefs.getString("nota", "").toCharArray(notaPrueba, sizeof(notaPrueba));
  asegurarIdDispositivo();

  // Almacen de pruebas. El true formatea la particion la primera vez.
  fsListo = LittleFS.begin(true);
  Serial.printf("[FS] %s  (%u KB usados de %u KB)\n",
                fsListo ? "listo" : "FALLO",
                (unsigned)(LittleFS.usedBytes() / 1024),
                (unsigned)(LittleFS.totalBytes() / 1024));
#if GENERAR_PRUEBAS_DEMO
  if (fsListo) generarPruebasDemo();
#endif

  impresoraSerie.begin();   // UART de la impresora por cable
  impresoraBLE.begin();     // arranca la pila BLE (no conecta todavia)

  // Mando BLE: Just Works con bonding. La conexion se hace en su propia tarea
  // y nunca bloquea: el arranque sigue y la pantalla de espera informa.
  BLESecurity::setCapability(ESP_IO_CAP_NONE);
  BLESecurity::setAuthenticationMode(true, false, true);
  // Claves nuevas ("shutter"): la MAC del mando anterior (MUZHTEN) que quedo
  // en "mando" ya no sirve y se ignora.
  prefs.getString("shutter", MAC_MANDO_DEFECTO).toCharArray(macMando, sizeof(macMando));
  tipoDirMando = prefs.getUChar("shutterT", TIPO_DIR_DESCONOCIDO);
  xTaskCreate(tareaMando, "mando", 8192, nullptr, 1, nullptr);

#if DIAGNOSTICO_BLE >= 1
  escanearBLE();
#endif
#if DIAGNOSTICO_BLE >= 2
  Serial.println("[BLE] Probando conexion con la impresora...");
  if (impresoraBLE.conectar()) Serial.println("[BLE] OK: lista para imprimir");
  else                         Serial.println("[BLE] FALLO: no se pudo preparar la impresora");
#endif
#if DIAGNOSTICO_BLE >= 3
  pruebaImpresion();
#endif
}

#if DIAGNOSTICO_BLE >= 3
// Rellena datos ficticios y lanza un ticket completo (texto, grafica y QR)
// para comprobar la cadena ESC/POS de punta a punta sin hacer una prueba real.
void pruebaImpresion() {
  velMaxPico      = 27.4;
  velMaxMantenida = 24.8;
  nPuntos = MAX_PUNTOS;
  for (int i = 0; i < MAX_PUNTOS; i++) {          // curva de aceleracion tipica
    float t = (float)i / (float)(MAX_PUNTOS - 1);
    histVel[i] = 27.4 * (1.0 - exp(-4.0 * t));
  }
  gpsFix  = true;                                 // Zaragoza, para que salga el QR
  gpsLat  = 41.64880;
  gpsLon  = -0.88910;
  gpsAnio = 2026; gpsMes  = 8;  gpsDia = 3;
  gpsHora = 20;   gpsMin  = 15; gpsSeg = 0;       // UTC

  Serial.println("[BLE] Lanzando ticket de prueba...");
  unsigned long t0 = millis();
  imprimir();
  Serial.printf("[BLE] Ticket enviado en %lu ms\n", millis() - t0);
}
#endif

void loop() {
  atenderPuertoSerie();    // ordenes de la webapp por USB
  actualizarGPS();
  actualizarHora();        // GPS si hay hora fresca; si no, el RTC
  actualizarLedRGB();      // color de la placa segun la pantalla activa
  actualizarLedSensor();   // destello con cada pulso del rodillo

  switch (estadoActual) {
    case BIENVENIDA:
      u8g2.clearBuffer();
      u8g2.setFont(u8g2_font_ncenB14_tr);
      u8g2.drawStr((128 - u8g2.getStrWidth("Tacometro")) / 2, 30, "Tacometro");
      u8g2.drawStr((128 - u8g2.getStrWidth("VMP")) / 2, 55, "VMP");
      u8g2.sendBuffer();
      // Espera atendida: durante estos 5 s el puerto USB sigue respondiendo
      { unsigned long t0 = millis();
        while (millis() - t0 < 5000) { atenderPuertoSerie(); delay(10); } }
      estadoActual = ESPERA;

      break;

    case ESPERA:
      mostrarEspera();
      digitalWrite(pinLedVerde, (millis() / 500) % 2);  // parpadeo cada 0,5 s
      digitalWrite(pinLedAzul, (millis() / 500) % 2);  // parpadeo cada 0,5 s
      if (rojoActivo()) {
        delay(500);
        digitalWrite(pinLedVerde,0);
        digitalWrite(pinLedAzul,0);
        iniciarArranque();
        estadoActual = ARRANQUE;
      }
      if (azulActivo()) {            // boton azul: historico
        digitalWrite(pinLedVerde, 0);
        digitalWrite(pinLedAzul,0);
        cargarListaPruebas();
        histDetalle = -1;
        estadoActual = HISTORICO;
        esperarSoltar(pinImprimir);
      }
      break;

    // ---- ARBOL DE MENUS: el rojo siempre devuelve a ESPERA ----
    case MENU: {
      mostrarMenu();
      if (rojoPulsado()) { volverAEspera(); break; }
      int p = leerAzul();
      if (p == PULSA_CORTA) menuCursor = (menuCursor + 1) % 3;
      else if (p == PULSA_LARGA) {
        if      (menuCursor == 0) { datosCursor = 0; estadoActual = DATOS; }
        else if (menuCursor == 1) { cargarListaPruebas(); histDetalle = -1;
                                    estadoActual = HISTORICO; }
        else                      { estadoActual = PERIFERICOS; }
        esperarSoltar(pinImprimir);
      }
      break;
    }

    case DATOS: {
      mostrarDatos();
      if (editCampo) {                    // editando con el teclado BLE
        procesarTeclado();                // Intro o Esc cierran la edicion
        if (rojoPulsado()) { volverAEspera(); break; }
        if (leerAzul() == PULSA_CORTA && !teclado.conectado()) teclado.conectar();
        break;
      }
      if (rojoPulsado()) { volverAEspera(); break; }
      int p = leerAzul();
      if (p == PULSA_CORTA) datosCursor = (datosCursor + 1) % 2;
      else if (p == PULSA_LARGA) {
        // El teclado solo se enlaza mientras se edita: asi nunca compite
        // con la impresora por el enlace BLE.
        if (datosCursor == 0) iniciarEdicion(nombreAgente, MAX_AGENTE, "AGENTE");
        else                  iniciarEdicion(notaPrueba,   MAX_NOTA,   "NOTA");
        esperarSoltar(pinImprimir);
      }
      break;
    }

    case HISTORICO: {
      mostrarHistorico();
      digitalWrite(pinLedRojo, (millis() / 500) % 2);   // parpadeo rojo y azul
      digitalWrite(pinLedAzul, (millis() / 500) % 2);
      int p = leerAzul();
      if (histDetalle >= 0) {                    // viendo una prueba
        if (rojoPulsado()) { histDetalle = -1; esperarSoltar(pinEmpezar); break; }
        if (p != PULSA_NADA) {
          imprimirPruebaGuardada(listaPruebas[histDetalle]);
          esperarSoltar(pinImprimir);
        }
        break;
      }
      if (rojoPulsado()) { volverAEspera(); break; }
      if (p == PULSA_CORTA && nPruebas > 0) histCursor = (histCursor + 1) % nPruebas;
      else if (p == PULSA_LARGA && nPruebas > 0) {
        histDetalle = histCursor;
        esperarSoltar(pinImprimir);
      }
      break;
    }

    case PERIFERICOS:
      mostrarPerifericos();
      if (rojoPulsado()) { volverAEspera(); break; }
      if (leerAzul() != PULSA_NADA) {
        tipoImpresora = (tipoImpresora == IMP_BLUETOOTH) ? IMP_CABLE : IMP_BLUETOOTH;
        aplicarTipoImpresora();
      }
      break;

    case ARRANQUE:
      digitalWrite(pinLedRojo, (millis() / 500) % 2);  // parpadeo cada 0,5 s
      ejecutarArranque();   // transita a MEDICION (velocidad alcanzada) o a ESPERA (timeout)
      if (rojoActivo()) {            // abortar arranque a mano
        ledcWrite(pinMotor, 0);
        estadoActual = ESPERA;
        delay(500);
      }
      if (estadoActual != ARRANQUE) digitalWrite(pinLedRojo, 0);
      break;

    case MEDICION:
      digitalWrite(pinLedRojo, 1);   // fijo durante la medida
      ejecutarMedida();              // pone estadoActual = RESULTADO al cumplirse tiempoPrueba
      if (rojoActivo()) {   // boton empezar: salir de la prueba a ESPERA
        estadoActual = ESPERA;
        ledcWrite(pinMotor, 0);
        delay(500);
      }
      if (estadoActual != MEDICION) digitalWrite(pinLedRojo, 0);
      break;

    case RESULTADO:
      digitalWrite(pinLedAzul,1);
      digitalWrite(pinLedRojo,1);
      ejecutarResultado();
      if (rojoActivo()) {
        delay(1000);
        estadoActual = ESPERA;
        digitalWrite(pinLedAzul,0);
        digitalWrite(pinLedRojo,0);
      }
      if (azulActivo()) {
        delay(200);
        imprimir();
      }

      break;
  }
}

void ejecutarResultado() {
  u8g2.clearBuffer();

  // Titulo centrado
  u8g2.setFont(u8g2_font_6x10_tf);
  const char* titulo = "RESULTADO";
  u8g2.drawStr((128 - u8g2.getStrWidth(titulo)) / 2, 9, titulo);
  u8g2.drawFrame(0, 11, 128, 1);

  // Datos de la prueba
  u8g2.setFont(u8g2_font_5x7_tf);
  char buf[26];

  snprintf(buf, sizeof(buf), "Duracion: %d s", tiempoPrueba);
  u8g2.drawStr(0, 22, buf);

  char num[10];
  dtostrf(velMaxPico, 0, 1, num);
  snprintf(buf, sizeof(buf), "V.max pico: %s km/h", num);
  u8g2.drawStr(0, 32, buf);

  dtostrf(velMaxMantenida, 0, 1, num);
  snprintf(buf, sizeof(buf), "V.max 5s: %s km/h", num);
  u8g2.drawStr(0, 42, buf);

  // Botonera, con el mismo patron que las demas pantallas
  u8g2.drawFrame(0, 55, 128, 1);
  u8g2.setFont(u8g2_font_4x6_tf);
  u8g2.drawStr(0, 63, "ROJO=SALIR");
  const char* der = "AZUL=IMPRIMIR";
  u8g2.drawStr(128 - u8g2.getStrWidth(der), 63, der);

  u8g2.sendBuffer();
}

// Envia el ticket de resultados a la impresora termica BLE
// (ESC/POS, papel 58 mm = 32 columnas con fuente A).
void imprimir() {
  // Conectar con la impresora si todavia no lo esta
  if (!impresora->conectado()) {
    apartarMando();                       // que no se solape con un intento del mando
    u8g2.clearBuffer();
    u8g2.setFont(u8g2_font_6x10_tf);
    u8g2.drawStr((128 - u8g2.getStrWidth("Conectando...")) / 2, 35, "Conectando...");
    u8g2.sendBuffer();

    // La MP210 no siempre esta anunciandose cuando cae la ventana de rastreo,
    // asi que un unico intento falla de vez en cuando: se reintenta una vez.
    bool listo = impresora->conectar();      // rastreo + conexion: unos segundos
    if (!listo) listo = impresora->conectar();
    if (!listo) {
      u8g2.clearBuffer();
      u8g2.drawStr((128 - u8g2.getStrWidth("Sin impresora")) / 2, 35, "Sin impresora");
      u8g2.sendBuffer();
      delay(1500);
      return;
    }
  }

  // Con una prueba guardada la fecha/hora ya vienen del archivo
  if (!imprimiendoGuardada) {
    if (horaValida) calcularHoraLocal();
    else { localDia = localMes = localAnio = localHora = localMin = localSeg = 0; localDiaSemana = -1; }
  }

  char buf[40];
  char num[10];
  const char* sep = "--------------------------------";  // 32 col (papel 58 mm)

  // Inicializar impresora (ESC @)
  impresora->write(0x1B); impresora->write('@');

  // Cabecera centrada (ESC a 1)
  impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)1);
  impresora->println("TACOMETRO VMP");
  impresora->println(sep);

  // Datos alineados a la izquierda (ESC a 0)
  impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)0);

  snprintf(buf, sizeof(buf), "Fecha: %s %02d/%02d/%04d",
           nombreDiaSemana(localDiaSemana), localDia, localMes, localAnio);
  impresora->println(buf);
  snprintf(buf, sizeof(buf), "Hora:  %02d:%02d:%02d", localHora, localMin, localSeg);
  impresora->println(buf);

  if (nombreAgente[0]) {
    snprintf(buf, sizeof(buf), "Agente: %s", nombreAgente);
    impresora->println(buf);
  }
  if (notaPrueba[0]) {
    snprintf(buf, sizeof(buf), "Nota:   %s", notaPrueba);
    impresora->println(buf);
  }

  if (gpsFix) {
    impresora->println("Posicion GPS:");
    dtostrf(gpsLat, 0, 5, num);
    snprintf(buf, sizeof(buf), "  Lat: %s", num);
    impresora->println(buf);
    dtostrf(gpsLon, 0, 5, num);
    snprintf(buf, sizeof(buf), "  Lon: %s", num);
    impresora->println(buf);
  } else {
    impresora->println("Sin senal GPS");
  }
  impresora->println(sep);

  snprintf(buf, sizeof(buf), "Duracion prueba: %d s", tiempoPrueba);
  impresora->println(buf);

  dtostrf(velMaxPico, 0, 1, num);
  snprintf(buf, sizeof(buf), "Vel. max pico:  %s km/h", num);
  impresora->println(buf);

  dtostrf(velMaxMantenida, 0, 1, num);
  snprintf(buf, sizeof(buf), "Vel. max 5s:    %s km/h", num);
  impresora->println(buf);

  impresora->println(sep);

  // Grafica velocidad-tiempo de la prueba (centrada)
  if (nPuntos > 0) {
    impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)1);  // centrar
    impresora->println("Velocidad (km/h) / tiempo (s)");
    imprimirGrafica();
    impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)0);  // izquierda
    impresora->println(sep);
  }

  // QR con todos los datos de la prueba, para capturarlo con el movil.
  // Modulo 4 y correccion L: el nivel mas bajo deja mas sitio para datos, y a
  // 4 puntos por modulo el simbolo sale de unos 30 mm, comodo para la camara.
  {
    char carga[TAM_CARGA_QR];
    construirCargaQR(carga, sizeof(carga));

    impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)1);
    impresora->println("--- DATOS DE LA PRUEBA ---");
    imprimirQR(carga, 4, 48);
    impresora->println("Escanear para exportar");
    impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)0);
    impresora->println(sep);
  }

  // Codigo QR centrado con el enlace a Google Maps de la posicion
  if (gpsFix) {
    char latStr[12], lonStr[12], url[60];
    dtostrf(gpsLat, 0, 5, latStr);
    dtostrf(gpsLon, 0, 5, lonStr);
    snprintf(url, sizeof(url), "https://maps.google.com/?q=%s,%s", latStr, lonStr);

    impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)1);  // centrar
    imprimirQR(url, 6, 49);
    impresora->println("Ver en Google Maps");
    impresora->write(0x1B); impresora->write('a'); impresora->write((uint8_t)0);  // izquierda
  }

  impresora->write('\n'); impresora->write('\n'); impresora->write('\n');  // avance de papel
  impresora->flush();

  // Aviso en pantalla
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("Imprimiendo...")) / 2, 35, "Imprimiendo...");
  u8g2.sendBuffer();
  delay(1500);
}

// =====================================================================
//  CARGA DEL QR DE DATOS
// =====================================================================
// El CSV completo son unos 800 B: en un QR saldrian ~100x100 modulos y sobre
// papel termico de 58 mm cada modulo quedaria tan fino que ninguna camara lo
// leeria. Por eso se codifica lo mismo de forma compacta (~215 caracteres),
// que cabe en un QR de 53x53 legible con holgura.
//
// FORMATO (documentado para la futura app del movil):
//   TZ1*DDMMYY*HHMMSS*LAT*LON*AGENTE*NOTA*DUR*PICO*SOST*CURVA
//     TZ1    version del formato
//     DUR    duracion en segundos
//     PICO   velocidad maxima de pico, en DECIMAS de km/h (274 = 27,4)
//     SOST   velocidad maxima sostenida 5 s, tambien en decimas
//     CURVA  un par de caracteres por punto, cada uno el valor en decimas;
//            como mucho 60 puntos, repartidos uniformemente en DUR segundos
//            codificado en BASE 36 (0-9 A-Z). "7M" = 7*36+22 = 274 = 27,4 km/h
//
// Solo se usan caracteres del juego alfanumerico del QR (0-9 A-Z y  $%*+-./: ),
// que se codifica a 5,5 bits en vez de 8: de ahi que quepa tan comodo. El
// separador es '*' por el mismo motivo; '|' no pertenece a ese juego.
// (TAM_CARGA_QR se define arriba, junto al resto de constantes.)

static void base36dos(char* dest, int v) {
  static const char D[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
  if (v < 0) v = 0;
  if (v > 1295) v = 1295;      // tope de dos digitos en base 36
  dest[0] = D[v / 36];
  dest[1] = D[v % 36];
}

void construirCargaQR(char* dest, size_t tam) {
  char lat[14] = "", lon[14] = "";
  if (gpsFix) {
    dtostrf(gpsLat, 0, 5, lat);
    dtostrf(gpsLon, 0, 5, lon);
  }

  int n = snprintf(dest, tam, "TZ1*");
  if (horaValida) {
    n += snprintf(dest + n, tam - n, "%02d%02d%02d*%02d%02d%02d*",
                  localDia, localMes, localAnio % 100,
                  localHora, localMin, localSeg);
  } else {
    n += snprintf(dest + n, tam - n, "**");
  }
  n += snprintf(dest + n, tam - n, "%s*%s*%s*%s*%d*%d*%d*",
                lat, lon, nombreAgente, notaPrueba, tiempoPrueba,
                (int)(velMaxPico * 10.0 + 0.5),
                (int)(velMaxMantenida * 10.0 + 0.5));

  // Curva: dos caracteres por punto. Se limita a 60 puntos repartidos por
  // toda la duracion para que el QR no crezca al subir el muestreo a 4 Hz.
  int paso = (nPuntos + 59) / 60;
  if (paso < 1) paso = 1;
  for (int i = 0; i < nPuntos && (size_t)(n + 3) < tam; i += paso) {
    base36dos(dest + n, (int)(histVel[i] * 10.0 + 0.5));
    n += 2;
  }
  dest[n] = '\0';
}

// Imprime un codigo QR (ESC/POS, GS ( k) con la cadena indicada.
//   modulo  : tamano de cada modulo en puntos (1-16)
//   nivelEC : 48=L, 49=M, 50=Q, 51=H
void imprimirQR(const char* datos, uint8_t modulo, uint8_t nivelEC) {
  int len = strlen(datos);
  int store = len + 3;                  // cn + fn + m + datos
  uint8_t pL = store & 0xFF;
  uint8_t pH = (store >> 8) & 0xFF;

  // Seleccionar modelo 2
  impresora->write(0x1D); impresora->write('('); impresora->write('k');
  impresora->write((uint8_t)4); impresora->write((uint8_t)0);
  impresora->write((uint8_t)49); impresora->write((uint8_t)65);
  impresora->write((uint8_t)50); impresora->write((uint8_t)0);

  // Tamano del modulo en puntos
  impresora->write(0x1D); impresora->write('('); impresora->write('k');
  impresora->write((uint8_t)3); impresora->write((uint8_t)0);
  impresora->write((uint8_t)49); impresora->write((uint8_t)67); impresora->write(modulo);

  // Nivel de correccion de errores
  impresora->write(0x1D); impresora->write('('); impresora->write('k');
  impresora->write((uint8_t)3); impresora->write((uint8_t)0);
  impresora->write((uint8_t)49); impresora->write((uint8_t)69); impresora->write(nivelEC);

  // Guardar los datos en el buffer del simbolo
  impresora->write(0x1D); impresora->write('('); impresora->write('k');
  impresora->write(pL); impresora->write(pH);
  impresora->write((uint8_t)49); impresora->write((uint8_t)80); impresora->write((uint8_t)48);
  impresora->print(datos);

  // Imprimir el simbolo almacenado
  impresora->write(0x1D); impresora->write('('); impresora->write('k');
  impresora->write((uint8_t)3); impresora->write((uint8_t)0);
  impresora->write((uint8_t)49); impresora->write((uint8_t)81); impresora->write((uint8_t)48);
}


// =================== GRAFICA VELOCIDAD-TIEMPO ===================
// Fuente compacta de digitos 3x5 px (5 filas, 3 bits por fila) para rotular ejes.
static const uint8_t FONT3x5[10][5] = {
  {0b111, 0b101, 0b101, 0b101, 0b111}, // 0
  {0b010, 0b110, 0b010, 0b010, 0b111}, // 1
  {0b111, 0b001, 0b111, 0b100, 0b111}, // 2
  {0b111, 0b001, 0b111, 0b001, 0b111}, // 3
  {0b101, 0b101, 0b111, 0b001, 0b001}, // 4
  {0b111, 0b100, 0b111, 0b001, 0b111}, // 5
  {0b111, 0b100, 0b111, 0b101, 0b111}, // 6
  {0b111, 0b001, 0b010, 0b010, 0b010}, // 7
  {0b111, 0b101, 0b111, 0b101, 0b111}, // 8
  {0b111, 0b101, 0b111, 0b001, 0b111}, // 9
};

// Enciende un pixel del bitmap (MSB primero, 1 = negro).
void setPix(int x, int y) {
  if (x < 0 || x >= G_W || y < 0 || y >= G_H) return;
  bmp[y * G_BYTES + (x >> 3)] |= (0x80 >> (x & 7));
}

// Linea recta por el algoritmo de Bresenham.
void linea(int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (true) {
    setPix(x0, y0);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

int numAncho(int n) {                 // ancho en px de un numero (digito=3 + 1 separacion)
  if (n < 0) n = -n;
  int dig = 1;
  while (n >= 10) { n /= 10; dig++; }
  return dig * 4 - 1;
}

void drawNumber(int x, int y, int n) {
  char s[8];
  itoa(n, s, 10);
  for (int i = 0; s[i]; i++) {
    if (s[i] >= '0' && s[i] <= '9') {
      int d = s[i] - '0';
      for (int r = 0; r < 5; r++)
        for (int c = 0; c < 3; c++)
          if (FONT3x5[d][r] & (0b100 >> c)) setPix(x + c, y + r);
    }
    x += 4;
  }
}

// Construye el bitmap: ejes, rejilla, etiquetas y curva de velocidad.
void construirGrafica() {
  memset(bmp, 0, sizeof(bmp));
  const int mIzq = 24, mAb = 11, mTop = 3, mDer = 3;
  int x0   = mIzq;
  int yTop = mTop;
  int y0   = G_H - 1 - mAb;
  int w    = G_W - 1 - mDer - x0;
  int h    = y0 - yTop;

  // Escala Y redondeada al alza a multiplo de 5 km/h
  float vMax = (velMaxPico < 1.0) ? 5.0 : ceil(velMaxPico / 5.0) * 5.0;

  // Ejes
  linea(x0, yTop, x0, y0);          // eje Y
  linea(x0, y0, x0 + w, y0);        // eje X

  // Etiquetas y rejilla horizontal cada 5 km/h
  int vMaxI = (int)(vMax + 0.5);
  for (int v = 0; v <= vMaxI; v += 5) {
    int y = y0 - (int)((float)v / vMax * h);
    linea(x0 - 2, y, x0, y);                                  // marca
    for (int gx = x0 + 2; gx < x0 + w; gx += 6) setPix(gx, y); // rejilla punteada
    drawNumber(x0 - 3 - numAncho(v), y - 2, v);
  }

  // Etiquetas eje X cada 5 s, con rejilla vertical punteada
  for (int s = 0; s <= tiempoPrueba; s += 5) {
    int x = x0 + (int)((long)s * w / tiempoPrueba);
    linea(x, y0, x, y0 + 2);                                   // marca
    if (s > 0 && s < tiempoPrueba)
      for (int gy = y0 - 2; gy > yTop; gy -= 6) setPix(x, gy); // rejilla
    drawNumber(x - numAncho(s) / 2, y0 + 3, s);
  }

  // Curva (el eje X representa toda la duracion: si la prueba se abortó,
  // la traza acaba en el instante real)
  int pxA = 0, pyA = 0;
  for (int i = 0; i < nPuntos; i++) {
    float tx = i * histDt / (float)tiempoPrueba;      // 0..1 dentro de la prueba
    if (tx > 1.0f) tx = 1.0f;
    int px = x0 + (int)(tx * w);
    float v = histVel[i];
    if (v < 0) v = 0;
    if (v > vMax) v = vMax;
    int py = y0 - (int)(v / vMax * h);
    if (i > 0) linea(pxA, pyA, px, py); else setPix(px, py);
    pxA = px; pyA = py;
  }
}

// Envia el bitmap a la impresora como imagen rasterizada (GS v 0).
void imprimirGrafica() {
  if (nPuntos == 0) return;
  construirGrafica();
  impresora->write(0x1D); impresora->write('v'); impresora->write('0');
  impresora->write((uint8_t)0);                       // modo normal
  impresora->write((uint8_t)(G_BYTES & 0xFF));        // xL
  impresora->write((uint8_t)((G_BYTES >> 8) & 0xFF)); // xH
  impresora->write((uint8_t)(G_H & 0xFF));            // yL
  impresora->write((uint8_t)((G_H >> 8) & 0xFF));     // yH
  impresora->write(bmp, sizeof(bmp));
  impresora->write('\n');
}

// =====================================================================
//  ALMACENAMIENTO DE PRUEBAS (LittleFS en la flash interna)
// =====================================================================
// Cada prueba se guarda como /AAAAMMDD-HHMMSS.csv en la particion de 1,5 MB
// que el esquema de particiones por defecto ya reserva sin usar. A unos 400 B
// por prueba caben del orden de 4000, muy por encima de lo previsible.
// (fsListo se declara junto al resto de globales, antes de setup())

// Sin hora (ni GPS ni RTC) no hay fecha con la que nombrar el archivo, asi
// que se recurre a un contador que sobrevive a los apagones.
void nombreArchivoPrueba(char* destino, size_t tam) {
  if (horaValida) {
    calcularHoraLocal();
    snprintf(destino, tam, "/%04d%02d%02d-%02d%02d%02d.csv",
             localAnio, localMes, localDia, localHora, localMin, localSeg);
  } else {
    uint32_t n = prefs.getULong("nprueba", 0) + 1;
    prefs.putULong("nprueba", n);
    snprintf(destino, tam, "/SINHORA-%06lu.csv", (unsigned long)n);
  }
}

bool guardarPrueba() {
  if (!fsListo) { Serial.println("[FS] sistema de ficheros no disponible"); return false; }

  char ruta[40];
  nombreArchivoPrueba(ruta, sizeof(ruta));

  File f = LittleFS.open(ruta, FILE_WRITE);
  if (!f) { Serial.printf("[FS] no se pudo crear %s\n", ruta); return false; }

  char num[12];
  f.printf("agente,%s\n", nombreAgente[0] ? nombreAgente : "");
  f.printf("nota,%s\n", notaPrueba[0] ? notaPrueba : "");
  if (horaValida) {
    f.printf("fecha,%02d/%02d/%04d\n", localDia, localMes, localAnio);
    f.printf("hora,%02d:%02d:%02d\n", localHora, localMin, localSeg);
  } else {
    f.println("fecha,");
    f.println("hora,");
  }
  if (gpsFix) {
    dtostrf(gpsLat, 0, 5, num); f.printf("lat,%s\n", num);
    dtostrf(gpsLon, 0, 5, num); f.printf("lon,%s\n", num);
  } else {
    f.println("lat,");
    f.println("lon,");
  }
  f.printf("duracion_s,%d\n", tiempoPrueba);
  dtostrf(velMaxPico, 0, 1, num);      f.printf("vmax_pico_kmh,%s\n", num);
  dtostrf(velMaxMantenida, 0, 1, num); f.printf("vmax_5s_kmh,%s\n", num);

  // Curva completa. El tiempo se compone con enteros a proposito: printf("%f")
  // no es de fiar en todas las configuraciones del core.
  f.println("t_s,vel_kmh");
  for (int i = 0; i < nPuntos; i++) {
    int centesimas = i * VENTANA_MS / 10;   // 250 ms -> 25 centesimas por punto
    dtostrf(histVel[i], 0, 1, num);
    f.printf("%d.%02d,%s\n", centesimas / 100, centesimas % 100, num);
  }
  f.close();

  Serial.printf("[FS] guardada %s  (libre %u B)\n", ruta,
                (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
  return true;
}

// Entra en la fase de arranque: empieza la rampa del motor desde el 80 %.
void iniciarArranque() {
  tiempoInicioArranque = millis();
  vmpColocado = false;
  ledcWrite(pinMotor, pwmMinMotor);   // la rampa arranca en el 80 %
}

// Entra en la fase de medida: reinicia los datos y arranca el cronometro.
void iniciarMedida() {
  velMaxPico      = 0;
  velMaxMantenida = 0;
  idxMuestra      = 0;
  numMuestras     = 0;
  nPuntos         = 0;
  histDt          = VENTANA_MS / 1000.0f;
  tiempoInicioPrueba = millis();
}

// Guarda una muestra en el buffer circular y actualiza la velocidad maxima
// mantenida durante 5 s: si en la ventana de 5 s la velocidad se mantuvo
// dentro de una banda de +-margenVelMax, se considera sostenida y se guarda
// la mayor de esas mesetas (su valor medio).
void registrarMuestra(float kmh) {
  muestras[idxMuestra] = kmh;
  idxMuestra = (idxMuestra + 1) % N_MUESTRAS;
  if (numMuestras < N_MUESTRAS) numMuestras++;

  if (numMuestras == N_MUESTRAS) {   // ya hay 5 s completos en la ventana
    float mn = muestras[0], mx = muestras[0], suma = 0;
    for (int i = 0; i < N_MUESTRAS; i++) {
      if (muestras[i] < mn) mn = muestras[i];
      if (muestras[i] > mx) mx = muestras[i];
      suma += muestras[i];
    }
    if (mx - mn <= 2 * margenVelMax) {       // meseta estable dentro del margen
      float media = suma / N_MUESTRAS;
      if (media > velMaxMantenida) velMaxMantenida = media;
    }
  }
}

// Mediana de un array de n elementos (no modifica el original). Para n par
// devuelve la media de los dos centrales. n es pequeno: ordenacion por insercion.
float mediana(const float* v, int n) {
  if (n <= 0) return 0;
  float tmp[SUB_N];
  if (n > SUB_N) n = SUB_N;
  for (int i = 0; i < n; i++) tmp[i] = v[i];
  for (int i = 1; i < n; i++) {
    float key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = key;
  }
  if (n & 1) return tmp[n / 2];
  return (tmp[n / 2 - 1] + tmp[n / 2]) / 2.0;
}

// Devuelve la velocidad instantanea (km/h) y las RPM del rodillo por referencia.
void leerVelocidad(float &rpm, float &kmh) {
  rpm = 0;
  kmh = 0;
  // Copia atomica de las variables que modifica la interrupcion
  noInterrupts();
  unsigned long intervaloLocal   = intervalo;
  unsigned long ultimoPulsoLocal = tiempoUltimoPulso;
  interrupts();
  if (micros() - ultimoPulsoLocal < 2000000 && intervaloLocal > 0) {
    rpm = 60000000.0 / intervaloLocal;
    kmh = (rpm * 3.14159 * DIAMETRO_RODILLO * 60.0) / 100000.0;
  }
}

// ESTADO ARRANQUE. El sensor va en el rodillo LIBRE, el que no mueve el motor:
// solo gira cuando hay una rueda encima, asi que su velocidad delata si el VMP
// esta colocado. Tres fases:
//   1. "COLOCA EL VMP": el rodillo libre no gira (kmh < velocidadColocado).
//      Se espera hasta tiempoMaxColocar; si no, vuelta a ESPERA.
//   2. "ACELERA EL VMP": ya gira, pero no llega a velocidadComienzo. Si baja
//      del umbral (lo han levantado) se vuelve a la fase 1. Tope:
//      tiempoMaxArranque contado desde que se detecto el VMP.
//   3. Al alcanzar velocidadComienzo se apaga el motor y arranca MEDICION.
void ejecutarArranque() {
  static unsigned long ultimaActualizacion = 0;
  if (millis() - ultimaActualizacion < 250) return;   // refresco cada 250 ms
  ultimaActualizacion = millis();

  float rpm, kmh;
  leerVelocidad(rpm, kmh);

  // Rampa lineal del motor de arranque, de pwmMinMotor a pwmMaxMotor
  unsigned long tArr = millis() - tiempoInicioArranque;
  unsigned long rampaMs = (unsigned long)tiempoArranque * 1000UL;
  int duty = (tArr >= rampaMs)
               ? pwmMaxMotor
               : pwmMinMotor + (int)(tArr * (pwmMaxMotor - pwmMinMotor) / rampaMs);
  ledcWrite(pinMotor, duty);

  // Fase 3: velocidad de salida alcanzada -> empezar la medida
  if (kmh >= velocidadComienzo) {
    ledcWrite(pinMotor, 0);
    iniciarMedida();
    estadoActual = MEDICION;
    return;
  }

  // Deteccion del VMP sobre el rodillo libre, con histeresis para que un
  // bache de lectura no haga saltar la pantalla de una fase a otra
  if (!vmpColocado) {
    if (kmh >= velocidadColocado) { vmpColocado = true; tiempoColocado = millis(); }
  } else if (kmh < velocidadColocado * 0.5f) {
    vmpColocado = false;                                // lo han levantado
  }

  // Tiempo maximo de la fase en curso
  int restante;
  if (!vmpColocado) {
    if (tArr >= (unsigned long)tiempoMaxColocar * 1000UL) {
      ledcWrite(pinMotor, 0); estadoActual = ESPERA; return;
    }
    restante = tiempoMaxColocar - (int)(tArr / 1000);
  } else {
    unsigned long tCol = millis() - tiempoColocado;
    if (tCol >= (unsigned long)tiempoMaxArranque * 1000UL) {
      ledcWrite(pinMotor, 0); estadoActual = ESPERA; return;
    }
    restante = tiempoMaxArranque - (int)(tCol / 1000);
  }

  // Pantalla: la misma cabecera que la de espera y el mensaje de la fase
  // centrado en letra grande. Abajo, la velocidad (solo al acelerar) y la
  // cuenta atras de la fase.
  char buf[16];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("TACOMETRO VMP")) / 2, 9, "TACOMETRO VMP");
  u8g2.drawFrame(0, 11, 128, 1);

  u8g2.setFont(u8g2_font_7x14B_tf);
  if (!vmpColocado) {
    u8g2.drawStr((128 - u8g2.getStrWidth("Coloca el VMP")) / 2, 29, "Coloca el VMP");
    u8g2.drawStr((128 - u8g2.getStrWidth("en los rodillos")) / 2, 45, "en los rodillos");
  } else {
    u8g2.drawStr((128 - u8g2.getStrWidth("Acelera el VMP")) / 2, 37, "Acelera el VMP");
    u8g2.setFont(u8g2_font_5x7_tf);
    snprintf(buf, sizeof(buf), "%.1f km/h", kmh);
    u8g2.drawStr(0, 63, buf);
  }
  u8g2.setFont(u8g2_font_5x7_tf);
  snprintf(buf, sizeof(buf), "%02ds", restante);      // cuenta atras de la fase
  u8g2.drawStr(128 - u8g2.getStrWidth(buf), 63, buf);
  u8g2.sendBuffer();
}

// ESTADO MEDICION: prueba cronometrada que registra los datos. Transita a
// RESULTADO al cumplirse tiempoPrueba.
void ejecutarMedida() {
  static unsigned long ultimaActualizacion = 0;
  static unsigned long ultimoSubMuestreo   = 0;
  static unsigned long ultimoInicio        = 0;
  static float subMuestras[SUB_N];
  static int   nSub = 0;

  unsigned long ahora = millis();

  // Reinicio limpio de la ventana al comenzar una prueba nueva
  if (ultimoInicio != tiempoInicioPrueba) {
    ultimoInicio = tiempoInicioPrueba;
    nSub = 0;
    ultimaActualizacion = ahora;
    ultimoSubMuestreo   = ahora;
  }

  // Sub-muestreo rapido para alimentar la mediana de la ventana
  if (ahora - ultimoSubMuestreo >= SUB_INTERVALO_MS) {
    ultimoSubMuestreo = ahora;
    float rpmInst, kmhInst;
    leerVelocidad(rpmInst, kmhInst);
    if (nSub < SUB_N) subMuestras[nSub++] = kmhInst;
  }

  // Cada 500 ms se consolida el valor oficial como la mediana de la ventana
  if (ahora - ultimaActualizacion < VENTANA_MS) return;
  if (nSub == 0) return;                    // aun sin sub-muestras en la ventana
  ultimaActualizacion = ahora;

  float kmh = mediana(subMuestras, nSub);
  nSub = 0;                                 // reiniciar la ventana
  // RPM derivadas de la velocidad ya filtrada (inversa de leerVelocidad)
  float rpm = kmh * 100000.0 / (3.14159 * DIAMETRO_RODILLO * 60.0);

  if (kmh > velMaxPico) velMaxPico = kmh;   // pico absoluto (ya filtrado)
  registrarMuestra(kmh);                     // mantenida 5 s
  if (nPuntos < MAX_PUNTOS) histVel[nPuntos++] = kmh;   // historico para la grafica

  unsigned long transcurrido = millis() - tiempoInicioPrueba;
  if (transcurrido >= (unsigned long)tiempoPrueba * 1000UL) {
    guardarPrueba();            // el historico ya esta completo en este punto
    estadoActual = RESULTADO;   // fin de la prueba -> el loop pasa a RESULTADO
    return;
  }
  int restante = tiempoPrueba - (int)(transcurrido / 1000);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr((128 - u8g2.getStrWidth("MEDICION EN VIVO")) / 2, 10, "MEDICION EN VIVO");
  u8g2.drawFrame(0, 12, 128, 1);

  // Velocidad grande
  u8g2.setFont(u8g2_font_logisoso24_tn);
  u8g2.setCursor(5, 40);
  u8g2.print(kmh, 1);
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(80, 37, "km/h");

  // RPM del rodillo y segundos restantes
  char buf[14];
  snprintf(buf, sizeof(buf), "RPM:%d", (int)rpm);
  u8g2.drawStr(5, 51, buf);
  snprintf(buf, sizeof(buf), "%02ds", restante);
  u8g2.drawStr(108, 51, buf);

  // Barra de progreso del tiempo de la prueba (0 -> tiempoPrueba)
  int ancho = (int)(transcurrido * 124L / ((long)tiempoPrueba * 1000L));
  u8g2.drawFrame(2, 55, 124, 8);
  u8g2.drawBox(2, 55, ancho, 8);
  u8g2.sendBuffer();
}
