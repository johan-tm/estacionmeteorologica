#include <WiFi.h>
#include "Adafruit_PM25AQI.h"
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <Adafruit_MQTT.h>
#include <Adafruit_MQTT_Client.h>
#include <SparkFun_SCD4x_Arduino_Library.h>
#include <TinyGPS.h>
#include <Adafruit_TSL2591.h>
#include "esp_sleep.h"
#include <INA226_WE.h>
#include <RTClib.h>
#include <SD.h>
#include <SPI.h>
#include <esp_task_wdt.h>

// ── Watchdog ─────────────────────────────────────────────────
#define WDT_TIMEOUT_S 120   // 2 minutos

// ── RTC y SD ────────────────────────────────────────────────
RTC_DS3231 rtc;
#define SD_CS 5
File dataFile;
bool rtcOk = false;
bool sdOk  = false;

// ── Wi-Fi ────────────────────────────────────────────────────
const char* ssid = "user";
const char* pass = "password";
bool wifiOk = false;

// ── MQTT ─────────────────────────────────────────────────────
#define AIO_SERVER      "io.adafruit.com"
#define AIO_SERVERPORT  1883
#define AIO_USERNAME    "user"
#define AIO_KEY         "adafruit_key"

// ── Pines MOSFET ─────────────────────────────────────────────
// LOW  = sensor encendido  (MOSFET conduciendo)
// HIGH = sensor apagado    (MOSFET cortado)
#define PMSA_POWER_PIN    25   // Controla PMSA003i
#define BME_SCD_POWER_PIN 33   // Controla BME680 y SCD41

// ── MQTT / WiFi ───────────────────────────────────────────────
WiFiClient espClient;
Adafruit_MQTT_Client mqtt(&espClient, AIO_SERVER, AIO_SERVERPORT, AIO_USERNAME, AIO_KEY);

// ── Feeds MQTT ────────────────────────────────────────────────
Adafruit_MQTT_Publish temperatureFeed    (&mqtt, AIO_USERNAME "/feeds/temperature");
Adafruit_MQTT_Publish humidityFeed       (&mqtt, AIO_USERNAME "/feeds/humidity");
Adafruit_MQTT_Publish pressureFeed       (&mqtt, AIO_USERNAME "/feeds/pressure");
Adafruit_MQTT_Publish particles_25um_feed(&mqtt, AIO_USERNAME "/feeds/particles_25um");
Adafruit_MQTT_Publish co2Feed            (&mqtt, AIO_USERNAME "/feeds/co2");
Adafruit_MQTT_Publish dewPointFeed       (&mqtt, AIO_USERNAME "/feeds/dewpoint");
Adafruit_MQTT_Publish gpsFeed            (&mqtt, AIO_USERNAME "/feeds/gps");
Adafruit_MQTT_Publish aqiPM25Feed        (&mqtt, AIO_USERNAME "/feeds/aqi_pm25");
Adafruit_MQTT_Publish aqiCO2Feed         (&mqtt, AIO_USERNAME "/feeds/aqi_co2");
Adafruit_MQTT_Publish luxFeed            (&mqtt, AIO_USERNAME "/feeds/lux");
Adafruit_MQTT_Publish batteryVoltageFeed (&mqtt, AIO_USERNAME "/feeds/battery_voltage");
Adafruit_MQTT_Publish batteryPercentFeed (&mqtt, AIO_USERNAME "/feeds/battery_percent");

// ── Sensores ──────────────────────────────────────────────────
Adafruit_PM25AQI aqi;
Adafruit_BME680  bme;
SCD4x            scd41;
Adafruit_TSL2591 tsl = Adafruit_TSL2591(2591);

// ── INA226 ────────────────────────────────────────────────────
#define I2C_ADDRESS 0x40
INA226_WE ina226(I2C_ADDRESS);

// ── Batería ───────────────────────────────────────────────────
float v_max = 4.1;
float v_min = 3.0;
const float volt_correction = 0.97;

// ── GPS ───────────────────────────────────────────────────────
TinyGPS gps;
HardwareSerial serialgps(1);
const unsigned long GPS_TIMEOUT_MS = 5000; // Timeout de espera de señal GPS

// ── Constantes generales ──────────────────────────────────────
const float SEALEVELPRESSURE_HPA = 1013.25;
RTC_DATA_ATTR int bootCount = 0;

// ── Campaña de muestreo ───────────────────────────────────────
const int NUM_SAMPLES        = 12;    // 12 muestras × 5 s = 60 s
const int SAMPLE_INTERVAL_MS = 5000;  // Intervalo entre muestras

// ── Control de tiempo activo (para el consumo del ciclo) ──────
unsigned long g_tInicioActivo = 0;

// ── Medición de corriente/voltaje durante la transmisión MQTT ──
// (se llenan dentro de publicarMQTT y se leen luego en setup())
float g_vTxPico = 0.0f;
float g_iTxPico = 0.0f;
bool  g_txPicoValido = false;

// ─────────────────────────────────────────────────────────────
//  ESTRUCTURA DE DATOS PROMEDIADOS
// ─────────────────────────────────────────────────────────────
struct SensorAverages {
  float temp, hum, pres, dew, pm25, lux;
  float co2;
  int countBME, countPM, countCO2, countLux;

  // Voltaje/porcentaje medidos justo después del muestreo,
  // con los sensores aún encendidos ("pico de sensores").
  float busVoltage;
  float percent;

  // ── Nuevas métricas de energía del ciclo completo ───────────
  float voltajePromedio;   // Promedio de los 3 puntos de medición
  float corrientePromedio; // Promedio de los 3 puntos de medición (mA)
  float consumoTotal;      // corrientePromedio * tiempoActivo (mAh)
  float bateriaPromedio;   // % de batería calculado con voltajePromedio
};

// ─────────────────────────────────────────────────────────────
//  PROTOTIPOS
// ─────────────────────────────────────────────────────────────
bool  iniciarPMSA003i();
void  iniciarSensores();
void  apagarSensores();
bool  connectToWiFi();
SensorAverages muestrearSensores();
void  guardarEnSD(const SensorAverages &avg);
void  publicarMQTT(SensorAverages &avg);
void  publicarPromedios(float voltajeProm, float bateriaProm);
void  readGPSData();
float calculateDewPoint(float temperature, float humidity);
int   calculateAQIPM25(int pm25);
int   calculateAQICO2(int co2);
void  publishData(Adafruit_MQTT_Publish &feed, float value);
void  publishGPSData(String gpsData);
bool  MQTT_connect();
void  logErrorSD(const String &mensaje);
float leerVoltajeBateria();
float calcularPorcentajeBateria(float voltaje);
String timestampActual();

// ─────────────────────────────────────────────────────────────
//  SETUP  (toda la lógica; loop() no se usa)
// ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(100);

  g_tInicioActivo = millis();

  // ── Watchdog ────────────────────────────────────────────────
  esp_task_wdt_init(WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);
  Serial.printf("[WDT] Watchdog configurado a %d s.\n", WDT_TIMEOUT_S);

  bootCount++;
  Serial.printf("[SISTEMA] Boot #%d\n", bootCount);

  // ── Pines MOSFET ──────────────────────────────────────────
  pinMode(PMSA_POWER_PIN,    OUTPUT);
  pinMode(BME_SCD_POWER_PIN, OUTPUT);

  // Encender sensores (LOW = MOSFET conduciendo)
  digitalWrite(PMSA_POWER_PIN,    LOW);
  digitalWrite(BME_SCD_POWER_PIN, LOW);
  Serial.println("[SENSOR] Encendiendo PMSA003i, BME680 y SCD41...");

  // Estabilización del PMSA003i (ventilador interno), con "alimentación" del watchdog
  for (int i = 0; i < 15; i++) {
    delay(1000);
    esp_task_wdt_reset();
  }

  // ── RTC ───────────────────────────────────────────────────
  if (!rtc.begin()) {
    Serial.println("[RTC] Error al iniciar el RTC DS3231.");
    rtcOk = false;
  } else {
    rtcOk = true;
    if (rtc.lostPower()) {
      Serial.println("[RTC] RTC perdió la hora, estableciendo hora de compilación.");
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }
  }

  // ── SD ────────────────────────────────────────────────────
  if (!SD.begin(SD_CS)) {
    Serial.println("[SD] Error al iniciar la tarjeta SD.");
    sdOk = false;
  } else {
    Serial.println("[SD] Tarjeta SD iniciada correctamente.");
    sdOk = true;
  }

  if (sdOk && !SD.exists("/datos.csv")) {
    dataFile = SD.open("/datos.csv", FILE_WRITE);
    if (dataFile) {
      dataFile.println("Fecha,Hora,Temperatura,Humedad,Presion,PuntoRocio,PM2.5,CO2,Lux,Voltaje,Porcentaje,VoltajePromedio,CorrientePromedio,ConsumoTotal,BateriaPromedio");
      dataFile.flush();
      dataFile.close();
      Serial.println("[SD] Archivo CSV creado con encabezado.");
    } else {
      Serial.println("[SD] Error al crear el archivo CSV.");
    }
  }

  // ── Inicializar sensores ───────────────────────────────────
  iniciarSensores();
  esp_task_wdt_reset();

  // ── PASO 1: Muestreo (sensores encendidos, WiFi apagado) ──
  SensorAverages avg = muestrearSensores();
  esp_task_wdt_reset();

  // ── PASO 2a: Punto de medición 1/3 -> "Pico de sensores"
  //    (sensores aún encendidos, justo después del muestreo) ──
  avg.busVoltage = leerVoltajeBateria();
  avg.percent    = calcularPorcentajeBateria(avg.busVoltage);
  float iSensorPico = ina226.getCurrent_mA();
  Serial.printf("[INA226][PICO SENSORES] V:%.3f V  I:%.2f mA\n", avg.busVoltage, iSensorPico);

  // ── PASO 3: Apagar sensores ANTES de encender WiFi ─────────
  apagarSensores();
  esp_task_wdt_reset();

  // ── PASO 4: Conectar WiFi y publicar por MQTT ──────────────
  //    (dentro de publicarMQTT se mide el punto 2/3 -> "Pico de transmisión")
  publicarMQTT(avg);
  esp_task_wdt_reset();

  // ── Desconexión de red ANTES de la lectura final del INA226 ──
  mqtt.disconnect();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  btStop();
  Serial.println("[RED] WiFi, MQTT y BT desconectados correctamente.");

  Serial.println("[SISTEMA] Esperando estabilización de voltaje (2 s) antes de medir batería final...");
  delay(2000);

  // ── PASO 5: Punto de medición 3/3 -> "Reposo final"
  //    (sensores y radio apagados, justo antes de deep sleep) ──
  float busVoltageFinal = leerVoltajeBateria();
  float percentFinal    = calcularPorcentajeBateria(busVoltageFinal);
  float current_mA      = ina226.getCurrent_mA();
  float power_mW        = ina226.getBusPower();

  Serial.printf("[INA226][REPOSO FINAL] Voltaje: %.3f V, Corriente: %.2f mA, Potencia: %.2f mW, Batería: %.1f %%\n",
                busVoltageFinal, current_mA, power_mW, percentFinal);

  // ── PASO 6: Cálculo de promedios del ciclo completo ────────
  float iTxPico = g_txPicoValido ? g_iTxPico : 0.0f;
  float vTxPico = g_txPicoValido ? g_vTxPico : 0.0f;
  int   nPuntos = g_txPicoValido ? 3 : 2; // si no hubo TX (sin WiFi), promediar solo 2 puntos

  float sumaV = avg.busVoltage + busVoltageFinal + (g_txPicoValido ? vTxPico : 0.0f);
  float sumaI = iSensorPico     + current_mA      + (g_txPicoValido ? iTxPico : 0.0f);

  avg.voltajePromedio   = sumaV / nPuntos;
  avg.corrientePromedio = sumaI / nPuntos;
  avg.bateriaPromedio   = calcularPorcentajeBateria(avg.voltajePromedio);

  unsigned long tActivo_ms = millis() - g_tInicioActivo;
  float tActivo_h = tActivo_ms / 3600000.0f;
  avg.consumoTotal = avg.corrientePromedio * tActivo_h; // mAh

  Serial.println("\n=== RESUMEN DE ENERGÍA DEL CICLO ===");
  Serial.printf("Voltaje promedio:    %.3f V\n", avg.voltajePromedio);
  Serial.printf("Corriente promedio:  %.2f mA\n", avg.corrientePromedio);
  Serial.printf("Tiempo activo:       %lu ms (%.4f h)\n", tActivo_ms, tActivo_h);
  Serial.printf("Consumo total ciclo: %.4f mAh\n", avg.consumoTotal);
  Serial.printf("Batería promedio:    %.1f %%\n", avg.bateriaPromedio);

  // ── PASO 7: Guardar TODOS los datos (incluidos los promedios) en SD ──
  guardarEnSD(avg);

  // ── PASO 8: Publicar SOLO los promedios (voltaje y batería) ────────
  publicarPromedios(avg.voltajePromedio, avg.bateriaPromedio);

  // Aseguramos que la red quede apagada antes de dormir
  mqtt.disconnect();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  btStop();

  // ── Deep Sleep 1 hora ─────────────────────────────────────
  Serial.println("[SISTEMA] Entrando en deep sleep por 1 hora...");
  esp_task_wdt_delete(NULL);
  esp_sleep_enable_timer_wakeup(30 * 60 * 1000000ULL);
  esp_deep_sleep_start();
}

void loop() {
  // No se usa; toda la lógica está en setup()
}

// ─────────────────────────────────────────────────────────────
//  INICIALIZACIÓN DE SENSORES
// ─────────────────────────────────────────────────────────────
bool iniciarPMSA003i() {
  for (int i = 0; i < 5; i++) {
    if (aqi.begin_I2C()) {
      Serial.println("[SENSOR][PM2.5] PMSA003i iniciado correctamente.");
      return true;
    }
    Serial.println("[SENSOR][PM2.5] Reintentando iniciar PMSA003i...");
    esp_task_wdt_reset();
    delay(2000);
  }
  Serial.println("[SENSOR][PM2.5] Error: no se pudo iniciar el sensor tras varios intentos.");
  return false;
}

void iniciarSensores() {
  iniciarPMSA003i();

  if (!bme.begin()) {
    Serial.println("[SENSOR][BME680] Error al iniciar el sensor.");
  } else {
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    Serial.println("[SENSOR][BME680] Iniciado con oversampling y filtro IIR configurados.");
  }

  if (!scd41.begin()) {
    Serial.println("[SENSOR][SCD41] Error al iniciar el sensor.");
  } else {
    Serial.println("[SENSOR][SCD41] Iniciado correctamente.");
    scd41.stopPeriodicMeasurement();
    delay(500);
    scd41.startPeriodicMeasurement();
    Serial.println("[SENSOR][SCD41] Modo periódico iniciado.");
  }

  serialgps.begin(9600, SERIAL_8N1, 17, 16);

  if (!tsl.begin()) {
    Serial.println("[SENSOR][TSL2591] Error al iniciar el sensor.");
  } else {
    tsl.setGain(TSL2591_GAIN_MED);
    tsl.setTiming(TSL2591_INTEGRATIONTIME_100MS);
    Serial.println("[SENSOR][TSL2591] Iniciado correctamente.");
  }

  if (!ina226.init()) {
    Serial.println("[SENSOR][INA226] Error: no se detecta el sensor. Verifica conexiones I2C.");
  } else {
    ina226.setAverage(INA226_AVERAGE_16);
    ina226.setConversionTime(INA226_CONV_TIME_140, INA226_CONV_TIME_140);
    ina226.setMeasureMode(INA226_CONTINUOUS);
    ina226.setResistorRange(0.1f, 0.5f);
    Serial.println("[SENSOR][INA226] Iniciado correctamente.");
  }
}

// ─────────────────────────────────────────────────────────────
//  APAGADO DE SENSORES
// ─────────────────────────────────────────────────────────────
void apagarSensores() {
  Serial.println("[SENSOR] Deteniendo sensores para bajo consumo...");

  scd41.stopPeriodicMeasurement();
  delay(500);
  Serial.println("[SENSOR][SCD41] Detenido.");

  // HIGH = MOSFET cortado = sin alimentación a los sensores
  digitalWrite(PMSA_POWER_PIN,    HIGH);
  digitalWrite(BME_SCD_POWER_PIN, HIGH);
  Serial.println("[SENSOR] PMSA003i, BME680 y SCD41 apagados vía MOSFET.");
}

// ─────────────────────────────────────────────────────────────
//  CONEXIÓN WiFi (no bloqueante ante fallo, timeout de 15 s)
// ─────────────────────────────────────────────────────────────
bool connectToWiFi() {
  Serial.print("[RED][WiFi] Conectando");
  WiFi.begin(ssid, pass);

  const unsigned long wifiTimeout = 15000; // 15 segundos
  unsigned long startAttempt = millis();

  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - startAttempt >= wifiTimeout) {
      Serial.println("\n[RED][WiFi] Error: timeout de conexión (15 s). Continuando sin red.");
      logErrorSD("Error WiFi: timeout de conexion (15s)");
      return false; // No bloquea; el flujo continúa
    }
    delay(500);
    esp_task_wdt_reset();
    Serial.print(".");
  }

  Serial.println("\n[RED][WiFi] Conectado correctamente.");
  return true;
}

// ─────────────────────────────────────────────────────────────
//  MUESTREO DE SENSORES (12 x 5 s = 60 s)
// ─────────────────────────────────────────────────────────────
SensorAverages muestrearSensores() {
  SensorAverages avg = {0};
  float sumTemp = 0, sumHum  = 0, sumPres = 0;
  float sumDew  = 0, sumPM25 = 0;
  float sumCO2  = 0, sumLux  = 0;

  int countBME = 0, countPM = 0, countCO2 = 0, countLux = 0;

  Serial.printf("\n[MUESTREO] Iniciando campaña: %d muestras cada %d ms\n",
                NUM_SAMPLES, SAMPLE_INTERVAL_MS);

  for (int sample = 1; sample <= NUM_SAMPLES; sample++) {
    Serial.printf("\n--- Muestra %d/%d ---\n", sample, NUM_SAMPLES);
    esp_task_wdt_reset();

    // BME680
    if (bme.performReading()) {
      float t  = bme.temperature;
      float h  = bme.humidity;
      float p  = bme.pressure / 100.0f;
      float dp = calculateDewPoint(t, h);

      sumTemp += t;
      sumHum  += h;
      sumPres += p;
      sumDew  += dp;
      countBME++;

      Serial.printf("[SENSOR][BME680] T:%.2f°C H:%.2f%% P:%.2fhPa DP:%.2f°C\n", t, h, p, dp);
    } else {
      Serial.println("[SENSOR][BME680] Advertencia: lectura fallida en esta muestra.");
    }

    // PMSA003i (PM2.5)
    PM25_AQI_Data pmData;
    if (aqi.read(&pmData)) {
      sumPM25 += pmData.pm25_env;
      countPM++;
      Serial.printf("[SENSOR][PM2.5] %d µg/m³\n", pmData.pm25_env);
    } else {
      Serial.println("[SENSOR][PM2.5] Advertencia: lectura fallida en esta muestra.");
    }

    // SCD41 (CO2) — hasta 15 intentos con 200 ms entre ellos
    bool co2Ok = false;
    for (int attempt = 0; attempt < 15; attempt++) {
      if (scd41.readMeasurement()) {
        uint16_t co2 = scd41.getCO2();
        sumCO2 += co2;
        countCO2++;
        Serial.printf("[SENSOR][SCD41] CO2: %d ppm\n", co2);
        co2Ok = true;
        break;
      }
      delay(200);
    }
    if (!co2Ok) {
      Serial.println("[SENSOR][SCD41] Advertencia: lectura de CO2 fallida en esta muestra.");
    }

    // TSL2591 (lux)
    {
      uint32_t lum  = tsl.getFullLuminosity();
      uint16_t ir   = lum >> 16;
      uint16_t full = lum & 0xFFFF;
      float    lux  = tsl.calculateLux(full, ir);
      sumLux += lux;
      countLux++;
      Serial.printf("[SENSOR][TSL2591] Lux: %.2f\n", lux);
    }

    if (sample < NUM_SAMPLES) {
      for (int i = 0; i < SAMPLE_INTERVAL_MS / 1000; i++) {
        delay(1000);
        esp_task_wdt_reset();
      }
    }
  }

  Serial.println("\n[MUESTREO] Campaña completada. Calculando promedios...");

  avg.temp = (countBME > 0) ? sumTemp / countBME : 0;
  avg.hum  = (countBME > 0) ? sumHum  / countBME : 0;
  avg.pres = (countBME > 0) ? sumPres / countBME : 0;
  avg.dew  = (countBME > 0) ? sumDew  / countBME : 0;
  avg.pm25 = (countPM  > 0) ? sumPM25 / countPM  : 0;
  avg.co2  = (countCO2 > 0) ? sumCO2  / countCO2 : 0;
  avg.lux  = (countLux > 0) ? sumLux  / countLux : 0;

  avg.countBME = countBME;
  avg.countPM  = countPM;
  avg.countCO2 = countCO2;
  avg.countLux = countLux;

  Serial.println("\n=== PROMEDIOS CALCULADOS ===");
  Serial.printf("Temperatura:  %.2f °C  (%d muestras)\n", avg.temp, countBME);
  Serial.printf("Humedad:      %.2f %%  (%d muestras)\n", avg.hum,  countBME);
  Serial.printf("Presión:      %.2f hPa (%d muestras)\n", avg.pres, countBME);
  Serial.printf("Punto rocío:  %.2f °C  (%d muestras)\n", avg.dew,  countBME);
  Serial.printf("PM2.5:        %.2f µg/m³ (%d muestras)\n", avg.pm25, countPM);
  Serial.printf("CO2:          %.2f ppm (%d muestras)\n", avg.co2,  countCO2);
  Serial.printf("Lux:          %.2f lx  (%d muestras)\n", avg.lux,  countLux);

  if (countBME == 0)  Serial.println("[SENSOR][BME680] Error: ninguna muestra válida en esta campaña.");
  if (countPM  == 0)  Serial.println("[SENSOR][PM2.5] Error: ninguna muestra válida en esta campaña.");
  if (countCO2 == 0)  Serial.println("[SENSOR][SCD41] Error: ninguna muestra válida en esta campaña.");
  if (countLux == 0)  Serial.println("[SENSOR][TSL2591] Error: ninguna muestra válida en esta campaña.");

  return avg;
}

// ─────────────────────────────────────────────────────────────
//  GUARDAR PROMEDIOS EN SD (con flush)
// ─────────────────────────────────────────────────────────────
void guardarEnSD(const SensorAverages &avg) {
  if (!sdOk) {
    Serial.println("[SD] Error: tarjeta SD no disponible, se omite el guardado.");
    return;
  }

  DateTime now = rtcOk ? rtc.now() : DateTime((uint32_t)0);

  dataFile = SD.open("/datos.csv", FILE_APPEND);
  if (!dataFile) {
    Serial.println("[SD] Error al abrir el archivo CSV para escribir.");
    return;
  }

  dataFile.print(now.year());   dataFile.print("-");
  dataFile.print(now.month());  dataFile.print("-");
  dataFile.print(now.day());    dataFile.print(",");
  dataFile.print(now.hour());   dataFile.print(":");
  dataFile.print(now.minute()); dataFile.print(":");
  dataFile.print(now.second()); dataFile.print(",");
  dataFile.print(avg.temp, 2);  dataFile.print(",");
  dataFile.print(avg.hum,  2);  dataFile.print(",");
  dataFile.print(avg.pres, 2);  dataFile.print(",");
  dataFile.print(avg.dew,  2);  dataFile.print(",");
  dataFile.print(avg.pm25, 2);  dataFile.print(",");
  dataFile.print((int)avg.co2); dataFile.print(",");
  dataFile.print(avg.lux,  2);  dataFile.print(",");
  dataFile.print(avg.busVoltage, 3); dataFile.print(",");
  dataFile.print(avg.percent, 1);    dataFile.print(",");
  dataFile.print(avg.voltajePromedio, 3);   dataFile.print(",");
  dataFile.print(avg.corrientePromedio, 2); dataFile.print(",");
  dataFile.print(avg.consumoTotal, 4);      dataFile.print(",");
  dataFile.println(avg.bateriaPromedio, 1);

  dataFile.flush();
  dataFile.close();
  Serial.println("[SD] Promedios guardados y confirmados en disco (flush realizado).");
}

// ─────────────────────────────────────────────────────────────
//  LOG DE ERRORES EN SD
// ─────────────────────────────────────────────────────────────
void logErrorSD(const String &mensaje) {
  if (!sdOk) {
    Serial.println("[SD] Error: no se puede registrar el log, SD no disponible.");
    return;
  }

  File logFile = SD.open("/errores.csv", FILE_APPEND);
  if (!logFile) {
    Serial.println("[SD] Error al abrir el archivo de log de errores.");
    return;
  }

  logFile.print(timestampActual());
  logFile.print(",");
  logFile.println(mensaje);
  logFile.flush();
  logFile.close();

  Serial.printf("[SD] Log de error registrado: %s\n", mensaje.c_str());
}

String timestampActual() {
  if (!rtcOk) return String("sin-rtc");
  DateTime now = rtc.now();
  char buf[25];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
           now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second());
  return String(buf);
}

// ─────────────────────────────────────────────────────────────
//  BATERÍA (INA226)
// ─────────────────────────────────────────────────────────────
float leerVoltajeBateria() {
  return ina226.getBusVoltage_V() * volt_correction;
}

float calcularPorcentajeBateria(float voltaje) {
  float v = voltaje;
  if (v > v_max) v = v_max;
  if (v < v_min) v = v_min;

  float percent;
  if      (v >= 4.10) percent = 100;
  else if (v >= 4.00) percent = 90  + (v - 4.00) * 100;
  else if (v >= 3.90) percent = 80  + (v - 3.90) * 100;
  else if (v >= 3.80) percent = 65  + (v - 3.80) * 150;
  else if (v >= 3.70) percent = 45  + (v - 3.70) * 200;
  else if (v >= 3.60) percent = 25  + (v - 3.60) * 200;
  else if (v >= 3.50) percent = 10  + (v - 3.50) * 150;
  else if (v >= 3.40) percent = 5   + (v - 3.40) * 50;
  else                percent = (v - v_min) / (3.40f - v_min) * 5;

  if (percent < 0)   percent = 0;
  if (percent > 100) percent = 100;
  return percent;
}

// ─────────────────────────────────────────────────────────────
//  PUBLICACIÓN MQTT (conecta WiFi + MQTT, publica si hay conexión)
// ─────────────────────────────────────────────────────────────
void publicarMQTT(SensorAverages &avg) {
  wifiOk = connectToWiFi();

  if (!wifiOk) {
    Serial.println("[RED] Sin conexión WiFi. Se omite la publicación de todos los feeds.");
    g_txPicoValido = false;
    return;
  }

  bool mqttOk = MQTT_connect();

  if (!mqttOk) {
    Serial.println("[RED][MQTT] Error: no conectado. Se omite la publicación de todos los feeds.");
    logErrorSD("Error MQTT: no se pudo conectar tras 3 intentos");
    g_txPicoValido = false;
    return;
  }

  // ── PASO 2b: Punto de medición 2/3 -> "Pico de transmisión"
  //    (radio y MQTT activos, justo antes de publicar) ──
  g_vTxPico = leerVoltajeBateria();
  g_iTxPico = ina226.getCurrent_mA();
  g_txPicoValido = true;
  Serial.printf("[INA226][PICO TRANSMISION] V:%.3f V  I:%.2f mA\n", g_vTxPico, g_iTxPico);

  publishData(temperatureFeed,     avg.temp);
  publishData(humidityFeed,        avg.hum);
  publishData(pressureFeed,        avg.pres);
  publishData(dewPointFeed,        avg.dew);
  publishData(particles_25um_feed, (int)avg.pm25);
  publishData(co2Feed,             (int)avg.co2);
  publishData(luxFeed,             avg.lux);

  int aqiPM25 = calculateAQIPM25((int)avg.pm25);
  int aqiCO2  = calculateAQICO2((int)avg.co2);
  publishData(aqiPM25Feed, aqiPM25);
  publishData(aqiCO2Feed,  aqiCO2);

  if (bootCount % 5 == 0) readGPSData();

  Serial.println("[RED][MQTT] Publicación completada. Esperando confirmación de envío (5 s)...");
  mqtt.processPackets(5000);
  esp_task_wdt_reset();
  Serial.println("[RED][MQTT] Tiempo de espera de transmisión finalizado.");
}

// ─────────────────────────────────────────────────────────────
//  PUBLICACIÓN DE PROMEDIOS (solo voltaje y batería promedio)
// ─────────────────────────────────────────────────────────────
void publicarPromedios(float voltajeProm, float bateriaProm) {
  Serial.println("\n[RED] Publicando promedios finales (voltaje y batería) al dashboard...");

  bool wifiOk2 = connectToWiFi();
  if (!wifiOk2) {
    Serial.println("[RED] Sin conexión WiFi. Se omite la publicación de los promedios.");
    logErrorSD("Error WiFi: no se pudo publicar los promedios finales");
    return;
  }

  if (!MQTT_connect()) {
    Serial.println("[RED][MQTT] Error: no se pudo conectar para publicar los promedios.");
    logErrorSD("Error MQTT: no se pudo publicar los promedios finales");
    return;
  }

  publishData(batteryVoltageFeed, voltajeProm);
  publishData(batteryPercentFeed, bateriaProm);

  Serial.println("[RED][MQTT] Esperando confirmación de envío de promedios (3 s)...");
  mqtt.processPackets(3000);
  esp_task_wdt_reset();
  Serial.println("[RED][MQTT] Promedios publicados correctamente.");
}

// ─────────────────────────────────────────────────────────────
//  GPS (con timeout, no bloquea indefinidamente)
// ─────────────────────────────────────────────────────────────
void readGPSData() {
  Serial.println("[SENSOR][GPS] Esperando señal...");
  unsigned long start = millis();
  bool fixObtenido = false;

  while (millis() - start < GPS_TIMEOUT_MS) {
    esp_task_wdt_reset();
    while (serialgps.available()) {
      int c = serialgps.read();
      if (gps.encode(c)) {
        float lat, lon;
        gps.f_get_position(&lat, &lon);
        String gpsData = String("{\"lat\":") + String(lat, 6) +
                         ",\"lon\":"         + String(lon, 6) + "}";
        Serial.print("[SENSOR][GPS] Fix obtenido -> ");
        Serial.println(gpsData);
        publishGPSData(gpsData);
        fixObtenido = true;
        break;
      }
    }
    if (fixObtenido) break;
    delay(50);
  }

  if (!fixObtenido) {
    Serial.println("[SENSOR][GPS] Advertencia: timeout, no se obtuvo señal GPS válida.");
    logErrorSD("Error GPS: timeout sin fix de posicion");
  }
}

// ─────────────────────────────────────────────────────────────
//  CÁLCULOS AUXILIARES
// ─────────────────────────────────────────────────────────────
float calculateDewPoint(float temperature, float humidity) {
  const float a = 17.27f;
  const float b = 237.7f;
  float alpha = ((a * temperature) / (b + temperature)) + log(humidity / 100.0f);
  return (b * alpha) / (a - alpha);
}

int calculateAQIPM25(int pm25) {
  if      (pm25 > 250) return 300;
  else if (pm25 > 150) return 200;
  else if (pm25 > 55)  return 150;
  else if (pm25 > 35)  return 100;
  else if (pm25 > 12)  return 50;
  else                 return 0;
}

int calculateAQICO2(int co2) {
  if      (co2 > 10000) return 300;
  else if (co2 > 5000)  return 200;
  else if (co2 > 2000)  return 150;
  else if (co2 > 1000)  return 100;
  else                  return 50;
}

// ─────────────────────────────────────────────────────────────
//  PUBLICACIÓN MQTT (feeds individuales)
// ─────────────────────────────────────────────────────────────
void publishData(Adafruit_MQTT_Publish &feed, float value) {
  if (!feed.publish(value)) {
    Serial.println("[RED][MQTT] Error al enviar datos de un feed.");
  }
}

void publishGPSData(String gpsData) {
  if (!gpsFeed.publish(gpsData.c_str())) {
    Serial.println("[RED][MQTT] Error al enviar datos GPS.");
  }
}

bool MQTT_connect() {
  for (int i = 0; i < 3; i++) {
    if (mqtt.connected()) return true;
    Serial.print("[RED][MQTT] Conectando... ");
    int8_t ret = mqtt.connect();
    if (ret == 0) {
      Serial.println("¡Conectado!");
      return true;
    } else {
      Serial.print("Fallo: ");
      Serial.println(mqtt.connectErrorString(ret));
      esp_task_wdt_reset();
      delay(2000);
    }
  }
  Serial.println("[RED][MQTT] Error: no se pudo conectar tras 3 intentos.");
  return false;
}
