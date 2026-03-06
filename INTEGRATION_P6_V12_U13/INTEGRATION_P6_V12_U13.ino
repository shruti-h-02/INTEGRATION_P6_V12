#include <HardwareSerial.h>
#include "FS.h"
#include "SD.h"
#include "SPI.h"
#include <Arduino.h>
#include "driver/ledc.h"  // For ESP32 PWM control
#include <Adafruit_NeoPixel.h>
#include "esp_task_wdt.h"
#include <time.h>
#include "esp_ota_ops.h"
#include <Update.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <sys/time.h>
#define PWR 35
#define EC200Reset 38
#define SD_MOSI 41
#define SD_MISO 40
#define SD_SCLK 39
#define SD_CS 42
/*Define pin for WS2812B*/
#define WS2812B_PIN 16
#define NUM_LEDS 1
/*Create an instance for WS2812B*/
Adafruit_NeoPixel ws2812b(NUM_LEDS, WS2812B_PIN, NEO_GRB + NEO_KHZ800);
/*Define pins for the 74HC595*/
#define SER_PIN 13                 // SER - Data input
#define SRCLK_PIN 44               // SRCLK - Clock pin
#define RCLK_PIN 43                // RCLK - Latch pin
#define OPEN_CIRCUIT_VOLTAGE 0.03  // Voltage near zero indicates an open circuit

#define DEBUG 1  // set 0 to disable debug

#if DEBUG
#define DBG_PRINT(x) Serial.print(x)
#define DBG_PRINTLN(x) Serial.println(x)
#define DBG_PRINTF(fmt, ...) \
  do { \
    if (DEBUG) Serial.printf((fmt), ##__VA_ARGS__); \
  } while (0)
#else
#define DBG_PRINT(x)
#define DBG_PRINTLN(x)
#define DBG_PRINTF(fmt, ...)
#endif

#define BUF_SIZE_1 1024UL
#define MAX_OTA_RETRIES 2  // changed from 5 to 2

/* ================= ADC CONFIG ================= */
#define ADC_MAX 4095
#define ADC_VREF_mV 3300.0
#define DIV_FACTOR 11.0

/* ================= BATTERY CONFIG ================= */
#define BAT_CAPACITY_AH 35.0
#define FULL_VOLTAGE 12.6
#define EMPTY_VOLTAGE 8.5

#define OVER_CURRENT_A 8.0
#define UNDER_VOLTAGE_V 8.9

#define ADC_SAMPLES 25
#define ADC_SAMPLE_DELAY 10  // ms

#define FAULT_NONE 0
#define FAULT_NTC (1 << 0)    // 0x01
#define FAULT_TEC (1 << 1)    // 0x02
#define FAULT_HSFAN (1 << 2)  // 0x04
#define FAULT_CSFAN (1 << 3)  // 0x08
#define OTAUPDATE_AVAILABE_TIMETHERSHOLD (1UL * 60UL * 60UL * 1000UL)
#define OCV_SOC_UPDATE_INTERVAL_MS   (2UL * 60UL * 1000UL)


String UNIT_ID = "8dc443aebaa0f8761ba78440ad2fc2ce";  //UNIT_ID unit 17
HardwareSerial EC200U(1);                             // Create a HardwareSerial object for UART communication with EC200U
const gpio_num_t LED_PIN = GPIO_NUM_48;               // Pin no 48
const gpio_num_t BUTTON_SW = GPIO_NUM_10;             // Pin no 10
const gpio_num_t BUZZER_PIN = GPIO_NUM_5;             // Pin no 5
const gpio_num_t BATT_VSNS = GPIO_NUM_4;              // Pin no 4
const gpio_num_t BATT_ISNS = GPIO_NUM_2;
const gpio_num_t HS_FAN = GPIO_NUM_7;         // Pin no 7
const gpio_num_t CS_FAN = GPIO_NUM_21;        // Pin no 21
const gpio_num_t LID = GPIO_NUM_46;           // Pin no 46
const gpio_num_t HSFAN_ISNS = GPIO_NUM_15;    // Pin no 15
const gpio_num_t CSFAN_ISNS = GPIO_NUM_14;    // Pin no 14
const gpio_num_t TEC_ISNS = GPIO_NUM_6;       // Pin no 6
const gpio_num_t TEC_COLD_CTRL = GPIO_NUM_1;  // Pin no 1
const gpio_num_t RX_PIN = GPIO_NUM_18;
const gpio_num_t TX_PIN = GPIO_NUM_17;
const gpio_num_t COLDSINK_TEMP = GPIO_NUM_3;  //flask temperature_1
const gpio_num_t HEATSINK_TEMP = GPIO_NUM_9;  // Heat sink temperature
const gpio_num_t FLASKTOP_TEMP = GPIO_NUM_11;
const gpio_num_t FLASKBOTTOM_TEMP = GPIO_NUM_12;
const gpio_num_t PCB_TEMP = GPIO_NUM_8;  //onboard ambient temperature
const gpio_num_t CHARGER_DOCK = GPIO_NUM_45;
const int HS_FAN_Channel = 1;  // Channel 1
const int TEC_Channel = 3;
const int CS_FAN_Channel = 0;  // Channel 0
const int resolution = 12;     // Maximum resolution supported by ESP32 LEDC is 12 bits
int HS_dutyCycle = 3900;       // Hot fan Duty cycle
int CS_dutyCycle = 3900;       // Cold fan Duty cycle
int TEC_dutyCycle = 1000;
// --- PWM Config ---
const int PWM_FREQ = 5000;
const int PWM_RESOLUTION = 12;
const int PWM_MAX_DUTY = 4095;
const int PWM_PERIOD_US = 200;
int LID_Count = 0;
unsigned long lidLowStartTime = 0;
bool lidWasLow = true;
String receivedData = "";
int HS_count;
int CS_count;
int fault;
const int BUZZER_channel = 4;
volatile bool buttonPressed = false;  // Flag to indicate button press
bool deviceActive = true;             // Flag to indicate if device is on

String latitude = "";
String longitude = "";
// Threshold voltage for open circuit detection (in volts)
bool conditionMet[5] = { false, false, false, false, false };  // Track if condition has been executed
int led_count = 0;
// Constants
const float ADC_REF_VOLTAGE = 3.3;  // Reference voltage in volts
const int ADC_RESOLUTION = 4095;    // 12-bit ADC
const float HSFAN_RSENSE = 0.05;    // Hot-side Rsense value in ohms
const float TEC_RSENSE = 0.005;
const float CSFAN_RSENSE = 0.3;  // Cold-side Rsense value in ohms
const float INA_GAIN = 100.0;    // INA181A3 Gain
hw_timer_t* timer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool sampleNow = false;
const float alpha = 0.1;  // EMA smoothing factor
float TEC_ISNS_current;
float HSFAN_ISNS_current;
float CSFAN_ISNS_current;
bool TEC_Status;
bool HS_FAN_Status;
bool CS_FAN_Status;
//therminstor
const int THERMISTOR_PIN[5] = { PCB_TEMP, COLDSINK_TEMP, HEATSINK_TEMP, FLASKTOP_TEMP, FLASKBOTTOM_TEMP };
const float vRef = 3.3;        // Reference voltage
const uint16_t adcMax = 4095;  // Max ADC value (12-bit ADC)
const float rFixed = 10000.0;  // Fixed resistor value in ohms (10k)
const float beta = 3977.0;     // Beta parameter of the NTC thermistor
const float r0 = 10000.0;      // Resistance at reference temperature (10k ohms)
const float t0 = 296.15;       // Reference temperature in Kelvin (4°C)
uint16_t adcValue[5];
float ntcResistance[5];
float temperatureCelsius[5];
float FinalFlaskAvgTemp = 8;
float Initial_FinalFlaskAvgTemp = 7.5;
// Define the reference temperature
const float referenceTemp = 1.0;
const float MAX_TEMP = 4.0;
const int HotSinkCutOffTemp = 60;
const int HotSinkRecoverTemp = 50;
bool HotSinkFanFlag = false;
unsigned long timestamp;
float Flask_avg_temp;
float HSFAN_Dutycycle, CSFAN_Dutycycle, TEC_Dutycycle;
int PI_STATE = 1;
float intitial_temp = 4.5;
float stop_temp = 2;
float reinitial_temp = 2.5;
const float Vref = 3.3;     // Reference voltage for ADC (3.3V)
const int ADC_Max = 4095;   // 12-bit ADC max value
const float Gain = 10.0;    // Assume a gain of 10 for the op-amp circuit (adjust as needed)
const float Rsense = 1.01;  // Current sense resistor value in ohms (adjust based on your design)
// LED pattern to display (5 LEDs, MSB unused)
int indici = 0;
File myFile;
long Locationtimer = 0;
int GPS_flag = 0;
unsigned long BuzzerTimer = 0;
unsigned long OTA_Initiate_Time = 0;
bool otaInitiateFlag = false;

unsigned long previousLogTime = 0;          // Store the last log timestamp
const unsigned long logInterval_S = 10000;  // Log interval in milliseconds (10 seconds)
const unsigned long logInterval_A = 5000;
int Charger_Connected = 0;
int signal_flag = 0;  // 0 = Weak Signal, 1 = Strong Signal
const char* filename_1 = "/file_1_V1.csv";
const char* filename_2 = "/file_2_V1.csv";
const char* progressFileName_1 = "/progress_1_V1.txt";
const char* progressFileName_2 = "/progress_2_V1.txt";
int network_stage = 1;

double longDecimal;
double latDecimal;

unsigned long lastSyncTime = 0;    // Stores last EC200U sync time
time_t currentEpoch = 0;           // Current epoch time
unsigned long lastMillis = 0;      // Stores last millis() count
unsigned long LastMillis_GPS = 0;  //Check GPS

bool gpsFixAvailable = false;
uint32_t lastGPSReadTime = 0;

bool sensorFaultFlag[5] = { 0 };  // Per-sensor fault flags
uint8_t FAULT_FLAG = 0;           // Global fault flag

/* ================= GLOBAL STATE ================= */
float gCurrent = 0.0;
float gVoltage = 0.0;
float gSOC = 100.0;

bool faultActive = false;
bool faultOC = false;
bool faultUV = false;

bool batteryPresent = false;
bool lastBatteryPresent = false;

bool loadRequest = true;  // User intent
unsigned long bootMs;

/* ================= RTOS ================= */
SemaphoreHandle_t dataMutex;

/* ================= CALIBRATION ================= */
Preferences prefs;

// Current calibration
float I_A = 0, I_B = 0;
bool I_cal = false;

// Voltage calibration
float V_A = 0, V_B = 0;
bool V_cal = false;

uint8_t FAULT_CODE = FAULT_NONE;

bool gOtanotAvailable_b = 0;
bool gLowerSocCheckMeet_b=0;
static uint32_t lastOCVUpdate = 0;
bool TEC_OCV_Pause = false;

// OTA Globals
String deploymentId = "";
String assetUrl = "";
bool otaError = false;

enum SystemState {
  STATE_INIT,
  STATE_INITIAL_COMPLETE,
  STATE_LOW_BATTERY,
  STATE_LID_OPEN,
  STATE_DISCHARGE,
  STATE_FAULT,
  STATE_IDLE,
  STATE_CHARGING,
  STATE_FOTA
};

SystemState previousState;

volatile bool OTA_START_FLAG = 0;

enum SystemState_Init {
  STATE_INIT_INITIATE,
  STATE_INIT_PROCESS,
  STATE_INIT_COMPLETE
};

const char* stateNames[] = {
  "INIT", "INITIAL_COMPLETE", "LOW_BATTERY", "LID_OPEN", "DISCHARGE", "FAULT", "IDLE", "CHARGING", "STATE_FOTA"
};

SystemState currentState = STATE_INIT;
SystemState_Init currentState_Init = STATE_INIT_INITIATE;
SystemState lastState = STATE_INIT;
unsigned long stateEntryTime = 0;

void logStateChange(SystemState newState);  // Forward declaration

unsigned long gfotaDelay_ul = 0;


// ==================== CERT ====================
const char anedya_root_cert[] PROGMEM = R"(
-----BEGIN CERTIFICATE-----
MIICDDCCAbOgAwIBAgITQxd3Dqj4u/74GrImxc0M4EbUvDAKBggqhkjOPQQDAjBL
MQswCQYDVQQGEwJJTjEQMA4GA1UECBMHR3VqYXJhdDEPMA0GA1UEChMGQW5lZHlh
MRkwFwYDVQQDExBBbmVkeWEgUm9vdCBDQSAzMB4XDTI0MDEwMTAwMDAwMFoXDTQz
MTIzMTIzNTk1OVowSzELMAkGA1UEBhMCSU4xEDAOBgNVBAgTB0d1amFyYXQxDzAN
BgNVBAoTBkFuZWR5YTEZMBcGA1UEAxMQQW5lZHlhIFJvb3QgQ0EgMzBZMBMGByqG
SM49AgEGCCqGSM49AwEHA0IABKsxf0vpbjShIOIGweak0/meIYS0AmXaujinCjFk
BFShcaf2MdMeYBPPFwz4p5I8KOCopgshSTUFRCXiiKwgYPKjdjB0MA8GA1UdEwEB
/wQFMAMBAf8wHQYDVR0OBBYEFNz1PBRXdRsYQNVsd3eYVNdRDcH4MB8GA1UdIwQY
MBaAFNz1PBRXdRsYQNVsd3eYVNdRDcH4MA4GA1UdDwEB/wQEAwIBhjARBgNVHSAE
CjAIMAYGBFUdIAAwCgYIKoZIzj0EAwIDRwAwRAIgR/rWSG8+L4XtFLces0JYS7bY
5NH1diiFk54/E5xmSaICIEYYbhvjrdR0GVLjoay6gFspiRZ7GtDDr9xF91WbsK0P
-----END CERTIFICATE-----
)";



// Task handles
TaskHandle_t SDCardTaskHandle = NULL;
// Constants
// const char* progressFileName = "/progress_2.txt";
// const char* dataFileName = "/data_logging_03.csv";
const int rowsToSend = 200;
const int intervalMinutes = 5;
// Function to send an AT command and wait for a specific response
bool sendATCommandWithResponse(String command, String expectedResponse, int timeout = 5000, int maxRetries = 5) {
  for (int attempt = 1; attempt <= maxRetries; attempt++) {
    // DBG_PRINTLN("Sending command: " + command + " (Attempt " + String(attempt) + ")");
    EC200U.println(command);  // Send the AT command
    unsigned long startTime = millis();
    while (millis() - startTime < timeout) {
      if (EC200U.available()) {
        String response = EC200U.readString();
        DBG_PRINTLN("Response: " + response);
        if (response.indexOf(expectedResponse) != -1) {
          // DBG_PRINTLN("Expected response received.");
          return true;  // Expected response received
        }
      }
    }
    // DBG_PRINTLN("Expected response not received. Retrying...");
  }
  // DBG_PRINTLN("AT command failed after max retries. Restarting ESP32...");
  // delay(1000);

  // ESP.restart();   // Reset ESP32
   return false;  // All retries failed
}

String sendAT(String cmd, uint32_t timeout = 2000) {
  EC200U.println(cmd);
  String resp = "";
  uint32_t start = millis();
  while (millis() - start < timeout) {
    while (EC200U.available()) {
      resp += (char)EC200U.read();
    }
  }
  Serial.println("> " + cmd);
  Serial.println("< " + resp);

  // Simple error detection
  // if (resp.indexOf("ERROR") != -1 || resp.length() == 0) {
  //   //otaError = true;
  //   Serial.println("❌ AT command failed, restarting OTA flow...");
  // }
  return resp;
}

String sendAT_OTA(String cmd, uint32_t timeout = 2000) {
  EC200U.println(cmd);
  String resp = "";
  uint32_t start = millis();
  while (millis() - start < timeout) {
    while (EC200U.available()) {
      resp += (char)EC200U.read();
    }
  }
  Serial.println("> " + cmd);
  Serial.println("< " + resp);

  // Simple error detection
  if (resp.indexOf("ERROR") != -1 || resp.length() == 0) {
    otaError = true;
    gOtanotAvailable_b = 0;
    Serial.println("❌ AT command failed, restarting OTA flow...");
  }
  return resp;
}


String readEC200UResponse(uint32_t timeout = 1000) {
  String response = "";
  unsigned long start = millis();
  while (millis() - start < timeout) {
    while (EC200U.available()) {
      char c = EC200U.read();
      response += c;
    }
    delay(1);
  }
  return response;
}

void setSystemTime(uint32_t epoch) {
  struct timeval tv;
  tv.tv_sec = epoch;  // seconds
  tv.tv_usec = 0;     // microseconds

  settimeofday(&tv, NULL);
}

// ==================== EC200U SETUP ====================
void uploadCertificate() {
  Serial.println("=== Uploading certificate to EC200U ===");
  String resp = sendAT("AT+QFOPEN=\"anedyaecc_crt.pem\",1", 2000);
  int handle = -1;
  int idx = resp.indexOf(":");
  if (idx != -1) handle = resp.substring(idx + 1).toInt();
  if (handle < 0) {
    Serial.println("❌ Failed to open file for cert");
    return;
  }
  int certLen = strlen(anedya_root_cert);
  sendAT("AT+QFWRITE=" + String(handle) + "," + String(certLen), 1000);
  EC200U.print(anedya_root_cert);
  delay(2000);
  sendAT("AT+QFCLOSE=" + String(handle));
  sendAT("AT+QFLST");
  sendAT("AT+QSSLCFG=\"cacert\",1,\"UFS:anedyaecc_crt.pem\"");
}



// Function to send JSON data to the EC200U module with retry mechanism
void sendJsonData(String jsonData) {
  esp_task_wdt_reset();
  const int maxRetries = 5;  // Maximum number of retries
  int retryCount = 0;
  while (retryCount < maxRetries) {
    // Calculate the payload size
    int payloadSize = jsonData.length();
    // Send HTTP POST command with the payload size
    String postCommand = "AT+QHTTPPOST=" + String(payloadSize) + ",10,10";
    if (sendATCommandWithResponse(postCommand, "CONNECT", 4000)) {
      esp_task_wdt_reset();
      EC200U.print(jsonData);
      // Wait for HTTP POST response
      unsigned long startTime = millis();
      while (millis() - startTime < 5000) {  // 10 seconds timeout
        if (EC200U.available()) {
          esp_task_wdt_reset();
          String response = EC200U.readString();
          DBG_PRINTLN("HTTP Response: " + response);
          // Check for successful response
          if (response.indexOf("+QHTTPPOST: 0,200") != -1) {
            DBG_PRINTLN("Data sent successfully.");
            return;  // Exit the function on success
          }
          // Check for failure response
          if (response.indexOf("+QHTTPPOST: 0,400") != -1) {
            retryCount++;
            break;  // Exit inner loop and retry
          }
        }
      }
    } else {
    }
    retryCount++;
  }
}


// Function to read the last saved row number
int getLastSavedRow(const char* progressFileName) {
  if (SD.exists(progressFileName)) {
    File file = SD.open(progressFileName, FILE_READ);
    if (file) {
      int lastRow = file.parseInt();
      file.close();
      return lastRow;
    }
  }
  return 0;  // Default to the first row if the file doesn't exist
}
// Function to save the last processed row number
void saveLastProcessedRow(int row, const char* progressFileName) {
  File file = SD.open(progressFileName, FILE_WRITE);
  if (file) {
    file.println(row);
    file.close();
  } else {
    DBG_PRINTLN("Failed to save progress.");
  }
}

void read_send_data(const char* filename) {
  int currentRow = 1;
  if (network_stage == 1) {
    currentRow = getLastSavedRow(progressFileName_1);
  } else if (network_stage == 2) {
    currentRow = getLastSavedRow(progressFileName_2);
  }

  // Serial.println("Resuming from row: " + String(currentRow));
  while (1) {

    if (currentState == STATE_FOTA || OTA_START_FLAG == 1) {
      Serial.println("SD Task exiting (read_send_data)");
      SDCardTaskHandle = NULL;
      vTaskDelete(NULL);
    }

    esp_task_wdt_reset();  // Reset the watchdog timer periodically
    File file = SD.open(filename, FILE_READ);
    if (!file) {
      Serial.println("Failed to open data file.");
      vTaskDelay(pdMS_TO_TICKS(intervalMinutes * 60000));  // Wait 10 minutes before retrying
      continue;
    }
    // Skip rows up to the currentRow
    int skippedRows = 0;
    while (skippedRows < currentRow && file.available()) {
      file.readStringUntil('\n');
      skippedRows++;
    }
    char lineBuffer[512];  // Buffer to hold one line of CSV
    int rowsSent = 0;
    String jsonData = "{\"data\":[";  // Initialize JSON data array
    int rowCount = 0;                 // Counter for rows accumulated
    Serial.println(currentRow);
    // Inside the while(file.available() && rowsSent < rowsToSend) loop
    while (file.available() && rowsSent < rowsToSend && currentState != STATE_FOTA) {
      esp_task_wdt_reset();
      GPS_flag = 0;
      int bytesRead = file.readBytesUntil('\n', lineBuffer, sizeof(lineBuffer) - 1);
      lineBuffer[bytesRead] = '\0';  // Null-terminate the string

      // Initialize variables with NaN
      long Timestamp = 0;
      float Fault = NAN, SOC = NAN, Batt_voltage = NAN, Batt_Current = NAN, TEC_ISNS = NAN;
      float HSFAN_ISNS = NAN, CSFAN_ISNS = NAN, PCB_Temperature = NAN;
      float Flask_top_Temperature = NAN, Heat_sink_Temperature = NAN;
      float Cold_sink_Temperature = NAN, Flask_down_Temperature = NAN;
      float Flask_avg_Temperature = NAN, TEC_Status = NAN;
      float HS_FAN_Status = NAN, CS_FAN_Status = NAN, TEC_Dutycycle = NAN;
      float HS_FAN_Dutycycle = NAN, CS_FAN_Dutycycle = NAN;
      double lat = NAN, longu = NAN;

      // Parse CSV line
      sscanf(
        lineBuffer,
        "%ld,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%lf,%lf",
        &Timestamp, &Fault, &SOC, &Batt_voltage, &Batt_Current, &TEC_ISNS, &HSFAN_ISNS, &CSFAN_ISNS,
        &PCB_Temperature, &Flask_top_Temperature, &Heat_sink_Temperature,
        &Cold_sink_Temperature, &Flask_down_Temperature, &Flask_avg_Temperature,
        &TEC_Status, &HS_FAN_Status, &CS_FAN_Status,
        &TEC_Dutycycle, &HS_FAN_Dutycycle, &CS_FAN_Dutycycle, &lat, &longu);

      // Construct JSON string dynamically, only including non-empty values
      if (rowCount > 0 && rowsSent < rowsToSend - 1) {
        jsonData += ",";
      }
      jsonData += "{";
      if (Timestamp != 0) {
        jsonData += "\"variable\":\"timestamp\",\"value\":" + String(Timestamp) + ",\"timestamp\":" + String(Timestamp) + "000}";
      }
      if (!isnan(Fault)) jsonData += ",{\"variable\":\"Fault\",\"value\":" + String(Fault) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(SOC)) jsonData += ",{\"variable\":\"SOC\",\"value\":" + String(SOC) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Batt_voltage)) jsonData += ",{\"variable\":\"BATTVOLT\",\"value\":" + String(Batt_voltage) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Batt_Current)) jsonData += ",{\"variable\":\"BATTERYCURRENT\",\"value\":" + String(Batt_Current) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(TEC_ISNS)) jsonData += ",{\"variable\":\"tecCurrent\",\"value\":" + String(TEC_ISNS) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(HSFAN_ISNS)) jsonData += ",{\"variable\":\"HSFANCurrent\",\"value\":" + String(HSFAN_ISNS) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(CSFAN_ISNS)) jsonData += ",{\"variable\":\"CSFANCurrent\",\"value\":" + String(CSFAN_ISNS) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(PCB_Temperature)) jsonData += ",{\"variable\":\"PCBTemp\",\"value\":" + String(PCB_Temperature) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Flask_top_Temperature)) jsonData += ",{\"variable\":\"FlaskTopTemp\",\"value\":" + String(Flask_top_Temperature) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Heat_sink_Temperature)) jsonData += ",{\"variable\":\"HeatSinkTemp\",\"value\":" + String(Heat_sink_Temperature) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Cold_sink_Temperature)) jsonData += ",{\"variable\":\"ColdSinkTemp\",\"value\":" + String(Cold_sink_Temperature) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Flask_down_Temperature)) jsonData += ",{\"variable\":\"FlaskDowmTemp\",\"value\":" + String(Flask_down_Temperature) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(Flask_avg_Temperature)) jsonData += ",{\"variable\":\"FlaskAvgTemp\",\"value\":" + String(Flask_avg_Temperature) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(TEC_Status)) jsonData += ",{\"variable\":\"TECstatus\",\"value\":" + String(TEC_Status) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(HS_FAN_Status)) jsonData += ",{\"variable\":\"HSFANstatus\",\"value\":" + String(HS_FAN_Status) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(CS_FAN_Status)) jsonData += ",{\"variable\":\"CSFANstatus\",\"value\":" + String(CS_FAN_Status) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(TEC_Dutycycle)) jsonData += ",{\"variable\":\"TECdutycycle\",\"value\":" + String(TEC_Dutycycle) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(HS_FAN_Dutycycle)) jsonData += ",{\"variable\":\"HSFANdutycycle\",\"value\":" + String(HS_FAN_Dutycycle) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(CS_FAN_Dutycycle)) jsonData += ",{\"variable\":\"CSFANdutycycle\",\"value\":" + String(CS_FAN_Dutycycle) + ",\"timestamp\":" + String(Timestamp) + "000}";
      if (!isnan(lat) && !isnan(longu)) {
        jsonData += ",{\"variable\":\"location\",\"value\":{\"lat\":" + String(lat, 6) + ",\"long\":" + String(longu, 6) + "},\"timestamp\":" + String(Timestamp) + "000}";
      }

      rowCount++;
      currentRow++;
      rowsSent++;

      Serial.print("currentRow: ");
      Serial.println(currentRow);
      esp_task_wdt_reset();

      if (rowCount >= 5) {
        jsonData += "]}";  // Close the JSON array
        sendJsonData(jsonData);
        Serial.println(jsonData);
        //location_f();
        rowCount = 0;
        jsonData = "{\"data\":[";        // Reset for next batch
        vTaskDelay(pdMS_TO_TICKS(100));  // Small delay
      }

      // Save progress
      if (network_stage == 1) {
        saveLastProcessedRow(currentRow, progressFileName_1);
      } else if (network_stage == 2) {
        saveLastProcessedRow(currentRow, progressFileName_2);
      }
    }

    esp_task_wdt_reset();
    file.close();
    if (network_stage == 1) {
      saveLastProcessedRow(currentRow, progressFileName_1);
    } else if (network_stage == 2) {
      saveLastProcessedRow(currentRow, progressFileName_2);
    }
    Serial.println("Sent " + String(rowsSent) + " rows. Pausing for 10 minutes.");
    device_status();
    //enterPSMMode();
    if (currentState == STATE_IDLE) {
      static uint32_t lOTAUpdateAvailableCheckTime_u32 = 0;
      if ((millis() - lOTAUpdateAvailableCheckTime_u32) >= OTAUPDATE_AVAILABE_TIMETHERSHOLD) {
        lOTAUpdateAvailableCheckTime_u32 = millis();  // Reset timer

        if (OTA_Initiat_Start()) {
          // OTA started
        }
      }
    }
    GPS_flag = 1;
    vTaskDelay(pdMS_TO_TICKS(intervalMinutes * 60000));  // Wait for 10 minutes
    Serial.println(currentState);

    esp_task_wdt_reset();
    GPS_flag = 0;
    //wakeUpFromPSM();
    sendATCommandWithResponse("AT+QHTTPCFG=\"url\",\"https://device.ap-in-1.anedya.io/v1/submitData\"", "OK");
    syncTimeFromEC200U();
    Serial.println("Resuming data transmission...");
    break;
  }
}

void device_status() {
  String jsonData = "{\"data\":[";  // Initialize JSON data array
  sendATCommandWithResponse("AT+QHTTPCFG=\"url\",\"https://device.ap-in-1.anedya.io/v1/heartbeat\"", "OK");
  jsonData += "{";
  jsonData += "\"variable\":\"timestamp\",\"value\":" + String(time(NULL)) + ",\"timestamp\":" + String(time(NULL)) + "000}";
  jsonData += "]}";  // Close the JSON array
  sendJsonData(jsonData);
  DBG_PRINTLN(jsonData);
  //sendATCommandWithResponse("AT+QHTTPCFG=\"url\",\"https://device.ap-in-1.anedya.io/v1/submitData\"", "OK");
}

void extractsigstrength(String response) {
  int rssi = -1;  // Default invalid value

  int start = response.indexOf("+CSQ:") + 6;
  int end = response.indexOf(",", start);
  if (start != -1 && end != -1) {
    String rssiStr = response.substring(start, end);
    rssi = rssiStr.toInt();  // Convert to integer

    DBG_PRINT("Extracted Signal Strength (RSSI): ");
    DBG_PRINTLN(rssi);

    // Update signal_flag based on RSSI
    if (rssi >= 10) {
      signal_flag = 1;  // Strong Signal
    } else {
      signal_flag = 0;  // Weak Signal
    }
    DBG_PRINTLN(signal_flag);
  } else {
    DBG_PRINTLN("Failed to extract signal strength.");
  }
}

void signal_strength_check() {
  EC200U.println("AT+CSQ");  // Send command to EC200U
  delay(100);
  esp_task_wdt_reset();

  if (EC200U.available()) {
    while (EC200U.available()) {
      esp_task_wdt_reset();
      String response = EC200U.readString();
      DBG_PRINTLN("Response: " + response);

      if (response.indexOf("OK") != -1)  //  
       {
        extractsigstrength(response);
        DBG_PRINTLN("pass");
      }
    }
  }
}

// FreeRTOS task to read data from the SD card and upload it
void SDCardTask(void* pvParameters) {

  while (true) {
    if (currentState == STATE_FOTA || OTA_START_FLAG == 1) {
      Serial.println("SD Task exiting (main)");
      SDCardTaskHandle = NULL;
      vTaskDelete(NULL);
    }
    esp_task_wdt_reset();
    if ((currentState_Init == STATE_INIT_COMPLETE)) {
      esp_task_wdt_reset();
      esp_task_wdt_add(NULL);
      if (currentState != STATE_FOTA) {
        signal_strength_check();
      }

      if (Charger_Connected == 0 && signal_flag == 1) {
        network_stage = 1;
        read_send_data(filename_1);
      }

      else if (Charger_Connected == 1 && signal_flag == 1) {
        network_stage = 2;
        read_send_data(filename_2);
      } else if (Charger_Connected == 0 && signal_flag == 0) {
        network_stage = 3;
        vTaskDelay(pdMS_TO_TICKS(intervalMinutes * 60000));  // Wait for 10 minutes
      }
      if (Charger_Connected == 1 && signal_flag == 0) {
        network_stage = 4;
        vTaskDelay(pdMS_TO_TICKS(intervalMinutes * 60000));  // Wait for 10 minutes
      }
    }
  }
}

// Function to put 4G module into PSM mode
void enterPSMMode() {
  sendATCommandWithResponse("AT+CFUN=0", "OK");  // Put module into low-power mode
  esp_task_wdt_reset();
  vTaskDelay(pdMS_TO_TICKS(1000));
  sendATCommandWithResponse("AT+QPSM=1", "OK");  // Enable PSM mode
  esp_task_wdt_reset();
  vTaskDelay(pdMS_TO_TICKS(1000));
}

// Function to wake up 4G module from PSM mode
void wakeUpFromPSM() {
  sendATCommandWithResponse("AT+CFUN=1", "OK");  // Wake up module
  sendATCommandWithResponse("AT+QGPS=1", "OK");
  vTaskDelay(pdMS_TO_TICKS(5000));
}
void EC200_Setup() {
  // Configure EC200U
  sendATCommandWithResponse("AT&F", "OK");
  sendATCommandWithResponse("AT+CFUN=1,1", "OK");
  esp_task_wdt_reset();
  delay(3000);

  sendATCommandWithResponse("AT+QIACT=1", "OK");
  sendATCommandWithResponse("AT+CGACT=1,1", "OK");
  /*OTA Related command*/

  uploadCertificate();
  // sendATCommandWithResponse("AT+QHTTPCFG=\"rspout/auto\",1", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"contextid\",1", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"sslctxid\",1", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"requestheader\",0", "OK");
  // sendATCommandWithResponse("AT+QHTTPCFG=\"contenttype\",1", "OK");
  // sendATCommandWithResponse("AT+QHTTPCFG=\"responseheader\",1", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"sslversion\",1,4", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"ciphersuite\",1,0xFFFF", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"seclevel\",1,0", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"sni\",1,1", "OK");

  sendATCommandWithResponse("AT+QHTTPCFG=\"url\",\"https://device.ap-in-1.anedya.io/v1/submitData\"", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"header\",\"Authorization:" + String(UNIT_ID) + "\"", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"header\",\"Auth-mode: key\"", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"header\",\"Content-Type: application/json\"", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"header\",\"Accept: application/json\"", "OK");
  sendATCommandWithResponse("AT+QGPS=1", "OK");
  sendATCommandWithResponse("AT+QGPS?", "OK");
}
// Function to be called when the button is pressed
void buttonISR() {
  buttonPressed = true;  // Set the flag indicating button press
}

// --- Timer ISR ---
void IRAM_ATTR onTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  sampleNow = true;
  portEXIT_CRITICAL_ISR(&timerMux);
}


void setupADC() {
  analogReadResolution(12);  // 0..4095
  analogSetPinAttenuation(BATT_ISNS, ADC_11db);
  analogSetPinAttenuation(BATT_VSNS, ADC_11db);
}

/* ================= ADC READ ================= */
float readAvg(uint8_t pin) {
  long sum = 0;

  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
    vTaskDelay(pdMS_TO_TICKS(ADC_SAMPLE_DELAY));
  }

  return (float)sum / ADC_SAMPLES;
}


/* ================= NVS ================= */
void loadCurrentCal() {
  prefs.begin("isnscal", true);
  if (prefs.isKey("slope") && prefs.isKey("offset")) {
    I_A = prefs.getFloat("slope");
    I_B = prefs.getFloat("offset");
    I_cal = true;
  }
  prefs.end();
}

void loadVoltCal() {
  prefs.begin("batcal", true);
  if (prefs.isKey("slope") && prefs.isKey("interc")) {
    V_A = prefs.getFloat("slope");
    V_B = prefs.getFloat("interc");
    V_cal = true;
  }
  prefs.end();
}

bool isBatteryPresent(float vbat) {
  return (vbat > (EMPTY_VOLTAGE + 0.5));  // margin
}

/* ================= TASK: SENSE ================= */
void TaskSense(void* pv) {
  for (;;) {
    float rawI = readAvg(BATT_ISNS);
    float rawV = readAvg(BATT_VSNS);

    float current = I_cal ? (I_A * rawI + I_B) : 0.0;
    float voltage = V_cal ? (V_A * rawV + V_B) : 0.0;

    xSemaphoreTake(dataMutex, portMAX_DELAY);
    gCurrent = current;
    gVoltage = voltage;
    xSemaphoreGive(dataMutex);

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}


/* ================= TASK: gSOC ================= */
/*void TaskSOC(void* pv) {
  unsigned long lastMs = millis();

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));

    unsigned long now = millis();
    float dt_hr = (now - lastMs) / 3600000.0;
    lastMs = now;

    xSemaphoreTake(dataMutex, portMAX_DELAY);

    batteryPresent = isBatteryPresent(gVoltage);*/

/* ---------- BATTERY RECONNECTED ---------- */
//     if (batteryPresent && !lastBatteryPresent) {
//       // Reinitialize SOC from voltage
//       gSOC = estimateSOCFromVoltage(gVoltage);
//     }

//     /* ---------- BATTERY DISCONNECTED ---------- */
//     if (!batteryPresent) {
//       // Freeze SOC, do NOT modify
//       lastBatteryPresent = batteryPresent;
//       xSemaphoreGive(dataMutex);
//       continue;
//     }

//     /* ---------- NORMAL SOC UPDATE ---------- */
//     if (gCurrent < -0.05) {
//       // Discharge
//       float dischargeA = -gCurrent;
//       gSOC -= (dischargeA * dt_hr / BAT_CAPACITY_AH) * 100.0;

//     } else if (gCurrent > 0.05) {
//       // Charge
//       float chargeA = gCurrent;
//       gSOC += (chargeA * dt_hr / BAT_CAPACITY_AH) * 100.0;
//     }

//     // Safety clamps
//     if (gVoltage >= FULL_VOLTAGE) gSOC = 100.0;
//     if (gVoltage <= EMPTY_VOLTAGE) gSOC = 0.0;

//     gSOC = constrain(gSOC, 0.0, 100.0);

//     lastBatteryPresent = batteryPresent;
//     xSemaphoreGive(dataMutex);
//   }
// }

void TaskSOC(void* pv) {

  unsigned long lastMs = millis();

  for (;;) {

    vTaskDelay(pdMS_TO_TICKS(1000));

    unsigned long now = millis();
    float dt_hr = (now - lastMs) / 3600000.0;
    lastMs = now;

    xSemaphoreTake(dataMutex, portMAX_DELAY);

    batteryPresent = isBatteryPresent(gVoltage);

    /* -------- BATTERY RECONNECTED -------- */
    if (batteryPresent && !lastBatteryPresent) {
      gSOC = estimateSOCFromVoltage(gVoltage);
    }

    /* -------- BATTERY DISCONNECTED -------- */
    if (!batteryPresent) {
      lastBatteryPresent = batteryPresent;
      xSemaphoreGive(dataMutex);
      continue;
    }

    /* -------- COULOMB COUNTING (Always active) -------- */
    float delta = (gCurrent * dt_hr / BAT_CAPACITY_AH) * 100.0;
    gSOC += delta;

    /* -------- OCV CORRECTION WHEN CHARGER CONNECTED -------- */
    if (!digitalRead(CHARGER_DOCK))   // Charger connected
    {
        if (millis() - lastOCVUpdate >= OCV_SOC_UPDATE_INTERVAL_MS)
        {
            lastOCVUpdate = millis();

            TEC_OCV_Pause = true;   // Stop TEC load

            vTaskDelay(pdMS_TO_TICKS(5000));   // Allow voltage relaxation

            float ocvSoc = estimateSOCFromVoltage(gVoltage);

            gSOC = (0.8 * gSOC) + (0.2 * ocvSoc);

            TEC_OCV_Pause = false;  // Resume TEC control
        }
    }

    /* -------- HARD LIMITS -------- */
    if (gVoltage >= FULL_VOLTAGE)
      gSOC = 100.0;

    if (gVoltage <= EMPTY_VOLTAGE)
      gSOC = 0.0;

    gSOC = constrain(gSOC, 0.0, 100.0);

    lastBatteryPresent = batteryPresent;

    xSemaphoreGive(dataMutex);
  }
}

float estimateSOCFromVoltage(float v) {
  if (v >= FULL_VOLTAGE) return 100.0;
  if (v <= EMPTY_VOLTAGE) return 0.0;

  return (v - EMPTY_VOLTAGE) * 100.0 / (FULL_VOLTAGE - EMPTY_VOLTAGE);
}

void setup() {
  Serial.begin(115200);                                                     // Initialize Serial communication
  EC200U.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN, false, BUF_SIZE_1 * 2);  // RX on GPIO18, TX on GPIO17
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);  // Ensure LED is initially off
  pinMode(BUTTON_SW, INPUT_PULLUP);
  pinMode(CHARGER_DOCK, INPUT);
  // Attach interrupt for button press (rising edge, i.e., button release)
  attachInterrupt(digitalPinToInterrupt(BUTTON_SW), buttonISR, RISING);
  setupADC();
  loadCurrentCal();
  loadVoltCal();
  // Setup PWM
  ledcSetup(BUZZER_channel, PWM_FREQ, resolution);
  // Attach the buzzer pin to the PWM channel
  ledcAttachPin(BUZZER_PIN, BUZZER_channel);
  // Initialize PWM channels
  ledcSetup(CS_FAN_Channel, PWM_FREQ, PWM_RESOLUTION);  // Channel 0 for HSFAN
  ledcSetup(HS_FAN_Channel, PWM_FREQ, PWM_RESOLUTION);  // Channel 1 for CSFAN
  // Attach PWM pins
  ledcAttachPin(HS_FAN, HS_FAN_Channel);
  ledcAttachPin(CS_FAN, CS_FAN_Channel);
  // Set up timer for ADC sampling synchronization
  timer = timerBegin(0, 80, true);  // 1µs tick
  timerAttachInterrupt(timer, &onTimer, true);
  timerAlarmWrite(timer, 100000, true);  // 1s
  timerAlarmEnable(timer);
  ledcSetup(TEC_Channel, PWM_FREQ, resolution);  // configure CS_FAN PWM functionality
  ledcAttachPin(TEC_COLD_CTRL, TEC_Channel);     // attach the channel
  pinMode(LID, INPUT);
  pinMode(SER_PIN, OUTPUT);
  pinMode(SRCLK_PIN, OUTPUT);
  pinMode(RCLK_PIN, OUTPUT);
  // Initialize pins to LOW
  digitalWrite(SER_PIN, LOW);
  digitalWrite(SRCLK_PIN, LOW);
  digitalWrite(RCLK_PIN, LOW);
  // Initialize WS2812B
  ws2812b.begin();
  ws2812b.show();  // Turn off all LEDs
  SPI.begin(SD_SCLK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS)) {
    DBG_PRINTLN("SD Card MOUNT FAIL");
    return;
  } else {
    DBG_PRINTLN("SD Card MOUNT SUCCESS");
    DBG_PRINTLN("");
    // Open file to check its size
    CSV_FILE_HEADER(filename_1);
    CSV_FILE_HEADER(filename_2);
    DBG_PRINTLN("Setup complete");
  }
  pinMode(PWR, OUTPUT);
  pinMode(EC200Reset, OUTPUT);
  digitalWrite(PWR, HIGH);  // Power the module
  delay(2000);
  digitalWrite(PWR, LOW);
  delay(100);
  digitalWrite(EC200Reset, HIGH);
  delay(200);    // EC200U RESET_N min pulse = 150ms; 200ms adds margin
  digitalWrite(EC200Reset, LOW);
  // Reinitialize WDT with a timeout of 120 seconds
  esp_task_wdt_init(1000, true);  // changed from 2000 to 1000

  float rawV = readAvg(BATT_VSNS);
  float vbat = V_cal ? (V_A * rawV + V_B) : 0.0;

  gSOC = estimateSOCFromVoltage(vbat);

  dataMutex = xSemaphoreCreateMutex();
  // Create SDCardTask
  xTaskCreatePinnedToCore(SDCardTask, "SDCardTask", 8192, NULL, 3, &SDCardTaskHandle, 0);

  xTaskCreatePinnedToCore(TaskSense, "Sense", 4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(TaskSOC, "gSOC", 2048, NULL, 2, NULL, 1);
}

void CSV_FILE_HEADER(const char* dataFileName) {
  myFile = SD.open(dataFileName, FILE_APPEND);
  if (myFile) {
    // If the file is empty, print the headings
    if (myFile.size() == 0) {
      myFile.print("Timestamp: ");
      myFile.print(", ");
      myFile.print("fault: ");
      myFile.print(", ");
      myFile.print("gSOC: ");
      myFile.print(", ");
      myFile.print("Batt_voltage: ");
      myFile.print(", ");
      myFile.print("Batt_Current: ");
      myFile.print(", ");
      myFile.print("TEC_ISNS: ");
      myFile.print(", ");
      myFile.print("HSFAN_ISNS: ");
      myFile.print(", ");
      myFile.print("CSFAN_ISNS: ");
      myFile.print(", ");
      myFile.print(" PCB Temperature  ");
      myFile.print(", ");
      myFile.print("Flask top Temperature ");
      myFile.print(", ");
      myFile.print("Heat sink Temperature ");
      myFile.print(", ");
      myFile.print("Cold sink Temperature ");
      myFile.print(", ");
      myFile.print("Flask down Temperature ");
      myFile.print(", ");
      myFile.print("Flask average Temperature ");
      myFile.print(", ");
      myFile.print("TEC Status");
      myFile.print(", ");
      myFile.print("HS FAN Status ");
      myFile.print(", ");
      myFile.print("CS FAN Status ");
      myFile.print(", ");
      myFile.print("TEC Dutycycle ");
      myFile.print(", ");
      myFile.print("HS FAN Dutycycle ");
      myFile.print(", ");
      myFile.println("CS FAN Dutycycle ");
      digitalWrite(LED_PIN, HIGH);  // Blink LED to indicate success
      delay(100);
      digitalWrite(LED_PIN, LOW);
      delay(100);
    }
    myFile.close();  // Close the file after checking
  } else {
    DBG_PRINTLN("Error opening file for writing");
  }
}

// Function to send AT command and get response
String sendATCommand(String command, int timeout = 2000) {
  EC200U.println(command);
  esp_task_wdt_reset();
  String response = "";
  unsigned long startTime = millis();

  while (millis() - startTime < timeout) {
    esp_task_wdt_reset();
    if (EC200U.available()) {
      response += EC200U.readString();
    }
  }
  response.trim();  // Remove unwanted whitespace
  return response;
}

// Function to sync time from EC200U
void syncTimeFromEC200U() {
  DBG_PRINTLN("Requesting Time from EC200U...");
  String response = sendATCommand("AT+CCLK?", 2000);

  DBG_PRINTLN("Response: " + response);

  // Find the line containing +CCLK:
  int index = response.indexOf("+CCLK: ");
  if (index != -1) {
    int startIndex = response.indexOf("\"", index);
    int endIndex = response.indexOf("\"", startIndex + 1);

    if (startIndex != -1 && endIndex != -1) {
      String datetime = response.substring(startIndex + 1, endIndex);
      DBG_PRINTLN("Extracted Date-Time: " + datetime);

      // Convert to epoch time
      currentEpoch = convertToEpoch(datetime);
      setSystemTime(currentEpoch);
      DBG_PRINT("Synchronized Epoch Time: ");
      DBG_PRINTLN(time(NULL));
      return;
    }
  }
  DBG_PRINTLN("EC200U Time Sync Failed!");
}


// Function to convert EC200U Date-Time string to Epoch
time_t convertToEpoch(String datetime) {
  struct tm t;
  int year, month, day, hour, minute, second;

  // Parse the string "YY/MM/DD,hh:mm:ss"
  sscanf(datetime.c_str(), "%d/%d/%d,%d:%d:%d", &year, &month, &day, &hour, &minute, &second);

  // Adjust for proper year format (assuming 20YY)
  year += 2000;

  // Fill struct tm
  t.tm_year = year - 1900;
  t.tm_mon = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = minute;
  t.tm_sec = second;
  t.tm_isdst = 0;  // No daylight saving

  // Convert to epoch time
  return mktime(&t);
}

void Buzzer_LID_ON() {
  // Turn on the buzzer (50% duty cycle)
  ledcWrite(BUZZER_channel, 2048);  // 2048 is 50% of 4095 (for 12-bit resolution)
  // Beep sound for 2 seconds
  delay(200);
  // Turn off the buzzer
  ledcWrite(BUZZER_channel, 0);
  // Buzzer off for 2 seconds
  delay(100);
  ledcWrite(BUZZER_channel, 2048);  // 2048 is 50% of 4095 (for 12-bit resolution)
  // Beep sound for 2 seconds
  delay(400);
  // Turn off the buzzer
  ledcWrite(BUZZER_channel, 0);
}
void Buzzer_LID_OFF() {
  // Turn on the buzzer (50% duty cycle)
  ledcWrite(BUZZER_channel, 2048);  // 2048 is 50% of 4095 (for 12-bit resolution)
  // Beep sound for 2 seconds
  delay(500);
  // Turn off the buzzer
  ledcWrite(BUZZER_channel, 0);
}



// Function to calculate NTC resistance from ADC value
float calculateNTCResistance(uint16_t adcValue, float vRef, uint16_t adcMax, float rFixed) {
  // Calculate the ADC voltage
  float vAdc = ((float)adcValue / (float)adcMax) * vRef;

  // Avoid division by zero
  if (vRef - vAdc == 0) return 0;

  // Calculate the NTC resistance using the voltage divider equation
  float rNtc = (rFixed * vAdc) / (vRef - vAdc);
  return rNtc;
}
// Function to convert NTC resistance to temperature using the Beta parameter equation
float ntcResistanceToTemperature(float resistance, float beta, float r0, float t0) {
  if (resistance <= 0) return -273.15;  // Prevent log(0) error, return unrealistic value

  // Calculate temperature in Kelvin
  float temperatureKelvin = 1.0 / ((1.0 / t0) + (1.0 / beta) * log(resistance / r0));

  // Convert temperature to Celsius
  return temperatureKelvin - 273.15;
}
void Temperature_reading() {

  for (int i = 0; i < 5; i++) {
    adcValue[i] = analogRead(THERMISTOR_PIN[i]);
  }
  // Default: no fault

  // Calculate the resistance of the NTC thermistors
  for (int i = 0; i < 5; i++) {
    ntcResistance[i] = calculateNTCResistance(adcValue[i], vRef, adcMax, rFixed);
    // Fault detection thresholds (adjust as needed)
    if (ntcResistance[i] < 100.0 || ntcResistance[i] > 1000000.0) {
      FAULT_CODE |= FAULT_NTC;
      sensorFaultFlag[i] = 1;
    }
  }
  // Convert the NTC resistance to temperature in Celsius
  for (int i = 0; i < 5; i++) {
    temperatureCelsius[i] = ntcResistanceToTemperature(ntcResistance[i], beta, r0, t0);
  }
  Flask_avg_temp = (temperatureCelsius[3] + temperatureCelsius[3]) / 2;
}

void RGB_indicator() {

  if (Flask_avg_temp <= Initial_FinalFlaskAvgTemp) {

    ws2812b.setPixelColor(0, ws2812b.Color(0, 255, 0));  // Green
    ws2812b.show();
  } else if (Flask_avg_temp >= FinalFlaskAvgTemp) {

    ws2812b.setPixelColor(0, ws2812b.Color(255, 0, 0));  // Red
    ws2812b.show();
  }
}

float map_algo(float x, float in_min, float in_max, float out_min, float out_max) {
  const float run = in_max - in_min;
  if (run == 0) {
    log_e("map(): Invalid input range, min == max");
    return -1;  // AVR returns -1, SAM returns 0
  }
  const float rise = out_max - out_min;
  const float delta = x - in_min;
  return (delta * rise) / run + out_min;
}
void PI_ALGO() {
  float temperature = Flask_avg_temp;
  float HotSinkTemp = temperatureCelsius[2];  // changed from 1 to 2
  if (temperature <= intitial_temp && PI_STATE == 1) {
    // Calculate the duty cycle proportionally based on the temperature
    // if (temperature >= 2 && temperature <= 2.2) {
    HS_dutyCycle = map_algo(temperature, stop_temp, intitial_temp, 2500, 4090);   // Scale 12-bit resolution (0-4095)
    TEC_dutyCycle = map_algo(temperature, stop_temp, intitial_temp, 2500, 4090);  // Scale 12-bit resolution (0-4095)
    CS_dutyCycle = 4090;
    if (temperature <= stop_temp) {
      PI_STATE = 0;
      HS_dutyCycle = 0;
      TEC_dutyCycle = 0;
      CS_dutyCycle = 4090;
    }

    if (HS_dutyCycle > 4090) {
      HS_dutyCycle = 4090;  // Cap the duty cycle at 100%
    }
    if (TEC_dutyCycle > 4090) {
      TEC_dutyCycle = 4090;  // Cap the duty cycle at 100%
    }
  }

  else if (temperature >= reinitial_temp) {

    PI_STATE = 1;
    if (temperature >= intitial_temp) {
      HS_dutyCycle = 4090;
      TEC_dutyCycle = 4090;
      CS_dutyCycle = 4090;
    }
  }
  if (HS_dutyCycle < 0) {
    HS_dutyCycle = 0;
  }
  if (TEC_dutyCycle < 0) {
    TEC_dutyCycle = 0;
  }
  if (HotSinkTemp >= HotSinkCutOffTemp) {
    TEC_dutyCycle = 0;
    HotSinkFanFlag = 1;
  } else if (HotSinkFanFlag == 1 &&( HotSinkTemp <= HotSinkRecoverTemp)) {
    TEC_dutyCycle = TEC_dutyCycle;
    HotSinkFanFlag = 0;
  }
  if(HotSinkFanFlag==1)
  {
    TEC_dutyCycle=0;
  }
  if (TEC_OCV_Pause == true)
  {
      TEC_dutyCycle = 0;
  }
}
// Function to read voltage from INA181 output
float readVoltage(int analogPin) {
  int adcValue = analogRead(analogPin);  // Read ADC value
  return adcValue * (3.3 / 4095.0);      // Convert to voltage (12-bit ADC and 3.3V reference)
}
bool HS_Fan_Check() {
  if (digitalRead(LID) == HIGH) {
    HS_dutyCycle = 3900;
  }
  ledcWrite(HS_FAN_Channel, HS_dutyCycle);
  delay(100);
  float hsfan_voltage = readVoltage(HSFAN_ISNS);

  if (hsfan_voltage < OPEN_CIRCUIT_VOLTAGE) {
    fault = 2;
    FAULT_CODE |= FAULT_HSFAN;
    DBG_PRINTLN("HS-Fail");
    lid_open();
    return 0;
  } else {
    fault = 0;
    return 1;
  }
}
bool CS_Fan_Check() {
  if (digitalRead(LID) == HIGH) {
    CS_dutyCycle = 3900;
  }
  ledcWrite(CS_FAN_Channel, CS_dutyCycle);
  delay(100);
  float csfan_voltage = readVoltage(CSFAN_ISNS);

  if (csfan_voltage < OPEN_CIRCUIT_VOLTAGE) {
    fault = 3;
    FAULT_CODE |= FAULT_CSFAN;
    DBG_PRINTLN("CS-Fail");
    lid_open();
    return 0;
  } else {
    fault = 0;
    return 1;
  }
}

void TEC_COLD_CHECK() {
  ledcWrite(TEC_Channel, TEC_dutyCycle);
  delay(50);
  float TEC_voltage = readVoltage(TEC_ISNS);
  if (TEC_voltage < OPEN_CIRCUIT_VOLTAGE) {
    fault = 4;
    FAULT_CODE |= FAULT_TEC;
    DBG_PRINTLN("TEC-Fail");
  } else {
    fault = 0;
  }
}

void LOAD_FAULT_CHECK() {
  if (TEC_dutyCycle == 4095) {
    TEC_COLD_CHECK();
  }
  if (CS_dutyCycle == 4095) {
    if (CS_Fan_Check()) {
    }
  }
  if (HS_dutyCycle == 4095) {
    if (HS_Fan_Check()) {
    }
  }
}

void lid_open() {
  if (!lidWasLow) {
    lidWasLow = true;
    lidLowStartTime = millis();
  }
  if (millis() - lidLowStartTime >= 20000) {
    BuzzerTimer++;
    if (BuzzerTimer >= 14) {
      Buzzer_LID_ON();
      BuzzerTimer = 0;
    }
  }
}
void HS_Fan() {
  ledcWrite(HS_FAN_Channel, HS_dutyCycle);
}
void CS_Fan() {
  ledcWrite(CS_FAN_Channel, CS_dutyCycle);
}
void TEC_COLD() {
  ledcWrite(TEC_Channel, TEC_dutyCycle);
}


// --- Averaged ADC Read ---
int avgAnalogRead(int pin) {
  long sum = 0;
  const int samples = 100;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(5);
  }
  return sum / samples;
}

void Current_values() {
  if (sampleNow) {
    portENTER_CRITICAL(&timerMux);
    sampleNow = false;
    portEXIT_CRITICAL(&timerMux);

    // Sample mid-ON pulse for HS FAN (optional)
    int hs_on_us = (HS_dutyCycle * PWM_PERIOD_US) / PWM_MAX_DUTY;
    if (hs_on_us > 10) delayMicroseconds(hs_on_us / 2);

    // --- HSFAN ---
    int rawHS = avgAnalogRead(HSFAN_ISNS);
    float voltageHS = rawHS * (ADC_REF_VOLTAGE / ADC_RESOLUTION);
    float currentHS = voltageHS / (HSFAN_RSENSE * INA_GAIN);
    HSFAN_ISNS_current = alpha * currentHS + (1 - alpha) * HSFAN_ISNS_current;

    // --- CSFAN ---
    int rawCS = avgAnalogRead(CSFAN_ISNS);
    float voltageCS = rawCS * (ADC_REF_VOLTAGE / ADC_RESOLUTION);
    float currentCS = voltageCS / (CSFAN_RSENSE * INA_GAIN);
    CSFAN_ISNS_current = alpha * currentCS + (1 - alpha) * CSFAN_ISNS_current;

    // --- TEC ---
    int rawTEC = avgAnalogRead(TEC_ISNS);
    float voltageTEC = rawTEC * (ADC_REF_VOLTAGE / ADC_RESOLUTION);
    float currentTEC = voltageTEC / (TEC_RSENSE * INA_GAIN);
    TEC_ISNS_current = alpha * currentTEC + (1 - alpha) * TEC_ISNS_current;
  }
}

// Function to evaluate the gSOC value and control LEDs
void evaluateSOC() {
  if (gSOC >= 80) {
    conditionMet[0] = true;
    executeLogic(6);  // Send 0x0 six times, then 0x1 six times
  } else if (gSOC >= 60 && gSOC < 80) {
    conditionMet[1] = true;
    executeLogic(5);  // Send 0x0 six times, then 0x1 five times
  } else if (gSOC >= 40 && gSOC < 60) {
    conditionMet[2] = true;
    executeLogic(4);  // Send 0x0 six times, then 0x1 four times
  } else if (gSOC >= 20 && gSOC < 40) {
    conditionMet[3] = true;
    executeLogic(3);  // Send 0x0 six times, then 0x1 three times
  } else if (gSOC >= 0 && gSOC < 20) {
    conditionMet[4] = true;
    executeLogic(2);  // Send 0x0 six times, then 0x1 two times
  }
}
void executeLogic(int onCount) {
  // DBG_PRINTLN("Turning all LEDs OFF");
  for (int i = 0; i < 6; i++) {
    turnAllLEDsOff();
    delay(50);  // Delay for visual effect
  }
  for (int i = 0; i < onCount; i++) {
    turnAllLEDsOn();
    delay(50);  // Delay for visual effect
  }
}
// Function to reset the condition flags
void resetConditions() {
  for (int i = 0; i < 5; i++) {
    conditionMet[i] = false;  // Reset all conditions
  }
}
// Function to turn all LEDs ON
void turnAllLEDsOn() {
  shiftOut(SER_PIN, SRCLK_PIN, MSBFIRST, 0x1);  // Send 00000001 (One LED ON)
  latchData();
}
// Function to turn all LEDs OFF
void turnAllLEDsOff() {
  shiftOut(SER_PIN, SRCLK_PIN, MSBFIRST, 0x0);  // Send 00000000 (All LEDs OFF)
  latchData();
}
// Function to latch data and display it on LEDs
void latchData() {
  digitalWrite(RCLK_PIN, LOW);
  digitalWrite(RCLK_PIN, HIGH);
}
void LED_INDI() {
  led_count++;
  if (led_count == 1) {
    if (gSOC < 0 || gSOC > 100) {
      DBG_PRINTLN("Invalid gSOC value. Please enter a value between 0 and 100.");
    } else {
      resetConditions();  // Reset condition flags
      evaluateSOC();      // Evaluate the gSOC value and control LEDs
    }
  } else if (led_count == 10000) {
    if (gSOC < 0 || gSOC > 100) {
      DBG_PRINTLN("Invalid gSOC value. Please enter a value between 0 and 100.");
    } else {
      resetConditions();  // Reset condition flags
      evaluateSOC();      // Evaluate the gSOC value and control LEDs
    }
  } else if (led_count >= 12000) {
    led_count = 0;
  }
}

// Function to extract latitude and longitude from +QGPSLOC response
void extractLatLong(String response) {
  // Example: +QGPSLOC: 180629.000,1307.1481N,07736.7321E,...
  int firstCommaIndex = response.indexOf(',');                        // Find first comma
  int secondCommaIndex = response.indexOf(',', firstCommaIndex + 1);  // Find second comma (latitude)
  int thirdCommaIndex = response.indexOf(',', secondCommaIndex + 1);  // Find third comma (longitude)
  int fourthCommaIndex = response.indexOf(',', thirdCommaIndex + 1);  // End of longitude

  latitude = response.substring(firstCommaIndex + 1, secondCommaIndex);   // Extract latitude
  longitude = response.substring(secondCommaIndex + 1, thirdCommaIndex);  // Extract longitude
}

// Function to convert NMEA-style latitude/longitude to decimal degrees
double convertToDecimal(String coord, bool isLatitude) {
  // Latitude has 2 degrees, longitude has 3 degrees
  int degreePartLength = isLatitude ? 2 : 3;  // 2 digits for latitude, 3 digits for longitude

  // Extract degrees and minutes
  double degrees = coord.substring(0, degreePartLength).toDouble();
  double minutes = coord.substring(degreePartLength, coord.length() - 1).toDouble();

  // Convert minutes to decimal and add to degrees
  double decimal = degrees + (minutes / 60.0);

  // Check for direction (N/S or E/W) and adjust sign accordingly
  char direction = coord.charAt(coord.length() - 1);
  if (direction == 'S' || direction == 'W') {
    decimal *= -1;
  }

  return decimal;
}


void readGPSLocation() {

  String response = sendATCommand("AT+QGPSLOC=2", 2000);

  if (response.indexOf("+QGPSLOC:") != -1) {

    extractLatLong(response);

    latDecimal = latitude.toDouble();
    longDecimal = longitude.toDouble();

    DBG_PRINT("Latitude: ");
    DBG_PRINTLN(latDecimal);

    DBG_PRINT("Longitude: ");
    DBG_PRINTLN(longDecimal);

    DBG_PRINTLN("GPS Updated");

  } else {

    DBG_PRINTLN("Lost GPS Fix");
    gpsFixAvailable = false;
  }
}

bool checkGPSFix() {

  String response = sendATCommand("AT+QGPSLOC=2", 2000);

  if (response.indexOf("+QGPSLOC:") != -1) {
    DBG_PRINTLN("GPS FIX ACQUIRED");
    extractLatLong(response);
    // Convert to decimal format for Google Maps
    latDecimal = latitude.toDouble();
    longDecimal = longitude.toDouble();

    DBG_PRINT("Latitude: ");
    DBG_PRINTLN(latDecimal);

    DBG_PRINT("Longitude: ");
    DBG_PRINTLN(longDecimal);

    DBG_PRINTLN("GPS Updated");
    return true;
  }

  DBG_PRINTLN("Waiting for GPS fix...");
  return false;
}

void location_f() {

  uint32_t now = millis();

  // If no fix → check every 1 second
  if (!gpsFixAvailable && (now - lastGPSReadTime >= 5000)) {

    lastGPSReadTime = now;
    gpsFixAvailable = checkGPSFix();
  }

  // If fix available → read every 5 seconds
  if (gpsFixAvailable && (now - lastGPSReadTime >= 60000)) {

    lastGPSReadTime = now;
    readGPSLocation();
  }
}

// ==================== HELPERS ====================


String decodeUnicodeAmp(String input) {
  input.replace("\\u0026", "&");
  return input;
}

void parseOtaResponse(String response) {
  StaticJsonDocument<2048> doc;
  DeserializationError err = deserializeJson(doc, response);
  if (err) {
    Serial.println("❌ JSON parse error");
    return;
  }
  if (doc["deploymentAvailable"]) {
    deploymentId = doc["data"]["deploymentId"].as<String>();
    assetUrl = decodeUnicodeAmp(doc["data"]["asseturl"].as<String>());
    Serial.println("✅ Deployment ID: " + deploymentId);
    Serial.println("✅ Asset URL: " + assetUrl);
  }

  else {
    gOtanotAvailable_b = 1;
    Serial.println("⚠️ No OTA available");
  }
}

void checkOtaUpdate() {
  sendATCommandWithResponse("AT+CFUN=1", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"contextid\",1", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"requestheader\",0", "OK");
  sendATCommandWithResponse("AT+QHTTPCFG=\"sslctxid\",1", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"sslversion\",1,3", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"seclevel\",1,0", "OK");
  sendATCommandWithResponse("AT+QSSLCFG=\"sni\",1,1", "OK");
  sendAT("AT+QHTTPCFG=\"url\",\"https://device.ap-in-1.anedya.io/v1/ota/next\"");
  sendAT("AT+QHTTPCFG=\"header\",\"Content-Type: application/json\"");
  sendAT("AT+QHTTPCFG=\"header\",\"Accept: application/json\"");
  sendAT("AT+QHTTPCFG=\"header\",\"Auth-mode: key\"");
  sendAT("AT+QHTTPCFG=\"header\",\"Authorization:" + String(UNIT_ID) + "\"");
  String resp = sendAT("AT+QHTTPPOST=2,60,60", 3000);
  EC200U.println("{}");
  delay(2000);
  String otaResp = sendAT("AT+QHTTPREAD", 5000);
  int start = otaResp.indexOf("{");
  int end = otaResp.lastIndexOf("}");
  if (start != -1 && end != -1) {
    String json = otaResp.substring(start, end + 1);
    parseOtaResponse(json);
  }
}


void reportOtaStart() {
  sendAT_OTA("AT+QHTTPURL=52,80");
  EC200U.println("https://device.ap-in-1.anedya.io/v1/ota/updateStatus");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Content-Type: application/json\"");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Accept: application/json\"");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Auth-mode: key\"");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Authorization:" + String(UNIT_ID) + "\"");
  String json = "{\"reqId\":\"Update Status\",\"deploymentId\":\"" + deploymentId + "\",\"status\":\"start\",\"log\":\"string\"}";
  String postCmd = "AT+QHTTPPOST=" + String(json.length()) + ",60,60";
  sendAT(postCmd);
  EC200U.println(json);
  sendAT("AT+QHTTPREAD", 3000);
}

void reportOtaSucesses() {
  sendAT("AT+QHTTPURL=52,80");
  EC200U.println("https://device.ap-in-1.anedya.io/v1/ota/updateStatus");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Content-Type: application/json\"");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Accept: application/json\"");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Auth-mode: key\"");
  sendAT_OTA("AT+QHTTPCFG=\"header\",\"Authorization:" + String(UNIT_ID) + "\"");
  String json = "{\"reqId\":\"Update Status\",\"deploymentId\":\"" + deploymentId + "\",\"status\":\"success\",\"log\":\"string\"}";
  String postCmd = "AT+QHTTPPOST=" + String(json.length()) + ",60,60";
  sendAT_OTA(postCmd);
  EC200U.println(json);
  sendAT("AT+QHTTPREAD", 3000);
}

void cleanUFS() {

  Serial.println("=== Checking UFS Files ===");

  // Step 1: Get file list
  String resp = sendAT("AT+QFLST", 5000);
  Serial.println(resp);

  // Files to keep
  String keep1 = "UFS:boot";
  String keep2 = "UFS:firm";
  String keep3 = "UFS:anedyaecc_crt.pem";

  int startIndex = 0;

  while (true) {
    int idx = resp.indexOf("+QFLST:", startIndex);
    if (idx == -1) break;

    int quoteStart = resp.indexOf("\"", idx);
    int quoteEnd = resp.indexOf("\"", quoteStart + 1);

    if (quoteStart == -1 || quoteEnd == -1) break;

    String fileName = resp.substring(quoteStart + 1, quoteEnd);

    startIndex = quoteEnd + 1;

    // Check if file should be deleted
    if (fileName != keep1 && fileName != keep2 && fileName != keep3) {
      String delCmd = "AT+QFDEL=\"" + fileName + "\"";
      String delResp = sendAT(delCmd, 5000);
      Serial.println("Deleted: " + fileName);
      Serial.println(delResp);
    }
  }

  Serial.println("=== UFS Cleanup Done ===");
}

void forceCloseAndDelete() {

  Serial.println("🔐 Checking if file is open...");

  // Try opening file (read mode)
  EC200U.println("AT+QFOPEN=\"UFS:OTAFILE.bin\",0");
  String resp = readEC200UResponse(3000);

  int handle = -1;
  int idx = resp.indexOf("+QFOPEN:");
  if (idx != -1) {
    handle = resp.substring(idx + 8).toInt();
  }

  if (handle > 0) {
    Serial.printf("🔐 File opened with handle %d, closing...\n", handle);
    EC200U.printf("AT+QFCLOSE=%d\r\n", handle);
    readEC200UResponse(2000);
    delay(200);
  } else {
    Serial.println("ℹ File was not open or already closed.");
  }

  // Now delete
  Serial.println("🧹 Deleting old file...");
  EC200U.println("AT+QFDEL=\"UFS:OTAFILE.bin\"");
  String delResp = readEC200UResponse(3000);
  Serial.println(delResp);
}



void downloadFirmware() {

  sendAT("AT+QHTTPCLOSE", 5000);
  forceCloseAndDelete();
  cleanUFS();

  Serial.println("=== Downloading Firmware to EC200U UFS ===");

  // (Optional) delete old file
  // String resp_1 = sendAT("AT+QFDEL=\"UFS:OTAFILE.bin\"", 1000);
  // Serial.println("Delete file resp: " + resp_1);

  // Send URL
  String urlCmd = "AT+QHTTPURL=" + String(assetUrl.length()) + ",80";
  String resp = sendAT_OTA(urlCmd, 2000);
  EC200U.println(assetUrl);

  // Wait for "CONNECT" after sending URL
  resp = readEC200UResponse(5000);
  Serial.println("URL Resp: " + resp);

  // GET request
  resp = sendAT_OTA("AT+QHTTPGET=80", 10000);
  Serial.println("HTTPGET Resp: " + resp);

  // Save response to UFS file
  resp = sendAT_OTA("AT+QHTTPREADFILE=\"OTAFILE.bin\",80", 15000);
  // Serial.println("HTTPREADFILE Resp: " + resp);

  // Verify file list
  // resp = sendAT("AT+QFLST", 10000);
  // Serial.println("QFLST Resp: " + resp);
}




// ==================== ESP32 OTA FROM EC200U ====================
bool otaFromEC200U() {
  Serial.println("🚀 Starting OTA from EC200U...");
  EC200U.println("AT+QFLST=\"UFS:OTAFILE.bin\"");
  String resp = readEC200UResponse(3000);
  size_t fileSize = 0;
  int idx = resp.indexOf("OTAFILE.bin");
  if (idx != -1) {
    int commaIdx = resp.indexOf(',', idx);
    if (commaIdx > 0) fileSize = resp.substring(commaIdx + 1).toInt();
  }
  if (fileSize == 0) {
    Serial.println("❌ Failed to get file size");
    gOtanotAvailable_b = 0;
    return false;
  }
  Serial.printf("📦 Firmware size: %u bytes\n", (unsigned)fileSize);
  // --- Partition check ---
  const esp_partition_t* update_partition = esp_ota_get_next_update_partition(NULL);
  if (update_partition) {
    Serial.printf("📝 OTA slot size: %u bytes\n", update_partition->size);
    if (fileSize > update_partition->size) {
      Serial.println("❌ Firmware too big for OTA slot!");
      gOtanotAvailable_b = 0;
      return false;
    }
  }

  const esp_partition_t* running = esp_ota_get_running_partition();
  Serial.printf("🧩 Running partition: %s, size=%u bytes\n", running->label, running->size);

  const esp_partition_t* next = esp_ota_get_next_update_partition(NULL);
  if (next)
    Serial.printf("🧩 Next OTA partition: %s, size=%u bytes, address=0x%08X\n",
                  next->label, next->size, next->address);
  else
    Serial.println("❌ No next OTA partition found!");

  // --- Begin OTA update (auto-size) ---
  if (!Update.begin(fileSize)) {
    Serial.printf("❌ OTA begin failed: %s\n", Update.errorString());
    gOtanotAvailable_b = 0;
    return false;
  }
  EC200U.println("AT+QFOPEN=\"UFS:OTAFILE.bin\",2");
  String openResp = readEC200UResponse(2000);
  int handle = -1;
  int hIdx = openResp.indexOf("+QFOPEN:");
  if (hIdx != -1) handle = openResp.substring(hIdx + 8).toInt();
  if (handle <= 0) {
    Serial.println("❌ Invalid file handle");
    gOtanotAvailable_b = 0;
    return false;
  }
  const size_t CHUNK = 1024;
  size_t totalWritten = 0;
  uint8_t buf[CHUNK];
  while (totalWritten < fileSize) {
    size_t chunkSize = min(CHUNK, fileSize - totalWritten);
    EC200U.printf("AT+QFREAD=%d,%d\r\n", handle, chunkSize);
    String line;
    unsigned long start = millis();
    while (millis() - start < 2000) {
      if (EC200U.available()) {
        line = EC200U.readStringUntil('\n');
        line.trim();
        if (line.startsWith("CONNECT")) break;
      }
    }
    if (!line.startsWith("CONNECT")) {
      Serial.println("❌ No CONNECT found");
      gOtanotAvailable_b = 0;
      return false;
    }
    int expectedLen = line.substring(7).toInt();
    int got = EC200U.readBytes(buf, expectedLen);
    if (got != expectedLen) return false;
    int written = Update.write(buf, got);
    if (written != got) {
      Serial.println("❌ OTA write error");
      Update.abort();
      gOtanotAvailable_b = 0;
      return false;
    }
    totalWritten += written;
    Serial.printf("📦 OTA %u/%u bytes\n", (unsigned)totalWritten, (unsigned)fileSize);
    readEC200UResponse(400);
  }
  // --- Close file ---
  delay(4000);
  Serial.println("✅Sucessfull write a bin file");
  Serial.printf("📦 Expected: %u, Written: %u\n", fileSize, Update.progress());

  if (Update.progress() != fileSize) {
    Serial.println("❌ Mismatch: not all bytes were written!");
  }
  EC200U.printf("AT+QFCLOSE=%d\r\n", handle);
  readEC200UResponse(1000);

  // --- Finalize OTA ---
  if (!Update.end()) {
    Serial.printf("❌ Update.end() failed: %s\n", Update.errorString());
    gOtanotAvailable_b = 0;
    return false;
  }
  if (!Update.isFinished()) {
    Serial.println("❌ Update not finished properly");
    gOtanotAvailable_b = 0;
    return false;
  }

  Serial.println("✅ OTA Update success, rebooting...");
  reportOtaSucesses();
  delay(4000);
  ESP.restart();
  return true;
}

bool runOtaFlow() {
  otaError = false;
  digitalWrite(PWR, HIGH);  // Power the module
  delay(2000);
  digitalWrite(PWR, LOW);
  checkOtaUpdate();
  if (gOtanotAvailable_b) return false;

  if (deploymentId != "" && assetUrl != "") {
    reportOtaStart();

    downloadFirmware();
    if (otaError) return false;

    if (!otaFromEC200U()) return false;
  } else {
    Serial.println("⚠️ No OTA available");
    return false;
  }

  return true;
}

bool OTA_Initiat_Start() {
  int retryCount = 0;

  while (true) {
    if (runOtaFlow()) {
      Serial.println("✅ OTA flow completed successfully!");
      break;
    }

    retryCount++;
    Serial.printf("❌ OTA attempt %d failed. Retrying in 5 seconds...\n", retryCount);
    delay(2000);
    if (!gOtanotAvailable_b) {
      if (retryCount >= MAX_OTA_RETRIES) {

        Serial.println("⚠️ OTA failed 5 times. Restarting ESP32...");

        ESP.restart();
      }
    } else {

      return false;
    }
  }
}


void OTA_Initiate_Process() {
  if (!digitalRead(BUTTON_SW)) {
    if (!otaInitiateFlag) {
      OTA_Initiate_Time = millis();
      otaInitiateFlag = true;
    }

    if ((millis() - OTA_Initiate_Time) >= 10000) {
      OTA_Initiate_Time = 0;
      OTA_START_FLAG = 1;
      otaInitiateFlag = false;
      gfotaDelay_ul = millis();
      String data = readEC200UResponse(10000);
      Buzzer_LID_OFF();
      if (SDCardTaskHandle) {
        vTaskDelete(SDCardTaskHandle);
        SDCardTaskHandle = NULL;
        SPI.end();
      }
      currentState = STATE_FOTA;
    }
  } else {
    OTA_Initiate_Time = 0;
    otaInitiateFlag = false;
  }
}

void wakeup_process() {
  deviceActive = !deviceActive;
  buttonPressed = false;
  if (deviceActive) {
    DBG_PRINTLN("Loop: Device is active...");  // Print waking up message
    digitalWrite(LED_PIN, HIGH);
    Buzzer_LID_ON();
    ledcWrite(TEC_Channel, TEC_dutyCycle);
    ledcWrite(HS_FAN_Channel, HS_dutyCycle);  // HSFAN 50%
    ledcWrite(CS_FAN_Channel, CS_dutyCycle);  // CSFAN 50%
    currentState = STATE_DISCHARGE;
  } else {
    Sleep_state();
  }
  // Reset the button press flag
  buttonPressed = false;
}

void Load_Off() {
  for (int i = 0; i < 6; i++) {
    turnAllLEDsOff();
    delay(50);  // Delay for visual effect
  }
  led_count = 0;
  ledcWrite(CS_FAN_Channel, 0);
  ledcWrite(HS_FAN_Channel, 0);
  ledcWrite(TEC_Channel, 0);
  ledcWrite(BUZZER_channel, 0);
  ws2812b.setPixelColor(0, ws2812b.Color(0, 0, 0));  // off
  ws2812b.show();
  digitalWrite(LED_PIN, LOW);
  esp_task_wdt_reset();
}
void Sleep_state() {
  currentState = STATE_IDLE;
  DBG_PRINTLN("Loop: Device is inactive...");  // Print going to sleep message
  Buzzer_LID_OFF();
  while (!deviceActive) {
    buttonPressed = false;
    Load_Off();
    if (GPS_flag == 1)
      location_f();
    if (network_stage == 1 || network_stage == 3)
      Sleep_Data_Logging(filename_1);
    else if (network_stage == 2 || network_stage == 4)
      Sleep_Data_Logging(filename_2);

    esp_task_wdt_reset();
    if (buttonPressed) {
      delay(50);
      buttonPressed = false;
      DBG_PRINTLN("device is reactive:");
      Buzzer_LID_ON();
      deviceActive = true;
      currentState = STATE_DISCHARGE;
    }
  }
}

void logStateChange(SystemState newState) {
  if (newState != lastState) {
    DBG_PRINT("State changed: ");
    DBG_PRINT(stateNames[lastState]);
    DBG_PRINT(" -> ");
    DBG_PRINTLN(stateNames[newState]);
    lastState = newState;
    stateEntryTime = millis();
  }
}

bool SOC_CHECK_F() {

    // Enter low state
    if (gSOC <= 10) {
        gLowerSocCheckMeet_b = 1;
    }

    // Exit low state
    else if (gSOC >= 15) {
        gLowerSocCheckMeet_b = 0;
    }

    return gLowerSocCheckMeet_b;
}


void loop() {
  logStateChange(currentState);

  switch (currentState) {
    case STATE_INIT:
      switch (currentState_Init) {
        case STATE_INIT_INITIATE:
          currentState_Init = STATE_INIT_PROCESS;
          break;
        case STATE_INIT_PROCESS:
          Temperature_reading();
          EC200_Setup();
          syncTimeFromEC200U();
          currentState_Init = STATE_INIT_COMPLETE;
          break;
        case STATE_INIT_COMPLETE:
          currentState = STATE_INITIAL_COMPLETE;
          break;
        default:
          break;
      }
      break;
    case STATE_INITIAL_COMPLETE:
      
        currentState = STATE_IDLE;
      // if (!digitalRead(CHARGER_DOCK)) {
      //   currentState = STATE_CHARGING;
      // }
      

      break;
    case STATE_CHARGING:
      // Charger_Connected = 1;
      // if (digitalRead(CHARGER_DOCK)) {
      //   currentState = STATE_IDLE;
      // } else {
      //   currentState = STATE_CHARGING;
      // }
      // Load_Off();
      // OTA_Initiate_Process();
      // if (network_stage == 1 || network_stage == 3)
      //   Sleep_Data_Logging(filename_1);
      // if (network_stage == 2 || network_stage == 4)
      //   Sleep_Data_Logging(filename_2);
      break;

    case STATE_LOW_BATTERY:
      LOW_SOC_F();
      if (!SOC_CHECK_F()) {
        
        currentState = previousState;   // Go back correctly
        
      }
      // if (!digitalRead(CHARGER_DOCK)) {
      //   currentState = STATE_CHARGING;
      // }
      break;

    case STATE_IDLE:

      Sleep_state();

      if (SOC_CHECK_F()) {
        previousState = currentState;
        currentState = STATE_LOW_BATTERY;
      }
      // if (!digitalRead(CHARGER_DOCK)) {
      //   currentState = STATE_CHARGING;
      // }
      if (deviceActive) {
        currentState = STATE_DISCHARGE;
      }
      break;

    case STATE_DISCHARGE:
      //Charger_Connected = 0;
      if (buttonPressed) {
        buttonPressed = false;         // Reset flag to avoid repeated triggers
        deviceActive = !deviceActive;  // Toggle device state

        if (!deviceActive) {
          Serial.println("🛌 Device going to sleep...");
          delay(200);
          previousState = currentState;
          currentState = STATE_IDLE;
          break;
        }
      }
      esp_task_wdt_reset();
      Temperature_reading();
      Current_values();
      PI_ALGO();
      HS_Fan();
      CS_Fan();
      TEC_COLD();
      LED_INDI();
      RGB_indicator();
      Load_Status();
      DATA_LOGGING_CHECK();
      LOAD_FAULT_CHECK();

      // if (!deviceActive) {
      //   currentState = STATE_IDLE;
      // }
      if (SOC_CHECK_F()) {
        previousState = currentState;
        currentState = STATE_LOW_BATTERY;
      }
      // if (!digitalRead(CHARGER_DOCK)) {
      //   currentState = STATE_CHARGING;
      // }
      if ((digitalRead(LID) == LOW)) {
        lidWasLow = false;
        currentState = STATE_LID_OPEN;
      }
      // if (FAULT_CODE != 0) {
      //   currentState = STATE_FAULT;
      // } else {
      //   FAULT_CODE = 0;
      //   for (int i = 0; i < 5; i++) {
      //     sensorFaultFlag[i] = 0;
      //   }
      // }
      if (GPS_flag == 1) {
        location_f();
      }

      // if (buttonPressed) {
      //   delay(200);
      //   currentState = STATE_IDLE;
      // }

      break;

    case STATE_LID_OPEN:
      LID_STATUS_F();
      if (digitalRead(LID) == HIGH) {
        lidWasLow = true;
        currentState = STATE_DISCHARGE;
      }
      break;
    case STATE_FAULT:
      DATA_LOGGING_CHECK();
      LOAD_FAULT_CHECK();
      if (FAULT_CODE == 0) {
        currentState = STATE_DISCHARGE;
      }
      break;
    case STATE_FOTA:
      {
        if ((millis() - gfotaDelay_ul) >= 20000)  // <-- FIXED ORDER
        {
          digitalWrite(PWR, HIGH);
          delay(2000);
          digitalWrite(PWR, LOW);
          delay(5000);

          OTA_Initiat_Start();
        }
        break;
      }

    default:
      esp_task_wdt_reset();
      break;
  }
}

void LID_STATUS_F() {
  if (digitalRead(LID) == LOW) {
    esp_task_wdt_reset();
    TEC_dutyCycle = 0;
    CS_dutyCycle = 0;
    HS_dutyCycle = 0;
    ledcWrite(CS_FAN_Channel, 0);  // Stop all PWM channels
    ledcWrite(HS_FAN_Channel, 0);
    ledcWrite(TEC_Channel, 0);
    if (!lidWasLow) {
      lidWasLow = true;
      lidLowStartTime = millis();
    }
    if (millis() - lidLowStartTime >= 20000) {
      BuzzerTimer++;
      if (BuzzerTimer >= 20000) {
        Buzzer_LID_ON();
        BuzzerTimer = 0;
      }
    }
  }
}

void LOW_SOC_F() {
  Charger_Connected = 1;
  esp_task_wdt_reset();
  ledcWrite(CS_FAN_Channel, 0);
  ledcWrite(HS_FAN_Channel, 0);
  ledcWrite(TEC_Channel, 0);
  ledcWrite(BUZZER_channel, 0);
  //DBG_PRINTLN("Connect charger");
  ws2812b.setPixelColor(0, ws2812b.Color(0, 0, 0));  // Red
  ws2812b.show();
  digitalWrite(LED_PIN, LOW);
  LED_INDI();
  esp_task_wdt_reset();
  if (network_stage == 1 || network_stage == 3)
    Sleep_Data_Logging(filename_1);
  if (network_stage == 2 || network_stage == 4)
    Sleep_Data_Logging(filename_2);
}


void DATA_LOGGING_CHECK() {
  if (network_stage == 1 || network_stage == 3)
    DATA_LOGGING(filename_1);
  if (network_stage == 2 || network_stage == 4)
    DATA_LOGGING(filename_2);
}

void DATA_LOGGING(const char* dataFileName) {
  unsigned long currentTime = millis();
  if (currentTime - previousLogTime >= logInterval_A) {
    previousLogTime = currentTime;
    //myFile = SD.open(dataFileName, FILE_APPEND);
    DBG_PRINT("timestamp: ");
    DBG_PRINTLN(time(NULL));
    DBG_PRINT("gSOC: ");
    DBG_PRINTLN(gSOC);
    DBG_PRINT("fault: ");
    DBG_PRINTLN(FAULT_CODE);
    DBG_PRINT("gVoltage: ");
    DBG_PRINTLN(gVoltage);
    DBG_PRINT("gCurrent: ");
    DBG_PRINTLN(gCurrent);
    DBG_PRINT("TEC_ISNS_current: ");
    DBG_PRINTLN(TEC_ISNS_current);
    DBG_PRINT("HSFAN_ISNS_current: ");
    DBG_PRINTLN(HSFAN_ISNS_current);
    DBG_PRINT("CSFAN_ISNS_current: ");
    DBG_PRINTLN(CSFAN_ISNS_current);
    DBG_PRINT("PCB_TEMP: ");
    DBG_PRINTLN(temperatureCelsius[0]);
    DBG_PRINT("FLASKTOP_TEMP: ");
    DBG_PRINTLN(temperatureCelsius[3]);
    DBG_PRINT("HEATSINK_TEMP: ");
    DBG_PRINTLN(temperatureCelsius[2]);
    DBG_PRINT("COLDSINK_TEMP: ");
    DBG_PRINTLN(temperatureCelsius[1]);
    DBG_PRINT("FLASKBOTTOM_TEMP: ");
    DBG_PRINTLN(temperatureCelsius[4]);
    DBG_PRINT("Flask_avg_temp: ");
    DBG_PRINTLN(Flask_avg_temp);
    DBG_PRINT("TEC Status: ");
    DBG_PRINTLN(TEC_Status);
    DBG_PRINT("HS FAN Ststus: ");
    DBG_PRINTLN(HS_FAN_Status);
    DBG_PRINT("CS FAN Status: ");
    DBG_PRINTLN(CS_FAN_Status);
    DBG_PRINT("CS_dutyCycle: ");
    DBG_PRINTLN(CS_dutyCycle);
    DBG_PRINT("HS_dutyCycle: ");
    DBG_PRINTLN(HS_dutyCycle);
    DBG_PRINT("TEC_dutyCycle: ");
    DBG_PRINTLN(TEC_dutyCycle);
    if ((longDecimal >= 0.1) && (latDecimal >= 0.1)) {
      DBG_PRINT("longDecimal: ");
      DBG_PRINTLN(longDecimal);
      DBG_PRINT("latDecimal: ");
      DBG_PRINTLN(latDecimal);
    }

    myFile = SD.open(dataFileName, FILE_APPEND);
    if (myFile) {
      myFile.print(time(NULL));
      myFile.print(",");
      myFile.print(FAULT_CODE);
      myFile.print(",");
      myFile.print(gSOC);
      myFile.print(",");
      myFile.print(gVoltage);
      myFile.print(",");
      myFile.print(gCurrent);
      myFile.print(",");
      myFile.print(TEC_ISNS_current);
      myFile.print(",");
      myFile.print(HSFAN_ISNS_current);
      myFile.print(",");
      myFile.print(CSFAN_ISNS_current);
      myFile.print(",");
      myFile.print(temperatureCelsius[0]);
      myFile.print(",");
      myFile.print(temperatureCelsius[3]);
      myFile.print(",");
      myFile.print(temperatureCelsius[2]);
      myFile.print(",");
      myFile.print(temperatureCelsius[1]);
      myFile.print(",");
      myFile.print(temperatureCelsius[4]);
      myFile.print(",");
      myFile.print(Flask_avg_temp);
      myFile.print(",");
      myFile.print(TEC_Status);
      myFile.print(",");
      myFile.print(HS_FAN_Status);
      myFile.print(",");
      myFile.print(CS_FAN_Status);
      myFile.print(",");
      myFile.print(TEC_dutyCycle);
      myFile.print(",");
      myFile.print(HS_dutyCycle);
      myFile.print(",");
      if ((longDecimal >= 0.1) && (latDecimal >= 0.1)) {
        myFile.print(CS_dutyCycle);
        myFile.print(",");
        myFile.print(latDecimal, 6);
        myFile.print(",");
        myFile.println(longDecimal, 6);
      } else {
        myFile.println(CS_dutyCycle);
      }
      myFile.close();
    } else {
      DBG_PRINTLN("Error opening file for appending");
    }
  }
}

void Load_Status() {
  if (TEC_dutyCycle == 0)
    TEC_Status = 0;
  else
    TEC_Status = 1;
  if (CS_dutyCycle == 0)
    CS_FAN_Status = 0;
  else
    CS_FAN_Status = 1;
  if (HS_dutyCycle == 0)
    HS_FAN_Status = 0;
  else
    HS_FAN_Status = 1;
}

void Sleep_Data_Logging(const char* dataFileName) {
  unsigned long currentTime = millis();
  if (currentTime - previousLogTime >= logInterval_S) {
    previousLogTime = currentTime;
    DBG_PRINT("timestamp: ");
    DBG_PRINTLN(time(NULL));
    DBG_PRINT("fault: ");
    DBG_PRINTLN(fault);
    DBG_PRINT("gSOC: ");
    DBG_PRINTLN(gSOC);
    DBG_PRINT("battery_voltage : ");
    DBG_PRINTLN(gVoltage);
    DBG_PRINT("gCurrent: ");
    DBG_PRINTLN(gCurrent);
    if ((longDecimal >= 0.1) && (latDecimal >= 0.1)) {
      DBG_PRINT("longDecimal: ");
      DBG_PRINTLN(longDecimal);
      DBG_PRINT("latDecimal: ");
      DBG_PRINTLN(latDecimal);
    }
    esp_task_wdt_reset();
    timestamp = millis();
    myFile = SD.open(dataFileName, FILE_APPEND);
    if (myFile) {

      myFile.print(time(NULL));  // timestamp
      myFile.print(",");
      myFile.print(fault);
      myFile.print(",");
      myFile.print(gSOC);
      myFile.print(",");
      myFile.print(gVoltage);
      myFile.print(",");
      myFile.print(gCurrent);

      // Leave remaining fields empty but keep commas
      myFile.print(",,,,,,,,,,,,,,,");  // adjust count to match normal log

      // GPS same as normal logging
      if ((longDecimal >= 0.1) && (latDecimal >= 0.1)) {
        myFile.print(",");
        myFile.print(latDecimal, 6);
        myFile.print(",");
        myFile.println(longDecimal, 6);
      } else {
        myFile.println();
      }
    }
  }
}