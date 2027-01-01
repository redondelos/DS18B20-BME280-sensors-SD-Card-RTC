#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <SPI.h>
#include <SD.h>
#include <RTClib.h>

// ESP32 I2C pins
#define SDA_PIN 21
#define SCL_PIN 22

void i2cScanner();

// ==============================================================
//                  RTC MODULE CONFIGURATION
// --------------------------------------------------------------
// Create RTC object
RTC_DS3231 rtc;
void initializeRTC();
void printDateTime();
String getDateTime();
bool rtcReady = false;

// ==============================================================
//                    SD CARD MODULE CONFIG
// --------------------------------------------------------------
// NOTE: SD Card must be in MS-DOS (FAT32) format
// --------------------------------------------------------------
// SPI pin configuration
#define SD_CS 13
#define SD_MOSI 23
#define SD_MISO 19
#define SD_SCK 18

void initializeSD();
void retrieveCardInfo();
bool sdReady = false;

// Define file path
const char *filePath = "/measurements_rtc_new_sd.csv";
// Create CSV
void createCSV(const char *filePath);
// Append test data to CSV
void appendCSV(const char *filePath);
// Save sensor data to CSV
void saveToSd(float temperatureDS18B20_1, float temperatureBME280, float humidity, float pressure, const char *filePath);

// Check if card is inserted
bool isSdCardPresent();
// SD card monitoring interval
const unsigned long SD_CHECK_INTERVAL = 5000;
unsigned long lastSDCheck = 0;
// ==============================================================

// ==============================================================
//                          DS18B20 Sensor
// --------------------------------------------------------------
#define ONE_WIRE_BUS 4
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);

// Declare a struct to define the values that sensor reading function should return
struct DS18B20Readings
{
  float t;
  bool valid;
};

// Declare a function to return sensor reading values
DS18B20Readings readDS18B20();

DS18B20Readings readOnlyDS18B20();
bool DS18B20_1_present = false;
bool DS18B20_1_menu = false;

// Declare function to print things in serial monitor
void printSerialDS18B20(float temperatureDS18B20_1);
// ==============================================================

// ==============================================================
//                          BME280 Sensor
// --------------------------------------------------------------
#define SEALEVELPRESSURE_HPA (1013.25) // hPa
Adafruit_BME280 bme;

// Declare a struct to define the values that sensor reading function should return
struct BME280Readings
{
  float t;
  float h;
  float p;
  bool valid;
};

// Declare a function to return sensor reading values
BME280Readings readBME280();

BME280Readings readOnlyBME280();
bool BME280_menu = false;

// Declare function to print things in serial monitor
void printSerialBME280(float t, float h, float p);
// ==============================================================

// ================================================================================================
//                           OLED DISPLAY
// ================================================================================================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, /* reset= */ U8X8_PIN_NONE);

// 'altitude', 16x16px
const unsigned char epd_bitmap_altitude[] PROGMEM = {
    0x00, 0x00, 0x01, 0x80, 0x03, 0xc0, 0x07, 0xe0, 0x01, 0x80, 0x01, 0x80, 0x01, 0x80, 0x00, 0x00,
    0x01, 0x80, 0x02, 0x40, 0x04, 0x20, 0x08, 0x10, 0x10, 0x08, 0x20, 0x04, 0x7f, 0xfe, 0x00, 0x00};
// 'humidity', 16x16px
const unsigned char epd_bitmap_humidity[] PROGMEM = {
    0x00, 0x00, 0x01, 0x80, 0x02, 0x40, 0x02, 0x40, 0x04, 0x20, 0x04, 0x20, 0x08, 0x10, 0x0e, 0x30,
    0x16, 0x48, 0x10, 0x88, 0x11, 0x08, 0x12, 0x68, 0x0c, 0x70, 0x04, 0x20, 0x03, 0xc0, 0x00, 0x00};
// 'pressure', 16x16px
const unsigned char epd_bitmap_pressure[] PROGMEM = {
    0x00, 0x00, 0x07, 0xe0, 0x18, 0x18, 0x21, 0x84, 0x20, 0x04, 0x48, 0x12, 0x40, 0x22, 0x40, 0x42,
    0x50, 0x8a, 0x41, 0x82, 0x41, 0x82, 0x20, 0x04, 0x20, 0x04, 0x18, 0x18, 0x07, 0xe0, 0x00, 0x00};
// 'thermometer', 16x16px
const unsigned char epd_bitmap_thermometer[] PROGMEM = {
    0x00, 0x00, 0x01, 0x80, 0x02, 0x40, 0x02, 0x70, 0x02, 0x40, 0x02, 0x40, 0x03, 0xf0, 0x03, 0xc0,
    0x03, 0xc0, 0x03, 0xc0, 0x05, 0xa0, 0x07, 0xe0, 0x07, 0xe0, 0x03, 0xc0, 0x01, 0x80, 0x00, 0x00};
// 'weather_sensor', 16x16px
const unsigned char epd_bitmap_weather_sensor[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x1f, 0xf8, 0x10, 0x08, 0x71, 0x0e, 0x11, 0x88, 0x13, 0x88, 0x73, 0xce,
    0x17, 0xc8, 0x17, 0xc8, 0x73, 0x8e, 0x10, 0x08, 0x10, 0x08, 0x1f, 0xf8, 0x00, 0x00, 0x00, 0x00};
// 'sdCard', 16x16px
const unsigned char epd_bitmap_sdCard[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x0f, 0xc0, 0x10, 0x10, 0x1a, 0xc0, 0x1a, 0xc8, 0x10, 0x08, 0x10, 0x08,
    0x10, 0x08, 0x10, 0x08, 0x10, 0x08, 0x10, 0x08, 0x10, 0x08, 0x1f, 0xf8, 0x00, 0x00, 0x00, 0x00};
// 'clock', 16x16px
const unsigned char epd_bitmap_clock[] PROGMEM = {
    0x00, 0x00, 0x01, 0x00, 0x06, 0x30, 0x18, 0x18, 0x10, 0x8c, 0x20, 0x04, 0x20, 0x04, 0x20, 0x80,
    0x00, 0x62, 0x20, 0x04, 0x20, 0x04, 0x10, 0x0c, 0x18, 0x18, 0x0c, 0x70, 0x00, 0x00, 0x00, 0x00};

// ' border', 128x20px
const unsigned char epd_bitmap__border[] PROGMEM = {
    0x07, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf0,
    0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04,
    0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08,
    0x07, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xf0};

// Array of all bitmaps for convenience. (Total bytes used to store images in PROGMEM = 432)
const unsigned char *bitmapIcons[7] = {
    epd_bitmap_weather_sensor,
    epd_bitmap_thermometer,
    epd_bitmap_sdCard,
    epd_bitmap_clock,
};

// Array of all items strings
const int NUM_ITEMS = 4;
char menuItems[NUM_ITEMS][20] = {
    {"BME280 Sensor"},
    {"DS18B20 Sensor"},
    {"SD Card Config"},
    {"Date & Time"},
};

const int NUM_ITEMS_UNITS = 2;
char menuItemsBME280[NUM_ITEMS_UNITS][20] = {
    {"SI Units"},
    {"USCS Units"},
};

int mainScreens[4] = {
    1, // BME280 Sensor
    2, // DS18B20 Sensor
    3, // SD Card Config
    4, // Date & Time
};

int BME280Screens[2]{
    10,  // SI
    100, // USCS
};

int DS18B20Screens[2]{
    20,  // SI
    200, // USCS
};

// Buttons
#define BUTTON_UP 27
#define BUTTON_ENTER 26
#define BUTTON_DOWN 25
#define BUTTON_SET 33

void buttonLogic();
void buttonLogicUnits();

void menuHandling(float temperatureBME280, float pressure, float humidity, float temperatureDS18B20);
void mainMenu();
bool mainScreen = true;

void menu1();
bool units = false;
void menu1_2_SI(float temperature); // Temperature ºC
void menu1_3_SI(float pressure);    // Pressure hPa
void menu1_4_SI(float humidity);    // Humidity %

void menu1_2_USCS(float temperature); // Temperature ºF
void menu1_3_USCS(float pressure);    // Pressure psi
void menu1_4_USCS(float humidity);    // Humidity %

void menu2();
void menu2_1_SI(float temperature);   // Temperature in ºC
void menu2_1_USCS(float temperature); // Temperature in ºF

void menu3();

void menu4();
void menu4_2();

int buttonUpClicked = 0;    // only perform action when button is clicked, and wait until another press
int buttonEnterClicked = 0; // same as above
int buttonDownClicked = 0;  // same as above

// Item selection counters of main menu
int itemSelected = 0; // Which item in the menu is selected
int itemSelPrevious;  // previous item - item before the selected one
int itemSelNext;      // nex item - item after the selected one

// Screen selection
int current_screen = 0; // Navigating through menus

// WARNING BITMAPS
// --------------------------------------------------------------
// 14x14
const unsigned char warning[] PROGMEM = {
    0x00, 0x00, 0x01, 0x00, 0x03, 0x80, 0x03, 0x80, 0x07, 0xc0, 0x0e, 0xe0, 0x0e, 0xe0, 0x1e, 0xf0,
    0x1e, 0xf0, 0x3f, 0xf8, 0x7f, 0xfc, 0x7e, 0xfc, 0x7f, 0xfc, 0x7f, 0xfc, 0x00, 0x00};
// ================================================================================================

// Time interval for sensor reading
const unsigned long INTERVAL = 1000; // ms
unsigned long lastRun = 0;

// Time interval for data saving
const unsigned long INTERVAL_DATA = 10000; // ms
unsigned long lastRun_data = 0;
// ==============================================================

void setup()
{
  Serial.begin(115200);

  delay(2000);

  // Initialize SDA and SCL pins
  Wire.begin(SDA_PIN, SCL_PIN); // SDA, SCL

  // DS18B20 sensor
  sensors.begin();

  Serial.println("DS18B20 ready.");

  // BME 280 sensor
  Wire.begin(21, 22); // SDA, SCL
  if (!bme.begin(0x76))
  {
    Serial.println("BME280 not found. Check wiring/address.");
    while (1)
      ;
  }
  Serial.println("BME280 ready.");

  // Initialize SPI with our selected pins
  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);

  Serial.println("SPI initialized.");

  // -------------------------------------------------
  // Initialize RTC Module
  // -------------------------------------------------
  initializeRTC();

  // -------------------------------------------------
  // Initialize SD Card
  // -------------------------------------------------
  initializeSD();
  retrieveCardInfo();
  // -------------------------------------------------

  // -------------------------------------------------
  //              Initialize CSV file
  // -------------------------------------------------
  // Create csv file and headers
  createCSV(filePath);
  // -------------------------------------------------

  // -------------------------------------------------
  // Append test data to SD card
  // -------------------------------------------------
  // appendCSV(filePath);
  // -------------------------------------------------

  // Scan I2C devices
  i2cScanner();

  // Buttons
  pinMode(BUTTON_UP, INPUT_PULLUP);
  pinMode(BUTTON_ENTER, INPUT_PULLUP);
  pinMode(BUTTON_DOWN, INPUT_PULLUP);

  // Initialize OLED Display
  u8g2.begin();
  u8g2.enableUTF8Print(); // Necesario para u8g2.print() con UTF-8
  u8g2.setColorIndex(1);

  delay(1000);
}

void loop()
{
  DS18B20Readings readingsDS18B20_1 = readOnlyDS18B20();
  BME280Readings readingsBME280 = readBME280();
  menuHandling(readingsBME280.t, readingsBME280.p, readingsBME280.h, readingsDS18B20_1.t);

  if (millis() - lastRun >= INTERVAL)
  {
    lastRun = millis();

    // Get values from DS18B20 sensor
    // DS18B20Readings readingsDS18B20_1 = readDS18B20();

    // Get values from BME280 sensor
    // BME280Readings readingsBME280 = readBME280();

    // Print DS18B20 values in serial monitor
    if (DS18B20_1_present)
    {
      printSerialDS18B20(readingsDS18B20_1.t);
    }
    else
    {
      Serial.println("Error: sensor not found");
    }

    Serial.print("Current screen: ");
    Serial.println(current_screen);

    // Print BME280 values in serial monitor
    printSerialBME280(readingsBME280.t, readingsBME280.h, readingsBME280.p);
    printDateTime();

    // Check for SD Card presence
    isSdCardPresent();

    // OLED display

    if (millis() - lastRun_data >= INTERVAL_DATA)
    {
      lastRun_data = millis();

      // Save data to SD Card
      if (sdReady && rtcReady && readingsDS18B20_1.valid && readingsBME280.valid)
      {
        saveToSd(readingsDS18B20_1.t, readingsBME280.t, readingsBME280.h, readingsBME280.p, filePath);
      }
      else
      {
        Serial.println("Measurement not saved: SD or RTC unavailable, or a sensor is failing.");
      }
    };
  };

  // Handle button pressing and item selection logic
  buttonLogic();
  buttonLogicUnits();
};

DS18B20Readings readDS18B20()
{
  // Request temperature conversion - non-blocking / async
  Serial.println("Before NON-blocking/async requestForConversion");
  unsigned long start = millis();
  sensors.setWaitForConversion(false); // makes it async

  sensors.requestTemperatures();

  sensors.setWaitForConversion(true);
  unsigned long stop = millis();
  Serial.println("After NON-blocking/async requestForConversion");
  Serial.print("Time used: ");
  Serial.println(stop - start);
  Serial.println();

  float tempC = sensors.getTempCByIndex(0);

  if (tempC == DEVICE_DISCONNECTED_C)
  {
    Serial.println("Error: sensor not found");
    return {NAN, false};
  };

  float t = tempC;

  return {t, true};
};

DS18B20Readings readOnlyDS18B20()
{
  sensors.setWaitForConversion(false); // makes it async
  sensors.requestTemperatures();
  sensors.setWaitForConversion(true);

  float tempC = sensors.getTempCByIndex(0);

  if (tempC == DEVICE_DISCONNECTED_C)
  {
    // Serial.println("Error: sensor not found");
    DS18B20_1_present = false;
    return {NAN, false};
  };
  DS18B20_1_present = true;

  float t = tempC;

  return {t, true};
}

BME280Readings readBME280()
{
  // Read temperature as Celsius (the default)
  float t = bme.readTemperature();
  // Read humidity (%)
  float h = bme.readHumidity();
  // Read pressure (divided by 100 to get hPa)
  float p = bme.readPressure() / 100.0F;

  // Check if any reads failed and exit early (to try again).
  if (isnan(t) || isnan(h) || isnan(p))
  {
    Serial.println(F("Failed to read from DHT sensor!"));
    return {0, 0, 0, false};
  }

  return {t, h, p, true};
};

void printSerialDS18B20(float temperatureDS18B20_1)
{
  Serial.print(F("Temperature: "));
  Serial.println(temperatureDS18B20_1);
};

void printSerialBME280(float t, float h, float p)
{
  Serial.print(F("Temperature: "));
  Serial.println(t);
  Serial.print(F("Humidity: "));
  Serial.println(h);
  Serial.print(F("Pressure: "));
  Serial.println(p);
};

void initializeSD()
{
  // SD CARD MODULE CONFIG
  Serial.println("\n--- SD CARD DIAGNOSTICS ---");
  // Initialize SD card at a conservative SPI frequency (1 MHz)
  if (!SD.begin(SD_CS, SPI, 1000000))
  {

    Serial.println("ERROR: SD card initialization failed!");
    sdReady = false;

    // Check whether a card was detected
    if (SD.cardType() == CARD_NONE)
    {
      Serial.println("No SD card detected.");
    }

    return;
  }

  Serial.println("SUCCESS: SD card initialized!");
  sdReady = true;
}

bool isSdCardPresent()
{
  // Don't check the SD card on every loop iteration
  if (millis() - lastSDCheck < SD_CHECK_INTERVAL)
  {
    return sdReady;
  }

  lastSDCheck = millis();

  if (sdReady)
  {
    // 1. Try opening the root directory to see if the mounted card is still there
    File root = SD.open("/");
    if (root)
    {
      root.close();
      return true; // Card is still inserted; do NOT call SD.end()
    }

    Serial.println("SD card disconnected!");

    SD.end();
    sdReady = false;
  }

  // If the card was unavailable, attempt reconnection
  Serial.println("Attempting SD card reconnection...");

  if (SD.begin(SD_CS, SPI, 1000000))
  {
    Serial.println("SD card reconnected!");
    sdReady = true;
    return true;
  }

  Serial.println("SD card still unavailable.");

  return false;
}

void retrieveCardInfo()
{
  // Retrieve card information
  uint8_t cardType = SD.cardType();

  Serial.print("Card type: ");

  if (cardType == CARD_MMC)
  {
    Serial.println("MMC");
  }
  else if (cardType == CARD_SD)
  {
    Serial.println("SDSC");
  }
  else if (cardType == CARD_SDHC)
  {
    Serial.println("SDHC / SDXC");
  }
  else
  {
    Serial.println("Unknown");
  }

  uint64_t cardSize = SD.cardSize() / (1024 * 1024);

  Serial.print("Card capacity: ");
  Serial.print(cardSize);
  Serial.println(" MB");
}

void initializeRTC()
{
  if (!rtc.begin())
  {
    Serial.println("ERROR: RTC not detected!");
    rtcReady = false;
    return;
  }

  Serial.println("RTC detected successfully!");
  rtcReady = true;

  Serial.print("RTC lost power flag: ");
  Serial.println(rtc.lostPower());

  Serial.print("Compilation date: ");
  Serial.println(F(__DATE__));

  Serial.print("Firmware compilation time: ");
  Serial.println(F(__TIME__));

  // Check whether the RTC lost power
  if (rtc.lostPower())
  {
    Serial.println("RTC lost power. Setting compile time...");

    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)) + TimeSpan(0, 0, 0, 15));
  }
}

void printDateTime()
{
  // Read current date and time
  DateTime now = rtc.now();

  char dateBuffer[11];
  char timeBuffer[9];

  sprintf(dateBuffer, "%04d-%02d-%02d",
          now.year(), now.month(), now.day());

  sprintf(timeBuffer, "%02d:%02d:%02d",
          now.hour(), now.minute(), now.second());

  Serial.print("Date: ");
  Serial.print(dateBuffer);

  Serial.print(" | Time: ");
  Serial.println(timeBuffer);
}

String getDateTime()
{
  // Read current date and time
  DateTime now = rtc.now();

  char buff[21];

  snprintf(buff, sizeof(buff), "%04d-%02d-%02d,%02d:%02d:%02d",
           now.year(), now.month(), now.day(),
           now.hour(), now.minute(), now.second());
  return String(buff);
}

void createCSV(const char *filePath)
{
  if (sdReady)
  {
    // Create file and write headers if it doesn't exist
    if (!SD.exists(filePath))
    {
      File file = SD.open(filePath, FILE_WRITE);

      if (!file)
      {
        Serial.println("Error creating CSV file!");
        sdReady = false;
        return;
      }

      Serial.println("Creating CSV file...");

      file.println("Date,Time,Temperature_DS18B20,Temperature_BME280,Humidity,AtmPressure");

      file.close();

      Serial.println("CSV headers written successfully!");
    }
    Serial.println("CSV file already exists");
  }
}

void saveToSd(float temperatureDS18B20_1, float temperatureBME280, float humidity, float pressure, const char *filePath)
{
  // Open file to append test measurements
  File file = SD.open(filePath, FILE_APPEND);

  if (!file)
  {
    Serial.println("Error opening CSV file!");

    sdReady = false;
    SD.end();

    return;
  }

  file.print(getDateTime());
  file.print(",");
  file.print(temperatureDS18B20_1, 2);
  file.print(",");
  file.print(temperatureBME280, 2);
  file.print(",");
  file.print(humidity);
  file.print(",");
  file.println(pressure);

  file.close();

  Serial.println("Measurement saved to SD card.");
}

void i2cScanner()
{
  Serial.println();
  Serial.println("--- I2C SCANNER ---");
  Serial.println("Scanning I2C devices...");

  byte devicesFound = 0;

  // Scan all possible I2C addresses
  for (byte address = 1; address < 127; address++)
  {

    Wire.beginTransmission(address);

    byte error = Wire.endTransmission();

    if (error == 0)
    {
      Serial.print("Device found at address: 0x");

      if (address < 16)
      {
        Serial.print("0");
      }

      Serial.println(address, HEX);

      devicesFound++;
    }
  }

  Serial.println();

  if (devicesFound == 0)
  {
    Serial.println("No I2C devices found.");
  }
  else
  {
    Serial.print("Total devices found: ");
    Serial.println(devicesFound);
  }
}

void menuHandling(float temperature, float pressure, float humidity, float temperatureDS18B20)
{
  // u8g2.clearBuffer(); // clear the internal memory
  u8g2.firstPage();
  do
  {
    if (current_screen == 0)
    {
      mainMenu();
    }
    else if (current_screen == 1)
    {
      menu1();
    }
    else if (current_screen == 11)
    {
      menu1_2_SI(temperature);
    }
    else if (current_screen == 12)
    {
      menu1_3_SI(pressure);
    }
    else if (current_screen == 13)
    {
      menu1_4_SI(humidity);
    }
    else if (current_screen == 101)
    {
      menu1_2_USCS(temperature);
    }
    else if (current_screen == 102)
    {
      menu1_3_USCS(pressure);
    }
    else if (current_screen == 103)
    {
      menu1_4_USCS(humidity);
    }
    else if (current_screen == 2)
    {
      menu2();
    }
    else if (current_screen == 21)
    {
      menu2_1_SI(temperatureDS18B20);
    }
    else if (current_screen == 201)
    {
      menu2_1_USCS(temperatureDS18B20);
    }
    else if (current_screen == 3)
    {
      menu3();
    }
    else if (current_screen == 4)
    {
      menu4();
    }
    else if (current_screen == 40)
    {
      menu4_2();
    }
    else
    {
      current_screen = 0;
    }
  } while (u8g2.nextPage());
}

void buttonLogic()
{
  // Button logic
  if (current_screen == 0) // For main menu
  {
    if (digitalRead(BUTTON_UP) == LOW && buttonUpClicked == 0) // UP button is pressed
    {
      itemSelected -= 1;
      buttonUpClicked = 1;
    }
    if (itemSelected < 0)
    {
      itemSelected = NUM_ITEMS - 1;
    }

    if (digitalRead(BUTTON_DOWN) == LOW && buttonDownClicked == 0) // DOWN button is pressed
    {
      itemSelected += 1;
      buttonDownClicked = 1;
    }
    if (itemSelected >= NUM_ITEMS)
    {
      itemSelected = 0;
    }
  }
  // Enter button
  if (mainScreen)
  {
    if ((digitalRead(BUTTON_ENTER) == LOW) && (buttonEnterClicked == 0))
    {                         // Enter button clicked, jump between mainScreens
      buttonEnterClicked = 1; // set button to clicked to only perform the action once
      if (current_screen == 0)
      {
        current_screen = mainScreens[itemSelected];
      }
      else
      {
        current_screen = 0;
      }
    }
  }

  // Unclick buttons
  if ((digitalRead(BUTTON_UP) == HIGH) && (buttonUpClicked == 1))
  { // unclick
    buttonUpClicked = 0;
  }
  if ((digitalRead(BUTTON_DOWN) == HIGH) && (buttonDownClicked == 1))
  { // unclick
    buttonDownClicked = 0;
  }
  if ((digitalRead(BUTTON_ENTER) == HIGH) && (buttonEnterClicked == 1))
  { // unclick
    buttonEnterClicked = 0;
  }
}

void buttonLogicUnits()
{
  if (current_screen == 1 || current_screen == 2) // For submenu inside BME280 menu
  {
    units = true;
    mainScreen = false;

    if (digitalRead(BUTTON_UP) == LOW && buttonUpClicked == 0) // UP button is pressed
    {
      itemSelected -= 1;
      buttonUpClicked = 1;
    }
    if (itemSelected < 0)
    {
      itemSelected = NUM_ITEMS_UNITS - 1;
    }

    if (digitalRead(BUTTON_DOWN) == LOW && buttonDownClicked == 0) // DOWN button is pressed
    {
      itemSelected += 1;
      buttonDownClicked = 1;
    }
    if (itemSelected >= NUM_ITEMS_UNITS)
    {
      itemSelected = 0;
    }
  }

  // Enter button for BME280 sensor
  if ((digitalRead(BUTTON_ENTER) == LOW) && (buttonEnterClicked == 0))
  {
    // Enter button clicked, jump between screens
    buttonEnterClicked = 1; // set button to clicked to only perform the action once
    if (current_screen == 1)
    {
      BME280_menu = true; // Here so it goes to screen 0 only if in BME280 menu
      current_screen = BME280Screens[itemSelected];
      current_screen += 1;
      Serial.println(current_screen);
    }
    else if (current_screen == 11 || current_screen == 101)
    {
      current_screen += 1;
    }
    else if (current_screen == 12 || current_screen == 102)
    {
      current_screen += 1;
    }
    else if (current_screen == 13 || current_screen == 103)
    {
      current_screen = 0;
    }
    else if (units && BME280_menu)
    {
      current_screen = 0;
      Serial.println("Here I am!");
      units = false;
      BME280_menu = false;
      mainScreen = true;
    }

    // Enter button for DS18B20
    if (current_screen == 2)
    {
      DS18B20_1_menu = true; // Here so it goes to screen 0 only if in DS18B20_1 menu
      current_screen = DS18B20Screens[itemSelected];
      current_screen += 1;
      Serial.println(current_screen);
    }
    else if (current_screen == 21 || current_screen == 201)
    {
      current_screen += 1;
    }
    else if (current_screen == 22 || current_screen == 202)
    {
      current_screen += 1;
    }
    else if (current_screen == 23 || current_screen == 203)
    {
      current_screen = 0;
    }
    else if ((units) && (DS18B20_1_menu))
    {
      current_screen = 0;
      Serial.println("Here I am! DS18B20");
      units = false;
      DS18B20_1_menu = false;
      mainScreen = true;
    }
  }
}

void mainMenu()
{
  // Item selection logic
  itemSelPrevious = itemSelected - 1;
  itemSelNext = itemSelected + 1;
  if (itemSelPrevious < 0)
  {
    itemSelPrevious = NUM_ITEMS - 1;
  }
  if (itemSelNext >= NUM_ITEMS)
  {
    itemSelNext = 0;
  }

  // Selector
  u8g2.drawBitmap(1, 25, 128 / 8, 20, epd_bitmap__border);

  // Previous item
  u8g2.drawBitmap(5, 4, 16 / 8, 16, bitmapIcons[itemSelPrevious]);
  u8g2.setFont(u8g_font_7x14);
  u8g2.drawStr(23, 18, menuItems[itemSelPrevious]);

  // Selected item
  u8g2.drawBitmap(5, 26, 16 / 8, 16, bitmapIcons[itemSelected]);
  u8g2.setFont(u8g_font_7x14B);
  u8g2.drawStr(23, 40, menuItems[itemSelected]);

  // Next item
  u8g2.drawBitmap(5, 49, 16 / 8, 16, bitmapIcons[itemSelNext]);
  u8g2.setFont(u8g_font_7x14);
  u8g2.drawStr(23, 63, menuItems[itemSelNext]);
}

void menu1()
{
  // Item selection logic
  itemSelPrevious = itemSelected - 1;
  itemSelNext = itemSelected + 1;
  if (itemSelPrevious < 0)
  {
    itemSelPrevious = NUM_ITEMS_UNITS - 1;
  }
  if (itemSelNext >= NUM_ITEMS_UNITS)
  {
    itemSelNext = 0;
  }

  // Selector
  u8g2.drawBitmap(1, 25, 128 / 8, 20, epd_bitmap__border);

  // Previous item
  // u8g2.drawBitmap(5, 4, 16 / 8, 16, bitmapIcons[itemSelPrevious]);
  u8g2.setFont(u8g_font_7x14);
  u8g2.drawStr(23, 18, menuItemsBME280[itemSelPrevious]);

  // Selected item
  // u8g2.drawBitmap(5, 26, 16 / 8, 16, bitmapIcons[itemSelected]);
  u8g2.setFont(u8g_font_7x14B);
  u8g2.drawStr(23, 40, menuItemsBME280[itemSelected]);

  // Next item
  // u8g2.drawBitmap(5, 49, 16 / 8, 16, bitmapIcons[itemSelNext]);
  u8g2.setFont(u8g_font_7x14);
  u8g2.drawStr(23, 63, menuItemsBME280[itemSelNext]);
}

void menu1_2_SI(float temperature)
{
  u8g2.setCursor(0, 11);
  u8g2.print(temperature);
  u8g2.print(" \xB0"
             "C");
}

void menu1_3_SI(float pressure)
{
  u8g2.setCursor(0, 11);
  u8g2.print(pressure);
  u8g2.print(" hPa");
}

void menu1_4_SI(float humidity)
{
  u8g2.setCursor(0, 11);
  u8g2.print(humidity);
  u8g2.print("%");
}

void menu1_2_USCS(float temperature)
{
  u8g2.setCursor(0, 11);
  u8g2.print((temperature * 9 / 5) + 32);
  u8g2.print(" \xB0"
             "F");
}

void menu1_3_USCS(float pressure)
{
  u8g2.setCursor(0, 11);
  u8g2.print(pressure * 0.01450377);
  u8g2.print(" psi");
}

void menu1_4_USCS(float humidity)
{
  u8g2.setCursor(0, 11);
  u8g2.print(humidity);
  u8g2.print("%");
}

void menu2()
{
  menu1();
}

void menu2_1_SI(float temperature)
{
  u8g2.setCursor(0, 11);
  u8g2.print(temperature);
  u8g2.print(" \xB0"
             "C");
}

void menu2_1_USCS(float temperature)
{
  u8g2.setCursor(0, 11);
  u8g2.print((temperature * 9 / 5) + 32);
  u8g2.print(" \xB0"
             "F");
}

void menu3()
{
  u8g2.setCursor(0, 11);
  u8g2.print("SD Card Config");
  u8g2.sendBuffer();
}

void menu4()
{
  u8g2.setCursor(0, 11);
  u8g2.print("Date & Time");
  u8g2.sendBuffer();
}

void menu4_2()
{
  u8g2.setCursor(0, 11);
  u8g2.print("Second screen");
  u8g2.sendBuffer();
}

// void appendCSV(const char *filePath)
// {
//   // Open file to append test measurements
//   File file = SD.open(filePath, FILE_APPEND);

//   if (!file)
//   {
//     Serial.println("Error opening CSV file!");
//     return;
//   }

//   Serial.println("Writing test measurements...");

//   // Test measurement 1
//   file.println("1000,24.5,55.2,1012.4");

//   // Test measurement 2
//   file.println("2000,24.6,55.1,1012.5");

//   // Test measurement 3
//   file.println("3000,24.7,55.3,1012.3");

//   // Close file
//   file.close();

//   Serial.println("Measurements saved successfully!");
//   // -------------------------------------------------
// }