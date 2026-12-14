/*******************************************************************************
*   00_MasterPoopUpBuoy.ino
*
*   This file contains the master-code for the PopUpBuoys....
*
*   HARDWARE:
*   - ESP32-Wroom-32 (EZSBC).
*   - MicroSD Card Adapter
*   - x3 leds
*   - x3 push button
*   - State Solid Relay CN024D05 (crydom) x2
*   - GPS module (GY-NEO 6MV2)
*   - Kineis (KIM1: version V2)
*   - RTC module
*   - Step-UP converter (U3V16F5)
*
*   That is the V1 board. The same binary also runs the V2 (PopUp_board_cilinder_v9,
*   NEO-M8N GPS on its own switch, MAX17048 battery gauge); board.h tells them apart
*   at boot.
*
*    !!! IMPORTANT - Modify the secrets.h file for this project with your network connection and ThingSpeak channel details !!!

*
*   Matias Carandell (UPC)


******************************************************************************/
//IMPORTANT -- You must install the ESP32 board by Espressif Systems. Version 2.0.14! No newer!

#include "conf.h"
#include "board.h"
#include "secrets.h"
#include "logging.h"
#include "eeprom_store.h"
#include "gps.h"
#include "power_sleep.h"
#include "wifi_http.h"
#include "adc.h"
#include "ftp_download.h"
#include "usv_upload.h"
#include "val_mode.h"
#include "satellite_spp.h"
#include "satellite_tx.h"
#include "config.h"
#include "Arduino.h"
#include "SD.h"
#include <RTClib.h>
#include <NTPClient.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "ESP32_FTPClient.h"
#include <TinyGPSPlus.h>
#include "KIM.h"
#include "ARRIBADA.h"
#include "sat_module.h"
#include <EEPROM.h>
#include <Wire.h>


//------ Configuration FTP server -------------------------------------------------------------------------------------
  ESP32_FTPClient ftp(SECRET_FTP_SERVER_IP, SECRET_FTP_SERVER_USER, SECRET_FTP_SERVER_PASS);

//------ Configuration for GPS module ---------------------------------------------------------------------------------
  TinyGPSPlus gps;                                 // The TinyGPSPlus object
  HardwareSerial gpsSerial(1);                     // UART1 (UART0 = USB debug, UART2 = KIM); pins set in gpsSerialBegin()

//------ Configuration for the satellite transmitter -------------------------------------------------------------------
// The KIM1 shield and the Arribada Argos SMD wing share one socket, one UART and one enable GPIO,
// and are never fitted at the same time. Both drivers are built on the same serial port; sat_module.*
// probes at boot and routes every call to whichever one actually answered.
  HardwareSerial kimSerial(2);  // hard coded no library
  // false: the library must not drive an ON/OFF pin of its own. It hardcodes
  // GPIO12, a strapping pin wired on neither board, and it would also take over
  // opening the UART. The module's supply and ON/OFF are GPIO13 on both boards,
  // switched by the sketch, and sat_module.cpp opens the port.
  KIM KIM(&kimSerial, false);
  ARRIBADA Arribada(&kimSerial);

//------ Kineis TX params (PWR2/PWR3/AFMT/delayKIM, kineisMessage/kineisdataMessage, new_line) now owned by satellite_tx.cpp

//------ Define Kineis SPP Parameters ---------------------------------------------------------------------------------
  int secondsBeforeNextStatellite;
  int Decimal_CoverageDuration;
  int CoverageState;  // Variable used to stock in EEPROM the fact that there will be or not coverage when the buoy wakes up
  int Counter_FailGPS;
  int Counter_FailWIFI;
  String messageLogFile = "";  // Variable used to write in the LogFile
  int timeSending;
  int fileSendingTime;
  int waitSendingTime;
  String number = "";
  float MinElev = stdMinElev;   // conf.txt overrides; this is what an unreadable card falls back on
  float Bat_critlevel;

//------ GPS Acquiring Parameters now owned by gps.cpp (declared in gps.h) ---------------------------------------------

//------ Kineis data-progress (NbrMsgToSend, RowProgress, nbrSendingProgress, MaxRowDataFile, MaxNbrMsgSendingDataFile) now owned by satellite_tx.cpp

//------ Basic definitions ---------------------------------------------------------------------------------------------
  int currentState = INITIAL_STATE;  // current state of pop-up-buoy (0 submerged, 1 surfacing,...)
  int PBState = 0;                   // state of push buttons
  int idBuoy;
  // ActionType and ReleaseMode enums now defined in wifi_http.h
  int releaseFlag;
  ReleaseMode releaseMode;
  int sleeptime_h;
  int sleeptime_m;
//------ Timing config (sleeptime_s1_*, sleeptime_errorGPS_*, max_sleep_time_s, timetransm_GPS_*, maxFRM, maxWIFITimeout, sleepTimeWifiAttempt) now owned by config.cpp
  // year_lander..second_lander now owned by wifi_http.cpp
  int syncTime;
  int fileBlinkLed = 0;

//------ Definitions for time external RTC + ntp server  ---------------------------------------------------------------
  RTC_DS3231 rtcExt;

//------ Configuration of the NTP server -------------------------------------------------------------------------------
  const char *ntpServer = "pool.ntp.org";
  const long gmtOffset_sec = 0;      // UTC hour (in seconds)
  const int daylightOffset_sec = 0;  // Summer time change (in seconds)
  WiFiUDP ntpUDP;
  NTPClient timeClient(ntpUDP, ntpServer, gmtOffset_sec, daylightOffset_sec);

//------ SD files ------------------------------------------------------------------------------------------------------
  // SD file names/handles now owned by their modules: GPSfilename/GpsTrackFile (gps),
  // Log_filename/LogFile (logging), SD_data_filename/datamsgSD + SD_progress_filename (satellite_tx),
  // AOPfilename/AOPFile (satellite_spp), SD_config_filename/ConfigFileSD (config).
  File progressDataFileSD;   // shared: written by createProgressFile() here and by satellite_tx


//------ ADC ----------------------------------------------------------------------------------------------------------
  // ADC resolution, ADCreadHex and Vin_ADC now owned by adc.cpp

//-------SETUP FUNTION -----------------------------------------------------------------------------------
void setup() {

  //------- SERIAL SETUP -----------------------------------------------------------------------------------
    #ifdef SERIAL_DEBUG
      Serial.begin(SERIAL_DEBUG_BAUDRATE);
      SerialPrintDebugln("\n -------------WELCOME TO THE POP-UP-BUOY MASTER- " + String(SOFT_VERSION) + " " + String(COMPILE_DATE)  + "-------------\n\n");
    #endif

  //------- BOARD DETECTION --------------------------------------------------------------------------------
    // Before any pinMode: GPIO27 is a button on a V1 and the GPS switch on a V2.
    boardDetect();
    SerialPrintDebugln("Board " + String(boardName()) + " (" + String(boardDetectReason()) + ")");

  //------- EEPROM DEFINITION ------------------------------------------------------------------------------
    EEPROM.begin(EEPROM_SIZE);
    initializeEEPROM();
    currentState = eepromReadState();
    SerialPrintDebug("CurrentState of POP_UP_BUOY: ");
    SerialPrintDebugln(stateName(currentState));

  //------- PB DEFINITION ----------------------------------------------------------------------------------
    pinMode(PB_1, INPUT_PULLUP);
    pinMode(PB_2, INPUT_PULLUP);
    // GPIO39 has no internal pull-up; the V2 has R18 for it.
    pinMode(PB_3, boardIsV2() ? INPUT : INPUT_PULLUP);

  //------- LED DEFINITION ---------------------------------------------------------------------------------
    pinMode(LED_R, OUTPUT);
    pinMode(LED_Y, OUTPUT);
    pinMode(LED_G, OUTPUT);

    digitalWrite(LED_Y, HIGH);  // turn on led to know that the board is in setup mode
    digitalWrite(LED_R, LOW);   // initialise off
    digitalWrite(LED_G, HIGH);  // initialise off

  //------- POWER RELAY DEFINITION -------------------------------------------------------------------------
    pinMode(GPS_KIM, OUTPUT); // V1: GPS + satellite module. V2: satellite module only
    pinMode(SD_card, OUTPUT);
    if (boardIsV2()) {
      // The V2 GPS has its own switch and stays off until gpsAcquireData() needs it.
      pinMode(GPS_EN_V2, OUTPUT);
      digitalWrite(GPS_EN_V2, LOW);
    } else {
      // On a V1 the original Kineis KIM1 shield takes its ON/OFF from GPIO12, the
      // pin the KIM library used to drive itself; with the library no longer
      // touching it, nothing would raise it. (Suspected first on 24 Sep 2026 when
      // buoy 1 went "SAT MODULE DEAD", but that module is dead with the old
      // firmware too.) Held high for the whole wake, as the library left it; the
      // GPS_KIM relay is what actually switches the module. Harmless where it is
      // not wired (the minimal shield takes ON/OFF from the relay output). The
      // shield's pull-down keeps it low through a reset, so the strapping pin
      // still reads low at boot.
      pinMode(KIM_ONOFF_V1, OUTPUT);
      digitalWrite(KIM_ONOFF_V1, HIGH);
    }
    digitalWrite(SD_card, HIGH);
    if (currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM or currentState == ST_VAL) {
      digitalWrite(GPS_KIM, HIGH);
    } else{
      digitalWrite(GPS_KIM, LOW);
    }

  //------- EXTERNAL RTC SETUP---------------------------------------------------------------------------
    if (currentState == ST_CONFIG or currentState == ST_DEPLOY or currentState == ST_SEABED or currentState == ST_RELEASE or currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM or currentState == ST_VAL) {
      Wire.begin();  // initialise I2C bus -> 100000 Hz (sda pin 21, scl pin 22)

      // initializing the rtc
      if (!rtcExt.begin()) {
        SerialPrintDebugln("Couldn't find RTC!");
        #ifdef SERIAL_DEBUG
          Serial.flush();
        #endif
        while (1) delay(10);
      }

      if (rtcExt.lostPower()) {
        // The oscillator stopped at some point (OSF set), so the kept time may be off. We deliberately
        // do NOT write the compile time here: __DATE__/__TIME__ is the moment the firmware was built,
        // which can be days or weeks stale, and adjust() would also clear OSF, making that stale value
        // look valid and then get propagated. Keep whatever the RTC still holds -- the last NTP/lander
        // sync -- and let the next NTP (CONFIG) or lander (SEABED) sync correct it. Only flag it here.
        // OSF stays set on purpose, as a record, until a real sync clears it.
        SerialPrintDebugln("WARNING: RTC reports lost power (OSF). Keeping last synced time; NOT writing compile time.");
      }
      //we don't need the 32K Pin, so disable it
      rtcExt.disable32K();

      // DS3231 INT/SQW pin (GPIO34) is used only as the ext0 deep-sleep wake source (see goToSleepRTC_*).
      // No runtime interrupt is attached: ext0 wakes the chip and it reboots; it never calls back into code.
      pinMode(CLOCK_INTERRUPT_PIN, INPUT_PULLUP);

      // set alarm 1, 2 flag to false (so alarm 1, 2 didn't happen so far)
      // if not done, this easily leads to problems, as both register aren't reset on reboot/recompile
      rtcExt.clearAlarm(1);
      rtcExt.clearAlarm(2);

      // turn off alarm 2 (in case it isn't off already)
      // again, this isn't done at reboot, so a previously set alarm could easily go overlooked
      rtcExt.disableAlarm(2);

      // stop oscillating signals at SQW Pin  otherwise setAlarm1 will fail
      rtcExt.writeSqwPinMode(DS3231_OFF);
    }
  //------- WIFI (CONFIG) CONNECTION SETUP ---------------------------------------------------------------------------
    if (currentState == ST_CONFIG) {
      SerialPrintDebugln("RTC Configuration. Push button 1 for NTP sync. or 2 for Lander sync. (default)");
      SerialPrintDebug("delay 3s ----");
      delay(3000);
      SerialPrintDebugln("DONE");
      pushButtonRefresh(PBState);
      SerialPrintDebug("WIFI SETUP\n  Connecting to: ");
      switch (PBState){
        case 1:
          SerialPrintDebugln(WIFI_SSID);
          WiFi.begin(WIFI_SSID, WIFI_PASS);
          break;
        case 2:
          SerialPrintDebugln(WIFI_SSID2);
          WiFi.begin(WIFI_SSID2, WIFI_PASS2);
          break;
        case 3:
          SerialPrintDebugln("ERROR -- button 3 pushed. Changing to DEPLOY");
          changeStateTo(ST_DEPLOY);//change to state 1
          break;
        default:
          SerialPrintDebugln(WIFI_SSID2);
          WiFi.begin(WIFI_SSID2, WIFI_PASS2);
          PBState = 2;
          break;
      }
      SerialPrintDebug("Connecting Wifi...");
      unsigned long startTime = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - startTime < 30000) {
        delay(500);
        SerialPrintDebug(".");
      }
      SerialPrintDebug("    IP address: ");
      SerialPrintDebugln(WiFi.localIP().toString());  // .toString() -> dotted form; without it the IPAddress decays to a raw uint32_t

      DateTime time = rtcExt.now();
      writeLogFile(time.timestamp(DateTime::TIMESTAMP_FULL));
    }


  //------- SD CARD SETUP ----------------------------------------------------------------------------------
    delay(100);
    if (currentState == ST_CONFIG or currentState == ST_DEPLOY or currentState == ST_SEABED or currentState == ST_RELEASE or currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM or currentState == ST_VAL) {
      SerialPrintDebugln("SD INFO");
      //pinMode(19, INPUT_PULLUP); //pullup GPIO2 for SD_MMC mode, you need 1-15kOm resistor connected to GPIO2 and GPIO19
      SD.end();
      delay(500);

      // Power-cycle the card and retry rather than giving up on the first
      // attempt. SD.end() releases the SPI bus but leaves the card itself
      // initialised, and a card in that state can refuse a fresh SPI init - on
      // 9 Sep the buoy came back "Card Mount Failed" over and over while the
      // bench tools, which do cut the rail, mounted the same card every time.
      //
      // This matters more than it looks. The old behaviour was to return out of
      // setup(), which skips the RTC, GPS and satellite module configuration and
      // drops into the state machine half initialised - and at sea that is the
      // whole deployment lost with nothing in the log to say why.
      bool sdMounted = false;
      for (uint8_t attempt = 0; attempt < 4 && !sdMounted; attempt++) {
        if (attempt > 0) {
          SerialPrintDebugln("  Card Mount Failed, power-cycling the card");
          SD.end();
          ConnectPeripherals(false, SD_card);
          delay(600);
          ConnectPeripherals(true, SD_card);
          delay(1200);
        }
        sdMounted = SD.begin();
      }
      if (!sdMounted) {
        SerialPrintDebugln("  Card Mount Failed");
        return;   //ojo amb aquest return --> posar while?
      }
      //Print Card Type
      uint8_t cardType = SD.cardType();
      SerialPrintDebug("  SD Card Type: ");
      switch (cardType) {
        case CARD_NONE:
          SerialPrintDebugln("NO SD CARD ATTACHED");
          return;  // Exit Setup
          break;
        case CARD_MMC:
          SerialPrintDebugln("MMC");
          break;
        case CARD_SD:
          SerialPrintDebugln("SDSC");
          break;
        case CARD_SDHC:
          SerialPrintDebugln("SDHC");
          break;
        default:
          SerialPrintDebugln("UNKNOWN");
          break;
      }
      // Print card info
      uint64_t cardSize = SD.cardSize() / (1024 * 1024);
      #ifdef SERIAL_DEBUG
        Serial.printf("  SD Card Size: %lluMB\n", cardSize);
      #endif
    }
  //--------CONF FILE PARAMETERS ---------------------------------------------------------------------------
    if (currentState == ST_CONFIG or currentState == ST_DEPLOY or currentState == ST_SEABED or currentState == ST_RELEASE or currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM or currentState == ST_VAL) {
      getInfoFromConfFile();   // To get all the informations put by the user in this conf file
      char locationSD[64];
      sprintf(locationSD, "/PopUpBuoy_%d", idBuoy);
      char nameFileData[64] = "/dataFile.txt";
      SD_data_filename = (char *)malloc(strlen(locationSD) + strlen(nameFileData) + 1);
      // Comprueba si se asignó memoria correctamente
      if (SD_data_filename != NULL) {
        // Copia locationSD a SD_data_filename
        strcpy(SD_data_filename, locationSD);
        // Concatena nameFileData a SD_data_filename
        strcat(SD_data_filename, nameFileData);
      } else {
        SerialPrintDebug("Error: not possible to allocate the memmory");
      }
    writeLogFile("-----------------//INITIALIZATION\\\\--------------------- ");
    writeLogFile("Board " + String(boardName()) + " (" + String(boardDetectReason()) + ")");
    }
   //------- TIME UPDATE FROM UDP SERVER OR LANDER --------------------------------------------------------------------
      char date[10] = "hh:mm:ss";
      rtcExt.now().toString(date);
      writeLogFile("The time on the RTC is " + String(date));

    if (currentState == ST_CONFIG && PBState == 1 && WiFi.status() == WL_CONNECTED) {
      //sincronise time from NTP server
      SerialPrintDebugln("Obtaining time from NTP server");
      timeClient.begin();
      timeClient.update();
      rtcExt.adjust(DateTime(timeClient.getEpochTime()));

      rtcExt.now().toString(date);
      SerialPrintDebug("time changed in RTC DS3231. current time:");
      SerialPrintDebugln(date);

    } else if (currentState == ST_CONFIG && PBState == 2 && WiFi.status() == WL_CONNECTED){
      SerialPrintDebugln("Obtaining time from lander");
      if (!sendHttpGetRequest(idBuoy,GETTIME,releaseFlag,releaseMode,sleeptime_h,sleeptime_m)){
        writeLogFile("Adjustment of RTC time of buoy failed for wrong HTTP request!" );
      }else{
        // Ajustar el RTC con los valores obtenidos
        DateTime newTime(year_lander, month_lander, day_lander, hour_lander, minute_lander, second_lander);
        rtcExt.adjust(newTime);
        writeLogFile("Adjustment of RTC time with the time Lander done." );
      }
      if (!sendHttpGetRequest(idBuoy,GETSYNCTIME,releaseFlag,releaseMode,sleeptime_h,sleeptime_m)){
        writeLogFile("Adjustment of SYNCTIME failed for wrong HTTP request! Setting 9 as default synctime" );
        syncTime = 9;
        eepromSaveSyncTime(syncTime);
      }else{
        // Ajustar el SYNCTIME con los valores obtenidos
        eepromSaveSyncTime(syncTime);
        delay(50);
        writeLogFile("Adjustment of SYNCTIME of buoy " +String(idBuoy)+ " done." );
      }
    }

    // CONFIG is done with the server here, but DEPLOY then waits for PB_1 for as long as the user
    // takes to press it. Release the AP now instead of staying associated all that time.
    wifiShutdown();

  //------- SLEEP MODE SETUP -------------------------------------------------------------------------------
    // Two ways of waking up, by a timmer or by an external iterruption
    //esp_sleep_enable_timer_wakeup(TIME_TO_SLEEP * uS_TO_S_FACTOR);
    esp_sleep_enable_ext0_wakeup(GPIO_NUM_34, 0);  // pin for the external RTC

  //------- GPS MODULE SETUP -------------------------------------------------------------------------------
    if (currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM) {
      SerialPrintDebugln("GPS Module Setup ---->");
      // On a V2 the GPS is still unpowered here, and an open port would idle its
      // line high into it. gpsAcquireData() opens it together with the supply.
      if (!boardIsV2()) gpsSerialBegin();
      SerialPrintDebug(F("Testing TinyGPSPlus library v. "));
      SerialPrintDebugln(TinyGPSPlus::libraryVersion());
      delay(10);
      SerialPrintDebugln("GPS Module Setup ----> DONE");
    }
  //------- SATELLITE MODULE SETUP (KIM1 or Arribada, whichever is fitted) -----------------------------------
    if (currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM or currentState == ST_VAL) {
      SerialPrintDebugln("Satellite Module Setup ---->");

      // Probes the socket, reads the module ID and cross-checks it against the
      // ID list on the SD card. Everything below goes through sat_module.*, so
      // the rest of the sketch does not care which transmitter is installed.
      while (satModuleDetect() == SAT_UNKNOWN) {
        SerialPrintDebugln("No satellite module answered. Retriying in 1s...");
        delay(1000);
      }

      SerialPrintDebugln(satModuleGetSN());
      delay(delayKIM);
      char logBuf[64];
      snprintf(logBuf, sizeof(logBuf), "%s ID: %s", satModuleName(), satModuleGetID());
      writeLogFile(logBuf);
      SerialPrintDebugln(logBuf);
      delay(delayKIM);
      SerialPrintDebugln("Satellite Module Setup ----> DONE");
    }
 //------- ADC SETUP ---------------------------------------------------------------------------------------
  if (currentState == ST_DM or currentState == ST_LOWPWR or currentState == ST_FRM or currentState == ST_VAL) {
    SerialPrintDebugln("ADC Setup ---->");
    adcSetup();
  }
 //------- FINALISED SETUP --------------------------------------------------------------------------------
  SerialPrintDebugln("\n---------------------------SETUP COMPLETE--------------------------------\n");

  #ifdef SERIAL_DEBUG
    SerialPrintDebug("delay 3s ----");
    delay(3000);
    SerialPrintDebugln("DONE");
    digitalWrite(LED_Y, LOW);
    digitalWrite(LED_G, LOW);
  #endif

}
//------- MAIN LOOP --------------------------------------------------------------------------------------
// Seabed Routine (state ST_SEABED): try a GPS fix (accidental-release check), else connect to
// the pop-up server, request release permission, FTP-download the data and command the release.
void runSeabedRoutine() {
  writeLogFile("Wakeup");
  digitalWrite(LED_G, LOW);
  digitalWrite(LED_Y, LOW);
  digitalWrite(LED_R, LOW);
  bool buoyReleased;
  int sleepTimeState2_h;
  int sleepTimeState2_m;
  // --- TRYING TO FIND GPS  ---
    Counter_FailWIFI = eepromReadCounterWIFIFail();
    if (Counter_FailWIFI==0){  //We just try the gps at the first wifi attempt
      writeLogFile("Trying to find satellites.");
      if (gpsAcquireSatellites()){
        writeLogFile("WARNING! Satellites found. Moving to case 4 - DM.");
        for (int i = 0; i <= 4; i++) {
          digitalWrite(LED_Y, HIGH);
          delay(100);
          digitalWrite(LED_Y, LOW);
          delay(100);
        }
        changeStateTo(ST_DM);
        SleepModeSequence(0, 5, 0, 0);
        return;
      }else{
        writeLogFile("No satellites found. Continue SEABED.");
          for (int i = 0; i <= 4; i++) {
            digitalWrite(LED_R, HIGH);
            delay(100);
            digitalWrite(LED_R, LOW);
            delay(100);
          }
      }
    }
  // --- DOWNLOADING DATA AND SENDING RELEASE COMMAND  ---
    if (!connectToRaspWiFi()) {
      buoyReleased = false;
      writeLogFile("Release of buoy " +String(idBuoy)+ " failed for No-WiFi!");
    }else {
      digitalWrite(LED_R, HIGH);
      if (!sendHttpGetRequest(idBuoy,GETTIME,releaseFlag,releaseMode,sleeptime_h,sleeptime_m)){
        writeLogFile("Adjustment of RTC time of buoy " +String(idBuoy)+ " failed for wrong HTTP request!" );
      }else{
        // Ajustar el RTC con los valores obtenidos
        DateTime newTime(year_lander, month_lander, day_lander, hour_lander, minute_lander, second_lander);
        rtcExt.adjust(newTime);
        writeLogFile("Adjustment of RTC time of buoy " +String(idBuoy)+ " with the time Lander done." );
      }
      if (!sendHttpGetRequest(idBuoy,PERMISSION,releaseFlag,releaseMode,sleeptime_h,sleeptime_m)){
        buoyReleased = false;
        writeLogFile("Release of buoy " +String(idBuoy)+ " failed for wrong HTTP request!");
      }else{
        if (!releaseFlag){
          buoyReleased = false;
          Counter_FailWIFI = 3; //as if it has failed 3 times, sleep till next cycle
          eepromSaveCounterWIFIFail(Counter_FailWIFI);
          writeLogFile("The release request of the buoy " +String(idBuoy)+ " was negative.");
        }else{
          if (connectToFTP() < 0) {
            buoyReleased = false;
            writeLogFile("Connection to FTP failed!");
          }else{
            digitalWrite(LED_Y, HIGH);
            if (downloadAllFilesFTP() < 0) {
              buoyReleased = false;
              writeLogFile("Download of FTP files from buoy " +String(idBuoy)+ " failed.");
            }else{
              digitalWrite(LED_G, HIGH);
              writeLogFile("Files downloaded");
              if (!sendHttpGetRequest(idBuoy,RELEASE,releaseFlag,releaseMode,sleeptime_h,sleeptime_m)){
                buoyReleased = false;
                writeLogFile("Release request of buoy " + String(idBuoy) + " failed.");
              }else{
                unsigned long startTime = millis();
                unsigned long actualTime = 0;
                buoyReleased = true;
                while (WiFi.status() == WL_CONNECTED) { //if we can't connect to the rasp, then all is ok and we can move to phase 4
                  actualTime = millis();
                  if (actualTime - startTime >= maxWIFITimeout) {
                    buoyReleased = false; //if we can still connect to the rasp after timeout that means we are still here --> repeat
                    break;
                  }
                }
              }
            }
          }
        }
      }
    }

  // --- DEFINING SLEEP AND CHANGING STATE  ---
    if (buoyReleased){
      sleepTimeState2_m = 1;
      writeLogFile("Release of buoy " + String(idBuoy)+ " success! Sleeping for " + String (sleepTimeState2_m) + " minutes to reach the surface." );
      switch (releaseMode) {
        case FRM:
          changeStateTo(ST_FRM); //Change state to 6 and save state in eeprom
          writeLogFile("Finished release phase, changing state to FRM as Fast Recovery Mode.");
          break;
        case DM:
          changeStateTo(ST_DM); //Change state to 4 and save state in eeprom
          writeLogFile("Finished release phase, changing state to DM as Drifting Mode");
          break;
        default:
          changeStateTo(ST_DM); //Change state to 4 and save state in eeprom
          writeLogFile("Finished release phase. ERROR reading the release mode. Guessing Drifting Mode (state to DM)");
          break;
      }
      SetCoverageStateTo(0); //first release no transmission of data cause we havent fix the GPS
      SleepModeSequence(0, sleepTimeState2_m, 0, 0); //Enter Sleep Mode
      delay(10);
      return;
    }else {
      Counter_FailWIFI = eepromReadCounterWIFIFail();
      if(Counter_FailWIFI>=2){
        sleepTimeState2_m = 0;
        if (sleeptime_h == 0){
          sleeptime_h =24; //in case no wiffi connect for 3 times (sleeptime_h no initialized)
        }
        sleepTimeState2_h = sleeptime_h;  //here we set the cycle time
        IncrementCounterFailWIFI();
        writeLogFile("Not achieved release phase for 3 WiFi attempts or early request, keeping SEABED. Going to sleep for" + String(sleepTimeState2_h) + " hours and " + String(sleepTimeState2_m) + " minutes to repeat the release.");
        SleepModeSequence(sleepTimeState2_h, sleepTimeState2_m, 0, 1); //Enter Sleep Mode
        return;
      }else{
        sleepTimeState2_m = sleepTimeWifiAttempt;
        sleepTimeState2_h = 0;
        IncrementCounterFailWIFI();
        writeLogFile("Not achieved release phase for " + String(Counter_FailWIFI) + " WiFi attempts, keeping SEABED. Going to sleep for" + String(sleepTimeState2_h) + " hours and " + String(sleepTimeState2_m) + " minutes to repeat the release.");
        SleepModeSequence(sleepTimeState2_h, sleepTimeState2_m, 0, 0); //Enter Sleep Mode
        return;
      }
    }
}

// Wait for a second button press, for up to timeoutMs. Returns 1, 2 or 3, or 0 if
// nothing was pressed in time. The green LED blinks while it waits, so the buoy
// can be answered on the bench with no serial monitor attached. Buttons are
// INPUT_PULLUP, so a pressed button reads LOW.
static int waitForButtonChoice(unsigned long timeoutMs) {
  const unsigned long start = millis();
  int chosen = 0;

  while (chosen == 0 && millis() - start < timeoutMs) {
    if (digitalRead(PB_1) == LOW)      chosen = 1;
    else if (digitalRead(PB_2) == LOW) chosen = 2;
    else if (digitalRead(PB_3) == LOW) chosen = 3;
    else {
      digitalWrite(LED_G, ((millis() - start) / 250) % 2);
      delay(20);
    }
  }
  digitalWrite(LED_G, LOW);

  // Hold here until the button is released, or the same press would be read
  // again by the next pushButtonRefresh().
  if (chosen != 0) {
    delay(50);  // debounce
    while (digitalRead(PB_1) == LOW || digitalRead(PB_2) == LOW || digitalRead(PB_3) == LOW) {
      delay(50);
    }
  }
  return chosen;
}

void loop() {

  writeLogFile("-----------------//Rebooting\\\\--------------------- ");

  // read push buttons
  pushButtonRefresh(PBState);

  // State Management
  switch (PBState) {

    case 1:
      SerialPrintDebugln("<---- INITIALISATION PROCEDURE ---->");
      initializationprocedure();
      SerialPrintDebugln("<---- INITIALISATION PROCEDURE ----> DONE");
      SleepModeSequence(0, 0, 5,0);
      break;
    case 2:
      // ATTENTION THIS MUST BE REMOVED, ONLY USED TO GO DIRECTLY TO STATE 4 TO TEST
      currentState = ST_DM;
      eepromSaveState(currentState);
      SetCoverageStateTo(1);

      // A second press picks what the buoy believes about coverage on its first
      // wake, which is the whole difference between starting a real deployment
      // and checking the pass prediction indoors.
      SerialPrintDebugln("DM selected. Choose the start condition:");
      SerialPrintDebugln("  PB_1 = real test  - no coverage assumed. First wake sends the GPS position");
      SerialPrintDebugln("                      and runs the SPP, then wakes for actual passes.");
      SerialPrintDebugln("  PB_2 = bench test - 100 s of coverage. It transmits straight away so the");
      SerialPrintDebugln("                      SPP can be watched on the bench.");
      SerialPrintDebugln("  (no press in 15 s defaults to the real test)");

      if (waitForButtonChoice(15000) == 2) {
        eepromSaveTimeCoverage(100);
        writeLogFile("DM start via PB_2: BENCH test, 100 s of assumed coverage");
        SerialPrintDebugln("-> BENCH test: 100 s of assumed coverage");
      } else {
        // Coverage duration 0: the buoy has not run the pass prediction yet, so
        // there is no reason to believe a satellite is overhead.
        SetCoverageDurationTo_0();
        writeLogFile("DM start via PB_2: REAL test, no coverage assumed");
        SerialPrintDebugln("-> REAL test: no coverage assumed");
      }

      SetCounterFailGPSTo_0();
      SetCounterFailWIFITo_0();
      SerialPrintDebugln("You can switch off the board now, buoy ready to start the test from state 4.");
      delay(10000);
      break;
    case 3:
      // ATTENTION THIS MUST BE REMOVED, ONLY USED TO GO DIRECTLY TO STATE 5 TO TEST
      currentState = ST_FRM;
      eepromSaveState(currentState);
      SetCoverageDurationTo_0();
      eepromSaveTimeCoverage(200);
      SetCoverageStateTo(1);
      SetCounterFailGPSTo_0();
      SetCounterFailWIFITo_0();
      SerialPrintDebugln("You can switch off the board now, buoy ready to start the test from state " + String(stateName(currentState)) + " with no coverage.");
      delay(10000);

      break;

    default:
      #ifdef SERIAL_DEBUG   // We notify by led the user, no need if we are not in DEBUG
        SerialPrintDebug(".");
        delay(500);
        digitalWrite(LED_G, LOW);
        delay(500);
      #endif
      break;
  }

  //Production Control
  switch (currentState) {
    case ST_CONFIG:  //CONFIGURATION -- Set up state, in the set up we have set up the RTC time (NTP) and configured the SD, FTP and WiFi
      digitalWrite(LED_R, HIGH);
      writeLogFile("First Boot.");
      SerialPrintDebug("Configuration finished for POP_UP_BUOY at state: ");
      SerialPrintDebugln(stateName(currentState));
      SerialPrintDebugln("Moving to DEPLOY.");
      // A configuration run is how a new data file arrives, so this is where the
      // drifter flag is cleared. Without it a buoy that finished its last file
      // would come back from the bench already retired to LOWPWR.
      eepromSaveDataDone(false);
      changeStateTo(ST_DEPLOY);//change to state 1
      break;
    case ST_DEPLOY:  //DEPLOYMENT -- Deployment sleep
      writeLogFile("- sleeping for " +  String(sleeptime_s1_h) + " hours and " + String(sleeptime_s1_m) + " minutes." ); //configure sleep (each pop up buoy will have a different time)
      // wait until button is pressed
      SerialPrintDebugln("Waiting for PB_1 to be pressed to start mission (set to sleep for lander installation)");
      while (digitalRead(PB_1) != false) {
        delay(500);
        digitalWrite(LED_R, !digitalRead(LED_R));
      }
      digitalWrite(LED_R, HIGH);
      changeStateTo(ST_SEABED);//change to state 1
      writeLogFile("PB pressed, changing state to SEABED");
      #ifdef SERIAL_DEBUG
        delay(1000);  //necessary to discharge the intrinsec capacitor of button 1
      #endif
      writeLogFile("Finished deployment phase, changing state to SEABED");
      SleepModeSequence(sleeptime_s1_h, sleeptime_s1_m, 0,1); //Enter Sleep Mode
      delay(10);
      break;

    case ST_SEABED:  //DEEP WATER ROUTINE -- Pre-Launch, ask for permission and download (deep sea routines)
      runSeabedRoutine();
      break;

    // ST_RELEASE (3): unused -- release is handled inside ST_SEABED, so no case here.
    case ST_DM:  //Surface (ocean surface routines)
      writeLogFile("Wakeup");
      // --- INITIALIZING THE STATE 4  ---
      // --- CONFIGURING THE SATELLITE MODULE  ---
        // False means the module would not answer even after its rail was cycled.
        // The wake carries on regardless - the fix, the log and above all the next
        // prediction are still worth having - but nothing is transmitted into a
        // module that is not there, and the buoy sleeps at the end like any other
        // session instead of spinning here. Buoy 1 was lost to that spin.
        bool moduleReady;
        moduleReady = configureKIM();
        if (moduleReady) writeLogFile(String(satModuleName()) + " power changed to 1000");
      // --- READ EEPROM INFO ABOUT  AND NUMBER OF FILES IN DATAFILE AND THE ACTUAL RowProgress  ---
        Decimal_CoverageDuration = eepromReadCoverageDuration();  // Duration on 2 bytes ; 1 byte would be too short for a number of seconds
        SerialPrintDebugln(" Time of coverage from the comming satellite : " + String(Decimal_CoverageDuration) + String(" sec"));
        countLinesInDataFile(); // To get how many lines there are in this file
        readSuccessFile(); // To get the actual RowProgress

      // --- DEFINING IF THERE IS ARGOS COVERAGE AND HOW THE CODE MUST ANSWER ---
        CoverageState = eepromReadCoverageState();  // Read if the buoy is in a time where satellites are passing

        // A coverage window that cannot even hold the GPS message is not a short
        // pass, it is no pass. The halves either side of the GPS transmission are
        // (coverage - timeSending) / 2, so a coverage below timeSending makes them
        // negative and the negative is then handed to SendFileKim() and
        // goToSleep(). That is where "sending data for -15 seconds" came from,
        // with the coverage at zero after PB_2 then PB_1. Fold it into the
        // no-coverage case, which already does the right thing: three GPS
        // messages and back to sleep.
        if (CoverageState == 1 && Decimal_CoverageDuration <= timetransm_GPS_s) {
          writeLogFile("Coverage is " + String(Decimal_CoverageDuration) + " s, too short for the "
                       + String(timetransm_GPS_s) + " s GPS message. Treating it as no coverage.");
          CoverageState = 0;
        }

        waitSendingTime = 0;   // only meaningful once the data file is exhausted, set there

        if (CoverageState == 0) {        // no coverage so only sending the GPS data and going back to sleep
          timeSending = timetransm_GPS_noArg_s;              // sec of sending --> if 90 => 3 kineis MSG
          fileSendingTime = 0;
          writeLogFile("No ARGOS coverage, sending 3 GPS messages and going back to sleep");

        } else if (CoverageState == 1) {                                   // There is coverage
          if (RowProgress>MaxRowDataFile){                       // End of datafile or not Found (MaxRowDataFile is : 0 and Rowfile is 1 or more) (if we can't open both RowProgress is 1 and MaxRowDataFile is 0)
            timeSending = timetransm_GPS_s;                        // Just transmitting position all time
            fileSendingTime = 0;
            waitSendingTime = (Decimal_CoverageDuration - timeSending) / 2; // we will wait to ensure the GPS is sent in the midle of Argos
            writeLogFile("Argos coverage OK. DataFile completely sent or not found. Sending GPS for " + String(timeSending) + " seconds. Then go back to sleep.");

            // A file that was read and finished means the mission is over: from
            // here the buoy is a plain drifter and belongs in LOWPWR, where it
            // wakes only for the high passes. Flagged in EEPROM because LOWPWR
            // decides whether to climb back out by looking at the battery, and
            // the battery is fine - it is the data that ran out.
            //
            // Only when the file was really read to its end. MaxRowDataFile is
            // zero when the card would not mount or the file is missing, and a
            // transient SD failure must not retire a buoy that still has a
            // fortnight of data to send. That case keeps today's behaviour:
            // position only, stay in DM, try the card again next wake.
            if (MaxRowDataFile > 0 && !eepromReadDataDone()) {
              eepromSaveDataDone(true);
              writeLogFile("DataFile finished (" + String(MaxRowDataFile) + " rows). Becoming a drifter: LOWPWR from now on.");
            }
          }else{
            timeSending = timetransm_GPS_s;                                // XX sec of sending GPS
            fileSendingTime = (Decimal_CoverageDuration - timeSending) / 2;  // In this case we must send the file but GPS is sent at the middle of the coverage so we sent the file before and after
            writeLogFile("Argos coverage OK, sending data for " + String(fileSendingTime) + " seconds twice and GPS for " + String(timeSending) + " seconds. Then go back to sleep.");
          }

        }

      // --- OBTAINING THE GPS AND ADC DATA ---
        adcAcquireData(ADCreadHex);
        gpsAcquireData(gpsLat, gpsLong, gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, gpsSecond, epochTime, gpsFix);
        gpsSave(gpsLat, gpsLong, gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, gpsSecond, epochTime, gpsFix);

      // --- WHICH SATELLITE IS ACTUALLY OVERHEAD --- so every message below can be
      // logged with the geometry it went out under. Uses the fix just taken and
      // the current clock, so it also double-checks the prediction made a cycle ago.
        sppBeginSession(gpsLat, gpsLong, SPP_ATTRIBUTION_MIN_ELEV, CoverageState == 1 ? Decimal_CoverageDuration : 0);

      // --- WAIT FOR THE SESSION TO OPEN --- the wake is TIME_LESS_BEFORE_AWAKENING
      // early so the fix fits in front of the pass; whatever the fix left over is
      // slept here instead of spent transmitting below MinElev.
        if (CoverageState == 1) sppHoldUntilSessionStart();

      // --- TRANSMIT WINDOW --- every emission of this wake has to land inside the
      // planned session at MinElev (and on this buoy's slot, see conf.h).
        if (CoverageState == 1) txSetSessionWindow(sppPlannedSessionStart(), sppPlannedSessionEnd());

      // --- SENDING MESSAGES PART ---
        if (!moduleReady) {
          writeLogFile("No satellite module this wake. Nothing transmitted; the fix and the prediction still stand.");
        } else if (CoverageState == 0 ) {
          SendGPSMessage(timeSending);   // We don't care when the message is sent because there's no ARGOS coverage
        } else {
          // <= , not < . The branch above calls the file exhausted at
          // RowProgress > MaxRowDataFile, so the last row itself - equality -
          // used to fall between the two tests: it was treated as "still has
          // data" up there, which left waitSendingTime unset, and as "exhausted"
          // down here, which then slept on it. Same gap between a > and a < that
          // the FRM loop below carries a comment about.
          const bool haveData = (fileSendingTime > 0 && RowProgress <= MaxRowDataFile);
          if (haveData) readSuccessFile();

          // One position message on the peak of every pass this wake covers,
          // rather than one in the middle of the session.
          //
          // The two are the same thing for a single-pass session, but sessions
          // are merged now - 2.07 passes per wake over the last campaign - and
          // the middle of a merged session can fall in the gap between two
          // passes, with nothing overhead to hear it. Measured on that campaign:
          // the position message went out at 83 % of the pass peak on average,
          // and one in six below 70 % of it. All the messages carry the same fix,
          // taken once at the top of the wake: the buoy does not go hunting for
          // the GPS again in the middle of a session, which is precisely what
          // merging the passes was meant to avoid.
          const uint8_t nPasses = sppSessionPassCount();

          if (nPasses == 0) {
            // No pass list - no AOP table, or nothing above the attribution
            // floor. Fall back to what the firmware has always done: half the
            // data, the position in the middle, the other half.
            writeLogFile("No pass list for this wake, falling back to the position in the middle of the coverage.");
            if (haveData) {
              SendFileKim(fileSendingTime);
            } else {
              writeLogFile("DataFile completely sent or not found. Light sleep for " + String(waitSendingTime) + " to ensure the GPS message is sent at the midle of the coverage.");
              goToSleep(waitSendingTime);
            }
            SendGPSMessage(timeSending);
            if (haveData) SendFileKim(fileSendingTime);

          } else {
            // Where the session stops: the planned end at MinElev. The pass list
            // is built at the 2 deg attribution floor, so the end of its last pass
            // is where the satellite drops to 2 deg, not to MinElev - stopping
            // there made every session of the 24-28 Sep campaign run ~3 min long,
            // about six messages each below MinElev (233 of 233 sessions on buoy 1),
            // and pushed 15 deg over the CLS limit of 511 messages in 511 min.
            // Without a plan (power loss since the prediction) fall back to the
            // scheduled opening - the wake plus the lead - plus the coverage.
            uint32_t sessionEnd = sppPlannedSessionEnd();
            if (sessionEnd == 0) {
              sessionEnd = rtcExt.now().unixtime() - millis() / 1000
                           + TIME_LESS_BEFORE_AWAKENING + (uint32_t)Decimal_CoverageDuration;
              txSetSessionWindow(0, sessionEnd);
            }
            uint8_t gpsSent = 0;

            for (uint8_t k = 0; k < nPasses; k++) {
              uint32_t peak, end; uint8_t elevMax;
              if (!sppSessionPass(k, peak, end, elevMax)) continue;

              // The pass list is built at the attribution floor (2 deg), which is
              // deliberately below MinElev so that messages at the edges are still
              // attributed to a satellite. For scheduling that is too generous: it
              // can offer a pass that never climbs to MinElev and is not part of
              // this session at all. A position message belongs on the peak of the
              // passes the planner actually woke up for.
              if ((float)elevMax < MinElev) continue;

              const uint32_t nowUnix = rtcExt.now().unixtime();
              if (end <= nowUnix) continue;    // this pass is already over
              // The list reaches SPP_SESSION_MARGIN_S past the session, so it can hold
              // a pass of the next session. Aiming at its peak would carry data
              // past the end of this one.
              if (peak > sessionEnd) continue;

              // Data (or plain sleep, with no file left) until this pass's
              // position window opens, so the message straddles the peak.
              const int32_t lead = (int32_t)peak - (int32_t)(timeSending / 2) - (int32_t)nowUnix;
              if (lead > 0) {
                if (haveData) {
                  SendFileKim(lead);
                } else {
                  goToSleep(lead);
                }
              }
              writeLogFile("Position message on the peak of pass " + String(k + 1) + "/" + String(nPasses)
                           + " (max " + String(elevMax) + " deg)");
              SendGPSMessage(timeSending);
              gpsSent++;
            }

            // A wake with coverage must never go by without a position, whatever
            // the pass list turned out to hold - every pass already over, or none
            // of them reaching MinElev. Send it now rather than not at all.
            if (gpsSent == 0) {
              writeLogFile("No pass peak left to aim at. Sending the position now so the wake is not silent.");
              SendGPSMessage(timeSending);
            }

            // Everything left of the session goes to data.
            const int32_t left = (int32_t)sessionEnd - (int32_t)rtcExt.now().unixtime();
            if (left > 0 && haveData) SendFileKim(left);
          }
        }


        writeLogFile("End of " + String(satModuleName()) + " transmissions.");
        delay(10);

      // --- SATELLITE PASS PREDICTION --- pass prediction only if GPS fix
        runSatellitePassPrediction(false);

      // --- DEFINING THE MAXIUM TIME BETWEEN TWO GPS SENDING ---
        if (secondsBeforeNextStatellite > max_sleep_time_s) {  // in seconds
          secondsBeforeNextStatellite = max_sleep_time_s;      // to fix the time to sleep to YY min so that even when there is no ARGOS coverage you transmitt for boat recovery
          writeLogFile("Time to sleep too long. Recovery messages needed. Changing coverage_state to 0 and sleeping for "+ String(max_sleep_time_s) +" sec.");
          SetCoverageStateTo(0);
        }

      // --- CHANGING THE BUOY STATE AND SLEEP ---
        // batteryPresent() first: with no pack fitted the divider reads about
        // 2.1 V, which is below any critical level and used to send a buoy sitting
        // on the bench straight to LOWPWR. That is not a flat battery, it is no
        // battery, and dropping to survival mode there only wastes the session.
        if (eepromReadDataDone()) {
          // Nothing left to send. LOWPWR is the right home for a drifter: it
          // raises the elevation floor to critMinElev, so the buoy wakes for a
          // handful of high passes a day instead of every pass above MinElev,
          // and it stops waiting out an empty data window before each position.
          // Buoys 3 and 4 spent two days of the last campaign doing exactly that,
          // about 170 wakes a day for one message each.
          writeLogFile("DataFile done. Changing to LOWPWR (drifter) and going to sleep for " + String(secondsBeforeNextStatellite) + " sec.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_LOWPWR);
        } else if ( Vin_ADC>Bat_critlevel || !batteryPresent()){  //Battery still ok, or no pack fitted at all
          writeLogFile("Going to sleep for " + String(secondsBeforeNextStatellite) + " sec.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_DM);
        }else{  //
          writeLogFile("BATTERY ALERT! Changing to LOWPWR and going to sleep for " + String(secondsBeforeNextStatellite) + " sec.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_LOWPWR);
        }
      break;
    case ST_LOWPWR:  //LOW-power

      writeLogFile("Wakeup");
      // --- INITIALIZING THE STATE 5  ---
      // --- CONFIGURING THE SATELLITE MODULE  ---
        configureKIM();
        writeLogFile(String(satModuleName()) + " power changed to 1000");
      // --- READ EEPROM INFO ABOUT DURATION ---
        Decimal_CoverageDuration = eepromReadCoverageDuration();  // Duration on 2 bytes ; 1 byte would be too short for a number of seconds
        SerialPrintDebugln(" Time of coverage from the comming satellite : " + String(Decimal_CoverageDuration) + String(" sec"));

      // --- DEFINING IF THERE IS ARGOS COVERAGE AND HOW THE CODE MUST ANSWER ---
        CoverageState = eepromReadCoverageState();  // Read if the buoy is in a time where satellites are passing -- IN LOWBAT_MODE always 1 - no recovery messages

        // Milder version of the same inconsistency state 4 hits: coverage flagged
        // on with a duration of zero. Here it is not negative, it just makes
        // timeSending zero and sends a single message where three were meant.
        // The whole window is GPS in this state, so any positive coverage is
        // usable and only zero has to fall back.
        if (CoverageState == 1 && Decimal_CoverageDuration <= 0) {
          writeLogFile("Coverage flagged on but its duration is zero. Treating it as no coverage.");
          CoverageState = 0;
        }

        if (CoverageState == 0) {        // no ARGOS coverage  -- if no GPS fix in 5 this can happen
          timeSending = timetransm_GPS_noArg_s;              // All time dedicated to transmitt GPS
          writeLogFile("No ARGOS coverage, sending 3 GPS messages and going back to sleep");

        } else if (CoverageState == 1) {                                   // There is coverage
          timeSending = Decimal_CoverageDuration;                          // All time dedicated to transmitt GPS
          writeLogFile("Argos coverage OK, sending GPS data for " + String(timeSending) + " seconds. Then go back to sleep.");
        }

      // --- OBTAINING THE GPS AND ADC DATA AND TRANSMITTING ---
        gpsAcquireData(gpsLat, gpsLong, gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, gpsSecond, epochTime, gpsFix);
        adcAcquireData(ADCreadHex);
        gpsSave(gpsLat, gpsLong, gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, gpsSecond, epochTime, gpsFix);

      // --- WHICH SATELLITE IS ACTUALLY OVERHEAD --- same as state 4, at critMinElev
        sppBeginSession(gpsLat, gpsLong, SPP_ATTRIBUTION_MIN_ELEV, CoverageState == 1 ? Decimal_CoverageDuration : 0);

      // --- WAIT FOR THE SESSION TO OPEN --- same as state 4
        if (CoverageState == 1) sppHoldUntilSessionStart();
        if (CoverageState == 1) txSetSessionWindow(sppPlannedSessionStart(), sppPlannedSessionEnd());

      // --- SENDING MESSAGES PART --- this can be moved down

        SendGPSMessage(timeSending);   // No need for delay. If no Argoscoverage, don't care when its sent. If argos coverage, all time sending GPS data so also in the midle.
        writeLogFile("End of " + String(satModuleName()) + " transmissions.");
        delay(10);

      // --- SATELLITE PASS PREDICTION --- pass prediction only if GPS fix
        runSatellitePassPrediction(true);

      // --- DEFINING THE MAXIUM TIME BETWEEN TWO GPS SENDING ---  NOT USED IN LOWBAT_MODE
      // --- CHANGING THE BUOY STATE AND SLEEP ---
        // Same reasoning as state 4: no pack fitted is a bench session, not a
        // survival case, and it should climb back out to DM rather than stay here.
        if (eepromReadDataDone()) {
          // Here because the data file finished, not because the pack is low, so
          // the battery test must not climb back out to DM: there is nothing in
          // DM to do. Load a new data file to bring the buoy back (the config
          // path clears the flag), or clear it by hand with the eeprom_state tool.
          writeLogFile("Drifter mode (DataFile done). Staying in LOWPWR, sleeping for " + String(secondsBeforeNextStatellite) + " sec.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_LOWPWR);
        } else if ( Vin_ADC>Bat_critlevel || !batteryPresent()){  //Battery still ok, or no pack fitted at all
          writeLogFile("Battery OK again. Changing to DM and going to sleep for " + String(secondsBeforeNextStatellite) + " sec.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_DM);
        }else{  //
          writeLogFile("BATTERY ALERT! Going to sleep for " + String(secondsBeforeNextStatellite) + " sec.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_LOWPWR);
        }
      break;
    case ST_VAL:  // bench RF validation of the closed buoy (val_mode.cpp); ends in a deep sleep
      runValidationMode();
      break;
    case ST_FRM:  //Fast Recovery Mode
      writeLogFile("Wakeup");
      // --- INITIALIZING THE STATE 6  ---
      // --- CONFIGURING THE SATELLITE MODULE  ---
        configureKIM();
      // --- SENDING REGULAR UPDATED  MESSAGES ---
        adcAcquireData(ADCreadHex);  //acquiring bat for the 1st time
        unsigned long initTime;
        initTime = millis();
        timeSending = 30; //Sending just one repetition
        maxGPSTimeout = 60000; //here better 60
        // >= (not >) so the loop only leaves FRM when the battery is STRICTLY below critical,
        // matching the post-loop check (else if Vin_ADC < Bat_critlevel -> LOWPWR). With > and
        // Bat_critlevel=0, a single Vin_ADC==0 reading exited the loop, ran SPP and fell through to
        // the "ERROR -> DM" branch (equality landed in the gap between > here and < there).
        // The no-pack case has to be allowed through here too, or a bench FRM run
        // on the cable reads 2.1 V and leaves the loop on its first pass without
        // ever transmitting.
        while((millis() - initTime < maxFRM*3600*1000) && (Vin_ADC >= Bat_critlevel || !batteryPresent())){  //maxFRM en horas
          adcAcquireData(ADCreadHex);
          gpsAcquireData(gpsLat, gpsLong, gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, gpsSecond, epochTime, gpsFix);
          gpsSave(gpsLat, gpsLong, gpsYear, gpsMonth, gpsDay, gpsHour, gpsMinute, gpsSecond, epochTime, gpsFix);
          writeLogFile("Sending updated GPS position");
          SendGPSMessage(timeSending);

      // --- USV DATA UPLOAD --- offer SD data to a BlueBoat if one is in range
        #ifdef FRM_USV_UPLOAD
          // A link lost mid-upload is normal at sea: restart the radio and go again straight
          // away, the server only asks for what it is still missing. No WiFi at all means no
          // boat in range, and that waits for the next cycle.
          int ret = tryUploadDataToUSV();
          for (int retry = 1; retry <= 5 && ret != 0 && ret != -1; retry++) {
            writeLogFile("USV upload failed (" + String(ret) + "), retry " + String(retry) + "/5");
            wifiShutdown();
            delay(3000);
            ret = tryUploadDataToUSV();
          }
          // Whatever happened, the radio goes off before the next GPS message: on a V1 a WiFi radio still
          // searching shares the supply with the Arribada and chops its bursts into pieces (Pluto, 15 Oct 2026).
          wifiShutdown();
          WiFi.mode(WIFI_OFF);
          if (ret == 0) {
            // Upload confirmed. Stay in FRM (do NOT drop to DM) and sleep 4 min,
            // then run the full upload cycle again — keeps offering the server
            // anything new that accumulates while the buoy stays with the USV.
            // sleepSecondsAndGoTo deep-sleeps (reboots), so it doesn't return.
            writeLogFile("USV upload complete. Staying in FRM, sleeping 4 min before next cycle.");
            sleepSecondsAndGoTo(4 * 60, ST_FRM);
          }
        #endif
        }
      // --- SATELLITE PASS PREDICTION --- pass prediction only if GPS fix
        runSatellitePassPrediction(false);
      // --- DEFINING THE MAXIUM TIME BETWEEN TWO GPS SENDING ---
        if (secondsBeforeNextStatellite > max_sleep_time_s) {  // in seconds
          secondsBeforeNextStatellite = max_sleep_time_s;      // to fix the time to sleep to YY min so that even when there is no ARGOS coverage you transmitt for boat recovery
          writeLogFile("Time to sleep too long. Recovery messages needed. Changing coverage_state to 0 and sleeping for "+ String(max_sleep_time_s) +" sec.");
          SetCoverageStateTo(0);
        }

      // --- MOVING TO NEXT STATUS ---
        if((millis() - initTime > maxFRM*3600*1000)) {
          writeLogFile("Fast Recovery Mode timeout! Not recovered for " + String(maxFRM) + " hours, so sleeping for " + String(secondsBeforeNextStatellite) + "seconds and moving to Drifting Mode at DM.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_DM);
        }else if(Vin_ADC < Bat_critlevel && batteryPresent()){
          writeLogFile("BATTERY ALERT! Sleeping for " + String(secondsBeforeNextStatellite) + " seconds and changing to LOWPWR.");
          sleepSecondsAndGoTo(secondsBeforeNextStatellite, ST_LOWPWR);
        }else{
          writeLogFile("ERROR! Sleeping for 5 minutes and moving to DM.");
          sleepSecondsAndGoTo(300, ST_DM);
        }
      break;
    default:
      SerialPrintDebugln("State ERROR - No state detected.");
      delay(1000);
      break;
  }
}

//------- FUNCTIONS FOR BASIC FUNCTIONALITY ---------------------------------------------------------------
void initializationprocedure(){
  eepromInitState();  // initialise epprom state to 0
  delay(10);  //Modify this two deletes to one
  deleteFile(Log_filename); // Deletes the log file with events. File will be created again during the program progress
  deleteFile(GPSfilename); //Deletes track file with GPS coordinates. File will be created again during the program progres
  deleteFile(SD_progress_filename); //Deletes progress file with file send steps. File will be created again during the program progres -> Should start with 1:0
  createProgressFile();  //create the file starting from 1:0 progress
  ConnectPeripherals(true, GPS_KIM);
  configureKIM();      //Configure KIM1
  SetCounterFailGPSTo_0();
  SetCounterFailWIFITo_0();
}
void pushButtonRefresh(int &pushedButton) {

  if (digitalRead(PB_1) == false) {

    #ifdef SERIAL_DEBUG
      SerialPrintDebugln("PB_1  pressed.");
      digitalWrite(LED_G, HIGH);  // to be sure visually that the button has been pushed when there is no serial monitor
      delay(2000);
      digitalWrite(LED_G, LOW);
    #endif
    pushedButton = 1;
  }
  else if (digitalRead(PB_2) == false) {
    #ifdef SERIAL_DEBUG
      SerialPrintDebugln("PB_2  pressed.");
      digitalWrite(LED_Y, HIGH); // to be sure visually that the button has been pushed when there is no serial monitor
      delay(2000);
      digitalWrite(LED_Y, LOW);
    #endif
    pushedButton = 2;
  }

  else if (digitalRead(PB_3) == false) {
    #ifdef SERIAL_DEBUG
      SerialPrintDebugln("PB_3  pressed.");
      digitalWrite(LED_R, HIGH); // to be sure visually that the button has been pushed when there is no serial monitor
      delay(2000);
      digitalWrite(LED_R, LOW);
    #endif
    pushedButton = 3;
  }
  // No case
  else {
    #ifdef SERIAL_DEBUG
    SerialPrintDebugln("No PB Pressed");
    #endif
    pushedButton = 0;
  }

  // wait until button has been released
  while ((digitalRead(PB_1) != true) or (digitalRead(PB_2) != true) or (digitalRead(PB_3) != true)) {

    delay(50);
  }
}
// Serial debug + SD logging helpers now live in logging.h / logging.cpp
bool deleteFile(const char *filename) {

  if (SD.exists(filename)) {
    SD.remove(filename);
    SerialPrintDebugln(String(filename) + " removed.");
    return true;
  } else {
    SerialPrintDebugln(String(filename) + " doesn't exist.");
    return false;
  }
}
void createProgressFile() {
  progressDataFileSD = SD.open(SD_progress_filename, FILE_WRITE);

  if (progressDataFileSD) {
    // Escribe "1:0" seguido de un salto de línea
    progressDataFileSD.println("1:0");

    // Cierra el archivo
    progressDataFileSD.close();

    SerialPrintDebugln("Progressfile initiated properly.");
  } else {
    SerialPrintDebugln("Error creating progressfile.");
  }
}
// EEPROM state-store helpers now live in eeprom_store.h / eeprom_store.cpp
// KIM-TX config/message part (configureKIM, sendGPSviaKIM, maskGPS) now in satellite_tx.h + satellite_tx.cpp
// SPP module (runSatellitePassPrediction, NextSatellite) now in satellite_spp.h + satellite_spp.cpp
// EEPROM state-store helpers now live in eeprom_store.h / eeprom_store.cpp
// ChangeSecondsInHoursAndMinutes + sleepSecondsAndGoTo now in power_sleep.h / power_sleep.cpp
// KIM-TX send part (SendGPSMessage, SendDataMessage, readSuccessFile, splitLineProgressFile, splitLineDataFile) now in satellite_tx.h + satellite_tx.cpp
// Config module (getInfoFromConfFile + its SD /conf.txt parsing) now in config.h + config.cpp
//------- FUNCTIONS FOR AOP TABLE GENERATION-----------------------------------------------------------------------
// SPP AOP-table helpers (parseLine, readSatelliteData, printAopTable) now in satellite_spp.h + satellite_spp.cpp
