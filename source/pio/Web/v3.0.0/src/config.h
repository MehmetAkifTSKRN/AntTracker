#pragma once
//=================================================================================================
//
//                    B U I L D - T I M E   H A R D W A R E   C O N F I G U R A T I O N
//
//  Everything else (telemetry medium, protocol, heading source, servo limits, WiFi, ELRS UID,
//  prediction, pins ...) is a RUNTIME setting, edited in the web UI at http://10.0.0.2
//  and stored in NVS. The values below are only the hardware choices that decide which
//  libraries get compiled in, plus the per-board default pins used on first boot / factory reset.
//
//=================================================================================================

#define MAJOR_VERSION       3
#define MINOR_VERSION       0
#define PATCH_LEVEL         0

#if !defined(ESP32)
  #error "This version of the tracker firmware (web configuration) supports ESP32 boards only. Use the files in /original for Teensy/STM32/ESP8266."
#endif

//==================================  M O T O R   T Y P E  ========================================
// Select one. Servo vs stepper selects different libraries, so it stays a build choice.
//#define STEPPERS
#define SERVOS

//==================================  B O A R D   V A R I A N T  ==================================
// PlatformIO sets PIO_ESP32_VARIANT in platformio.ini. Arduino IDE users select one here.
#if defined(PIO_ESP32_VARIANT)
  #define ESP32_VARIANT PIO_ESP32_VARIANT
#else
  #define ESP32_VARIANT     1    // ESP32 Dev Module
  //#define ESP32_VARIANT   4    // Heltec Wifi Kit 32 V3 (S3)
  //#define ESP32_VARIANT   5    // LILYGO TTGO T-Display ESP32 1.14" ST7789
  //#define ESP32_VARIANT   6    // LILYGO TTGO T2 ESP32 OLED
  //#define ESP32_VARIANT   8    // Lilygo T-Display-S3
  //#define ESP32_VARIANT   9    // ESP32-S3-DEVKIT-1 no display
  //#define ESP32_VARIANT  10    // ESP32-C3 Supermini
  //#define ESP32_VARIANT  12    // ESP32-S2 (S2 Mini / DevKit)
#endif

//==================================  O P T I O N A L   R A D I O S  ==============================
// Bluetooth Classic and BLE are large; enable with build flags -DAAT_BT and/or -DAAT_BLE.
// (You will probably need a larger app partition, e.g. huge_app.csv, which removes OTA space.)

//==================================  D E F A U L T   P I N S  ====================================
// Defaults only - every pin can be changed in the web UI (Settings > Pins). -1 = not used.
#if (ESP32_VARIANT == 1) || (ESP32_VARIANT == 11)   // ESP32 Dev Module / NodeMCU-32S
  #define DEF_IN_RX        16
  #define DEF_IN_TX        17
  #define DEF_BOXGPS_RX    13
  #define DEF_BOXGPS_TX     4
  #define DEF_SET_PIN       0     // LOW == pushed (BOOT button)
  #define DEF_STATUS_LED    2
  #define DEF_AZ_PIN       23
  #define DEF_EL_PIN       22
  #define DEF_SDA           4
  #define DEF_SCL          15
  #define DEF_UP_PIN       21
  #define DEF_DN_PIN       -1
  #define SSD1306_DISPLAY
  #define DEF_ADJ_PIN      26     // steppers only
  #define DEF_AZ_PULSE     32
  #define DEF_AZ_DIR       33
  #define DEF_EL_PULSE      2
  #define DEF_EL_DIR       15
#elif (ESP32_VARIANT == 4)       // Heltec Wifi Kit 32 V3 (S3)
  #define DEF_IN_RX        27
  #define DEF_IN_TX        17
  #define DEF_BOXGPS_RX    13
  #define DEF_BOXGPS_TX     4
  #define DEF_SET_PIN      12
  #define DEF_STATUS_LED   25
  #define DEF_AZ_PIN       32
  #define DEF_EL_PIN       33
  #define DEF_SDA          21
  #define DEF_SCL          22
  #define DEF_UP_PIN        0
  #define DEF_DN_PIN       35
  #define SSD1306_DISPLAY
  #define DEF_ADJ_PIN      26
  #define DEF_AZ_PULSE     32
  #define DEF_AZ_DIR       33
  #define DEF_EL_PULSE      2
  #define DEF_EL_DIR       15
#elif (ESP32_VARIANT == 5)       // TTGO T-Display ST7789
  #define DEF_IN_RX        27
  #define DEF_IN_TX        17
  #define DEF_BOXGPS_RX    13
  #define DEF_BOXGPS_TX    -1
  #define DEF_SET_PIN      12
  #define DEF_STATUS_LED   25
  #define DEF_AZ_PIN       32
  #define DEF_EL_PIN       33
  #define DEF_SDA          21
  #define DEF_SCL          22
  #define DEF_UP_PIN        0
  #define DEF_DN_PIN       35
  #define ST7789_DISPLAY
  #define DEF_ADJ_PIN      26
  #define DEF_AZ_PULSE     32
  #define DEF_AZ_DIR       33
  #define DEF_EL_PULSE      2
  #define DEF_EL_DIR       15
#elif (ESP32_VARIANT == 6)       // TTGO T2 OLED
  #define DEF_IN_RX        17
  #define DEF_IN_TX        18
  #define DEF_BOXGPS_RX    19
  #define DEF_BOXGPS_TX    21
  #define DEF_SET_PIN      15
  #define DEF_STATUS_LED   25
  #define DEF_AZ_PIN       14
  #define DEF_EL_PIN       16
  #define DEF_SDA          13
  #define DEF_SCL          14
  #define DEF_UP_PIN        0
  #define DEF_DN_PIN       35
  #define SSD1306_DISPLAY
  #define DEF_ADJ_PIN      26
  #define DEF_AZ_PULSE     32
  #define DEF_AZ_DIR       33
  #define DEF_EL_PULSE      2
  #define DEF_EL_DIR       15
#elif (ESP32_VARIANT == 8)       // Lilygo T-Display-S3
  #define DEF_IN_RX        10
  #define DEF_IN_TX        11
  #define DEF_BOXGPS_RX    13
  #define DEF_BOXGPS_TX    -1
  #define DEF_SET_PIN       1
  #define DEF_STATUS_LED    2
  #define DEF_AZ_PIN       12
  #define DEF_EL_PIN       11
  #define DEF_SDA          18
  #define DEF_SCL          17
  #define DEF_UP_PIN        0
  #define DEF_DN_PIN       14
  #define ST7789_DISPLAY
  #define DEF_ADJ_PIN      12
  #define DEF_AZ_PULSE     11
  #define DEF_AZ_DIR       10
  #define DEF_EL_PULSE     18
  #define DEF_EL_DIR       21
#elif (ESP32_VARIANT == 9)       // ESP32-S3-DevKit, no display
  #define DEF_IN_RX        10
  #define DEF_IN_TX        11
  #define DEF_BOXGPS_RX    13
  #define DEF_BOXGPS_TX    -1
  #define DEF_SET_PIN       1
  #define DEF_STATUS_LED    2
  #define DEF_AZ_PIN       12
  #define DEF_EL_PIN       11
  #define DEF_SDA          18
  #define DEF_SCL          17
  #define DEF_UP_PIN       -1
  #define DEF_DN_PIN       -1
  #define DEF_ADJ_PIN      12
  #define DEF_AZ_PULSE     11
  #define DEF_AZ_DIR       10
  #define DEF_EL_PULSE     18
  #define DEF_EL_DIR       21
#elif (ESP32_VARIANT == 10)      // ESP32-C3 Supermini, no display
  #define DEF_IN_RX        18
  #define DEF_IN_TX        19
  #define DEF_BOXGPS_RX    -1
  #define DEF_BOXGPS_TX    -1
  #define DEF_SET_PIN       1
  #define DEF_STATUS_LED    8
  #define DEF_AZ_PIN        2
  #define DEF_EL_PIN        3
  #define DEF_SDA           8
  #define DEF_SCL           9
  #define DEF_UP_PIN       -1
  #define DEF_DN_PIN       -1
  #define DEF_ADJ_PIN       2
  #define DEF_AZ_PULSE      3
  #define DEF_AZ_DIR        6
  #define DEF_EL_PULSE      7
  #define DEF_EL_DIR       10
#elif (ESP32_VARIANT == 12)      // ESP32-S2 (Lolin S2 Mini / S2 DevKit), no display - test board
  #define DEF_IN_RX        37
  #define DEF_IN_TX        39
  #define DEF_BOXGPS_RX    -1
  #define DEF_BOXGPS_TX    -1
  #define DEF_SET_PIN       0     // BOOT button
  #define DEF_STATUS_LED   15     // S2 Mini onboard LED
  #define DEF_AZ_PIN       16
  #define DEF_EL_PIN       18
  #define DEF_SDA          33
  #define DEF_SCL          35
  #define DEF_UP_PIN       -1
  #define DEF_DN_PIN       -1
  #define DEF_ADJ_PIN      -1
  #define DEF_AZ_PULSE     16
  #define DEF_AZ_DIR       17
  #define DEF_EL_PULSE     18
  #define DEF_EL_DIR       21
#else
  #error "Unknown ESP32_VARIANT"
#endif

#if defined(SSD1306_DISPLAY) || defined(ST7789_DISPLAY)
  #define DISPLAY_PRESENT
#endif

//==================================  M O T O R   L I B R A R Y  ==================================
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32S2)
  #if defined STEPPERS
    #define _ACCELSTEP
  #else
    #define _ESPSERVO
  #endif
#else
  #if defined STEPPERS
    #define _MOBASTEP
  #else
    #define _MOBASERVO
  #endif
#endif

#if defined(STEPPERS) && defined(SERVOS)
  #error "Choose only one motor type"
#endif

//==================================  M A V L I N K   I D E N T I T Y  ============================
#define DEVICE_SYSID     251      // Our Mavlink identity
#define DEVICE_COMPID    158      // MAV_COMP_ID_PERIPHERAL
