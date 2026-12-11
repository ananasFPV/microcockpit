#pragma once
// Pin maps. Waveshare pins must be checked against the board schematic
// (docs.waveshare.com/ESP32-S3-LCD-1.9 -> Resources) before first flash.

#if defined(BOARD_WAVESHARE_S3_LCD19)
  #define BOARD_NAME      "Waveshare ESP32-S3-LCD-1.9"
  #define PIN_LCD_MOSI    13   // звірити зі схемою
  #define PIN_LCD_SCLK    10   // звірити зі схемою
  #define PIN_LCD_CS      12   // звірити зі схемою
  #define PIN_LCD_DC      11   // звірити зі схемою
  #define PIN_LCD_RST     9    // звірити зі схемою
  #define PIN_LCD_BL      14   // звірити зі схемою
  #define PIN_I2C_SDA     47   // звірити зі схемою (QMI8658 + BMP280)
  #define PIN_I2C_SCL     48   // звірити зі схемою
  #define PIN_UART1_RX    17   // CRSF tap A (FC TX -> receiver: telemetry)
  #define PIN_UART2_RX    18   // CRSF tap B (receiver TX -> FC: link stats) or GPS
  #define PIN_LED_ANNUN   21
  #define PIN_VBAT_ADC    1
  #define LCD_OFFSET_X    35
  #define LCD_OFFSET_Y    0
  #define IMU_QMI8658     1
#elif defined(BOARD_MICROCOCKPIT_V1)
  #define BOARD_NAME      "MicroCockpit v1"
  #define PIN_LCD_MOSI    11
  #define PIN_LCD_SCLK    12
  #define PIN_LCD_CS      10
  #define PIN_LCD_DC      9
  #define PIN_LCD_RST     8
  #define PIN_LCD_BL      7
  #define PIN_I2C_SDA     5
  #define PIN_I2C_SCL     6
  #define PIN_UART1_RX    17
  #define PIN_UART2_RX    18
  #define PIN_LED_ANNUN   21
  #define PIN_VBAT_ADC    2    // 1:11 divider, 2S..4S
  #define LCD_OFFSET_X    35
  #define LCD_OFFSET_Y    0
  #define IMU_ICM42688    1
#else
  #error "Select a board env in platformio.ini"
#endif

// Backlight PWM far above any camera line rate -> no rolling-shutter banding on FPV video
#define BL_PWM_FREQ_HZ   40000
#define BL_PWM_BITS      10
