// Verified TFT_eSPI setup for custom ESP32-S3-N16R8 + 3.5" ILI9488
#define USER_SETUP_INFO "ESP32-S3 ILI9488 Custom"
#define USE_HSPI_PORT
#define ILI9488_DRIVER

#define TFT_WIDTH  320
#define TFT_HEIGHT 480

#define TFT_MOSI 11
#define TFT_MISO -1
#define TFT_SCLK 14
#define TFT_CS   10
#define TFT_DC    5
#define TFT_RST   4
#define TFT_BL    6
#define TFT_BACKLIGHT_ON HIGH
#define TOUCH_CS -1

#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define LOAD_FONT6
#define LOAD_FONT7
#define LOAD_FONT8
#define LOAD_GFXFF
#define SMOOTH_FONT

#define SPI_FREQUENCY      27000000
#define SPI_READ_FREQUENCY 16000000
