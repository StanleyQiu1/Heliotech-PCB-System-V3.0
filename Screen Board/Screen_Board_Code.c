#include "main.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>
/* Keep this merged firmware within the C011 flash budget.
 * Build the whole Cube project with -Os as well, including the HAL sources. */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os")
#endif

/* GILBERT V3.0 - Screen board - Firmware 1125 (filename and music progress)
 * STM32C011F6P6, 480x320 flipped landscape, RGB565, SPI1.
 * Page 1: artificial horizon. Page 2: compact solid solar car mesh. Page 3: Pi advice. Page 4: music.
 * All live data arrive from the MAIN ECU on ONE USART2/RS485 connection.
 * UART 115200 8N1. RX interrupt ring; frame A5 5A ID LEN payload CRC8.
 * Main ECU must implement the documented screen protocol and freshness rules.
 * Battery SOC is a GENERIC, UNCALIBRATED voltage estimate, not BMS SOC.
 * Use MPPT BATTERY-terminal voltage; PV V/A/W are separate measurements.
 * Default LIVE: fields stay -- until valid, fresh ECU-forwarded packets arrive.
 * demo_mode=1 in debugger gives explicitly labeled simulated data.
 * +roll = right side down, +pitch = nose down; yaw is relative, not a compass.
 * Keep Cube-generated MSP and interrupt files; enable USART2 global interrupt.
 * Keep HAL_UART_IRQHandler(&huart2) in generated USART2_IRQHandler().
 * Never compile this alongside another main.c: replace its contents.
 * Read the supplied protocol guide before connecting the main ECU sender.
 * 1115: receive-only UART; hold TFT reset during a 1500 ms power-settle interval; bring up
 * TFT before USART2. UART startup failures retry without blocking the UI.
 * 1117: add MPPT and SPEED link indicators in the shared header.
 * MPPT: fresh 0x13 + 0x14 telemetry, or 0x23 heartbeat.
 * SPEED: 0x24 heartbeat from the ECU when real motor speed data are fresh.
 * Both new heartbeats have zero payload; no Pi result is used as actual speed.
 * 1119: screen-side IMU mounting compensation for a sideways main PCB.
 * Assumes sensor X points forward, raw roll +90 deg when the car is level.
 * Change SCREEN_IMU_MOUNT_ROLL_DEG10 to -900 for the opposite mount.
 * Actual car roll is raw roll minus the mount angle, wrapped to +/-180.
 * Pitch and yaw retain their original values for this pure X-axis rotation.
 * Gyro Y/Z are also mapped to vehicle axes. MAIN ECU firmware is unchanged.
 * 1121: Pi music page and current track metadata.
 * 1123: lossless compact horizon geometry, saving 416 bytes of static RAM.
 * 1125: longer filename, actual playback time, paused state and playlist previews.
 * Screen packet buffer stays 49 bytes; queue arrives in its own CRC-checked frame.
 * No option byte, bootloader, clock frequency, pin mapping or startup changes.
 * startup_stage: 1 main, 2 GPIO settling, 3 clock done, 4 SPI done,
 * 5 TFT init, 6 startup art/dashboard, 7 dashboard loop.
 */

SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart2;

#ifndef ENABLE_STARTUP_SPLASH
#define ENABLE_STARTUP_SPLASH 1
#endif
#define TFT_W 480
#define TFT_H 320
/* Preserve the 180-degree landscape rotation; bit 3 selects BGR.
 * If red and blue look swapped on your panel, set TFT_BGR_ORDER to 0. */
#ifndef TFT_BGR_ORDER
#define TFT_BGR_ORDER 1
#endif
#define TFT_MADCTL (0xE0U | (TFT_BGR_ORDER ? 0x08U : 0x00U))
/* Recovery build: return to the previously working 12 MHz SPI. */
#ifndef TFT_SPI_PRESCALER
#define TFT_SPI_PRESCALER SPI_BAUDRATEPRESCALER_4
#endif
#define TFT_DC GPIO_PIN_0
#define RS485_DE GPIO_PIN_1
#define TFT_CS GPIO_PIN_4
#define TFT_RST GPIO_PIN_8
#define DC_COMMAND GPIO_PIN_RESET
#define DC_DATA GPIO_PIN_SET
#define RGB(r,g,b) ((uint16_t)((((r)&0xF8U)<<8)|(((g)&0xFCU)<<3)|((b)>>3)))
#define BG         RGB(0,0,0)
#define TERM       RGB(72,255,104)
#define DIM        RGB(20,126,45)
#define LINK_GREEN RGB(0,230,60)
#define LINK_RED   RGB(240,40,48)
#define SKY        RGB(0,119,177)
#define GROUND     RGB(142,76,35)
#define WHITE      RGB(245,249,252)
#define YELLOW     RGB(255,225,45)
#define INK        RGB(12,22,28)
#define MODEL_X 169
#define MODEL_Y 63
#define MODEL_W 306
#define MODEL_H 198
#define CX (MODEL_W/2)
#define CY (MODEL_H/2)
#define TARGET_FRAME_MS 10U
#define TEXT_PERIOD_MS 250U
#define HEADING_PERIOD_MS 80U
#define Q12 4096
#define MAX_LINES 52

#ifndef SCREEN_RS485_ENABLE
#define SCREEN_RS485_ENABLE 1
#endif
#define SCREEN_FIRMWARE_ID (SCREEN_RS485_ENABLE ? 1125U : 1126U)
volatile uint32_t firmware_id = SCREEN_FIRMWARE_ID;
/* Cold-start diagnostics; UART errors must not prevent display startup. */
volatile uint32_t startup_stage, uart_init_ok, uart_init_status, uart_init_attempts;
volatile uint32_t uart_rx_bytes, uart_last_error;
static uint32_t uart_init_last_ms;
#ifndef SCREEN_COLD_SETTLE_MS
#define SCREEN_COLD_SETTLE_MS 1500U
#endif
volatile uint32_t mcu_alive, clock_frequency, spi_status, spi_errors;
volatile uint32_t tft_init_ok, frames_written, error_flag, frame_ms;
volatile uint32_t frame_period_ms, fps_x10, spi_clock_hz, pixels_written;
/* STM32 is little-endian; store byte-swapped RGB565 in aligned words.
 * HAL still transmits 8-bit bytes, in the same order as firmware 1107. */
static uint16_t row_words[MODEL_W];
#define row_buffer ((uint8_t *)row_words)
static uint16_t column_first, column_last;
static uint8_t column_valid;
static inline uint16_t wire_color(uint16_t c) {
    return (uint16_t)((c << 8) | (c >> 8));
}
void SystemClock_Config(void);
void Error_Handler(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static uint8_t MX_USART2_UART_Init(void);
static void uart_try_start(void);
static void rx_service(void);
static void service_delay(uint32_t ms);

static void cs(uint8_t on) { HAL_GPIO_WritePin(GPIOA,TFT_CS,on?GPIO_PIN_RESET:GPIO_PIN_SET); }
static void dc(uint8_t data) { HAL_GPIO_WritePin(GPIOA,TFT_DC,data?DC_DATA:DC_COMMAND); }
static uint8_t spi_write(uint8_t *data, uint16_t n) {
    spi_status = HAL_SPI_Transmit(&hspi1,data,n,100);
    rx_service();
    if (spi_status != HAL_OK) { spi_errors++; column_valid=0; return 0; }
    return 1;
}
static uint8_t command(uint8_t cmd, uint8_t *data, uint16_t n) {
    uint8_t ok;
    cs(1); dc(0); ok=spi_write(&cmd,1);
    if (ok && n) { dc(1); ok=spi_write(data,n); }
    cs(0); return ok;
}
static uint8_t tft_init(void) {
    uint8_t d;
    column_valid=0;
    cs(0);
    HAL_GPIO_WritePin(GPIOA,TFT_RST,GPIO_PIN_SET); service_delay(20);
    HAL_GPIO_WritePin(GPIOA,TFT_RST,GPIO_PIN_RESET); service_delay(50);
    HAL_GPIO_WritePin(GPIOA,TFT_RST,GPIO_PIN_SET); service_delay(150);
    if (!command(0x01,NULL,0)) return 0;
    service_delay(150);
    if (!command(0x11,NULL,0)) return 0;
    service_delay(150);
    d=0x55; if (!command(0x3A,&d,1)) return 0;
    d=TFT_MADCTL; if (!command(0x36,&d,1)) return 0;
    if (!command(0x13,NULL,0)) return 0;
    service_delay(10);
    if (!command(0x29,NULL,0)) return 0;
    service_delay(100); return 1;
}
static uint8_t begin_pixels(int x,int y,int w,int h) {
    if (x<0 || y<0 || w<1 || h<1 || x+w>TFT_W || y+h>TFT_H) return 0;
    int xe=x+w-1, ye=y+h-1;
    uint8_t a[4]={(uint8_t)(x>>8),(uint8_t)x,(uint8_t)(xe>>8),(uint8_t)xe};
    /* Most neighboring dirty scanlines share at least some identical
     * column ranges. Do not resend CASET if the range is unchanged. */
    if (!column_valid || column_first!=(uint16_t)x || column_last!=(uint16_t)xe) {
        if (!command(0x2A,a,4)) return 0;
        column_first=(uint16_t)x; column_last=(uint16_t)xe; column_valid=1;
    }
    a[0]=(uint8_t)(y>>8); a[1]=(uint8_t)y; a[2]=(uint8_t)(ye>>8); a[3]=(uint8_t)ye;
    if (!command(0x2B,a,4)) return 0;
    uint8_t cmd=0x2C;
    cs(1); dc(0);
    if (!spi_write(&cmd,1)) { cs(0); return 0; }
    dc(1); return 1;
}
static inline void pixel(int x,uint16_t c) { row_words[x]=wire_color(c); }
static void row_fill(int w,uint16_t c) {
    uint16_t packed=wire_color(c);
    for(int x=0;x<w;x++) row_words[x]=packed;
}
static uint8_t rect(int x,int y,int w,int h,uint16_t c) {
    if (!begin_pixels(x,y,w,h)) return 0;
    row_fill(MODEL_W,c);
    uint32_t remaining=(uint32_t)w*(uint32_t)h;
    while(remaining) {
        uint16_t n=(uint16_t)(remaining>MODEL_W?MODEL_W:remaining);
        if(!spi_write(row_buffer,(uint16_t)(n*2U))){cs(0);return 0;}
        remaining-=n;
    }
    cs(0); return 1;
}
static const uint8_t font_map[95] = {
    [0]=0,[5]=1,[8]=2,[9]=3,[11]=4,[13]=5,[14]=6,[15]=7,[16]=8,[17]=9,
    [18]=10,[19]=11,[20]=12,[21]=13,[22]=14,[23]=15,[24]=16,[25]=17,[26]=18,[33]=19,
    [34]=20,[35]=21,[36]=22,[37]=23,[38]=24,[39]=25,[40]=26,[41]=27,[42]=28,[43]=29,
    [44]=30,[45]=31,[46]=32,[47]=33,[48]=34,[49]=35,[50]=36,[51]=37,[52]=38,[53]=39,
    [54]=40,[55]=41,[56]=42,[57]=43,[58]=44,[65]=45,[66]=46,[68]=47,[69]=48,[73]=49,
    [76]=50,[78]=51,[84]=52,[85]=53,[89]=54,
};
static const uint8_t font[][7] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00},
    {0x19,0x19,0x02,0x04,0x08,0x13,0x13},
    {0x02,0x04,0x08,0x08,0x08,0x04,0x02},
    {0x08,0x04,0x02,0x02,0x02,0x04,0x08},
    {0x00,0x04,0x04,0x1F,0x04,0x04,0x00},
    {0x00,0x00,0x00,0x1F,0x00,0x00,0x00},
    {0x00,0x00,0x00,0x00,0x00,0x06,0x06},
    {0x01,0x01,0x02,0x04,0x08,0x10,0x10},
    {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E},
    {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E},
    {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F},
    {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E},
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02},
    {0x1F,0x10,0x10,0x1E,0x01,0x01,0x1E},
    {0x0E,0x10,0x10,0x1E,0x11,0x11,0x0E},
    {0x1F,0x01,0x02,0x04,0x08,0x08,0x08},
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E},
    {0x0E,0x11,0x11,0x0F,0x01,0x01,0x0E},
    {0x00,0x06,0x06,0x00,0x06,0x06,0x00},
    {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11},
    {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E},
    {0x0F,0x10,0x10,0x10,0x10,0x10,0x0F},
    {0x1E,0x11,0x11,0x11,0x11,0x11,0x1E},
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F},
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10},
    {0x0F,0x10,0x10,0x17,0x11,0x11,0x0F},
    {0x11,0x11,0x11,0x1F,0x11,0x11,0x11},
    {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E},
    {0x07,0x02,0x02,0x02,0x12,0x12,0x0C},
    {0x11,0x12,0x14,0x18,0x14,0x12,0x11},
    {0x10,0x10,0x10,0x10,0x10,0x10,0x1F},
    {0x11,0x1B,0x15,0x15,0x11,0x11,0x11},
    {0x11,0x19,0x15,0x13,0x11,0x11,0x11},
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E},
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10},
    {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D},
    {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11},
    {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E},
    {0x1F,0x04,0x04,0x04,0x04,0x04,0x04},
    {0x11,0x11,0x11,0x11,0x11,0x11,0x0E},
    {0x11,0x11,0x11,0x11,0x11,0x0A,0x04},
    {0x11,0x11,0x11,0x15,0x15,0x15,0x0A},
    {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11},
    {0x11,0x11,0x0A,0x04,0x04,0x04,0x04},
    {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F},
    {0x00,0x00,0x0E,0x01,0x0F,0x11,0x0F},
    {0x10,0x10,0x16,0x19,0x11,0x11,0x1E},
    {0x01,0x01,0x0D,0x13,0x11,0x11,0x0F},
    {0x00,0x00,0x0E,0x11,0x1F,0x10,0x0E},
    {0x04,0x00,0x0C,0x04,0x04,0x04,0x0E},
    {0x0C,0x04,0x04,0x04,0x04,0x04,0x0E},
    {0x00,0x00,0x16,0x19,0x11,0x11,0x11},
    {0x04,0x04,0x1F,0x04,0x04,0x05,0x02},
    {0x00,0x00,0x11,0x11,0x11,0x13,0x0D},
    {0x00,0x00,0x11,0x11,0x0F,0x01,0x0E},
};

static const int16_t sin90[91] = {
    0,71,143,214,286,357,428,499,570,641,711,782,
    852,921,991,1060,1129,1198,1266,1334,1401,1468,1534,1600,
    1666,1731,1796,1860,1923,1986,2048,2110,2171,2231,2290,2349,
    2408,2465,2522,2578,2633,2687,2741,2793,2845,2896,2946,2996,
    3044,3091,3138,3183,3228,3271,3314,3355,3396,3435,3474,3511,
    3547,3582,3617,3650,3681,3712,3742,3770,3798,3824,3849,3873,
    3896,3917,3937,3956,3974,3991,4006,4021,4034,4046,4056,4065,
    4074,4080,4086,4090,4094,4095,4096
};

static void text(int x,int y,const char *s,int scale,uint16_t fg,uint16_t bg) {
    int len=0;
    while(s[len] && (len+1)*6*scale <= TFT_W-x && (len+1)*6*scale <= MODEL_W) len++;
    int w=len*6*scale,h=7*scale;
    if(!len || !begin_pixels(x,y,w,h)) return;
    for(int r=0;r<7;r++) {
        for(int i=0;i<len;i++) {
            unsigned char c=(unsigned char)s[i];
            uint8_t bits=(c>=32 && c<=126)?font[font_map[c-32]][r]:0;
            for(int k=0;k<6;k++) {
                uint16_t col=(k<5 && (bits & (1U<<(4-k))))?fg:bg;
                for(int j=0;j<scale;j++) pixel((i*6+k)*scale+j,col);
            }
        }
        for(int repeat=0;repeat<scale;repeat++) {
            if(!spi_write(row_buffer,(uint16_t)(2*w))) {cs(0);return;}
        }
    }
    cs(0);
}
/* Fixed-width signed number: +123.4, no printf or float dependency. */
static void number10(char out[7],int32_t v) {
    if(v>9999)v=9999;
    if(v<-9999)v=-9999;
    char sign=v<0?'-':'+';
    if(v<0)v=-v;
    out[0]=' ';out[1]=' ';out[2]=' ';
    if(v>=1000) {out[0]=sign;out[1]=(char)('0'+(v/1000)%10);out[2]=(char)('0'+(v/100)%10);}
    else if(v>=100){out[1]=sign;out[2]=(char)('0'+(v/100)%10);}
    else out[2]=sign;
    out[3]=(char)('0'+(v/10)%10);out[4]='.';out[5]=(char)('0'+v%10);out[6]=0;
}
static int32_t sinq(int32_t d) {
    d%=360; if(d<0) d+=360;
    if(d<=90) return sin90[d];
    if(d<=180) return sin90[180-d];
    if(d<=270) return -sin90[d-180];
    return -sin90[360-d];
}
static int32_t cosq(int32_t d) { return sinq(d+90); }
static int32_t qmul(int32_t a,int32_t b) { return (a*b)/4096; }

#define ORIENT_BG    RGB(218,225,231)
#define ORIENT_INK   RGB(19,28,36)
#define ORIENT_LINE  RGB(150,165,177)
#define SOLAR_TOP    RGB(10,35,90)
#define SOLAR_ALT    RGB(19,53,114)
#define SOLAR_SEAM   RGB(70,90,125)
#define BODY_SIDE    RGB(28,30,35)
#define BODY_DARK    RGB(5,7,10)
#define BODY_NOSE    RGB(40,42,47)
#define TIRE         RGB(11,13,16)
#define RIM          RGB(103,112,125)
#define HUB          RGB(213,221,231)
#define CANOPY_DARK  RGB(20,88,125)
#define CANOPY_LIGHT RGB(106,196,225)
#define TILT_COLOR   RGB(172,50,8)

static const int8_t car_vertices[][3] = {
    {109,-1,0},{109,-1,1},{109,1,1},{109,1,0},{109,1,-1},{109,-1,-1},
    {75,-31,9},{75,-22,12},{75,22,12},{75,31,9},{75,22,-11},{75,-22,-11},
    {40,-40,10},{40,-28,12},{40,28,12},{40,40,10},{40,28,-5},{40,-28,-5},
    {0,28,-3},{0,-28,-3},{-44,28,1},{-44,-28,1},{-109,-40,6},{-109,-28,6},
    {-109,28,6},{-109,40,6},{-109,28,4},{-109,-28,4},{50,-44,-15},{53,-44,-5},
    {72,-44,-5},{76,-44,-15},{72,-44,-24},{53,-44,-24},{50,-38,-15},{53,-38,-5},
    {72,-38,-5},{76,-38,-15},{72,-38,-24},{53,-38,-24},{48,38,-15},{53,38,-5},
    {72,38,-5},{76,38,-15},{72,38,-24},{53,38,-24},{48,44,-15},{53,44,-5},
    {72,44,-5},{76,44,-15},{72,44,-24},{53,44,-24},{-41,-3,-19},{-37,-3,-9},
    {-18,-3,-9},{-13,-3,-19},{-18,-3,-28},{-37,-3,-28},{-41,3,-19},{-37,3,-9},
    {-18,3,-9},{-13,3,-19},{-18,3,-28},{-37,3,-28},{62,-44,-15},{62,-38,-15},
    {62,38,-15},{62,44,-15},{-27,-3,-19},{-27,3,-19},{40,0,12},{33,9,12},
    {15,13,12},{-3,9,12},{-10,0,12},{-3,-9,12},{15,-13,12},{33,-9,12},
    {32,0,25},{15,10,25},{-2,0,25},{15,-10,25},{15,0,31},{-89,-27,8},
    {-87,-27,8},{-87,27,8},{-89,27,8},{-45,-27,10},{-43,-27,10},{-43,27,10},
    {-45,27,10},
};
static const uint8_t faces[][4] = {
    {0,1,7,3},{0,7,6,3},{1,2,8,3},{1,8,7,3},{2,3,9,3},{2,9,8,3},
    {3,4,10,2},{3,10,9,2},{4,5,11,2},{4,11,10,2},{5,0,6,1},{5,6,11,1},
    {6,7,13,1},{6,13,12,1},{7,8,14,0},{7,14,13,7},{8,9,15,1},{8,15,14,1},
    {9,10,16,2},{9,16,15,2},{10,11,17,2},{10,17,16,2},{11,6,12,1},{11,12,17,1},
    {12,13,23,1},{12,23,22,1},{13,14,24,0},{13,24,23,7},{14,15,25,1},{14,25,24,1},
    {15,16,26,2},{15,26,25,2},{16,17,27,2},{16,27,26,2},{17,12,22,1},{17,22,27,1},
    {0,1,2,3},{0,2,3,3},{0,3,4,3},{0,4,5,3},{22,23,24,1},{22,24,25,1},
    {22,25,26,1},{22,26,27,1},{28,29,35,5},{28,35,34,5},{29,30,36,5},{29,36,35,5},
    {30,31,37,5},{30,37,36,5},{31,32,38,5},{31,38,37,5},{32,33,39,5},{32,39,38,5},
    {33,28,34,5},{33,34,39,5},{28,29,30,6},{28,30,31,6},{28,31,32,6},{28,32,33,6},
    {34,35,36,6},{34,36,37,6},{34,37,38,6},{34,38,39,6},{40,41,47,5},{40,47,46,5},
    {41,42,48,5},{41,48,47,5},{42,43,49,5},{42,49,48,5},{43,44,50,5},{43,50,49,5},
    {44,45,51,5},{44,51,50,5},{45,40,46,5},{45,46,51,5},{40,41,42,6},{40,42,43,6},
    {40,43,44,6},{40,44,45,6},{46,47,48,6},{46,48,49,6},{46,49,50,6},{46,50,51,6},
    {52,53,59,5},{52,59,58,5},{53,54,60,5},{53,60,59,5},{54,55,61,5},{54,61,60,5},
    {55,56,62,5},{55,62,61,5},{56,57,63,5},{56,63,62,5},{57,52,58,5},{57,58,63,5},
    {52,53,54,6},{52,54,55,6},{52,55,56,6},{52,56,57,6},{58,59,60,6},{58,60,61,6},
    {58,61,62,6},{58,62,63,6},{11,17,65,1},{10,16,66,1},{19,21,68,1},{18,20,69,1},
    {18,19,68,1},{18,68,69,1},{70,71,78,8},{71,79,78,8},{71,72,79,8},{78,79,82,9},
    {72,73,79,8},{73,80,79,8},{73,74,80,8},{79,80,82,9},{74,75,80,8},{75,81,80,8},
    {75,76,81,8},{80,81,82,9},{76,77,81,8},{77,78,81,8},{77,70,78,8},{81,78,82,9},
    {83,84,85,10},{83,85,86,10},{87,88,89,10},{87,89,90,10},
};


#define PITCH_PIXELS 3
/* At higher SPI speeds, merging nearby dirty spans can save command
 * overhead. It may transfer some unchanged pixels. */
#define DIRTY_GAP 24
#define MAX_MARKS 36

typedef struct {
    int16_t x0,y0,x1,y1;
    /* Q8 slope: current segments span at most 87 horizontal pixels.
     * For nonhorizontal lines the denominator is at least one pixel.
     * Thus the signed Q8 value fits int16_t without precision loss.
     * style: bit 0 = radius (0 or 1); bit 1 = yellow (else white). */
    int16_t slope;
    uint8_t style;
} Line;
_Static_assert(sizeof(Line)==12U,"Horizon Line must occupy 12 bytes");
typedef struct { int16_t x,y; char s[4]; } Label;
typedef struct {
    int32_t sr,cr,pitch_q;
    unsigned nline,nlabel,ladder_count;
    Line lines[MAX_LINES];
    Label labels[MAX_MARKS];
} Horizon;

#define VERTS (sizeof(car_vertices)/sizeof(car_vertices[0]))
#define FACES (sizeof(faces)/sizeof(faces[0]))
#define Q 64
#define BADGE_W 15
#define BADGE_H 18

typedef struct { int16_t x,y,z; } Point;

/* The C011 has 6 KiB SRAM. Both views reuse this workspace; only one
 * renderer is active. Reset its state whenever changing pages. */
#define CAR_X MODEL_X
#define CAR_Y MODEL_Y
#define CAR_W MODEL_W
#define CAR_H 174
#define FACE_BAND_H 8
typedef union {
#if ENABLE_STARTUP_SPLASH
    struct { uint8_t history[2048],line[60]; } splash;
#endif
    struct { Horizon p[2]; uint16_t prev[MODEL_W]; } horizon;
    struct {
        Point proj[VERTS];
        uint16_t depth[CAR_W];
        uint8_t left[CAR_H],right[CAR_H],lo[FACES],hi[FACES];
    } car;
} RenderWorkspace;
static RenderWorkspace workspace;
#define poses workspace.horizon.p
#define previous_row workspace.horizon.prev
#define projected workspace.car.proj
#define depth_row workspace.car.depth
#define old_left workspace.car.left
#define old_right workspace.car.right
#define face_lo workspace.car.lo
#define face_hi workspace.car.hi
static uint8_t pose_valid,pose_index;
static int32_t old_roll,old_pitch,cached_yaw;
static uint32_t heading_last;
static int min_x,max_x,old_valid;
static int32_t old_r,old_p,old_y;
static int badge_x[2],badge_y[2];
static int cached_roll_arrow,cached_pitch_arrow;

static int clamp(int v,int a,int b) { return v<a?a:v>b?b:v; }
static int32_t wrap_roll(int32_t r) {
    r%=3600; if(r>1800)r-=3600; if(r<-1800)r+=3600; return r;
}
/* Linear interpolation of the existing Q12 lookup table at 0.1 degree. */
static int32_t sin10(int32_t a) {
    a%=3600; if(a<0)a+=3600;
    int32_t d=a/10,f=a%10;
    return (sinq(d)*(10-f)+sinq(d+1)*f)/10;
}
static int ceildiv(int a,int b) { return a>0?(a+b-1)/b:a/b; }

static void line_add(Horizon *h,int x0,int y0,int x1,int y1,
                     uint16_t color,uint8_t radius) {
    if((x0<-3 && x1<-3)||(x0>MODEL_W+2 && x1>MODEL_W+2)||
       (y0<-3 && y1<-3)||(y0>MODEL_H+2 && y1>MODEL_H+2))return;
    if(h->nline>=MAX_LINES)return;
    if(y0>y1){int t=x0;x0=x1;x1=t;t=y0;y0=y1;y1=t;}
    Line *l=&h->lines[h->nline++];
    l->x0=(int16_t)x0;l->y0=(int16_t)y0;
    l->x1=(int16_t)x1;l->y1=(int16_t)y1;
    l->slope=(int16_t)(y1==y0?0:(x1-x0)*256/(y1-y0));
    l->style=(uint8_t)((radius&1U)|(color==YELLOW?2U:0U));
}
static void label_add(Horizon *h,int x,int y,int n) {
    if(x<-12||x>=MODEL_W||y<-7||y>=MODEL_H||h->nlabel>=MAX_MARKS)return;
    Label *l=&h->labels[h->nlabel++];
    l->x=(int16_t)x;l->y=(int16_t)y;
    unsigned v=(unsigned)(n<0?-n:n); unsigned i=0;
    if(n<0)l->s[i++]='-';
    if(v>=10)l->s[i++]=(char)('0'+v/10);
    l->s[i++]=(char)('0'+v%10);l->s[i]=0;
}
static void transform(const Horizon *h,int u,int v,int *x,int *y) {
    *x=CX+(int)((h->cr*u+h->sr*v)/Q12);
    *y=CY+(int)((-h->sr*u+h->cr*v)/Q12);
}
/* Bank scale is fixed; pointer follows roll. Positive roll = right bank. */
static void bank_point(int a,int radius,int *x,int *y) {
    *x=CX+qmul(radius,sinq(a)); *y=CY-qmul(radius,cosq(a));
}
static void make_pose(Horizon *h,int32_t r,int32_t p) {
    h->nline=0;h->nlabel=0;
    h->sr=sin10(r);h->cr=sin10(r+900);
    h->pitch_q=p*PITCH_PIXELS*Q12/10;
    /* Pitch ladder. Its values are aviation-style: positive = nose up.
     * At +nose up the horizon moves down, toward the ground. */
    int pitch_offset=-(int)(h->pitch_q/Q12);
    for(int mark=-90;mark<=90;mark+=5) {
        if(mark==0)continue;
        int v=pitch_offset-mark*PITCH_PIXELS;
        int major=(mark%10==0),half=major?43:19;
        int ax,ay,bx,by;
        transform(h,-half,v,&ax,&ay);transform(h,half,v,&bx,&by);
        line_add(h,ax,ay,bx,by,WHITE,0);
        if(major) {
            int lx,ly,rx,ry;
            transform(h,-half-13,v,&lx,&ly);transform(h,half+13,v,&rx,&ry);
            int len=mark<0?3:2;
            label_add(h,lx-len*3,ly-3,mark);
            label_add(h,rx-len*3,ry-3,mark);
        }
    }
    h->ladder_count=h->nline;
    /* Bank scale: clear ticks at 0, +/-10,20,30,45,60 degrees. */
    static const int8_t banks[]={-60,-45,-30,-20,-10,0,10,20,30,45,60};
    for(unsigned i=0;i<sizeof(banks)/sizeof(banks[0]);i++) {
        int a=banks[i],x0,y0,x1,y1;
        int long_tick=(a==0||a%30==0||a==45||a==-45);
        bank_point(a,90,&x0,&y0);bank_point(a,long_tick?80:84,&x1,&y1);
        line_add(h,x0,y0,x1,y1,WHITE,0);
    }
    /* Bank pointer wraps around the scale; saturates past +/-60. */
    int ba=clamp((int)(r/10),-60,60),tx,ty,lx,ly,rx,ry;
    bank_point(ba,76,&tx,&ty);bank_point(ba-5,66,&lx,&ly);bank_point(ba+5,66,&rx,&ry);
    line_add(h,lx,ly,tx,ty,YELLOW,1);
    line_add(h,tx,ty,rx,ry,YELLOW,1);
    line_add(h,lx,ly,rx,ry,YELLOW,0);
}
static void paint(uint16_t *row,int a,int b,uint16_t packed) {
    if(a<0)a=0;
    if(b>=MODEL_W)b=MODEL_W-1;
    for(int x=a;x<=b;x++)row[x]=packed;
}
static void paint_reverse(uint16_t *row,int a,int b,uint16_t packed,int rev) {
    if(rev)paint(row,MODEL_W-1-b,MODEL_W-1-a,packed);
    else paint(row,a,b,packed);
}
static void draw_line_row(uint16_t *row,const Line *l,int y) {
    int r=l->style&1U;
    if(y<l->y0-r||y>l->y1+r)return;
    uint16_t color=wire_color((l->style&2U)?YELLOW:WHITE);
    if(l->y0==l->y1){int a=l->x0,b=l->x1;if(a>b){int t=a;a=b;b=t;}paint(row,a-r,b+r,color);return;}
    int yy=clamp(y,l->y0,l->y1);
    int a=yy==l->y1?l->x1:l->x0+l->slope*(yy-l->y0)/256;
    int b=a;
    if(yy<l->y1 && (l->slope>256||l->slope<-256))
        b=yy+1==l->y1?l->x1:l->x0+l->slope*(yy+1-l->y0)/256;
    if(a>b){int t=a;a=b;b=t;}
    paint(row,a-r,b+r,color);
}
static void glyph_row(uint16_t *row,int x,int y,const char *s,int yy,uint16_t color) {
    int r=yy-y;if(r<0||r>=7)return;
    for(int i=0;s[i];i++) {
        unsigned char c=(unsigned char)s[i];
        uint8_t bits=(c>=32&&c<=126)?font[font_map[c-32]][r]:0;
        for(int k=0;k<5;k++)if(bits&(1U<<(4-k))) {
            int a=x+6*i+k;if(a>=0&&a<MODEL_W)row[a]=color;
        }
    }
}
/* Fixed aircraft reference symbol, black outline with yellow interior. */
static void reference_row(uint16_t *row,int y) {
    int d=y-CY;
    if(d>=-2&&d<=2){paint(row,CX-71,CX-22,wire_color(INK));paint(row,CX+22,CX+71,wire_color(INK));}
    if(d>=-1&&d<=1){paint(row,CX-70,CX-23,wire_color(YELLOW));paint(row,CX+23,CX+70,wire_color(YELLOW));}
    if(d>=-2&&d<=12){paint(row,CX-24,CX-20,wire_color(INK));paint(row,CX+20,CX+24,wire_color(INK));}
    if(d>=0&&d<=10){paint(row,CX-23,CX-21,wire_color(YELLOW));paint(row,CX+21,CX+23,wire_color(YELLOW));}
    if(d>=-5&&d<=5)paint(row,CX-5,CX+5,wire_color(INK));
    if(d>=-3&&d<=3)paint(row,CX-3,CX+3,wire_color(YELLOW));
}
static void render_row(const Horizon *h,int y,uint16_t *row) {
    /* Solve the sky/ground boundary per row instead of per pixel. */
    int s=h->sr,base=h->cr*(y-CY)-s*CX+h->pitch_q,rev=0;
    if(s<0){base+=s*(MODEL_W-1);s=-s;rev=1;}
    if(s==0) {
        uint16_t c=wire_color(base<-Q12?SKY:base>Q12?GROUND:WHITE);
        for(int x=0;x<MODEL_W;x++)row[x]=c;
    } else {
        int a=clamp(ceildiv(-Q12-base,s),0,MODEL_W);
        int b=clamp(ceildiv(Q12+1-base,s),0,MODEL_W);
        paint_reverse(row,0,a-1,wire_color(SKY),rev);
        paint_reverse(row,a,b-1,wire_color(WHITE),rev);
        paint_reverse(row,b,MODEL_W-1,wire_color(GROUND),rev);
    }
    /* Reserve the top strip for the bank scale. Clip pitch ladder there. */
    if(y>=35) {
        for(unsigned i=0;i<h->nlabel;i++) {
            const Label *l=&h->labels[i];
            if(l->y>=35)glyph_row(row,l->x,l->y,l->s,y,wire_color(WHITE));
        }
    }
    for(unsigned i=y>=35?0:h->ladder_count;i<h->nline;i++)
        draw_line_row(row,&h->lines[i],y);
    reference_row(row,y);
}
static uint8_t attitude(int32_t r,int32_t p) {
    r=wrap_roll(r);p=clamp(p,-900,900);
    if(pose_valid&&r==old_roll&&p==old_pitch){pixels_written=0;return 1;}
    unsigned ni=pose_index^1U;Horizon *h=&poses[ni];
    make_pose(h,r,p);
    pixels_written=0;
    if(!pose_valid) {
        if(!begin_pixels(MODEL_X,MODEL_Y,MODEL_W,MODEL_H))return 0;
        for(int y=0;y<MODEL_H;y++) {
            render_row(h,y,row_words);
            if(!spi_write(row_buffer,MODEL_W*2U)){cs(0);return 0;}
        }
        cs(0);pixels_written=MODEL_W*MODEL_H;
    } else {
        for(int y=0;y<MODEL_H;y++) {
            render_row(h,y,row_words);
            render_row(&poses[pose_index],y,previous_row);
            rx_service();
            if(!memcmp(row_words,previous_row,sizeof(previous_row)))continue;
            int x=0;
            while(x<MODEL_W) {
                while(x<MODEL_W&&row_words[x]==previous_row[x])x++;
                if(x==MODEL_W)break;
                int first=x,last=x; x++;
                while(x<MODEL_W&&x-last<=DIRTY_GAP) {
                    if(row_words[x]!=previous_row[x])last=x;
                    x++;
                }
                if(!begin_pixels(MODEL_X+first,MODEL_Y+y,last-first+1,1))return 0;
                if(!spi_write((uint8_t *)&row_words[first],(uint16_t)((last-first+1)*2))) {cs(0);return 0;}
                cs(0);pixels_written+=(uint32_t)(last-first+1);
            }
        }
    }
    pose_valid=1;pose_index=(uint8_t)ni;old_roll=r;old_pitch=p;
    if(pixels_written)frames_written++;
    return 1;
}

/* Relative yaw, not a magnetic heading. Numeric readout replaces the
 * scrolling tape to save flash and reduce SPI traffic. */
static void heading_tape(int32_t yaw10) {
    yaw10%=3600;if(yaw10<0)yaw10+=3600;
    int yaw=(int)((yaw10+5)/10)%360;
    if(yaw==cached_yaw)return;
    char b[8]={(char)('0'+yaw/100),(char)('0'+yaw/10%10),
               (char)('0'+yaw%10),' ','D','E','G',0};
    text(280,275,b,2,TERM,BG);
    cached_yaw=yaw;
}


static void project_car(int32_t r10,int32_t p10,int32_t y10) {
    int r=(r10/10)%360,p=(p10/10)%360,y=(y10/10)%360;
    int32_t cr=cosq(r),sr=sinq(r),cp=cosq(p),sp=sinq(p);
    int32_t cy=cosq(y),sy=sinq(y);
    /* View from above and toward the front, with the nose to the right. */
    int32_t cv=cosq(24),sv=sinq(24),ce=cosq(22),se=sinq(22);
    int max_extent_y=1,max_extent_x=1;
    for(unsigned i=0;i<VERTS;i++) {
        int32_t x0=car_vertices[i][0],y0=car_vertices[i][1],z0=car_vertices[i][2];
        int32_t a=qmul(y0,cr)-qmul(z0,sr), b=qmul(y0,sr)+qmul(z0,cr);
        int32_t c=qmul(x0,cp)+qmul(b,sp), d=-qmul(x0,sp)+qmul(b,cp);
        int32_t e=qmul(c,cy)-qmul(a,sy), f=qmul(c,sy)+qmul(a,cy);
        int32_t h=qmul(e,cv)-qmul(f,sv), dep=qmul(e,sv)+qmul(f,cv);
        int32_t v=qmul(d,ce)-qmul(dep,se);
        int32_t z=qmul(d,se)+qmul(dep,ce);
        projected[i]=(Point){(int16_t)h,(int16_t)(-v),(int16_t)(16384+z*Q)};
        int ax=h<0?-h:h, ay=v<0?-v:v;
        if(ax>max_extent_x)max_extent_x=ax;
        if(ay>max_extent_y)max_extent_y=ay;
    }
    /* Fit extreme rotations in the shorter viewport; no full framebuffer. */
    int scale=106;
    int sx=(CAR_W/2-12)*100/max_extent_x;
    int syfit=(CAR_H/2-22)*100/max_extent_y;
    if(sx<scale)scale=sx;
    if(syfit<scale)scale=syfit;
    for(unsigned i=0;i<VERTS;i++) {
        projected[i].x=(int16_t)(CAR_W/2+projected[i].x*scale/100);
        projected[i].y=(int16_t)(CAR_H/2+projected[i].y*scale/100);
    }
    for(int i=0;i<2;i++) {
        int base=i?22:0, x=0,yy=0;
        for(int j=0;j<6;j++){x+=projected[base+j].x;yy+=projected[base+j].y;}
        badge_x[i]=clamp(x/6-BADGE_W/2,0,CAR_W-BADGE_W);
        badge_y[i]=clamp(yy/6-BADGE_H-4,0,CAR_H-BADGE_H);
    }
    if(badge_x[0]<badge_x[1]+BADGE_W && badge_x[1]<badge_x[0]+BADGE_W &&
       badge_y[0]<badge_y[1]+BADGE_H && badge_y[1]<badge_y[0]+BADGE_H) {
        badge_y[1]=clamp(badge_y[1]+BADGE_H+3,0,CAR_H-BADGE_H);
    }
    for(unsigned i=0;i<FACES;i++) {
        int lo=CAR_H-1,hi=0;
        for(int j=0;j<3;j++) {
            int yy=projected[faces[i][j]].y;
            if(yy<lo)lo=yy;
            if(yy>hi)hi=yy;
        }
        face_lo[i]=(uint8_t)lo;face_hi[i]=(uint8_t)hi;
    }
}

/* A triangle contributes at most one span to a scanline. */
static void intersection(int32_t x,int32_t z,int32_t *lo,int32_t *hi,
                         int32_t *zl,int32_t *zh) {
    if(x<*lo){*lo=x;*zl=z;} else if(x==*lo && z>*zl)*zl=z;
    if(x>*hi){*hi=x;*zh=z;} else if(x==*hi && z>*zh)*zh=z;
}
static void draw_face(unsigned fi,int yy,uint16_t color) {
    int32_t lo=0x7FFFFFFF,hi=-0x7FFFFFFF,zl=0,zh=0;
    for(int j=0;j<3;j++) {
        Point a=projected[faces[fi][j]],b=projected[faces[fi][(j+1)%3]];
        if(a.y>b.y){Point t=a;a=b;b=t;}
        if(yy<a.y || yy>b.y)continue;
        if(a.y==b.y) {
            intersection(a.x*Q,a.z,&lo,&hi,&zl,&zh);
            intersection(b.x*Q,b.z,&lo,&hi,&zl,&zh);
        } else if(yy==b.y) {
            intersection(b.x*Q,b.z,&lo,&hi,&zl,&zh);
        } else {
            int32_t off=yy-a.y;
            intersection(a.x*Q+((int32_t)(b.x-a.x)*Q/(b.y-a.y))*off,
                         a.z+(((int32_t)b.z-a.z)/(b.y-a.y))*off,&lo,&hi,&zl,&zh);
        }
    }
    if(lo>hi)return;
    int x0=clamp((lo+Q-1)/Q,0,CAR_W-1);
    int x1=clamp(hi/Q,0,CAR_W-1);
    if(x0>x1)return;
    int32_t dz=hi>lo?(zh-zl)*Q/(hi-lo):0;
    int32_t z=hi>lo?zl+(x0*Q-lo)*dz/Q:(zl>zh?zl:zh);
    if(x0<min_x)min_x=x0;
    if(x1>max_x)max_x=x1;
    uint16_t packed=wire_color(color);
    for(int x=x0;x<=x1;x++,z+=dz) {
        if(z>=depth_row[x]) {
            depth_row[x]=(uint16_t)z;
            row_words[x]=packed;
        }
    }
}

/* Light wheel hubs, visible only if not occluded by the body. */
static void wheel_hubs(int yy) {
    for(unsigned i=64;i<70;i++) {
        Point a=projected[i];
        int dy=yy-a.y;
        if(dy<-2||dy>2)continue;
        int radius=dy==0?3:dy==2||dy==-2?1:2;
        for(int x=clamp(a.x-radius,0,CAR_W-1);x<=clamp(a.x+radius,0,CAR_W-1);x++) {
            /* Only put hub pixels on an already-rendered, visible wheel surface. */
            if(depth_row[x] && a.z+2*Q>=depth_row[x] && a.z-5*Q<=depth_row[x]) {
                pixel(x,HUB);
                if(x<min_x)min_x=x;
                if(x>max_x)max_x=x;
            }
        }
    }
}
static void marker(int i,int yy) {
    int x0=badge_x[i],y0=badge_y[i],r=yy-y0;
    if(r<0||r>=BADGE_H)return;
    uint16_t bg=i?ORIENT_BG:ORIENT_INK,fg=i?ORIENT_INK:ORIENT_BG;
    uint8_t bits=(r>=2&&r<16)?font[font_map[(i?'R':'F')-32]][(r-2)/2]:0;
    for(int k=0;k<BADGE_W;k++) {
        int glyph=k>=2 && k<12 && (bits&(1U<<(4-(k-2)/2)));
        pixel(x0+k,glyph?fg:(i&&(k==0||k==BADGE_W-1||r==0||r==BADGE_H-1)?ORIENT_INK:bg));
    }
    if(x0<min_x)min_x=x0;
    if(x0+BADGE_W-1>max_x)max_x=x0+BADGE_W-1;
}
static void model_background(void) {
    rect(CAR_X,CAR_Y,CAR_W,CAR_H,ORIENT_BG);
    for(int yy=0;yy<CAR_H;yy++){old_left[yy]=255;old_right[yy]=0;}
    old_valid=0;
}
static uint8_t model(int32_t r,int32_t p,int32_t y) {
    static const uint16_t palette[]={SOLAR_TOP,BODY_SIDE,BODY_DARK,BODY_NOSE,
        BODY_DARK,TIRE,RIM,SOLAR_ALT,CANOPY_DARK,CANOPY_LIGHT,SOLAR_SEAM};
    if(old_valid && r/10==old_r && p/10==old_p && y/10==old_y){pixels_written=0;return 1;}
    project_car(r,p,y);
    int first=CAR_H,last=-1;
    for(unsigned i=0;i<VERTS;i++) {
        if(projected[i].y<first)first=projected[i].y;
        if(projected[i].y>last)last=projected[i].y;
    }
    first=clamp(first-3,0,CAR_H-1);last=clamp(last+3,0,CAR_H-1);
    for(int i=0;i<2;i++){if(badge_y[i]<first)first=badge_y[i];if(badge_y[i]+BADGE_H-1>last)last=badge_y[i]+BADGE_H-1;}
    uint32_t sent=0;
    /* Select the candidate faces once per band rather than scanning the
     * entire mesh on every row. Preserve original face draw order.
     * One byte of temporary stack per face, no new framebuffer. */
    _Static_assert(FACES<=256,"face indices must fit in uint8_t");
    uint8_t candidates[FACES];
    unsigned candidate_count=0;
    for(int yy=0;yy<CAR_H;yy++) {
        rx_service();
        if(yy%FACE_BAND_H==0) {
            candidate_count=0;
            int end=yy+FACE_BAND_H-1;
            if(end>=first && yy<=last) {
                for(unsigned i=0;i<FACES;i++)
                    if(face_lo[i]<=end && face_hi[i]>=yy)
                        candidates[candidate_count++]=(uint8_t)i;
            }
        }
        min_x=CAR_W;max_x=-1;
        if(yy>=first && yy<=last) {
            row_fill(CAR_W,ORIENT_BG);
            memset(depth_row,0,sizeof depth_row);
            for(unsigned k=0;k<candidate_count;k++) {
                unsigned i=candidates[k];
                if(yy>=face_lo[i] && yy<=face_hi[i])draw_face(i,yy,palette[faces[i][3]]);
            }
            wheel_hubs(yy);
            marker(1,yy);marker(0,yy);
        } else if(old_left[yy]!=255) {
            row_fill(CAR_W,ORIENT_BG);
        }
        /* Dirty span = union of current and prior scanline silhouettes. */
        int x0=min_x,x1=max_x;
        if(old_left[yy]!=255) {
            int left=old_left[yy]*2,right=old_right[yy]*2+1;
            if(left<x0)x0=left;
            if(right>x1)x1=right;
        }
        if(x0<=x1) {
            int w=x1-x0+1;
            if(!begin_pixels(CAR_X+x0,CAR_Y+yy,w,1))return 0;
            if(!spi_write(row_buffer+2*x0,(uint16_t)(2*w))){cs(0);return 0;}
            cs(0);sent+=(uint32_t)w;
        }
        if(min_x<=max_x){old_left[yy]=(uint8_t)(min_x/2);old_right[yy]=(uint8_t)(max_x/2);}
        else {old_left[yy]=255;old_right[yy]=0;}
    }
    pixels_written=sent;old_valid=1;
    old_r=r/10;old_p=p/10;old_y=y/10;
    frames_written++;
    return 1;
}


static int arrow_length(int32_t component,int max_length) {
    int sign=component<0?-1:1;
    if(component<0)component=-component;
    if(component<72)return 0; /* about one degree */
    if(component>2048)component=2048;
    return sign*(8+(int)((max_length-8)*component/2048));
}
static uint8_t draw_arrow(int x,int y,int w,int h,int horizontal,int length) {
    int cx=w/2,cy=h/2,dir=length<0?-1:1;
    int magnitude=length<0?-length:length;
    if(!begin_pixels(x,y,w,h))return 0;
    for(int yy=0;yy<h;yy++) {
        row_fill(w,ORIENT_BG);
        for(int xx=0;xx<w;xx++) {
            int dx=xx-cx,dy=yy-cy;
            int u=(horizontal?dx:dy)*dir;
            int v=horizontal?dy:dx;
            if(v<0)v=-v;
            if((dx==0 && dy>=-3 && dy<=3)||(dy==0 && dx>=-3 && dx<=3))
                pixel(xx,ORIENT_LINE);
            if(magnitude==0) {
                if(dx*dx+dy*dy<=4)pixel(xx,ORIENT_INK);
            } else if(u>=0 && u<=magnitude) {
                int half=u<magnitude-6?1:(magnitude-u)*5/6;
                if(v<=half)pixel(xx,TILT_COLOR);
            }
        }
        if(!spi_write(row_buffer,(uint16_t)(w*2))){cs(0);return 0;}
    }
    cs(0);return 1;
}
static uint8_t update_tilt(int32_t r10,int32_t p10) {
    int32_t r=(r10/10)%360,p=(p10/10)%360;
    /* Rz*Ry*Rx: +pitch lowers the front, +roll lowers the right.
     * Use gravity's projection in the car's horizontal plane so arrows
     * stay meaningful for large angles and yaw does not affect them. */
    int ar=arrow_length(qmul(sinq(r),cosq(p)),40);
    int ap=arrow_length(-sinq(p),15); /* screen up = front */
    if(ar!=cached_roll_arrow) {
        if(!draw_arrow(193,267,88,28,1,ar))return 0;
        cached_roll_arrow=ar;
    }
    if(ap!=cached_pitch_arrow) {
        if(!draw_arrow(376,260,30,36,0,ap))return 0;
        cached_pitch_arrow=ap;
    }
    return 1;
}


/* GILBERT 1113: the main ECU is the sole sender on this screen's RS485 line.
 * USART2, 115200 baud, 8 data bits, no parity, 1 stop bit.
 * A5 5A ID LEN payload CRC8; CRC covers ID, LEN, payload (poly 0x07, init 0).
 * Multi-byte numbers are little-endian. Unknown valid frames are ignored.
 * One-byte interrupt RX feeds a 255-byte usable ring; parsing stays in main.
 */
#define LINK_TIMEOUT_MS 3000U
#define DATA_TIMEOUT_MS 3000U
#define IMU_TIMEOUT_MS 1000U
#define RX_PACKET_GAP_MS 100U
#define RX_MAX_PAYLOAD 64U
#define RX_STORED_PAYLOAD 49U
#define VALUE_UNKNOWN INT32_MIN
#define UNSIGNED_UNKNOWN UINT32_MAX

/* Signed sideways mounting angle in tenths of a degree.
 * +900: raw roll +90 deg at level; -900: raw roll -90 deg at level.
 * 0: original flat PCB mounting. Adjust via Live Expressions for testing. */
#ifndef SCREEN_IMU_MOUNT_ROLL_DEG10
#define SCREEN_IMU_MOUNT_ROLL_DEG10 900
#endif
#if SCREEN_IMU_MOUNT_ROLL_DEG10 != 900 && SCREEN_IMU_MOUNT_ROLL_DEG10 != -900 && SCREEN_IMU_MOUNT_ROLL_DEG10 != 0
#error "SCREEN_IMU_MOUNT_ROLL_DEG10 must be 900, -900 or 0"
#endif

enum {
    MSG_LEFT = 0x01, MSG_RIGHT = 0x02, MSG_PAGE = 0x03,
    MSG_TEMP = 0x10, MSG_ATTITUDE = 0x11,
    MSG_BATTERY_VOLTAGE = 0x13, MSG_SOLAR = 0x14, MSG_PI_RESULT = 0x15, MSG_MUSIC_INFO = 0x16, MSG_MUSIC_PROGRESS = 0x17, MSG_MUSIC_QUEUE = 0x18,
    MSG_ECU_ALIVE = 0x20, MSG_WHEEL_ALIVE = 0x21, MSG_PI_ALIVE = 0x22,
    MSG_MPPT_ALIVE = 0x23, MSG_SPEED_ALIVE = 0x24, MSG_NAV_MODE = 0x25
};

volatile uint32_t screen_page = 1U, demo_mode = 0U;
/* Debug-only battery voltage override (centivolts), ignored in LIVE. */
volatile uint32_t demo_battery_voltage_cv = 7640U;
volatile uint32_t ecu_pcb_ok, wheel_pcb_ok, pi3_ok, mppt_ok, speed_data_ok;
volatile uint32_t rx_packets, rx_bad_packets, rx_unknown_packets;
volatile uint32_t rx_crc_errors, rx_overruns, uart_errors, rx_last_id;
volatile uint32_t battery_sample_count;
volatile int32_t temperature_c10 = VALUE_UNKNOWN;
volatile int32_t imu_mount_roll_deg10 = SCREEN_IMU_MOUNT_ROLL_DEG10;
volatile int32_t imu_raw_roll_deg10 = VALUE_UNKNOWN;
volatile int32_t roll_deg10 = VALUE_UNKNOWN, pitch_deg10 = VALUE_UNKNOWN;
volatile int32_t yaw_deg10 = VALUE_UNKNOWN;
volatile int32_t gyro_x_dps10 = VALUE_UNKNOWN, gyro_y_dps10 = VALUE_UNKNOWN;
volatile int32_t gyro_z_dps10 = VALUE_UNKNOWN;
volatile uint32_t battery_voltage_cv = UNSIGNED_UNKNOWN;
volatile uint32_t solar_watts = UNSIGNED_UNKNOWN;
volatile uint32_t solar_voltage_cv = UNSIGNED_UNKNOWN;
volatile uint32_t solar_current_ca = UNSIGNED_UNKNOWN;
volatile uint32_t pi_speed_mph10 = 65535U, pi_budget_watts = 65535U;

typedef struct { uint32_t tick; uint8_t seen; } Fresh;
static Fresh hb[5], temp_fresh, gyro_fresh, voltage_fresh, solar_fresh, pi_calc_fresh;
static Fresh nav_fresh,music_fresh,queue_fresh;
volatile uint32_t screen_music_mode,music_rx_packets,music_status;
static uint8_t nav_value,music_state;
static uint32_t music_revision;
static char music_filename[45],music_previous[24],music_next[24];
static uint16_t music_elapsed,music_duration;
static uint16_t toggle_seq[2];
static uint8_t toggle_seen[2];
static volatile uint8_t rx_ring[256], rx_head, rx_tail, rx_fault;
static uint8_t rx_byte, rx_started;
static uint8_t rx_state, packet_id, packet_len, packet_used, packet_crc;
static uint8_t packet_data[RX_STORED_PAYLOAD];
static uint32_t parser_tick;

static void mark(Fresh *f, uint32_t now) { f->tick = now; f->seen = 1U; }
static uint8_t fresh(const Fresh *f, uint32_t now, uint32_t timeout_ms) {
    return (uint8_t)(f->seen && (uint32_t)(now - f->tick) < timeout_ms);
}
static uint8_t crc8_update(uint8_t crc, uint8_t byte) {
    crc ^= byte;
    for (unsigned bit = 0; bit < 8U; ++bit)
        crc = (uint8_t)((crc & 0x80U) ? ((uint32_t)crc << 1U) ^ 0x07U : (uint32_t)crc << 1U);
    return crc;
}
static uint16_t get_u16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}
static int32_t get_i16(const uint8_t *p) {
    uint16_t v = get_u16(p);
    return v < 32768U ? (int32_t)v : (int32_t)v - 65536;
}
static uint16_t music_tag(const char *p) {
    uint16_t crc=0xFFFFU;
    for(unsigned i=0;i<44U;i++) {
        crc^=(uint16_t)(uint8_t)p[i]<<8;
        for(unsigned j=0;j<8U;j++)
            crc=(uint16_t)((crc&0x8000U)?((uint32_t)crc<<1)^0x1021U:(uint32_t)crc<<1);
    }
    return crc;
}
static int expected_len(uint8_t id) {
    switch (id) {
    case MSG_LEFT: case MSG_RIGHT: case MSG_TEMP: case MSG_BATTERY_VOLTAGE: return 2;
    case MSG_PAGE: case MSG_NAV_MODE: return 1;
    case MSG_MUSIC_INFO: case MSG_MUSIC_PROGRESS: case MSG_MUSIC_QUEUE: return 49;
    case MSG_ATTITUDE: return 12;
    case MSG_SOLAR: return 6;
    case MSG_PI_RESULT: return 4;
    case MSG_ECU_ALIVE: case MSG_WHEEL_ALIVE: case MSG_PI_ALIVE:
    case MSG_MPPT_ALIVE: case MSG_SPEED_ALIVE: return 0;
    default: return -1;
    }
}
static void accept_packet(uint32_t now) {
    int length = expected_len(packet_id);
    if (length < 0) { ++rx_unknown_packets; return; }
    if ((unsigned)length != packet_len) { ++rx_bad_packets; return; }
    uint16_t u = packet_len >= 2U ? get_u16(packet_data) : 0U;
    int32_t s = packet_len >= 2U ? get_i16(packet_data) : 0;
    switch (packet_id) {
    case MSG_LEFT: case MSG_RIGHT: {
        unsigned k = packet_id == MSG_RIGHT ? 1U : 0U;
        if (!toggle_seen[k] || toggle_seq[k] != u) {
            uint32_t page = screen_page;
            if (page < 1U || page > 3U) page = 1U;
            screen_page = k ? (page == 3U ? 1U : page + 1U)
                            : (page == 1U ? 3U : page - 1U);
            toggle_seq[k] = u;
            toggle_seen[k] = 1U;
        }
        break;
    }
    case MSG_PAGE:
        if (packet_data[0] < 1U || packet_data[0] > 3U) goto invalid;
        screen_page = packet_data[0];
        break;
    case MSG_NAV_MODE:
        if(packet_data[0]>1U) goto invalid;
        nav_value=packet_data[0];mark(&nav_fresh,now);break;
    case MSG_MUSIC_INFO: case MSG_MUSIC_PROGRESS: {
        uint8_t progress=(packet_id==MSG_MUSIC_PROGRESS);
        uint8_t state=packet_data[0];
        if(state>3U && !(progress&&state==5U)) goto invalid;
        uint8_t changed=music_state!=state;
        music_status=music_state=state;
        /* Legacy packets supply just title (24 bytes). New packets contain
         * a 44-byte filename and two binary uint16 times. Never render bytes
         * of timing data as text. */
        uint16_t elapsed=65535U,duration=65535U;
        if(progress&&(state==1U||state==5U)) {
            elapsed=get_u16(packet_data+45U);duration=get_u16(packet_data+47U);
            if(!duration||duration==65535U||elapsed>duration)
                elapsed=duration=65535U;
        }
        music_elapsed=elapsed;music_duration=duration;
        unsigned count=progress?44U:24U;
        for(unsigned i=0;i<44U;i++) {
            uint8_t v=i<count?packet_data[i+1U]:' ';
            char c=(v>=32U&&v<=126U)?(char)v:' ';
            if(music_filename[i]!=c) {music_filename[i]=c;changed=1U;queue_fresh.seen=0U;}
        }
        music_filename[44]=0;
        if(!progress) queue_fresh.seen=0U;
        if(changed) music_revision++;
        music_rx_packets++;mark(&music_fresh,now);break;
    }
    case MSG_MUSIC_QUEUE: {
        if(packet_data[48]!=0U || !fresh(&music_fresh,now,1500U) ||
           get_u16(packet_data)!=music_tag(music_filename)) goto invalid;
        uint8_t changed=!queue_fresh.seen;
        for(unsigned i=0;i<23U;i++) {
            uint8_t v=packet_data[2U+i],w=packet_data[25U+i];
            char a=(v>=32U&&v<=126U)?(char)v:' ';
            char b=(w>=32U&&w<=126U)?(char)w:' ';
            if(music_previous[i]!=a||music_next[i]!=b) changed=1U;
            music_previous[i]=a;music_next[i]=b;
        }
        music_previous[23]=music_next[23]=0;
        if(changed) music_revision++;
        mark(&queue_fresh,now);break;
    }
    case MSG_TEMP:
        if (s < -550 || s > 1500) goto invalid;
        temperature_c10 = s;
        mark(&temp_fresh, now);
        break;
    case MSG_ATTITUDE: {
        int32_t p = get_i16(packet_data + 2), y = get_i16(packet_data + 4);
        if (s < -1800 || s > 1800 || p < -900 || p > 900 || y < -3600 || y > 3600) goto invalid;
        int32_t mount=imu_mount_roll_deg10;
        if(mount!=900 && mount!=-900 && mount!=0)
            mount=SCREEN_IMU_MOUNT_ROLL_DEG10;
        imu_raw_roll_deg10=s;
        /* The sensor and car share their forward X axis. ZYX attitude
         * therefore needs only a right-applied X rotation, i.e. roll
         * subtraction, not a swap of the pitch and yaw Euler angles. */
        int32_t r=s-mount;
        if(r>1800)r-=3600;
        else if(r<-1800)r+=3600;
        roll_deg10=r; pitch_deg10=p; yaw_deg10=y;
        gyro_x_dps10=get_i16(packet_data+6);
        int32_t gy=get_i16(packet_data+8),gz=get_i16(packet_data+10);
        /* Rotate angular velocity from sensor axes to vehicle axes. */
        gyro_y_dps10=mount==900?-gz:mount==-900?gz:gy;
        gyro_z_dps10=mount==900?gy:mount==-900?-gy:gz;
        mark(&gyro_fresh, now);
        break;
    }
    case MSG_BATTERY_VOLTAGE:
        /* This is MPPT BATTERY terminal voltage, never PV input voltage. */
        if (u == 0U || u > 10000U) goto invalid;
        battery_voltage_cv = u;
        ++battery_sample_count;
        mark(&voltage_fresh, now);
        break;
    case MSG_SOLAR:
        solar_watts = u;
        solar_voltage_cv = get_u16(packet_data + 2);
        solar_current_ca = get_u16(packet_data + 4);
        mark(&solar_fresh, now);
        break;
    case MSG_PI_RESULT:
        if (u > 2000U && u != 65535U) goto invalid;
        pi_speed_mph10 = u;
        pi_budget_watts = get_u16(packet_data + 2);
        mark(&pi_calc_fresh, now);
        break;
    case MSG_ECU_ALIVE:
        /* An ECU that reconnects may restart its event counter at zero. */
        if (!fresh(&hb[0], now, LINK_TIMEOUT_MS)) toggle_seen[0] = toggle_seen[1] = 0U;
        mark(&hb[0], now);
        break;
    case MSG_WHEEL_ALIVE: case MSG_PI_ALIVE:
    case MSG_MPPT_ALIVE: case MSG_SPEED_ALIVE:
        mark(&hb[packet_id - MSG_ECU_ALIVE], now);
        break;
    default: goto invalid;
    }
    rx_last_id = packet_id;
    ++rx_packets;
    return;
invalid:
    ++rx_bad_packets;
}
static void parse_byte(uint8_t b, uint32_t now) {
    if (rx_state && (uint32_t)(now - parser_tick) > RX_PACKET_GAP_MS) {
        rx_state = 0U;
        ++rx_bad_packets;
    }
    parser_tick = now;
    switch (rx_state) {
    case 0: if (b == 0xA5U) rx_state = 1U; break;
    case 1: rx_state = b == 0x5AU ? 2U : (b == 0xA5U ? 1U : 0U); break;
    case 2:
        packet_id = b; packet_crc = crc8_update(0U, b); rx_state = 3U;
        break;
    case 3:
        packet_len = b; packet_used = 0U;
        if (b > RX_MAX_PAYLOAD) {
            ++rx_bad_packets;
            rx_state = b == 0xA5U ? 1U : 0U;
        } else {
            packet_crc = crc8_update(packet_crc, b);
            rx_state = b ? 4U : 5U;
        }
        break;
    case 4:
        if (packet_used < RX_STORED_PAYLOAD) packet_data[packet_used] = b;
        packet_crc = crc8_update(packet_crc, b);
        if (++packet_used == packet_len) rx_state = 5U;
        break;
    case 5:
        rx_state = 0U;
        if (b == packet_crc) accept_packet(now);
        else {
            ++rx_crc_errors; ++rx_bad_packets;
            if (b == 0xA5U) rx_state = 1U;
        }
        break;
    default: rx_state = 0U; break;
    }
}

/* These callbacks only move bytes and request recovery. No rendering here. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h) {
    if (h != &huart2 || !rx_started || rx_fault) return;
    ++uart_rx_bytes;
    uint8_t next = (uint8_t)(rx_head + 1U);
    if (next == rx_tail) {
        ++rx_overruns;
        rx_fault = 1U;
        return;
    }
    rx_ring[rx_head] = rx_byte;
    rx_head = next;
    if (HAL_UART_Receive_IT(&huart2, &rx_byte, 1U) != HAL_OK) {
        ++uart_errors;
        rx_fault = 1U;
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h) {
    if (h != &huart2) return;
    uart_last_error=h->ErrorCode;
    ++uart_errors;
    rx_fault = 1U;
}
static uint8_t rx_recover(void) {
    /* Non-DMA receiver: HAL abort clears RX error flags and restores READY.
     * Keep the reset atomic against the producer. Do not disable SysTick for
     * a blocking wait; these HAL receive calls only configure interrupts. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef result = HAL_UART_AbortReceive(&huart2);
    rx_head = rx_tail = 0U;
    rx_state = 0U;
    rx_fault = 0U;
    if (result == HAL_OK) result = HAL_UART_Receive_IT(&huart2, &rx_byte, 1U);
    if (result != HAL_OK) { rx_fault = 1U; ++uart_errors; }
    if (!mask) __enable_irq();
    return (uint8_t)(result == HAL_OK);
}
static uint8_t rx_start(void) {
    rx_started = 1U;
    return rx_recover();
}
static void rx_service(void) {
    if (!rx_started) return;
    if (rx_fault) { (void)rx_recover(); return; }
    unsigned budget = 256U;
    while (budget-- && rx_tail != rx_head) {
        if (rx_fault) break;
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint8_t)(rx_tail + 1U);
        parse_byte(b, HAL_GetTick());
    }
    if (rx_state && (uint32_t)(HAL_GetTick() - parser_tick) > RX_PACKET_GAP_MS) {
        rx_state = 0U;
        ++rx_bad_packets;
    }
}
static void service_delay(uint32_t ms) {
    uint32_t start = HAL_GetTick();
    do {
        rx_service();
        if ((uint32_t)(HAL_GetTick() - start) >= ms) break;
        HAL_Delay(1U);
    } while (1);
}

/*
 * Provisional voltage-only SOC indicator.  This is NOT a calibrated
 * Chi Colossus battery model and is NOT battery protection logic.
 *
 * Input: MPPT BATTERY terminal voltage in centivolts, not PV input voltage.
 * Output: estimated SOC in tenths of a percent, saturated to 0..1000.
 *
 * The editable per-cell OCV table below is ST's generic STC3117 default,
 * Table 14, page 27, DocID025792 Rev 4 (January 2025):
 * https://www.st.com/resource/en/datasheet/stc3117.pdf
 * It is a generic gas-gauge starting point, NOT measured Colossus data.
 * Applying an OCV curve to a loaded/charging battery can be very inaccurate.
 * Acceleration voltage sag lowers this estimate; charging can raise it.
 * Display the raw battery voltage and label the percentage "SOC EST (V)".
 *
 * Chi's Standard 72 Colossus is specified as 72 V nominal, 84 V charged,
 * 60 Ah / 4320 Wh. The published cutoff is 58 V. With this generic curve,
 * the display reaches 0% at 66 V; that display value is NOT a cutoff.
 * Capacity in Ah does not determine the OCV-to-SOC curve.
 */
#include <stdint.h>

#ifndef BATTERY_SERIES_CELLS
#define BATTERY_SERIES_CELLS 20u
#endif

#if BATTERY_SERIES_CELLS < 1 || BATTERY_SERIES_CELLS > 100
#error "BATTERY_SERIES_CELLS must be between 1 and 100"
#endif

typedef struct {
    uint16_t cell_mv;
    uint16_t soc10;
} BatterySocPoint;

/* Editable: replace with a characterized curve for the actual battery.
 * Keep cell_mv strictly increasing, and soc10 nondecreasing within 0..1000.
 */
static const BatterySocPoint battery_soc_points[] = {
    {3300u,    0u}, {3541u,   30u}, {3618u,   60u}, {3658u,  100u},
    {3695u,  150u}, {3721u,  200u}, {3747u,  250u}, {3761u,  300u},
    {3778u,  400u}, {3802u,  500u}, {3863u,  600u}, {3899u,  650u},
    {3929u,  700u}, {3991u,  800u}, {4076u,  900u}, {4176u, 1000u}
};

static uint16_t battery_soc_voltage10(uint16_t battery_cv)
{
    const uint32_t pack_mv = (uint32_t)battery_cv * 10u;
    const unsigned count = sizeof battery_soc_points / sizeof battery_soc_points[0];
    uint32_t low_mv = (uint32_t)battery_soc_points[0].cell_mv * BATTERY_SERIES_CELLS;
    unsigned i;

    if (pack_mv <= low_mv) return 0u;
    for (i = 1u; i < count; ++i) {
        const uint32_t high_mv = (uint32_t)battery_soc_points[i].cell_mv * BATTERY_SERIES_CELLS;
        if (pack_mv < high_mv) {
            const uint32_t interval = high_mv - low_mv;
            const uint32_t rise = (uint32_t)battery_soc_points[i].soc10 - battery_soc_points[i - 1u].soc10;
            const uint32_t scaled = (pack_mv - low_mv) * rise;
            return (uint16_t)(battery_soc_points[i - 1u].soc10 +
                              (scaled + interval / 2u) / interval);
        }
        low_mv = high_mv;
    }
    return 1000u;
}

/* Deliberately coarse UI: nearest 5 percentage points, represented as SOCx10.
 * Input is BATTERY voltage in centivolts, just as above.
 * Examples: 0,50,100,...,950,1000 represent 0%, 5%, 10%, ..., 95%, 100%.
 */
static uint16_t battery_soc_coarse10(uint16_t battery_cv)
{
    const uint16_t soc10 = battery_soc_voltage10(battery_cv);
    return (uint16_t)(((soc10 + 25u) / 50u) * 50u);
}

/* Shared dashboard fields stay fixed when only the right-hand page changes. */
#define UNKNOWN INT32_MIN
#define BATTERY_NOMINAL_WH 4320U /* requested Colossus STANDARD: 72 V x 60 Ah */
typedef struct {
    int32_t temp,soc,voltage,solar,pv_voltage,pv_current,speed,budget,energy;
    int32_t roll,pitch,yaw;
    uint8_t angle_ok,ecu,wheel,pi,mppt,speed_data,mode,energy_reason;
    uint8_t music_mode,music_state;
    uint32_t music_revision;
    char filename[45],previous[24],next[24];
    uint8_t queue_ok;
    uint16_t elapsed,duration;
} DisplayData;
static int32_t shared_cache[7],energy_cache[4];
static uint32_t cached_fps,cached_mode,cached_links;
static uint8_t active_page;
static int view_valid;
static uint32_t render_mode;
static int cached_reason;
static uint32_t cached_music_revision;
static uint8_t cached_music_state;

/* Snapshot once per rendered frame. rx_service() may parse new packets
 * during SPI writes, but the in-progress frame keeps a consistent snapshot. */
static DisplayData snapshot(uint32_t now) {
    DisplayData d;
    memset(&d,0,sizeof d);
    d.temp=d.soc=d.voltage=d.solar=d.pv_voltage=d.pv_current=UNKNOWN;
    d.speed=d.budget=d.energy=UNKNOWN;
    d.ecu=(uint8_t)fresh(&hb[0],now,LINK_TIMEOUT_MS);
    d.wheel=(uint8_t)(d.ecu&&fresh(&hb[1],now,LINK_TIMEOUT_MS));
    d.pi=(uint8_t)(d.ecu&&fresh(&hb[2],now,LINK_TIMEOUT_MS));
    /* Accept an explicit MPPT heartbeat or both existing fresh MPPT fields.
     * A Pi speed recommendation is NOT an actual motor-controller heartbeat. */
    d.mppt=(uint8_t)(d.ecu&&(fresh(&hb[3],now,LINK_TIMEOUT_MS)||
                    (fresh(&voltage_fresh,now,DATA_TIMEOUT_MS)&&
                     fresh(&solar_fresh,now,DATA_TIMEOUT_MS))));
    d.speed_data=(uint8_t)(d.ecu&&fresh(&hb[4],now,LINK_TIMEOUT_MS));
    ecu_pcb_ok=d.ecu;wheel_pcb_ok=d.wheel;pi3_ok=d.pi;
    mppt_ok=d.mppt;speed_data_ok=d.speed_data;
    d.mode=(uint8_t)(demo_mode!=0);
    d.music_mode=(uint8_t)(!d.mode&&d.ecu&&d.wheel&&fresh(&nav_fresh,now,1100U)&&nav_value);
    screen_music_mode=d.music_mode;
    d.music_state=4U; /* disconnected or missing information */
    d.elapsed=d.duration=65535U;
    if(d.music_mode&&d.pi&&fresh(&music_fresh,now,1500U)) {
        d.music_state=music_state;d.music_revision=music_revision;
        memcpy(d.filename,music_filename,sizeof d.filename);
        d.elapsed=music_elapsed;d.duration=music_duration;
        if(fresh(&queue_fresh,now,1500U)) {
            d.queue_ok=1U;
            memcpy(d.previous,music_previous,sizeof d.previous);
            memcpy(d.next,music_next,sizeof d.next);
        }
    }
    if(d.mode) {
        int32_t phase=(int32_t)((now/25U)%360U);
        d.temp=275+qmul(15,sinq(phase));
        d.voltage=clamp((int)demo_battery_voltage_cv,6000,8400);
        d.soc=battery_soc_coarse10((uint16_t)d.voltage);
        d.solar=650+qmul(150,sinq(phase+30));
        d.pv_voltage=9600;
        d.pv_current=(d.solar*10000+d.pv_voltage/2)/d.pv_voltage;
        d.speed=245;d.budget=720;
        d.roll=qmul(230,sinq(phase));
        d.pitch=qmul(170,sinq(phase+70));
        d.yaw=qmul(500,sinq(phase+20));
        d.angle_ok=1;
        d.energy=(int32_t)(BATTERY_NOMINAL_WH*(uint32_t)d.soc/1000U);
        return d;
    }
    if(d.ecu && fresh(&temp_fresh,now,DATA_TIMEOUT_MS)) d.temp=temperature_c10;
    if(d.ecu && fresh(&gyro_fresh,now,IMU_TIMEOUT_MS)) {
        d.roll=roll_deg10;d.pitch=pitch_deg10;d.yaw=yaw_deg10;d.angle_ok=1;
    }
    if(d.ecu && fresh(&voltage_fresh,now,DATA_TIMEOUT_MS)) {
        d.voltage=(int32_t)battery_voltage_cv;
        d.soc=battery_soc_coarse10((uint16_t)d.voltage);
        d.energy=(int32_t)(BATTERY_NOMINAL_WH*(uint32_t)d.soc/1000U);
    }
    if(d.ecu && fresh(&solar_fresh,now,DATA_TIMEOUT_MS)) {
        d.solar=(int32_t)solar_watts;
        d.pv_voltage=(int32_t)solar_voltage_cv;
        d.pv_current=(int32_t)solar_current_ca;
    }
    /* A Pi heartbeat is distinct from a fresh Pi calculation. ECU must also
     * stop forwarding a result when its originating input data are stale. */
    if(!d.ecu || !d.pi) d.energy_reason=1;
    else if(d.voltage==UNKNOWN || d.solar==UNKNOWN) d.energy_reason=2;
    else if(!fresh(&pi_calc_fresh,now,DATA_TIMEOUT_MS) || pi_speed_mph10==65535U) d.energy_reason=3;
    else {
        d.speed=(int32_t)pi_speed_mph10;
        if(pi_budget_watts!=65535U) d.budget=(int32_t)pi_budget_watts;
    }
    return d;
}

static void fixed_number(char b[7],int32_t v) {
    if(v==UNKNOWN) {memcpy(b,"  --.-",7);return;}
    number10(b,v);
    for(int i=0;i<6;i++)if(b[i]=='+')b[i]=' ';
}
static void unsigned_number(char b[7],int32_t v) {
    memcpy(b,"      ",7);
    if(v==UNKNOWN) {b[4]='-';b[5]='-';return;}
    if(v<0)v=0;
    if(v>999999)v=999999;
    for(int i=5;i>=0;i--) {b[i]=(char)('0'+v%10);v/=10;if(!v)break;}
}
static void draw_links(const DisplayData *d) {
    uint32_t state=((uint32_t)d->ecu<<4)|((uint32_t)d->wheel<<3)|
                   ((uint32_t)d->pi<<2)|((uint32_t)d->mppt<<1)|d->speed_data;
    if(state==cached_links)return;
    /* Five compact columns fit between the V3.0 logo and the right edge. */
    static const int x[5]={205,260,315,370,425};
    static const char * const names[5]={"ECU PCB","WHEEL","PI 3","MPPT","SPEED"};
    uint8_t ok[5]={d->ecu,d->wheel,d->pi,d->mppt,d->speed_data};
    for(unsigned i=0;i<5;i++) {
        rect(x[i],8,10,10,ok[i]?LINK_GREEN:LINK_RED);
        text(x[i]+12,9,names[i],1,TERM,BG);
        text(x[i]+12,24,ok[i]?"ONLINE ":"NO DATA",1,ok[i]?TERM:LINK_RED,BG);
    }
    cached_links=state;
}

#if ENABLE_STARTUP_SPLASH
/* Wheel PCB startup artwork, reduced to 240x160 with four RGB565 colors.
 * LZSS compressed 2bpp indices: 2048-byte history, 60-byte decoded row.
 * History and row share the existing renderer union; no extra static RAM.
 * Output is 480x320. The original image is not pixel-identical after reduction.
 */
static const uint16_t splash_palette[4] = {0x196AU,0xFD49U,0xFFBAU,0x838CU};
static const uint8_t splash_logo[] = {
    0xFE,0x00,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,
    0xFF,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,
    0xF8,0x7F,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xA8,
    0x35,0xE6,0xC0,0x23,0xF8,0x00,0xA8,0x15,0x40,0x23,0xF8,0x3B,0xF8,0x00,0xF8,0xBF,
    0x3B,0xF8,0x00,0xF8,0x3B,0xF8,0x00,0xF8,0x3B,0xF8,0x00,0x78,0x03,0x5F,0x21,0xB3,
    0x3B,0xF8,0x00,0x78,0x05,0x70,0x3B,0xF8,0x3B,0xB0,0x50,0x07,0x18,0x36,0xD5,0x3B,
    0xF8,0x3B,0x78,0x5C,0x3B,0xF8,0x00,0xA8,0x0D,0x54,0x9F,0x3B,0x20,0xF7,0x20,0x0E,
    0x20,0x00,0xF8,0x00,0x00,0x01,0x55,0x3B,0x50,0xDC,0x01,0x57,0x32,0xF8,0x67,0x39,
    0x3B,0x58,0x0D,0x3B,0xF8,0x00,0x40,0xB6,0x55,0x34,0x18,0x3B,0x20,0x05,0xB3,0xF8,
    0x00,0x40,0xD5,0xA4,0x19,0xFD,0x3B,0x20,0x15,0x76,0x21,0x00,0xF8,0x2D,0x40,0x3B,
    0x20,0x49,0x20,0x00,0xF8,0xF7,0xB8,0x1B,0xA4,0x19,0x3B,0x20,0x55,0xAA,0xF9,0xE0,
    0x49,0xE1,0x18,0x3B,0x18,0xFF,0x39,0x29,0x00,0xF8,0x59,0x49,0x32,0x19,0x66,0xF9,
    0xE0,0x89,0x3B,0x18,0x66,0xF9,0xF7,0xE0,0x61,0x35,0x10,0x41,0x18,0x35,0x66,0xF9,
    0xE0,0x59,0x1E,0x11,0x3B,0x18,0xDF,0x66,0xF9,0xE0,0x89,0xB9,0x20,0x66,0xF9,0xE0,
    0x81,0xD5,0xBF,0x40,0x00,0xF8,0xFD,0xE0,0x59,0x3C,0x09,0xFB,0xE0,0xB9,0x66,0xF9,
    0xC1,0xC3,0x63,0x3A,0x00,0xF8,0xFB,0xE0,0x31,0x3B,0x38,0x15,0x66,0xF9,0x33,0x20,
    0x28,0x28,0x6C,0x38,0x78,0xFC,0xDF,0xDC,0x28,0x18,0x79,0x66,0xF9,0xE7,0x28,0x29,
    0x78,0xD7,0x35,0xF8,0xC8,0x2A,0x71,0xAC,0x38,0x03,0xFF,0xFF,0x72,0xF8,0x50,0x52,
    0xB4,0x30,0x0F,0xAE,0x55,0x00,0x00,0x3C,0xF8,0xF0,0x48,0x55,0x2D,0x29,0xD5,0x3B,
    0x08,0xD7,0x17,0xFA,0x41,0x53,0x9D,0x21,0x35,0x3A,0x08,0x55,0x49,0x30,0x00,0xF8,
    0xCB,0xCE,0x09,0xA7,0x18,0x03,0x37,0x00,0xFF,0xFF,0x78,0xF8,0x69,0x61,0xF1,0x06,
    0x13,0x0D,0x55,0x57,0x43,0x00,0xF3,0x00,0x78,0xF8,0xCF,0x49,0xF5,0x6A,0x10,0xD5,
    0x34,0x18,0x0D,0x77,0x41,0x00,0xF8,0xE8,0x00,0x48,0x02,0xBA,0x03,0xAC,0x28,0xD5,
    0xE8,0xFC,0xE2,0x69,0x6E,0x31,0x0D,0xB4,0xF8,0xBD,0xE2,0x69,0x15,0x23,0x31,0xB4,
    0xF8,0xD3,0x6A,0x31,0x38,0x35,0x69,0xF9,0xBD,0xE2,0x49,0x54,0xB7,0x00,0x3C,0x33,
    0xE1,0x82,0x00,0xC8,0x30,0x30,0x00,0xEF,0x2C,0x42,0x83,0xFB,0x6B,0x59,0x67,0x44,
    0xD5,0x9E,0xFD,0x07,0x8F,0x73,0xFC,0xFF,0xDA,0xB5,0x9B,0x56,0x00,0xF8,0x52,0x56,
    0x9B,0x56,0x00,0xF8,0x2E,0x88,0x68,0xF9,0xEF,0x61,0xA5,0xEC,0xFC,0x1D,0x6A,0x1E,
    0x51,0x15,0x3B,0xF8,0xA2,0x49,0x96,0x51,0x6E,0x35,0xB3,0xF8,0x69,0x48,0xFF,0x52,
    0x05,0x30,0xF8,0xA5,0x70,0x0F,0x0F,0x72,0x11,0x07,0x20,0x00,0xF8,0x1D,0x39,0xAA,
    0xAA,0x80,0xEA,0xC0,0xB0,0x28,0x00,0xA0,0x2A,0xA0,0x2E,0xF8,0x0A,0x6E,0xA0,0xAA,
    0xAA,0xC2,0xAA,0xAC,0x3B,0x00,0xAB,0x3B,0xF8,0xC3,0x3B,0x60,0xAB,0x00,0xB0,0x0A,
    0x80,0x3C,0x3B,0x00,0x3A,0xF8,0x01,0x56,0x6A,0x00,0x00,0x02,0xB0,0x0A,0x00,0x00,
    0xAC,0x2B,0xFF,0x3B,0xF8,0x00,0x28,0x3F,0x44,0x1E,0x03,0xC1,0x02,0x00,0x03,0xB0,
    0x3A,0x00,0x00,0x2A,0xAA,0xA0,0xA6,0xAB,0x35,0xF8,0x0A,0x3E,0x5F,0xFF,0x3B,0x20,
    0x3B,0x77,0x10,0x8C,0x3A,0xB0,0x36,0xF8,0x46,0x3E,0x55,0xC0,0x01,0x3B,0x28,0xED,
    0xEF,0x00,0x03,0xB4,0xF8,0x3B,0x48,0x40,0xF4,0x0F,0x2B,0x01,0x3B,0x10,0x04,0x00,
    0xEC,0x09,0x51,0xFA,0xAA,0xAA,0xAA,0xAF,0x99,0x67,0x92,0x3F,0xFD,0x77,0x18,0x3B,
    0x18,0xC0,0x2C,0x3B,0x68,0x16,0x3E,0x39,0x00,0x00,0x08,0xFC,0x7B,0xA0,0xFF,0xFF,
    0x00,0x41,0x3B,0x08,0x02,0xB0,0x0E,0xAF,0xA8,0x3B,0x00,0xAE,0x62,0xAC,0x3A,0x78,
    0xAA,0xAA,0xBC,0xBE,0xBB,0x77,0x10,0x03,0xF4,0xAA,0xA0,0x3B,0x00,0xAA,0x2B,0x39,
    0x3A,0x38,0x3C,0xC0,0x3B,0x08,0xCB,0xCF,0x2A,0xCC,0x3A,0x0E,0x35,0x18,0xBF,0xFE,
    0x06,0x10,0x7E,0xA9,0x97,0x3B,0x20,0x30,0x62,0x31,0x08,0xAB,0xE9,0x10,0x3F,0xEA,
    0x0A,0x00,0xEB,0x98,0xA3,0x3B,0x88,0x03,0x2F,0x08,0xAB,0x30,0x20,0x6E,0x09,0x34,
    0xA2,0x7F,0xDF,0x09,0x3A,0xC8,0x00,0x00,0x3C,0x00,0x44,0x41,0x28,0x48,0x3B,0x70,
    0x0F,0xF7,0x3A,0x08,0xA6,0x50,0x3C,0x00,0xF0,0x3B,0xF8,0x00,0x00,0x1E,0x19,0x2B,
    0x58,0xEE,0xFA,0x86,0x48,0x83,0x5B,0x48,0x38,0xFF,0x4B,0x0A,0x96,0x79,0xC5,0x00,
    0xDA,0xAF,0x3B,0xD0,0x3F,0x37,0x20,0xD1,0x89,0x0F,0xE5,0x99,0xCD,0x2D,0x7F,0xAB,
    0x18,0x0C,0xAA,0x2B,0x02,0x15,0x80,0xCD,0x25,0x74,0x38,0x17,0x99,0x3A,0xF3,0x22,
    0x8A,0x63,0x1D,0x3A,0xAF,0x31,0x00,0xB5,0x10,0x12,0x1C,0x3B,0x83,0xF6,0xBF,0x18,
    0x78,0x3B,0x10,0x03,0xFD,0x21,0x9A,0x00,0x75,0x90,0x17,0xCE,0xE6,0x0E,0x53,0x28,
    0x3C,0xD8,0x03,0xFF,0x1C,0x58,0x8F,0x5E,0x3C,0x00,0xBB,0xCA,0x99,0x6F,0x22,0xA8,
    0x07,0x5F,0x1C,0x62,0x07,0x72,0x3C,0x3A,0x40,0xD5,0x46,0x54,0x0F,0xAE,0x7F,0xEA,
    0x3C,0x60,0xE0,0x3A,0x40,0xA1,0x61,0x37,0xF7,0x57,0x24,0x28,0xD6,0x40,0x03,0x9A,
    0x19,0x3A,0x78,0x0D,0x55,0x38,0x40,0x00,0xD5,0x08,0x57,0x26,0x20,0xA5,0x3C,0x0E,
    0x80,0x6B,0x13,0x28,0xCB,0x60,0xD5,0x3B,0x00,0x15,0x80,0x57,0x28,0x28,0xBF,0x4F,
    0x14,0x32,0x31,0x08,0x96,0x13,0x3A,0x58,0x0D,0x55,0x28,0x01,0x35,0x37,0xFD,0x7B,
    0x65,0x10,0xB7,0x20,0xAA,0xCE,0x1A,0xBB,0x71,0xD5,0x55,0x2D,0xAF,0x00,0x0D,0x2C,
    0x69,0xA2,0x2A,0xBF,0x2D,0x08,0x0E,0xA8,0x3F,0xA8,0x1D,0x3A,0x68,0x76,0x10,0xCD,
    0x06,0xF0,0x68,0x1A,0x3B,0xBF,0xFF,0x4C,0xAA,0xAF,0x09,0x18,0xA6,0x6D,0xD5,0x55,
    0x17,0x12,0xD5,0xEF,0x1D,0x5A,0x76,0x3B,0x00,0x40,0x6C,0x6A,0x01,0x16,0x06,0x95,
    0x12,0xB2,0x7C,0xFB,0x95,0x63,0x6A,0x7A,0x15,0x76,0x18,0xBA,0x00,0xB4,0x88,0x91,
    0x2E,0x56,0x96,0xFE,0x03,0x76,0x20,0x08,0x00,0x78,0xA0,0xA5,0x17,0xFE,0x62,0xB2,
    0x28,0xE7,0x28,0x8E,0x15,0x78,0xA8,0x89,0xBE,0x8C,0x32,0x0D,0x55,0x55,0xB5,0xFB,
    0xD7,0xB3,0x58,0x5E,0x39,0x8B,0x07,0x7F,0x0E,0x71,0x0D,0x8B,0xAB,0xE8,0x69,0x01,
    0xFB,0x10,0x38,0x00,0x00,0x2C,0x0A,0xAA,0xAA,0x86,0x80,0xFE,0x07,0x89,0x07,0x04,
    0xF0,0x00,0x02,0x62,0x01,0xE1,0xA8,0x04,0xC0,0x00,0xEA,0xAC,0x9D,0x07,0x15,0x23,
    0xF0,0x74,0x16,0x55,0x5C,0x0A,0x3B,0x20,0xC0,0x3B,0x10,0x37,0xDC,0x1F,0xE0,0x50,
    0x03,0xFF,0xAF,0xFF,0x3B,0x08,0x16,0x07,0x14,0x00,0xF3,0x3B,0x88,0xEB,0x00,0x03,
    0xD5,0x6A,0x09,0x3B,0x10,0x07,0x00,0x3B,0x10,0x88,0x13,0x70,0x0F,0xF5,0x03,0xA0,
    0x00,0x3B,0x0F,0x13,0x3A,0x0E,0x3B,0x98,0x03,0x0B,0x13,0xC3,0x09,0x3B,0x50,0xD0,
    0x0F,0xF4,0xC0,0x34,0x3B,0x28,0xEB,0x14,0x10,0x3B,0x80,0x09,0x3F,0x3B,0x50,0x70,
    0x3C,0xDF,0xDC,0x10,0x3B,0x28,0x06,0x0F,0x3B,0x90,0x0D,0x21,0x83,0x33,0x3B,0xFF,
    0xFF,0xEC,0x3B,0x30,0x10,0x40,0x0C,0x0F,0x1C,0x3B,0x28,0x10,0x00,0x00,0xAF,0xFF,
    0xFE,0x2D,0x3B,0x78,0x35,0xAB,0x31,0x16,0x01,0xAC,0x2B,0x29,0x03,0x73,0x88,0xC0,
    0x01,0x07,0x35,0x08,0x3A,0xAA,0xAB,0x70,0x10,0x1F,0x9B,0x02,0x18,0x86,0x37,0x34,
    0x77,0x10,0x3B,0x20,0x0D,0xC1,0x00,0x28,0x03,0xC3,0xC0,0x3B,0x10,0xAA,0x3B,0x10,
    0xAF,0xFF,0x0E,0xFF,0x3B,0x78,0x90,0x26,0xEF,0x60,0x0F,0x01,0x00,0x03,0xF4,0xC0,
    0x40,0xB3,0x18,0x03,0xB2,0x0C,0xEF,0x88,0x27,0x45,0x3B,0x48,0xE0,0x01,0x71,0x00,
    0x03,0xC5,0x77,0x08,0x3B,0x08,0x34,0x08,0xE7,0x3B,0x88,0x9F,0x45,0xDF,0x59,0x40,
    0x0D,0xDF,0x29,0x3B,0xB0,0x17,0x46,0xE9,0xA3,0x59,0xDC,0x34,0xA3,0x29,0x03,0x67,
    0x09,0x3B,0x88,0x8F,0x46,0xF1,0x3B,0x50,0x10,0x35,0x70,0x57,0x32,0xDF,0xA9,0x9E,
    0x45,0x57,0x5A,0xE8,0xC0,0x0F,0x04,0x3B,0x28,0xE8,0x37,0x01,0x3B,0x88,0x16,0x46,
    0x01,0x3B,0x10,0xFF,0xFF,0xC0,0xAF,0xFF,0xC0,0xEC,0x30,0x00,0x35,0xDC,0x1F,0x91,
    0x00,0x3B,0x18,0x2A,0xC0,0x1C,0x0E,0xB0,0x3B,0x88,0x8E,0x46,0x83,0x2B,0xAA,0xAA,
    0xA0,0xE0,0xEC,0x00,0x0C,0x04,0xD0,0x19,0x00,0xDF,0x11,0x47,0xAB,0x73,0x06,0x4F,
    0xDF,0x00,0x3C,0x0F,0x77,0x00,0xA3,0x04,0x1A,0x03,0x07,0x85,0x90,0x08,0xF0,0xB1,
    0x0C,0xC0,0x03,0xAA,0xAC,0x09,0x00,0xDE,0x03,0x0C,0x6C,0x7E,0x6F,0xF8,0x41,0x32,
    0xF4,0x05,0x8D,0x7E,0x00,0xF8,0xFF,0x66,0x79,0x00,0xF8,0x66,0xB9,0x00,0xF8,0x66,
    0x69,0x09,0x33,0x00,0xF8,0x77,0x70,0xFB,0x22,0xF8,0x00,0xB0,0x37,0x22,0xF8,0x00,
    0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0xFF,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,
    0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0xFF,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,
    0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0xFF,0x00,0xF8,0x00,0xF8,0x00,0xF8,
    0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0xFF,0x00,0xF8,0x00,0xF8,0x00,
    0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0xFF,0x00,0xF8,0x00,0xF8,
    0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0xFF,0x00,0xF8,0x00,
    0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x00,0xF8,0x03,0x00,0xF8,
    0x00,0x50,
};
static uint8_t draw_startup_logo(void) {
    uint8_t *hist=workspace.splash.history,*line=workspace.splash.line;
    unsigned src=0,pos=0,flags=0,bits=0,copy=0,offset=0;
    if(!begin_pixels(0,0,TFT_W,TFT_H)) return 0;
    for(unsigned y=0;y<160U;y++) {
        for(unsigned k=0;k<60U;k++) {
            uint8_t b;
            if(!copy) {
                if(!bits) {
                    if(src>=sizeof splash_logo) goto bad;
                    flags=splash_logo[src++];bits=8;
                }
                if(flags&1U) {
                    if(src+1U>=sizeof splash_logo) goto bad;
                    unsigned v=splash_logo[src++];
                    v|=(unsigned)splash_logo[src++]<<8;
                    offset=(v&2047U)+1U;copy=(v>>11)+3U;
                    if(offset>pos || copy>9600U-pos) goto bad;
                } else {
                    if(src>=sizeof splash_logo) goto bad;
                    line[k]=hist[pos&2047U]=splash_logo[src++];
                    pos++;flags>>=1;bits--;continue;
                }
                flags>>=1;bits--;
            }
            b=hist[(pos-offset)&2047U];copy--;
            line[k]=hist[pos&2047U]=b;pos++;
        }
        /* Two 240-pixel chunks per physical row; repeat vertically twice. */
        for(unsigned repeat=0;repeat<2U;repeat++) {
            for(unsigned half=0;half<2U;half++) {
                for(unsigned x=0;x<120U;x++) {
                    unsigned p=half*120U+x;
                    unsigned c=(line[p>>2]>>(6U-2U*(p&3U)))&3U;
                    uint16_t w=wire_color(splash_palette[c]);
                    row_words[2U*x]=row_words[2U*x+1U]=w;
                }
                if(!spi_write(row_buffer,480U)) {cs(0);return 0;}
            }
        }
    }
    if(src!=sizeof splash_logo || copy) goto bad;
    cs(0);return 1;
bad:
    cs(0);return 0;
}
/* Original wheel-board glyphs for just the characters used in its credit. */
static const struct {char ch;uint8_t col[5];} splash_glyphs[]={
    {'3',{0x21,0x41,0x45,0x4B,0x31}},
    {'C',{0x3E,0x41,0x41,0x41,0x22}},
    {'E',{0x7F,0x49,0x49,0x49,0x41}},
    {'H',{0x7F,0x08,0x08,0x08,0x7F}},
    {'I',{0x00,0x41,0x7F,0x41,0x00}},
    {'L',{0x7F,0x40,0x40,0x40,0x40}},
    {'M',{0x7F,0x02,0x0C,0x02,0x7F}},
    {'N',{0x7F,0x04,0x08,0x10,0x7F}},
    {'O',{0x3E,0x41,0x41,0x41,0x3E}},
    {'Q',{0x3E,0x41,0x51,0x21,0x5E}},
    {'R',{0x7F,0x09,0x19,0x29,0x46}},
    {'S',{0x46,0x49,0x49,0x49,0x31}},
    {'T',{0x01,0x01,0x7F,0x01,0x01}},
    {'V',{0x1F,0x20,0x40,0x20,0x1F}},
    {'W',{0x3F,0x40,0x38,0x40,0x3F}},
    {'Y',{0x07,0x08,0x70,0x08,0x07}},
    {'a',{0x20,0x54,0x54,0x54,0x78}},
    {'b',{0x7F,0x48,0x44,0x44,0x38}},
    {'c',{0x38,0x44,0x44,0x44,0x20}},
    {'d',{0x38,0x44,0x44,0x48,0x7F}},
    {'e',{0x38,0x54,0x54,0x54,0x18}},
    {'g',{0x08,0x54,0x54,0x54,0x3C}},
    {'i',{0x00,0x44,0x7D,0x40,0x00}},
    {'l',{0x00,0x41,0x7F,0x40,0x00}},
    {'m',{0x7C,0x04,0x18,0x04,0x78}},
    {'n',{0x7C,0x08,0x04,0x04,0x78}},
    {'r',{0x7C,0x08,0x04,0x04,0x08}},
    {'s',{0x48,0x54,0x54,0x54,0x20}},
    {'t',{0x04,0x3F,0x44,0x40,0x20}},
    {'u',{0x3C,0x40,0x40,0x20,0x7C}},
    {'y',{0x0C,0x50,0x50,0x50,0x3C}},
};
static void splash_text(int y,const char *s,int scale,uint16_t fg,uint16_t bg) {
    int x=(TFT_W-(int)strlen(s)*6*scale)/2;
    for(;*s;s++,x+=6*scale) {
        const uint8_t *g=NULL;
        for(unsigned i=0;i<sizeof splash_glyphs/sizeof splash_glyphs[0];i++)
            if(splash_glyphs[i].ch==*s){g=splash_glyphs[i].col;break;}
        if(!begin_pixels(x,y,6*scale,8*scale)) return;
        for(int r=0;r<8;r++) {
            for(int c=0;c<6;c++) {
                uint16_t col=(g && c<5 && r<7 && (g[c]&(1U<<r)))?fg:bg;
                for(int k=0;k<scale;k++)pixel(c*scale+k,col);
            }
            for(int k=0;k<scale;k++)
                if(!spi_write(row_buffer,(uint16_t)(12*scale))){cs(0);return;}
        }
        cs(0);
    }
}
static void draw_startup_credit(void) {
    /* Original wheel-board placement, typography and colors. */
    const uint16_t bg=0x0841U;
    rect(0,0,TFT_W,TFT_H,bg);
    rect(0,0,TFT_W,7,0xF800U);
    rect(0,7,TFT_W,2,0xFD20U);
    splash_text(90,"HELIOTECH",6,0xFFFFU,bg);
    splash_text(172,"electrical system design by",2,0xB596U,bg);
    splash_text(202,"Stanley Qiu",3,0x07FFU,bg);
    rect(112,266,256,2,0x1082U);
    splash_text(279,"GILBERT V3.0 CONTROL SYSTEM",1,0xB596U,bg);
}
static uint8_t show_startup_sequence(void) {
    uint32_t before=spi_errors;
    if(!draw_startup_logo())return 0;
    service_delay(600U);
    draw_startup_credit();
    if(spi_errors!=before)return 0;
    service_delay(600U);
    return 1;
}
#endif

static void static_dashboard(void) {
    rect(0,0,TFT_W,TFT_H,BG);
    text(12,9,"GILBERT",3,TERM,BG);text(153,14,"V3.0",2,TERM,BG);
    rect(0,39,TFT_W,1,DIM);rect(162,40,2,260,DIM);
    text(12,50,"TEMP",2,TERM,BG);
    text(55,108,"C",1,TERM,BG);
    rect(12,119,138,1,DIM);
    text(12,130,"BATTERY",2,TERM,BG);
    text(12,149,"SOC EST (V)",1,TERM,BG);
    text(12,213,"PACK",1,TERM,BG);text(144,213,"V",1,TERM,BG);
    rect(12,231,138,1,DIM);
    text(12,237,"SOLAR IN",2,TERM,BG);
    text(12,259,"WATTS",1,TERM,BG);
    text(12,274,"PV V",1,TERM,BG);
    text(12,289,"PV A",1,TERM,BG);
    rect(0,300,TFT_W,1,DIM);
    text(224,306,SCREEN_RS485_ENABLE?"FW 1125":"FW 1126",1,TERM,BG);text(272,306,"FPS",1,TERM,BG);
    text(350,306,"Made by: Stanley Qiu",1,TERM,BG);
    /* Values start invalid; forcing a first render paints the -- placeholders. */
    for(unsigned i=0;i<7;i++)shared_cache[i]=INT32_MAX;
    cached_fps=cached_mode=cached_links=UINT32_MAX;
    active_page=0;view_valid=-1;render_mode=UINT32_MAX;
}
static void reset_renderer(void) {
    pose_valid=pose_index=0;old_valid=0;cached_yaw=-1;
    cached_roll_arrow=cached_pitch_arrow=INT32_MAX;
    view_valid=-1;
}
static void select_page(uint8_t page) {
    rect(164,40,316,260,BG);
    reset_renderer();active_page=page;
    for(unsigned i=0;i<4;i++)energy_cache[i]=INT32_MAX;
    cached_reason=-1;cached_music_state=255U;cached_music_revision=UINT32_MAX;
    if(page==1)text(170,45,"01 / ARTIFICIAL HORIZON",2,TERM,BG);
    else if(page==2)text(170,45,"02 / VEHICLE ATTITUDE",2,TERM,BG);
    else if(page==3) {
        text(170,45,"03 / ENERGY STRATEGY",2,TERM,BG);
        text(178,73,"PI RECOMMENDED SPEED",2,TERM,BG);
        text(392,116,"MPH",3,TERM,BG);
        rect(176,150,290,1,DIM);
        text(178,169,"SOLAR INPUT",1,TERM,BG);text(446,169,"W",1,TERM,BG);
        text(178,198,"BATT ENERGY EST",1,TERM,BG);text(440,198,"WH",1,TERM,BG);
        text(178,227,"PI BATT BUDGET",1,TERM,BG);text(446,227,"W",1,TERM,BG);
        rect(176,246,290,1,DIM);
        text(176,275,"VOLTAGE SOC IS APPROXIMATE",1,DIM,BG);
        text(176,289,"ADVISORY ONLY / DRIVER IN CONTROL",1,DIM,BG);
    } else {
        text(170,45,"PI / MUSIC",2,TERM,BG);
        text(178,65,"PREVIOUS",1,DIM,BG);
        text(178,94,"NOW SELECTED",1,DIM,BG);
        text(178,211,"NEXT",1,DIM,BG);
        rect(176,205,290,1,DIM);
        rect(176,248,290,1,DIM);
        text(178,258,"BACK + NEXT = PAUSE / PLAY",1,TERM,BG);
        text(178,273,"DOUBLE TAP BACK / NEXT = - / +15S",1,TERM,BG);
        text(178,289,"PI SWITCH = RETURN TO DASHBOARD",1,DIM,BG);
    }
}
/* A horizontal charge gauge: red at the empty end, yellow in the
 * middle, green toward full. Unfilled pixels stay dark. Unknown is empty.
 * RGB565 colors go through the same display color-order setting as the UI. */
static void battery_bar(int32_t soc) {
    const int w=138,h=8;
    int filled=soc==UNKNOWN?0:clamp((int)(w*soc/1000),0,w);
    if(!begin_pixels(12,198,w,h))return;
    for(int x=0;x<w;x++) {
        uint16_t c=RGB(25,29,28);
        if(x<filled) {
            int p=x*100/(w-1);
            if(p<=50) c=RGB(255,(unsigned)(40+185*p/50),35);
            else c=RGB((unsigned)(255-255*(p-50)/50),
                       (unsigned)(225+5*(p-50)/50),45);
        }
        pixel(x,c);
    }
    for(int y=0;y<h;y++)if(!spi_write(row_buffer,(uint16_t)(2*w)))break;
    cs(0);
}
static void shared_values(const DisplayData *d) {
    char b[7];
    if(d->temp!=shared_cache[0]) {
        /* Accepted temperature range is -55 to 150 C, so Fahrenheit
         * always fits a five-character fixed-point field plus F. */
        fixed_number(b,d->temp==UNKNOWN?UNKNOWN:d->temp*9/5+320);
        char f[7]; memcpy(f,b+1,5); f[5]='F'; f[6]=0;
        text(8,72,f,4,TERM,BG);
        fixed_number(b,d->temp);text(12,108,b,1,DIM,BG);
        shared_cache[0]=d->temp;
    }
    if(d->soc!=shared_cache[1]) {
        char s[5]=" --%";
        if(d->soc!=UNKNOWN) {
            int v=(int)(d->soc/10);
            s[0]=v>=100?'1':' ';s[1]=v>=10?(char)('0'+v/10%10):' ';
            s[2]=(char)('0'+v%10);
        }
        uint16_t color=TERM;
        if(d->soc!=UNKNOWN)
            color=d->soc<250?LINK_RED:d->soc<700?YELLOW:LINK_GREEN;
        text(12,165,s,4,color,BG);
        battery_bar(d->soc);
        shared_cache[1]=d->soc;
    }
    if(d->voltage!=shared_cache[2]) {
        fixed_number(b,d->voltage==UNKNOWN?UNKNOWN:(d->voltage+5)/10);
        text(64,209,b,2,TERM,BG);shared_cache[2]=d->voltage;
    }
    if(d->solar!=shared_cache[3]) {
        unsigned_number(b,d->solar);text(76,255,b,2,TERM,BG);shared_cache[3]=d->solar;
    }
    if(d->pv_voltage!=shared_cache[4]) {
        fixed_number(b,d->pv_voltage==UNKNOWN?UNKNOWN:(d->pv_voltage+5)/10);
        text(76,270,b,2,TERM,BG);shared_cache[4]=d->pv_voltage;
    }
    if(d->pv_current!=shared_cache[5]) {
        fixed_number(b,d->pv_current==UNKNOWN?UNKNOWN:(d->pv_current+5)/10);
        text(76,285,b,2,TERM,BG);shared_cache[5]=d->pv_current;
    }
    if(cached_mode!=d->mode) {
        text(8,306,d->mode?"DEMO / NOT LIVE  ":"LIVE / ECU RS485 ",1,d->mode?YELLOW:TERM,BG);
        cached_mode=d->mode;
    }
    if(cached_fps!=fps_x10) {
        fixed_number(b,(int32_t)fps_x10);text(292,306,b,1,TERM,BG);cached_fps=fps_x10;
    }
    draw_links(d);
}
static void energy_page(const DisplayData *d) {
    char b[7];uint8_t changed=0;
    if(d->speed!=energy_cache[0]) {
        fixed_number(b,d->speed);text(180,99,b,5,TERM,BG);energy_cache[0]=d->speed;changed=1;
    }
    const int32_t v[3]={d->solar,d->energy,d->budget};
    const int y[3]={165,194,223};
    for(unsigned i=0;i<3;i++)if(v[i]!=energy_cache[i+1]) {
        unsigned_number(b,v[i]);text(354,y[i],b,2,TERM,BG);
        energy_cache[i+1]=v[i];changed=1;
    }
    int reason=d->mode?4:d->energy_reason;
    if(reason!=cached_reason) {
        static const char * const messages[]={
            "FRESH CALCULATION FROM PI 3",
            "ECU / PI CONNECTION NOT AVAILABLE",
            "WAITING FOR BATTERY / SOLAR DATA",
            "WAITING FOR FRESH PI CALCULATION",
            "SIMULATED SPEED / NOT GUIDANCE"};
        rect(176,257,290,9,BG);
        text(176,258,messages[reason],1,reason?YELLOW:TERM,BG);
        cached_reason=reason;changed=1;
    }
    if(changed)frames_written++;
}
/* Compact integer formatting, no printf or new framebuffer. */
static void music_time(char out[9],uint16_t seconds)
{
    if(seconds==65535U) {memcpy(out,"--:--",6U);return;}
    unsigned i=0U;
    if(seconds>=3600U) {
        unsigned h=seconds/3600U;
        if(h>=10U) out[i++]=(char)('0'+h/10U);
        out[i++]=(char)('0'+h%10U);out[i++]=':';
    }
    unsigned m=(seconds/60U)%60U,v=seconds%60U;
    out[i++]=(char)('0'+m/10U);out[i++]=(char)('0'+m%10U);out[i++]=':';
    out[i++]=(char)('0'+v/10U);out[i++]=(char)('0'+v%10U);out[i]=0;
}
static void music_page(const DisplayData *d) {
    uint8_t changed=0U;
    if(d->music_revision!=cached_music_revision || d->music_state!=cached_music_state || d->queue_ok!=energy_cache[3]) {
        static const char *const status[]={"NO SONGS","PLAYING","READY","AUDIO ERROR","PI OFFLINE","PAUSED"};
        rect(176,75,290,16,BG);
        rect(176,104,290,36,BG);rect(176,143,290,17,BG);
        rect(176,224,290,17,BG);
        text(178,75,d->queue_ok?d->previous:"--",2,TERM,BG);
        text(178,224,d->queue_ok?d->next:"--",2,TERM,BG);
        if(d->music_state==1U||d->music_state==2U||d->music_state==3U||d->music_state==5U) {
            char line[23];
            memcpy(line,d->filename,22U);line[22]=0;
            text(178,104,line,2,TERM,BG);
            memcpy(line,d->filename+22U,22U);
            text(178,122,line,2,TERM,BG);
        }
        text(178,144,status[d->music_state<=5U?d->music_state:4U],2,d->music_state==1U?TERM:YELLOW,BG);
        cached_music_state=d->music_state;cached_music_revision=d->music_revision;energy_cache[3]=d->queue_ok;changed=1U;
    }
    /* Energy and music are mutually exclusive pages. Reuse energy_cache
     * for the two times and displayed fill; select_page resets it. */
    if(d->elapsed!=energy_cache[0] || d->duration!=energy_cache[1]) {
        int fill=(d->duration&&d->duration!=65535U&&d->elapsed<=d->duration)
            ?(int)(288U*(uint32_t)d->elapsed/d->duration):0;
        int old=(int)energy_cache[2];
        if(old<0||old>288) {rect(178,165,288,10,DIM);old=0;}
        if(fill>old) rect(178+old,165,fill-old,10,TERM);
        else if(fill<old) rect(178+fill,165,old-fill,10,DIM);
        energy_cache[2]=fill;
        /* Only repaint changed time labels, not the whole page. */
        char b[9];
        if(d->elapsed!=energy_cache[0]) {
            rect(176,178,112,17,BG);music_time(b,d->elapsed);
            text(178,179,b,2,TERM,BG);energy_cache[0]=d->elapsed;
        }
        if(d->duration!=energy_cache[1]) {
            rect(350,178,116,17,BG);music_time(b,d->duration);
            text(466-(int)strlen(b)*12,179,b,2,TERM,BG);energy_cache[1]=d->duration;
        }
        changed=1U;
    }
    if(changed)frames_written++;
}
static uint8_t attitude_page(const DisplayData *d) {
    if(view_valid!=d->angle_ok) {
        rect(164,62,316,238,BG);reset_renderer();view_valid=d->angle_ok;
        if(!d->angle_ok) {
            text(220,143,"NO IMU DATA",2,TERM,BG);
            text(196,173,"WAITING FOR MAIN ECU ATTITUDE",1,DIM,BG);
        } else if(active_page==1) {
            rect(168,62,308,200,DIM);text(170,265,"REL YAW",1,TERM,BG);
        } else {
            rect(165,62,314,238,ORIENT_BG);model_background();
            rect(173,242,298,1,ORIENT_LINE);
            text(181,250,"ROLL",1,ORIENT_INK,ORIENT_BG);
            text(177,278,"L",1,ORIENT_INK,ORIENT_BG);
            text(286,278,"R",1,ORIENT_INK,ORIENT_BG);
            text(332,250,"PITCH",1,ORIENT_INK,ORIENT_BG);
            text(411,261,"FRONT",1,ORIENT_INK,ORIENT_BG);
            text(411,287,"REAR",1,ORIENT_INK,ORIENT_BG);
        }
    }
    if(!d->angle_ok){pixels_written=0;return 1;}
    if(active_page==1) {
        if(!attitude(d->roll,d->pitch))return 0;
        /* Yaw is still fully available to the renderer. Throttle the
         * separate full-width heading strip; roll/pitch remain responsive. */
        uint32_t now=HAL_GetTick();
        if(cached_yaw<0 || (uint32_t)(now-heading_last)>=HEADING_PERIOD_MS) {
            heading_tape(d->yaw);heading_last=now;
        }
    } else {
        if(!model(d->roll,d->pitch,d->yaw))return 0;
        if(!update_tilt(d->roll,d->pitch))return 0;
    }
    return 1;
}
int main(void) {
    HAL_Init();firmware_id=SCREEN_FIRMWARE_ID;startup_stage=1U;
    /* Assert reset and leave RS485 in receive mode while the rails settle.
       HAL_Init has already established the default-clock SysTick. */
    MX_GPIO_Init(); startup_stage=2U;
    HAL_Delay(SCREEN_COLD_SETTLE_MS);
    SystemClock_Config(); startup_stage=3U;
    MX_SPI1_Init(); startup_stage=4U;
    clock_frequency=HAL_RCC_GetSysClockFreq();
    spi_clock_hz=HAL_RCC_GetPCLK1Freq()/
      (TFT_SPI_PRESCALER==SPI_BAUDRATEPRESCALER_2?2U:
       TFT_SPI_PRESCALER==SPI_BAUDRATEPRESCALER_4?4U:
       TFT_SPI_PRESCALER==SPI_BAUDRATEPRESCALER_8?8U:16U);
#if ENABLE_STARTUP_SPLASH
    uint8_t startup_done=0;
#endif
    while(1) {
        startup_stage=5U; tft_init_ok=tft_init();
        if(!tft_init_ok){mcu_alive++;service_delay(1000);continue;}
        startup_stage=6U;
#if ENABLE_STARTUP_SPLASH
        if(!startup_done) {
            if(!show_startup_sequence()){tft_init_ok=0;continue;}
            startup_done=1;
        }
#endif
        uint32_t before=spi_errors;static_dashboard();
        if(spi_errors!=before){tft_init_ok=0;continue;}
        /* Display is initialized and drawn before any UART interrupt can fire. */
        startup_stage=7U; uart_try_start();
        uint32_t last_text=HAL_GetTick()-TEXT_PERIOD_MS,last_start=HAL_GetTick();
        uint32_t last_fps=HAL_GetTick(),last_frames=frames_written;
        while(1) {
            uart_try_start();
            rx_service();
            uint32_t start=HAL_GetTick();before=spi_errors;
            frame_period_ms=start-last_start;last_start=start;
            if(screen_page<1U||screen_page>3U)screen_page=1;
            uint8_t page=(uint8_t)screen_page;
            DisplayData d=snapshot(start);
            if(d.music_mode)page=4U;
            uint8_t switched=(uint8_t)(page!=active_page || d.mode!=render_mode);
            if(switched) {
                select_page(page);render_mode=d.mode;
                last_fps=start;last_frames=frames_written;fps_x10=0;
            }
            if(page<=2U) {
                if(!attitude_page(&d)){tft_init_ok=0;break;}
            } else if(switched || start-last_text>=TEXT_PERIOD_MS) {
                if(page==3U) energy_page(&d);else music_page(&d);
            }
            uint32_t now=HAL_GetTick();
            if(now-last_fps>=1000U) {
                fps_x10=(frames_written-last_frames)*10000U/(now-last_fps);
                last_fps=now;last_frames=frames_written;
            }
            if(switched || start-last_text>=TEXT_PERIOD_MS) {
                shared_values(&d);last_text=start;
            }
            if(spi_errors!=before){tft_init_ok=0;break;}
            mcu_alive++;frame_ms=HAL_GetTick()-start;
            if(frame_ms<TARGET_FRAME_MS)service_delay(TARGET_FRAME_MS-frame_ms);
        }
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef osc={0}; RCC_ClkInitTypeDef clk={0};
    __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);
    osc.OscillatorType=RCC_OSCILLATORTYPE_HSI; osc.HSIState=RCC_HSI_ON;
    osc.HSIDiv=RCC_HSI_DIV1; osc.HSICalibrationValue=RCC_HSICALIBRATION_DEFAULT;
    if(HAL_RCC_OscConfig(&osc)!=HAL_OK) Error_Handler();
    clk.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1;
    clk.SYSCLKSource=RCC_SYSCLKSOURCE_HSI; clk.SYSCLKDivider=RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider=RCC_HCLK_DIV1; clk.APB1CLKDivider=RCC_APB1_DIV1;
    if(HAL_RCC_ClockConfig(&clk,FLASH_LATENCY_1)!=HAL_OK) Error_Handler();
}
static void MX_GPIO_Init(void) {
    GPIO_InitTypeDef g={0}; __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA,TFT_DC|RS485_DE|TFT_RST,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA,TFT_CS,GPIO_PIN_SET);
    g.Pin=TFT_DC|RS485_DE|TFT_CS|TFT_RST; g.Mode=GPIO_MODE_OUTPUT_PP;
    g.Pull=GPIO_NOPULL; g.Speed=GPIO_SPEED_FREQ_LOW; HAL_GPIO_Init(GPIOA,&g);
}
static void MX_SPI1_Init(void) {
    hspi1.Instance=SPI1; hspi1.Init.Mode=SPI_MODE_MASTER;
    hspi1.Init.Direction=SPI_DIRECTION_2LINES; hspi1.Init.DataSize=SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity=SPI_POLARITY_LOW; hspi1.Init.CLKPhase=SPI_PHASE_1EDGE;
    hspi1.Init.NSS=SPI_NSS_SOFT; hspi1.Init.BaudRatePrescaler=TFT_SPI_PRESCALER;
    hspi1.Init.FirstBit=SPI_FIRSTBIT_MSB; hspi1.Init.TIMode=SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation=SPI_CRCCALCULATION_DISABLE;
    if(HAL_SPI_Init(&hspi1)!=HAL_OK) Error_Handler();
}
void Error_Handler(void) {
    error_flag=1; __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA,RS485_DE,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA,TFT_CS,GPIO_PIN_SET);
    __disable_irq(); while(1){}
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line) {(void)file;(void)line;Error_Handler();}
#endif

static uint8_t MX_USART2_UART_Init(void) {
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    rx_started=0U;
    HAL_GPIO_WritePin(GPIOA,RS485_DE,GPIO_PIN_RESET);
    huart2.Instance=USART2;
    huart2.Init.BaudRate=115200;
    huart2.Init.WordLength=UART_WORDLENGTH_8B;
    huart2.Init.StopBits=UART_STOPBITS_1;
    huart2.Init.Parity=UART_PARITY_NONE;
    huart2.Init.Mode=UART_MODE_RX;
    huart2.Init.HwFlowCtl=UART_HWCONTROL_NONE;
    huart2.Init.OverSampling=UART_OVERSAMPLING_16;
    huart2.Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;
    huart2.Init.ClockPrescaler=UART_PRESCALER_DIV1;
    huart2.AdvancedInit.AdvFeatureInit=UART_ADVFEATURE_NO_INIT;
    uart_init_status=(uint32_t)HAL_UART_Init(&huart2);
    HAL_GPIO_WritePin(GPIOA,RS485_DE,GPIO_PIN_RESET);
    /* The generated MSP may enable the IRQ, so gate it until RX is armed. */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    if(uart_init_status!=HAL_OK) return 0U;
    HAL_NVIC_SetPriority(USART2_IRQn,1,0);
    HAL_NVIC_ClearPendingIRQ(USART2_IRQn);
    if(!rx_start()) {
        rx_started=0U; uart_init_status=HAL_ERROR;
        return 0U;
    }
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    return 1U;
}
static void uart_try_start(void) {
    /* Diagnostic build: no USART2 initialization or RX interrupt at all.
       GPIO PA1 stays low (transceiver receive mode) and GUI still runs. */
    if(!SCREEN_RS485_ENABLE || uart_init_ok) return;
    uint32_t now=HAL_GetTick();
    if(uart_init_attempts && (uint32_t)(now-uart_init_last_ms)<1000U) return;
    uart_init_last_ms=now; ++uart_init_attempts;
    uart_init_ok=MX_USART2_UART_Init();
}
