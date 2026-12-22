#include "stm32h5xx_hal.h"
#include <stdint.h>
#include <string.h>
#include <math.h>
/* BEGIN COMMON HELIO RS485 V1 (identical on wheel and main).
 * 19200 8N1 bench diagnostic; one wheel request, one main response. Fixed ASCII hex.
 * @W1,SSSS,MMM,F,XXXX,YYYY,ZZZZ,BBBB,NNNN*CCCC\n
 * @M1,... same width. CRC16/CCITT-FALSE covers bytes W1/M1 through NNNN.
 * W: mask=desired state, F=wheel IMU valid, X/Y/Z=signed centidegrees,
 *    B/N=monotonic BACK/NEXT counters (flags 4/5: page, 6/7: song).
 *    Flags 12/13: B low/high byte = rewind/forward event counters modulo 256;
 *    N = pause-toggle count modulo 65536. Bit 0 = IMU valid.
 * M: mask=accepted state, F=bit0 speed valid, bit1 temp valid, bit2 IMU OK,
 *    X=speed mph*10, Y=signed temperature C*100, Z=screen page, B/N=echo counters.
 */
#define HELIO_BAUD 19200U
#define HELIO_POLL_MS 150U
#define HELIO_MIN_POLL_MS 100U
#define HELIO_REPLY_MAX_AGE_MS 30U
#define HELIO_RESPONSE_WINDOW_MS 110U
#define HELIO_TX_TIMEOUT_MS 50U
#define HELIO_LINK_TIMEOUT_MS 500U
#define HELIO_FRAME_LEN 45U
#define HELIO_ALL_MASK 0x3FFU
#define HELIO_LATCH_MASK 0x317U
#define HELIO_MOMENTARY_MASK 0x0E8U
#define HELIO_HORN_PTT_MASK 0x028U
typedef struct {
    uint16_t seq, mask;
    uint8_t flags;
    uint16_t x,y,z,back,next;
} HelioFrame;
typedef struct {
    char build[HELIO_FRAME_LEN], line[HELIO_FRAME_LEN];
    uint8_t used, ready;
    uint32_t tick;
} HelioRx;
static inline uint16_t Helio_Crc16(const char *s, unsigned n)
{
    uint16_t crc=0xFFFFU;
    for (unsigned i=0;i<n;i++) {
        crc ^= (uint16_t)(uint8_t)s[i] << 8;
        for (unsigned j=0;j<8;j++)
            crc=(uint16_t)((crc & 0x8000U) ? ((uint32_t)crc<<1)^0x1021U : (uint32_t)crc<<1);
    }
    return crc;
}
static inline void Helio_PutHex(char *s, unsigned n, uint16_t v)
{
    static const char digits[]="0123456789ABCDEF";
    while(n) { s[--n]=digits[v&15U]; v>>=4; }
}
static inline uint8_t Helio_GetHex(const char *s, unsigned n, uint16_t *v)
{
    uint16_t x=0;
    for(unsigned i=0;i<n;i++) {
        char c=s[i]; uint8_t d;
        if(c>='0' && c<='9') d=(uint8_t)(c-'0');
        else if(c>='A' && c<='F') d=(uint8_t)(c-'A'+10);
        else return 0;
        x=(uint16_t)((x<<4)|d);
    }
    *v=x; return 1;
}
static inline int32_t Helio_Signed16(uint16_t x)
{ return x<32768U ? (int32_t)x : (int32_t)x-65536; }
static inline void Helio_Encode(char line[HELIO_FRAME_LEN+1U], char type, const HelioFrame *f)
{
    memcpy(line,"@W1,0000,000,0,0000,0000,0000,0000,0000*0000\n",HELIO_FRAME_LEN+1U);
    line[1]=type;
    Helio_PutHex(line+4,4,f->seq);
    Helio_PutHex(line+9,3,f->mask);
    Helio_PutHex(line+13,1,f->flags);
    Helio_PutHex(line+15,4,f->x);
    Helio_PutHex(line+20,4,f->y);
    Helio_PutHex(line+25,4,f->z);
    Helio_PutHex(line+30,4,f->back);
    Helio_PutHex(line+35,4,f->next);
    Helio_PutHex(line+40,4,Helio_Crc16(line+1,38));
}
static inline uint8_t Helio_Decode(const char *line, char type, HelioFrame *f)
{
    uint16_t flags,crc;
    if(strlen(line)!=HELIO_FRAME_LEN-1U || line[0]!='@' || line[1]!=type ||
       line[2]!='1' || line[3]!=',' || line[8]!=',' || line[12]!=',' ||
       line[14]!=',' || line[19]!=',' || line[24]!=',' || line[29]!=',' ||
       line[34]!=',' || line[39]!='*') return 0;
    if(!Helio_GetHex(line+40,4,&crc) || crc!=Helio_Crc16(line+1,38)) return 0;
    if(!Helio_GetHex(line+4,4,&f->seq) || !Helio_GetHex(line+9,3,&f->mask) ||
       !Helio_GetHex(line+13,1,&flags) || !Helio_GetHex(line+15,4,&f->x) ||
       !Helio_GetHex(line+20,4,&f->y) || !Helio_GetHex(line+25,4,&f->z) ||
       !Helio_GetHex(line+30,4,&f->back) || !Helio_GetHex(line+35,4,&f->next)) return 0;
    if(f->mask>HELIO_ALL_MASK || (type=='W' ? !((flags<=1U)||(flags>=4U&&flags<=7U)||(flags==12U||flags==13U)) : flags>7U) ||
       (type=='M' && f->z>3U) || (type=='M' && (flags&1U) && f->x>3000U)) return 0;
    f->flags=(uint8_t)flags; return 1;
}
/* Feed in IRQ; take/clear while IRQs are masked. Only exact-length frames
 * are queued; '@' immediately resynchronizes. Return 1=ready,2=drop,3=bad. */
static inline uint8_t Helio_Feed(volatile HelioRx *r, uint8_t b, uint32_t now)
{
    if(b=='@') {r->used=1U;r->build[0]='@';return 0;}
    if(!r->used) return 0;
    if(b=='\n') {
        uint8_t ok=(r->used==HELIO_FRAME_LEN-1U);
        r->used=0;
        if(!ok) return 3;
        if(r->ready) return 2;
        for(unsigned i=0;i<HELIO_FRAME_LEN-1U;i++) r->line[i]=r->build[i];
        r->line[HELIO_FRAME_LEN-1U]='\0';
        r->tick=now;r->ready=1U;return 1;
    }
    if(b<32U || b>126U || r->used>=HELIO_FRAME_LEN-1U) {r->used=0;return 3;}
    r->build[r->used++]=(char)b;return 0;
}
static inline uint8_t Helio_Take(volatile HelioRx *r,char *line,uint32_t *tick)
{
    if(!r->ready) return 0;
    for(unsigned i=0;i<HELIO_FRAME_LEN;i++) line[i]=r->line[i];
    *tick=r->tick;r->ready=0;return 1;
}
/* END COMMON HELIO RS485 V1 */

/* BEGIN MAIN CONTROL LOGIC (hardware independent) */
typedef struct {
    uint32_t rx_tick, blink_tick;
    uint16_t state, armed, back[3], next[3], music_back, music_next;
    uint16_t music_rewind, music_forward, music_pause;
    uint8_t active, page, counter_seen;
} HelioControl;
static void Helio_Expire(HelioControl *c,uint32_t now)
{
    if(c->active && (uint32_t)(now-c->rx_tick)>=HELIO_LINK_TIMEOUT_MS) {
        c->active=0;c->state=0;c->armed=0;c->counter_seen=0;
    }
}
static uint16_t Helio_Normalize(uint16_t requested)
{
    /* Dedicated hazard relay feeds both directions; never select all three. */
    if(requested&4U) requested=(uint16_t)((requested&~3U)|4U);
    else if((requested&3U)==3U) requested&=(uint16_t)~3U;
    return requested;
}
static void Helio_Accept(HelioControl *c,const HelioFrame *f,uint32_t received)
{
    Helio_Expire(c,received);
    if(c->page<1U || c->page>3U) c->page=1U;
    /* Require horn/PTT release after boot or link loss, then a fresh press. */
    c->armed|=(uint16_t)(~f->mask&HELIO_HORN_PTT_MASK);
    uint16_t state=Helio_Normalize((uint16_t)(f->mask&~(HELIO_HORN_PTT_MASK&~c->armed)));
    /* Legacy wheel firmware is screen-only. A tagged packet carries one
       of three independent button-counter banks. */
    if(!(f->flags&4U)) state&=(uint16_t)~0x100U;
    if(!c->active || (state&7U)!=(c->state&7U)) c->blink_tick=received;
    c->state=state;c->active=1;c->rx_tick=received;
    uint8_t bank=(f->flags&8U)?2U:((f->flags&4U)?(uint8_t)((f->flags>>1)&1U):0U);
    if(c->counter_seen&(1U<<bank)) {
        uint16_t back=(uint16_t)(f->back-c->back[bank]);
        uint16_t next=(uint16_t)(f->next-c->next[bank]);
        if(bank==2U) {
            uint8_t rewind=(uint8_t)((uint8_t)f->back-(uint8_t)c->back[bank]);
            uint8_t forward=(uint8_t)((uint8_t)(f->back>>8)-(uint8_t)(c->back[bank]>>8));
            if(rewind<=32U && forward<=32U && next<=32U) {
                c->music_rewind=(uint16_t)(c->music_rewind+rewind);
                c->music_forward=(uint16_t)(c->music_forward+forward);
                c->music_pause=(uint16_t)(c->music_pause+next);
            }
        } else if(back<=32U && next<=32U) {
            if(bank==0U) c->page=(uint8_t)(1U+(c->page-1U+next%3U+3U-back%3U)%3U);
            else {c->music_back=(uint16_t)(c->music_back+back);
                  c->music_next=(uint16_t)(c->music_next+next);}
        }
    }
    c->back[bank]=f->back;c->next[bank]=f->next;
    c->counter_seen|=(uint8_t)(1U<<bank);
}
static uint16_t Helio_Outputs(const HelioControl *c,uint32_t now)
{
    if(!c->active || (uint32_t)(now-c->rx_tick)>=HELIO_LINK_TIMEOUT_MS) return 0;
    uint16_t s=c->state;
    if(((uint32_t)(now-c->blink_tick)/400U)&1U) s&=(uint16_t)~7U;
    return s;
}
/* END MAIN CONTROL LOGIC */

/* GILBERT V3.0 - STM32H562VGT6 - firmware 56225
 * Isolated bench integration: wheel state, telemetry and screen forwarder.
 * LSM6DSL attitude, TMP112, relays retained; both RS485 ports start before sensors.
 * BENCH diagnostic: wheel link 19200, dashboard and Pi links 115200.
 * Pi is advisory only; PH1 is now PI SWITCH (no relay output).
 * Protocol and 500 ms link-loss output timeout unchanged.
 * Not a vehicle safety controller. Disconnect vehicle loads and radio.
 */
#define TMP_ADDR 0x48U
#define CS_H() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET)
#define CS_L() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_RESET)
#define SCL_H() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET)
#define SCL_L() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET)
#define SDA_H() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET)
#define SDA_L() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET)
#define SCL_READ() HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8)
#define SDA_READ() HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9)
static SPI_HandleTypeDef diag_spi;
static uint8_t i2c_timeout;
/* 56225: isolate all three installed links. USART1 wheel + USART6 Pi
 * bounded raw RX/foreground parsing; USART2 screen transmit-only.
 * Independent port resets, finite TX and no HAL receive IRQ re-arming.
 * 56224: isolate Pi USART6 from the control loop. Bounded raw RX IRQ,
 * foreground packet parsing, finite raw TX waits, Pi-only recovery on UART
 * error, excessive IRQ traffic, buffer overflow or missing replies.
 * The earlier 56219 crash was in the USART6 HAL receive-complete path.
 * No watchdog or intentional whole-MCU reset; inspect live diagnostics if
 * an unrelated hard fault or power problem remains. Bench only. */
volatile uint32_t firmware_id = 56225U;
volatile uint32_t mcu_alive = 0U;
volatile uint32_t relay_number = 0U;
volatile uint32_t relay_on = 0U;
volatile uint32_t relay_mask = 0U;
volatile uint32_t uptime_ms = 0U, clock_frequency = 0U;
volatile uint8_t error_flag = 0U;
volatile uint32_t imu_whoami, imu_ok, imu_samples, imu_errors;
volatile uint32_t imu_last_hal_status, imu_spi_error, imu_spi_init_status;
volatile uint8_t imu_configured, imu_mode3_up, imu_mode3_down;
volatile uint8_t imu_ctrl1, imu_ctrl2, imu_ctrl3, imu_status_reg;
volatile uint32_t imu_last_sample_ms, imu_not_ready;
volatile int16_t imu_ax_raw, imu_ay_raw, imu_az_raw;
volatile int16_t imu_gx_raw, imu_gy_raw, imu_gz_raw;
volatile float imu_ax_g, imu_ay_g, imu_az_g;
volatile float imu_gx_dps, imu_gy_dps, imu_gz_dps;
volatile uint8_t temp_ok, temp_address = TMP_ADDR, temp_stage;
volatile uint8_t temp_scl, temp_sda;
volatile uint32_t temp_samples, temp_errors, temp_last_hal_status;
volatile int16_t temp_raw;
volatile float temp_c, temp_f;
static void Control_Service(void);
static void BusDelay(void)
{
    for (volatile uint32_t i = 0; i < 80; i++) __NOP();
}
static void Sensors_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    CS_H();
    g.Pin = GPIO_PIN_0;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);
    /* PB8/PB9: same software I2C bus as previous working test. */
    SCL_H();
    SDA_H();
    g.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    HAL_GPIO_Init(GPIOB, &g);
}
static void IMU_SetMisoPull(uint32_t pull)
{
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_6;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = pull;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &g);
}
static void IMU_SPI_Init(void)
{
    GPIO_InitTypeDef g = {0};
    /* Use the running internal HSI clock, no PLL required. */
    __HAL_RCC_CLKP_CONFIG(RCC_CLKPSOURCE_HSI);
    __HAL_RCC_SPI1_CONFIG(RCC_SPI1CLKSOURCE_CLKP);
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();
    g.Pin = GPIO_PIN_5 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &g);
    IMU_SetMisoPull(GPIO_NOPULL);
    diag_spi.Instance = SPI1;
    diag_spi.Init.Mode = SPI_MODE_MASTER;
    diag_spi.Init.Direction = SPI_DIRECTION_2LINES;
    diag_spi.Init.DataSize = SPI_DATASIZE_8BIT;
    diag_spi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    diag_spi.Init.CLKPhase = SPI_PHASE_2EDGE;
    diag_spi.Init.NSS = SPI_NSS_SOFT;
    diag_spi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
    diag_spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    diag_spi.Init.TIMode = SPI_TIMODE_DISABLE;
    diag_spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    diag_spi.Init.CRCPolynomial = 7;
    diag_spi.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    diag_spi.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    diag_spi.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    /* Low-level resources were initialized above. Avoid invoking the
       generated MSP routine, which may select an unstarted PLL. */
    diag_spi.Lock = HAL_UNLOCKED;
    diag_spi.State = HAL_SPI_STATE_READY;
    imu_spi_init_status = HAL_SPI_Init(&diag_spi);
}
static uint8_t IMU_Read(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t tx[13] = {0};
    uint8_t rx[13] = {0};
    if (length == 0 || length > 12) return 0;
    tx[0] = reg | 0x80U;
    CS_L();
    BusDelay();
    HAL_StatusTypeDef st =
        HAL_SPI_TransmitReceive(&diag_spi, tx, rx, length + 1U, 5U);
    CS_H();
    imu_last_hal_status = st;
    imu_spi_error = HAL_SPI_GetError(&diag_spi);
    if (st != HAL_OK) return 0;
    for (uint8_t i = 0; i < length; i++) data[i] = rx[i + 1];
    return 1;
}
static uint8_t IMU_Write(uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {reg & 0x7FU, value};
    CS_L();
    BusDelay();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&diag_spi, tx, 2U, 5U);
    CS_H();
    imu_last_hal_status = st;
    imu_spi_error = HAL_SPI_GetError(&diag_spi);
    return st == HAL_OK;
}
static uint8_t IMU_Configure(void)
{
    uint8_t a, b, c;
    if (!IMU_Write(0x12, 0x44) ||
        !IMU_Write(0x10, 0x40) ||
        !IMU_Write(0x11, 0x40)) return 0;
    uint32_t settle=HAL_GetTick();
    while ((uint32_t)(HAL_GetTick()-settle)<100U) {Control_Service();HAL_Delay(1U);}
    if (!IMU_Read(0x10, &a, 1) ||
        !IMU_Read(0x11, &b, 1) ||
        !IMU_Read(0x12, &c, 1)) return 0;
    imu_ctrl1 = a;
    imu_ctrl2 = b;
    imu_ctrl3 = c;
    return a == 0x40 && b == 0x40 && c == 0x44;
}
static int16_t CombineBytes(uint8_t lo, uint8_t hi)
{
    return (int16_t)(((uint16_t)hi << 8) | lo);
}
static uint8_t IMU_Test(void)
{
    uint8_t id = 0, data[12], up = 0, down = 0;
    if (imu_spi_init_status != HAL_OK) goto fail;
    if (!IMU_Read(0x0F, &id, 1)) goto fail;
    imu_whoami = id;
    if (id != 0x6A)
    {
        /* Determine whether the sensor drives MISO when selected. */
        IMU_SetMisoPull(GPIO_PULLUP);
        if (IMU_Read(0x0F, &up, 1)) imu_mode3_up = up;
        IMU_SetMisoPull(GPIO_PULLDOWN);
        if (IMU_Read(0x0F, &down, 1)) imu_mode3_down = down;
        IMU_SetMisoPull(GPIO_NOPULL);
        goto fail;
    }
    if (!imu_configured)
    {
        imu_configured = IMU_Configure();
        if (!imu_configured) goto fail;
        imu_last_sample_ms=HAL_GetTick();
    }
    if (!IMU_Read(0x1E, &id, 1)) goto fail;
    imu_status_reg=id;
    if ((id & 3U) != 3U) {
        imu_not_ready++;
        if ((uint32_t)(HAL_GetTick()-imu_last_sample_ms)>150U) goto fail;
        return 0U; /* no new accel + gyro pair */
    }
    if (!IMU_Read(0x22, data, 12)) goto fail;
    imu_gx_raw = CombineBytes(data[0], data[1]);
    imu_gy_raw = CombineBytes(data[2], data[3]);
    imu_gz_raw = CombineBytes(data[4], data[5]);
    imu_ax_raw = CombineBytes(data[6], data[7]);
    imu_ay_raw = CombineBytes(data[8], data[9]);
    imu_az_raw = CombineBytes(data[10], data[11]);
    imu_gx_dps = imu_gx_raw * 0.00875f;
    imu_gy_dps = imu_gy_raw * 0.00875f;
    imu_gz_dps = imu_gz_raw * 0.00875f;
    imu_ax_g = imu_ax_raw * 0.000061f;
    imu_ay_g = imu_ay_raw * 0.000061f;
    imu_az_g = imu_az_raw * 0.000061f;
    imu_ok = 1;
    imu_samples++;
    imu_last_sample_ms=HAL_GetTick();
    return 1U;
fail:
    imu_ok = 0;
    imu_configured = 0;
    imu_errors++;
    return 0U;
}
/* Software I2C temperature sensor test. */
static uint8_t I2C_ClockHigh(void)
{
    uint32_t start = HAL_GetTick();
    SCL_H();
    while (SCL_READ() == GPIO_PIN_RESET)
    {
        Control_Service();
        if (HAL_GetTick() - start >= 5)
        {
            i2c_timeout = 1;
            return 0;
        }
    }
    BusDelay();
    return 1;
}
static uint8_t I2C_Start(void)
{
    SDA_H();
    BusDelay();
    if (!I2C_ClockHigh()) return 0;
    if (SDA_READ() == GPIO_PIN_RESET) return 0;
    SDA_L();
    BusDelay();
    SCL_L();
    BusDelay();
    return 1;
}
static void I2C_Stop(void)
{
    SCL_L();
    SDA_L();
    BusDelay();
    I2C_ClockHigh();
    SDA_H();
    BusDelay();
}
static uint8_t I2C_WriteByte(uint8_t value)
{
    for (int i = 7; i >= 0; i--)
    {
        SCL_L();
        if (value & (1U << i)) SDA_H();
        else SDA_L();
        BusDelay();
        if (!I2C_ClockHigh()) return 0;
        SCL_L();
        BusDelay();
    }
    SDA_H();
    BusDelay();
    if (!I2C_ClockHigh()) return 0;
    uint8_t ack = (SDA_READ() == GPIO_PIN_RESET);
    SCL_L();
    BusDelay();
    return ack;
}
static uint8_t I2C_ReadByte(uint8_t *data, uint8_t ack)
{
    uint8_t value = 0;
    SDA_H();
    for (uint8_t i = 0; i < 8; i++)
    {
        SCL_L();
        BusDelay();
        if (!I2C_ClockHigh()) return 0;
        value <<= 1;
        if (SDA_READ() == GPIO_PIN_SET) value |= 1;
        SCL_L();
        BusDelay();
    }
    if (ack) SDA_L();
    else SDA_H();
    BusDelay();
    if (!I2C_ClockHigh()) return 0;
    SCL_L();
    SDA_H();
    BusDelay();
    *data = value;
    return 1;
}
static void Temperature_Test(void)
{
    uint8_t msb = 0, lsb = 0;
    i2c_timeout = 0;
    temp_stage = 1;
    if (!I2C_Start()) goto fail;
    temp_stage = 2;
    if (!I2C_WriteByte(temp_address << 1)) goto fail;
    temp_stage = 3;
    if (!I2C_WriteByte(0x00)) goto fail;
    temp_stage = 4;
    if (!I2C_Start()) goto fail;
    temp_stage = 5;
    if (!I2C_WriteByte((temp_address << 1) | 1)) goto fail;
    temp_stage = 6;
    if (!I2C_ReadByte(&msb, 1) ||
        !I2C_ReadByte(&lsb, 0)) goto fail;
    I2C_Stop();
    if (i2c_timeout) goto fail;
    uint16_t word = ((uint16_t)msb << 8) | lsb;
    if (word & 1U)
        temp_raw = (int16_t)(word & 0xFFF8U) / 8;
    else
        temp_raw = (int16_t)(word & 0xFFF0U) / 16;
    temp_c = temp_raw * 0.0625f;
    temp_f = temp_c * 1.8f + 32.0f;
    temp_ok = 1;
    temp_samples++;
    temp_last_hal_status = HAL_OK;
    temp_stage = 7;
    temp_scl = SCL_READ();
    temp_sda = SDA_READ();
    return;
fail:
    I2C_Stop();
    temp_ok = 0;
    temp_errors++;
    temp_last_hal_status = i2c_timeout ? HAL_TIMEOUT : HAL_ERROR;
    temp_scl = SCL_READ();
    temp_sda = SDA_READ();
}

/* Isolated bench integration. No automatic relay sequence.
 * Verify pin/net labels against your full-resolution schematic before flashing.
 * Enable HAL UART and SPI modules in the existing H562 Cube project.
 */
#define RELAY_LEFT       GPIO_PIN_0
#define RELAY_RIGHT      GPIO_PIN_4
#define RELAY_HAZARD     GPIO_PIN_2
#define RELAY_HORN       GPIO_PIN_3
#define RELAY_HEADLIGHT  GPIO_PIN_5
#define RELAY_COOLING    GPIO_PIN_6
#define RELAY_ALL (RELAY_LEFT|RELAY_RIGHT|RELAY_HAZARD|RELAY_HORN|RELAY_HEADLIGHT|RELAY_COOLING)
#define PI_DE_PIN GPIO_PIN_8 /* PC8, U9 RE_DE4 */
#define WHEEL_DE_PIN GPIO_PIN_4 /* PC4, U6 RE_DE1 */
#define SCREEN_DE_PIN GPIO_PIN_1 /* PA1, U7 RE_DE2 */
#define SPEED_DE_PIN GPIO_PIN_10 /* PB10, U14 RE_DE5 */
#define PTT_PIN GPIO_PIN_7 /* PB7, PTT_GPIO -> PC817 */
#ifndef HELIO_MOTOR_ASCII_RX
#define HELIO_MOTOR_ASCII_RX 0 /* provisional S,<mph> line input, NOT confirmed motor protocol */
#endif
#ifndef HELIO_MOTOR_BAUD
#define HELIO_MOTOR_BAUD 115200U
#endif
#define SPEED_SOURCE_TIMEOUT_MS 1500U
#define SCREEN_PERIOD_MS 250U
#define SCREEN_BAUD 115200U /* unchanged screen-board protocol */
#define WHEEL_UART_RETRY_MS 1000U
#define POWER_SETTLE_MS 250U
#define SCREEN_UART_RETRY_MS 1000U
#define COMM_BOOT_TEST_MS 5000U
#define IMU_PERIOD_MS 20U
#define IMU_RETRY_MS 250U
#define TEMP_PERIOD_MS 250U
#define HEARTBEAT_MS 100U
static UART_HandleTypeDef wheel_uart, screen_uart, pi_uart;
#ifndef HELIO_PI_ENABLE
#define HELIO_PI_ENABLE 1U /* 0 = isolated ECU/wheel/screen test */
#endif
#define PI_BAUD 115200U
/* CMSIS naming differs between STM32 device headers. */
#if defined(USART_CR1_RXNEIE_RXFNEIE)
#define PI_RX_IRQ_BIT USART_CR1_RXNEIE_RXFNEIE
#elif defined(USART_CR1_RXNEIE)
#define PI_RX_IRQ_BIT USART_CR1_RXNEIE
#else
#error "Missing USART receive interrupt bit"
#endif
#if defined(USART_ISR_RXNE_RXFNE)
#define PI_RX_READY_BIT USART_ISR_RXNE_RXFNE
#elif defined(USART_ISR_RXNE)
#define PI_RX_READY_BIT USART_ISR_RXNE
#else
#error "Missing USART receive-ready flag"
#endif
#define PI_RX_ERROR_BITS (UART_FLAG_PE|UART_FLAG_FE|UART_FLAG_NE|UART_FLAG_ORE)
#define PI_RX_CLEAR_BITS (UART_CLEAR_PEF|UART_CLEAR_FEF|UART_CLEAR_NEF|UART_CLEAR_OREF)
#if defined(USART_ISR_TXE_TXFNF)
#define PI_TX_READY_BIT USART_ISR_TXE_TXFNF
#elif defined(USART_ISR_TXE)
#define PI_TX_READY_BIT USART_ISR_TXE
#else
#error "Missing USART transmit-ready flag"
#endif
#define PI_RX_RING_SIZE 512U
#define PI_RX_RING_MASK (PI_RX_RING_SIZE-1U)
#define PI_IRQ_CREDIT 512U
#define PI_DRAIN_LIMIT 256U
#define PI_RETRY_MS 500U
#define PI_NO_REPLY_RESTART_MS 2500U
#define PI_TX_DEADLINE_MS 12U
#define PI_SPIN_LIMIT 1000000U
enum {
    PI_FAULT_NONE=0U, PI_FAULT_UART=1U, PI_FAULT_RING=2U,
    PI_FAULT_BUDGET=3U, PI_FAULT_UNEXPECTED=4U, PI_FAULT_TX=5U,
    PI_FAULT_SILENCE=6U
};
#define PI_REQ_LEN 58U
#define PI_QUEUE_REQ_LEN 104U
#define PI_REPLY_LEN 26U
#define PI_REPLY_EXT_LEN 32U
#define PI_RX_SIZE (PI_QUEUE_REQ_LEN+4U)
#define PI_TIMEOUT_MS 1000U
/* Single producer (USART6 IRQ), single consumer (foreground).
 * Natural aligned 16/32-bit indexes; producer publishes head last.
 * Foreground resets the queue only with USART6 IRQ disabled. */
static volatile uint8_t pi_rx_ring[PI_RX_RING_SIZE];
static volatile uint32_t pi_rx_ring_tick[PI_RX_RING_SIZE];
static volatile uint16_t pi_rx_head,pi_rx_tail,pi_irq_credit;
static uint8_t pi_rx_build[PI_RX_SIZE],pi_rx_packet[PI_RX_SIZE];
static uint8_t pi_rx_state,pi_rx_used,pi_rx_ready;
static volatile uint8_t pi_fault;
static uint32_t pi_rx_tick,pi_rx_byte_tick;
static uint32_t pi_last_start,pi_last_reply_ms;
static uint32_t pi_saved_cr1,pi_saved_cr2,pi_saved_cr3,pi_saved_brr,pi_saved_presc;
static uint8_t pi_config_saved;
static uint16_t pi_last_reply_seq;
static uint8_t pi_last_reply_valid,pi_last_reply_mppt;
volatile uint32_t pi_uart_ready,pi_uart_init_status,pi_rx_bytes,pi_rx_packets;
volatile uint32_t pi_crc_errors,pi_rx_errors,pi_tx_packets,pi_tx_errors,pi_link_ok;
volatile uint32_t pi_uart_irq_count,pi_uart_hw_errors,pi_uart_last_isr;
volatile uint32_t pi_uart_init_attempts,pi_uart_quarantines,pi_uart_last_tx_status;
volatile uint32_t pi_uart_last_fault,pi_uart_last_fault_ms,pi_uart_ring_overflows;
volatile uint32_t pi_uart_budget_trips,pi_uart_unexpected_irqs,pi_uart_silence_restarts;
volatile uint32_t pi_uart_ring_peak,pi_uart_last_rx_ms,pi_uart_last_reply_ms;
volatile uint32_t main_loop_stage; /* 1 wheel, 2 Pi, 3 IMU, 4 temp, 5 screen, 6 delay */
volatile uint32_t pi_music_mode,pi_music_back,pi_music_next;
volatile uint32_t pi_music_rewind,pi_music_forward,pi_music_pause;
volatile uint32_t pi_recommended_mph10=65535U,pi_batt_budget_w=65535U;
static uint8_t pi_track[49],pi_track_progress,pi_queue[49],pi_queue_valid;
static void Pi_UART_Start(void);
static void Pi_Service(void);
#if HELIO_MOTOR_ASCII_RX
static UART_HandleTypeDef motor_uart;
static uint8_t motor_byte;
static volatile uint8_t motor_fault, motor_ready, motor_used;
static volatile char motor_build[32],motor_line[32];
static volatile uint32_t motor_tick;
#endif
#define WHEEL_RING_SIZE 128U
#define WHEEL_RING_MASK (WHEEL_RING_SIZE-1U)
#define WHEEL_DRAIN_LIMIT 64U
#define WHEEL_IRQ_CREDIT 128U
static volatile uint8_t wheel_ring[WHEEL_RING_SIZE];
static volatile uint32_t wheel_ring_tick[WHEEL_RING_SIZE];
static volatile uint16_t wheel_head,wheel_tail,wheel_credit;
static volatile uint8_t wheel_fault;
volatile uint32_t wheel_uart_last_fault,wheel_uart_last_fault_ms,wheel_uart_quarantines;
volatile uint32_t wheel_uart_ring_overflows,wheel_uart_budget_trips,wheel_uart_unexpected_irqs;
volatile uint32_t wheel_uart_ring_peak;
typedef struct {uint32_t cr1,cr2,cr3,brr,presc;uint8_t valid;} PortConfig;
static PortConfig wheel_config,screen_config;
static volatile HelioRx wheel_rx;
static HelioControl control={.page=1U};
volatile uint32_t wheel_rx_packets,wheel_bad_frames,wheel_rx_errors,wheel_tx_packets,wheel_tx_errors;
/* Diagnostic only: raw RX before the packet parser, UART IRQ and last HAL error. */
volatile uint32_t wheel_uart_irq_count=0U, wheel_rx_bytes=0U, wheel_rx_start_bytes=0U;
volatile uint32_t wheel_last_rx_byte=0U, wheel_uart_last_error=0U;
volatile uint32_t wheel_bus_baud=HELIO_BAUD,screen_bus_baud=SCREEN_BAUD;
/* Passive raw capture before parsing, useful without a scope. */
volatile uint32_t wheel_rx_zero_bytes,wheel_rx_nonzero_bytes,wheel_rx_first_count;
volatile uint8_t wheel_rx_first[32];
volatile uint32_t wheel_link_ok,wheel_command_mask,wheel_applied_mask,wheel_last_rx_ms;
volatile uint32_t wheel_last_seq,wheel_imu_valid,screen_page_cmd=1U;
/* Startup/recovery diagnostics. USART1 must never block boot on an RX fault. */
volatile uint32_t main_startup_stage;
volatile uint32_t main_apb1_hz,main_apb2_hz,main_reset_flags;
volatile uint32_t screen_uart_ready,screen_uart_init_status,screen_uart_init_attempts;
volatile uint32_t screen_uart_restart_ms,screen_uart_last_hal_status;
volatile uint32_t wheel_uart_ready,wheel_uart_init_status,wheel_uart_arm_status;
volatile uint32_t wheel_uart_init_attempts,wheel_uart_restarts,wheel_uart_restart_ms;
volatile uint32_t wheel_uart_rx_state,wheel_uart_isr;
volatile int32_t wheel_roll_cd,wheel_pitch_cd,wheel_yaw_cd;
volatile uint32_t screen_tx_packets,screen_tx_errors,ptt_on;
volatile uint32_t motor_rx_packets,motor_bad_lines,motor_rx_errors;
volatile uint32_t main_speed_tenths,main_speed_valid,main_speed_last_ms;
/* Debug-only bench input. Default OFF; set to 1 only on isolated bench. */
volatile uint32_t bench_speed_enable=0U,bench_speed_tenths=358U;
static uint32_t temp_sample_ms;
static uint8_t temp_sample_seen;
void Error_Handler(void);
void Helio_Main_SetSpeedTenths(uint32_t mph_x10)
{
    if(mph_x10>3000U) {main_speed_valid=0;return;}
    main_speed_tenths=mph_x10;main_speed_last_ms=HAL_GetTick();main_speed_valid=1;
}
void Helio_Main_ClearSpeed(void) {main_speed_valid=0;}
static uint8_t Speed_Get(uint32_t now,uint16_t *speed)
{
    if(bench_speed_enable==1U && bench_speed_tenths<=3000U) {
        *speed=(uint16_t)bench_speed_tenths;return 1;
    }
    if(main_speed_valid && (uint32_t)(now-main_speed_last_ms)<SPEED_SOURCE_TIMEOUT_MS) {
        *speed=(uint16_t)main_speed_tenths;return 1;
    }
    main_speed_valid=0;*speed=0;return 0;
}
static void Output_Init(void)
{
    GPIO_InitTypeDef g={0};
    __HAL_RCC_GPIOE_CLK_ENABLE();__HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOE,RELAY_ALL,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB,PTT_PIN|SPEED_DE_PIN,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC,WHEEL_DE_PIN|PI_DE_PIN,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA,SCREEN_DE_PIN,GPIO_PIN_RESET);
    g.Mode=GPIO_MODE_OUTPUT_PP;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_LOW;
    g.Pin=RELAY_ALL;HAL_GPIO_Init(GPIOE,&g);
    g.Pin=PTT_PIN|SPEED_DE_PIN;HAL_GPIO_Init(GPIOB,&g);
    g.Pin=WHEEL_DE_PIN|PI_DE_PIN;HAL_GPIO_Init(GPIOC,&g);
    g.Pin=SCREEN_DE_PIN;HAL_GPIO_Init(GPIOA,&g);
}
static void Outputs_Apply(uint32_t now)
{
    Helio_Expire(&control,now);
    uint16_t logical=Helio_Outputs(&control,now), p=0;
    if(logical&1U) p|=RELAY_LEFT;
    if(logical&2U) p|=RELAY_RIGHT;
    if(logical&4U) p|=RELAY_HAZARD;
    if(logical&8U) p|=RELAY_HORN;
    if(logical&16U) p|=RELAY_HEADLIGHT;
    if(logical&512U) p|=RELAY_COOLING;
    /* One atomic GPIO write, no relay glitches between repeated snapshots. */
    GPIOE->BSRR=((uint32_t)(RELAY_ALL&~p)<<16)|p;
    ptt_on=(logical&32U)?1U:0U;
    HAL_GPIO_WritePin(GPIOB,PTT_PIN,ptt_on?GPIO_PIN_SET:GPIO_PIN_RESET);
    relay_mask=p;relay_on=(p!=0U);relay_number=0U;
    wheel_link_ok=control.active;wheel_applied_mask=control.state;
    screen_page_cmd=control.page;
    pi_music_mode=(control.active && (control.state&0x100U))?1U:0U;
    pi_music_back=control.music_back;pi_music_next=control.music_next;
    pi_music_rewind=control.music_rewind;pi_music_forward=control.music_forward;
    pi_music_pause=control.music_pause;
}
static HAL_StatusTypeDef UART_InitDirect(UART_HandleTypeDef *h,USART_TypeDef *instance,uint32_t baud,uint32_t mode)
{
    h->Instance=instance;h->Init.BaudRate=baud;h->Init.WordLength=UART_WORDLENGTH_8B;
    h->Init.StopBits=UART_STOPBITS_1;h->Init.Parity=UART_PARITY_NONE;
    h->Init.Mode=mode;h->Init.HwFlowCtl=UART_HWCONTROL_NONE;
    h->Init.OverSampling=UART_OVERSAMPLING_16;h->Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;
    h->Init.ClockPrescaler=UART_PRESCALER_DIV1;h->AdvancedInit.AdvFeatureInit=UART_ADVFEATURE_NO_INIT;
    /* GPIO and clocks configured here; avoid unrelated generated MSP setup. */
    h->Lock=HAL_UNLOCKED;h->gState=HAL_UART_STATE_READY;h->RxState=HAL_UART_STATE_READY;
    return HAL_UART_Init(h);
}
/* Capture the known-good HAL setup at boot. Runtime recovery restores only
 * the affected peripheral after its individual RCC reset. */
static void Port_Save(USART_TypeDef *u,PortConfig *c)
{
    c->cr1=u->CR1;c->cr2=u->CR2;c->cr3=u->CR3;c->brr=u->BRR;c->presc=u->PRESC;
    c->valid=1U;
}
static HAL_StatusTypeDef Port_Restore(USART_TypeDef *u,const PortConfig *c,uint32_t ack)
{
    u->CR1=c->cr1&~USART_CR1_UE;u->CR2=c->cr2;u->CR3=c->cr3;
    u->PRESC=c->presc;u->BRR=c->brr;u->CR1=c->cr1;
    uint32_t start=HAL_GetTick();
    for(uint32_t i=0;i<PI_SPIN_LIMIT;i++) {
        if((u->ISR&ack)==ack) return HAL_OK;
        if((uint32_t)(HAL_GetTick()-start)>=5U) break;
    }
    return HAL_TIMEOUT;
}
static uint8_t Port_Age(uint32_t start,uint32_t age)
{
    for(uint32_t i=0;i<PI_SPIN_LIMIT;i++)
        if((uint32_t)(HAL_GetTick()-start)>=age) return 1U;
    return 0U;
}
static uint8_t Port_Wait(USART_TypeDef *u,uint32_t flag,uint32_t start,
                         uint32_t deadline,uint32_t *credit)
{
    while(*credit) {
        --*credit;
        if((uint32_t)(HAL_GetTick()-start)>=deadline) return 0U;
        if(u->ISR&flag) return 1U;
    }
    return 0U;
}
/* Caller owns DE and, for bidirectional ports, has disabled RX IRQ.
 * Finite whole-frame deadline and iteration budget even if tick stalls. */
static HAL_StatusTypeDef Port_Tx(USART_TypeDef *u,const uint8_t *p,uint16_t n,uint32_t deadline)
{
    if(!Port_Age(HAL_GetTick(),1U)) return HAL_TIMEOUT;
    uint32_t start=HAL_GetTick(),credit=PI_SPIN_LIMIT;
    u->ICR=USART_ICR_TCCF;
    for(uint16_t i=0;i<n;i++) {
        if(!Port_Wait(u,PI_TX_READY_BIT,start,deadline,&credit)) return HAL_TIMEOUT;
        u->TDR=p[i];
    }
    return Port_Wait(u,USART_ISR_TC,start,deadline,&credit)?HAL_OK:HAL_TIMEOUT;
}
static void Wheel_RxDisable(void)
{
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    USART1->CR1&=~PI_RX_IRQ_BIT;
    USART1->CR3&=~USART_CR3_EIE;
}
static void Wheel_Quarantine(uint32_t reason)
{
    Wheel_RxDisable();
    if(!wheel_fault) {
        wheel_uart_last_fault=reason;wheel_uart_last_fault_ms=HAL_GetTick();
        wheel_uart_quarantines++;wheel_fault=1U;wheel_uart_ready=0U;
    }
}
static void Wheel_RxPrepare(void)
{
    wheel_rx.used=wheel_rx.ready=0U;
    wheel_head=wheel_tail=0U;wheel_credit=WHEEL_IRQ_CREDIT;
    USART1->RQR=UART_RXDATA_FLUSH_REQUEST;USART1->ICR=PI_RX_CLEAR_BITS;
    HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
    USART1->CR3|=USART_CR3_EIE;USART1->CR1|=PI_RX_IRQ_BIT;
}
static uint8_t Wheel_RetryDue(uint32_t now)
{
    return !control.active &&
           (uint32_t)(now-wheel_last_rx_ms)>=WHEEL_UART_RETRY_MS &&
           (uint32_t)(now-wheel_uart_restart_ms)>=WHEEL_UART_RETRY_MS;
}
static void Wheel_UART_Start(void)
{
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    wheel_uart_ready=0U;
    HAL_GPIO_WritePin(GPIOC,WHEEL_DE_PIN,GPIO_PIN_RESET);
    if(wheel_uart_init_attempts) wheel_uart_restarts++;
    wheel_uart_init_attempts++;
    wheel_uart_restart_ms=HAL_GetTick();
    wheel_fault=0U;wheel_rx.used=wheel_rx.ready=0U;
    wheel_uart_arm_status=0xFFFFFFFFU;
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART1_FORCE_RESET();
    __HAL_RCC_USART1_RELEASE_RESET();
    if(!wheel_config.valid) {
        memset(&wheel_uart,0,sizeof wheel_uart);
        wheel_uart_init_status=UART_InitDirect(&wheel_uart,USART1,HELIO_BAUD,UART_MODE_TX_RX);
        if(wheel_uart_init_status==HAL_OK) Port_Save(USART1,&wheel_config);
    } else wheel_uart_init_status=Port_Restore(USART1,&wheel_config,USART_ISR_TEACK|USART_ISR_REACK);
    if(wheel_uart_init_status!=HAL_OK) return;
    HAL_NVIC_SetPriority(USART1_IRQn,1U,0U);
    Wheel_RxPrepare();wheel_uart_arm_status=HAL_OK;wheel_uart_ready=1U;
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}
/* Screen port is transmit-only: no receive IRQ nor dependency on screen health.
 * Its TX counter proves bytes left the MCU, not that the screen received them. */
static void Screen_UART_Start(void)
{
    HAL_NVIC_DisableIRQ(USART2_IRQn);
    screen_uart_ready=0U;
    HAL_GPIO_WritePin(GPIOA,SCREEN_DE_PIN,GPIO_PIN_RESET);
    screen_uart_init_attempts++;
    screen_uart_restart_ms=HAL_GetTick();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART2_FORCE_RESET();
    __HAL_RCC_USART2_RELEASE_RESET();
    if(!screen_config.valid) {
        memset(&screen_uart,0,sizeof screen_uart);
        screen_uart_init_status=UART_InitDirect(&screen_uart,USART2,SCREEN_BAUD,UART_MODE_TX);
        if(screen_uart_init_status==HAL_OK) Port_Save(USART2,&screen_config);
    } else screen_uart_init_status=Port_Restore(USART2,&screen_config,USART_ISR_TEACK);
    screen_uart_ready=(screen_uart_init_status==HAL_OK);
}
static void Links_Init(void)
{
    GPIO_InitTypeDef g={0};
    __HAL_RCC_USART1_CLK_ENABLE();__HAL_RCC_USART2_CLK_ENABLE();
#if defined(RCC_USART1CLKSOURCE_PCLK2) && defined(__HAL_RCC_USART1_CONFIG)
    __HAL_RCC_USART1_CONFIG(RCC_USART1CLKSOURCE_PCLK2);
#endif
#if defined(RCC_USART2CLKSOURCE_PCLK1) && defined(__HAL_RCC_USART2_CONFIG)
    __HAL_RCC_USART2_CONFIG(RCC_USART2CLKSOURCE_PCLK1);
#endif
    g.Mode=GPIO_MODE_AF_PP;g.Pull=GPIO_PULLUP;g.Speed=GPIO_SPEED_FREQ_HIGH;
    g.Pin=GPIO_PIN_9|GPIO_PIN_10;g.Alternate=GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA,&g);
    g.Pin=GPIO_PIN_2;g.Alternate=GPIO_AF7_USART2;HAL_GPIO_Init(GPIOA,&g);
    Screen_UART_Start();
    Wheel_UART_Start();
    if(HELIO_PI_ENABLE) Pi_UART_Start();
#if HELIO_MOTOR_ASCII_RX
    __HAL_RCC_UART5_CLK_ENABLE();
#if defined(RCC_UART5CLKSOURCE_PCLK1) && defined(__HAL_RCC_UART5_CONFIG)
    __HAL_RCC_UART5_CONFIG(RCC_UART5CLKSOURCE_PCLK1);
#endif
    g.Pin=GPIO_PIN_5;g.Alternate=GPIO_AF14_UART5;HAL_GPIO_Init(GPIOB,&g);
    /* U14 is permanently in receive mode until real motor protocol is known. */
    if(UART_InitDirect(&motor_uart,UART5,HELIO_MOTOR_BAUD,UART_MODE_RX)!=HAL_OK) Error_Handler();
    HAL_NVIC_SetPriority(UART5_IRQn,2U,0U);HAL_NVIC_EnableIRQ(UART5_IRQn);
    if(HAL_UART_Receive_IT(&motor_uart,&motor_byte,1U)!=HAL_OK) motor_fault=1U;
#endif
}
/* If Cube already defines these vectors, define HELIO_EXTERNAL_IRQ_HANDLERS
 * and call these hooks from the corresponding generated ISR instead. */
void Helio_Wheel_UART_IRQHandler(void)
{
    wheel_uart_irq_count++;
    if(!wheel_uart_ready||wheel_fault) {HAL_NVIC_DisableIRQ(USART1_IRQn);return;}
    if(!wheel_credit) {wheel_uart_budget_trips++;Wheel_Quarantine(PI_FAULT_BUDGET);return;}
    wheel_credit--;
    uint32_t status=USART1->ISR;
    wheel_uart_isr=status;
    if(status&PI_RX_ERROR_BITS) {
        if(status&PI_RX_READY_BIT) (void)USART1->RDR;
        USART1->ICR=PI_RX_CLEAR_BITS;
        wheel_uart_last_error=status&PI_RX_ERROR_BITS;wheel_rx_errors++;
        Wheel_Quarantine(PI_FAULT_UART);return;
    }
    if(!(status&PI_RX_READY_BIT)) {
        wheel_uart_unexpected_irqs++;Wheel_Quarantine(PI_FAULT_UNEXPECTED);return;
    }
    uint8_t byte=(uint8_t)USART1->RDR;
    wheel_rx_bytes++;wheel_last_rx_byte=byte;
    if(!byte) wheel_rx_zero_bytes++;else wheel_rx_nonzero_bytes++;
    if(wheel_rx_first_count<sizeof wheel_rx_first)
        wheel_rx_first[wheel_rx_first_count++]=byte;
    if(byte=='@') wheel_rx_start_bytes++;
    uint16_t head=wheel_head,next=(uint16_t)((head+1U)&WHEEL_RING_MASK),tail=wheel_tail;
    if(next==tail) {wheel_uart_ring_overflows++;Wheel_Quarantine(PI_FAULT_RING);return;}
    wheel_ring[head]=byte;wheel_ring_tick[head]=HAL_GetTick();wheel_head=next;
    uint32_t depth=(next-tail)&WHEEL_RING_MASK;
    if(depth>wheel_uart_ring_peak) wheel_uart_ring_peak=depth;
}
static void Wheel_DrainRx(void)
{
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    if(wheel_fault||!wheel_uart_ready) return;
    wheel_credit=WHEEL_IRQ_CREDIT;HAL_NVIC_EnableIRQ(USART1_IRQn);
    for(unsigned i=0;i<WHEEL_DRAIN_LIMIT&&!wheel_rx.ready&&!wheel_fault;i++) {
        uint16_t tail=wheel_tail;
        if(tail==wheel_head) break;
        uint8_t byte=wheel_ring[tail];uint32_t tick=wheel_ring_tick[tail];
        wheel_tail=(uint16_t)((tail+1U)&WHEEL_RING_MASK);
        if(Helio_Feed(&wheel_rx,byte,tick)>=2U) wheel_bad_frames++;
    }
}
#if HELIO_MOTOR_ASCII_RX
void Helio_Motor_UART_IRQHandler(void) {HAL_UART_IRQHandler(&motor_uart);}
#endif
#ifndef HELIO_EXTERNAL_IRQ_HANDLERS
void USART1_IRQHandler(void) {Helio_Wheel_UART_IRQHandler();}
#if HELIO_MOTOR_ASCII_RX
void UART5_IRQHandler(void) {Helio_Motor_UART_IRQHandler();}
#endif
#endif
/* USART6 is independent of the wheel and screen ports. The IRQ only
 * records one byte/time, or disables its OWN interrupt on a fault.
 * There is no packet parser, CRC, memory copy loop, HAL UART callback,
 * transmit, or interrupt re-arm inside this handler. */
static void Pi_Feed(uint8_t b,uint32_t now);
static void Pi_RxDisable(void)
{
    HAL_NVIC_DisableIRQ(USART6_IRQn);
    USART6->CR1 &= ~PI_RX_IRQ_BIT;
    USART6->CR3 &= ~USART_CR3_EIE;
}
static void Pi_Quarantine(uint32_t reason)
{
    /* Also called in IRQ context. Never touch other UARTs or outputs. */
    Pi_RxDisable();
    if(!pi_fault) {
        pi_uart_last_fault=reason;
        pi_uart_last_fault_ms=HAL_GetTick();
        pi_uart_quarantines++;
        pi_fault=1U;pi_uart_ready=0U;
    }
}
static void Pi_RxPrepare(void)
{
    /* Caller holds USART6 IRQ disabled. */
    pi_rx_state=pi_rx_used=pi_rx_ready=0U;
    pi_rx_head=pi_rx_tail=0U;
    pi_irq_credit=PI_IRQ_CREDIT;
    USART6->RQR=UART_RXDATA_FLUSH_REQUEST;
    USART6->ICR=PI_RX_CLEAR_BITS;
    HAL_NVIC_ClearPendingIRQ(USART6_IRQn);
    USART6->CR3 |= USART_CR3_EIE;
    USART6->CR1 |= PI_RX_IRQ_BIT;
}
void Helio_Pi_UART_IRQHandler(void)
{
    pi_uart_irq_count++;
    if(!pi_uart_ready || pi_fault) {
        HAL_NVIC_DisableIRQ(USART6_IRQn);
        return;
    }
    if(!pi_irq_credit) {
        pi_uart_budget_trips++;
        Pi_Quarantine(PI_FAULT_BUDGET);
        return;
    }
    pi_irq_credit--;
    uint32_t status=USART6->ISR;
    pi_uart_last_isr=status;
    if(status & PI_RX_ERROR_BITS) {
        if(status & PI_RX_READY_BIT) (void)USART6->RDR;
        USART6->ICR=PI_RX_CLEAR_BITS;
        pi_rx_errors++;pi_uart_hw_errors++;
        /* A corrupt stream cannot starve the other ports. Drop the
         * candidate and restart only this UART after the cooldown. */
        Pi_Quarantine(PI_FAULT_UART);
        return;
    }
    if(!(status & PI_RX_READY_BIT)) {
        pi_uart_unexpected_irqs++;
        Pi_Quarantine(PI_FAULT_UNEXPECTED);
        return;
    }
    uint8_t byte=(uint8_t)USART6->RDR;
    uint32_t now=HAL_GetTick();
    pi_rx_bytes++;
    pi_uart_last_rx_ms=now;
    uint16_t head=pi_rx_head;
    uint16_t next=(uint16_t)((head+1U)&PI_RX_RING_MASK);
    uint16_t tail=pi_rx_tail;
    if(next==tail) {
        pi_uart_ring_overflows++;
        Pi_Quarantine(PI_FAULT_RING);
        return;
    }
    pi_rx_ring[head]=byte;
    pi_rx_ring_tick[head]=now;
    pi_rx_head=next;
    uint32_t depth=(next-tail)&PI_RX_RING_MASK;
    if(depth>pi_uart_ring_peak) pi_uart_ring_peak=depth;
}
#ifndef HELIO_EXTERNAL_PI_IRQ_HANDLER
void USART6_IRQHandler(void) {Helio_Pi_UART_IRQHandler();}
#endif
/* Replenish IRQ budget once per foreground pass; never globally mask
 * interrupts. Drain bounded work, stop when a candidate is complete. */
static void Pi_DrainRx(void)
{
    HAL_NVIC_DisableIRQ(USART6_IRQn);
    if(pi_fault || !pi_uart_ready) return;
    pi_irq_credit=PI_IRQ_CREDIT;
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    for(unsigned i=0;i<PI_DRAIN_LIMIT && !pi_rx_ready && !pi_fault;i++) {
        uint16_t tail=pi_rx_tail;
        if(tail==pi_rx_head) break;
        uint8_t b=pi_rx_ring[tail];
        uint32_t tick=pi_rx_ring_tick[tail];
        pi_rx_tail=(uint16_t)((tail+1U)&PI_RX_RING_MASK);
        Pi_Feed(b,tick);
    }
}
/* Two bounded request sizes; all parsing is in foreground. */
static void Pi_Feed(uint8_t b,uint32_t now)
{
    if(pi_rx_state && (uint32_t)(now-pi_rx_byte_tick)>30U) pi_rx_state=0U;
    pi_rx_byte_tick=now;
    switch(pi_rx_state) {
    case 0: if(b==0xA5U) pi_rx_state=1U;break;
    case 1: pi_rx_state=b==0x5AU?2U:(b==0xA5U?1U:0U);break;
    case 2:
        if(b==0x40U) {pi_rx_build[0]=b;pi_rx_state=3U;}
        else pi_rx_state=b==0xA5U?1U:0U;
        break;
    case 3:
        if(b==PI_REQ_LEN||b==PI_QUEUE_REQ_LEN) {pi_rx_build[1]=b;pi_rx_used=2U;pi_rx_state=4U;}
        else pi_rx_state=b==0xA5U?1U:0U;
        break;
    case 4:
        if(pi_rx_used>=PI_RX_SIZE) {
            pi_rx_state=pi_rx_used=0U;pi_rx_errors++;break;
        }
        pi_rx_build[pi_rx_used++]=b;
        if(pi_rx_used==(unsigned)pi_rx_build[1]+4U) {
            pi_rx_state=0U;
            if(pi_rx_ready) {pi_rx_errors++;break;}
            for(unsigned i=0;i<pi_rx_used;i++) pi_rx_packet[i]=pi_rx_build[i];
            pi_rx_tick=now;pi_rx_ready=1U;
        }
        break;
    default: pi_rx_state=0U;break;
    }
}
/* The unimplemented motor adapter remains disabled by default. USART1
 * and USART6 never enter HAL receive callbacks. */
#if HELIO_MOTOR_ASCII_RX
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if(h==&motor_uart) {
        if(motor_fault) return;
        uint8_t b=motor_byte;
        /* Only a leading S can start a candidate. Discard oversized/binary data. */
        if(b=='S' && !motor_used) {motor_used=1;motor_build[0]='S';}
        else if(b=='\r') {}
        else if(b=='\n') {
            if(motor_used && !motor_ready) {
                for(unsigned i=0;i<motor_used;i++) motor_line[i]=motor_build[i];
                motor_line[motor_used]='\0';motor_tick=HAL_GetTick();motor_ready=1;
            } else if(motor_used) motor_bad_lines++;
            motor_used=0;
        } else if(motor_used) {
            if(b<32U || b>126U || motor_used>=sizeof motor_build-1U) {motor_used=0;motor_bad_lines++;}
            else motor_build[motor_used++]=(char)b;
        }
        if(HAL_UART_Receive_IT(h,&motor_byte,1U)!=HAL_OK) motor_fault=1;
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if(h==&motor_uart) {motor_rx_errors++;motor_fault=1;}
}
#endif
static void Pi_UART_Start(void)
{
    GPIO_InitTypeDef g={0};
    HAL_NVIC_DisableIRQ(USART6_IRQn);
    pi_uart_ready=0U;pi_last_start=HAL_GetTick();pi_last_reply_valid=0U;
    pi_uart_init_attempts++;
    HAL_GPIO_WritePin(GPIOC,PI_DE_PIN,GPIO_PIN_RESET);
    pi_fault=0U;pi_rx_state=pi_rx_used=pi_rx_ready=0U;
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_USART6_CLK_ENABLE();
#if defined(RCC_USART6CLKSOURCE_PCLK1) && defined(__HAL_RCC_USART6_CONFIG)
    __HAL_RCC_USART6_CONFIG(RCC_USART6CLKSOURCE_PCLK1);
#elif defined(RCC_USART6CLKSOURCE_PCLK2) && defined(__HAL_RCC_USART6_CONFIG)
    __HAL_RCC_USART6_CONFIG(RCC_USART6CLKSOURCE_PCLK2);
#endif
    __HAL_RCC_USART6_FORCE_RESET();__HAL_RCC_USART6_RELEASE_RESET();
    g.Pin=GPIO_PIN_6|GPIO_PIN_7;g.Mode=GPIO_MODE_AF_PP;
    g.Pull=GPIO_PULLUP;g.Speed=GPIO_SPEED_FREQ_HIGH;g.Alternate=GPIO_AF7_USART6;
    HAL_GPIO_Init(GPIOC,&g);
    if(!pi_config_saved) {
        /* Retain the known-good Cube/HAL setup at cold boot. Capture
         * registers BEFORE enabling any receive interrupt. */
        memset(&pi_uart,0,sizeof pi_uart);
        pi_uart_init_status=UART_InitDirect(&pi_uart,USART6,PI_BAUD,UART_MODE_TX_RX);
        if(pi_uart_init_status!=HAL_OK) return;
        pi_saved_cr1=USART6->CR1;
        pi_saved_cr2=USART6->CR2;
        pi_saved_cr3=USART6->CR3;
        pi_saved_brr=USART6->BRR;
        pi_saved_presc=USART6->PRESC;
        pi_config_saved=1U;
    } else {
        /* Reset just USART6 and restore its known working configuration.
         * UE remains clear until all configuration registers are written. */
        USART6->CR1=pi_saved_cr1 & ~USART_CR1_UE;
        USART6->CR2=pi_saved_cr2;
        USART6->CR3=pi_saved_cr3;
        USART6->PRESC=pi_saved_presc;
        USART6->BRR=pi_saved_brr;
        USART6->CR1=pi_saved_cr1;
        uint32_t started=HAL_GetTick();
        uint8_t acknowledged=0U;
        for(uint32_t spin=0;spin<PI_SPIN_LIMIT;spin++) {
            if((USART6->ISR&(USART_ISR_TEACK|USART_ISR_REACK))==
                              (USART_ISR_TEACK|USART_ISR_REACK)) {
                acknowledged=1U;break;
            }
            if((uint32_t)(HAL_GetTick()-started)>=5U) break;
        }
        pi_uart_init_status=acknowledged?HAL_OK:HAL_TIMEOUT;
        if(!acknowledged) return;
    }
    HAL_NVIC_SetPriority(USART6_IRQn,2U,0U);
    Pi_RxPrepare();
    pi_uart_ready=1U;
    HAL_NVIC_EnableIRQ(USART6_IRQn);
}
#if HELIO_MOTOR_ASCII_RX
static uint8_t RecoverRx(UART_HandleTypeDef *h,uint8_t *byte)
{
    HAL_StatusTypeDef s=HAL_UART_AbortReceive(h);
    if(s==HAL_OK) s=HAL_UART_Receive_IT(h,byte,1U);
    return s==HAL_OK;
}
/* Strict temporary ASCII adapter; replace with documented motor decoder. */
static uint8_t Motor_Parse(const char *p,uint32_t *v)
{
    if(strncmp(p,"S,",2)==0) p+=2;
    else if(strncmp(p,"SPD,",4)==0) p+=4;
    else if(strncmp(p,"SPEED,",6)==0) p+=6;
    else return 0;
    if(*p<'0'||*p>'9') return 0;
    uint32_t n=0,d=0;
    while(*p>='0'&&*p<='9') {n=n*10U+(uint32_t)(*p++-'0'); if(n>300U) return 0;}
    if(*p=='.') {p++;if(*p<'0'||*p>'9') return 0;d=(uint32_t)(*p++-'0');}
    if(*p || n*10U+d>3000U) return 0;
    *v=n*10U+d;return 1;
}
static void Motor_Service(void)
{
    if(motor_fault) {
        uint32_t irq=__get_PRIMASK();__disable_irq();
        motor_used=motor_ready=0;motor_fault=0;
        if(!RecoverRx(&motor_uart,&motor_byte)) {motor_fault=1;motor_rx_errors++;}
        if(!irq) __enable_irq();
        main_speed_valid=0;return;
    }
    char line[32];uint8_t have=0;uint32_t tick=0;
    uint32_t irq=__get_PRIMASK();__disable_irq();
    if(motor_ready) {for(unsigned i=0;i<sizeof line;i++)line[i]=motor_line[i];tick=motor_tick;motor_ready=0;have=1;}
    if(!irq) __enable_irq();
    if(have) {
        uint32_t v;
        if((uint32_t)(HAL_GetTick()-tick)<SPEED_SOURCE_TIMEOUT_MS && Motor_Parse(line,&v)) {
            Helio_Main_SetSpeedTenths(v);main_speed_last_ms=tick;motor_rx_packets++;
        } else motor_bad_lines++;
    }
}
#endif
static void Wheel_Reply(const HelioFrame *request,uint32_t received)
{
    if((uint32_t)(HAL_GetTick()-received)>=HELIO_REPLY_MAX_AGE_MS) return;
    /* At least 2 ms turnaround from the final received byte; no unsolicited TX. */
    if(!Port_Age(received,2U)) {Wheel_Quarantine(PI_FAULT_TX);return;}
    if((uint32_t)(HAL_GetTick()-received)>=HELIO_REPLY_MAX_AGE_MS) return;
    uint32_t now=HAL_GetTick();
    HelioFrame r={.seq=request->seq,.mask=control.state,.z=control.page,
                  .back=request->back,.next=request->next};
    if(Speed_Get(now,&r.x)) r.flags|=1U;
    if(temp_ok && temp_sample_seen && (uint32_t)(now-temp_sample_ms)<1000U) {
        r.flags|=2U;r.y=(uint16_t)(int16_t)(temp_c*100.0f);
    }
    if(imu_ok) r.flags|=4U;
    char line[HELIO_FRAME_LEN+1U];Helio_Encode(line,'M',&r);
    Wheel_RxDisable();
    if(wheel_fault) return;
    HAL_GPIO_WritePin(GPIOC,WHEEL_DE_PIN,GPIO_PIN_SET);
    HAL_StatusTypeDef st=Port_Tx(USART1,(const uint8_t *)line,HELIO_FRAME_LEN,HELIO_TX_TIMEOUT_MS);
    HAL_GPIO_WritePin(GPIOC,WHEEL_DE_PIN,GPIO_PIN_RESET);
    if(st==HAL_OK) {
        wheel_tx_packets++;Wheel_RxPrepare();HAL_NVIC_EnableIRQ(USART1_IRQn);
    } else {
        wheel_tx_errors++;Wheel_Quarantine(PI_FAULT_TX);
    }
}
static void Wheel_FailControl(uint32_t now)
{
    /* Existing fail-off policy: no stale commands after a fault.
     * Horn and PTT must be re-armed on release after reconnect. */
    control.active=0;control.state=0;control.armed=0;control.counter_seen=0;
    Outputs_Apply(now);
}
static void Control_Service(void)
{
    Outputs_Apply(HAL_GetTick());
#if HELIO_MOTOR_ASCII_RX
    Motor_Service();
#endif
    uint32_t now=HAL_GetTick();
    if(wheel_fault) {
        Wheel_FailControl(now);
        if((uint32_t)(now-wheel_uart_last_fault_ms)>=WHEEL_UART_RETRY_MS)
            Wheel_UART_Start();
        return;
    }
    if(!wheel_uart_ready) {
        if((uint32_t)(now-wheel_uart_restart_ms)>=WHEEL_UART_RETRY_MS)
            Wheel_UART_Start();
        return;
    }
    wheel_uart_rx_state=(USART1->CR1&PI_RX_IRQ_BIT)?1U:0U; /* raw RX enabled */
    wheel_uart_isr=USART1->ISR;
    Wheel_DrainRx();
    if(wheel_fault) {Wheel_FailControl(HAL_GetTick());return;}
    char line[HELIO_FRAME_LEN];uint32_t received;
    uint8_t have=Helio_Take(&wheel_rx,line,&received);
    if(!have) {
        if(Wheel_RetryDue(now)) Wheel_UART_Start();
        return;
    }
    HelioFrame f;
    if(!Helio_Decode(line,'W',&f) || (uint32_t)(HAL_GetTick()-received)>=HELIO_REPLY_MAX_AGE_MS) {
        wheel_bad_frames++;
        if(Wheel_RetryDue(HAL_GetTick())) Wheel_UART_Start();
        return;
    }
    Helio_Accept(&control,&f,received);
    wheel_rx_packets++;wheel_last_rx_ms=received;wheel_last_seq=f.seq;
    wheel_command_mask=f.mask;wheel_imu_valid=f.flags&1U;
    wheel_roll_cd=Helio_Signed16(f.x);wheel_pitch_cd=Helio_Signed16(f.y);wheel_yaw_cd=Helio_Signed16(f.z);
    Outputs_Apply(HAL_GetTick());Wheel_Reply(&f,received);
    if(wheel_fault) Wheel_FailControl(HAL_GetTick());
}
/* Screen board 1113 binary protocol; screen is receive-only.
 * A5 5A ID LEN PAYLOAD CRC-8 (poly 0x07, init 0, over ID/LEN/payload).
 * Hooks receive validated source data, never steering wheel attitude.
 */
typedef struct {uint8_t valid;uint32_t tick;uint16_t v[6];} ScreenData;
static ScreenData attitude,mppt,pi_result,pi_alive;
static void Screen_Stamp(ScreenData *p) {p->tick=HAL_GetTick();p->valid=1;}
static uint8_t Screen_Fresh(const ScreenData *p,uint32_t now,uint32_t time)
{return p->valid&&(uint32_t)(now-p->tick)<time;}
void Helio_Screen_SetAttitude(int16_t roll10,int16_t pitch10,int16_t yaw10,
                             int16_t gx10,int16_t gy10,int16_t gz10)
{
    if(roll10 < -1800 || roll10 > 1800 || pitch10 < -900 || pitch10 > 900 ||
       yaw10 < -3600 || yaw10 > 3600) {attitude.valid=0;return;}
    attitude.v[0]=(uint16_t)roll10;attitude.v[1]=(uint16_t)pitch10;attitude.v[2]=(uint16_t)yaw10;
    attitude.v[3]=(uint16_t)gx10;attitude.v[4]=(uint16_t)gy10;attitude.v[5]=(uint16_t)gz10;
    Screen_Stamp(&attitude);
}
/* Main-board LSM6DSL attitude for display only. Quaternion gyro integration
 * with gravity correction (no magnetometer). Sensor X/Y/Z are assumed to
 * match vehicle forward/left/up; verify signs and mounting on the bench.
 * Bias constants (degrees/s) can be adjusted from stationary measurements.
 */
#ifndef IMU_GX_BIAS_DPS
#define IMU_GX_BIAS_DPS 0.0f
#endif
#ifndef IMU_GY_BIAS_DPS
#define IMU_GY_BIAS_DPS 0.0f
#endif
#ifndef IMU_GZ_BIAS_DPS
#define IMU_GZ_BIAS_DPS 0.0f
#endif
#define IMU_RAD_PER_DEG 0.0174532925199433f
#define IMU_DEG_PER_RAD 57.2957795130823f
#define IMU_GRAVITY_GAIN 2.0f
static float imu_qw=1.0f, imu_qx, imu_qy, imu_qz;
static uint32_t imu_filter_tick;
static uint8_t imu_filter_started;
volatile uint32_t imu_attitude_valid, imu_attitude_updates, imu_accel_used;
volatile float imu_roll_deg, imu_pitch_deg, imu_yaw_deg;
static float IMU_Clamp(float x,float low,float high)
{
    return x<low ? low : (x>high ? high : x);
}
static int16_t IMU_X10(float x)
{
    float t=x*10.0f;
    return (int16_t)(t>=0.0f ? t+0.5f : t-0.5f);
}
static void IMU_InvalidateAttitude(void)
{
    imu_filter_started=0U;
    imu_attitude_valid=0U;
    imu_accel_used=0U;
    attitude.valid=0U; /* stop sending stale data */
}
static void IMU_UpdateAttitude(uint32_t now)
{
    float ax=imu_ax_g, ay=imu_ay_g, az=imu_az_g;
    float gx=imu_gx_dps-IMU_GX_BIAS_DPS;
    float gy=imu_gy_dps-IMU_GY_BIAS_DPS;
    float gz=imu_gz_dps-IMU_GZ_BIAS_DPS;
    float a2=ax*ax+ay*ay+az*az;
    uint8_t gravity_ok=(a2>=0.85f*0.85f && a2<=1.15f*1.15f);
    uint32_t elapsed=now-imu_filter_tick;
    if(!imu_filter_started || elapsed>200U) {
        IMU_InvalidateAttitude();
        if(!gravity_ok) return; /* wait for a plausible gravity vector */
        float r=atan2f(ay,az);
        float p=atan2f(-ax,sqrtf(ay*ay+az*az));
        float cr=cosf(r*0.5f),sr=sinf(r*0.5f);
        float cp=cosf(p*0.5f),sp=sinf(p*0.5f);
        /* Set relative yaw to zero when the filter starts/restarts. */
        imu_qw=cr*cp;imu_qx=sr*cp;imu_qy=cr*sp;imu_qz=-sr*sp;
        imu_filter_started=1U;
        imu_accel_used=1U;
    } else if(elapsed) {
        float w=imu_qw,x=imu_qx,y=imu_qy,z=imu_qz;
        float wx=gx*IMU_RAD_PER_DEG,wy=gy*IMU_RAD_PER_DEG,wz=gz*IMU_RAD_PER_DEG;
        imu_accel_used=gravity_ok;
        if(gravity_ok) {
            float inv=1.0f/sqrtf(a2);
            ax*=inv;ay*=inv;az*=inv;
            /* Expected gravity in sensor coordinates, then measured x expected. */
            float vx=2.0f*(x*z-w*y),vy=2.0f*(w*x+y*z);
            float vz=w*w-x*x-y*y+z*z;
            wx+=IMU_GRAVITY_GAIN*(ay*vz-az*vy);
            wy+=IMU_GRAVITY_GAIN*(az*vx-ax*vz);
            wz+=IMU_GRAVITY_GAIN*(ax*vy-ay*vx);
        }
        float h=0.0005f*(float)elapsed;
        imu_qw=w+h*(-x*wx-y*wy-z*wz);
        imu_qx=x+h*( w*wx+y*wz-z*wy);
        imu_qy=y+h*( w*wy-x*wz+z*wx);
        imu_qz=z+h*( w*wz+x*wy-y*wx);
        float n=sqrtf(imu_qw*imu_qw+imu_qx*imu_qx+imu_qy*imu_qy+imu_qz*imu_qz);
        if(!(n>0.0f)) {IMU_InvalidateAttitude();return;}
        imu_qw/=n;imu_qx/=n;imu_qy/=n;imu_qz/=n;
    }
    imu_filter_tick=now;
    float w=imu_qw,x=imu_qx,y=imu_qy,z=imu_qz;
    float r=atan2f(2.0f*(w*x+y*z),1.0f-2.0f*(x*x+y*y))*IMU_DEG_PER_RAD;
    float p=asinf(IMU_Clamp(2.0f*(w*y-z*x),-1.0f,1.0f))*IMU_DEG_PER_RAD;
    float yaw=atan2f(2.0f*(w*z+x*y),1.0f-2.0f*(y*y+z*z))*IMU_DEG_PER_RAD;
    imu_roll_deg=r;imu_pitch_deg=p;imu_yaw_deg=yaw;
    /* Existing screen packet 0x11: 6 signed little-endian int16, scale x10. */
    Helio_Screen_SetAttitude(IMU_X10(r),IMU_X10(p),IMU_X10(yaw),
                            IMU_X10(gx),IMU_X10(gy),IMU_X10(gz));
    imu_attitude_valid=attitude.valid;
    if(imu_attitude_valid) imu_attitude_updates++;
}

void Helio_Screen_SetMppt(uint16_t battery_cv,uint16_t solar_w,uint16_t pv_cv,uint16_t pv_ca)
{
    if(!battery_cv || battery_cv>10000U) {mppt.valid=0;return;}
    mppt.v[0]=battery_cv;mppt.v[1]=solar_w;mppt.v[2]=pv_cv;mppt.v[3]=pv_ca;Screen_Stamp(&mppt);
}
void Helio_Screen_SetPiAlive(void) {Screen_Stamp(&pi_alive);}
void Helio_Screen_SetPiResult(uint16_t recommended_mph10,uint16_t budget_w)
{
    if(recommended_mph10>2000U && recommended_mph10!=65535U) {pi_result.valid=0;return;}
    pi_result.v[0]=recommended_mph10;pi_result.v[1]=budget_w;Screen_Stamp(&pi_result);
}
/* Pi master polls USART6. Binary packets: A5 5A, ID, LEN, data, CRC16 LE.
   No motor command exists in this protocol. Pi results are advisory only.
   Incoming recommendation acknowledges the last valid outgoing telemetry. */
static uint16_t Pi_Get16(const uint8_t *p)
{return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8U));}
static void Pi_Put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8U);}
static void Pi_InvalidateResult(void)
{
    pi_result.valid=0U;pi_recommended_mph10=pi_batt_budget_w=65535U;
}
/* The Pi is advisory only. A failed reply must release DE even if
 * the UART never signals TX-ready/TC or the HAL tick stops progressing.
 * USART1/USART2 are still serviced by their existing code and IRQs. */
static uint8_t Pi_WaitAge(uint32_t began,uint32_t age)
{
    for(uint32_t i=0;i<PI_SPIN_LIMIT;i++)
        if((uint32_t)(HAL_GetTick()-began)>=age) return 1U;
    return 0U;
}
static uint8_t Pi_WaitFlag(uint32_t flag,uint32_t start,uint32_t *spins)
{
    while(*spins) {
        --*spins;
        if((uint32_t)(HAL_GetTick()-start)>=PI_TX_DEADLINE_MS) return 0U;
        if(USART6->ISR&flag) return 1U;
    }
    return 0U;
}
static HAL_StatusTypeDef Pi_Transmit(const uint8_t *frame,uint16_t n,uint32_t received)
{
    if(!Pi_WaitAge(received,2U)) return HAL_TIMEOUT;
    if((uint32_t)(HAL_GetTick()-received)>=120U) return HAL_TIMEOUT;
    Pi_RxDisable();
    if(pi_fault) return HAL_ERROR;
    HAL_GPIO_WritePin(GPIOC,PI_DE_PIN,GPIO_PIN_SET);
    uint32_t began=HAL_GetTick();
    HAL_StatusTypeDef status=HAL_TIMEOUT;
    if(Pi_WaitAge(began,1U)) {
        uint32_t start=HAL_GetTick(),spins=PI_SPIN_LIMIT;
        USART6->ICR=USART_ICR_TCCF;
        for(uint16_t i=0;i<n;i++) {
            if(!Pi_WaitFlag(PI_TX_READY_BIT,start,&spins)) goto done;
            USART6->TDR=frame[i];
        }
        if(Pi_WaitFlag(USART_ISR_TC,start,&spins)) status=HAL_OK;
    }
done:
    /* The final stop bit is transmitted before DE is lowered on success.
     * On a timeout immediately release the bus and quarantine USART6. */
    HAL_GPIO_WritePin(GPIOC,PI_DE_PIN,GPIO_PIN_RESET);
    if(status==HAL_OK) {
        Pi_RxPrepare();
        HAL_NVIC_EnableIRQ(USART6_IRQn);
    }
    return status;
}
static void Pi_Service(void)
{
    if(!HELIO_PI_ENABLE) return;
    uint32_t now=HAL_GetTick();
    pi_link_ok=Screen_Fresh(&pi_alive,now,PI_TIMEOUT_MS);
    if(!pi_link_ok || !Screen_Fresh(&mppt,now,750U) ||
       !Screen_Fresh(&pi_result,now,PI_TIMEOUT_MS)) Pi_InvalidateResult();
    if(pi_fault || !pi_uart_ready) {
        pi_alive.valid=0U;pi_link_ok=0U;pi_last_reply_valid=0U;
        pi_queue_valid=0U;Pi_InvalidateResult();
        HAL_NVIC_DisableIRQ(USART6_IRQn);
        HAL_GPIO_WritePin(GPIOC,PI_DE_PIN,GPIO_PIN_RESET);
        if((uint32_t)(now-(pi_fault?pi_uart_last_fault_ms:pi_last_start))>=PI_RETRY_MS)
            Pi_UART_Start();
        return;
    }
    Pi_DrainRx();
    if(pi_fault) return;
    {
        /* Pi requests every 300 ms normally. Even a silent or malformed
         * stream must be recoverable; no reset of the main board. */
        uint32_t last=pi_last_reply_valid?pi_last_reply_ms:pi_last_start;
        if((uint32_t)(HAL_GetTick()-last)>=PI_NO_REPLY_RESTART_MS) {
            HAL_NVIC_DisableIRQ(USART6_IRQn);
            if(!pi_fault) {
                pi_uart_silence_restarts++;
                Pi_Quarantine(PI_FAULT_SILENCE);
            }
            pi_alive.valid=0U;pi_link_ok=0U;pi_last_reply_valid=0U;
            pi_queue_valid=0U;Pi_InvalidateResult();
            return;
        }
    }
    if(!pi_rx_ready) return;
    /* Parser and packet buffer are foreground-only, so no global IRQ lock. */
    const uint8_t *p=pi_rx_packet;
    uint32_t received=pi_rx_tick;
    pi_rx_ready=0U;
    now=HAL_GetTick();
    if((uint32_t)(now-received)>=120U) {pi_rx_errors++;return;}
    uint8_t length=p[1];
    if(length!=PI_REQ_LEN&&length!=PI_QUEUE_REQ_LEN) {pi_rx_errors++;return;}
    if(Pi_Get16(p+length+2U)!=Helio_Crc16((const char*)p,length+2U))
        {pi_crc_errors++;return;}
    const uint8_t *in=p+2U;
    /* Bit 7 requests extended control counters; bit 6 selects filename +
     * progress in the SAME 48-byte music field. Legacy Pi remains compatible. */
    uint8_t extended=(in[8]&0x80U)!=0U;
    uint8_t progress=(in[8]&0x40U)!=0U;
    uint8_t queue=(in[8]&0x20U)!=0U;
    if((in[8]&0x1EU) || (progress&&!extended) ||
       (queue&&(!progress||length!=PI_QUEUE_REQ_LEN)) ||
       (!queue&&length!=PI_REQ_LEN) ||
       (in[9]>3U && !(progress&&in[9]==5U))) {pi_rx_errors++;return;}
    uint16_t seq=Pi_Get16(in),ack=Pi_Get16(in+2U);
    uint16_t adv=Pi_Get16(in+4U),budget=Pi_Get16(in+6U);
    pi_rx_packets++;
    uint8_t mppt_ok=Screen_Fresh(&mppt,now,750U)&&mppt.v[1]!=65535U&&
                    mppt.v[0]>=6000U&&mppt.v[0]<=8400U;
    if((in[8]&1U) && pi_last_reply_valid && pi_last_reply_mppt && ack==pi_last_reply_seq &&
       (uint32_t)(now-pi_last_reply_ms)<PI_TIMEOUT_MS && mppt_ok &&
       adv<=2000U && budget!=65535U) {
        Helio_Screen_SetPiResult(adv,budget);
        pi_recommended_mph10=adv;pi_batt_budget_w=budget;
    } else Pi_InvalidateResult();
    pi_track[0]=in[9];pi_track_progress=progress;
    for(unsigned i=0;i<(progress?44U:48U);i++) {
        uint8_t c=in[10U+i];pi_track[i+1U]=(c>=32U&&c<=126U)?c:'?';
    }
    if(progress) {
        uint16_t elapsed=Pi_Get16(in+54U),duration=Pi_Get16(in+56U);
        if((in[9]!=1U&&in[9]!=5U)||!duration||duration==65535U||elapsed>duration)
            elapsed=duration=65535U;
        Pi_Put16(pi_track+45U,elapsed);Pi_Put16(pi_track+47U,duration);
    }
    /* Separate display packet fits the existing 49-byte screen RX buffer.
     * Tag the queue with the current filename's CRC16, so stale previews
     * from a lost or delayed screen packet are not shown for another track.
     * 23 characters per preview, plus 2-byte tag; last byte reserved. */
    pi_queue_valid=queue;
    if(queue) {
        Pi_Put16(pi_queue,Helio_Crc16((const char*)pi_track+1U,44U));
        for(unsigned i=0;i<46U;i++) {
            uint8_t c=in[58U+i];
            pi_queue[2U+i]=(c>=32U&&c<=126U)?c:' ';
        }
        pi_queue[48]=0U;
    }
    /* Respond with the snapshot stamped at the time of acquisition. */
    uint8_t reply_len=extended?PI_REPLY_EXT_LEN:PI_REPLY_LEN;
    uint8_t frame[PI_REPLY_EXT_LEN+6U]={0xA5U,0x5AU,0x41U,reply_len};
    uint8_t *d=frame+4U;uint16_t flags=0U;
    Pi_Put16(d,seq);
    if(mppt_ok) flags|=1U;
    if(main_speed_valid && (uint32_t)(now-main_speed_last_ms)<SPEED_SOURCE_TIMEOUT_MS) flags|=2U;
    if(control.active) flags|=4U;
    if(pi_music_mode) flags|=8U;
    if(temp_ok&&temp_sample_seen&&(uint32_t)(now-temp_sample_ms)<1000U) flags|=16U;
    if(imu_ok&&imu_attitude_valid&&Screen_Fresh(&attitude,now,250U)) flags|=32U;
    Pi_Put16(d+2U,flags);
    for(unsigned i=0;i<4U;i++) Pi_Put16(d+4U+2U*i,mppt_ok?mppt.v[i]:65535U);
    Pi_Put16(d+12U,(flags&2U)?(uint16_t)main_speed_tenths:65535U);
    Pi_Put16(d+14U,(flags&16U)?(uint16_t)(int16_t)(temp_c*10.0f):0x8000U);
    Pi_Put16(d+16U,(flags&32U)?attitude.v[1]:0x8000U);
    Pi_Put16(d+18U,control.music_back);Pi_Put16(d+20U,control.music_next);
    for(unsigned i=0;i<4U;i++)d[22U+i]=(uint8_t)(now>>(8U*i));
    if(extended) {
        Pi_Put16(d+26U,control.music_rewind);Pi_Put16(d+28U,control.music_forward);
        Pi_Put16(d+30U,control.music_pause);
    }
    Pi_Put16(frame+4U+reply_len,Helio_Crc16((const char*)frame+2U,reply_len+2U));
    HAL_StatusTypeDef st=Pi_Transmit(frame,(uint16_t)(reply_len+6U),received);
    pi_uart_last_tx_status=(uint32_t)st;
    if(st==HAL_OK) {
        pi_tx_packets++;pi_last_reply_valid=1U;pi_last_reply_mppt=mppt_ok;
        pi_last_reply_seq=seq;pi_last_reply_ms=HAL_GetTick();
        pi_uart_last_reply_ms=pi_last_reply_ms;
        Helio_Screen_SetPiAlive();pi_link_ok=1U;
    } else {
        Pi_RxDisable();
        HAL_GPIO_WritePin(GPIOC,PI_DE_PIN,GPIO_PIN_RESET);
        Pi_Quarantine(PI_FAULT_TX);
        pi_tx_errors++;pi_last_reply_valid=0U;pi_alive.valid=0U;pi_link_ok=0U;
        pi_queue_valid=0U;Pi_InvalidateResult();
    }
}

static uint8_t Screen_Crc8(uint8_t crc,uint8_t b)
{
    crc^=b;
    for(unsigned i=0;i<8;i++) crc=(uint8_t)((crc&0x80U)?((uint32_t)crc<<1)^7U:(uint32_t)crc<<1);
    return crc;
}
static void Screen_Send(uint8_t id,const uint8_t *p,uint8_t n)
{
    if(!screen_uart_ready || n>49U) return;
    uint8_t b[54]={0xA5U,0x5AU,id,n};
    for(unsigned i=0;i<n;i++) b[4U+i]=p[i];
    uint8_t crc=0;
    for(unsigned i=2;i<4U+n;i++) crc=Screen_Crc8(crc,b[i]);
    b[4U+n]=crc;
    HAL_GPIO_WritePin(GPIOA,SCREEN_DE_PIN,GPIO_PIN_SET);
    HAL_StatusTypeDef st=Port_Tx(USART2,b,(uint16_t)(5U+n),12U);
    HAL_GPIO_WritePin(GPIOA,SCREEN_DE_PIN,GPIO_PIN_RESET);
    screen_uart_last_hal_status=(uint32_t)st;
    if(st==HAL_OK) screen_tx_packets++;
    else {
        screen_tx_errors++;screen_uart_ready=0U;
        screen_uart_restart_ms=HAL_GetTick();
    }
    Control_Service(); /* service wheel link between screen packets */
}
static void Screen_Words(uint8_t id,const uint16_t *v,uint8_t n)
{
    uint8_t data[12];
    for(unsigned i=0;i<n;i++) {data[2U*i]=(uint8_t)v[i];data[2U*i+1U]=(uint8_t)(v[i]>>8);}
    Screen_Send(id,data,(uint8_t)(2U*n));
}
static void Screen_Service(uint32_t now)
{
    if(!screen_uart_ready) {
        if((uint32_t)(now-screen_uart_restart_ms)>=SCREEN_UART_RETRY_MS)
            Screen_UART_Start();
        if(!screen_uart_ready) return;
    }
    Screen_Send(0x20U,NULL,0U); /* ECU alive */
    if(wheel_link_ok) Screen_Send(0x21U,NULL,0U);
    uint8_t page=control.page;Screen_Send(0x03U,&page,1U); /* idempotent absolute page */
    uint8_t mode=(uint8_t)pi_music_mode;Screen_Send(0x25U,&mode,1U);
    if(main_speed_valid && (uint32_t)(HAL_GetTick()-main_speed_last_ms)<SPEED_SOURCE_TIMEOUT_MS)
        Screen_Send(0x24U,NULL,0U);
    if(temp_ok&&temp_sample_seen&&(uint32_t)(now-temp_sample_ms)<1000U && temp_c>=-55.0f&&temp_c<=150.0f) {
        uint16_t t=(uint16_t)(int16_t)(temp_c*10.0f);Screen_Words(0x10U,&t,1U);
    }
    if(imu_ok && imu_attitude_valid && Screen_Fresh(&attitude,now,250U))
        Screen_Words(0x11U,attitude.v,6U);
    if(Screen_Fresh(&mppt,now,750U)) {Screen_Words(0x13U,mppt.v,1U);Screen_Words(0x14U,mppt.v+1,3U);}
    now=HAL_GetTick();
    if(Screen_Fresh(&pi_alive,now,PI_TIMEOUT_MS)) {
        Screen_Send(0x22U,NULL,0U);
        if(Screen_Fresh(&pi_result,now,PI_TIMEOUT_MS)&&Screen_Fresh(&mppt,now,750U))
            Screen_Words(0x15U,pi_result.v,2U);
        else {const uint16_t invalid[2]={65535U,65535U};Screen_Words(0x15U,invalid,2U);}
        if(mode) {
            Screen_Send(pi_track_progress?0x17U:0x16U,pi_track,49U);
            if(pi_queue_valid) Screen_Send(0x18U,pi_queue,49U);
        }
    } else {
        const uint16_t invalid[2]={65535U,65535U};Screen_Words(0x15U,invalid,2U);
    }
}
int main(void)
{
    uint32_t last_imu,last_temp,last_heartbeat,last_screen;
    /* Record reset cause before HAL or peripheral initialization. H5 uses
       its internal HSI at 32 MHz after reset; keep the existing clock tree. */
    main_reset_flags=RCC->RSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    SystemCoreClockUpdate();
    if(HAL_Init()!=HAL_OK) Error_Handler();
    clock_frequency=SystemCoreClock;
    main_apb1_hz=HAL_RCC_GetPCLK1Freq();
    main_apb2_hz=HAL_RCC_GetPCLK2Freq();
    firmware_id=56225U; /* Keep the live-expression symbol linked. */
    main_startup_stage=1U;
    Output_Init();
    main_startup_stage=2U;
    HAL_Delay(POWER_SETTLE_MS);
    /* Communication must not wait for sensors / IMU. */
    Links_Init();
    main_startup_stage=3U;
    /* Five seconds of independent communication before touching the sensors.
       The screen can finish its own cold-start delay and still see real ECU
       heartbeats. No fabricated temperature, attitude, speed or solar data. */
    uint32_t comm_start=HAL_GetTick();
    last_screen=comm_start-SCREEN_PERIOD_MS;
    last_heartbeat=comm_start;
    while((uint32_t)(HAL_GetTick()-comm_start)<COMM_BOOT_TEST_MS) {
        uptime_ms=HAL_GetTick();main_loop_stage=1U;Control_Service();
        main_loop_stage=2U;Pi_Service();
        uint32_t t=HAL_GetTick();
        if((uint32_t)(t-last_heartbeat)>=HEARTBEAT_MS) {last_heartbeat=t;mcu_alive++;}
        if((uint32_t)(t-last_screen)>=SCREEN_PERIOD_MS) {
            last_screen=t;main_loop_stage=5U;Screen_Service(t);
        }
        main_loop_stage=6U;HAL_Delay(1U);
    }
    main_startup_stage=4U;
    Sensors_Init();IMU_SPI_Init();
    uint32_t now=HAL_GetTick();
    last_imu=now-IMU_RETRY_MS;last_temp=now-TEMP_PERIOD_MS;
    last_heartbeat=now;last_screen=now-SCREEN_PERIOD_MS;
    main_startup_stage=5U;
    while(1) {
        uptime_ms=HAL_GetTick();main_loop_stage=1U;Control_Service();
        main_loop_stage=2U;Pi_Service();
        now=HAL_GetTick();
        if((uint32_t)(now-last_heartbeat)>=HEARTBEAT_MS) {last_heartbeat=now;mcu_alive++;}
        if((uint32_t)(now-last_imu)>=(imu_configured?IMU_PERIOD_MS:IMU_RETRY_MS)) {
            last_imu=now;main_loop_stage=3U;
            if(IMU_Test()) IMU_UpdateAttitude(imu_last_sample_ms);
            else if(!imu_ok) IMU_InvalidateAttitude();
        }
        main_loop_stage=1U;Control_Service();now=HAL_GetTick();
        if((uint32_t)(now-last_temp)>=TEMP_PERIOD_MS) {
            last_temp=now;main_loop_stage=4U;Temperature_Test();
            if(temp_ok) {temp_sample_seen=1;temp_sample_ms=HAL_GetTick();}
        }
        main_loop_stage=1U;Control_Service();now=HAL_GetTick();
        if((uint32_t)(now-last_screen)>=SCREEN_PERIOD_MS) {last_screen=now;main_loop_stage=5U;Screen_Service(now);}
        main_loop_stage=6U;HAL_Delay(1U);
    }
}
void Error_Handler(void)
{
    error_flag=1;Output_Init(); // all relay/PTT outputs and DE low
    __disable_irq();while(1){}
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line) {(void)file;(void)line;Error_Handler();}
#endif
