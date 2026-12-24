#include "lamp_env.h"
#include <stdio.h>
#include <string.h>

static I2C_HandleTypeDef *oled_bus;
static uint16_t oled_addr;
static uint32_t cycles_us, last_read;
static uint8_t ready;
/* Keil Watch diagnostics; stage 4 means initialization succeeded.
   stage 1: probe, 2: init commands, 3: clear, 4: running. */
volatile uint8_t env_oled_stage = 0;
volatile uint8_t env_oled_address = 0;
volatile uint8_t env_scl_high = 0, env_sda_high = 0;
volatile uint32_t env_i2c_error = 0;
volatile uint8_t env_dht_ok = 0;
static HAL_StatusTypeDef oled_failure(void)
{
    /* env_i2c_error is set by the software I2C transfer. */
    return HAL_ERROR;
}

static void delay_us(uint32_t us)//等待指定的微秒数
{
    uint32_t start = DWT->CYCCNT;//记录当下时间
    while ((uint32_t)(DWT->CYCCNT - start) < us * cycles_us) {}//经过时间小于指定等待时间循环继续
}
static uint32_t elapsed_us(uint32_t start)//计时函数 从start起经过时间
{
    return (uint32_t)(DWT->CYCCNT - start) / cycles_us;
}
static uint8_t pin_level(void)
{
    return (uint8_t)(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_SET);
}
/* Return 0 if the signal remains stuck for 120us. */
static uint8_t wait_end(uint8_t level)
{
    uint32_t start = DWT->CYCCNT;
    while (pin_level() == level) {
        if (elapsed_us(start) >= 120U) return 0;
    }
    return 1;//电平变化
}
static uint8_t dht_read(uint8_t data[5])
{
    uint32_t irq, start;
    uint8_t i, ok = 0;
    memset(data, 0, 5);
    /* PA8 stays open drain. SET releases it; external pull-up raises it. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_Delay(20);
    irq = __get_PRIMASK();//读取当前的中断屏蔽状态
    __disable_irq();//暂时屏蔽普通中断 使dht正常记录高电平持续时间
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);//释放线路
    delay_us(3);
    if (!wait_end(1)) goto done; //等待高电平结束
    if (!wait_end(0)) goto done; /* Response low, about 80us. */
    if (!wait_end(1)) goto done; /* Response high, about 80us. */
    for (i = 0; i < 40; ++i) {
        if (!wait_end(0)) goto done;//goto done退出读取
        start = DWT->CYCCNT;//记录高电平的开始时间
        if (!wait_end(1)) goto done;
        data[i / 8] <<= 1;//左移动 放在最低位
        if (elapsed_us(start) > 45U)//计算高电平持续时间 大于45u为1
          data[i / 8] |= 1U;//拼接二进制数据
    }
    ok = ((uint8_t)(data[0]+data[1]+data[2]+data[3]) == data[4]);//确认数据
done:
    __set_PRIMASK(irq);//恢复原状态
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    return ok;
}

/* Software I2C on the same PB6/PB7 pins, avoiding a stuck I2C1 state.
   Both outputs remain open drain and need external pull-ups. */
static void scl(uint8_t high) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_us(5);
}
static void sda(uint8_t high) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    delay_us(5);
}
static uint8_t clock_high(void) {
    uint32_t start;
    scl(1);
    start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_RESET) {
        if (elapsed_us(start) >= 120U) {
            env_i2c_error = HAL_I2C_ERROR_TIMEOUT;
            return 0;
        }
    }
    return 1;
}
static void stop_bus(void) {
    scl(0); sda(0); scl(1); sda(1);
}
static uint8_t send_byte(uint8_t value) {
    uint8_t i, ack;
    for (i = 0; i < 8; ++i) {
        scl(0); sda((uint8_t)(value & 0x80));
        if (!clock_high()) return 0;
        value <<= 1;
    }
    scl(0); sda(1);
    if (!clock_high()) return 0;
    ack = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET);
    scl(0);
    if (!ack) env_i2c_error = HAL_I2C_ERROR_AF;
    return ack;
}
static HAL_StatusTypeDef sw_transmit(I2C_HandleTypeDef *bus, uint16_t addr,
                                    uint8_t *bytes, uint16_t count, uint32_t timeout) {
    uint16_t i;
    (void)bus; (void)timeout;
    env_i2c_error = 0;
    sda(1);
    if (!clock_high()) { stop_bus(); return HAL_ERROR; }
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET) {
        env_i2c_error = HAL_I2C_ERROR_BERR;
        stop_bus(); return HAL_ERROR;
    }
    sda(0); scl(0);
    if (!send_byte((uint8_t)addr)) { stop_bus(); return HAL_ERROR; }
    for (i = 0; i < count; ++i) {
        if (!send_byte(bytes[i])) { stop_bus(); return HAL_ERROR; }
    }
    stop_bus();
    return HAL_OK;
}
static HAL_StatusTypeDef command(uint8_t c)
{
    uint8_t packet[2] = {0x00, c};
    return sw_transmit(oled_bus, oled_addr, packet, 2, 100);
}
static HAL_StatusTypeDef position(uint8_t page, uint8_t x)
{
    if (command((uint8_t)(0xB0 | page)) != HAL_OK) return HAL_ERROR;
    if (command((uint8_t)(x & 15)) != HAL_OK) return HAL_ERROR;
    return command((uint8_t)(0x10 | (x >> 4)));
}
static HAL_StatusTypeDef clear_screen(void)
{
    uint8_t packet[129] = {0x40};
    uint8_t page;
    for (page = 0; page < 8; ++page) {
        if (position(page, 0) != HAL_OK) return HAL_ERROR;
        if (sw_transmit(oled_bus, oled_addr, packet,
                                  sizeof(packet), 100) != HAL_OK) return HAL_ERROR;
    }
    return HAL_OK;
}
/* Original compact 5x7 font: digits plus letters used by this demo. */
static void glyph(char c, uint8_t out[5])
{
    static const uint8_t digits[10][5] = {
        {62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},
        {33,65,69,75,49},{24,20,18,127,16},{39,69,69,69,57},
        {60,74,73,73,48},{1,113,9,5,3},{54,73,73,73,54},
        {6,73,73,41,30}
    };
    static const char letters[] = "ACDEHIMNOPRSTUW";
    static const uint8_t font[][5] = {
        {126,17,17,17,126}, {62,65,65,65,34}, {127,65,65,34,28},
        {127,73,73,73,65}, {127,8,8,8,127}, {0,65,127,65,0},
        {127,2,12,2,127}, {127,4,8,16,127}, {62,65,65,65,62},
        {127,9,9,9,6}, {127,9,25,41,70}, {38,73,73,73,50},
        {1,1,127,1,1}, {63,64,64,64,63}, {63,64,56,64,63}
    };
    uint8_t i;
    memset(out, 0, 5);
    if (c >= '0' && c <= '9') { memcpy(out, digits[c-'0'], 5); return; }
    for (i = 0; i < sizeof(letters)-1; ++i) {
        if (c == letters[i]) { memcpy(out, font[i], 5); return; }
    }
    if (c == ':') { out[1]=54; out[2]=54; }
    if (c == '.') { out[1]=96; out[2]=96; }
    if (c == '-') { out[0]=8; out[1]=8; out[2]=8; out[3]=8; out[4]=8; }
    if (c == '%') { out[0]=99; out[1]=19; out[2]=8; out[3]=100; out[4]=99; }
}
/* Rewrite full line to remove old digits. 21 characters per line. */
static void line(uint8_t page, const char *s)
{
    uint8_t packet[129], g[5], col, j;
    size_t n = strlen(s);
    memset(packet, 0, sizeof(packet)); packet[0] = 0x40;
    for (col = 0; col < 21 && col < n; ++col) {
        glyph(s[col], g);
        for (j = 0; j < 5; ++j) packet[1 + col*6 + j] = g[j];
    }
    if (position(page, 0) == HAL_OK)
        (void)sw_transmit(oled_bus, oled_addr, packet, sizeof(packet), 100);
}
HAL_StatusTypeDef Env_Init(I2C_HandleTypeDef *bus)
{
    static const uint8_t init[] = {
        0xAE,0xD5,0x80,0xA8,0x3F,0xD3,0x00,0x40,0x8D,0x14,
        0x20,0x02,0xA1,0xC8,0xDA,0x12,0x81,0x7F,0xD9,0xF1,
        0xDB,0x40,0xA4,0xA6,0x2E,0xAF
    };
    uint8_t i;
    GPIO_InitTypeDef gpio = {0};
    ready = 0; oled_bus = bus;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_8; gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL; gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    SystemCoreClockUpdate();
    cycles_us = SystemCoreClock / 1000000U;
    HAL_Delay(200);
    /* Recover an interrupted I2C transaction before the first probe. */
    HAL_I2C_DeInit(bus);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    for (i = 0; i < 9; ++i) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); delay_us(10);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); delay_us(10);
    }
    /* Generate STOP with both lines finishing released. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); delay_us(10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); delay_us(10);
    /* Keep I2C1 disabled; PB6/PB7 are driven by software from here. */
    env_oled_stage = 1;
    env_scl_high = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6);
    env_sda_high = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7);
    oled_addr = (0x3CU << 1);
    if (sw_transmit(bus, oled_addr, 0, 0, 100) != HAL_OK) {
        oled_addr = (0x3DU << 1);
        if (sw_transmit(bus, oled_addr, 0, 0, 100) != HAL_OK) return oled_failure();
    }
    env_oled_address = (uint8_t)(oled_addr >> 1);
    env_oled_stage = 2;
    for (i = 0; i < sizeof(init); ++i)
        if (command(init[i]) != HAL_OK) return oled_failure();
    env_oled_stage = 3;
    if (clear_screen() != HAL_OK) return oled_failure();
    line(0, "DHT11 SENSOR");
    line(2, "TEMP: -- C");
    line(4, "HUMI: -- %");
    line(6, "WAIT");
    last_read = HAL_GetTick();
    env_oled_stage = 4;
    env_i2c_error = 0;
    ready = 1;
    return HAL_OK;
}
void Env_Task(void)//显示温湿度
{
    uint8_t data[5];//存放 DHT11 原始数据的数组
    char text[22];
    if (!ready || (uint32_t)(HAL_GetTick()-last_read) < 2000U) return;
    env_dht_ok = dht_read(data);
    if (env_dht_ok) {
        /* Integer display works with common DHT11 variants. */
        snprintf(text, sizeof(text), "TEMP: %u C", (unsigned)data[2]);
        line(2, text);
        snprintf(text, sizeof(text), "HUMI: %u %%", (unsigned)data[0]);
        line(4, text);
        line(6, "QwQ READ OK");
    } else {
        line(2, "TEMP: -- C");
        line(4, "HUMI: -- %");
        line(6, "DHT ERROR");
    }
    last_read = HAL_GetTick();
}
void Env_ShowTime(uint8_t hour, uint8_t minute, uint8_t second)
{
    char text[22];

    if (!ready)
        return;

    snprintf(text, sizeof(text),
             "TIME %02u:%02u:%02u",
             (unsigned)hour,
             (unsigned)minute,
             (unsigned)second);

    line(0, text);
}
void Env_ShowEditTime(uint8_t mode,
                      uint8_t hour,
                      uint8_t minute)
{
    char text[22];

    if (!ready)
        return;

    snprintf(text, sizeof(text),
             "%s %02u:%02u",
             mode == 1 ? "SET HOUR" : "SET MIN",
             (unsigned)hour,
             (unsigned)minute);

    line(0, text);
}
