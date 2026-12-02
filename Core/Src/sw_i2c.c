/**
  ******************************************************************************
  * @file    sw_i2c.c
  * @brief   软件模拟 I2C 实现
  * @note    一位一位手动翻转 PB6(SCL)/PB7(SDA)，不依赖硬件 I2C 外设。
  *          速率约 100 kHz（每半周期约 5 us），足以在 20 ms 周期内读 14 字节。
  ******************************************************************************
  */
#include "sw_i2c.h"

/* ---------- 引脚定义 ---------- */
#define SW_SCL_PORT   GPIOB
#define SW_SCL_PIN    GPIO_PIN_6
#define SW_SDA_PORT   GPIOB
#define SW_SDA_PIN    GPIO_PIN_7

/* 半周期延时：约 5 us @72 MHz。MPU6050 支持 400 kHz，这里取保守值。 */
static void sw_i2c_delay(void)
{
  volatile uint8_t d;
  for (d = 0U; d < 40U; d++) { }
}

/* SDA 方向切换：写时开漏输出，读时切换为输入 */
static void sw_i2c_sda_output(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin   = SW_SDA_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SW_SDA_PORT, &g);
}

static void sw_i2c_sda_input(void)
{
  GPIO_InitTypeDef g = {0};
  g.Pin   = SW_SDA_PIN;
  g.Mode  = GPIO_MODE_INPUT;
  g.Pull  = GPIO_NOPULL;
  HAL_GPIO_Init(SW_SDA_PORT, &g);
}

/* ---------- 底层时序 ---------- */
static void sw_i2c_scl_set(uint8_t high)
{
  HAL_GPIO_WritePin(SW_SCL_PORT, SW_SCL_PIN, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void sw_i2c_sda_set(uint8_t high)
{
  HAL_GPIO_WritePin(SW_SDA_PORT, SW_SDA_PIN, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint8_t sw_i2c_sda_read(void)
{
  return (HAL_GPIO_ReadPin(SW_SDA_PORT, SW_SDA_PIN) == GPIO_PIN_SET) ? 1U : 0U;
}

static void sw_i2c_start(void)
{
  sw_i2c_sda_output();          /* 确保 SDA 是开漏输出 */
  sw_i2c_sda_set(1U);           /* 先释放 SDA */
  sw_i2c_scl_set(1U);           /* SCL 高 */
  sw_i2c_delay();
  sw_i2c_sda_set(0U);           /* SCL 保持高时拉低 SDA = START */
  sw_i2c_delay();
  sw_i2c_scl_set(0U);           /* 拉低 SCL，准备发数据 */
}

static void sw_i2c_stop(void)
{
  sw_i2c_sda_output();
  sw_i2c_sda_set(0U);           /* SDA 低 */
  sw_i2c_delay();
  sw_i2c_scl_set(1U);           /* SCL 先拉高 */
  sw_i2c_delay();
  sw_i2c_sda_set(1U);           /* SDA 后拉高 = STOP */
  sw_i2c_delay();
}

/* 写一个字节，返回 0=ACK, 1=NACK */
static uint8_t sw_i2c_write_byte(uint8_t byte)
{
  uint8_t i, ack;

  sw_i2c_sda_output();
  for (i = 0U; i < 8U; i++)
  {
    sw_i2c_sda_set((byte & 0x80U) ? 1U : 0U);
    sw_i2c_delay();
    sw_i2c_scl_set(1U);
    sw_i2c_delay();
    sw_i2c_scl_set(0U);
    byte <<= 1;
  }

  /* 第 9 个时钟读应答 */
  sw_i2c_sda_set(1U);           /* 释放 SDA，交给从机 */
  sw_i2c_sda_input();
  sw_i2c_delay();
  sw_i2c_scl_set(1U);
  sw_i2c_delay();
  ack = sw_i2c_sda_read();      /* 0 = 从机拉低 = ACK */
  sw_i2c_scl_set(0U);
  sw_i2c_sda_output();
  return ack;
}

/* 读一个字节；ack=1 表示读完继续(发 ACK)，ack=0 表示最后一字节(发 NACK) */
static uint8_t sw_i2c_read_byte(uint8_t ack)
{
  uint8_t i, byte = 0U;

  sw_i2c_sda_input();           /* 释放 SDA，由从机驱动 */
  for (i = 0U; i < 8U; i++)
  {
    sw_i2c_scl_set(1U);
    sw_i2c_delay();
    byte = (uint8_t)((byte << 1) | sw_i2c_sda_read());
    sw_i2c_scl_set(0U);
    sw_i2c_delay();
  }

  /* 第 9 个时钟：主机发 ACK(拉低) 或 NACK(释放) */
  sw_i2c_sda_output();
  sw_i2c_sda_set((ack != 0U) ? 0U : 1U);
  sw_i2c_delay();
  sw_i2c_scl_set(1U);
  sw_i2c_delay();
  sw_i2c_scl_set(0U);
  return byte;
}

/* ---------- 对外接口 ---------- */
void SW_I2C_Init(void)
{
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  g.Pin   = SW_SCL_PIN | SW_SDA_PIN;
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &g);

  /* 释放总线：两根线都拉高（开漏下 = 高阻，靠外部上拉） */
  HAL_GPIO_WritePin(GPIOB, SW_SCL_PIN | SW_SDA_PIN, GPIO_PIN_SET);
}

HAL_StatusTypeDef SW_I2C_IsDeviceReady(uint16_t dev_addr8,
                                       uint32_t trials, uint32_t timeout_ms)
{
  uint8_t ack = 1U;
  (void)trials;
  (void)timeout_ms;

  sw_i2c_start();
  ack = sw_i2c_write_byte((uint8_t)dev_addr8);
  sw_i2c_stop();
  return (ack == 0U) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef SW_I2C_MemRead(uint16_t dev_addr8, uint8_t reg,
                                 uint8_t *buf, uint16_t len)
{
  uint16_t i;

  if ((buf == (uint8_t *)0) || (len == 0U)) return HAL_ERROR;

  sw_i2c_start();

  /* 1. 写器件地址（写方向） */
  if (sw_i2c_write_byte((uint8_t)dev_addr8) != 0U)
  {
    sw_i2c_stop();
    return HAL_ERROR;
  }
  /* 2. 写寄存器号 */
  if (sw_i2c_write_byte(reg) != 0U)
  {
    sw_i2c_stop();
    return HAL_ERROR;
  }
  /* 3. 重复 START */
  sw_i2c_start();
  /* 4. 写器件地址（读方向） */
  if (sw_i2c_write_byte((uint8_t)(dev_addr8 | 1U)) != 0U)
  {
    sw_i2c_stop();
    return HAL_ERROR;
  }
  /* 5. 连续读 len 字节，最后一字节发 NACK */
  for (i = 0U; i < len; i++)
  {
    buf[i] = sw_i2c_read_byte((i == (uint16_t)(len - 1U)) ? 0U : 1U);
  }

  sw_i2c_stop();
  return HAL_OK;
}

HAL_StatusTypeDef SW_I2C_MemWrite(uint16_t dev_addr8, uint8_t reg, uint8_t val)
{
  sw_i2c_start();

  if (sw_i2c_write_byte((uint8_t)dev_addr8) != 0U)
  {
    sw_i2c_stop();
    return HAL_ERROR;
  }
  if (sw_i2c_write_byte(reg) != 0U)
  {
    sw_i2c_stop();
    return HAL_ERROR;
  }
  if (sw_i2c_write_byte(val) != 0U)
  {
    sw_i2c_stop();
    return HAL_ERROR;
  }

  sw_i2c_stop();
  return HAL_OK;
}
