#include "mpu6050.h"
#include "stm32f4xx_gpio.h"
#include "stm32f4xx_rcc.h"
#include "stm32f4xx_usart.h"
#include "stm32f4xx_i2c.h"

#define MPU6050_WHO_AM_I   0x75
#define MPU6050_PWR_MGMT_1  0x6B
#define MPU6050_ACCEL_XOUT  0x3B
#define MPU6050_GYRO_XOUT   0x43
#define MPU6050_TEMP_OUT    0x41
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_GYRO_CONFIG  0x1B
#define I2C_TIMEOUT_MAX     100000

/* 加速度计灵敏度: ±2g → 16384 LSB/g */
#define ACCEL_SCALE 16384.0f
/* 陀螺仪灵敏度: ±250°/s → 131 LSB/(°/s) */
#define GYRO_SCALE  131.0f
/* 温度: LSB/340 + 36.53 °C */
#define TEMP_OFFSET 36.53f
#define TEMP_SCALE  340.0f

/* 运行时探测到的器件地址，默认 0x68 */
static uint8_t g_mpu_addr = 0x68;
static uint8_t g_mpu_ready = 0U;

static void USART1_SendByte(uint8_t ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, ch);
}

void USART1_SendStr(const char *str)
{
    while (*str)
    {
        USART1_SendByte(*str++);
    }
}

/* 打印整数 */
static void USART1_SendInt(int32_t num)
{
    char buf[12];
    int i = 0;

    if (num == 0)
    {
        USART1_SendByte('0');
        return;
    }
    if (num < 0)
    {
        USART1_SendByte('-');
        num = -num;
    }
    while (num > 0)
    {
        buf[i++] = '0' + (num % 10);
        num /= 10;
    }
    while (i > 0)
    {
        USART1_SendByte(buf[--i]);
    }
}

/*
 * 以指定小数位数打印浮点数（例如 decimals=2 → 0.00 格式）。
 * 使用四舍五入处理最后一位。
 */
void USART1_SendFloat(float value, uint8_t decimals)
{
    int32_t int_part, frac_part;
    int32_t factor;
    uint8_t i;

    if (value < 0.0f)
    {
        USART1_SendByte('-');
        value = -value;
    }

    /* 计算 10^decimals */
    factor = 1;
    for (i = 0; i < decimals; i++) factor *= 10;

    value += 0.5f / (float)factor;  /* 四舍五入 */
    int_part = (int32_t)value;
    frac_part = (int32_t)((value - (float)int_part) * (float)factor);

    USART1_SendInt(int_part);
    if (decimals > 0)
    {
        USART1_SendByte('.');
        /* 带前导零地逐位打印小数部分 */
        for (i = decimals; i > 0; i--)
        {
            uint8_t leading = (frac_part / (factor / 10)) % 10;
            USART1_SendByte('0' + leading);
            factor /= 10;
        }
    }
}

static void USART1_SendHex8(uint8_t value)
{
    const char hex[] = "0123456789ABCDEF";
    USART1_SendByte(hex[value >> 4]);
    USART1_SendByte(hex[value & 0x0F]);
}

static void I2C3_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    I2C_InitTypeDef I2C_InitStructure;

    /* 使能 GPIO 和 I2C3 时钟 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C3, ENABLE);

    /*
     * STM32F4 I2C 勘误工作区：
     * 如果从设备在上电时把 SDA 拉低，I2C 外设会卡在 BUSY 状态。
     * 先把 SCL(PA8)/SDA(PC9) 配置为 GPIO 开漏输出，手动翻转 SCL 发 9 个时钟脉冲，
     * 让从设备释放 SDA，完成未完成的总线事务。
     */
    /* 配置 PA8 (SCL) 为开漏输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* 配置 PC9 (SDA) 为开漏输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* 先确保 SCL 和 SDA 都拉高 */
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    GPIO_SetBits(GPIOC, GPIO_Pin_9);

    /* 如果 SDA 为低，说明从设备拉住了总线，发时钟脉冲释放 */
    if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_9) == RESET)
    {
        int i;
        for (i = 0; i < 9; i++)
        {
            GPIO_ResetBits(GPIOA, GPIO_Pin_8);
            { volatile int d = 100; while (d--) __NOP(); }
            GPIO_SetBits(GPIOA, GPIO_Pin_8);
            { volatile int d = 100; while (d--) __NOP(); }
        }
    }

    /* 产生停止条件：SDA 低 -> SCL 高 -> SDA 高 */
    GPIO_ResetBits(GPIOC, GPIO_Pin_9);
    { volatile int d = 100; while (d--) __NOP(); }
    GPIO_SetBits(GPIOA, GPIO_Pin_8);
    { volatile int d = 100; while (d--) __NOP(); }
    GPIO_SetBits(GPIOC, GPIO_Pin_9);
    { volatile int d = 100; while (d--) __NOP(); }

    /*
     * 软件复位 I2C3 外设（清除可能残留的 BUSY 状态）。
     * STM32F4 的 I2C 在异常条件下 BUSY 标志可能无法自动清除。
     */
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_I2C3, ENABLE);
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_I2C3, DISABLE);

    /* 设置 I2C3 引脚复用功能 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_I2C3);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource9, GPIO_AF_I2C3);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    I2C_InitStructure.I2C_ClockSpeed = MPU6050_I2C_CLOCK_HZ;
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = 0x00;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(I2C3, &I2C_InitStructure);

    I2C_Cmd(I2C3, ENABLE);
}


/*
 * 带超时保护的 I2C 写寄存器。
 * 如果通信失败（从设备不应答等），返回非零值以指示错误，
 * 而不是无限循环卡死。
 */
static int I2C3_WriteReg(uint8_t reg, uint8_t data)
{
    uint32_t timeout;

    /* 等待总线空闲 */
    timeout = I2C_TIMEOUT_MAX;
    while (I2C_GetFlagStatus(I2C3, I2C_FLAG_BUSY))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Write: BUSY timeout\r\n");
            return -1;
        }
    }

    I2C_GenerateSTART(I2C3, ENABLE);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Write: START timeout\r\n");
            return -2;
        }
    }

    I2C_Send7bitAddress(I2C3, g_mpu_addr << 1, I2C_Direction_Transmitter);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Write: ADDR no ACK\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            return -3;
        }
    }

    I2C_SendData(I2C3, reg);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Write: reg TX timeout\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            return -4;
        }
    }

    I2C_SendData(I2C3, data);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Write: data TX timeout\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            return -5;
        }
    }

    I2C_GenerateSTOP(I2C3, ENABLE);
    return 0;
}

uint8_t MPU6050_ReadReg(uint8_t reg)
{
    uint8_t data = 0;
    uint32_t timeout;

    /* 等待总线空闲 */
    timeout = I2C_TIMEOUT_MAX;
    while (I2C_GetFlagStatus(I2C3, I2C_FLAG_BUSY))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: BUSY timeout\r\n");
            return 0;
        }
    }

    I2C_GenerateSTART(I2C3, ENABLE);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: START timeout\r\n");
            return 0;
        }
    }

    I2C_Send7bitAddress(I2C3, g_mpu_addr << 1, I2C_Direction_Transmitter);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: ADDR(W) no ACK\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0;
        }
    }

    I2C_SendData(I2C3, reg);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: reg TX timeout\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0;
        }
    }

    /* 重复启动：切到接收模式 */
    I2C_GenerateSTART(I2C3, ENABLE);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: RESTART timeout\r\n");
            return 0;
        }
    }

    I2C_Send7bitAddress(I2C3, g_mpu_addr << 1, I2C_Direction_Receiver);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: ADDR(R) no ACK\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0;
        }
    }

    /* 只读一个字节，读之前先关 ACK */
    I2C_AcknowledgeConfig(I2C3, DISABLE);

    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_BYTE_RECEIVED))
    {
        if (--timeout == 0)
        {
            USART1_SendStr("I2C_Read: RX timeout\r\n");
            I2C_GenerateSTOP(I2C3, ENABLE);
            I2C_AcknowledgeConfig(I2C3, ENABLE);
            return 0;
        }
    }
    data = I2C_ReceiveData(I2C3);

    I2C_GenerateSTOP(I2C3, ENABLE);
    I2C_AcknowledgeConfig(I2C3, ENABLE);

    return data;
}

/*
 * 检测器件是否在指定地址上应答。
 * 返回 0 = 有应答，非零 = 无应答。
 */
/*
 * 从连续寄存器中读取多个字节。
 * reg  : 起始寄存器地址
 * buf  : 数据缓冲区
 * len  : 要读取的字节数
 */
static uint8_t MPU6050_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    uint32_t timeout;

    if((buf == 0) || (len == 0U))
    {
        return 0U;
    }

    /* 等待总线空闲 */
    timeout = I2C_TIMEOUT_MAX;
    while (I2C_GetFlagStatus(I2C3, I2C_FLAG_BUSY))
    {
        if (--timeout == 0) return 0U;
    }

    /* 先写寄存器地址 */
    I2C_GenerateSTART(I2C3, ENABLE);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0U;
        }
    }

    I2C_Send7bitAddress(I2C3, g_mpu_addr << 1, I2C_Direction_Transmitter);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0U;
        }
    }

    I2C_SendData(I2C3, reg);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0U;
        }
    }

    /* 重复启动，切换为读 */
    I2C_GenerateSTART(I2C3, ENABLE);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0U;
        }
    }

    I2C_Send7bitAddress(I2C3, g_mpu_addr << 1, I2C_Direction_Receiver);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(I2C3, ENABLE);
            return 0U;
        }
    }

    for (i = 0; i < len; i++)
    {
        /* 最后一个字节之前关 ACK（发送 NACK） */
        if (i == len - 1)
            I2C_AcknowledgeConfig(I2C3, DISABLE);

        timeout = I2C_TIMEOUT_MAX;
        while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_BYTE_RECEIVED))
        {
            if (--timeout == 0)
            {
                I2C_GenerateSTOP(I2C3, ENABLE);
                I2C_AcknowledgeConfig(I2C3, ENABLE);
                return 0U;
            }
        }
        buf[i] = I2C_ReceiveData(I2C3);
    }

    I2C_GenerateSTOP(I2C3, ENABLE);
    I2C_AcknowledgeConfig(I2C3, ENABLE);
    return 1U;
}

uint8_t MPU6050_GetAccel(MPU6050_AxisData *accel)
{
    uint8_t raw[6] = {0U};
    int16_t acc_x, acc_y, acc_z;

    if(accel == 0)
    {
        return 0U;
    }

    if(MPU6050_ReadMulti(MPU6050_ACCEL_XOUT, raw, 6U) == 0U)
    {
        return 0U;
    }

    acc_x = (int16_t)((raw[0] << 8) | raw[1]);
    acc_y = (int16_t)((raw[2] << 8) | raw[3]);
    acc_z = (int16_t)((raw[4] << 8) | raw[5]);

    accel->x = (float)acc_x / ACCEL_SCALE;
    accel->y = (float)acc_y / ACCEL_SCALE;
    accel->z = (float)acc_z / ACCEL_SCALE;
    return 1U;
}

void MPU6050_GetGyro(MPU6050_AxisData *gyro)
{
    uint8_t raw[6] = {0U};
    int16_t gx, gy, gz;

    if(gyro == 0)
    {
        return;
    }

    MPU6050_ReadMulti(MPU6050_GYRO_XOUT, raw, 6);

    gx = (int16_t)((raw[0] << 8) | raw[1]);
    gy = (int16_t)((raw[2] << 8) | raw[3]);
    gz = (int16_t)((raw[4] << 8) | raw[5]);

    gyro->x = (float)gx / GYRO_SCALE;
    gyro->y = (float)gy / GYRO_SCALE;
    gyro->z = (float)gz / GYRO_SCALE;
}

float MPU6050_GetTemp(void)
{
    uint8_t raw[2] = {0U};
    int16_t temp;

    MPU6050_ReadMulti(MPU6050_TEMP_OUT, raw, 2);

    temp = (int16_t)((raw[0] << 8) | raw[1]);

    return (float)temp / TEMP_SCALE + TEMP_OFFSET;
}

static int I2C3_ProbeAddr(uint8_t addr)
{
    uint32_t timeout;

    timeout = I2C_TIMEOUT_MAX;
    while (I2C_GetFlagStatus(I2C3, I2C_FLAG_BUSY))
    {
        if (--timeout == 0) return -1;
    }

    I2C_GenerateSTART(I2C3, ENABLE);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if (--timeout == 0) return -2;
    }

    I2C_Send7bitAddress(I2C3, addr << 1, I2C_Direction_Transmitter);
    timeout = I2C_TIMEOUT_MAX;
    while (!I2C_CheckEvent(I2C3, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if (--timeout == 0)
        {
            I2C_GenerateSTOP(I2C3, ENABLE);
            return -3;
        }
    }

    I2C_GenerateSTOP(I2C3, ENABLE);
    return 0;
}

void MPU6050_Init(void)
{
    g_mpu_ready = 0U;
    I2C3_Init();

    USART1_SendStr("MPU6050 init start\r\n");

    /* 扫描 0x68 和 0x69 */
    if (I2C3_ProbeAddr(0x68) == 0)
    {
        USART1_SendStr("  Device found at 0x68\r\n");
        g_mpu_addr = 0x68;
    }
    else if (I2C3_ProbeAddr(0x69) == 0)
    {
        USART1_SendStr("  Device found at 0x69\r\n");
        g_mpu_addr = 0x69;
    }
    else
    {
        USART1_SendStr("  No device found!\r\n");
        return;
    }

    /* 唤醒 MPU6050（退出睡眠模式） */
    if (I2C3_WriteReg(MPU6050_PWR_MGMT_1, 0x00) != 0)
    {
        USART1_SendStr("  Wakeup FAILED!\r\n");
        return;
    }

    /* 确认 WHO_AM_I */
    USART1_SendStr("  WHO_AM_I = 0x");
    USART1_SendHex8(MPU6050_ReadReg(MPU6050_WHO_AM_I));
    USART1_SendStr(" (expected 0x68)\r\n");

    /* 配置加速度计 ±2g, 陀螺仪 ±250°/s（都是默认值，显式设置） */
    if((I2C3_WriteReg(MPU6050_ACCEL_CONFIG, 0x00) != 0) ||
       (I2C3_WriteReg(MPU6050_GYRO_CONFIG, 0x00) != 0))
    {
        USART1_SendStr("  Sensor config FAILED!\r\n");
        return;
    }

    g_mpu_ready = 1U;
    USART1_SendStr("MPU6050 ready!\r\n");
}

uint8_t MPU6050_IsReady(void)
{
    return g_mpu_ready;
}
