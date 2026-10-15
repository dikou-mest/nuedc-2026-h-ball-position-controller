#include "icm42688.h"
#include "delay.h"

#include <stddef.h>

/* ICM42688 Bank 0 registers. */
#define ICM42688_REG_DEVICE_CONFIG  0x11U
#define ICM42688_REG_TEMP_DATA1     0x1DU
#define ICM42688_REG_PWR_MGMT0      0x4EU
#define ICM42688_REG_GYRO_CONFIG0   0x4FU
#define ICM42688_REG_ACCEL_CONFIG0  0x50U
#define ICM42688_REG_WHO_AM_I       0x75U
#define ICM42688_REG_BANK_SEL       0x76U

#define ICM42688_WHO_AM_I_VALUE     0x47U
#define ICM42688_SOFT_RESET         0x01U
#define ICM42688_GYRO_CONFIG_VALUE  0x06U  /* +/-2000 dps, 1 kHz. */
#define ICM42688_ACCEL_CONFIG_VALUE 0x06U  /* +/-16 g, 1 kHz. */
#define ICM42688_PWR_MGMT0_VALUE    0x0FU  /* Accel and gyro low-noise. */

icm42688_raw_t ICM42688_RawData = {0};
volatile icm42688_status_t ICM42688_InitStatus = ICM42688_ERROR_BUS;
volatile icm42688_status_t ICM42688_ReadStatus = ICM42688_ERROR_BUS;
volatile uint8_t ICM42688_DetectedAddress = 0U;
volatile uint8_t ICM42688_InitStage = 0U;

static uint8_t ICM42688_ActiveAddress = ICM42688_I2C_ADDR;

static void ICM42688_I2CDelay(void)
{
    volatile uint32_t delay_count;

    delay_count = ICM42688_SOFT_I2C_DELAY_CYCLES;
    while(delay_count != 0U)
    {
        delay_count--;
    }
}

static void ICM42688_SCLHigh(void)
{
    GPIO_SetBits(ICM42688_SCL_GPIO_PORT, ICM42688_SCL_GPIO_PIN);
}

static void ICM42688_SCLLow(void)
{
    GPIO_ResetBits(ICM42688_SCL_GPIO_PORT, ICM42688_SCL_GPIO_PIN);
}

static void ICM42688_SDAHigh(void)
{
    GPIO_SetBits(ICM42688_SDA_GPIO_PORT, ICM42688_SDA_GPIO_PIN);
}

static void ICM42688_SDALow(void)
{
    GPIO_ResetBits(ICM42688_SDA_GPIO_PORT, ICM42688_SDA_GPIO_PIN);
}

static uint8_t ICM42688_SDARead(void)
{
    return (GPIO_ReadInputDataBit(ICM42688_SDA_GPIO_PORT,
                                  ICM42688_SDA_GPIO_PIN) != Bit_RESET) ?
           1U : 0U;
}

static void ICM42688_I2CStart(void)
{
    ICM42688_SDAHigh();
    ICM42688_SCLHigh();
    ICM42688_I2CDelay();
    ICM42688_SDALow();
    ICM42688_I2CDelay();
    ICM42688_SCLLow();
    ICM42688_I2CDelay();
}

static void ICM42688_I2CStop(void)
{
    ICM42688_SDALow();
    ICM42688_SCLLow();
    ICM42688_I2CDelay();
    ICM42688_SCLHigh();
    ICM42688_I2CDelay();
    ICM42688_SDAHigh();
    ICM42688_I2CDelay();
}

/* Returns 0 for ACK and 1 for NACK, matching the reference driver. */
static uint8_t ICM42688_I2CWaitACK(void)
{
    uint8_t nack;

    ICM42688_SDAHigh();
    ICM42688_I2CDelay();
    ICM42688_SCLHigh();
    ICM42688_I2CDelay();
    nack = ICM42688_SDARead();
    ICM42688_SCLLow();
    ICM42688_I2CDelay();

    return nack;
}

static void ICM42688_I2CSendACK(void)
{
    ICM42688_SCLLow();
    ICM42688_SDALow();
    ICM42688_I2CDelay();
    ICM42688_SCLHigh();
    ICM42688_I2CDelay();
    ICM42688_SCLLow();
    ICM42688_SDAHigh();
    ICM42688_I2CDelay();
}

static void ICM42688_I2CSendNACK(void)
{
    ICM42688_SCLLow();
    ICM42688_SDAHigh();
    ICM42688_I2CDelay();
    ICM42688_SCLHigh();
    ICM42688_I2CDelay();
    ICM42688_SCLLow();
    ICM42688_I2CDelay();
}

static void ICM42688_I2CSendByte(uint8_t data)
{
    uint8_t bit_index;

    for(bit_index = 0U; bit_index < 8U; bit_index++)
    {
        ICM42688_SCLLow();
        if((data & 0x80U) != 0U)
        {
            ICM42688_SDAHigh();
        }
        else
        {
            ICM42688_SDALow();
        }

        ICM42688_I2CDelay();
        ICM42688_SCLHigh();
        ICM42688_I2CDelay();
        ICM42688_SCLLow();
        data <<= 1U;
    }
}

static uint8_t ICM42688_I2CReadByte(uint8_t send_ack)
{
    uint8_t bit_index;
    uint8_t data;

    data = 0U;
    ICM42688_SDAHigh();

    for(bit_index = 0U; bit_index < 8U; bit_index++)
    {
        data <<= 1U;
        ICM42688_SCLLow();
        ICM42688_I2CDelay();
        ICM42688_SCLHigh();
        ICM42688_I2CDelay();
        if(ICM42688_SDARead() != 0U)
        {
            data |= 0x01U;
        }
        ICM42688_SCLLow();
        ICM42688_I2CDelay();
    }

    if(send_ack != 0U)
    {
        ICM42688_I2CSendACK();
    }
    else
    {
        ICM42688_I2CSendNACK();
    }

    return data;
}

void ICM42688_SoftI2C_Init(void)
{
    GPIO_InitTypeDef gpio_init;
    uint8_t pulse;

    RCC_AHB1PeriphClockCmd(ICM42688_SCL_GPIO_CLOCK |
                           ICM42688_SDA_GPIO_CLOCK,
                           ENABLE);

    GPIO_StructInit(&gpio_init);
    gpio_init.GPIO_Mode = GPIO_Mode_OUT;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init.GPIO_OType = GPIO_OType_OD;
    gpio_init.GPIO_PuPd = GPIO_PuPd_UP;

    gpio_init.GPIO_Pin = ICM42688_SCL_GPIO_PIN;
    GPIO_Init(ICM42688_SCL_GPIO_PORT, &gpio_init);

    gpio_init.GPIO_Pin = ICM42688_SDA_GPIO_PIN;
    GPIO_Init(ICM42688_SDA_GPIO_PORT, &gpio_init);

    ICM42688_SDAHigh();
    ICM42688_SCLHigh();
    ICM42688_I2CDelay();

    /* Release a slave that may have been left in the middle of a byte. */
    for(pulse = 0U; pulse < 9U; pulse++)
    {
        ICM42688_SCLLow();
        ICM42688_I2CDelay();
        ICM42688_SCLHigh();
        ICM42688_I2CDelay();
    }
    ICM42688_I2CStop();
}

icm42688_status_t ICM42688_WriteReg(uint8_t reg, uint8_t data)
{
    ICM42688_I2CStart();
    ICM42688_I2CSendByte((uint8_t)(ICM42688_ActiveAddress << 1U));
    if(ICM42688_I2CWaitACK() != 0U)
    {
        ICM42688_I2CStop();
        return ICM42688_ERROR_I2C;
    }

    ICM42688_I2CSendByte(reg);
    if(ICM42688_I2CWaitACK() != 0U)
    {
        ICM42688_I2CStop();
        return ICM42688_ERROR_I2C;
    }

    ICM42688_I2CSendByte(data);
    if(ICM42688_I2CWaitACK() != 0U)
    {
        ICM42688_I2CStop();
        return ICM42688_ERROR_I2C;
    }

    ICM42688_I2CStop();
    return ICM42688_OK;
}

icm42688_status_t ICM42688_ReadRegs(
    uint8_t reg,
    uint8_t *data,
    uint16_t length)
{
    uint16_t index;

    if((data == NULL) || (length == 0U))
    {
        return ICM42688_ERROR_PARAM;
    }

    ICM42688_I2CStart();
    ICM42688_I2CSendByte((uint8_t)(ICM42688_ActiveAddress << 1U));
    if(ICM42688_I2CWaitACK() != 0U)
    {
        ICM42688_I2CStop();
        return ICM42688_ERROR_I2C;
    }

    ICM42688_I2CSendByte(reg);
    if(ICM42688_I2CWaitACK() != 0U)
    {
        ICM42688_I2CStop();
        return ICM42688_ERROR_I2C;
    }

    ICM42688_I2CStart();
    ICM42688_I2CSendByte(
        (uint8_t)((ICM42688_ActiveAddress << 1U) | 0x01U));
    if(ICM42688_I2CWaitACK() != 0U)
    {
        ICM42688_I2CStop();
        return ICM42688_ERROR_I2C;
    }

    for(index = 0U; index < length; index++)
    {
        data[index] = ICM42688_I2CReadByte(
            (uint8_t)((index + 1U) < length));
    }

    ICM42688_I2CStop();
    return ICM42688_OK;
}

icm42688_status_t ICM42688_ReadReg(uint8_t reg, uint8_t *data)
{
    return ICM42688_ReadRegs(reg, data, 1U);
}

icm42688_status_t ICM42688_ReadWhoAmI(uint8_t *id)
{
    return ICM42688_ReadReg(ICM42688_REG_WHO_AM_I, id);
}

icm42688_status_t ICM42688_Init(void)
{
    uint8_t id;
    uint8_t pwr_check;
    uint8_t retry;
    uint8_t address_index;
    static const uint8_t addresses[2] = {0x68U, 0x69U};
    icm42688_status_t status;

    ICM42688_InitStage = 1U;
    ICM42688_DetectedAddress = 0U;
    ICM42688_SoftI2C_Init();
    Delay_ms(20U);

    /* Probe both legal addresses and retry while the sensor powers up. */
    ICM42688_InitStage = 2U;
    status = ICM42688_ERROR_I2C;
    for(retry = 0U; retry < ICM42688_INIT_RETRY_COUNT; retry++)
    {
        for(address_index = 0U; address_index < 2U; address_index++)
        {
            ICM42688_ActiveAddress = addresses[address_index];
            status = ICM42688_ReadWhoAmI(&id);
            if((status == ICM42688_OK) &&
               (id == ICM42688_WHO_AM_I_VALUE))
            {
                ICM42688_DetectedAddress = ICM42688_ActiveAddress;
                break;
            }
        }

        if(ICM42688_DetectedAddress != 0U)
        {
            break;
        }

        Delay_ms(ICM42688_INIT_RETRY_DELAY_MS);
        ICM42688_SoftI2C_Init();
    }

    if(ICM42688_DetectedAddress == 0U)
    {
        return status;
    }

    ICM42688_InitStage = 3U;
    /*
     * The device can reset before acknowledging the data byte.  The
     * reference driver intentionally ignores this transaction's result.
     */
    (void)ICM42688_WriteReg(ICM42688_REG_DEVICE_CONFIG,
                            ICM42688_SOFT_RESET);
    Delay_ms(50U);

    /* Release the software bus, then wait for the reset device to respond. */
    ICM42688_SoftI2C_Init();
    status = ICM42688_ERROR_I2C;
    for(retry = 0U; retry < 10U; retry++)
    {
        status = ICM42688_ReadWhoAmI(&id);
        if((status == ICM42688_OK) &&
           (id == ICM42688_WHO_AM_I_VALUE))
        {
            break;
        }
        Delay_ms(10U);
    }
    if(status != ICM42688_OK)
    {
        return status;
    }
    if(id != ICM42688_WHO_AM_I_VALUE)
    {
        return ICM42688_ERROR_ID;
    }

    ICM42688_InitStage = 4U;
    status = ICM42688_WriteReg(ICM42688_REG_BANK_SEL, 0x00U);

    /* Enable low-noise mode and verify it, as in the reference driver. */
    pwr_check = 0U;
    for(retry = 0U;
        (retry < 5U) && (status == ICM42688_OK);
        retry++)
    {
        status = ICM42688_WriteReg(ICM42688_REG_PWR_MGMT0,
                                   ICM42688_PWR_MGMT0_VALUE);
        Delay_ms(2U);
        if(status == ICM42688_OK)
        {
            status = ICM42688_ReadReg(ICM42688_REG_PWR_MGMT0,
                                      &pwr_check);
        }
        if((status == ICM42688_OK) &&
           (pwr_check == ICM42688_PWR_MGMT0_VALUE))
        {
            break;
        }
        status = ICM42688_OK;
    }
    if((status != ICM42688_OK) ||
       (pwr_check != ICM42688_PWR_MGMT0_VALUE))
    {
        return (status != ICM42688_OK) ? status : ICM42688_ERROR_I2C;
    }

    status = ICM42688_WriteReg(ICM42688_REG_ACCEL_CONFIG0,
                               ICM42688_ACCEL_CONFIG_VALUE);
    if(status == ICM42688_OK)
    {
        status = ICM42688_WriteReg(ICM42688_REG_GYRO_CONFIG0,
                                   ICM42688_GYRO_CONFIG_VALUE);
    }
    if(status != ICM42688_OK)
    {
        return status;
    }

    Delay_ms(50U);
    ICM42688_InitStage = 5U;
    return ICM42688_OK;
}

static int16_t ICM42688_ToInt16(uint8_t high_byte, uint8_t low_byte)
{
    return (int16_t)(((uint16_t)high_byte << 8U) |
                     (uint16_t)low_byte);
}

icm42688_status_t ICM42688_ReadRaw(icm42688_raw_t *raw)
{
    uint8_t buffer[14];
    icm42688_status_t status;

    if(raw == NULL)
    {
        return ICM42688_ERROR_PARAM;
    }

    status = ICM42688_ReadRegs(ICM42688_REG_TEMP_DATA1,
                               buffer,
                               (uint16_t)sizeof(buffer));
    if(status != ICM42688_OK)
    {
        return status;
    }

    raw->temperature = ICM42688_ToInt16(buffer[0], buffer[1]);
    raw->accel_x = ICM42688_ToInt16(buffer[2], buffer[3]);
    raw->accel_y = ICM42688_ToInt16(buffer[4], buffer[5]);
    raw->accel_z = ICM42688_ToInt16(buffer[6], buffer[7]);
    raw->gyro_x = ICM42688_ToInt16(buffer[8], buffer[9]);
    raw->gyro_y = ICM42688_ToInt16(buffer[10], buffer[11]);
    raw->gyro_z = ICM42688_ToInt16(buffer[12], buffer[13]);

    return ICM42688_OK;
}

void ICM42688_Update(void)
{
    if(ICM42688_InitStatus != ICM42688_OK)
    {
        return;
    }

    ICM42688_ReadStatus = ICM42688_ReadRaw(&ICM42688_RawData);
}
