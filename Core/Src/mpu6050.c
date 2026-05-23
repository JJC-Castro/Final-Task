#include "mpu6050.h"
#include "Soft_I2C.h"
#include "mpu6050_regs.h"

void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
    SOFT_I2C_Start();
    SOFT_I2C_SendByte(MPU6050_ADDRESS);
    SOFT_I2C_ReceiveAck();
    SOFT_I2C_SendByte(RegAddress);
    SOFT_I2C_ReceiveAck();
    SOFT_I2C_SendByte(Data);
    SOFT_I2C_ReceiveAck();
    SOFT_I2C_Stop();
}

uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
    uint8_t Data;
    
    SOFT_I2C_Start();
    SOFT_I2C_SendByte(MPU6050_ADDRESS);
    SOFT_I2C_ReceiveAck();
    SOFT_I2C_SendByte(RegAddress);
    SOFT_I2C_ReceiveAck();
    
    SOFT_I2C_Start();
    SOFT_I2C_SendByte(MPU6050_ADDRESS | 0x01);
    SOFT_I2C_ReceiveAck();
    Data = SOFT_I2C_ReceiveByte();
    SOFT_I2C_SendAck(1);
    SOFT_I2C_Stop();
    
    return Data;
}

int8_t MPU6050_WriteReg_HAL(unsigned char slave_addr, unsigned char reg_addr,
                            unsigned char length, unsigned char const *data)
{
    SOFT_I2C_Start();
    SOFT_I2C_SendByte((slave_addr << 1) | 0x00);
    if(SOFT_I2C_ReceiveAck() != 0) {
        SOFT_I2C_Stop();
        return -1;
    }
    
    SOFT_I2C_SendByte(reg_addr);
    if(SOFT_I2C_ReceiveAck() != 0) {
        SOFT_I2C_Stop();
        return -2;
    }
    
    for(unsigned char i = 0; i < length; i++) {
        SOFT_I2C_SendByte(data[i]);
        if(SOFT_I2C_ReceiveAck() != 0) {
            SOFT_I2C_Stop();
            return -3;
        }
    }
    
    SOFT_I2C_Stop();
    return 0;
}

int8_t MPU6050_ReadReg_HAL(unsigned char slave_addr, unsigned char reg_addr,
                           unsigned char length, unsigned char *data)
{
    SOFT_I2C_Start();
    SOFT_I2C_SendByte((slave_addr << 1) | 0x00);
    if(SOFT_I2C_ReceiveAck() != 0) {
        SOFT_I2C_Stop();
        return -1;
    }
    
    SOFT_I2C_SendByte(reg_addr);
    if(SOFT_I2C_ReceiveAck() != 0) {
        SOFT_I2C_Stop();
        return -2;
    }
    
    SOFT_I2C_Start();
    SOFT_I2C_SendByte((slave_addr << 1) | 0x01);
    if(SOFT_I2C_ReceiveAck() != 0) {
        SOFT_I2C_Stop();
        return -1;
    }
    
    for(unsigned char i = 0; i < length; i++) {
        uint8_t ack = (i == length - 1) ? 1 : 0;
        data[i] = SOFT_I2C_ReceiveByte();
        SOFT_I2C_SendAck(ack);
    }
    
    SOFT_I2C_Stop();
    return 0;
}

void MPU6050_Init(void)
{
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);
    MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x09);
    MPU6050_WriteReg(MPU6050_CONFIG, 0x03);
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);
    MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x18);
}

uint8_t MPU6050_GetID(void)
{
    return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
    uint8_t DataH, DataL;
    
    DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H);
    DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_L);
    *AccX = (DataH << 8) | DataL;
    
    DataH = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_H);
    DataL = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_L);
    *AccY = (DataH << 8) | DataL;
    
    DataH = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_H);
    DataL = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_L);
    *AccZ = (DataH << 8) | DataL;
    
    DataH = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H);
    DataL = MPU6050_ReadReg(MPU6050_GYRO_XOUT_L);
    *GyroX = (DataH << 8) | DataL;
    
    DataH = MPU6050_ReadReg(MPU6050_GYRO_YOUT_H);
    DataL = MPU6050_ReadReg(MPU6050_GYRO_YOUT_L);
    *GyroY = (DataH << 8) | DataL;
    
    DataH = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_H);
    DataL = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_L);
    *GyroZ = (DataH << 8) | DataL;
}
