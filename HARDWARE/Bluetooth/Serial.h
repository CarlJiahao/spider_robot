#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);
int charArray2Int(char *str);
int strToInt(const char *str);

uint8_t Serial_GetRxFlag(void);//单次接收完成标志位获取 return:1：为接收完成  0：接收未完成
uint8_t Serial_GetRxData(void);//接收数据转移函数 return: 接收到的数

#endif
