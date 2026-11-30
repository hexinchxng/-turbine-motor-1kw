/*
 * Exint.h
 *
 *  Created on: 2017-4-6
 *      Author: M新动力电子--科工
 *      欢迎访问淘宝店铺：  https://shop111940119.taobao.com/?spm=2013.1.1000126.d21.403d34adZSGY21
 */
#ifndef __AD2S1210_H
#define __AD2S1210_H

#define Uint8 unsigned char
#define uint8_t unsigned char
#define uint16_t Uint16
#define uint32_t Uint32

//---------------------正序黑色模块+转接板------------
//74HC139D 的CS1
//A4 A3 = 01
#define XINF_AD2S1210_POS     ((Uint32)(0x4008))      //A2 A1 = 00
#define XINF_AD2S1210_SP     ((Uint32)(0x4008|0x04))  //A2 A1 = 10
#define XINF_AD2S1210_CONF   ((Uint32)(0x4008|0x06))  //A2 A1 = 11


//RST  GPIO35
#define AD_RST_GPIO GPIO35
#define AD_RST_MUX GpioCtrlRegs.GPBMUX1.bit.AD_RST_GPIO
#define AD_RST_DIR GpioCtrlRegs.GPBDIR.bit.AD_RST_GPIO
#define AD_RST_PUD GpioCtrlRegs.GPBPUD.bit.AD_RST_GPIO
#define AD_RST_H() GpioDataRegs.GPBSET.bit.AD_RST_GPIO =1
#define AD_RST_L() GpioDataRegs.GPBCLEAR.bit.AD_RST_GPIO =1

//BUSY  GPIO57----需定义为外部中断
#define EXINT_AD_BUSY_NUM 57
#define AD_BUSY_GPIO GPIO57
#define AD_BUSY_MUX GpioCtrlRegs.GPBMUX2.bit.AD_BUSY_GPIO
#define AD_BUSY_DIR GpioCtrlRegs.GPBDIR.bit.AD_BUSY_GPIO
#define AD_BUSY_PUD GpioCtrlRegs.GPBPUD.bit.AD_BUSY_GPIO
#define AD_BUSY_QSEL GpioCtrlRegs.GPBQSEL2.bit.AD_BUSY_GPIO

//CNAB -- PWM4A/GPIO6，硬件PWM功能
#define AD_CNAB_GPIO GPIO6
#define AD_CNAB_MUX GpioCtrlRegs.GPAMUX1.bit.AD_CNAB_GPIO
#define AD_CNAB_DIR GpioCtrlRegs.GPADIR.bit.AD_CNAB_GPIO
#define AD_CNAB_PUD GpioCtrlRegs.GPAPUD.bit.AD_CNAB_GPIO
#define AD_CNAB_QSEL GpioCtrlRegs.GPAQSEL1.bit.AD_CNAB_GPIO
#define AD_CNAB_H() GpioDataRegs.GPASET.bit.AD_CNAB_GPIO =1
#define AD_CNAB_L() GpioDataRegs.GPACLEAR.bit.AD_CNAB_GPIO =1

extern  Uint32 resCode;
extern uint16_t Position;
extern int16 Velocitys;
extern uint8_t reg[10];
extern uint8_t Fault;
extern uint16_t Dos_temp;

void AD2S1210_WRITE(Uint8 addr,Uint8 data);
Uint8 AD2S1210_READ(Uint8 addr);
Uint16 READ_Position(void);//读取位置
int READ_Velocity(void);//读取速度
void AD2S1210_Init(void);



#endif

