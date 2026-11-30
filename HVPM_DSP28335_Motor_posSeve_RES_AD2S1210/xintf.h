/*
 * Exint.h
 *
 *  Created on: 2017-4-6
 *      Author: M新动力电子--科工
 *      欢迎访问淘宝店铺：  https://shop111940119.taobao.com/?spm=2013.1.1000126.d21.403d34adZSGY21
 */
#ifndef __XINTF_H
#define __XINTF_H

#define     __IO    volatile                  /*!< defines 'read / write' permissions   */
#define Uint8 unsigned char
#define uint8_t unsigned char
#define uint16_t Uint16
#define uint32_t Uint32
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void HIGH_Speed_XINTF(void);
void init_zone0(void);
void FT2232H_IO_Init(void);
void ExInt_AD_BUSY(void);
interrupt void xint4_isr(void);
void InitEPWM4A(void);
void AD7606_Init(void);
void ExInt_FPGA_BUSY(void);

#define DATA_LEN 1  //数组深度
//------------------------------------------------------------------------->
typedef struct AD760xPara
{
	short int  CHn[8][DATA_LEN];//8个通道，每个深度 DATA_LEN
	short int  CH_All[18];//各通道数组
	uint16_t  R_index;   //写入CHn 数组的 索引
	uint16_t  W_index;   //读出CHn 数组的 索引
	char DMASend ;
}AD760xP;

extern AD760xP AD7606;

//-----------------FT2232HL---------------------
typedef struct
{
__IO uint16_t dataWR;
}
AD7606_TypeDef;

//定义FSMC访问地址 FT
//A4 A3 = 11
#define AD7606_FT_Base  ((uint8_t)(0x4018 ))// XA4 XA3 = b'11
#define AD7606_FT_FSMC   ((AD7606_TypeDef *) AD7606_FT_Base)

//FT RXF 连接到GPIO
#define FT_RXF_GPIO GPIO55
#define FT_RXF_MUX GpioCtrlRegs.GPBMUX2.bit.FT_RXF_GPIO
#define FT_RXF_DIR GpioCtrlRegs.GPBDIR.bit.FT_RXF_GPIO
#define FT_RXF_PUD GpioCtrlRegs.GPBPUD.bit.FT_RXF_GPIO
#define FT_RXF_QSEL GpioCtrlRegs.GPBQSEL1.bit.FT_RXF_GPIO
#define rFT_RXF_DAT()  GpioDataRegs.GPBDAT.bit.FT_RXF_GPIO


//-----------------AD7606定义----------------------------
//定义FSMC访问地址 AD7606_CS0
//A4 A3 = 00
#define AD7606_Base  ((uint8_t)(0x4000 ))// XA4 XA3 = b'00
#define AD7606_CS0_FSMC   ((AD7606_TypeDef *) AD7606_Base)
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

//AD_EN1
#define AD_EN1_GPIO GPIO9
#define AD_EN1_MUX GpioCtrlRegs.GPAMUX1.bit.AD_EN1_GPIO
#define AD_EN1_DIR GpioCtrlRegs.GPADIR.bit.AD_EN1_GPIO
#define AD_EN1_PUD GpioCtrlRegs.GPAPUD.bit.AD_EN1_GPIO
#define AD_EN1_H() GpioDataRegs.GPASET.bit.AD_EN1_GPIO =1
#define AD_EN1_L() GpioDataRegs.GPACLEAR.bit.AD_EN1_GPIO =1

//AD_EN2
#define AD_EN2_GPIO GPIO11
#define AD_EN2_MUX GpioCtrlRegs.GPAMUX1.bit.AD_EN2_GPIO
#define AD_EN2_DIR GpioCtrlRegs.GPADIR.bit.AD_EN2_GPIO
#define AD_EN2_PUD GpioCtrlRegs.GPAPUD.bit.AD_EN2_GPIO
#define AD_EN2_QSEL GpioCtrlRegs.GPAQSEL1.bit.AD_EN2_GPIO
#define AD_EN2_H() GpioDataRegs.GPASET.bit.AD_EN2_GPIO =1
#define AD_EN2_L() GpioDataRegs.GPACLEAR.bit.AD_EN2_GPIO =1

//INT FPGA  GPIO49----需定义为外部中断
#define EXINT_FPGA_NUM 49
#define FPGA_BUSY_GPIO GPIO49
#define FPGA_BUSY_MUX GpioCtrlRegs.GPBMUX2.bit.FPGA_BUSY_GPIO
#define FPGA_BUSY_DIR GpioCtrlRegs.GPBDIR.bit.FPGA_BUSY_GPIO
#define FPGA_BUSY_PUD GpioCtrlRegs.GPBPUD.bit.FPGA_BUSY_GPIO
#define FPGA_BUSY_QSEL GpioCtrlRegs.GPBQSEL2.bit.FPGA_BUSY_GPIO

#endif //__XINTF_H

