/*
 * Exint.h
 *
 *  Created on: 2017-4-19
 *      Author: M�¶�������--�ƹ�
 *      ��ӭ�����Ա����̣�  https://shop111940119.taobao.com/?spm=2013.1.1000126.d21.403d34adZSGY21
 */

#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#include "AD2S1210.h"

Uint32 resCode;
int16 SpeedCmd;
int16 TorqueCmd;
int16 FlowCmd;   /* 钻井液流量，SCIB 0xBB；单位见 HVPM_Sensorless-Settings.h */
uint16_t Position;
int16 Velocitys;
uint8_t reg[10];
uint8_t Fault;
uint16_t Dos_temp;
//Uint16 IINCHIP_READ(Uint32 addr)
//{
//    Uint16  data;
//    *((Uint16*)FSMC_NEx_Addr) = (Uint16)addr;;
//    data = *((Uint16*)FSMC_NEx_Data);
//    return data;
//}
//

//void  IINCHIP_WRITE(Uint32 addr,Uint16 data)
//{
//    *((Uint16*)FSMC_NEx_Addr) = (Uint16)(addr);
//    *((Uint16*)FSMC_NEx_Data) = data;
//}



void AD2S1210_WRITE(uint8_t addr,uint8_t data)
{

  *((Uint16*)XINF_AD2S1210_CONF) = addr;
  *((Uint16*)XINF_AD2S1210_CONF) = data;
}


uint8_t AD2S1210_READ(uint8_t addr)
{
    uint8_t temp;
    *((Uint16*)XINF_AD2S1210_CONF) = addr;
    temp = *((Uint16*)XINF_AD2S1210_CONF);
    temp&=0xff;

  return temp;
}


Uint16 READ_Position(void)//��ȡλ��
{
    Uint16 position;
  //SMAPLE_H;
  //SMAPLE_L;
  position=AD2S1210_READ(0x80);
  position<<=8;
  position+=AD2S1210_READ(0x81);
  return position;
}

int READ_Velocity(void)//��ȡ�ٶ�
{
  int velocity;
  //SMAPLE_H;
  //SMAPLE_L;
  velocity=AD2S1210_READ(0x82);
  velocity<<=8;
  velocity|=AD2S1210_READ(0x83);
  return velocity;
}



void AD2S1210_Init(void)
{
    EALLOW;
    AD_RST_MUX = 0;//GPIO����
    AD_RST_DIR = 1;//���

    AD_CNAB_MUX = 0;
    AD_CNAB_DIR = 1;
    EDIS;


    AD_CNAB_H();
    AD_RST_H();  ///��λAD7606
    DELAY_US(10000);
    AD_RST_L();
    DELAY_US(1000);
}



