/*
 * Exint.h
 *
 *  Created on: 2017-4-19
 *      Author: M新动力电子--科工
 *      欢迎访问淘宝店铺：  https://shop111940119.taobao.com/?spm=2013.1.1000126.d21.403d34adZSGY21
 */

#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File
#include "xintf.h"

AD760xP AD7606 ={{0},0,0};


void InitXintf16Gpio()
{
     EALLOW;
     GpioCtrlRegs.GPCMUX1.bit.GPIO64 = 3;  // XD15
     GpioCtrlRegs.GPCMUX1.bit.GPIO65 = 3;  // XD14
     GpioCtrlRegs.GPCMUX1.bit.GPIO66 = 3;  // XD13
     GpioCtrlRegs.GPCMUX1.bit.GPIO67 = 3;  // XD12
     GpioCtrlRegs.GPCMUX1.bit.GPIO68 = 3;  // XD11
     GpioCtrlRegs.GPCMUX1.bit.GPIO69 = 3;  // XD10
     GpioCtrlRegs.GPCMUX1.bit.GPIO70 = 3;  // XD19
     GpioCtrlRegs.GPCMUX1.bit.GPIO71 = 3;  // XD8
     GpioCtrlRegs.GPCMUX1.bit.GPIO72 = 3;  // XD7
     GpioCtrlRegs.GPCMUX1.bit.GPIO73 = 3;  // XD6
     GpioCtrlRegs.GPCMUX1.bit.GPIO74 = 3;  // XD5
     GpioCtrlRegs.GPCMUX1.bit.GPIO75 = 3;  // XD4
     GpioCtrlRegs.GPCMUX1.bit.GPIO76 = 3;  // XD3
     GpioCtrlRegs.GPCMUX1.bit.GPIO77 = 3;  // XD2
     GpioCtrlRegs.GPCMUX1.bit.GPIO78 = 3;  // XD1
     GpioCtrlRegs.GPCMUX1.bit.GPIO79 = 3;  // XD0

     GpioCtrlRegs.GPBMUX1.bit.GPIO40 = 3;  // XA0/XWE1n
     GpioCtrlRegs.GPBMUX1.bit.GPIO41 = 3;  // XA1
     GpioCtrlRegs.GPBMUX1.bit.GPIO42 = 3;  // XA2
     GpioCtrlRegs.GPBMUX1.bit.GPIO43 = 3;  // XA3
     GpioCtrlRegs.GPBMUX1.bit.GPIO44 = 3;  // XA4
//     GpioCtrlRegs.GPBMUX1.bit.GPIO45 = 3;  // XA5
//     GpioCtrlRegs.GPBMUX1.bit.GPIO46 = 3;  // XA6
//     GpioCtrlRegs.GPBMUX1.bit.GPIO47 = 3;  // XA7
//
//     GpioCtrlRegs.GPCMUX2.bit.GPIO80 = 3;  // XA8
//     GpioCtrlRegs.GPCMUX2.bit.GPIO81 = 3;  // XA9
//     GpioCtrlRegs.GPCMUX2.bit.GPIO82 = 3;  // XA10
//     GpioCtrlRegs.GPCMUX2.bit.GPIO83 = 3;  // XA11
//     GpioCtrlRegs.GPCMUX2.bit.GPIO84 = 3;  // XA12
//     GpioCtrlRegs.GPCMUX2.bit.GPIO85 = 3;  // XA13
//     GpioCtrlRegs.GPCMUX2.bit.GPIO86 = 3;  // XA14
//     GpioCtrlRegs.GPCMUX2.bit.GPIO87 = 3;  // XA15
//     GpioCtrlRegs.GPBMUX1.bit.GPIO39 = 3;  // XA16

//CAN SCI 使用
//     GpioCtrlRegs.GPAMUX2.bit.GPIO31 = 3;  // XA17
//     GpioCtrlRegs.GPAMUX2.bit.GPIO30 = 3;  // XA18
//     GpioCtrlRegs.GPAMUX2.bit.GPIO29 = 3;  // XA19

//     GpioCtrlRegs.GPBMUX1.bit.GPIO34 = 3;  // XREADY
     GpioCtrlRegs.GPBMUX1.bit.GPIO35 = 3;  // XRNW
     GpioCtrlRegs.GPBMUX1.bit.GPIO38 = 3;  // XWE0  写控制引脚

     GpioCtrlRegs.GPBMUX1.bit.GPIO36 = 3;  // XZCS0
//     GpioCtrlRegs.GPBMUX1.bit.GPIO37 = 3;  // XZCS7
//     GpioCtrlRegs.GPAMUX2.bit.GPIO28 = 3;  // XZCS6
     EDIS;
}

//###########################################################################
/*  外扩总线 ： XZCS0 控制 CH139 ,XA3 XA4
 *  配置总线时序
 * */
//---------------------------------------------------------------------------------------------
void init_zone0(void)
{
	// Configure the GPIO for XINTF with a 16-bit data bus
	// This function is in DSP2833x_Xintf.c
	InitXintf16Gpio();  // 注意该官方库函数有所修改，仅初始化FT2232HL用到的IO口

	EALLOW;
    // Make sure the XINTF clock is enabled
	SysCtrlRegs.PCLKCR3.bit.XINTFENCLK = 1;

    // All Zones---------------------------------
    // Timing for all zones based on XTIMCLK = SYSCLKOUT
    XintfRegs.XINTCNF2.bit.XTIMCLK = 0;
    // Buffer up to 3 writes
    XintfRegs.XINTCNF2.bit.WRBUFF = 3;
    // XCLKOUT is enabled
    XintfRegs.XINTCNF2.bit.CLKOFF = 0;
    // XCLKOUT = XTIMCLK
    XintfRegs.XINTCNF2.bit.CLKMODE = 0;

    // Zone 0------------------------------------
    // When using ready, ACTIVE must be 1 or greater
    // Lead must always be 1 or greater
    // Zone write timing
    XintfRegs.XTIMING0.bit.XWRLEAD = 3;   //1
    XintfRegs.XTIMING0.bit.XWRACTIVE = 7; //2
    XintfRegs.XTIMING0.bit.XWRTRAIL = 3;  //1
    // Zone read timing
    XintfRegs.XTIMING0.bit.XRDLEAD = 3;  //1
    XintfRegs.XTIMING0.bit.XRDACTIVE = 7;//3
    XintfRegs.XTIMING0.bit.XRDTRAIL = 2;  //0

    // don't double all Zone read/write lead/active/trail timing
    XintfRegs.XTIMING0.bit.X2TIMING = 1;//-------0

    // Zone will not sample XREADY signal
    XintfRegs.XTIMING0.bit.USEREADY = 0;
    XintfRegs.XTIMING0.bit.READYMODE = 0;

    // 1,1 = x16 data bus
    // 0,1 = x32 data bus
    // other values are reserved
    XintfRegs.XTIMING0.bit.XSIZE = 3;

    EDIS;

//    EALLOW;
//    // All Zones---------------------------------
//    // Timing for all zones based on XTIMCLK = SYSCLKOUT
//    XintfRegs.XINTCNF2.bit.XTIMCLK = 0;//0
//    // Buffer up to 3 writes
//    XintfRegs.XINTCNF2.bit.WRBUFF = 3;
//    // XCLKOUT is enabled
//    XintfRegs.XINTCNF2.bit.CLKOFF = 0;
//    // XCLKOUT = XTIMCLK
//    XintfRegs.XINTCNF2.bit.CLKMODE = 0;
//
//    // Zone 0------------------------------------
//    // When using ready, ACTIVE must be 1 or greater
//    // Lead must always be 1 or greater
//    // Zone write timing
//    XintfRegs.XTIMING0.bit.XWRLEAD = 1;
//    XintfRegs.XTIMING0.bit.XWRACTIVE = 7; //2
//    XintfRegs.XTIMING0.bit.XWRTRAIL = 1;
//    // Zone read timing
//    XintfRegs.XTIMING0.bit.XRDLEAD = 1;  //1
//    XintfRegs.XTIMING0.bit.XRDACTIVE = 7;//3
//    XintfRegs.XTIMING0.bit.XRDTRAIL = 0;  //0
//
//    // don't double all Zone read/write lead/active/trail timing
//    XintfRegs.XTIMING0.bit.X2TIMING = 0;//-------0
//
//    // Zone will not sample XREADY signal
//    XintfRegs.XTIMING0.bit.USEREADY = 0;
//    XintfRegs.XTIMING0.bit.READYMODE = 0;
//
//    // 1,1 = x16 data bus
//    // 0,1 = x32 data bus
//    // other values are reserved
//    XintfRegs.XTIMING0.bit.XSIZE = 3;
//
//    EDIS;

   //Force a pipeline flush to ensure that the write to
   //the last register configured occurs before returning.
   asm(" RPT #7 || NOP");
}

void HIGH_Speed_XINTF()
{
    EALLOW;
    // All Zones---------------------------------
    // Timing for all zones based on XTIMCLK = SYSCLKOUT
    XintfRegs.XINTCNF2.bit.XTIMCLK = 0;
    // Buffer up to 3 writes
    XintfRegs.XINTCNF2.bit.WRBUFF = 3;
    // XCLKOUT is enabled
    XintfRegs.XINTCNF2.bit.CLKOFF = 0;
    // XCLKOUT = XTIMCLK
    XintfRegs.XINTCNF2.bit.CLKMODE = 0;

    // Zone 0------------------------------------
    // When using ready, ACTIVE must be 1 or greater
    // Lead must always be 1 or greater
    // Zone write timing
    XintfRegs.XTIMING0.bit.XWRLEAD = 1;
    XintfRegs.XTIMING0.bit.XWRACTIVE = 2; //2
    XintfRegs.XTIMING0.bit.XWRTRAIL = 1;
    // Zone read timing
    XintfRegs.XTIMING0.bit.XRDLEAD = 1;  //1
    XintfRegs.XTIMING0.bit.XRDACTIVE = 3;//3
    XintfRegs.XTIMING0.bit.XRDTRAIL = 0;  //0

    // don't double all Zone read/write lead/active/trail timing
    XintfRegs.XTIMING0.bit.X2TIMING = 1;//-------0

    // Zone will not sample XREADY signal
    XintfRegs.XTIMING0.bit.USEREADY = 0;
    XintfRegs.XTIMING0.bit.READYMODE = 0;

    // 1,1 = x16 data bus
    // 0,1 = x32 data bus
    // other values are reserved
    XintfRegs.XTIMING0.bit.XSIZE = 3;

    EDIS;

    asm(" RPT #7 || NOP");
}


//-----------------------------AD7606相关操作---------------------------------

//#################################################
//pwm 10K 频率，中央对其PWM模式（即计数器增减模式）
//PWM4A 周期触发AD7606 的CNA CNB 引脚
//《TMS320x2802x,2803xPiccolo Enhanced Pulse Width Modulator(ePWM)Module.pdf》
//PWM有八个模块组成
//这里主要用到了 TB  AQ DB 三个模块，请结合手册看相应的模块功能
//这里初始化，类似手册的P50图形
//-----------------------------------------------
//2Hz调制，PWM中间对其模式，PWMCLK = 150M/2/载波频率 - 1
#define PWM_FRE (75000000/1792/2 - 1)  // 1792 =  (HSPCLKDIV × CLKDIV) = 14X128

void InitEPWM4A(void)
{
	volatile struct EPWM_REGS *PWMDef = &EPwm4Regs;
	//配置GPIO6 为 PWM4A功能引脚
	EALLOW;
	GpioCtrlRegs.GPAPUD.bit.GPIO6  = 1;    // Disable pull-up on GPIO40 (EPWM7A)
	GpioCtrlRegs.GPAMUX1.bit.GPIO6 = 1;    // Configure GPIO40 as EPWM7A
	EDIS;


	EALLOW;
		//T_PWM =2 x TBPRD x T_TBCLK
		PWMDef->TBPRD = PWM_FRE;	 //频率
		//   Setup compare
		PWMDef->CMPA.half.CMPA = 0;  //PWMxA占空比
		PWMDef->CMPB = 0;  //PWMxB占空比

		PWMDef->TBPHS.half.TBPHS = 0x0000;            // Phase is 0
		PWMDef->TBCTR = 0x0000;                       // Clear counter

		// Setup TBCLK
		PWMDef->TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Count up down，中间对其计数模式
		PWMDef->TBCTL.bit.PHSEN = TB_DISABLE;        // Disable phase loading
		PWMDef->TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;

		//TBCLK = SYSCLKOUT / (HSPCLKDIV × CLKDIV)
		//详见PWM手册P91 的 HSPCLKDIV 和 CLKDIV 分频系数对应的分频参数
		PWMDef->TBCTL.bit.HSPCLKDIV = 7;       //  7->14分频
		PWMDef->TBCTL.bit.CLKDIV =    7;       //  7->128分频

		//见P54 ----->Figure 31. Configuration Options for the Dead-Band Submodule
		PWMDef->DBCTL.bit.OUT_MODE = DB_DISABLE;	    //S1 = 0; S0 = 0 关闭死区控制

		// Set actions 设置输出，即为当TBCTR到达CxU/CxD时，PWM引脚输出的高低电平
		PWMDef->AQCTLA.bit.CAU = AQ_SET ;
		PWMDef->AQCTLA.bit.CAD = AQ_CLEAR;
//		PWMDef->AQCTLB.bit.CBU = AQ_SET ;
//		PWMDef->AQCTLB.bit.CBD = AQ_CLEAR;
	EDIS;

	PWMDef->CMPA.half.CMPA = PWM_FRE>>8; //占空比
}




//-----------------BUSY 中断-------------------------
//###########################################################################
//外部中断，下降沿检测
//开启XINT3外部中断

//      28335共计有8个外部中断，XINT1--XINT7 和 XINT13(和定时器1复用)，重点看以下2点：
//      GPIO32--GPIO63 只能配置外部中断 3-7；
//      GPIO0--GPIO32  只能配置到 外部中断1-2 或者13；
//---------------------------------------------------------------------------------------------
void ExInt_AD_BUSY(void)
{
	EALLOW;
	AD_BUSY_MUX = 0;
	AD_BUSY_DIR = 0;
	AD_BUSY_QSEL= 0;
	EDIS;

	EALLOW;
	GpioIntRegs.GPIOXINT4SEL.bit.GPIOSEL = (EXINT_AD_BUSY_NUM % 32);  //XINT4 定位到哪个引脚中断
	EDIS;

	//中断触发极性
	XIntruptRegs.XINT4CR.bit.POLARITY = 2;                 // 1为上升沿，0和2为下降沿，3为双边沿

	//中断配置步骤-----1,开启模块中断使能，
	XIntruptRegs.XINT4CR.bit.ENABLE = 1;                   // Enable XINT4

	//中断配置步骤-----2，重映射中断服务函数
	EALLOW;
    PieVectTable.XINT4 = &xint4_isr;
	EDIS;
	//中断配置步骤-----3，连接CPU中断矩阵Y
	IER |= M_INT12;                                           // Enable CPU INT12
	//中断配置步骤-----4，连接CPU中断矩阵X
	PieCtrlRegs.PIEIER12.bit.INTx2 = 1;                       // Enable PIE Gropu12 INT2  //XINT4
}



//-----------------BUSY 中断-------------------------
//###########################################################################
//外部中断，下降沿检测
//开启XINT3外部中断

//      28335共计有8个外部中断，XINT1--XINT7 和 XINT13(和定时器1复用)，重点看以下2点：
//      GPIO32--GPIO63 只能配置外部中断 3-7；
//      GPIO0--GPIO32  只能配置到 外部中断1-2 或者13；
//---------------------------------------------------------------------------------------------
void ExInt_FPGA_BUSY(void)
{
	EALLOW;
	FPGA_BUSY_MUX = 0;
	FPGA_BUSY_DIR = 0;
	FPGA_BUSY_QSEL= 0;
	EDIS;

	EALLOW;
	GpioIntRegs.GPIOXINT4SEL.bit.GPIOSEL = (EXINT_FPGA_NUM % 32);  //XINT4 定位到哪个引脚中断
	EDIS;

	//中断触发极性
	XIntruptRegs.XINT4CR.bit.POLARITY = 2;                 // 1为上升沿，0和2为下降沿，3为双边沿

	//中断配置步骤-----1,开启模块中断使能，
	XIntruptRegs.XINT4CR.bit.ENABLE = 1;                   // Enable XINT4

	//中断配置步骤-----2，重映射中断服务函数
	EALLOW;
    PieVectTable.XINT4 = &xint4_isr;
	EDIS;
	//中断配置步骤-----3，连接CPU中断矩阵Y
	IER |= M_INT12;                                           // Enable CPU INT12
	//中断配置步骤-----4，连接CPU中断矩阵X
	PieCtrlRegs.PIEIER12.bit.INTx2 = 1;                       // Enable PIE Gropu12 INT2  //XINT4
}


//###########################################################################
//
//---------------------------------------------------------------------------------------------
interrupt void xint4_isr(void)
{
	char i;
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP12;//清除中断Group的标识位
}



