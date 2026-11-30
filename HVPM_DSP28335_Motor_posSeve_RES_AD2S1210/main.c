/* ==============================================================================
 * ###############################################################################
AD2S1210旋变反馈，三闭环伺服电机程序
请先运行eg2双闭环程序成功后，再运行该例程

   电机核心代码说明： 一个低脉冲先触发AD2S1210，再读取角度、读取速度。利用该角度与速度，进行FOC算法计算。
                      在mainIST中断服务函数里，提供了6步FOC步骤的注释说明

###############################################################################
基于28335的旋变PMSM电机控制例程，
硬件组成：DSP28335对插AD2S1210模块+ IR2136驱动板（或者IPM驱动板） + 48V 旋变PMSM电机（或者220V高压旋变电机）  +  48V电源(或者IPM驱动板高压电源+24V电源)   + 相关配线

配套我们提供电机的旋变信号定义： 黑REF+ 黑白REF-  绿SIN+  绿白SIN- 红COS+ 红白COS-

28335控制板的J2跳线帽（位于板子靠上中间）靠左短接；
28335的P203与JP2连接驱动板； 注意DSP28335 EU2隔离通信/网口控制板由于功耗较大，需要单独给EU2版本提供5V电源（从黑色电源座或者USB口），而不从驱动板的JP2取电
###############################################################################


###############################################################################
//串口上传参数，配合图形软件使用--------------------------------
//进行图形观测，需在主循环里 A0任务 调用  DrawLine()函数
//1.波特率1450000bps，  2.通道数设置 和 实际上传通道数一致，本例程设置的通道数为4
//DrawLine函数上传格式  ： 参数数量 +  参数1  + 参数2 。。。。。 + 校验 ， （2个byte为1个参数，高位在前）
###############################################################################


注意1： 该例程上电自动运行，（在Settings.H  ，有设置P601的电压判断，满足条件才运行）
注意2： 若运行中，由于修改过的代码等因素造成  电机抖动严重或者其他不正常现象，立即切断驱动电源，进行问题排除


//位置的给定
pos_info posMotor={
		0,
		0,
		{2*T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE},//目标到达后电机停止的时间
		{0,        1,      2,      5,      25,     -25,    -1},//位置，单位圈，正负代表正反转
		{300,      300,    300,    300,    500,   500,   500}  //速度，单位RPM（转每分钟）
};



=================================================================================  */

// Include header files used in the main function
#include "PeripheralHeaderIncludes.h"  // 设置路径，能找到库文件定义 "${CONTROLSUITE_HVMOTOR_ROOT}/development_kits/~SupportFiles/F2833x_headers"
#include "HVPM_Sensorless-Settings.h"
#include "IQmathLib.h"
#include "HVPM_Sensorless.h"
#include <math.h>
#include "sci_base.h"
#include "TM1650_IIC.h"

#include "pid_grando.h"
#include "pid_reg3.h"

#include "AD2S1210.h"
#include "xintf.h"

#define DRAWLINE_CHECK 1 // 和校验设置为1采用高刷串口图形软件  ， CRC为0 采用3B laview串口图形软件

//###############################################################################
//选择MOTOR1  ，DSP28335的P203 接排线至驱动板的P203
#define MOTOR1 1
#define MOTOR_TYPE MOTOR1

// Used for running BackGround in flash, and ISR in RAM
extern Uint16 *RamfuncsLoadStart, *RamfuncsLoadEnd, *RamfuncsRunStart;
//#ifdef DSP28335_FLASH
//#pragma CODE_SECTION(MainISR,"ramfuncs");
//#pragma CODE_SECTION(OffsetISR,"ramfuncs");
//#endif

typedef struct {
                    _iq ElecTheta;       // Output: Motor Electrical angle (Q24)
                    _iq MechTheta;       // Output: Motor Mechanical Angle (Q24)
                    _iq RawTheta;        // Variable: Raw position data from resolver (Q0)
                    _iq Speed;           // Variable: Speed data from resolver (Q4)
                    _iq InitTheta;       // Parameter: Raw angular offset between encoder index and phase a (Q0)
                    _iq MechScaler;      // Parameter: 0.9999/total count (Q30)
                    _iq StepsPerTurn;    // Parameter: Number of discrete positions (Q0)
                 Uint16 PolePairs;       // Parameter: Number of pole pairs (Q0)

                }  ABS_ENCODER;

#define ABSENC_DEFAULTS {                                                    \
                               0x0,            /*  ElecTheta    - (Q24)  */   \
                               0x0,            /*  MechTheta    - (Q24)  */   \
                               0x0,            /*  RawTheta     - (Q0)   */   \
                               0x0,            /*  Speed        - (Q4)   */   \
                               0x0,            /*  InitTheta    - (Q0)   */   \
                               0x00020000,     /*  MechScaler   - (Q30)  */   \
                               0x0,            /*  StepsPerTurn - (Q0)   */   \
                               4,              /*  PolePairs    - (Q0)   */   \
       }

volatile ABS_ENCODER endat1 = ABSENC_DEFAULTS;

long resCode;
long temppos;
long lastPos=0;
void DMAInitialize(void);
interrupt void MainISR(void);    //FOC 运行中断服务函数
interrupt void OffsetISR(void); //上电时，采样电流的偏差值进行运算校准使用 的 中断服务函数，之后再切换到 MainISR
interrupt void FOCIdleISR(void); //FOC 等待 中断服务函数

void DeviceInit();
void MemCopy();
void InitFlash();
void HVDMC_Protection(void);
void openLowBridge(void);
void closeBridge(void);
void setPWMFree(void);
void IPM_EN(void);
void InitKEY(void);

//#define DSP2833x_DEVICE_H

//自定义函数功能
//控制板按键S1
#define S100GPIO GPIO34
#define S100MUX GpioCtrlRegs.GPBMUX1.bit.S100GPIO
#define S100DIR GpioCtrlRegs.GPBDIR.bit.S100GPIO
#define S100PUD GpioCtrlRegs.GPBPUD.bit.S100GPIO
#define rS100DAT()  GpioDataRegs.GPBDAT.bit.S100GPIO

//自定义变量和函数
typedef enum
{
  STOP=0,  //停止
  CCW=1,  //顺时针
  CW=2    //逆时针
}MOTOR_DIR;


//---控制板按键对应的编码，当前例程仅适用S1按键  （即为下文中的S100）
#define S100_CODE 0x00//S1为独立按键，按下为 0x00
#define S101_CODE 0x44//S101 S102在TM1650扫描下的返回键码值
#define S102_CODE 0x4C

typedef enum
{
  S100 = 0,
  S101 = 1,
  S102 = 2
} keySlt;

char keyValCode[]={S100_CODE,S101_CODE,S102_CODE};

typedef struct KeyScan{
  Uint16  pressDEF;  //  需要按下识别的次数
  Uint16  pressTick; //  按下次数时基计数
  Uint16  ClickCNT;  //  已经按下
}KeyScan;

//定义三个按键  （当前例程仅适用S1按键  即为下文中的S100）
KeyScan MotorSW[3]=
		{
			{1,0,0},
			{1,0,0},
			{1,0,0}
		};
void SW_Task(keySlt Sx,char keyVal);


int GetCRC16(char *inPtr, unsigned int len);//CRC校验
void DrawLine(void);  //硬件串口上传参数，结合 电脑串口图形软件使用；  注意上传参数 个数 、波特率 等需要上下位机对应才能正常显示图形

//位置环暂不使用以下变量
int32 ADC_speed = 600;          //ADC原始值换做设定速度值（或者S1按键来做速度的设定）
_iq  SpeedRefLast,SpeedRefTemp ;//上一次可调电阻设定速度值，临时设定值
char MotorDir=CCW;             //电机运行状态（顺时针转、逆时针转（仅有感支持）、停止）


Uint32 lsw_cnt=0;               //lsw状态切换计数
Uint32 lsw_def[2]={30,3000};  //D轴抱轴时间、无感运行时间


// State Machine function prototypes
//------------------------------------
// 三个定时器任务，在while主循序下轮询调用，请看各函数定义
void A0(void);	//state A0
void B0(void);	//state B0
void C0(void);	//state C0
// Variable declarations
void (*Alpha_State_Ptr)(void);	// Base States pointer  三个定时器任务的指针函数

// Motor1 的 U V W 三相 电流采样的偏移量， 无电流时，在1.65V左右，
_iq offsetA=0;
_iq offsetB=0;
_iq offsetC=0;
_iq K1=_IQ(0.998);		//Offset filter coefficient K1: 0.05/(T+0.05);
_iq K2=_IQ(0.001999);	//Offset filter coefficient K2: T/(T+0.05);
extern _iq IQsinTable[];
extern _iq IQcosTable[];

_iq VdFindIndex[] = {_IQ(0.05),_IQ(0.15),_IQ(0.05),_IQ(0.05),_IQ(0.05)};     //上电时，给定D轴的值，以便进行初始位置的查找（俗称抱轴）
_iq IqRef[] = {_IQ(0.02),_IQ(0.2),_IQ(0.06),_IQ(0.08),_IQ(0.02)};				//0.3 Iq reference (pu)  lsw为1时，开环运行的速度

_iq VdTesting = _IQ(0.0);			// Vd reference (pu) 
_iq VqTesting = _IQ(0.15);			// Vq reference (pu) 
_iq IdRef = _IQ(0.0);				// Id reference (pu) 


_iq  SpeedRef = _IQ(0.05);           // For Closed Loop tests 速度参考值，本程序由C0函数设定SpeedRef

float32 T = 0.001/ISR_FREQUENCY;    // Samping period (sec), see parameter.h 

Uint32 IsrTicker = 0;
Uint16 lsw=0;                       //lsw状态，0抱轴，1电流闭环运行直至找到Z信号， 2电流速度闭环运行
Uint16 TripFlagDMC=0;				//PWM trip status  TZ触发中断标识

// Default ADC initialization 
int ChSel[16]   = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
int	TrigSel[16] = {5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5};
int ACQPS[16]   = {8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8};

int16 DlogCh1 = 0;
int16 DlogCh2 = 0;
int16 DlogCh3 = 0;
int16 DlogCh4 = 0; 

Uint16 SpeedLoopPrescaler = 10;      // Speed loop prescaler
Uint16 SpeedLoopCount = 1;           // Speed loop counter

// Instance a position estimator
SMOPOS smo1 = SMOPOS_DEFAULTS;       //无感smo定义

// Instance a sliding-mode position observer constant Module
SMOPOS_CONST smo1_const = SMOPOS_CONST_DEFAULTS;

// Instance a QEP interface driver 
QEP qep1 = QEP_DEFAULTS;             //qep测试定义

// Instance a few transform objects
CLARKE clarke1 = CLARKE_DEFAULTS;    //克拉克定义
PARK park1 = PARK_DEFAULTS;          //帕克定义
IPARK ipark1 = IPARK_DEFAULTS;       //帕克逆变换定义

//速度、d轴、q轴 PI闭环定义
// Instance PI regulators to regulate the d and q  axis currents, and speed
PI_CONTROLLER pi_spd = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER pi_id  = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER pi_iq  = PI_CONTROLLER_DEFAULTS;

PID_CONTROLLER  pid_spd = {PID_TERM_DEFAULTS, PID_PARAM_DEFAULTS, PID_DATA_DEFAULTS};

PI_CONTROLLER pi_pos = PI_CONTROLLER_DEFAULTS;  //位置环PI的初始化参数
float Zpos=0.0;                                 //初始定位

// Instance a PWM driver instance
PWMGEN pwm1 = PWMGEN_DEFAULTS;       //pwm

// Instance a PWM DAC driver instance
PWMDAC pwmdac1 = PWMDAC_DEFAULTS;   //测试使用的PWM DAC（本例程不用，这里仅保留TI的代码功能供参考）

// Instance a Space Vector PWM modulator. This modulator generates a, b and c
// phases based on the d and q stationery reference frame inputs
SVGEN svgen1 = SVGEN_DEFAULTS;

// Instance a ramp controller to smoothly ramp the frequency
RMPCNTL rc1 = RMPCNTL_DEFAULTS;

//	Instance a ramp generator to simulate an Anglele
RAMPGEN rg1 = RAMPGEN_DEFAULTS;

//	Instance a phase voltage calculation
PHASEVOLTAGE volt1 = PHASEVOLTAGE_DEFAULTS;

// Instance a speed calculator based on QEP
SPEED_MEAS_QEP speed1 = SPEED_MEAS_QEP_DEFAULTS;

// Instance a speed calculator based on sliding-mode position observer
SPEED_ESTIMATION speed3 = SPEED_ESTIMATION_DEFAULTS;

// Create an instance of DATALOG Module
DLOG_4CH dlog = DLOG_4CH_DEFAULTS;

// ============================================
// slew programmable ramper
// ============================================
float ramper(float in, float out, float rampDelta) {
	float err;

	err = in - out;
	if (err > rampDelta)        return(out + rampDelta);
  	else if (err < -rampDelta)  return(out - rampDelta);
    else                        return(in);
}

// ============================================
// position reference generation test module
// ============================================
//设置位置闭环结构体定义
#define T_SCALE 1500            //10K 中断，1个单位为 0.0001秒
#define POS_NUM  7              //目标位置
typedef struct pos_Type{
	int16  cntr1;              //当前位置停留时间计数  （0.001秒为单位）
	int16  ptr1;               //目标位置切换计数
	int16  TimerCnt[POS_NUM];  //运行到目标位置后的停顿时间
	float Array[POS_NUM];	   //目标位置设定
	float Speed[POS_NUM];     //改变 posArray[]数组里的位置变化，所需的速度设定，单位 RPM（转每分钟）
}
pos_info;

//位置的给定
pos_info posMotor={
		0,
		0,
		{2*T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,4*T_SCALE},//目标到达后电机停止的时间

#if (MOTOR_VOLT_TYPE == MOTOR_VOLT_CAR_Resolver_ACSM60)
//		低压车用旋变电机，
		{ 0,       2*3,      4*3,      6*3,      -0,     -2*3,    -5*3},//位置
        {200,      200,      300,       400,      500,    200,     200}, // 速度，单位RPM（转每分钟）
#else
//1KW伺服电机速度
        { 0,       10,      15,      30,      -0,     -30,    -10},//位置
       {500,      500,    1000,    1000,   1000,   1000,  500}, // 速度，单位RPM（转每分钟）

//100W-750W伺服电机速度
//		{500,      800,    1200,    2000,   2500,   1500,  1000}, //  速度，单位RPM（转每分钟）；注意速度和圈数的匹配;
#endif
};

// ============================================
// 位置信息生成
// ============================================
#define _usSamples 30
Uint32 posClaCnt=0;
float softStart=0.0,ftemp;
float powerUPtoOrg=0.0;

float refPosGen(float out)
{
	float outTmp;
//	float posSlewRate = 0.01;  //每次改变的位移量
	float in = posMotor.Array[posMotor.ptr1]  ;

	//	out = ramper(in, out, posSlewRate); //直接改变位置方式

	 //获取位置改变量（速度/60/1000）， 速度RPM/60 = 速度秒单位，再速度秒单位/1000次中断
	// 60的   解释：   将速度RPM（转每分钟转换为 秒单位）
	// 1000的 解释：   isr中中断频率10K,SpeedLoopPrescaler = 10次中断做一次位置闭环，故10K 除以 10 = 1000
	//out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667)); // 乘以 0.00001667 等同于 除以60除以1000； 以速度换算方式 改变位置
    if(lsw==2)
    {
        if(fabs(out- softStart) < 0.7853)//缓启动  //高速多圈测试
            {
                ftemp = (posMotor.Speed[posMotor.ptr1]*0.00001667)*sin(fabs(out- softStart)*2);
                if(ftemp < 0.001) ftemp = 0.001;
                out = ramper(in, out, ftemp);
            }
            else if(fabs(in-out)< 0.7853 ) //缓停1/4圈时  0.39
            {
                if(   fabs((posMotor.Speed[posMotor.ptr1]*0.00001667)) > fabs(in-out)   )
                {
                    out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667));
                }
                else//sin缓停
                {
                	outTmp = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667)*sin(fabs(in-out)*2));
                    if(fabs(outTmp) > 0.0001667)
                        out = outTmp;//4
                    else
                        out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667));

                }
            }
            else
                out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667)); //正常运行


           if (in == out)//如果设定位置运行完成
            {
                if (++posMotor.cntr1 > posMotor.TimerCnt[posMotor.ptr1])  //位置到达后电机停止，停止时间到达后进行下一个位置的切换
                {
            //      printf("\r\n停止角度 %ld",EQep1Regs.QPOSLAT);//QPOSCNT
                    posMotor.cntr1 = 0;
                    posMotor.ptr1++;
                    if (posMotor.ptr1 >= POS_NUM) //切换新位置
                        posMotor.ptr1 = 0;

                    softStart = out;
                }
            }
    }

	return (out);
}
float test_float = 98.02;
Uint16 i= 0;
void main(void)
{
	DeviceInit(); // 系统时钟初始化、外设时钟初始化

	IPM_EN();     // IPM 使能引脚初始化
	InitKEY();    // 初始化按键S1， 程序中用以改变运行方向（有感运行可设置方向，无感SMO仅能单向运行）、停止等

    //初始化SCIA（占用GPIO28---SCI_RX  GPIO29_SCI_TX），波特率1450000bps，
    //接收中断
	SCI_Init();
	open_uart_debug(); //printf 函数连接，固定用法，将底层发送函数放置于 my_write 函数内即可； 串口助手采用  ASCII 格式显示

// Only used if running from FLASH
// Note that the variable FLASH is defined by the compiler
#ifdef DSP28335_FLASH
// Copy time critical code and Flash setup code to RAM
// The  RamfuncsLoadStart, RamfuncsLoadEnd, and RamfuncsRunStart
// symbols are created by the linker. Refer to the linker files.
	MemCopy(&RamfuncsLoadStart, &RamfuncsLoadEnd, &RamfuncsRunStart);

// Call Flash Initialization to setup flash waitstates
// This function must reside in RAM
	InitFlash();	// Call the flash wrapper init function
#endif

// Timing sync for background loops 
// Timer period definitions found in device specific PeripheralHeaderIncludes.h
	CpuTimer0Regs.PRD.all =  mSec0_5;		// A tasks  的执行周期 （本例程的A0函数）
	CpuTimer1Regs.PRD.all =  mSec50;    // B tasks  的执行周期 （本例程的B0函数）
	CpuTimer2Regs.PRD.all =  mSec100;   // C tasks  的执行周期 （本例程的C0函数）
	//当驱动板右上角的P601正确供电后，改变C0函数的执行时间进而改变D400的闪烁速度

// Tasks State-machine init
	Alpha_State_Ptr = &A0;  //函数指针指向A0函数

// Initialize PWM module
#if (MOTOR_TYPE ==  MOTOR1)
    pwm1.PeriodMax = SYSTEM_FREQUENCY*1000000*T/2;  // Prescaler X1 (T1), ISR period = T x 1
    pwm1.HalfPerMax=pwm1.PeriodMax/2;
    pwm1.Deadband  = 2.5*SYSTEM_FREQUENCY;     	    //  微秒usec （根据MOS选择，一般1us--3us之间）
    PWM_INIT_MACRO(1,2,3,pwm1)

    //GPIO8/PWM5A  GPIO10/6A 分别作为D400   D401 使用
    //D400，指示运行闪烁，慢闪
    //D401  TZ触发报警后，快闪
	EALLOW;
	GpioCtrlRegs.GPAMUX1.bit.GPIO8 = 0;   //设置为GPIO
	GpioCtrlRegs.GPAMUX1.bit.GPIO10 = 0;
	GpioCtrlRegs.GPADIR.bit.GPIO8 = 1;    //方向输出
	GpioCtrlRegs.GPADIR.bit.GPIO10 = 1;
	GpioDataRegs.GPASET.bit.GPIO8  = 1;   //默认熄灭D400 和D401
	GpioDataRegs.GPASET.bit.GPIO10 = 1;
	EDIS;
#endif

	//上电D400闪烁
	//如果是DSP的5V供电 和 驱动板的24V供电同时上电的话，加以下延时语句，可以让快速运行的DSP等待驱动板处于上电稳定的状态。请跟进自己的24V和5V供电时间差来自行调整（新手忽略，仅做实验即可）
	for(i=0;i<4;i++)
	{
		DELAY_US(500000);
		GpioDataRegs.GPATOGGLE.bit.GPIO8 = 1;       //D400闪烁
	}

	//-----------IR2136的EN引脚--------------------------------------------------------------
	//IR2136驱动板P203接口的Pin20，进过非门到 IR2136驱动芯片的EN引脚（U1的Pin10）
	//由于IR2136芯片的Pin10为高电平有效，故 P203的Pin20输入低电平使能

	//-----------IPM的FLT/EN引脚--------------------------------------------------------------
    //IPM的 FLT/EN 是“线与”复用的引脚（IPM的内部连线件见 iram236-1561a.pdf的 P2）
    //当IPM不报警时，该引脚OC（集电极开路输出）， 该复用引脚内部禁能IPM
    //当IPM报警时，比如ITRIP引脚检测超过0.5V门限、内部MOS过流、过温、15V过压欠压等，FLT/EN 引脚强制禁能IPM，当内部检测报警消失时，该引脚恢复OC输出；
    oENIPM();    //控制IPM的使能，低电平使能；高电平禁能（GPIO控制NPN三极管，故MCU的IO口反逻辑控制IPM使能）

// Initialize PWMDAC module
//  官方PWM 输出接到RC上，模拟DA输出，配合示波器进行某些变量的观测
//  用户可自行 使能 是否使用该功能，若使用的话，需要在相应的PWM输出口接入逻辑门电路 + RC  进行测试，电阻2.2K，电容0.22uF
//  该电路详见官方驱动板原理图  D:\ti\controlSUITE\development_kits\HVMotorCtrl+PfcKit_v2.1\~HVMotorCtrl+PFC-HWdevPkg\HVMotorCtrl+PFCKit-R1.1
//<HVMotorCtrl+PFC-SCH[R1.1].pdf>
//	pwmdac1.PeriodMax=500;		   	// @60Mhz, 1500->20kHz, 1000-> 30kHz, 500->60kHz
//	pwmdac1.HalfPerMax=pwmdac1.PeriodMax/2;
//	PWMDAC_INIT_MACRO(6,pwmdac1) 	// PWM 6A,6B
//	PWMDAC_INIT_MACRO(7,pwmdac1) 	// PWM 7A,7B

// Initialize DATALOG module
    dlog.iptr1 = &DlogCh1;
    dlog.iptr2 = &DlogCh2;
	dlog.iptr3 = &DlogCh3;
    dlog.iptr4 = &DlogCh4;
    dlog.trig_value = 0x1;
    dlog.size = 0x00c8;
    dlog.prescalar = 5;
    dlog.init(&dlog);

    //AD模拟口端口的编号
    //0A/4A  MOS温度  (0A为DSP28335_EU1控制板)
    //6A  可调电阻
    //1A  U相电流
    //1B  V相电流
    //3A  W相电流
    //2A  三相电流和
    //7B  U相电压
    //6B  V相电压
    //4B  W相电压
    //7A  母线电压
// Initialize ADC for DMC Kit Rev 1.1 	 
	ChSel[0]=6;		// Dummy meas. avoid 1st sample issue Rev0 Picollo*/
	ChSel[1]=1;		// ChSelect: ADC A1-> Phase A Current 
	ChSel[2]=9;		// ChSelect: ADC B1-> Phase B Current 
	ChSel[3]=3;		// ChSelect: ADC A3-> Phase C Current
	ChSel[4]=15;	// ChSelect: ADC B7-> Phase A Voltage
	ChSel[5]=14;	// ChSelect: ADC B6-> Phase B Voltage
	ChSel[6]=12;	// ChSelect: ADC B4-> Phase C Voltage
	ChSel[7]=7;		// ChSelect: ADC A7-> DC Bus  Voltage

// Initialize ADC module
#if (MOTOR_TYPE ==  MOTOR1)
	ADC_MACRO_INIT(ChSel,TrigSel,ACQPS)
    AdcRegs.ADCREFSEL.bit.REF_SEL  = 1;//外部2.048V基准源，DSP的ADC手册P27， ADC初始化顺序要求， 1.6章节；  注意仅U2版本及其以上支持外置基准源，版本U1L 和 U1不支持
	//P203控制的驱动板1
    EPwm1Regs.ETSEL.bit.SOCAEN = 1;     /* Enable SOCA */
    EPwm1Regs.ETSEL.bit.SOCASEL = 2;    /* Enable period event for SOCA */
    EPwm1Regs.ETPS.bit.SOCAPRD = 1;     /* Generate SOCA on the 1st event */
	EPwm1Regs.ETCLR.bit.SOCA = 1;       /* Clear SOCA flag */
#endif


// Initialize QEP module
#if (MOTOR_TYPE == MOTOR1)
    qep1.LineEncoder = QEP_PULSE_PER_CHNL; //编码器线数;;
    qep1.MechScaler = _IQ30(0.25/qep1.LineEncoder);
    qep1.PolePairs = POLES/2;
    qep1.CalibratedAngle = 0;
	QEP_INIT_MACRO(1,qep1)
    EQep1Regs.QEPCTL.bit.QCLM = 0;
#endif


// 初始化 TI速度库函数的参数（QEP测速）
// BASE_FREQ 是电机的额定运行频率 也叫基频 ，与电机的额定转速，磁极对数有关
// 额定转速=60*基频/（磁极对数PolePairs）
// Initialize the Speed module for QEP based speed calculation
    speed1.K1 = _IQ21(1/(BASE_FREQ*T));
    speed1.K2 = _IQ(1/(1+T*2*PI*5));  // Low-pass cut-off frequency
    speed1.K3 = _IQ(1)-speed1.K2;
    speed1.BaseRpm = 120*(BASE_FREQ/POLES);
	
// SMO无感测速相关参数初始化
// Initialize the SPEED_EST module SMOPOS based speed calculation
    speed3.K1 = _IQ21(1/(BASE_FREQ*T));
    speed3.K2 = _IQ(1/(1+T*2*PI*5));  // Low-pass cut-off frequency 
    speed3.K3 = _IQ(1)-speed3.K2;
    speed3.BaseRpm = 120*(BASE_FREQ/POLES);

 // RG模块,开环测试使用
// Initialize the RAMPGEN module
    rg1.StepAngleMax = _IQ(BASE_FREQ*T);

//SMO无感算法相关参数初始化
// Initialize the SMOPOS constant module
	smo1_const.Rs = RS;  //电机电阻
	smo1_const.Ls = LS;  //电机电感
	smo1_const.Ib = BASE_CURRENT; //驱动板最大可测电流
	smo1_const.Vb = BASE_VOLTAGE; //最大可测母线电压Vdc/sqrt(3)
	smo1_const.Ts = T;
	SMO_CONST_MACRO(smo1_const)

// Initialize the SMOPOS module
 	smo1.Fsmopos = _IQ(smo1_const.Fsmopos);
 	smo1.Gsmopos = _IQ(smo1_const.Gsmopos); 
 	smo1.Kslide  = _IQ(0.05308703613);
    smo1.Kslf = _IQ(0.1057073975);


#if ((MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_200W_60CST)|| (MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_200W_Resolver_ACSM60))
//-------------------------------------200W 压48V电机PI参数------------------------------------------------------
//// 速度PI参数初始化，若速度变化响应过快可能导致IPM过流，适当降低PI参数
// Initialize the PI module for spd
	pi_spd.Kp=_IQ(1.2);//    0.5                        |3.0
	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//    0.8   |0.008
	pi_spd.Umax =_IQ(0.95);
	pi_spd.Umin =_IQ(-0.95);

// ID参数初始化
// Initialize the PI module for Id
	pi_id.Kp=_IQ(1.0);  //             |2.0
	pi_id.Ki=_IQ(T/0.04);//     0.01   |0.0055
	pi_id.Umax =_IQ(0.5);
	pi_id.Umin =_IQ(-0.5);

// IQ参数初始化
// Initialize the PI module for iq
	pi_iq.Kp=_IQ(1.0);//              |2.0
	pi_iq.Ki=_IQ(T/0.04);//           |0.04
	pi_iq.Umax =_IQ(0.8);
	pi_iq.Umin =_IQ(-0.8);

 //48V 200W pmsm电机参数  20190331
//	pi_spd.Kp=_IQ(1.5);//    0.5                        |3.0
//	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//    0.8   |0.008
//	pi_spd.Umax =_IQ(0.95);
//	pi_spd.Umin =_IQ(-0.95);
//
//// ID参数初始化
//// Initialize the PI module for Id
//	pi_id.Kp=_IQ(1.0);  //             |2.0
//	pi_id.Ki=_IQ(T/0.04);//     0.01   |0.0055
//	pi_id.Umax =_IQ(0.5);
//	pi_id.Umin =_IQ(-0.5);
//
//// IQ参数初始化
//// Initialize the PI module for iq
//	pi_iq.Kp=_IQ(1.0);//              |2.0
//	pi_iq.Ki=_IQ(T/0.04);//           |0.04
//	pi_iq.Umax =_IQ(0.8);
//	pi_iq.Umin =_IQ(-0.8);

	//200W PMSM 低压60电机的位置环PI参数
    pi_pos.Kp =   _IQ(10.0);
    pi_pos.Ki =   _IQ(0.0000003);
    pi_pos.Umax = _IQ(1.0);
    pi_pos.Umin = _IQ(-1.0);

#elif (MOTOR_VOLT_TYPE ==MOTOR_VOLT_24V_100W_60ASM)//||(MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM130))
    // Initialize the PI module for position
        pi_pos.Kp =   _IQ(10.0);  // _IQ(15.0);
        pi_pos.Ki =    _IQ(T*SpeedLoopPrescaler/20.0);  //_IQ(0.001);
        pi_pos.Umax = _IQ(1.0);
        pi_pos.Umin = _IQ(-1.0);

        pi_spd.Kp=_IQ(1.3); // _IQ(1.5);
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
        pi_spd.Umax =_IQ(0.95);  //0.95
        pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
        pi_id.Kp=_IQ(0.8);   //1.0);
        pi_id.Ki=_IQ(0.002);   //T/0.04);
        pi_id.Umax =_IQ(0.5);  //0.3
        pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
        pi_iq.Kp=_IQ(0.8);   //1.0);
        pi_iq.Ki=_IQ(0.002);   //T/0.04);
        pi_iq.Umax =_IQ(0.8);  //0.95
        pi_iq.Umin =_IQ(-0.8); //0.95

#elif ((MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_200W_Resolver_ACSM60))
    // Initialize the PI module for position
        pi_pos.Kp =   _IQ(15.0);  //
        pi_pos.Ki =    _IQ(0.001);  //T*SpeedLoopPrescaler/0.3
        pi_pos.Umax = _IQ(1.0);
        pi_pos.Umin = _IQ(-1.0);

    // 200W 24V PMSM电机参数
        pi_spd.Kp=_IQ(2.0);
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
        pi_spd.Umax =_IQ(0.95);  //0.95
        pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
        pi_id.Kp=_IQ(0.8);   //1.0);
        pi_id.Ki=_IQ(0.03);   //T/0.04);
        pi_id.Umax =_IQ(0.5);  //0.3
        pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
        pi_iq.Kp=_IQ(0.8);   //1.0);
        pi_iq.Ki=_IQ(0.03);   //T/0.04);
        pi_iq.Umax =_IQ(0.8);  //0.95
        pi_iq.Umin =_IQ(-0.8); //0.95
#elif  (MOTOR_VOLT_TYPE == MOTOR_VOLT_CAR_Resolver_ACSM60)//||(MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM130))
    // Initialize the PI module for position
        pi_pos.Kp =   _IQ(5.0);  // _IQ(15.0);
        pi_pos.Ki =    _IQ(T*SpeedLoopPrescaler/10.0);  //_IQ(0.001);
        pi_pos.Umax = _IQ(1.0);
        pi_pos.Umin = _IQ(-1.0);

        pi_spd.Kp=_IQ(1.0); // _IQ(1.5);
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
        pi_spd.Umax =_IQ(0.95);  //0.95
        pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
        pi_id.Kp=_IQ(0.8);   //1.0);
        pi_id.Ki=_IQ(0.002);   //T/0.04);
        pi_id.Umax =_IQ(0.5);  //0.3
        pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
        pi_iq.Kp=_IQ(0.8);   //1.0);
        pi_iq.Ki=_IQ(0.002);   //T/0.04);
        pi_iq.Umax =_IQ(0.8);  //0.95
        pi_iq.Umin =_IQ(-0.8); //0.95

#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM130)
    // 速度PI参数初始化，若速度变化响应过快可能导致IPM过流，适当降低PI参数
    pi_pos.Kp =   _IQ(5.0);
    pi_pos.Ki =  _IQ(0.00000002);
    pi_pos.Umax = _IQ(1.0);
    pi_pos.Umin = _IQ(-1.0);

	pi_spd.Kp=_IQ(1.5);//    0.5                        |3.0
	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//    0.8   |0.008
	pi_spd.Umax =_IQ(0.95);
	pi_spd.Umin =_IQ(-0.95);

// ID参数初始化
// Initialize the PI module for Id
	pi_id.Kp=_IQ(0.8);  //             |2.0
	pi_id.Ki=_IQ(T/0.04);//     0.01   |0.0055
	pi_id.Umax =_IQ(0.8);
	pi_id.Umin =_IQ(-0.8);

// IQ参数初始化
// Initialize the PI module for iq
	pi_iq.Kp=_IQ(0.8);//              |2.0
	pi_iq.Ki=_IQ(T/0.04);//           |0.04
	pi_iq.Umax =_IQ(0.8);
	pi_iq.Umin =_IQ(-0.8);
#elif(MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_200W_ACSM60)
    //-------------------------------------200W 60高压电机PI参数------------------------------------------------------
    // 速度PI参数初始化，若速度变化响应过快可能导致IPM过流，适当降低PI参数
    // Initialize the PI module for spd
    	pi_spd.Kp=_IQ(1.0);//0.5 1.5
    	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//0.8
    	pi_spd.Umax =_IQ(0.95);
    	pi_spd.Umin =_IQ(-0.95);

        //M新动力
        pid_spd.param.Kp=_IQ(1.2);
        pid_spd.param.Ki= _IQ(T*SpeedLoopPrescaler/0.2);
        pid_spd.param.Kd=_IQ(0.0);
        pid_spd.param.Kr=_IQ(1.0);
        pid_spd.param.Umax=_IQ(0.95);
        pid_spd.param.Umin=_IQ(-0.95);

    // ID参数初始化
    // Initialize the PI module for Id
    	pi_id.Kp=_IQ(1.0);
    	pi_id.Ki=_IQ(T/0.04);
    	pi_id.Umax =_IQ(0.3);
    	pi_id.Umin =_IQ(-0.3);


    // IQ参数初始化
    // Initialize the PI module for iq
    	pi_iq.Kp=_IQ(1.0);
    	pi_iq.Ki=_IQ(T/0.04);
    	pi_iq.Umax =_IQ(0.8);
    	pi_iq.Umin =_IQ(-0.8);

    	//位置环PI参数初始化
    	pi_pos.Kp =   _IQ(3.0);    // _IQ(6.0);
    	pi_pos.Ki =   _IQ(0.000003);//_IQ(T*SpeedLoopPrescaler/0.3);  //
    	pi_pos.Umax = _IQ(1.0);
    	pi_pos.Umin = _IQ(-1.0);
#else

        //位置环PI参数初始化
        pi_pos.Kp =   _IQ(6.0);    // _IQ(12.0);
        pi_pos.Ki =   _IQ(0.000002);//_IQ(T*SpeedLoopPrescaler/0.3);  //
        pi_pos.Umax = _IQ(1.0);
        pi_pos.Umin = _IQ(-1.0);


        pi_spd.Kp=_IQ(1.0);//0.5 1.5
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.4);//0.8
        pi_spd.Umax =_IQ(0.95);
        pi_spd.Umin =_IQ(-0.95);

    // ID参数初始化
    // Initialize the PI module for Id
        pi_id.Kp=_IQ(1.0);
        pi_id.Ki=_IQ(T/0.04);
        pi_id.Umax =_IQ(0.3);
        pi_id.Umin =_IQ(-0.3);


    // IQ参数初始化
    // Initialize the PI module for iq
        pi_iq.Kp=_IQ(1.0);
        pi_iq.Ki=_IQ(T/0.04);
        pi_iq.Umax =_IQ(0.8);
        pi_iq.Umin =_IQ(-0.8);



#endif

//  Note that the vectorial sum of d-q PI outputs should be less than 1.0 which refers to maximum duty cycle for SVGEN.
//  Another duty cycle limiting factor is current sense through shunt resistors which depends on hardware/software implementation.
//  Depending on the application requirements 3,2 or a single shunt resistor can be used for current waveform reconstruction.
//  The higher number of shunt resistors allow the higher duty cycle operation and better dc bus utilization.   	
//  The users should adjust the PI saturation levels carefully during open loop tests (i.e pi_id.Umax, pi_iq.Umax and Umins) as in project manuals. 
//  Violation of this procedure yields distorted current waveforms and unstable closed loop operations which may damage the inverter. 

//Call HVDMC Protection function
	HVDMC_Protection(); //设置TZ触发保护

//-----------------------------------设置PWM触发ADC采样中断-------------------------------------------------
//PWM 硬件触发ADC采样的中断函数，
//DSP28335上电后，先进入OffsetISR进行电流UVW相序的偏差值采样（1.65V），之后再进入 MainISR主中断函数进行FOC控制
// Reassign ISRs. 
	EALLOW;	// This is needed to write to EALLOW protected registers
		PieVectTable.EPWM1_INT = &OffsetISR;
	EDIS;
// Enable PIE group 3 interrupt 1 for EPWM1_INT
// Enable CNT_zero interrupt using EPWM1 Time-base
#if  (MOTOR_TYPE == MOTOR1)
    PieCtrlRegs.PIEIER3.bit.INTx1 = 1;
    EPwm1Regs.ETSEL.bit.INTEN = 1;   // Enable EPWM1INT generation
    EPwm1Regs.ETSEL.bit.INTSEL = 1;  // Enable interrupt CNT_zero event
    EPwm1Regs.ETPS.bit.INTPRD = 1;   // Generate interrupt on the 1st event
	EPwm1Regs.ETCLR.bit.INT = 1;     // Enable more interrupts
#endif
//// Enable CPU INT3 for EPWM1_INT:
	IER |= M_INT3;
	EDIS;
//-----------------------------------设置PWM触发ADC采样中断---end----------------------------------------------
//---------------------TM1650初始化  IIC驱动--------------------------------
	softResetIIC_BUS(); //软件复位IIC从设备
	InitI2C_Gpio(); //io 初始化为IIC
	I2CA_Init();    //HW IIC初始化，100KHz
	TM1650_Init();  //TM1650初始化，设置亮度、开启显示命令等

	//A001
	TM1650_Send(DIG4,SEG7Table[0x0A]);
	TM1650_Send(DIG3,SEG7Table[1]);
	TM1650_Send(DIG2,SEG7Table[0]);
	TM1650_Send(DIG1,SEG7Table[0]);

// Initialize DATALOG module
//3.初始化dlog
	dlog.iptr1 = &DlogCh1;
	dlog.iptr2 = &DlogCh2;
	dlog.iptr3 = &DlogCh3;
	dlog.iptr4 = &DlogCh4;
	dlog.trig_value = 0x1;
	dlog.size = 0x0C8;
	dlog.prescalar = 25;
	dlog.init(&dlog);

    //XCS0 连接到 SN74HC139D逻辑芯片上，
    //采用XA4 XA3做地址片选 ，注意看 AD7606_FT_FSMC的地址定义
    init_zone0();
    DMAInitialize();
    AD2S1210_Init();
    AD2S1210_WRITE(0x92,0x7e);//Set 16Bit 0x7e->12Bit
    AD2S1210_WRITE(0x91,0x20);//Set Driver freq，参照datasheet Page22章节0x32
    //0x20-->10K励磁，晶振是10.24MHz

    AD2S1210_WRITE(0x8b,0x7f);//DOS复位最大阀值
    AD2S1210_WRITE(0x8c,0x01);//DOS复位最小阀值
    AD2S1210_WRITE(0x88,0x01);//LOS阀值
    AD2S1210_WRITE(0x89,0x7f);//DOS超量程阀值
    AD2S1210_WRITE(0x8a,0x7f);//DOS失配阀值

    reg[0]=AD2S1210_READ(0x88);//LOS阀值
    reg[1]=AD2S1210_READ(0x89);//DOS超量程阀值
    reg[2]=AD2S1210_READ(0x8a);//DOS失配阀值
    reg[3]=AD2S1210_READ(0x8b);//DOS复位最大阀值
    reg[4]=AD2S1210_READ(0x8c);//DOS复位最小阀值
    reg[5]=AD2S1210_READ(0x8d);//LOT上限
    reg[6]=AD2S1210_READ(0x8e);//LOT下限
    reg[7]=AD2S1210_READ(0x91);//激励频率
    reg[8]=AD2S1210_READ(0x92);//控制寄存器
    reg[9]=AD2S1210_READ(0xff);//Fault

    Fault=AD2S1210_READ(0xff);//Fault

    endat1.PolePairs = POLES/2; //旋变电机极对数设置

    qep1.MechTheta = 2.0;
// Enable global Interrupts and higher priority real-time debug events:
	EINT;   // Enable Global interrupt INTM
	ERTM;	// Enable Global realtime interrupt DBGM

// IDLE loop. Just sit and loop forever:	
	for(;;)  //infinite loop
	{
		// State machine entry & exit point
		for(;;)  //while1 循环体，
		{
			(*Alpha_State_Ptr)();	// 循环进行A0 B0 C0函数的判断，按设置的定时器时间执行
		}
	}
} //END MAIN CODE


int32 OldRawTheta = 0;   //上一次位置
Uint16 RawTheraCnt = 0;  //位置不动之后的计数，用来判断速度为0
//#################################################
//1MS 执行任务
//DrawLine 函数实现串口图形曲线观测
//上传格式  ： 参数数量（2个byte为一个参数，高位在前） 参数1 参数2 。。。。。 + CRC取反
//-----------------------------------------------
//检测TZ报警，设置TripFlagDMC
void A0(void)
{
	// loop rate synchronizer for A-tasks
	if(CpuTimer0Regs.TCR.bit.TIF == 1)
	{
		CpuTimer0Regs.TCR.bit.TIF = 1;	     // clear flag

//	    printf("\r\n速度 %d RPM",speed1.SpeedRpm);

		if(qep1.RawTheta == OldRawTheta)
		{
			RawTheraCnt++;
			if(RawTheraCnt > 32) //检测速度为0
			{
				RawTheraCnt = 0;
				speed1.Speed = _IQ(0.0);
			}
		}
		else
		{
			RawTheraCnt = 0;
			OldRawTheta = qep1.RawTheta;
		}

        //主循环任务-----------串口上传参数，配合图形软件使用--------------------------------
        //进行串口高刷图形观测，需在主循环里调用  DrawLine()函数
        //  需设置2个地方：1.波特率1450000bps，  2.4通道数
        //  函数上传格式  ： 参数数量 +  参数1  + 参数2 。。。。。 + 校验 ， （2个byte为1个参数，高位在前）
         DrawLine();//串口图形软件绘制曲线

#if (MOTOR_TYPE == MOTOR1)
			if(EPwm1Regs.TZFLG.bit.OST==0x1)// TripZ for PWMs is low (fault trip) (halt, overcurrent and IPM fault trip )
			{
				TripFlagDMC=1;
			}
#endif
	}
	Alpha_State_Ptr = &B0;		// Comment out to allow only A tasks
}


Uint16  posIndex=0,posShow;
// A0任务检测到TZ报警，设置 TripFlagDMC 标识置位，由B0任务来点亮 D401进行提示
void B0(void)
{
	// loop rate synchronizer for B-tasks
	if(CpuTimer1Regs.TCR.bit.TIF == 1)
	{
        posShow = resCode/18.2; //一圈 0--360度
        TM1650_Send(DIG4,SEG7Table[posShow/1000]);
        TM1650_Send(DIG3,SEG7Table[posShow/100%10]);
        TM1650_Send(DIG2,0x80|SEG7Table[posShow/10%10]);
        TM1650_Send(DIG1,SEG7Table[posShow%10]);

		CpuTimer1Regs.TCR.bit.TIF = 1;				// clear flag
#if (MOTOR_TYPE == MOTOR1)
		if(TripFlagDMC == 1)
		GpioDataRegs.GPATOGGLE.bit.GPIO10 = 1;      //D401快速闪烁
#endif
	}
	Alpha_State_Ptr = &C0;		// Allow C state tasks
}

//注意，位置环例程未使用按键控制
//--------------------------------可调电阻设定速度-----------------------------------------
void C0(void)
{
	// loop rate synchronizer for C-tasks
	if(CpuTimer2Regs.TCR.bit.TIF == 1)
	{
		CpuTimer2Regs.TCR.bit.TIF = 1;				// clear flag

#if (MOTOR_TYPE == MOTOR1)
		GpioDataRegs.GPATOGGLE.bit.GPIO8 = 1;       //D400闪烁
#endif

//驱动板可调电阻RG的输出，作为速度RPM的给定， 连接到 控制板的ADC  AIN0A
#if (MOTOR_TYPE == MOTOR1)
  	ADC_speed = AdcMirror.ADCRESULT0;
#endif

	SW_Task(S100,rS100DAT());       //短按按键S1，控制启动

	}

	Alpha_State_Ptr = &A0;	// Back to State A0
}

// (BUILDLEVEL==LEVEL5)
// MainISR 
//	  lsw=0: 抱轴，电气零点，lock the rotor of the motor,
//    lsw=1: 电流闭环
//	  lsw=2: 速度电流闭环  close the speed lo-op (sensored FOC).
Uint16 lswWaitStart=0; //设置开环运行减速标志
interrupt void MainISR(void)
{
// ------------------------------------------------------------------------------
//  Connect inputs of the RMP module and call the ramp control macro
// ------------------------------------------------------------------------------ 
    AD_CNAB_L(); //旋变触发

    RC_MACRO(rc1)  //速度设定的斜坡函数，缓启停

	AD_CNAB_H(); //旋变触发拉高恢复
// ------------------------------------------------------------------------------
//  Connect inputs of the RAMP GEN module and call the ramp generator macro
//  虚拟角度  rg模块（lsw 状态 为 1时使用）
// ------------------------------------------------------------------------------
    rg1.Freq = rc1.SetpointValue;
	RG_MACRO(rg1)  


    //10K励磁频率
   Fault=AD2S1210_READ(0xff);//Fault
   Position=READ_Position();
   Velocitys = READ_Velocity();

//------------------------------------官方库文件计算速度----------------------------------
	//if(lsw!=0)
	{
		QEP_MACRO(1,qep1); //编码器的角度获取
		speed1.ElecTheta =qep1.ElecTheta;
		SPEED_FR_MACRO(speed1);//根据编码器角度计算速度

		temppos = Position;
        if(temppos > CALIBRATEANGLE)
            resCode = temppos - CALIBRATEANGLE;
        else
        {
            resCode = 65536 + temppos - CALIBRATEANGLE;
        }

        //endat1.RawTheta = (1.0-((float) resCode)/65536.0); //16bit
        endat1.RawTheta = ((float) resCode)/65536.0; //16bit
        endat1.InitTheta = 0;

        endat1.MechTheta   = endat1.RawTheta - endat1.InitTheta;      /* MechTheta in step counts */
        if(endat1.MechTheta < 0.0)endat1.MechTheta = endat1.MechTheta + 1.0;
        else if (endat1.MechTheta > 1.0)  endat1.MechTheta = endat1.MechTheta - 1.0;

	#if (MOTOR_VOLT_TYPE == MOTOR_VOLT_CAR_Resolver_ACSM60)
        //    posEncMechTheta[ENDAT_POS_ENCODER] = 1.0 - endat1.MechTheta;
            endat1.ElecTheta  = _IQfrac(endat1.PolePairs * endat1.MechTheta); // Compute the electrical angle in Q24

            //JZY获取旋变位置
            qep1.ElecTheta = endat1.ElecTheta;//绝对编码器获取的实时角度  开环在用
            qep1.MechTheta = endat1.MechTheta;
			speed1.SpeedRpm = Velocitys*2.25/3.0;//*0.375*6;//JZY 旋变获取速度  p20计算与旋变芯片的晶振有关   10.24/8.192*0.3*6
	#else
		    //    posEncMechTheta[ENDAT_POS_ENCODER] = 1.0 - endat1.MechTheta;
		        endat1.ElecTheta  = _IQfrac(endat1.PolePairs * endat1.MechTheta); // Compute the electrical angle in Q24

		        //JZY获取旋变位置
		        qep1.ElecTheta = endat1.ElecTheta;//绝对编码器获取的实时角度  开环在用
		        qep1.MechTheta = endat1.MechTheta;
			speed1.SpeedRpm = Velocitys*2.25;//*0.375*6;//JZY 旋变获取速度  p20计算与旋变芯片的晶振有关   10.24/8.192*0.3*6
	#endif

        speed1.Speed = _IQdiv(speed1.SpeedRpm,speed1.BaseRpm); //  IQ转换

        if(lsw==0)//记录上电时的位置到Zpos
        {
            lsw_cnt++;
            if(lsw_cnt ==1)
            {
                Zpos =  qep1.MechTheta; //上电时位置记录
            }
            else
                lsw_cnt=2;
        }
	}
// ------------------------------------------------------------------------------
//  Measure phase currents, subtract the offset and normalize from (-0.5,+0.5) to (-1,+1).
//	Connect inputs of the CLARKE module and call the clarke transformation macro
// ------------------------------------------------------------------------------
	// ((ADCmeas(q12)/2^12)-offset)*2*(3.0/3.3)
#if (USER_DRIVER == USER_IPM_INFINEon)  //选择一款驱动板
	clarke1.As=((AdcMirror.ADCRESULT1)*0.00024414-offsetA)*2*0.909; // Phase A curr.
	clarke1.Bs=((AdcMirror.ADCRESULT2)*0.00024414-offsetB)*2*0.909; // Phase B curr.
#elif (USER_DRIVER == USER_IPM_MISTU)
    clarke1.As=(offsetA -(AdcMirror.ADCRESULT1)*0.00024414 )*2*0.909; // Phase A curr.
    clarke1.Bs=(offsetB -(AdcMirror.ADCRESULT2)*0.00024414 )*2*0.909; // Phase B curr.
#endif

	//【FOC步骤1】 进行clarke变换-------------------------------------------------------------------------------
	CLARKE_MACRO(clarke1)
// ------------------------------------------------------------------------------
//  Connect inputs of the PARK module and call the park trans. macro
// ------------------------------------------------------------------------------
	park1.Alpha = clarke1.Alpha;
	park1.Beta = clarke1.Beta;

//	if(lsw==0) park1.Angle = 0.0;
//	else if(lsw==1) park1.Angle = rg1.Out;
//	else
	park1.Angle = qep1.ElecTheta;//编码器获取的实时角度

	park1.Sine = _IQsinPU(park1.Angle);
	park1.Cosine = _IQcosPU(park1.Angle);

	//【FOC步骤2】 进行park变换------------------------------------------------------------------
	PARK_MACRO(park1)
// ------------------------------------------------------------------------------
//    Connect inputs of the PI module and call the PI speed controller macro
// ------------------------------------------------------------------------------
	   if (SpeedLoopCount==SpeedLoopPrescaler)//位置闭环周期，每10次中断做一次位置闭环，即为1ms做一次位置闭环 和速度闭环
	     {
//	       if (lsw == 0)
//		   {
//			  rc1.SetpointValue = 0;        // position = 0 deg
//			  pi_pos.ui=0;
//			  pi_spd.ui=0;
//		   }
//		   else if (lsw == 2)//位置闭环 和 速度闭环
	       {
	          // ========== reference position setting =========
			   //给定位置
//			  if(MotorDir !=STOP)
	           if(lsw==0) //上电，运行到零点位置
	           {
	               if( (1.0-qep1.MechTheta) < 0.001)//到达零点位置，停止下来，切换到按定义的数组运行
	               {
	                   //if(++posMotor.cntr1 > posMotor.TimerCnt[posMotor.ptr1])  //位置到达后电机停止，停止时间到达后进行下一个位置的切换
	                   {
	                       posMotor.cntr1 = 0;
	                       lsw = 2;//状态切换至准备好运行状态
	                   }
	                   posMotor.cntr1 = 0;
	                   posMotor.ptr1 = 0;
	                   softStart = qep1.MechTheta;
	                   rc1.TargetValue = 0;        //恢复0点圈位置记录  （0.0 - 1.0 为顺时针转一圈）
	               }
	               else
	               {
	                   //rc1.TargetValue = qep1.MechTheta+0.001;  //从当前位置顺时针找机械零点（旋变零信号）
	                   Zpos+=0.001;
	                   rc1.TargetValue =Zpos;
	               }
	           }
		          else
		              rc1.TargetValue = refPosGen(rc1.TargetValue);  //获取位置
	           	   	   //rc1.TargetValue =  rc1.TargetValue + 1*0.00001667;//位置累加 , 这里1为转速rpm  JZY

//				  RC_MACRO(rc1) //速度设定的斜坡函数，缓启停
//		  else
//				  rc1.TargetValue = 0;//S1控制停止，转到机械0点位置；  可以尝试修改其他值

	          rc1.SetpointValue = _IQfrac(rc1.TargetValue);  // 提取iq的小数部分，_IQfrac说明参考 http://www.deyisupport.com/question_answer/microcontrollers/c2000/f/56/t/93972.aspx
//		      rc1.SetpointValue = _IQfrac(rc1.SetpointValue);//经过  RC_MACRO(rc1)


	          // Rolling in angle within 0 to 1pu
	          if (rc1.SetpointValue < 0)
	    	     rc1.SetpointValue += _IQ(1.0);
		      // ===============================================

	          // position PI regulator
			  pi_pos.Ref = rc1.SetpointValue;  //位置给定参考值
			  pi_pos.Fbk = qep1.MechTheta;     //实际位置反馈值
			  PI_POS_MACRO(pi_pos);            //位置闭环运算

	          // speed PI regulator
			  //if(pi_pos.Out != _IQ(0.0))

//              if(lsw==0)
//                  pi_spd.Ref =  _IQ(0.01);//速度闭环找到零点位置为止
//                else

	      	  pi_spd.Ref = pi_pos.Out;    //     位置闭环的输出，作为速度的给定参考值
	          pi_spd.Fbk = speed1.Speed;  //     实际速度反馈 ， 采用编码器ABZ计算的速度
		      PI_MACRO(pi_spd);           //	 速度闭环运算

//            // speed PI regulator
//            pid_spd.term.Ref = pi_pos.Out;     //    位置闭环的输出，作为速度的给定参考值
//            pid_spd.term.Fbk = speed1.Speed;  //     实际速度反馈 ， 采用编码器ABZ计算的速度
//            PID_MACRO(pid_spd);               //     速度闭环运算
	      }
	      SpeedLoopCount=1;
	     }
	else SpeedLoopCount++;

//	if(lsw==0 || lsw==1)	{   pi_iq.ui=0; pi_iq.i1=0;  pi_id.ui=0; pi_id.i1=0;         pi_pos.ui=0; pi_pos.i1=0;pi_spd.ui=0; pi_spd.i1=0;} //非闭环状态，位置环和速度闭环的PI中间量为0
	//if(lsw!=2)	{pi_spd.ui=0; pi_spd.i1=0;}   //非运行状态，速度的PI输出结果设置为0
//	if(lsw!=2)	{pi_spd.ui=0; pi_spd.i1=0; pi_iq.ui=0; pi_iq.i1=0;}

//【FOC步骤3】 进行Q轴 D轴的 PI闭环运算-----------------------------------------------------------------------
// ------------------------------------------------------------------------------
//    Connect inputs of the PI module and call the PI IQ controller macro
// ------------------------------------------------------------------------------
//	if(lsw==0) pi_iq.Ref = 0;
//    else if(lsw==1) pi_iq.Ref = IqRef[MOTOR_ID]; //开环给定q轴
//    else pi_iq.Ref =  pi_spd.Out;//速度闭环的输出，作为Q轴的给定 ，速度电流双环控制
	pi_iq.Ref =  pi_spd.Out;//速度闭环的输出，作为Q轴的给定 ，速度电流双环控制
	pi_iq.Fbk = park1.Qs;
	PI_MACRO(pi_iq)

// ------------------------------------------------------------------------------
//    Connect inputs of the PI module and call the PI ID controller macro
// ------------------------------------------------------------------------------
//	if(lsw==0) pi_id.Ref = VdFindIndex[MOTOR_ID];//设定一个适合的D轴值，使得启动时抱轴，电气归零
//    else
    pi_id.Ref = 0.0;//运行过冲中保持0
	//else pi_id.Ref = ramper(IdRef, pi_id.Ref, _IQ(0.01));  //ramprate = 1pu/s   0.0001
	pi_id.Fbk = park1.Ds;
	PI_MACRO(pi_id)
	ipark1.Ds = pi_id.Out;// 闭环运行，D Q轴的值来自PI运算
	ipark1.Qs = pi_iq.Out;


//【FOC步骤4】 进行park反运算----------------------------------------------------------------------
// ------------------------------------------------------------------------------
//  Connect inputs of the INV_PARK module and call the inverse park trans. macro
// ------------------------------------------------------------------------------
	ipark1.Sine=park1.Sine;
    ipark1.Cosine=park1.Cosine;
	IPARK_MACRO(ipark1)

// ------------------------------------------------------------------------------
//    Connect inputs of the VOLT_CALC module and call the phase voltage macro
// ------------------------------------------------------------------------------
 // (ADCmeas(q12)/2^12)*(3.0V/3.3V)
    volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
    volt1.MfuncV1 = svgen1.Ta;
    volt1.MfuncV2 = svgen1.Tb;
    volt1.MfuncV3 = svgen1.Tc;
    PHASEVOLT_MACRO(volt1)
// ------------------------------------------------------------------------------
//    Connect inputs of the SMO_POS module and call the sliding-mode observer macro
// ------------------------------------------------------------------------------
	if (lsw==2 && smo1.Kslide<_IQ(0.25)) smo1.Kslide=smo1.Kslide+_IQ(0.00001);
	// Increase Kslide for better torque response after closing the speed loop
	// Low Kslide responds better to loop transients
	smo1.Ialpha = clarke1.Alpha;
	smo1.Ibeta  = clarke1.Beta;
	smo1.Valpha = volt1.Valpha;
	smo1.Vbeta  = volt1.Vbeta;
	SMO_MACRO(smo1)
// ------------------------------------------------------------------------------
//    Connect inputs of the SPEED_EST module and call the estimated speed macro
// ------------------------------------------------------------------------------
	speed3.EstimatedTheta = smo1.Theta;
	SE_MACRO(speed3)
// ------------------------------------------------------------------------------
//  Connect inputs of the SVGEN_DQ module and call the space-vector gen. macro
// ------------------------------------------------------------------------------
  //【FOC步骤5】 进行clack反运算----------------------------------------------------------------------
    svgen1.Ualpha = ipark1.Alpha;
 	svgen1.Ubeta = ipark1.Beta;
  	SVGENDQ_MACRO(svgen1)

// ------------------------------------------------------------------------------
//  Connect inputs of the PWM_DRV module and call the PWM signal generation macro
// ------------------------------------------------------------------------------
 	//【FOC步骤6】 将PWM输出----------------------------------------------------------------------
	pwm1.MfuncC1 = svgen1.Ta;
	pwm1.MfuncC2 = svgen1.Tb;
	pwm1.MfuncC3 = svgen1.Tc;
	PWM_MACRO(1,2,3,pwm1)

	//当单独控制MOTOR1时，可进行母线电压的检测
	//当检测驱动板右上角的P601供电小于一定电压时，进入等待中断服务函数，同时改变C0函数的执行时间进而改变D400的闪烁速度
	if(volt1.DcBusVolt < POWER_DROW_LEV)//0.1
	{
		if(fabs(speed1.SpeedRpm) < 100)
		{
			CpuTimer2Regs.PRD.all =  15000000;    // C tasks，  mSec100 对应参数 15000000
			closeBridge();   //关闭6个MOS，使得电机惯性自由停机
			//openLowBridge(); //打开3个下管，关闭3个上管；制动停机（可能造成急停 咚 的一声冲击）
			EALLOW;
			PieVectTable.EPWM1_INT = &FOCIdleISR;  //等待再次启动
			EDIS;
		}
	}

// ------------------------------------------------------------------------------
//    Call the DATALOG update function.
// ------------------------------------------------------------------------------
	dlog.update(&dlog);

	EPwm1Regs.ETCLR.bit.INT = 1;

    // Acknowledge interrupt to recieve more interrupts from PIE group 3
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}// MainISR Ends Here


/**********************************************************/
/********************Offset Compensation*******************/  
/**********************************************************/

interrupt void OffsetISR(void)
{
    // volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // 或者采用电压判断
    if((AdcMirror.ADCRESULT1)*0.00024414 < 0.45) //判断U相电压是否为1.65V左右,等待驱动板上电
    {
        DELAY_US(100000);
        GpioDataRegs.GPATOGGLE.bit.GPIO8 = 1;       //D400闪烁
    }
    else
    {
        IsrTicker++;
        //计算偏差
       if (IsrTicker>=5000)
    	{	
				offsetA= K1*offsetA + K2*(AdcMirror.ADCRESULT1)*0.00024414; 			//Phase A offset
				offsetB= K1*offsetB + K2*(AdcMirror.ADCRESULT2)*0.00024414; 			//Phase B offset
				offsetC= K1*offsetC + K2*(AdcMirror.ADCRESULT3)*0.00024414; 			//Phase C offset
				volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909;           // DC Bus voltage meas.
#if (MOTOR_TYPE !=  MOTOR1)
				offsetA2= K1*offsetA2 + K2*(AdcMirror.ADCRESULT9)*0.00024414; 			//Phase A offset
				offsetB2= K1*offsetB2 + K2*(AdcMirror.ADCRESULT10)*0.00024414; 			//Phase B offset
				offsetC2= K1*offsetC2 + K2*(AdcMirror.ADCRESULT11)*0.00024414; ;			//Phase C offset
#endif
    	}
       volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
		//采样偏差时间到达，切换到  MainISR  中断服务函数，进行FOC运算
		if(IsrTicker > 20000)
		{
			// 等待母线供电，AIN7,采样的值判断
			// 对于48V  IR2136驱动板  16.9K / (16.9K + 300K) x 母线电压22V = 1.1732， 换成IQ格式，1.1732/3.3 =  0.355系数
			// 对于高压IPM驱动板    9.09K /（820K+300K+9.09K）x 母线电压（100V） = 0.8V，换成IQ格式，1.21/3.3 = 0.367系数
			if(volt1.DcBusVolt > POWER_UP_LEV)// 0.355
			{
				IsrTicker=0;
				//当驱动板右上角的P601正确供电后，改变C0函数的执行时间进而改变D400的闪烁速度
				CpuTimer2Regs.PRD.all =  60000000;    // C tasks，  mSec100 对应参数 15000000

				EALLOW;
				#if (MOTOR_TYPE ==  MOTOR1)
					PieVectTable.EPWM1_INT = &MainISR; //切换到FOC主运算中断函数
				#elif (MOTOR_TYPE ==  MOTOR2)
					PieVectTable.EPWM4_INT = &MainISR;
				#elif (MOTOR_TYPE ==  MOTOR_DUAL)
					PieVectTable.EPWM4_INT = &MainISR;
				#endif
				EDIS;
			}
		}
    }
// 清除中断标识位
	EPwm1Regs.ETCLR.bit.INT = 1;
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}
//*************** End of Offset Comp. ********************//


/**********************************************************/
//无感smo控制，等待启动状态
//有2个状态进入该函数， 1是 无感运行过程中，速度设置为 0 ； 2是在实时运行过程中，母线电源P601断电
/**********************************************************/
interrupt void FOCIdleISR(void)
{
	volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
	// 等待母线供电，AIN7,采样的值判断
	// 对于48V  IR2136驱动板  16.9K / (16.9K + 300K) x 母线电压22V = 1.1732， 换成IQ格式，1.1732/3.3 =  0.355系数
	// 对于高压IPM驱动板    9.09K /（820K+300K+9.09K）x 母线电压（100V） = 0.8V，换成IQ格式，1.21/3.3 = 0.367系数
	if(volt1.DcBusVolt > POWER_UP_LEV)//0.355
	{
		//当驱动板右上角的P601正确供电后，改变C0函数的执行时间进而改变D400的闪烁速度
		CpuTimer2Regs.PRD.all =  60000000;    // C tasks，  mSec100 对应参数 15000000
		lsw=0;
		lsw_cnt =0;
		lswWaitStart =0;
		Zpos=0;

		posMotor.cntr1 = 0;
		posMotor.ptr1  = 0;

		//清除PI累积
		pi_pos.ui=0;
		pi_pos.i1=0;
		pi_spd.ui=0;
		pi_spd.i1=0;
		pi_id.ui=0;
		pi_id.i1=0;
		pi_iq.ui=0;
		pi_iq.i1=0;

		setPWMFree();  //失效强制输出寄存器，恢复控制, 设置CSFx = 0
		EALLOW;
		PieVectTable.EPWM1_INT = &MainISR; //切换到FOC主运算中断函数
		EDIS;

	}

	// 清除中断标识位
	EPwm1Regs.ETCLR.bit.INT = 1;
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;
}


//#################################################
//IPM报警输出，TZ触发设定PWM禁止输出，强制输出低，关闭PWM
//-----------------------------------------------
void HVDMC_Protection(void)
{
      EALLOW;
      
// Configure Trip Mechanism for the Motor control software
// -Cycle by cycle trip on CPU halt
// -One shot IPM trip zone trip 
// These trips need to be repeated for EPWM1 ,2 & 3

//===========================================================================
//Motor Control Trip Config, EPwm1,2,3
//===========================================================================
    
// CPU Halt Trip  
      EPwm1Regs.TZSEL.bit.CBC6=0x1;
      EPwm2Regs.TZSEL.bit.CBC6=0x1;
      EPwm3Regs.TZSEL.bit.CBC6=0x1;

      EPwm1Regs.TZSEL.bit.OSHT1   = 1;  //enable TZ1 for OSHT
      EPwm2Regs.TZSEL.bit.OSHT1   = 1;  //enable TZ1 for OSHT     
      EPwm3Regs.TZSEL.bit.OSHT1   = 1;  //enable TZ1 for OSHT

// What do we want the OST/CBC events to do?
// TZA events can force EPWMxA
// TZB events can force EPWMxB

      EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO; // EPWMxA will go low 
      EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO; // EPWMxB will go low
      
      EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO; // EPWMxA will go low 
      EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO; // EPWMxB will go low
      
      EPwm3Regs.TZCTL.bit.TZA = TZ_FORCE_LO; // EPWMxA will go low 
      EPwm3Regs.TZCTL.bit.TZB = TZ_FORCE_LO; // EPWMxB will go low
      
      
      EDIS;

     // Clear any spurious OV trip
      EPwm1Regs.TZCLR.bit.OST = 1;
      EPwm2Regs.TZCLR.bit.OST = 1;
      EPwm3Regs.TZCLR.bit.OST = 1;  
      
//************************** End of Prot. Conf. ***************************//
}


//#################################################
//IPM  使能输出引脚初始化
//-----------------------------------------------
void IPM_EN(void)
{
	EALLOW;
	oENIPMMUX = 0;
	oENIPMDIR = 1;
	EDIS;
	oCLEARIPM();//先关闭IPM输出,PWM初始化完毕之后再开启
}


//#################################################
//初始化独立按键 S1
//连接到GPIO34
//-----------------------------------------------
void InitKEY()
{
	EALLOW;
	S100MUX = 0;//GPIO功能
	S100DIR = 0;//输入
	S100PUD = 1;//由于开发板外置了上拉电阻，禁用DSP内部上拉
	EDIS;
}


//---------------------------------------------------------------------------
//控制板S1按键检测函数
//当电机运行时，S1控制运行方向的切换
//STOP=0, 停止
//CCW=1,  顺时针
//CW=2,   逆时针
char dirBuf[]={0,2,0,1}; //按键S1控制 4个状态， 停止 逆时针正转  停止 顺时针反转
char dirIdex=0;
//---------------------------------------------------------------------------
void SW_Task(keySlt Sx,char keyVal)
{
	if(keyVal == keyValCode[Sx])
	{
		MotorSW[Sx].ClickCNT++;
	}
	else
	{
		//Tips：若使能超长按和长按 进行设置速度的功能，需要把可调电阻采样设置速度的功能取消
		if(MotorSW[Sx].ClickCNT >= 12*MotorSW[Sx].pressDEF)    //超长按，电机以低速运行
		{
			;//ADC_speed = 300;
		}
		else if(MotorSW[Sx].ClickCNT >= 4*MotorSW[Sx].pressDEF)//长按，电机加速
		{
			;//ADC_speed += 300;
		}
		else if (MotorSW[Sx].ClickCNT >= MotorSW[Sx].pressDEF)//短按，切换正反转
		{
			switch(Sx)
			{
				case S100:

//					if(lsw == 3) //启动
//					{
//						rc1.TargetValue = (float)(EQep1Regs.QPOSCNT)/(float)(QEP_PULSE_PER_CHNL*4) + Zpos;  //当前位置记录
//						Zpos+= 0.5;//定位到0.5圈位置作为初始位置
//						lsw = 2;
//						oENIPM();
//					}
//					else if(lsw ==2)//停止
//					{
//						;
//					}

					break;
			}
		}
		MotorSW[Sx].ClickCNT = 0;
	}
}

//#################################################
//关闭6个管
//-----------------------------------------------
void closeBridge(void)
{
EALLOW;
	EPwm1Regs.AQCSFRC.bit.CSFA=1;
	EPwm1Regs.AQCSFRC.bit.CSFB=1;
	EPwm2Regs.AQCSFRC.bit.CSFA=1;
    EPwm2Regs.AQCSFRC.bit.CSFB=1;
	EPwm3Regs.AQCSFRC.bit.CSFA=1;
	EPwm3Regs.AQCSFRC.bit.CSFB=1;
EDIS;
}



//#################################################
//电机停止时，三个上管关闭，三个下管开启
//-----------------------------------------------
void openLowBridge(void)
{
EALLOW;
	EPwm1Regs.AQCSFRC.bit.CSFA=1;
	EPwm1Regs.AQCSFRC.bit.CSFB=2;
	EPwm2Regs.AQCSFRC.bit.CSFA=1;
    EPwm2Regs.AQCSFRC.bit.CSFB=2;
	EPwm3Regs.AQCSFRC.bit.CSFA=1;
	EPwm3Regs.AQCSFRC.bit.CSFB=2;
EDIS;
}


//#################################################
//CSFA  CSFB 寄存器设置0， 强制输出失效
//-----------------------------------------------
void setPWMFree(void)
{
	EALLOW;
		EPwm1Regs.AQCSFRC.bit.CSFA=0;
		EPwm1Regs.AQCSFRC.bit.CSFB=0;
		EPwm2Regs.AQCSFRC.bit.CSFA=0;
	    EPwm2Regs.AQCSFRC.bit.CSFB=0;
		EPwm3Regs.AQCSFRC.bit.CSFA=0;
		EPwm3Regs.AQCSFRC.bit.CSFB=0;
	EDIS;
}


unsigned int CRCcode;
char CmdT[20];
int GetCRC16(char *inPtr, unsigned int len);
char SUMcheck(char *dataBuf,Uint16 len);

//串口上传数据，进行图形曲线的绘制,4通道，1450000bps
//波特率以 void SCI_Init() 函数初始化设定为准
//上传通道数 设定到 CmdT[0]
// 如果需要上传更密集的曲线以便观测图形的连续性，则请自行修改为观测1条曲线。
char chx=0;
void DrawLine()
{
    unsigned int CRCcode;
    char CmdT[20];
    int16 temp ;
        //上传参数，配合电机软件观测
        //上传格式  ： 参数数量 + （2个byte为一个参数，高位在前） 参数1 参数2 。。。。。 + 和校验
       CmdT[0]= 4;// 设置通道数

       scia_xmit(CmdT[0]);//n个参数

//
//     /*  可以查看的参数，如果是IQ格式，需要转换为浮点数，乘以1000放大为整数，再 加上1000 （因为串口图形软件只能显示正数，加1000相当于抬升1000个单位）
//      *  除了以下参数之外，任何参数均可上传进行实时观测
//      * _IQtoF(svgen1.Ta),_IQtoF(svgen1.Tb),_IQtoF(svgen1.Tc)
//      * _IQtoF(clarke1.Alpha )，_IQtoF(clarke1.Beta ) ， _IQtoF(park1.Qs),_IQtoF(park1.Qs)
//      * _IQtoF(qep1.ElecTheta), _IQtoF(qep1.MechTheta)
//      * _IQtoF(pi_iq.Ref)，_IQtoF(pi_iq.Fbk)，_IQtoF(pi_iq.Out)
//      * _IQtoF(pi_id.Ref)，_IQtoF(pi_id.Fbk)，_IQtoF(pi_id.Out)   temp = 1000 + 1000*_IQtoF(speed1.ElecTheta);   //编码器角度
//      *
//      * 如果是正整数，直接赋值查看即可
//      *  EQep1Regs.QPOSCNT,qep1.QepCountIndex
//      * */
//

       temp =  1000+1000*_IQtoF(clarke1.As);    //AdcMirror.ADCRESULT1 U相电流原始值
       CmdT[1] = (temp)>>8;
       CmdT[2] = (temp)&0XFF;
       HexPrintf(temp);

       temp =  1000+1000*_IQtoF( clarke1.Bs);//AdcMirror.ADCRESULT2 V相电流原始值
       CmdT[3] = (temp)>>8;
       CmdT[4] = (temp)&0XFF;
       HexPrintf(temp);

       temp = 1000+1000*_IQtoF(endat1.ElecTheta); //电气角度
       CmdT[5] = (temp)>>8;
       CmdT[6] = (temp)&0XFF;
       HexPrintf(temp);


        if(speed1.SpeedRpm < 0)//显示正数
            temp =  -speed1.SpeedRpm;// 反馈速度RPM   //IQ格式  RPM1000+1000*_IQtoF(speed1.Speed);
        else
            temp =  speed1.SpeedRpm;// 反馈速度RPM
       CmdT[7] = (temp)>>8;      //通道4
       CmdT[8] = (temp)&0XFF;
       HexPrintf(temp);

#if DRAWLINE_CHECK
           CRCcode = SUMcheck(&CmdT[0],(CmdT[0]<<1)+1);//上传和校验
           scia_xmit(CRCcode&0xff);
#else
           CRCcode = GetCRC16(&CmdT[0],(CmdT[0]<<1)+1);//上传CRC校验
           HexPrintf(CRCcode);
#endif
}



//和校验； 注意返回是8bit数
char SUMcheck(char *dataBuf,Uint16 len)
{
    Uint16 sumData,i;

    sumData=0;
    for(i=0;i<len;i++)
    {
        sumData +=dataBuf[i];
    }
    return sumData&0xff;
}

//#################################################
//CRC 校验
//-----------------------------------------------
int GetCRC16(char *inPtr, unsigned int len) {
	unsigned int crc = 0xffff;
	unsigned char index;

	while (len > 0) {
		crc ^= (*inPtr)&0xff;
		for (index = 0; index < 8; index++) {
			if ((crc & 0x0001) == 0)
				crc = crc >> 1;
			else {
				crc = crc >> 1;
				crc ^= 0xa001;
			}
		}
		len -= 1;
		inPtr++;
	}
	return (((crc & 0x00ff) << 8) | ((crc & 0xff00) >> 8));
}

void DMAInitialize(void)
{
    EALLOW;

    // Perform a hard reset on DMA
    DmaRegs.DMACTRL.bit.HARDRESET = 1;
    asm (" nop"); // one NOP required after HARDRESET

    // Allow DMA to run free on emulation suspend
    DmaRegs.DEBUGCTRL.bit.FREE = 1;

    EDIS;
}





//===========================================================================
// No more.
//===========================================================================
