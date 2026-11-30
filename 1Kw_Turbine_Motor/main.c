/* ==============================================================================
 * 技术支持QQ 2071347680 ，加Q请附言订单号
 * 版权所属： M新动力，淘宝店 https://shop111940119.taobao.com
 *

  旋变模块上的拨码开关，均位于OFF位置，勿动。

  D400快闪： 等待驱动板上电
  D401闪烁：驱动板未上电或者驱动板触发DSP的TZ报警； 请复位DSP或者 驱动板与控制板同时上电。

  驱动板的JP2可以给DSP的JP2提供5V供电，驱动板上电即为DSP板上电（推荐这个方式的上电）
  电机停止时，数码管显示旋变位置， 0-359.9度。
  电机运行时，显示实时速度。



 *
 * 进行速度闭环PI计算，速度闭环的输出，作为Q轴电流的给定再进行电流PI闭环运算
   在mainIST中断服务函数里，提供了6步FOC步骤的注释说明

   电机核心代码说明： 一个低脉冲先触发AD2S1210，再读取角度、读取速度。利用该角度与速度，进行FOC算法计算。
                      在mainIST中断服务函数里，提供了6步FOC步骤的注释说明

###############################################################################
基于28335的旋变PMSM电机控制例程，
硬件组成：DSP28335对插AD2S1210模块+ IR2136驱动板（或者IPM驱动板） + 48V 旋变PMSM电机（或者220V高压旋变电机）  +  48V电源(或者IPM驱动板高压电源+24V电源)   + 相关配线

配套我们提供电机的旋变信号定义： 黑REF+ 黑白REF-  绿SIN+  绿白SIN- 红COS+ 红白COS-

28335控制板的J2跳线帽（位于板子靠上中间）靠左短接；
28335的P203与JP2连接驱动板； 注意DSP28335 EU2隔离通信/网口控制板由于功耗较大，需要单独给EU2版本提供5V电源（从黑色电源座或者USB口），而不从驱动板的JP2取电
###############################################################################

 *
 *若配套我们电机，请在 HVPM_Sensorless-Settings.H  里选择 对应电机型号
 *   #define MOTOR_VOLT_TYPE MOTOR_VOLT_48V_200W_Resolver_ACSM60  //48V 200W旋变伺服电机
 *
 *   本程序运行有感例程
 *   #define SENSOR_TYPE SENSOR_ON //选择有感控制

 *   2种情况下的上电顺序：
 *   A，已经烧写好程序的上电顺序（不是CCS在线仿真时）：建议同时上电（驱动板JP2通过白线XH2P连接DSP的JP2，驱动板给DSP供电），
                                                       或者控制板上电、驱动板上电P601,最后点击控制板的复位按键；
     B，正在调试时（CCS在线仿真时），无需来回断电驱动板，保持上电状态（除非电机堵转等异常情况发生需要断电驱动板），下载后点击运行即可；
     建议调试时用RAM模式调试，比FLASH模式下载快，并且不会发生误上锁FLASH密码区的情况。

     ------------------新手注意---------------------------------------------------------------------------------------
     1，别在下载flash时，断电，或者复位，或者取消正在下载的操作，否则有可能锁住芯片；
     2，电机调试时，ccs不能设置断点，不能暂停，否责pwm持续导通可能烧坏mos；
     3，电机高速运行时，不能直接复位DSP控制板,需要先将电机通过按键控制停下来，或者断开驱动电源让电机停下来。
     4，台式示波器探头负极和 电源插头的屏蔽E 是短接在一起的，   不能用探头负去接  UVW，否则烧毁驱动板

若自备旋变电机的，需要设置以下几个基础信息以及实验步骤（必须按步骤顺序）：
     1，电机极对数，在  HVPM_Sensorless-Settings.H   里，设置define,比如 4极对电机，  设置  #define POLES   8  // Number of poles
     2，暂不接电机UVW，通过手拧电机轴，看数码管显示电机是否从0-360度表示一圈，注意要连续变化才对。
     3，在当前的main文件里开头，选择设置程序开环模式。OPEN_LOOP_TEST
     4，RAM模式下载运行，按键S1-S5运行，S6停止。 切记，如果堵转、抖动，请立即断电驱动电源P601接口的（比如关闭空开）
        尝试设置。不转情况下，再设置 下面第二句打开参与编译
         endat1.ElecTheta  = _IQfrac(endat1.PolePairs * endat1.MechTheta); // 取小数部分，Compute the electrical angle in Q24
        //endat1.ElecTheta  = 1.0 - endat1.ElecTheta;
      5，若第4步都试过了，注意是2种角度的给定。  如果都不转的话，还是屏蔽 1.0减去ElecTheta的这句； 然后更换UVW，看哪UVW线序可以正反转的。

      以上开环可以转之后，需要进行电气零度与旋变传感器零度的偏差查找：
      6，设置电机抱轴，手拧看动不动，确保不动很紧，再断电，断开UVW，
      7，回到这个程序，不接UVW，下载程序，读取旋变的位置反馈值（Position观测这个变量），即为偏差值
      8，将偏差值在  HVPM_Sensorless-Settings.H   里做更正，#define CALIBRATEANGLE             65439//16288

      以上完成了偏差值的查找
      9，将程序设置闭环模式的define，接上UVW，上电运行试试效果

      以下关于旋变的经验分享：
      10，旋变的接线，REF+ -之间是 30欧姆电阻，SIN 和 COS之间是60欧姆左右；依据这个判断检查一下 。通常，REF的电阻是 sin cos的一半。
      11，旋变接线如果正负接反等，会导致角度对称非正确的角度，需要调换正负线序，或者UVW需要更新线序之类的、

###############################################################################
//串口上传参数，配合图形软件使用--------------------------------
//进行图形观测，需在主循环里 A0任务 调用  DrawLine()函数
//1.波特率1450000bps，  2.通道数设置 和 实际上传通道数一致，本例程设置的通道数为4
//DrawLine函数上传格式  ： 参数数量 +  参数1  + 参数2 。。。。。 + 校验 ， （2个byte为1个参数，高位在前）
###############################################################################

###############################################################################
--------------单电机 MOTOR1 无感控制说明-------------------------
在需要HVPM_Sonsorless-Settings.h 里设置一款电机

设置单电机MOTOR1控制模式：#define MOTOR_TYPE MOTOR1  ， 左侧的P203接口连接到驱动板
设置 #define SENSOR_TYPE SENSOR_OFF  选择无感闭环方式（速度、电流）
设置 模拟AIN0 AIN6映射跳线帽：需要将DSP28335控制板上 J2的2个 跳线帽放置到左侧，分配AIN0和AIN6到Motor1上
Tips:无感采用IT的SMO算法

例程操作简要说明：（上电时，驱动板上的可调电阻 决定 电机运行的速度）
【驱动板左下角可调电阻】控制电机转速
【按键控制】按键控制电机正转、停止等操作 （TI 的无感SMO算法暂无法提供反转，需要更换UVW线序中的2根进行方向切换）
###############################################################################


###############################################################################
---------------单电机 MOTOR1 有感控制说明-------------------------
设置单电机MOTOR1控制模式：#define MOTOR_TYPE MOTOR1  ， 左侧的P203接口连接到驱动板
设置 #define SENSOR_TYPE SENSOR_ON  选择有感闭环方式
设置 模拟AIN0 AIN6映射跳线帽：需要将DSP28335控制板上 J2的2个 跳线帽放置到左侧，分配AIN0和AIN6到Motor1上

例程操作简要说明： 按键S1-S5控制运行，S6停止。其中S4 S5根据驱动板可调电阻设置正反转速度。

###############################################################################

【故障报警】28335控制板的D401快闪指示驱动板故障，原因：
 * 1、IPM驱动板右下角的P605未供电，需要固定的24V输入，重点检查该项
 * 2、DSP先上电，而驱动板后上电。因为DSP先运行的话，而驱动板未上电会检测驱动板TZ报警
 * 3、驱动板发生报警，可能启动过程中发生过流， 可增加SHUNT电阻提高硬件检测过流门限（注意联系技术再修改）
###############################################################################





###############################################################################

###############################################################################
//MOTOR1的 AD模拟口端口的编号（DSP28335的P203接口）
//0A  MOS温度 （28335 EU1开发板)
//6A  可调电阻
//1A  U相电流
//1B  V相电流
//3A  W相电流
//2A  三相电流和
//7B  U相电压
//6B  V相电压
//4B  W相电压
//7A  母线电压
###############################################################################

=================================================================================  */

// Include header files used in the main function
#include "PeripheralHeaderIncludes.h"
#include "HVPM_Sensorless-Settings.h"
#include "IQmathLib.h"
#include "HVPM_Sensorless.h"
#include <math.h>
#include "sci_base.h"
#include "TM1650_IIC.h"
#include "AD2S1210.h"
#include "xintf.h"

#define DRAWLINE_CHECK 1 // 和校验设置为1采用高刷串口图形软件  ， CRC为0 采用3B laview串口图形软件

//###############################################################################
//选择MOTOR1  ，DSP28335的P203 接排线至驱动板的P203
#define MOTOR1 1
#define MOTOR_TYPE MOTOR1

//###############################################################################
//选择有传感器速度闭环 或者 无感运行
#define  SENSOR_ON   1
#define  SENSOR_OFF  2    //三菱IPM隔离驱动板暂不支持无感模式

#define SENSOR_TYPE SENSOR_ON //选择有感或者无感控制

#if ((MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM90) || (MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_1KW_ACSM90))
	Uint16  sensorOnHighSpeed  =  2500;   //RPM
	Uint16  sensorOnLowSpeed  =   300;    //RPM
#else
	Uint16  sensorOnHighSpeed  =  3000;
	Uint16  sensorOnLowSpeed  =   300;
#endif

#if ((MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM90) || (MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_1KW_ACSM90))
	//Tips： 无感建议最小速度不低于500RPM
	Uint16  sensorOffHighSpeed  =  2000;   //RPM
	Uint16  sensorOffLowSpeed  =   800;    //RPM
#else
	//Tips： 无感建议最小速度不低于600RPM
	Uint16  sensorOffHighSpeed  =  2200;   //RPM
	Uint16  sensorOffLowSpeed  =   800;    //RPM
#endif

//--------------------------------------自备电机的用户，需要OPEN_LOOP_TEST 和 INDEX_FIND 开始调试，通过之后，再设置CLOSE_LOOP，共计3步，请看本文件上述注释-----------------------------------
//--------------------------------------以下3个define,只能开启1个----------------------------------------------------------------------------------------------
#define OPEN_LOOP_TEST  //开环运行模式（开环模式下也需要编码器）
//#define INDEX_FIND     //初次上电，进行零位查找，需要将偏移量结果保存至 qep1.CalibratedAngle
//#define CLOSE_LOOP      //闭环运行模式

// Used for running BackGround in flash, and ISR in RAM
extern Uint16 *RamfuncsLoadStart, *RamfuncsLoadEnd, *RamfuncsRunStart;
//将代码放置RAM里，提高运行效率
#ifdef DSP28335_FLASH
#pragma CODE_SECTION(MainISR,"ramfuncs");
#pragma CODE_SECTION(OffsetISR,"ramfuncs");
#pragma CODE_SECTION(FOCIdleISR,"ramfuncs");
#endif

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
long temppos;
long lastPos=0;
Uint16 startRES = 0;

void DMAInitialize(void);
interrupt void MainISR(void);    //FOC 运行中断服务函数
interrupt void OffsetISR(void); //上电时，采样电流的偏差值进行运算校准使用 的 中断服务函数，之后再切换到 MainISR
interrupt void FOCIdleISR(void); //FOC 等待 中断服务函数

void DeviceInit();
void MemCopy();
void InitFlash();
void HVDMC_Protection(void);
void TZ_OSHT_Ctr(Uint16 enFlag);
void closeBridge(void);
void openLowBridge(void);
void setPWMFree(void);
void IPM_EN(void);
void InitKEY(void);
void scanKey(void);
void RYInit(void);
void SCIB_SendFeedback(void);

//独立按键S1
#define S1GPIO GPIO34
#define S1MUX GpioCtrlRegs.GPBMUX1.bit.S1GPIO
#define S1DIR GpioCtrlRegs.GPBDIR.bit.S1GPIO
#define S1PUD GpioCtrlRegs.GPBPUD.bit.S1GPIO
#define S1QSEL GpioCtrlRegs.GPBQSEL1.bit.S1GPIO
#define rS1DAT()  GpioDataRegs.GPBDAT.bit.S1GPIO

//自定义变量和函数
typedef enum
{
  STOP=0,  //停止
  CCW=1,  //顺时针
  CW=2    //逆时针
}MOTOR_DIR;

char MotorDir=CCW;     //电机运行状态（顺时针转、逆时针转（仅有感支持）、停止）
//STOP=0, 停止--------------S6按键
//CCW=1,  顺时针------------S5按键
//CW=2,   逆时针------------S4按键


int GetCRC16(char *inPtr, unsigned int len);//CRC校验
void DrawLine(void);  //硬件串口上传参数，结合 电脑串口图形软件使用；  注意上传参数 个数 、波特率 等需要上下位机对应才能正常显示图形
void DrawLine_TFT(void);


#if (SENSOR_TYPE ==  SENSOR_ON)
_iq VdFindIndex[] = {_IQ(0.5),_IQ(0.15),_IQ(0.15),_IQ(0.1), _IQ(0.05),_IQ(0.2)};   //上电时，给定D轴的值，以便进行初始位置的查找（俗称抱轴）
_iq IqRef[] =       {_IQ(0.3),_IQ(0.2), _IQ(0.3), _IQ(0.25),_IQ(0.06),_IQ(0.12)};			//Iq reference (pu)  lsw为1时，开环运行的速度
#else
_iq VdFindIndex[] = {_IQ(0.05),_IQ(0.03),_IQ(0.15),_IQ(0.1), _IQ(0.05),_IQ(0.05)};   //上电时，给定D轴的值，以便进行初始位置的查找（俗称抱轴）
_iq IqRef[] =       {_IQ(0.02),_IQ(0.2), _IQ(0.3), _IQ(0.25),_IQ(0.06),_IQ(0.12)};			//Iq reference (pu)  lsw为1时，开环运行的速度
#endif

_iq VdTesting = _IQ(0.0);			// Vd reference (pu)
_iq VqTesting = _IQ(0.15);			// Vq reference (pu)
_iq IdRef = _IQ(0.0);				// Id reference (pu)

int16 ADC_speed = 600;          //ADC原始值换做设定速度值
int16 KEY_speed = 100;          //按键设定速度值
int16 Set_speed ;               //设定速度值
char speedSorce =2;             //设定速度来源  0--可调电阻；  1--S1,S2,S3按键设定,
_iq  SpeedRefLast,SpeedRefTemp ;//上一次可调电阻设定速度值，临时设定值

#define TORQUE_CMD_UNIT_NM        (0.01f)
#define TORQUE_KT_NM_PER_A        (MOT_EM_KT_NM_PER_A_PEAK)
#define TORQUE_KT_IS_RMS_CURRENT  (0)
#define TORQUE_IQ_PU_MAX          (0.15f)
#define TORQUE_IQ_SLEW_PU_PER_ISR (0.0010f)
_iq TorqueIqRefCmd = _IQ(0.0);
_iq TorqueIqRef    = _IQ(0.0);
int16 Set_torque   = 0;

Uint32 lsw_cnt=0;               //lsw状态切换计数
Uint32 lsw_def[2]={30,3000};  //无感运行的D轴抱轴时间

// State Machine function prototypes
//------------------------------------
// 三个定时器任务
void A0(void);	//state A0
void B0(void);	//state B0
void C0(void);	//state C0
// Variable declarations
void (*Alpha_State_Ptr)(void);	// Base States pointer  三个定时器任务的指针函数
volatile Uint16 upload_enable = 0;    // 默认不上传
volatile Uint16 upload_divider = 50;    // 默认最快
// Motor1 的 U V W 三相 电流采样的偏移量， 无电流时，在1.65V左右，
_iq offsetA=0;
_iq offsetB=0;
_iq offsetC=0;
_iq K1=_IQ(0.998);		//Offset filter coefficient K1: 0.05/(T+0.05);
_iq K2=_IQ(0.001999);	//Offset filter coefficient K2: T/(T+0.05);
extern _iq IQsinTable[];
extern _iq IQcosTable[];

_iq  SpeedRef = _IQ(0.05);           // For Closed Loop tests 速度参考值，本程序由C0函数提供SpeedRef

float32 T = 0.001/ISR_FREQUENCY;    // Samping period (sec), see parameter.h 

Uint32 IsrTicker = 0;
Uint16 lsw=0;                       //lsw状态，0抱轴，1电流闭环运行直至找到Z信号， 2电流速度闭环运行
Uint16 TripFlagDMC=0;				//PWM trip status  TZ触发中断标识

// Default ADC initialization 
int ChSel[16]   = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
int	TrigSel[16] = {5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5};
int ACQPS[16]   = {8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8};


//1，声明4个通道观测
int16 DlogCh1 = 0;
int16 DlogCh2 = 0;
int16 DlogCh3 = 0;
int16 DlogCh4 = 0; 


Uint16 SpeedLoopPrescaler = 10;      // Speed loop prescaler
Uint16 SpeedLoopCount = 1;           // Speed loop counter

// Instance a position estimator
SMOPOS smo1 = SMOPOS_DEFAULTS;

// Instance a sliding-mode position observer constant Module
SMOPOS_CONST smo1_const = SMOPOS_CONST_DEFAULTS;

// Instance a QEP interface driver 
QEP qep1 = QEP_DEFAULTS; 

// Instance a few transform objects
CLARKE clarke1 = CLARKE_DEFAULTS;
PARK park1 = PARK_DEFAULTS;
IPARK ipark1 = IPARK_DEFAULTS;


// Instance PI regulators to regulate the d and q  axis currents, and speed
PI_CONTROLLER pi_spd = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER pi_id  = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER pi_iq  = PI_CONTROLLER_DEFAULTS;
float Zpos=0.0;                                 //初始定位
Uint16 lswWaitStart=0;

// Instance a PWM driver instance
PWMGEN pwm1 = PWMGEN_DEFAULTS;

PWMGEN pwm2 = PWMGEN_DEFAULTS;

// Instance a PWM DAC driver instance
PWMDAC pwmdac1 = PWMDAC_DEFAULTS;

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
//2. 定义dlog
DLOG_4CH dlog = DLOG_4CH_DEFAULTS;

Uint16 i,Tmp = 0;
char keyReg=0;
extern Uint16 controlMode ;
volatile float32 FlowCmdFiltered = 0.0f;

Uint16 unlockTFT[]={0xEE, 0x09 ,0xDE ,0xED ,0x13 ,0x31 ,0xFF ,0xFC ,0xFF ,0xFF};
Uint16 setBPSTFT[]={0xEE,0xA0,0x0D,0xFF,0xFC,0xFF,0xFF};
void DrawLine_TFT(void);
//------------------------------------主函数----------------------------------------
void main(void)
{
	DeviceInit(); // 系统时钟初始化、外设时钟初始化.GPIO初始化

	IPM_EN();     // IPM 使能引脚初始化
//	RYInit();     //继电器控制负载切换的IO输出引脚初始化
	MotorDir = 0;
//	while(rDRVEN1DAT()==0);

	InitKEY();    // 初始化按键S1， 程序中用以改变运行方向（有感运行可设置方向，无感SMO仅能单向运行）、停止等

    //初始化SCIA（占用GPIO28---SCI_RX  GPIO29_SCI_TX），波特率1450000bps，
    //接收中断
	SCI_Init();//不开接收中断
	open_uart_debug(); //printf 函数连接，固定用法，将底层发送函数放置于 my_write 函数内即可； 串口助手采用  ASCII 格式显示

//	SCIC_Init();  //连接出口TFT屏使用，默认不开启编译
//    for(i=0;i<10;i++) {scia_xmit(unlockTFT[i]);}
//    DELAY_US(1000);
//    for(i=0;i<7;i++)  {scia_xmit(setBPSTFT[i]);}
//    DELAY_US(1000);


	//波特率，921600bps;  采用FIFO，深度8字节；
	//若初始化配置为中断方式： 需要接收到8个字节，才进行一次中断； 响应中断之后，调用函数SCIB_485Res();处理
	//若初始化配置为查询非中断方式，调用函数 enSCIBRevOnce() 处理；
	SCIB_Init();   //SCIB 作为RS485通信，注意跳线帽J6  靠上的跳线帽向左短接；
	//scib_xmit('B\n');//测试发送一个字符
	Scib_msg("SCIB Ready!\r\n");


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
	CpuTimer0Regs.PRD.all =  mSec0_5;     //mSec1->150000		// A tasks  的执行周期 （本例程的A0函数）
	CpuTimer1Regs.PRD.all =  45000000;    // B tasks  的执行周期 （本例程的B0函数）300ms
	CpuTimer2Regs.PRD.all =  mSec100;   // C tasks  的执行周期 （本例程的C0函数）
	//当驱动板右上角的P601正确供电后，改变C0函数的执行时间进而改变D400的闪烁速度

// Tasks State-machine init
	Alpha_State_Ptr = &A0;  //函数指针指向A0函数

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

// Initialize PWM module
#if (MOTOR_TYPE ==  MOTOR1)
    pwm1.PeriodMax = SYSTEM_FREQUENCY*1000000*T/2;  // Prescaler X1 (T1), ISR period = T x 1
    pwm1.HalfPerMax = pwm1.PeriodMax/2;
    pwm1.Deadband  = 3.0*SYSTEM_FREQUENCY;     	    //  微秒为单位 （一般1us--2us之间）
    PWM_INIT_MACRO(1,2,3,pwm1)
#endif
    //增加一对互补PWM4输出，仅做试验用，从DSP28335控制板上测试
//    pwm2.PeriodMax = SYSTEM_FREQUENCY*1000000/2/10000;//  //最后一个参数是 10K PWM频率
//    pwm2.HalfPerMax = pwm2.PeriodMax/2;
//    pwm2.Deadband  = 1.5*SYSTEM_FREQUENCY;     	        // 死区设置，微秒为单位 （一般1us--2us之间）
//	(*ePWM[4]).CMPA.half.CMPA = 225;  //占空比 从 pwm2.Deadband 到  pwm2.PeriodMax 范围；
//
//    PWM_HL_MACRO(4,pwm2)

// Initialize PWMDAC module
//  官方PWM 输出接到RC上，模拟DA输出，配合示波器进行某些变量的观测
//  用户可自行 使能 是否使用该功能，若使用的话，需要在相应的PWM输出口接入逻辑门电路 + RC  进行测试，电阻2.2K，电容0.22uF
//  该电路详见官方驱动板原理图  D:\ti\controlSUITE\development_kits\HVMotorCtrl+PfcKit_v2.1\~HVMotorCtrl+PFC-HWdevPkg\HVMotorCtrl+PFCKit-R1.1
//<HVMotorCtrl+PFC-SCH[R1.1].pdf>
//	pwmdac1.PeriodMax=500;		   	// @60Mhz, 1500->20kHz, 1000-> 30kHz, 500->60kHz
//	pwmdac1.HalfPerMax=pwmdac1.PeriodMax/2;
//	PWMDAC_INIT_MACRO(4,pwmdac1) 	// PWM 6A,6B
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
	//AdcRegs.ADCREFSEL.bit.REF_SEL  = 1;//外部2.048V基准源，DSP的ADC手册P27， ADC初始化顺序要求， 1.6章节；  注意仅U2L版本支持外置基准源
	//P203控制的驱动板1
    EPwm1Regs.ETSEL.bit.SOCAEN = 1;     /* Enable SOCA */
    EPwm1Regs.ETSEL.bit.SOCASEL = 2;    /* Enable period event for SOCA */
    EPwm1Regs.ETPS.bit.SOCAPRD = 1;     /* Generate SOCA on the 1st event */
	EPwm1Regs.ETCLR.bit.SOCA = 1;       /* Clear SOCA flag */
#endif

// Initialize QEP module
#if (MOTOR_TYPE == MOTOR1)
    qep1.LineEncoder = QEP_PULSE_PER_CHNL;  //-------------------------------------------重要设定编码器线数-----------------------------------------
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
  //  rg1.StepAngleMax = _IQmpy(_IQ(BASE_FREQ*T),_IQ(0.2));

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


#if (SENSOR_TYPE ==  SENSOR_ON)
    //RC斜坡函数步调
        rc1.RampDelayMax=1;
	#if( (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_200W_ACSM60 ) || (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_200W_Resolver_ACSM60) ||\
			(MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_400W_ACSM80)|| (MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_750W_ACSM80)|| \
			(MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_40CST)  )
	// 速度PI参数初始化，若速度变化响应过快可能导致IPM过流，适当降低PI参数
		pi_spd.Kp=_IQ(1.5);//    1.5                        |3.0
		pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//    0.8   |0.008
		pi_spd.Umax =_IQ(0.95);
		pi_spd.Umin =_IQ(-0.95);

	// ID参数初始化
	// Initialize the PI module for Id
		pi_id.Kp=_IQ(1.0);  //             |2.0
		pi_id.Ki=_IQ(T/0.04);//     0.01   |0.0055
		pi_id.Umax =_IQ(0.5);  //0.5
		pi_id.Umin =_IQ(-0.5);

	// IQ参数初始化
	// Initialize the PI module for iq
		pi_iq.Kp=_IQ(1.0);//              |2.0
		pi_iq.Ki=_IQ(T/0.04);//           |0.04
		pi_iq.Umax =_IQ(0.8);
		pi_iq.Umin =_IQ(-0.8);

	#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_36V_100W_60ASM )
		pi_spd.Kp=_IQ(1.5);//1.5 0.5
		pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//0.8
		pi_spd.Umax =_IQ(0.95);
		pi_spd.Umin =_IQ(-0.95);

	// ID参数初始化
	// Initialize the PI module for Id
		pi_id.Kp=_IQ(1.0);
		pi_id.Ki=_IQ(T/0.04);//0.01
		pi_id.Umax =_IQ(0.5);
		pi_id.Umin =_IQ(-0.5);

	// IQ参数初始化
	// Initialize the PI module for iq
		pi_iq.Kp=_IQ(1.0);
		pi_iq.Ki=_IQ(T/0.04);
		pi_iq.Umax =_IQ(0.8);
		pi_iq.Umin =_IQ(-0.8);
	#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_100W_60ASM )
	// Initialize the PI module for speed
		pi_spd.Kp=_IQ(1.0);
		pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
		pi_spd.Umax =_IQ(0.95);  //0.95
		pi_spd.Umin =_IQ(-0.95);

	// Initialize the PI module for Id
		pi_id.Kp=_IQ(0.3);   //1.0);
		pi_id.Ki=_IQ(0.003);   //T/0.04);
		pi_id.Umax =_IQ(0.5);  //0.3
		pi_id.Umin =_IQ(-0.5);

	// Initialize the PI module for Iq
		pi_iq.Kp=_IQ(0.3);   //1.0);
		pi_iq.Ki=_IQ(0.003);   //T/0.04);
		pi_iq.Umax =_IQ(0.8);  //0.95
		pi_iq.Umin =_IQ(-0.8); //0.95

	#elif ((MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_200W_60CST )|| (MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_200W_Resolver_ACSM60) || (MOTOR_VOLT_TYPE == MOTOR_VOLT_CAR_Resolver_ACSM60) )//|| MOTOR_VOLT_220V_400W_ACSM80 || MOTOR_VOLT_220V_750W_ACSM80

	 //48V 200W pmsm电机参数
		pi_spd.Kp=_IQ(1.5);//    0.5                        |3.0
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

#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_400W_60CST )
	// 400W 48V PMSM电机参数
		pi_spd.Kp=_IQ(1.0);
		pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
		pi_spd.Umax =_IQ(0.95);  //0.95
		pi_spd.Umin =_IQ(-0.95);

	// Initialize the PI module for Id
		pi_id.Kp=_IQ(0.3);   //1.0);
		pi_id.Ki=_IQ(0.003);   //T/0.04);
		pi_id.Umax =_IQ(0.5);  //0.3
		pi_id.Umin =_IQ(-0.5);

	// Initialize the PI module for Iq
		pi_iq.Kp=_IQ(0.3);   //1.0);
		pi_iq.Ki=_IQ(0.003);   //T/0.04);
		pi_iq.Umax =_IQ(0.8);  //0.95
		pi_iq.Umin =_IQ(-0.8); //0.95
#elif ( (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM90) || (MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_1KW_ACSM90))
		pi_spd.Kp=_IQ(1.5);//    0.5                        |3.0
		pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);//    0.8   |0.008
		pi_spd.Umax =_IQ(0.98);
		pi_spd.Umin =_IQ(-0.98);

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
		pi_iq.Umax =_IQ(0.9);
		pi_iq.Umin =_IQ(-0.9);
#elif ( MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1500W_Resolver_ACSM110)
        pi_spd.Kp=_IQ(0.7);
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
        pi_spd.Umax =_IQ(0.95);  //0.95
        pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
        pi_id.Kp=_IQ(1.6);   //1.0);
        pi_id.Ki=_IQ(0.003);   //T/0.04);
        pi_id.Umax =_IQ(0.5);  //0.3
        pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
        pi_iq.Kp=_IQ(1.6);   //1.0);
        pi_iq.Ki=_IQ(0.003);   //T/0.04);
        pi_iq.Umax =_IQ(0.95);  //0.95
        pi_iq.Umin =_IQ(-0.95); //0.95
#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_200W_Resolver_ACSM60)
    // 200W 24V PMSM电机参数
        pi_spd.Kp=_IQ(1.0);
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
        pi_spd.Umax =_IQ(0.95);  //0.95
        pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
        pi_id.Kp=_IQ(0.6);   //1.0);
        pi_id.Ki=_IQ(0.02);   //T/0.04);
        pi_id.Umax =_IQ(0.5);  //0.3
        pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
        pi_iq.Kp=_IQ(0.6);   //1.0);
        pi_iq.Ki=_IQ(0.02);   //T/0.04);
        pi_iq.Umax =_IQ(0.8);  //0.95
        pi_iq.Umin =_IQ(-0.8); //0.95
#else
    	pi_spd.Kp=_IQ(0.5);//1.5
    	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.8);//0.2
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

#elif(SENSOR_TYPE ==  SENSOR_OFF)
    	//RC斜坡函数步调
    	    rc1.RampDelayMax=2;
	#if ( (MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_200W_60CST) || (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_200W_ACSM60)||(MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_400W_ACSM80)|| (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_750W_ACSM60)\
	        ||(MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_200W_Resolver_ACSM60))
//   48V 200W 无感PI参数
//   220V 200W
	pi_spd.Kp=_IQ(1.5);
	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
	pi_spd.Umax =_IQ(0.95);
	pi_spd.Umin =_IQ(-0.95);

// ID参数初始化
	pi_id.Kp=_IQ(1.0);
	pi_id.Ki=_IQ(T/0.04);
	pi_id.Umax =_IQ(0.8);
	pi_id.Umin =_IQ(-0.8);

// IQ参数初始化
	pi_iq.Kp=_IQ(1.0);
	pi_iq.Ki=_IQ(T/0.04);
	pi_iq.Umax =_IQ(0.8);
	pi_iq.Umin =_IQ(-0.8);

    #elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_36V_100W_60ASM )
	pi_spd.Kp=_IQ(1.0);
	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
	pi_spd.Umax =_IQ(0.95);
	pi_spd.Umin =_IQ(-0.95);

// ID参数初始化
	pi_id.Kp=_IQ(1.0);
	pi_id.Ki=_IQ(T/0.04);
	pi_id.Umax =_IQ(0.8);
	pi_id.Umin =_IQ(-0.8);

// IQ参数初始化
	pi_iq.Kp=_IQ(1.0);
	pi_iq.Ki=_IQ(T/0.04);
	pi_iq.Umax =_IQ(0.8);
	pi_iq.Umin =_IQ(-0.8);

	#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_400W_60CST )
	// 400W 48V PMSM电机参数
	pi_spd.Kp=_IQ(2.5);
	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
	pi_spd.Umax =_IQ(0.95);  //0.95
	pi_spd.Umin =_IQ(-0.95);

// Initialize the PI module for Id
	pi_id.Kp=_IQ(1.0);   //1.0);
	pi_id.Ki=_IQ(T/0.04);   //T/0.04);
	pi_id.Umax =_IQ(0.5);  //0.3
	pi_id.Umin =_IQ(-0.5);

// Initialize the PI module for Iq
	pi_iq.Kp=_IQ(1.0);   //1.0);
	pi_iq.Ki=_IQ(T/0.04);   //T/0.04);
	pi_iq.Umax =_IQ(0.8);  //0.95
	pi_iq.Umin =_IQ(-0.8); //0.95
    #elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_100W_60ASM )
    pi_spd.Kp=_IQ(3.5);
    pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
    pi_spd.Umax =_IQ(0.95);  //0.95
    pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
    pi_id.Kp=_IQ(1.0);   //1.0);
    pi_id.Ki=_IQ(T/0.04);   //T/0.04);
    pi_id.Umax =_IQ(0.5);  //0.3
    pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
    pi_iq.Kp=_IQ(1.0);   //1.0);
    pi_iq.Ki=_IQ(T/0.04);   //T/0.04);
    pi_iq.Umax =_IQ(0.8);  //0.95
    pi_iq.Umin =_IQ(-0.8); //0.95
#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_200W_Resolver_ACSM60)
    // 200W 24V PMSM电机参数
        pi_spd.Kp=_IQ(1.0);
        pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
        pi_spd.Umax =_IQ(0.95);  //0.95
        pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
        pi_id.Kp=_IQ(0.6);   //1.0);
        pi_id.Ki=_IQ(0.02);   //T/0.04);
        pi_id.Umax =_IQ(0.5);  //0.3
        pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
        pi_iq.Kp=_IQ(0.6);   //1.0);
        pi_iq.Ki=_IQ(0.02);   //T/0.04);
        pi_iq.Umax =_IQ(0.8);  //0.95
        pi_iq.Umin =_IQ(-0.8); //0.95
#elif((MOTOR_VOLT_TYPE ==MOTOR_VOLT_220V_1KW_ACSM90))
    pi_spd.Kp=_IQ(3.5);
    pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
    pi_spd.Umax =_IQ(0.95);  //0.95
    pi_spd.Umin =_IQ(-0.95);

    // Initialize the PI module for Id
    pi_id.Kp=_IQ(1.0);   //1.0);
    pi_id.Ki=_IQ(T/0.04);   //T/0.04);
    pi_id.Umax =_IQ(0.5);  //0.3
    pi_id.Umin =_IQ(-0.5);

    // Initialize the PI module for Iq
    pi_iq.Kp=_IQ(1.0);   //1.0);
    pi_iq.Ki=_IQ(T/0.04);   //T/0.04);
    pi_iq.Umax =_IQ(0.8);  //0.95
    pi_iq.Umin =_IQ(-0.8); //0.95

    #else
	pi_spd.Kp=_IQ(1.5);
	pi_spd.Ki=_IQ(T*SpeedLoopPrescaler/0.2);
	pi_spd.Umax =_IQ(0.95);
	pi_spd.Umin =_IQ(-0.95);

// ID参数初始化
	pi_id.Kp=_IQ(1.0);
	pi_id.Ki=_IQ(T/0.04);
	pi_id.Umax =_IQ(0.8);
	pi_id.Umin =_IQ(-0.8);

// IQ参数初始化
	pi_iq.Kp=_IQ(1.0);
	pi_iq.Ki=_IQ(T/0.04);
	pi_iq.Umax =_IQ(0.8);
	pi_iq.Umin =_IQ(-0.8);

	#endif


#endif


//  Note that the vectorial sum of d-q PI outputs should be less than 1.0 which refers to maximum duty cycle for SVGEN.
//  Another duty cycle limiting factor is current sense through shunt resistors which depends on hardware/software implementation.
//  Depending on the application requirements 3,2 or a single shunt resistor can be used for current waveform reconstruction.
//  The higher number of shunt resistors allow the higher duty cycle operation and better dc bus utilization.   	
//  The users should adjust the PI saturation levels carefully during open loop tests (i.e pi_id.Umax, pi_iq.Umax and Umins) as in project manuals. 
//  Violation of this procedure yields distorted current waveforms and unstable closed loop operations which may damage the inverter. 

//Call HVDMC Protection function
	HVDMC_Protection(); //设置TZ触发保护;  驱动板报警输出低电平，DSP检测到TZ下降沿立即将PWM输出关闭；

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

	//注意暂不支持 %f 浮点数输出格式
	printf("\r\nDSP28335 is Ready");
	printf("\r\n欢迎使用M新动力DSP28335开发板---PMSM电机速度-电流双闭环试验");
	printf("\r\nA0任务里，DrawLine函数实现参数上传； 请打开串口图形软件，设置波特率921600，通道数6，根据实际情况设置 实时显示长度，默认1000");
	printf("\r\n上电默认正转（逆时针），S1 按键控制 正转、反转、停止三个状态");
	printf("\r\n请注意，不要让电机处于高速运行时进行程序下载或者按下RST键复位，务必减低速度或者断电P601驱动电源后再进行操作");

//---------------------TM1650初始化  IIC驱动--------------------------------
	softResetIIC_BUS(); //软件复位IIC从设备
	InitI2C_Gpio(); //io 初始化为IIC
	I2CA_Init();    //HW IIC初始化，100KHz
	TM1650_Init();  //TM1650初始化，设置亮度、开启显示命令等

	TM1650_Send(DIG4,SEG7Table[0x0F]);
	TM1650_Send(DIG3,SEG7Table[0]);
	TM1650_Send(DIG2,SEG7Table[0]);
	TM1650_Send(DIG1,SEG7Table[0]);
	MotorDir = 0;
	speedSorce =0;

	TZ_OSHT_Ctr(1);

    ABSENCL();  //IO触发编码器串口发送
    ABSENCH();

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

// Enable global Interrupts and higher priority real-time debug events:
	EINT;   // Enable Global interrupt INTM
	ERTM;	// Enable Global realtime interrupt DBGM

// IDLE loop. Just sit and loop forever:	
	for(;;)  //infinite loop
	{
		// State machine entry & exit point
		for(;;)  //while1 循环体，
		{
		    //SCIB_485Res();
			(*Alpha_State_Ptr)();	// 循环进行A0 B0 C0函数的判断，按设置的定时器时间执行
		}
	}
} //END MAIN CODE


int32 OldRawTheta = 0;   //上一次位置
Uint16 RawTheraCnt = 0;  //位置不动之后的计数，用来判断速度为0
//#################################################
//0.5MS 执行任务
//DrawLine 函数实现串口图形曲线观测
//上传格式  ： 参数数量（2个byte为一个参数，高位在前） 参数1 参数2 。。。。。 + CRC取反
//-----------------------------------------------
//检测TZ报警，设置TripFlagDMC
Uint16 readAD2s1210Flag=0;

void A0(void){
    // loop rate synchronizer for A-tasks
    if(CpuTimer0Regs.TCR.bit.TIF == 1)
    {
        CpuTimer0Regs.TCR.bit.TIF = 1;       // clear flag
#if(SENSOR_TYPE ==  SENSOR_ON)
        if(qep1.RawTheta == OldRawTheta)
        {
            RawTheraCnt++;
            if(RawTheraCnt > 128) //32  检测速度为0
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
#endif

        //主循环任务-----------串口上传参数，配合图形软件使用--------------------------------
        //进行串口高刷图形观测，需在主循环里调用  DrawLine()函数
        //  需设置2个地方：1.波特率1450000bps，  2.4通道数
        //  函数上传格式  ： 参数数量 +  参数1  + 参数2 。。。。。 + 校验 ， （2个byte为1个参数，高位在前）
         //DrawLine();//串口图形软件绘制曲线
         SCIB_485Res();
        static Uint16 send_counter = 0;      // 局部静态计数器
        if (upload_enable != 0U)
        {
            send_counter++;
            if (send_counter >= upload_divider) {
                send_counter = 0;
                SCIB_SendFeedback();           // 实际发送函数
            }
        }
        else{send_counter=0;}





#if (MOTOR_TYPE == MOTOR1)
        if(EPwm1Regs.TZFLG.bit.OST==0x1)// TripZ for PWMs is low (fault trip) (halt, overcurrent and IPM fault trip )
        {
            TripFlagDMC=1;
        }
#endif
    }
    Alpha_State_Ptr = &B0;      // Comment out to allow only A tasks
}


// A0任务检测到TZ报警，设置 TripFlagDMC 标识置位，由B0任务来点亮 D401进行提示
Uint16 speedRPM;
Uint16 posShow;
void B0(void)
{
    // loop rate synchronizer for B-tasks
    if(CpuTimer1Regs.TCR.bit.TIF == 1)
    {
        CpuTimer1Regs.TCR.bit.TIF = 1;              // clear flag

        if(MotorDir==STOP)
        {
//#ifndef INDEX_FIND
            posShow = resCode/18.2; //停机时显示角度
            TM1650_Send(DIG4,SEG7Table[posShow/1000]);
            TM1650_Send(DIG3,SEG7Table[posShow/100%10]);
            TM1650_Send(DIG2,0x80|SEG7Table[posShow/10%10]);
            TM1650_Send(DIG1,SEG7Table[posShow%10]);
//#else
//             //停机时显示角度
//            TM1650_Send(DIG4,SEG7Table[(Position>>12)&0x0f]);
//            TM1650_Send(DIG3,SEG7Table[(Position>>8)&0x0f]);
//            TM1650_Send(DIG2,SEG7Table[(Position>>4)&0x0f]);
//            TM1650_Send(DIG1,SEG7Table[Position&0x0f]);
//#endif
        }
        else
        { //运行时显示速度
            if(speed1.SpeedRpm<0)
                speedRPM = 0-speed1.SpeedRpm;
            else
                speedRPM = speed1.SpeedRpm;

            TM1650_Send(DIG4,SEG7Table[speedRPM/1000]);
            TM1650_Send(DIG3,SEG7Table[speedRPM/100%10]);
            TM1650_Send(DIG2,SEG7Table[speedRPM/10%10]);
            TM1650_Send(DIG1,SEG7Table[speedRPM%10]);
        }
        //DrawLine_TFT();
#if (MOTOR_TYPE == MOTOR1)
        if(TripFlagDMC == 1)
        GpioDataRegs.GPATOGGLE.bit.GPIO10 = 1;      //D401快速闪烁
#endif
    }
    Alpha_State_Ptr = &C0;      // Allow C state tasks
}

//--------------------------------可调电阻设定速度-----------------------------------------
//-------------------Turbine Model------
static float32 CalcTurbineTorqueNm_FromFlowRpm(float32 Q_L_per_s, float32 n_rpm)
{
    const float32 pi_f = (float32)PI;
    float32 r = TURB_R_INNER_M;
    float32 h = TURB_H_BLADE_M;
    float32 fblk = TURB_AREA_F;
    float32 rho = TURB_RHO_KG_M3;
    float32 Q_scaled = Q_L_per_s * 1e-3f;
    float32 pr = pi_f * r;
    float32 denom = pr * pr * h * fblk;
    float32 coef1, cot_diff, term1, term2, Tm;
    float32 tanA = tanf(TURB_ANGLE_A_RAD);
    float32 tanB = tanf(TURB_ANGLE_B_RAD);

    if (denom < 1e-30f)
        denom = 1e-30f;
    if (tanA > -1e-6f && tanA < 1e-6f)
        tanA = (tanA >= 0.0f) ? 1e-6f : -1e-6f;
    if (tanB > -1e-6f && tanB < 1e-6f)
        tanB = (tanB >= 0.0f) ? 1e-6f : -1e-6f;

    coef1 = TURB_SIMULINK_COEF_15 / denom;
    cot_diff = (1.0f / tanA) - (1.0f / tanB);
    term1 = Q_scaled * coef1 * cot_diff;
    term2 = Q_scaled * (pi_f / 30.0f) * rho * r * r;
    Tm = (term1 - n_rpm) * term2;
    Tm *= TURB_TORQUE_SIGN;
    if (Tm > TURB_TORQUE_NM_ABS_MAX)
        Tm = TURB_TORQUE_NM_ABS_MAX;
    else if (Tm < 0.0f)
        Tm = 0.0f;
    return Tm;
}

//S1短按， 设定方向
//由驱动板的可调电阻，进行电机速度的设定
void C0(void)
{
    // loop rate synchronizer for C-tasks
    if(CpuTimer2Regs.TCR.bit.TIF == 1)
    {
        CpuTimer2Regs.TCR.bit.TIF = 1;              // clear flag

#if (MOTOR_TYPE == MOTOR1)
        GpioDataRegs.GPATOGGLE.bit.GPIO8 = 1;       //D400闪烁
#endif

/*按键  数码管内容  含义
 * S1   B100        设定速度1，600RPM
 * S2   B200        设定速度2，1000RPM
 * S2   B300        设定速度3，1500RPM
 * S4   A100        驱动板可调电阻设定速度，
 * S5   A200        驱动板可调电阻设定速度，另一个方向运行（仅有感支持2个方向运行）
 * S6   F000        停机
 * */

        scanKey();          //按键控制电机运行，设定速度 和方向
        //数码管显示正确的旋变位置信息
//      TM1650_Send(DIG4,SEG7Table[resCode/1000]);
//      TM1650_Send(DIG3,SEG7Table[resCode/100%10]);
//      TM1650_Send(DIG2,SEG7Table[(resCode/10)%10]);
//      TM1650_Send(DIG1,SEG7Table[resCode%10]);

        switch(speedSorce)
        {
            case 0:
                //从RPM转换为标定量
                SpeedRefTemp = _IQdiv(ADC_speed,speed1.BaseRpm); //由 v.SpeedRpm = _IQmpy(v.BaseRpm,v.Speed); 公式推出
                Set_speed = ADC_speed;  //赋值Set_speed 可进行串口图形软件监测
                break;

            case 1:
                //从RPM转换为标定量
                SpeedRefTemp = _IQdiv(KEY_speed,speed1.BaseRpm); //由 v.SpeedRpm = _IQmpy(v.BaseRpm,v.Speed); 公式推出
                Set_speed = KEY_speed;//赋值Set_speed 可进行串口图形软件监测
                break;
            case 2:
                if(controlMode == 0x00)
                {

                       SpeedRefTemp = _IQdiv(SpeedCmd, speed1.BaseRpm);
                       Set_speed = SpeedCmd;
                }

                else if(controlMode == 0x01)
                {
                    float32 Q_Ls;
                    float32 rpm_f;
                    float32 t_nm;
                    int32   t_x100;

                    SpeedRefTemp = _IQ(0.0);
                    Set_speed = 0;
                    if (FlowCmd <= 0)
                    {
                        FlowCmdFiltered *=0.75f;
                        if (FlowCmdFiltered < 0.01f)
                        {
                            FlowCmdFiltered = 0.0f;
                            TorqueCmd = 0;
                            Set_torque = 0;
                        }
                        else
                        {
                            Q_Ls  = FlowCmdFiltered;
                            rpm_f = (float32)speed1.SpeedRpm;
                            t_nm = CalcTurbineTorqueNm_FromFlowRpm(Q_Ls,rpm_f);
                             /* 停泵过程中不让驱动电机主动输出反向转矩 */
                            if (t_nm < 0.0f) { t_nm = 0.0f;}
                            if (t_nm > TURB_TORQUE_NM_ABS_MAX)
                            {
                                t_nm = TURB_TORQUE_NM_ABS_MAX;
                            }
                            t_x100 = (int32)(t_nm * 100.0f);

                                TorqueCmd  = (int16)t_x100;
                                Set_torque = TorqueCmd;
                        }

                    }
                    else
                    {
                        FlowCmdFiltered += (((float32)FlowCmd / FLOW_CMD_LS_PER_L_S) - FlowCmdFiltered) * FLOW_CMD_RAMP_STEP_LPS_PER_ISR;
                        if (FlowCmdFiltered < 0.0f)
                        {
                            FlowCmdFiltered = 0.0f;
                        }
                        Q_Ls  = FlowCmdFiltered;
                        rpm_f = (float32)speed1.SpeedRpm;
                        t_nm  = CalcTurbineTorqueNm_FromFlowRpm(Q_Ls, rpm_f);
                        if (t_nm < 0.0f) { t_nm = 0.0f;}
                        if (t_nm > TURB_TORQUE_NM_ABS_MAX){t_nm = TURB_TORQUE_NM_ABS_MAX;}
                        t_x100 = (int32)(t_nm * 100.0f);

                            TorqueCmd  = (int16)t_x100;
                            Set_torque = TorqueCmd;

                    }
                }

                break;
            default:
                break;

        }

        volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
        //当单独控制MOTOR1时，可进行母线电压的检测
        //当检测驱动板右上角的P601供电小于一定电压时，进入等待中断服务函数，同时改变C0函数的执行时间进而改变D400的闪烁速度
        if(volt1.DcBusVolt < POWER_DROW_LEV)
        {
            SpeedRef = _IQ(0.0);
            Set_speed = 0;//赋值Set_speed 可进行串口图形软件监测
            //设置电机停机状态
            MotorDir = 0;
            // F000 ---停机
            TM1650_Send(DIG4,SEG7Table[0x0F]);
            TM1650_Send(DIG3,SEG7Table[0]);
            TM1650_Send(DIG2,SEG7Table[0]);
            TM1650_Send(DIG1,SEG7Table[0]);
        }
        else
        {
#if (SENSOR_TYPE ==  SENSOR_ON)
            if(lsw)
            {
                if(MotorDir==STOP)
                {
                    SpeedRef = _IQ(0.0);
                    Set_speed = 0;//赋值Set_speed 可进行串口图形软件监测
                    if(abs(speed1.SpeedRpm) < 50 )
                    {
                        //oCLEARIPM();  //禁能驱动板
                        pi_spd.ui=0; pi_spd.i1=0;
                        pi_iq.ui=0; pi_iq.i1=0;
                        pi_id.ui=0; pi_id.i1=0;
                    }
                }
                else if(MotorDir==CW)
                {
                    //oENIPM();       //使能驱动板
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                           SpeedRef = _IQmpy(SpeedRefTemp,_IQ(-1));
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));// SMO无感控制，仅朝一个方向运行,并且限制速度
                    #endif
                }
                else
                {
                    //oENIPM();       //使能驱动板
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                        SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));// SMO无感控制，仅朝一个方向运行并且限制速度
                    #endif
                }
            }
#else
            if(MotorDir==STOP)
                {
                    SpeedRef = _IQ(0.0);
                    Set_speed = 0;//赋值Set_speed 可进行串口图形软件监测
                }
                else
                {
                    SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));// SMO无感控制，仅朝一个方向运行,并且限制速度
                }
#endif
        }
    }
    Alpha_State_Ptr = &A0;  // Back to State A0
}

// (BUILDLEVEL==LEVEL5)
// MainISR 
//	  lsw=0: 抱轴，电气零点，lock the rotor of the motor,
//    lsw=1: 电流闭环
//	  lsw=2: 速度电流闭环  close the speed loop (sensored FOC).
Uint16 TestCalibratedAngle=0;
#define _usSamples 3000

interrupt void MainISR(void)
{
// Verifying the ISR
    IsrTicker++;

    //IO触发编码器串口发送

     AD_CNAB_L(); //旋变触发

    if(lsw==0)
    {
    	rc1.TargetValue = 0;
    	IsrTicker =0;
   	}
    else if (lsw==1)     //lsw为1时，q轴进行给定
    {
        #if (SENSOR_TYPE ==  SENSOR_ON)
        #else
            rc1.TargetValue = IqRef[MOTOR_ID];
        #endif
    }
    else//lsw==2
    {
    	rc1.TargetValue = SpeedRef;
    }
	RC_MACRO(rc1)       //速度设定的斜坡函数，缓启停
//  rc1.SetpointValue = SpeedRef;//跳过斜坡函数的设定值（用户根据需要，使能该句或者屏蔽），直接赋值，响应快

	  AD_CNAB_H(); //旋变触发拉高恢复
// ------------------------------------------------------------------------------
//  Connect inputs of the RAMP GEN module and call the ramp generator macro
//  虚拟角度  rg模块（lsw 状态 为 1时使用）
// ------------------------------------------------------------------------------
    rg1.Freq = rc1.SetpointValue;
	RG_MACRO(rg1)  

    if(lsw==0)//
    {
    	lsw_cnt++;
		if(lsw_cnt > lsw_def[0])//切换lsw状态进入闭环FOC运算
    	{
			lsw_cnt =0;
    		lsw = 2;//状态切换至闭环运行
            MotorDir=STOP;
            rg1.StepAngleMax = _IQ(BASE_FREQ*T);


            temppos = Position;
            if(temppos > CALIBRATEANGLE)
                resCode = temppos - CALIBRATEANGLE;
            else
            {
                resCode = 65535 + temppos - CALIBRATEANGLE;
            }
            startRES = resCode;
    	}
    }
//------------------------------------485通信获取数据----------------------------------
	//enSCIBRevOnce();//SCIB  查询方式  绝对值编码器才用，请忽略该句

    //10K励磁频率
   Fault=AD2S1210_READ(0xff);//Fault
   Position=READ_Position(); //读取AD2S1210位置
   Velocitys = READ_Velocity();//读取AD2S1210速度

//------------------------------------官方库文件计算速度----------------------------------
	if(lsw!=0)
	{
//		QEP_MACRO(1,qep1); //编码器的角度获取
//		speed1.ElecTheta =qep1.ElecTheta;
//	    speed1.DirectionQep =EQep1Regs.QEPSTS.bit.QDF;
//		SPEED_FR_MACRO(speed1);//根据编码器角度计算速度

		temppos = Position;
        if(temppos > CALIBRATEANGLE)
            resCode = temppos - CALIBRATEANGLE;
        else
        {
            resCode = 65535 + temppos - CALIBRATEANGLE;
        }

		//endat1.RawTheta = (1.0-((float) resCode)/65535.0);
		endat1.RawTheta = ((float) resCode)/65535.0; //16bit---》65535
		endat1.InitTheta = 0;

	    endat1.MechTheta   = endat1.RawTheta - endat1.InitTheta;      /* MechTheta in step counts */
	    if(endat1.MechTheta < 0)endat1.MechTheta = endat1.MechTheta + 1.0;
	    else if (endat1.MechTheta > 1.0)  endat1.MechTheta = endat1.MechTheta - 1.0;

	//    posEncMechTheta[ENDAT_POS_ENCODER] = 1.0 - endat1.MechTheta;

	    endat1.ElecTheta  = _IQfrac(endat1.PolePairs * endat1.MechTheta); // 取小数部分，Compute the electrical angle in Q24
	    endat1.ElecTheta  = 1.0 - endat1.ElecTheta;


		//JZY获取旋变位置
		qep1.ElecTheta = endat1.ElecTheta;//改//旋变获取的实时角度赋值，为后面参与速度闭环使用
		//speed1.ElecTheta = qep1.ElecTheta; //改
		//SPEED_FR_MACRO(speed1);/根据编码器角度计算速度

#if (MOTOR_VOLT_TYPE == MOTOR_VOLT_CAR_Resolver_ACSM60)
        //speed1.SpeedRpm = Velocitys*2.25/3.0;//3极对 *0.375*6;//JZY 旋变获取速度  p20计算与旋变芯片的晶振有关   10.24/8.192*0.3*6
        speed1.SpeedRpm = Velocitys*2.25/4.0;//4极对   ;//JZY 旋变获取速度  p20计算与旋变芯片的晶振有关   10.24/8.192*0.3*6
#else
        speed1.SpeedRpmH = Velocitys*2.25;//*0.375*6;//JZY 旋变获取速度  p20计算与旋变芯片的晶振有关   10.24/8.192*0.3*6
        speed1.SpeedRpm  =_IQ(Gw_Filter_A)* speed1.SpeedRpm + speed1.SpeedRpmH*_IQ(GW_Filter_B) ;
        //SPEED_FR_MACRO(speed1); //改
        //speed1.SpeedRpm = Velocitys*2.25;
#endif

		speed1.Speed = _IQdiv(speed1.SpeedRpm,speed1.BaseRpm); //  IQ转换
	}

// ------------------------------------------------------------------------------
//  Measure phase currents, subtract the offset and normalize from (-0.5,+0.5) to (-1,+1)
// ------------------------------------------------------------------------------
//	Connect inputs of the CLARKE module and call the clarke transformation macro
	// ((ADCmeas(q12)/2^12)-offset)*2*(3.0/3.3)
#if (USER_DRIVER == USER_IPM_INFINEon)  //选择一款驱动板
    clarke1.As=((AdcMirror.ADCRESULT1)*0.00024414-offsetA)*2*0.909; // Phase A curr
    clarke1.Bs=((AdcMirror.ADCRESULT2)*0.00024414-offsetB)*2*0.909; // Phase B curr
    clarke1.Cs=((AdcMirror.ADCRESULT3)*0.00024414-offsetC)*2*0.909;


#elif (USER_DRIVER == USER_IPM_MISTU)
    clarke1.As=(offsetA -(AdcMirror.ADCRESULT1)*0.00024414 )*2*0.909; // Phase A curr
    clarke1.Bs=(offsetB -(AdcMirror.ADCRESULT2)*0.00024414 )*2*0.909; // Phase B curr
#endif

//12 13  23  21 32 31
	//【FOC步骤1】 进行clarke变换-------------------------------------------------------------------------------
	CLARKE_MACRO(clarke1)

// ------------------------------------------------------------------------------
//  Connect inputs of the PARK module and call the park trans. macro
// ------------------------------------------------------------------------------

//【FOC步骤2】 进行park变换------------------------------------------------------------------
	park1.Alpha = clarke1.Alpha;
	park1.Beta = clarke1.Beta;

#if (SENSOR_TYPE ==  SENSOR_OFF)
	if(lsw==0) park1.Angle = 0.0;
    else if(lsw==1) park1.Angle = rg1.Out;
    else park1.Angle = smo1.Theta;         //采用无感 smo估算器计算的角度

#else
//----------------------------有感 无感选择之一（共计2处）-------------------------------------
	park1.Angle = qep1.ElecTheta;//编码器获取的实时角度
#endif

	park1.Sine = _IQsinPU(park1.Angle);
	park1.Cosine = _IQcosPU(park1.Angle);

	PARK_MACRO(park1)
// ------------------------------------------------------------------------------
//    Connect inputs of the PI module and call the PI speed controller macro
// ------------------------------------------------------------------------------
   if (SpeedLoopCount==SpeedLoopPrescaler)//闭环周期，每10次中断做一次速度闭环，即为1ms做一次
     {
		  if(controlMode == 0x00) pi_spd.Ref = rc1.SetpointValue;
		  else                    pi_spd.Ref = _IQ(0.0);
		  //----------------------------有感 无感选择之二（共计2处）-------------------------------------
		  #if (SENSOR_TYPE ==  SENSOR_ON)
			  pi_spd.Fbk = (controlMode == 0x00) ? speed1.Speed : _IQ(0.0);
		  #elif(SENSOR_TYPE ==  SENSOR_OFF)
			  pi_spd.Fbk = (controlMode == 0x00) ? speed3.EstimatedSpeed : _IQ(0.0);
		  #endif

		  PI_MACRO(pi_spd);                       //速度闭环计算
		  //pi_spd.OutF  = Gw_Filter_A* pi_spd.OutF + pi_spd.Out* Gw_Filter_B

		  SpeedLoopCount=1;
     }
	else SpeedLoopCount++;

#if (SENSOR_TYPE ==  SENSOR_ON)
	if(lsw==0 || lsw==1 || controlMode != 0x00)	{pi_spd.ui=0; pi_spd.i1=0;}
#elif(SENSOR_TYPE ==  SENSOR_OFF)
	if(lsw==0 || controlMode != 0x00)	{pi_spd.ui=0; pi_spd.i1=0;}
#endif

//【FOC步骤3】 进行Q轴 D轴的 PI闭环运算-----------------------------------------------------------------------
// ------------------------------------------------------------------------------
//    Connect inputs of the PI module and call the PI IQ controller macro
// ------------------------------------------------------------------------------
	if(lsw==0) pi_iq.Ref = 0;
    else if(lsw==1) pi_iq.Ref = IqRef[MOTOR_ID];

//    else pi_iq.Ref =   _IQmpy(SpeedRef,_IQ(-0.2));    //仅电流环,0.5以内限幅
    else
    {
        if(controlMode == 0x00)
        {
            pi_iq.Ref = pi_spd.Out;
            TorqueIqRefCmd = _IQ(0.0);
            TorqueIqRef    = _IQ(0.0);
        }
        else
        {
            float32 tq_nm = ((float32)TorqueCmd) * TORQUE_CMD_UNIT_NM;
            float32 iq_a = tq_nm / TORQUE_KT_NM_PER_A;
#if (TORQUE_KT_IS_RMS_CURRENT)
            iq_a = iq_a * 1.41421356f;
#endif
            float32 iq_pu = iq_a / (float32)BASE_CURRENT;
            if(iq_pu >  TORQUE_IQ_PU_MAX) iq_pu =  TORQUE_IQ_PU_MAX;
            if(iq_pu < -TORQUE_IQ_PU_MAX) iq_pu = -TORQUE_IQ_PU_MAX;
            TorqueIqRefCmd = _IQ(iq_pu);
            {
                _iq delta = TorqueIqRefCmd - TorqueIqRef;
                _iq step  = _IQ(TORQUE_IQ_SLEW_PU_PER_ISR);
                if(delta > step)       delta = step;
                else if(delta < -step) delta = -step;
                TorqueIqRef += delta;
            }
            pi_iq.Ref = TorqueIqRef;
        }
    }

	pi_iq.Fbk = park1.Qs;
	PI_MACRO(pi_iq)

// ------------------------------------------------------------------------------
//    Connect inputs of the PI module and call the PI ID controller macro
// ------------------------------------------------------------------------------
//	if(lsw==0) pi_id.Ref = VdFindIndex[MOTOR_ID];//设定一个适合的D轴值，使得启动时抱轴，电气归零
//    else pi_id.Ref = _IQ(0.0);//运行过冲中保持0
//	if(lsw==2)
//	{
        pi_id.Ref = _IQ(0.0);//运行过冲中保持0
        pi_id.Fbk = park1.Ds;
        PI_MACRO(pi_id)
//	}


	//------------------------手动查找电气零点与机械零点的偏差------------------------------------
	//如果是4极对的2500线编码器的电机， 该偏差的值将以2500为单位叠加； 测试步骤如下4步：
	//1. 给定D轴位置lsw=0 的时间，电机会旋转到电气零点
	//2. 几秒钟之后，用手旋转电机轴，当有Z信号触发时，进入以下的 	if ((lsw!=0)&&(EQep1Regs.QFLG.bit.IEL==1))
	//3. 通过读取 qep1.CalibratedAngle= EQep1Regs.QPOSILAT; 即为获得 电气零点与机械零点的偏差； 或者通过串口助手观测打印的值
	//4. 取消INDEX_FIND宏定义，然后在状态lsw = 0 处赋值 刚才查找到的qep1.CalibratedAngle=170; 这里170为INDEX_FIND的前3步获得

	#ifdef INDEX_FIND  //第一次使用编码器，需要进行 电气零点与机械零点的偏移值 查找
	    	if(lsw==0)ipark1.Ds = VdFindIndex[MOTOR_ID];//给定D轴位置lsw=0 的时间，电机会旋转到电气零点   #（0.4）24V LS#
	    	else ipark1.Ds =  _IQ(0.0);    //再将D轴将D轴设置为0，此时编码器赋初值为0

	    	if(lsw==0)ipark1.Qs = _IQ(0.0);//Q轴一直保持为0
	    	else ipark1.Qs =  _IQ(0.0);

	//    	【进行零位查找】,在编码器赋初值为0的情况下，通过旋转电机，编码器的值随之改变，当Z信号触发时，此时记录编码器的值，即为偏移值
			if ((lsw!=0)&&(EQep1Regs.QFLG.bit.IEL==1))			   // 当Z信号触发时
			   {
				qep1.CalibratedAngle= EQep1Regs.QPOSILAT;          //获取电气角度与机械角度角度的偏差，此时进行其他预定义的测试
//				printf("\r\nCalibratedAngle -->%d",(int)qep1.CalibratedAngle);
				while(1);
			   }
	#else


		#ifdef OPEN_LOOP_TEST      //开环运行的设定

			VqTesting = rc1.SetpointValue;
			VdTesting =_IQ(0.0);// _IQmpy(rc1.SetpointValue,_IQ(0.05));

		    ipark1.Ds = VdTesting;
		    ipark1.Qs = VqTesting;
		#else
		    //if(MotorDir)
		    {
		        oENIPM();
                ipark1.Ds = pi_id.Out;// 闭环运行，D Q轴的值来自PI运算
                ipark1.Qs = pi_iq.Out;
		    }
		   // else
		    {
		       // oCLEARIPM();
		    }
		#endif
    #endif

//【FOC步骤4】 进行park反运算----------------------------------------------------------------------
// ------------------------------------------------------------------------------
//  Connect inputs of the INV_PARK module and call the inverse park trans. macro
// ------------------------------------------------------------------------------
//#ifdef OPEN_LOOP_TEST
//	ipark1.Sine=_IQsinPU(rg1.Out);    //采用虚拟角度
//	ipark1.Cosine=_IQcosPU(rg1.Out);
//#else
	ipark1.Sine=park1.Sine;                //采用实际读取的电机编码器位置
	ipark1.Cosine=park1.Cosine;
//#endif
	IPARK_MACRO(ipark1)


#if (SENSOR_TYPE ==  SENSOR_OFF)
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
#endif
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
	pwm1.MfuncC1 = svgen1.Ta;//Ta c c b b a
	pwm1.MfuncC2 = svgen1.Tb;//Tb a b a c c
	pwm1.MfuncC3 = svgen1.Tc;//Tc b a c a b
	//                                   OK
	PWM_MACRO(1,2,3,pwm1)



#if(SENSOR_TYPE ==  SENSOR_OFF)
	if(SpeedRef == _IQ(0.0))//当设定速度为零时
	{
		if(speed3.EstimatedSpeed <=_IQ(0.05) || (volt1.DcBusVolt < POWER_DROW_LEV)) //判断速度小于该值，进行停机操作
		{
			CpuTimer2Regs.PRD.all =  15000000;    // C tasks，  mSec100 对应参数 15000000
			closeBridge();   //关闭6个MOS，使得电机惯性自由停机
			//openLowBridge(); //打开3个下管，关闭3个上管，减速停机
			EALLOW;
			PieVectTable.EPWM1_INT = &FOCIdleISR;  //等待无感再次启动
			EDIS;
		}
	}
#elif(SENSOR_TYPE ==  SENSOR_ON)
//当单独控制MOTOR1时，可进行母线电压的检测
//当检测驱动板右上角的P601供电小于一定电压时，进入等待中断服务函数，同时改变C0函数的执行时间进而改变D400的闪烁速度
	if(volt1.DcBusVolt < POWER_DROW_LEV)//0.1
	{
		if(fabs(speed1.SpeedRpm) < 5)
		{
			CpuTimer2Regs.PRD.all =  15000000;    // C tasks，  mSec100 对应参数 15000000
			closeBridge();   //关闭6个MOS，使得电机惯性自由停机
			//openLowBridge(); //打开3个下管，关闭3个上管；制动停机（可能造成急停 咚 的一声冲击）
			EALLOW;
			PieVectTable.EPWM1_INT = &FOCIdleISR;  //等待再次启动
			EDIS;
		}
	}
#endif

//	//4. 实时赋值
//	DlogCh1 = (int16)speed1.SpeedRpm;
//	DlogCh2 = (int16)_IQtoIQ15(clarke1.As);
//	DlogCh3 = (int16)_IQtoIQ15(clarke1.Bs);
//	DlogCh4 = (int16)_IQtoIQ15(svgen1.Ualpha);
//
////// ------------------------------------------------------------------------------
////    Call the DATALOG update function.
//// ------------------------------------------------------------------------------
//	dlog.update(&dlog);

//    ABSENCL();  //IO触发编码器串口发送
//    ABSENCH();

	EPwm1Regs.ETCLR.bit.INT = 1;
    // Acknowledge interrupt to recieve more interrupts from PIE group 3
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP3;

}// MainISR Ends Here


/**********************************************************/
/********************Offset Compensation*******************/  
/**********************************************************/

interrupt void OffsetISR(void)
{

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
#if(SENSOR_TYPE ==  SENSOR_OFF)

//	clarke1.As=((AdcMirror.ADCRESULT1)*0.00024414-offsetA)*2*0.909; // Phase A curr.
//	clarke1.Bs=((AdcMirror.ADCRESULT2)*0.00024414-offsetB)*2*0.909; // Phase B curr.
//	CLARKE_MACRO(clarke1)
//    volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
//    volt1.MfuncV1 = svgen1.Ta;
//    volt1.MfuncV2 = svgen1.Tb;
//    volt1.MfuncV3 = svgen1.Tc;
//    PHASEVOLT_MACRO(volt1)
//	smo1.Kslf = _IQ(0.1057073975);
//	smo1.Ialpha = clarke1.Alpha;
//	smo1.Ibeta  = clarke1.Beta;
//	smo1.Valpha = volt1.Valpha;
//	smo1.Vbeta  = volt1.Vbeta;
//	SMO_MACRO(smo1)
//	speed3.EstimatedTheta = smo1.Theta;
//	SE_MACRO(speed3)

		if(SpeedRef != _IQ(0.0))
		{
		// Initialize the SMOPOS constant module
			smo1_const.Rs = RS;
			smo1_const.Ls = LS;
			smo1_const.Ib = BASE_CURRENT;
			smo1_const.Vb = BASE_VOLTAGE;
			smo1_const.Ts = T;
			SMO_CONST_MACRO(smo1_const)

		// Initialize the SMOPOS module
			smo1.Fsmopos = _IQ(smo1_const.Fsmopos);
			smo1.Gsmopos = _IQ(smo1_const.Gsmopos);
			smo1.Kslide  = _IQ(0.05308703613);
			smo1.Kslf = _IQ(0.1057073975);

//			volt1.OutOfPhase = 1;
//
//			smo1.Theta = 0.0;
//
//			smo1.Ialpha = 0;
//			smo1.Ibeta  = 0;
//			smo1.Valpha = 0;
//			smo1.Vbeta  = 0;
//
//			smo1.E0 = _IQ(0.5);
//			SMO_MACRO(smo1)
//
//			rc1.TargetValue = 0.0;
//			RC_MACRO(rc1)
//
//			 speed3.EstimatedSpeed =0.0;
//			 speed3.Temp=0.0;
//			 speed3.OldEstimatedTheta=0.0;
//			 speed3.EstimatedSpeedRpm=0.0;
//			 speed3.OldEstimatedTheta=0.0;
//			 SE_MACRO(speed3)

			//清除PI累积
	    	pi_spd.ui=_IQ(0.0);
	    	pi_spd.i1=_IQ(0.0);
	    	pi_id.ui=_IQ(0.0);
	    	pi_id.i1=_IQ(0.0);
	    	pi_iq.ui=_IQ(0.0);
	    	pi_iq.i1=_IQ(0.0);

			lsw=0;
			lsw_cnt =0;

			volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
		    // 等待母线供电，AIN7,采样的值判断
		    // 对于48V  IR2136驱动板  16.9K / (16.9K + 300K) x 母线电压22V = 1.1732， 换成IQ格式，1.1732/3.3 =  0.355系数
		    // 对于高压IPM驱动板    9.09K /（820K+300K+9.09K）x 母线电压（100V） = 0.8V，换成IQ格式，1.21/3.3 = 0.367系数
			if(volt1.DcBusVolt > POWER_UP_LEV)//0.355
	    	{
			//进入FOC运算中断服务函数
				CpuTimer2Regs.PRD.all =  60000000;    // C tasks，  mSec100 对应参数 15000000
				setPWMFree();                         //失效强制输出寄存器, 设置CSFx = 0
				EALLOW;
				PieVectTable.EPWM1_INT = &MainISR;
				EDIS;
		    }
		}
#elif(SENSOR_TYPE ==  SENSOR_ON)
		QEP_MACRO(1,qep1); //编码器的角度获取
		speed1.ElecTheta =qep1.ElecTheta;
		SPEED_FR_MACRO(speed1);//根据编码器角度计算速度

		lswWaitStart =0;		//lsw=0;   lsw_cnt =0;
		Zpos=0;

		rc1.TargetValue = 0.0;
		RC_MACRO(rc1)

		volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
	    // 等待母线供电，AIN7,采样的值判断
	    // 对于48V  IR2136驱动板  16.9K / (16.9K + 300K) x 母线电压22V = 1.1732， 换成IQ格式，1.1732/3.3 =  0.355系数
	    // 对于高压IPM驱动板    9.09K /（820K+300K+9.09K）x 母线电压（100V） = 0.8V，换成IQ格式，1.21/3.3 = 0.367系数
		if(volt1.DcBusVolt > POWER_UP_LEV)//0.355
    	{
	    	//当驱动板右上角的P601正确供电后，改变C0函数的执行时间进而改变D400的闪烁速度
	    	CpuTimer2Regs.PRD.all =  60000000;    // C tasks，  mSec100 对应参数 15000000
	    	lsw=0;   lsw_cnt =0;

	    	//清除PI累积
	    	pi_spd.ui=_IQ(0.0);
	    	pi_spd.i1=_IQ(0.0);
	    	pi_id.ui=_IQ(0.0);
	    	pi_id.i1=_IQ(0.0);
	    	pi_iq.ui=_IQ(0.0);
	    	pi_iq.i1=_IQ(0.0);

	    	#if (MOTOR_TYPE ==  MOTOR1)
	    		setPWMFree();  //失效强制输出寄存器，恢复控制, 设置CSFx = 0
			    EALLOW;
				PieVectTable.EPWM1_INT = &MainISR; //切换到FOC主运算中断函数
			    EDIS;
			#endif
    	}
#endif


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

//###########################################################################
//TZ功能控制
//使能或者关闭
//---------------------------------------------------------------------------
void TZ_OSHT_Ctr(Uint16 enFlag)
{
    char i;
    volatile struct EPWM_REGS *PWMDef[] = {&EPwm1Regs,&EPwm2Regs,&EPwm3Regs};

    if(enFlag)
    {
        EALLOW;
        for(i=0;i<3;i++)
        {
            PWMDef[i]->TZCLR.bit.OST = 1;
            PWMDef[i]->TZCLR.bit.INT = 1;
            PWMDef[i]->TZSEL.bit.OSHT1 = 1;        //OSHT使能
        }
        EDIS;
    }
    else
    {
        EALLOW;
        for(i=0;i<3;i++)
        {
            PWMDef[i]->TZCLR.bit.OST = 1;
            PWMDef[i]->TZCLR.bit.INT = 1;
            PWMDef[i]->TZSEL.bit.OSHT1 = 0;        //OSHT禁能
        }
        EDIS;
    }
}



//#################################################
//IPM  使能输出引脚初始化
//-----------------------------------------------
void IPM_EN(void)
{
	EALLOW;
	oENIPMMUX = 0;
	oENIPMDIR = 1;

	rDRVEN1MUX = 0;
	rDRVEN1DIR = 0;
	rDRVEN1PUD = 1;

    ABSENCMUX = 0;
    ABSENCDIR = 1;

	EDIS;
	oCLEARIPM();//先关闭IPM输出,PWM初始化完毕之后再开启
}


//#################################################
//继电器控制负载切换的IO输出引脚初始化
//仅对托实验平台支持
//-----------------------------------------------
void RYInit(void)
{
    EALLOW;
    RY1MUX = 0;
    RY1DIR = 1;
    RY2MUX = 0;
    RY2DIR = 1;
    RY3MUX = 0;
    RY3DIR = 1;
    RY1_OFF();
    RY2_OFF();
    RY3_OFF();
    EDIS;
}


//#################################################
//初始化独立按键 S1
//连接到GPIO34
//-----------------------------------------------
void InitKEY()
{
	EALLOW;
	S1MUX = 0;//GPIO功能
	S1DIR = 0;//输入
	S1PUD = 1;//由于开发板外置了上拉电阻，禁用DSP内部上拉
	EDIS;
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

       //temp =  1000+1000*_IQtoF(clarke1.As);    //AdcMirror.ADCRESULT1 U相电流原始值
       temp =1000+1000* _IQtoF(pi_iq.Ref);//1000+1000*_IQtoF(endat1.ElecTheta);
       CmdT[1] = (temp)>>8;
       CmdT[2] = (temp)&0XFF;
       HexPrintf(temp);

//       if(speed1.SpeedRpmH < 0)//显示正数
//           temp =  -speed1.SpeedRpmH;// 反馈速度RPM   //IQ格式  RPM1000+1000*_IQtoF(speed1.Speed);
//       else
//           temp =  speed1.SpeedRpmH;// 反馈速度RPM
       temp = 1000+1000* _IQtoF(pi_iq.Fbk);// 反馈速度RPM
      CmdT[3] = (temp)>>8;      //通道4
      CmdT[4] = (temp)&0XFF;
      HexPrintf(temp);
//
       temp = Set_speed;//1000+1000*_IQtoF(endat1.ElecTheta); //电气角度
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

// 假设这些变量已在其他地方定义（来自您的控制算法）
// 通过SCIB发送反馈数据（与SCI A格式一致）
// 发送反馈数据（通过SCIB），新协议：16字节帧
Uint16 frameSeq = 0;   // 帧序号，全局变量
void SCIB_SendFeedback(void)
{
    enum { FBK_N = 17 };
    Uint8 frame[4 + FBK_N*2 + 2];
    int16 s16;
    Uint16 u16;
    Uint8 i;
    float32 flow_cmd_x1000;
    float32 flow_filtered_x1000;

    flow_cmd_x1000=(float32)FlowCmd;
    flow_filtered_x1000 =FlowCmdFiltered * 1000.0f;

    frame[0] = 0x55;
    frame[1] = FBK_N;
    frame[2] = (frameSeq >> 8) & 0xFF;
    frame[3] = frameSeq & 0xFF;
    frameSeq++;
    /*电机方向*/
    s16 = (int16)MotorDir;
    frame[4] = (Uint8)((s16 >> 8) & 0xFF); frame[5] = (Uint8)(s16 & 0xFF);
    /*运行模式*/
    s16 = (int16)controlMode;
    frame[6] = (Uint8)((s16 >> 8) & 0xFF); frame[7] = (Uint8)(s16 & 0xFF);

    s16 = (controlMode == 0x00) ? (int16)Set_speed : (int16)0;
    frame[8] = (Uint8)((s16 >> 8) & 0xFF); frame[9] = (Uint8)(s16 & 0xFF);
    //反馈转速
    s16 = (int16)speed1.SpeedRpm;
    frame[10] = (Uint8)((s16 >> 8) & 0xFF); frame[11] = (Uint8)(s16 & 0xFF);
    //给定转矩
    s16 = (int16)TorqueCmd;
    frame[12] = (Uint8)((s16 >> 8) & 0xFF); frame[13] = (Uint8)(s16 & 0xFF);
    //反馈转矩
    {
        float32 iq_a_peak = _IQtoF(pi_iq.Fbk) * (float32)BASE_CURRENT;
        float32 tq_nm = iq_a_peak * TORQUE_KT_NM_PER_A;
        float32 tq_x100 = tq_nm * 100.0f;
        if(tq_x100 >  32767.0f) tq_x100 =  32767.0f;
        if(tq_x100 < -32768.0f) tq_x100 = -32768.0f;
        s16 = (int16)tq_x100;
    }
    frame[14] = (Uint8)((s16 >> 8) & 0xFF); frame[15] = (Uint8)(s16 & 0xFF);
    //
//    {
//        float32 v = _IQtoF(pi_iq.Ref) * (float32)BASE_CURRENT * 100.0f;
//        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
//        s16 = (int16)v;
//    }
//    frame[16] = (Uint8)((s16 >> 8) & 0xFF); frame[17] = (Uint8)(s16 & 0xFF);
    {
            if (flow_cmd_x1000 > 32767.0f)
            {
                flow_cmd_x1000 = 32767.0f;
            }
            else if (flow_cmd_x1000 < 0.0f)
            {
                flow_cmd_x1000 = 0.0f;
            }

            s16 =(int16)(flow_cmd_x1000+ 0.5f);
        }
        frame[16] =(Uint8)(((Uint16)s16 >> 8) & 0xFF);frame[17] =(Uint8)((Uint16)s16 & 0xFF);

//    {
//        float32 v = _IQtoF(pi_iq.Fbk) * (float32)BASE_CURRENT * 100.0f;
//        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
//        s16 = (int16)v;
//    }
//    frame[18] = (Uint8)((s16 >> 8) & 0xFF); frame[19] = (Uint8)(s16 & 0xFF);
        {
            if (flow_filtered_x1000 > 32767.0f)
            {
                flow_filtered_x1000 = 32767.0f;
            }
            else if (flow_filtered_x1000 < 0.0f)
            {
                flow_filtered_x1000 = 0.0f;
            }

            s16 =(int16)(flow_filtered_x1000 + 0.5f);
        }

            frame[18] =(Uint8)(((Uint16)s16 >> 8) & 0xFF);
            frame[19] =(Uint8)((Uint16)s16 & 0xFF);
//    {
//        float32 v = _IQtoF(pi_id.Ref) * (float32)BASE_CURRENT * 100.0f;
//        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
//        s16 = (int16)v;
//    }
//    frame[20] = (Uint8)((s16 >> 8) & 0xFF); frame[21] = (Uint8)(s16 & 0xFF);
//    {
//        float32 v = _IQtoF(pi_id.Fbk) * (float32)BASE_CURRENT * 100.0f;
//        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
//        s16 = (int16)v;
//    }
//    frame[22] = (Uint8)((s16 >> 8) & 0xFF); frame[23] = (Uint8)(s16 & 0xFF);
            frame[20] = 0x00;frame[21] = 0x00;
            frame[22] = 0x00;frame[23] = 0x00;
    //A，B，C，三相电压
    {
        float32 va = (float32)AdcMirror.ADCRESULT4 * 0.00024414f * 0.909f * 3.3f * 204.633f * 10.0f;
        if (va >  32767.0f) va =  32767.0f; if (va < -32768.0f) va = -32768.0f;
        s16 = (int16)va;
    }
    frame[24] = (Uint8)((s16 >> 8) & 0xFF); frame[25] = (Uint8)(s16 & 0xFF);
    {
        float32 vb = (float32)AdcMirror.ADCRESULT5 * 0.00024414f * 0.909f * 3.3f * 204.633f * 10.0f;
        if (vb >  32767.0f) vb =  32767.0f; if (vb < -32768.0f) vb = -32768.0f;
        s16 = (int16)vb;
    }
    frame[26] = (Uint8)((s16 >> 8) & 0xFF); frame[27] = (Uint8)(s16 & 0xFF);
    {
        float32 vc = (float32)AdcMirror.ADCRESULT6 * 0.00024414f * 0.909f * 3.3f * 204.633f * 10.0f;
        if (vc >  32767.0f) vc =  32767.0f; if (vc < -32768.0f) vc = -32768.0f;
        s16 = (int16)vc;
    }
    frame[28] = (Uint8)((s16 >> 8) & 0xFF); frame[29] = (Uint8)(s16 & 0xFF);
    //A,B,C,三相电流
    {
        float32 v = _IQtoF(clarke1.As) * (float32)BASE_CURRENT * 100.0f;
        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
        s16 = (int16)v;
    }
    frame[30] = (Uint8)((s16 >> 8) & 0xFF); frame[31] = (Uint8)(s16 & 0xFF);
    {
        float32 v = _IQtoF(clarke1.Bs) * (float32)BASE_CURRENT * 100.0f;
        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
        s16 = (int16)v;
    }
    frame[32] = (Uint8)((s16 >> 8) & 0xFF); frame[33] = (Uint8)(s16 & 0xFF);
    {
        float32 v = _IQtoF(clarke1.Cs) * (float32)BASE_CURRENT * 100.0f;
        if (v >  32767.0f) v =  32767.0f; if (v < -32768.0f) v = -32768.0f;
        s16 = (int16)v;
    }
    frame[34] = (Uint8)((s16 >> 8) & 0xFF); frame[35] = (Uint8)(s16 & 0xFF);
    {
        float32 vdc = (float32)AdcMirror.ADCRESULT7 * 0.00024414f * 0.909f * 3.3f * 204.633f * 10.0f;
        if (vdc >  32767.0f) vdc =  32767.0f; if (vdc < -32768.0f) vdc = -32768.0f;
        s16 = (int16)vdc;
    }
    frame[36] = (Uint8)((s16 >> 8) & 0xFF); frame[37] = (Uint8)(s16 & 0xFF);

    u16 = calcCRC16(frame, (Uint16)(4 + FBK_N*2));
    frame[38] = (Uint8)((u16 >> 8) & 0xFF);
    frame[39] = (Uint8)(u16 & 0xFF);

    for (i = 0; i < (Uint8)(4 + FBK_N*2 + 2); i++) {
        scib_xmit(frame[i]);
    }
}
//在指定通道前增加新数据
//第1-3字节，帧头
//第4、5字节， 画面ID编号
//第5、6字节， 控件编号
//第7字节 通道数
//8-9，数据长度
//数据
//4字节帧尾
int16 cmdTFT_CHx[]={0xEE,0xB1,0x32,0x00,0x02,0x00,0x01,0x00,0x00,0x02,0x0F,0xFF,0xFC,0xFF,0xFF}; //1byte设置
int16 dataTFT;
Uint16 jcnt,jj=0;

#define TFT_DATA_LEN 50
Uint16 dataBuf[2][TFT_DATA_LEN];
Uint16 dataPtr=0;


void DrawLine_TFT()
{
	char i;

//发送帧头 + 数据 + 帧尾

		dataBuf[0][dataPtr++] = 128 + 256*_IQtoF(clarke1.As);
//		dataBuf[1][dataPtr++] = 128 + 256*_IQtoF(clarke1.Bs);
		if(dataPtr > TFT_DATA_LEN)
	    {
			dataPtr = 0;
			for(i=0;i<8;i++){scic_xmit(cmdTFT_CHx[i]);}//8个byte 帧头

			//2个byte 长度
			cmdTFT_CHx[8] = TFT_DATA_LEN>>8;
			cmdTFT_CHx[9] = TFT_DATA_LEN;
			scic_xmit(cmdTFT_CHx[8]);
			scic_xmit(cmdTFT_CHx[9]);

			//数据
			for(i=0;i<TFT_DATA_LEN;i++)
			{
				scic_xmit(dataBuf[0][i]);
			}

			//4byte 帧尾
			for(i=11;i<15;i++){scic_xmit(cmdTFT_CHx[i]);}// FF FC FF FF
	    }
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

/************************************************************************/
//扫描读取按键操作函数
//独立IO按键 S1     GPIO27
//扫描按键S2-S6 采用TM1650编码
//用户可以在这里处理按键的内容
/************************************************************************/

//有感可以2个方向运行，无感只能一个方向
/*按键  数码管内容  含义
 * S1   B100        设定速度1，600RPM
 * S2   B200        设定速度2，1000RPM
 * S2   B300        设定速度3，1500RPM
 * S4   A100        驱动板可调电阻设定速度，顺时针
 * S5   A200        驱动板可调电阻设定速度，逆时针转（仅有感支持2个方向运行）
 * S6   F000        停机（或者母线断电）
 * */
void scanKey(void)
{
	//驱动板可调电阻RG的输出，作为速度RPM的给定， 连接到 控制板的ADC  AIN0A
	#if (MOTOR_TYPE == MOTOR1)
			ADC_speed = AdcMirror.ADCRESULT0;
	#endif
	#if (SENSOR_TYPE ==  SENSOR_ON)
		//有感速度RPM限幅
		if(ADC_speed > sensorOnHighSpeed)
				ADC_speed = sensorOnHighSpeed;
		else if(ADC_speed < sensorOnLowSpeed )
			ADC_speed = sensorOnLowSpeed;

		#ifdef OPEN_LOOP_TEST      //开环设定限幅
		if(ADC_speed > 1000)
				ADC_speed = 1000;
		#endif

	#elif(SENSOR_TYPE ==  SENSOR_OFF)
		//smo无感算法速度RPM限幅
		if(ADC_speed > sensorOffHighSpeed)
				ADC_speed = sensorOffHighSpeed;
		else if(ADC_speed < sensorOffLowSpeed )
			ADC_speed = sensorOffLowSpeed;
	#endif

	if(rS1DAT() == S1_CODE )//S1按下
	{
		KEY_speed =200;          // 按键设定速度值
		speedSorce =1;
		MotorDir = 1;
		speed1.DirectionQep = 1;

		//B100
		TM1650_Send(DIG4,SEG7Table[0x0B]);
		TM1650_Send(DIG3,SEG7Table[1]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);
	}
	//---------------TM1650获取扫描按键S101 S102---------------------
	TM1650_Read(CMD_KEY,&keyVal);
	//S2 接到SEGA和DIG1上  <TM1650.pdf>  P4 键盘扫描码
	//S2--S6 在TM1650扫描下的返回键码值
	if(keyVal == S2_CODE)
	{
		KEY_speed = 300;          //按键设定速度值
		speedSorce =1;
		MotorDir = 1;
		speed1.DirectionQep = 1;

		//B200
		TM1650_Send(DIG4,SEG7Table[0x0B]);
		TM1650_Send(DIG3,SEG7Table[2]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);

	}
	//S3接到SEGB和DIG1上
	if(keyVal == S3_CODE)
	{
		KEY_speed = 400;          //按键设定速度值
		speedSorce =1;
		MotorDir = 1;
		speed1.DirectionQep = 1;

		//B300
		TM1650_Send(DIG4,SEG7Table[0x0B]);
		TM1650_Send(DIG3,SEG7Table[3]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);
	}
	//S4接到SEGC和DIG1上
	if(keyVal == S4_CODE)
	{
		// A100
		TM1650_Send(DIG4,SEG7Table[0x0A]);
		TM1650_Send(DIG3,SEG7Table[1]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);

		speedSorce =0;
		MotorDir = 1;
	}
	//S5接到SEGD和DIG1上
	if(keyVal == S5_CODE)
	{
#if (SENSOR_TYPE ==  SENSOR_ON)
		// A200
		TM1650_Send(DIG4,SEG7Table[0x0A]);
		TM1650_Send(DIG3,SEG7Table[2]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);
#elif(SENSOR_TYPE ==  SENSOR_OFF)
		//A100
		TM1650_Send(DIG4,SEG7Table[0x0A]);
		TM1650_Send(DIG3,SEG7Table[1]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);
#endif

		speedSorce =0;
		MotorDir = 2;
	}
	//S6接到SEGE和DIG1上
	if(keyVal == S6_CODE)
	{
		// F000
		TM1650_Send(DIG4,SEG7Table[0x0F]);
		TM1650_Send(DIG3,SEG7Table[0]);
		TM1650_Send(DIG2,SEG7Table[0]);
		TM1650_Send(DIG1,SEG7Table[0]);

//		TM1650_Send(DIG4,SEG7Table[TestCalibratedAngle/1000]);
//		TM1650_Send(DIG3,SEG7Table[TestCalibratedAngle/100%10]);
//		TM1650_Send(DIG2,SEG7Table[TestCalibratedAngle/10%10]);
//		TM1650_Send(DIG1,SEG7Table[TestCalibratedAngle%10]);

		MotorDir = 0;
		speedSorce =0;
	}
}

// This function initializes the DMA to a known state.
//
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
