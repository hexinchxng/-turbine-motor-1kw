/* =================================================================================
File name  : HVPM_Sensorless-Settings.H                     
                
Description: Incremental Build Level control file.
=================================================================================  */

#ifndef PROJ_SETTINGS_H

/*------------------------------------------------------------------------------
Following is the list of the Build Level choices.
------------------------------------------------------------------------------*/
#define LEVEL1  1      		// Module check out (do not connect the motors) 
#define LEVEL2  2           // Verify ADC, park/clarke, calibrate the offset 
#define LEVEL3  3           // Verify closed current(torque) loop and PIDs and speed measurement
#define LEVEL4  4           // Verify speed estimation and rotor position est.
#define LEVEL5  5           // Verify close speed loop and speed PID
#define LEVEL6  6           // Verify close speed loop sensorless

/*------------------------------------------------------------------------------
This line sets the BUILDLEVEL to one of the available choices.
--------------------------------------------------7----------------------------*/
#define   BUILDLEVEL LEVEL5


#ifndef BUILDLEVEL    
#error  Critical: BUILDLEVEL must be defined !!
#endif  // BUILDLEVEL
//------------------------------------------------------------------------------


#ifndef TRUE
#define FALSE 0
#define TRUE  1
#endif

#define PI 3.14159265358979

// Define the system frequency (MHz)
#if (DSP2803x_DEVICE_H==1)
#define SYSTEM_FREQUENCY 60
#elif (DSP2833x_DEVICE_H==1)
#define SYSTEM_FREQUENCY 150
#endif


//Define system Math Type
// Select Floating Math Type for 2833x
// Select IQ Math Type for 2803x
#if (DSP2803x_DEVICE_H==1)
#define MATH_TYPE 0
#elif (DSP2833x_DEVICE_H==1)
#define MATH_TYPE 1
#endif


// Define the ISR frequency (kHz)
#define ISR_FREQUENCY 10

//定义母线电压检测上电、掉电值
//若IPM驱动板用户使用 低压电机做有感实验时，将以下分别赋值0.08 和 0.0； IPM驱动板的分压电阻针对高压配置的，所以使用低压电机是无法做无感实验，除非修改电阻值，建议与技术联系再修改
//对于IPM驱动板用户 使用高压电机做实验， 或者 IR2136驱动板用户做低压实验，则 分别赋值0.30 和 0.25
#define POWER_UP_LEV     0.18
#define POWER_DROW_LEV   0.12

#define USER_IPM_INFINEon 0   //英飞凌IPM驱动板 或者 IR2136驱动板
#define USER_IPM_MISTU 1      //三菱IPM驱动板.   注意DSP给信号调理板的5V电源，不能低于4.9V
#define USER_DRIVER    USER_IPM_INFINEon  //选择一款驱动板

//-------------旋变----------------------------------------------------------------
#define MOTOR_VOLT_220V_1KW_Resolver_ACSM130 10  //220V 1KW 旋变PMSM电机 + IPM驱动板组合
#define MOTOR_VOLT_220V_200W_Resolver_ACSM60 11 //220V 200W 旋变PMSM电机 + IPM驱动板组合
#define MOTOR_VOLT_24V_200W_Resolver_ACSM60 12  //48V  200W旋变PMSM电机 + IR2136驱动板组合
#define MOTOR_VOLT_48V_200W_Resolver_ACSM60 13  //48V  200W旋变PMSM电机 + IR2136驱动板组合
#define MOTOR_VOLT_220V_750W_Resolver_ACSM80 14 //220V 750W 旋变PMSM电机 + IPM驱动板组合
#define MOTOR_VOLT_CAR_Resolver_ACSM60  15 //车用旋变  //12V-15V供电， 3极对 旋变定义 REF+绿 REF-白  SIN+黄 SIN-蓝 COS+红 COS-黑

#define MOTOR_VOLT_TYPE MOTOR_VOLT_48V_200W_Resolver_ACSM60  //选择一款电机 和 驱动板

#if  (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_200W_Resolver_ACSM60)
#define RS 		1.191251//0.2022099		    // Stator resistance (ohm)
#define RR   			               	// Rotor resistance (ohm)
#define LS   	0.011956 //0.0006719129		// Stator inductance (H)
#define LR   			  				// Rotor inductance (H)
#define LM   			   				// Magnatizing inductance (H)
#define POLES  	8				    // Number of poles

#define QEP_PULSE_PER_CHNL        2500
#define QEP_PULSE_PER_POLEPAIR    (QEP_PULSE_PER_CHNL*4/(POLES/2))
#define CALIBRATEANGLE            85     //32676  32828
#define QEP_QDF                    1

#define MOTOR_ID 4  //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力-> 16.9K/300K电阻分压，反推3.3V量程最大可测量的母线电压值为61.9V， 即为Vdc = 61.9V ,
#define BASE_VOLTAGE    236.14  // Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE     		       // Base torque (N.m)
#define BASE_FLUX       			   // Base flux linkage (volt.sec/rad)

#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_750W_Resolver_ACSM80)
#define RS      2.279263//1.384376//1.108  0.901        // Stator resistance (ohm)
#define RR                              // Rotor resistance (ohm)
#define LS      0.006814444//0.004834882//0.00376  0.006552         // Stator inductance (H)
#define LR                              // Rotor inductance (H)
#define LM                              // Magnatizing inductance (H)
#define POLES   8                   // Number of poles

#define QEP_PULSE_PER_CHNL         2500//编码器电机用，旋变忽略
#define QEP_PULSE_PER_POLEPAIR    (QEP_PULSE_PER_CHNL*4/(POLES/2))
#define CALIBRATEANGLE              63588//23052X              // 750W 旋变与电气0点的偏差，注意 4极对电机有4个位置值  55848
#define QEP_QDF                    1

#define MOTOR_ID 5   //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力-> 9.09K/(820K+300k+9.09K)K电阻分压，反推3.3V量程最大可测量的母线电压值为409V，
#define BASE_VOLTAGE    236.14  // Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE                    // Base torque (N.m)
#define BASE_FLUX                      // Base flux linkage (volt.sec/rad)

/*----------------------------- BASE_FREQ设置----------------------------------
BASE_FREQ 是电机的额定运行频率 也叫基频 ，与电机的额定转速，磁极对数有关
额定转速=60*基频/（磁极对数PolePairs）

基频 = 额定转速 x  磁极对数PolePairs / 60
正常4极对，额定转速为3000的话，设置为 200；
实际测试过程中，发现电机实际转速操作3000rpm时， SPEED_FR_MACRO(speed1) 的计算无法正确反馈真实转速
故这里需设置超过额定转速的50%，以确保涵盖了电机最大转速范围
 */
#define BASE_FREQ       300        // 200  Base electrical frequency (Hz)

#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_220V_1KW_Resolver_ACSM130)
#define RS 		2.279263//1.384376//1.108  0.901	    // Stator resistance (ohm)
#define RR   			               	// Rotor resistance (ohm)
#define LS   	0.006814444//0.004834882//0.00376  0.006552 		// Stator inductance (H)
#define LR   			  				// Rotor inductance (H)
#define LM   			   				// Magnatizing inductance (H)
#define POLES  	8				    // Number of poles

#define QEP_PULSE_PER_CHNL         65535      // QEP's pulse per channel  编码器线数
#define QEP_PULSE_PER_POLEPAIR    (QEP_PULSE_PER_CHNL*4/(POLES/2))
//#define CALIBRATEANGLE            32730               // 130 1KW 4 HD Motor,  UWV  #221127

//MIGE 90直径1KW，UVW， 旋变与电气0点的偏差，注意 4极对电机有4个位置值
//#define CALIBRATEANGLE              65156//购买日期23052X
//#define CALIBRATEANGLE              58113//购买日期23071x  电机型号XA05JB500320503
#define CALIBRATEANGLE  16384          //购买日期240710 XA05KH576411405

#define QEP_QDF                    1

#define MOTOR_ID 5   //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力-> 9.09K/(820K+300k+9.09K)K电阻分压，反推3.3V量程最大可测量的母线电压值为409V，
#define BASE_VOLTAGE    236.14  // Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE     		       // Base torque (N.m)
#define BASE_FLUX       			   // Base flux linkage (volt.sec/rad)

/*----------------------------- BASE_FREQ设置----------------------------------
BASE_FREQ 是电机的额定运行频率 也叫基频 ，与电机的额定转速，磁极对数有关
额定转速=60*基频/（磁极对数PolePairs）

基频 = 额定转速 x  磁极对数PolePairs / 60
正常4极对，额定转速为3000的话，设置为 200；
实际测试过程中，发现电机实际转速操作3000rpm时， SPEED_FR_MACRO(speed1) 的计算无法正确反馈真实转速
故这里需设置超过额定转速的50%，以确保涵盖了电机最大转速范围
 */
#define BASE_FREQ      	300        // 200  Base electrical frequency (Hz)

#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_200W_Resolver_ACSM60)
#define RS       0.11          // Stator resistance (ohm)
#define RR                              // Rotor resistance (ohm)
#define LS       0.00042        // Stator inductance (H)
#define LR                              // Rotor inductance (H)
#define LM                              // Magnatizing inductance (H)
#define POLES   8                   // Number of poles

#define QEP_PULSE_PER_CHNL         2500       //   编码器线数。旋变电机忽略该参数

#define CALIBRATEANGLE             65439//  旋变与电气0点的偏差， 注意 4极对电机有4个位置值

#define QEP_QDF                    1

#define MOTOR_ID 1   //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力 U2A版本-> 16.9K/300K电阻分压，反推3.3V量程最大可测量的母线电压值为61.9V，  即为Vdc = 61.9V ,
//m新动力 U3A版本-> 4.99K/95.3K电阻分压，反推3.3V量程最大可测量的母线电压值为66.3V， 即为Vdc = 66.3V ,
#define BASE_VOLTAGE    38.2// Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE                    // Base torque (N.m)
#define BASE_FLUX                      // Base flux linkage (volt.sec/rad)


#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_48V_200W_Resolver_ACSM60)
#define RS 	   0.220682  //0.3           //0.3      // Stator resistance (ohm)
#define RR   			               	// Rotor resistance (ohm)
#define LS    0.0007032523 //0.0001378 //        // 0.0001378 	// Stator inductance (H)
#define LR   			  				// Rotor inductance (H)
#define LM   			   				// Magnatizing inductance (H)
#define POLES  	8				    // Number of poles

#define QEP_PULSE_PER_CHNL         2500       //   编码器线数。旋变电机忽略该参数

#define CALIBRATEANGLE             65439//  旋变与电气0点的偏差， 注意 4极对电机有4个位置值

#define QEP_QDF                    1

#define MOTOR_ID 1   //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力 U2A版本-> 16.9K/300K电阻分压，反推3.3V量程最大可测量的母线电压值为61.9V，  即为Vdc = 61.9V ,
//m新动力 U3A版本-> 4.99K/95.3K电阻分压，反推3.3V量程最大可测量的母线电压值为66.3V， 即为Vdc = 66.3V ,
#define BASE_VOLTAGE    38.2// Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE     		       // Base torque (N.m)
#define BASE_FLUX       			   // Base flux linkage (volt.sec/rad)

#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_24V_CAR_Resolver_ACSM60)
#define RS     0.220682  //0.3           //0.3      // Stator resistance (ohm)
#define RR                              // Rotor resistance (ohm)
#define LS    0.0007032523 //0.0001378 //        // 0.0001378   // Stator inductance (H)
#define LR                              // Rotor inductance (H)
#define LM                              // Magnatizing inductance (H)
#define POLES   2                   // Number of poles

#define QEP_PULSE_PER_CHNL         65535       // QEP's pulse per channel  编码器线数

#define CALIBRATEANGLE             16288//16288         48V200W RES -->65439

#define QEP_QDF                    1

#define MOTOR_ID 1   //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力 U2A版本-> 16.9K/300K电阻分压，反推3.3V量程最大可测量的母线电压值为61.9V，  即为Vdc = 61.9V ,
//m新动力 U3A版本-> 4.99K/95.3K电阻分压，反推3.3V量程最大可测量的母线电压值为66.3V， 即为Vdc = 66.3V ,
#define BASE_VOLTAGE    38.2// Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE                    // Base torque (N.m)
#define BASE_FLUX                      // Base flux linkage (volt.sec/rad)


#elif (MOTOR_VOLT_TYPE == MOTOR_VOLT_CAR_Resolver_ACSM60)
#define RS     0.220682  //0.3           //0.3      // Stator resistance (ohm)
#define RR                              // Rotor resistance (ohm)
#define LS    0.0007032523 //0.0001378 //        // 0.0001378   // Stator inductance (H)
#define LR                              // Rotor inductance (H)
#define LM                              // Magnatizing inductance (H)
#define POLES   2                   // Number of poles

#define QEP_PULSE_PER_CHNL         65535       // QEP's pulse per channel  编码器线数

#define CALIBRATEANGLE             16288//16288         48V200W RES -->65439

#define QEP_QDF                    1

#define MOTOR_ID 1   //初次上电，抱轴电气归零点的D轴数组给定值和lsw为1时开环运行的给定

// Define the base quantites
//m新动力 U2A版本-> 16.9K/300K电阻分压，反推3.3V量程最大可测量的母线电压值为61.9V，  即为Vdc = 61.9V ,
//m新动力 U3A版本-> 4.99K/95.3K电阻分压，反推3.3V量程最大可测量的母线电压值为66.3V， 即为Vdc = 66.3V ,
#define BASE_VOLTAGE    38.2// Base peak phase voltage (volt), Vdc/sqrt(3);

//m新动力-> 0.02R采样电阻，3.3V量程最大9.9A
#define BASE_CURRENT    9.9 //10      // Base peak phase current (amp), Max. measurable peak curr.

#define BASE_TORQUE                    // Base torque (N.m)
#define BASE_FLUX                      // Base flux linkage (volt.sec/rad)

#endif


/*----------------------------- BASE_FREQ设置----------------------------------
BASE_FREQ 是电机的额定运行频率 也叫基频 ，与电机的额定转速，磁极对数有关
额定转速=60*基频/（磁极对数PolePairs）
正常4极对，额定转速为3000的话，设置为 200；
实际测试过程中，发现电机实际转速操作3000rpm时， SPEED_FR_MACRO(speed1) 的计算无法正确反馈真实转速
故这里需设置超过额定转速的50%，以确保涵盖了电机最大转速范围
 */
#if (MOTOR_VOLT_TYPE != MOTOR_VOLT_220V_1KW_Resolver_ACSM130)
	#define BASE_FREQ      	300        // 200  Base electrical frequency (Hz)
#endif






//------增加一对互补PWM的宏定义--------------------------------------------------------
#define PWM_HL_MACRO(ch1,v)										            \
	     /* Setup Sync*/													\
         (*ePWM[ch1]).TBCTL.bit.SYNCOSEL = 0;       /* Pass through*/		\
		 																	\
         /* Allow each timer to be sync'ed*/								\
         (*ePWM[ch1]).TBCTL.bit.PHSEN = 1;									\
         																	\
         /* Init Timer-Base Period Register for EPWM1-EPWM3*/				\
         (*ePWM[ch1]).TBPRD = v.PeriodMax;									\
																			\
         /* Init Timer-Base Phase Register for EPWM1-EPWM3*/				\
         (*ePWM[ch1]).TBPHS.half.TBPHS = 0;									\
																			\
         /* Init Timer-Base Control Register for EPWM1-EPWM3*/				\
         (*ePWM[ch1]).TBCTL.all = PWM_INIT_STATE;							\
																			\
         /* Init Compare Control Register for EPWM1-EPWM3*/					\
         (*ePWM[ch1]).CMPCTL.all = CMPCTL_INIT_STATE;						\
																			\
         /* Init Action Qualifier Output A Register for EPWM1-EPWM3*/		\
         (*ePWM[ch1]).AQCTLA.all = AQCTLA_INIT_STATE;						\
																			\
         /* Init Dead-Band Generator Control Register for EPWM1-EPWM3*/		\
         (*ePWM[ch1]).DBCTL.all = DBCTL_INIT_STATE;							\
																			\
         /* Init Dead-Band Generator for EPWM1-EPWM3*/						\
         (*ePWM[ch1]).DBFED = v.Deadband;									\
         (*ePWM[ch1]).DBRED = v.Deadband;									\
																			\
         /* Init PWM Chopper Control Register for EPWM1-EPWM3*/				\
         (*ePWM[ch1]).PCCTL.all = PCCTL_INIT_STATE;							\
          																	\
         EALLOW;                       /* Enable EALLOW */					\
																			\
         /* Init Trip Zone Select Register*/								\
         (*ePWM[ch1]).TZSEL.all = TZSEL_INIT_STATE;							\
																			\
         /* Init Trip Zone Control Register*/								\
         (*ePWM[ch1]).TZCTL.all = TZCTL_INIT_STATE;							\
																			\
         EDIS;                         /* Disable EALLOW*/

#endif

