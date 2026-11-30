/* ==============================================================================
System Name:  	HVPM_Sensorless

File Name:		HVPM_Sensorless.h

Description:	Primary system header file for the Real Implementation of Sensorless  
          		Field Orientation Control for a Three Phase Permanent-Magnet
          		Synchronous Motor 

=================================================================================  */

/*-------------------------------------------------------------------------------
Next, Include project specific include files.
-------------------------------------------------------------------------------*/

#include "smopos.h"       		// Include header for the SMOPOS object 
#include "smopos_const.h"       // Include header for the SMOPOS object
#include "park.h"       		// Include header for the PARK object 
#include "ipark.h"       		// Include header for the IPARK object 
#include "pi.h"       	// Include header for the PIDREG3 object 

#include "pid_grando.h"
#include "pid_reg3.h"
#include "clarke.h"         	// Include header for the CLARKE object 
#include "svgen.h"       	// Include header for the SVGENDQ object 
#include "rampgen.h"        	// Include header for the RAMPGEN object 
#include "rmp_cntl.h"       	// Include header for the RMPCNTL object 
#include "volt_calc.h"      	// Include header for the PHASEVOLTAGE object 
#include "speed_est.h"          // Include header for the SPEED_ESTIMATION object 
#include "speed_fr.h"			// Include header for the SPEED_MEAS_QEP object
#include "resolver.h"           // Include header for the RESOLVER object


#if (DSP2803x_DEVICE_H==1)
#include "f2803xileg_vdc.h" 	// Include header for the ILEG2DCBUSMEAS object 
#include "f2803xpwm.h"        	// Include header for the PWMGEN object
#include "f2803xpwmdac.h"       // Include header for the PWMGEN object
#include "f2803xqep.h"        	// Include header for the QEP object
#include "DSP2803x_EPwm_defines.h" // Include header for PWM defines
#endif

#if (DSP2833x_DEVICE_H==1)
#include "f2833xpwm.h"
#include "f2833xpwmdac.h"       // Include header for the PWMGEN object
#include "f2833xqep.h"        	// Include header for the QEP object
#include "f2833xileg_vdc.h" 	// Include header for the ILEG2DCBUSMEAS object
#include "DSP2833x_EPwm_defines.h" // Include header for PWM defines
#endif
#include "dlog4ch-HVPM_Sensorless.h"	// Include header for the DLOG_4CH object

#define ENGPIO GPIO52
#define oENIPMMUX GpioCtrlRegs.GPBMUX2.bit.ENGPIO
#define oENIPMDIR GpioCtrlRegs.GPBDIR.bit.ENGPIO
#define oENIPM()  GpioDataRegs.GPBCLEAR.bit.ENGPIO =1
#define oCLEARIPM() GpioDataRegs.GPBSET.bit.ENGPIO =1
#define oTOGIPM() GpioDataRegs.GPBTOGGLE.bit.ENGPIO =1

#define ENGPIO2 GPIO27
#define oENIPMMUX2 GpioCtrlRegs.GPAMUX2.bit.ENGPIO2
#define oENIPMDIR2 GpioCtrlRegs.GPADIR.bit.ENGPIO2
#define oENIPM2()  GpioDataRegs.GPACLEAR.bit.ENGPIO2 =1
#define oCLEARIPM2() GpioDataRegs.GPASET.bit.ENGPIO2 =1
#define oTOGIPM2() GpioDataRegs.GPATOGGLE.bit.ENGPIO2 =1


//===========================================================================
// No more.
//===========================================================================
