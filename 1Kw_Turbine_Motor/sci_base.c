#include "DSP28x_Project.h"     // Device Headerfile and Examples Include File  
#include "sci_base.h"
#include "TM1650_IIC.h"

interrupt void uartRx_isr(void);
interrupt void uartRxc_isr(void);
interrupt void uartRxB_isr(void);
//#################################################
//-----------------------------------------------
//涓插彛鍒濆鍖�
// 娉㈢壒鐜� baud = LSPCLK/8/((BRR+1)
//            baud @LSPCLK = 150MHz (150 MHz SYSCLK)锛�
//           鍏充簬LSPCLK鐨勫垵濮嬪寲锛屽湪main鍑芥暟绯荤粺鍒濆鍖栧嚱鏁� InitSysCtrl  閲岀殑 InitPeripheralClocks 瀹炵幇锛� LSPCLK = SYSCLK/1 = 150MHz锛�
//-----------------------------------------------
void SCI_Init()
{
	EALLOW;
	GpioCtrlRegs.GPAPUD.bit.GPIO28 = 0;    // Enable pull-up for GPIO28 (SCIRXDA)
	GpioCtrlRegs.GPAPUD.bit.GPIO29 = 0;	   // Enable pull-up for GPIO29 (SCITXDA)
	GpioCtrlRegs.GPAQSEL2.bit.GPIO28 = 3;  // Asynch input GPIO28 (SCIRXDA)
	GpioCtrlRegs.GPAMUX2.bit.GPIO28 = 1;   // Configure GPIO28 for SCIRXDA operation
	GpioCtrlRegs.GPAMUX2.bit.GPIO29 = 1;   // Configure GPIO29 for SCITXDA operation
	EDIS;

	SciaRegs.SCICTL1.bit.SWRESET = 0;

 	SciaRegs.SCICCR.all =0x0007;   // 1 stop bit,  No loopback
                                   // No parity,8 char bits,
                                   // async mode, idle-line protocol
 	// baud = LSPCLK/8/((BRR+1)
 	// baud @LSPCLK = 37.5MHz (150 MHz SYSCLK)
 	    if(SysCtrlRegs.LOSPCP.all == 2)
 	    {
 	        //褰� SCIHBAUD = 0       娉㈢壒鐜嘼ps
 	        //   SCILBAUD =   40--> 115200 ;
 	        //            =   18--> 256000
 	        //            =   244-->19200
 	        //            =   4  -->921600
 	        //            =   3 --> 1171875
 	        SciaRegs.SCIHBAUD    = 0;
 	        SciaRegs.SCILBAUD    = 4;
 	    }
 	    else if(SysCtrlRegs.LOSPCP.all == 0)//  LSPCLK = 150 MHz SYSCLK
 	    {
 	        //褰� SCIHBAUD = 0       娉㈢壒鐜嘼ps
 	        //   SCILBAUD =   162--> 115200 ;
 	        //            =   72-->  256000
 	        //            =   37  -->500000
 	        //            =   24  -->750000
 	        //            =   12     1450000
 	        //                4   -->3750000 (楂橀�熶覆鍙ｆā鍧楁敮鎸侊紝璇﹁瀹㈡湇)
 	        SciaRegs.SCIHBAUD    = 0;
 	        SciaRegs.SCILBAUD    = 12;
 	    }



    SciaRegs.SCICTL1.bit.SWRESET = 1;     // Relinquish SCI from Reset
    SciaRegs.SCIFFTX.bit.SCIRST=1;

	SciaRegs.SCIFFRX.bit.RXFFIL  = SCI_FIFO_LEN;  //璁剧疆鎺ユ敹涓柇鐨凢IFO娣卞害
	SciaRegs.SCICTL1.bit.TXENA = 1;               //浣胯兘鍙戦��
	SciaRegs.SCICTL1.bit.RXENA = 1;               //浣胯兘鎺ユ敹

//	SciaRegs.SCICTL2.bit.TXINTENA =1;
//	SciaRegs.SCICTL2.bit.RXBKINTENA =1;
//  SciaRegs.SCIFFTX.bit.TXFFIENA = 0; //绂佹鍙戦�佷腑鏂娇鑳�

	//涓柇閰嶇疆姝ラ-----1
	SciaRegs.SCIFFTX.bit.SCIFFENA = 1;      //浣胯兘FIFO涓柇
	SciaRegs.SCIFFRX.bit.RXFFIENA=1;
	EALLOW;
	PieVectTable.SCIRXINTA = &uartRx_isr;    //涓柇閰嶇疆姝ラ-----2
	EDIS;
	PieCtrlRegs.PIEIER9.bit.INTx1 = 1;       //涓柇閰嶇疆姝ラ-----3
	IER |= M_INT9;						     //涓柇閰嶇疆姝ラ-----4

	SciaRegs.SCIFFCT.all=0x00;
	SciaRegs.SCIFFTX.bit.TXFIFOXRESET=1;
	SciaRegs.SCIFFRX.bit.RXFIFORESET=1;
}


void SCIC_Init(void)
{
	EALLOW;
	GpioCtrlRegs.GPBPUD.bit.GPIO62 = 0;    // Enable pull-up for GPIO62 (SCIRXD)
	GpioCtrlRegs.GPBPUD.bit.GPIO63 = 0;	   // Enable pull-up for GPIO63 (SCITXD)
	GpioCtrlRegs.GPBQSEL2.bit.GPIO62 = 3;  // Asynch input GPIO62 (SCIRXD)
	GpioCtrlRegs.GPBMUX2.bit.GPIO62 = 1;   // Configure GPIO62 for SCIRXD operation
	GpioCtrlRegs.GPBMUX2.bit.GPIO63 = 1;   // Configure GPIO63 for SCITXD operation
	EDIS;


	ScicRegs.SCICTL1.bit.SWRESET = 0;
 	ScicRegs.SCICCR.all =0x0007;   // 1 stop bit,  No loopback
                                   // No parity,8 char bits,
                                   // async mode, idle-line protocol

    //褰� SCIHBAUD = 0       娉㈢壒鐜嘼ps
    //   SCILBAUD =   40--> 115200 ;
    //            =   18--> 256000
    //            =   244-->19200
 	//            =   9  -->460800
    //            =   4  -->937500
    ScicRegs.SCIHBAUD    = 0;
    ScicRegs.SCILBAUD    = 1;
    ScicRegs.SCICTL1.bit.SWRESET = 1;     // Relinquish SCI from Reset
    ScicRegs.SCIFFTX.bit.SCIRST=1;

	ScicRegs.SCIFFRX.bit.RXFFIL  = SCI_FIFO_LEN;  //璁剧疆鎺ユ敹涓柇鐨凢IFO娣卞害
	ScicRegs.SCICTL1.bit.TXENA = 1;               //浣胯兘鍙戦��
	ScicRegs.SCICTL1.bit.RXENA = 1;               //浣胯兘鎺ユ敹

//	SciaRegs.SCICTL2.bit.TXINTENA =1;
//	SciaRegs.SCICTL2.bit.RXBKINTENA =1;
//  SciaRegs.SCIFFTX.bit.TXFFIENA = 0; //绂佹鍙戦�佷腑鏂娇鑳�

	//涓柇閰嶇疆姝ラ-----1
	ScicRegs.SCIFFTX.bit.SCIFFENA = 1;      //浣胯兘FIFO涓柇
	ScicRegs.SCIFFRX.bit.RXFFIENA=1;
//	EALLOW;
//	PieVectTable.SCIRXINTC = &uartRxc_isr;    //涓柇閰嶇疆姝ラ-----2
//	EDIS;
//	PieCtrlRegs.PIEIER8.bit.INTx5 = 1;           //涓柇閰嶇疆姝ラ-----3
//	IER |= M_INT8;						         //涓柇閰嶇疆姝ラ-----4

	ScicRegs.SCIFFCT.all=0x00;
	ScicRegs.SCIFFTX.bit.TXFIFOXRESET=1;
	ScicRegs.SCIFFRX.bit.RXFIFORESET=1;
}



//#################################################
//-----------------------------------------------
//鍙戦�佷竴涓瓧鑺�/瀛楃
//-----------------------------------------------
void scia_xmit(int a)
{
	Uint32 WaitTimer = 0;

//	while (SciaRegs.SCIFFTX.bit.TXFFST == 15)
	while(SciaRegs.SCICTL2.bit.TXEMPTY != 1)
	{
		WaitTimer++;
		if(WaitTimer > TIMEROUTSCI)break;
	}
	if(WaitTimer <= TIMEROUTSCI)
		SciaRegs.SCITXBUF=a;
}

//#################################################
//-----------------------------------------------
//鍙戦�佷竴涓瓧鑺�/瀛楃
//-----------------------------------------------
void scic_xmit(int a)
{
	Uint32 WaitTimer = 0;

//	while (ScicRegs.SCIFFTX.bit.TXFFST == 15)
	while(ScicRegs.SCICTL2.bit.TXEMPTY != 1)
	{
		WaitTimer++;
		if(WaitTimer > TIMEROUTSCI)break;
	}
	if(WaitTimer <= TIMEROUTSCI)
		ScicRegs.SCITXBUF=a;
}

void HexPrintf(int d)
{
//	if(d<=0xff)
//	{
//		scia_xmit(0);
//		scia_xmit(d);
//	}
//	else
//	{
		scia_xmit(d>>8);
		scia_xmit(d);
//	}
}


//#################################################
//-----------------------------------------------
//鍙戦�佸瓧绗︿覆
//Enter1 瀛楃涓插墠鐨勫洖杞︽崲琛屾鏁�   Enter2 瀛楃涓插悗鐨勫洖杞︽崲琛屾鏁�
//-----------------------------------------------
void sciPutString(char Enter1,char *s, char Enter2)
{
	char i;

	for(i=0;i<Enter1;i++)
	{
		scia_xmit(0x0D);
		scia_xmit(0x0A);
	}

	while(*s!=0)
	{
		scia_xmit(*(s++));
	}

	for(i=0;i<Enter2;i++)
	{
		scia_xmit(0x0D);
		scia_xmit(0x0A);
	}
}


//#################################################
//涓插彛鎺ユ敹涓柇鍑芥暟
//閲囩敤FIFO鏈哄埗锛堢紦瀛橈級
//-----------------------------------------------
interrupt void uartRx_isr(void)
{
	Uint16 revData[SCI_FIFO_LEN];  //鎺ユ敹鏁扮粍
	Uint16 revCnt=0;               //鎺ユ敹璁℃暟

    SciaRegs.SCIFFRX.bit.RXFFINTCLR=1;      // Clear Interrupt flag
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

	if(SciaRegs.SCIFFRX.bit.RXFFOVF == 0)//鎺ユ敹FIFO鏈孩鍑�
	{
		//鎺ユ敹涓插彛鏁版嵁
		while(SciaRegs.SCIFFRX.bit.RXFFST)
		{
			revData[revCnt] = SciaRegs.SCIRXBUF.all;//浠庢帴鏀跺瘎瀛樺櫒涓彇鍑烘暟鎹�

			scia_xmit(revData[revCnt]);//灏嗘帴鏀跺埌鐨勬暟鎹師灏佷笉鍔ㄥ彂閫佸洖涓插彛鍔╂墜锛岃繘琛屾敹鍙戞祴璇�
			revCnt++;       //鎺ユ敹鏁伴噺澧炲姞

			revCnt =0;
		}
	}
	else
	{
		//鐢ㄦ埛杩欓噷鍋氫覆鍙ｇ‖浠舵孩鍑虹殑澶勭悊,鍙互瀹屽叏璇诲彇鍑篎IFO閲岀殑鏁版嵁鎴栬�呮竻绌篎IFO
		//杩欓噷娓呯┖FIFO鎿嶄綔
		SciaRegs.SCIFFRX.bit.RXFFOVRCLR=1;   // Clear HW Overflow flag
		SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;  //Write 0 to reset the FIFO pointer to zero, and hold in reset.
		SciaRegs.SCIFFRX.bit.RXFIFORESET = 1 ; //Re-enable receive FIFO operation
	}
}



//#################################################
//涓插彛鎺ユ敹涓柇鍑芥暟
//閲囩敤FIFO鏈哄埗锛堢紦瀛橈級
//-----------------------------------------------
interrupt void uartRxc_isr(void)
{
	Uint16 revData[SCI_FIFO_LEN];  //鎺ユ敹鏁扮粍
	Uint16 revCnt=0;               //鎺ユ敹璁℃暟

    ScicRegs.SCIFFRX.bit.RXFFINTCLR=1;      // Clear Interrupt flag
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;

	if(ScicRegs.SCIFFRX.bit.RXFFOVF == 0)//鎺ユ敹FIFO鏈孩鍑�
	{
		//鎺ユ敹涓插彛鏁版嵁
		while(ScicRegs.SCIFFRX.bit.RXFFST)
		{
			revData[revCnt] = ScicRegs.SCIRXBUF.all;//浠庢帴鏀跺瘎瀛樺櫒涓彇鍑烘暟鎹�

			scic_xmit(revData[revCnt]);//灏嗘帴鏀跺埌鐨勬暟鎹師灏佷笉鍔ㄥ彂閫佸洖涓插彛鍔╂墜锛岃繘琛屾敹鍙戞祴璇�
			revCnt++;       //鎺ユ敹鏁伴噺澧炲姞

			revCnt =0;
		}
	}
	else
	{
		//鐢ㄦ埛杩欓噷鍋氫覆鍙ｇ‖浠舵孩鍑虹殑澶勭悊,鍙互瀹屽叏璇诲彇鍑篎IFO閲岀殑鏁版嵁鎴栬�呮竻绌篎IFO
		//杩欓噷娓呯┖FIFO鎿嶄綔
		ScicRegs.SCIFFRX.bit.RXFFOVRCLR=1;   // Clear HW Overflow flag
		ScicRegs.SCIFFRX.bit.RXFIFORESET = 0;  //Write 0 to reset the FIFO pointer to zero, and hold in reset.
		ScicRegs.SCIFFRX.bit.RXFIFORESET = 1 ; //Re-enable receive FIFO operation
	}
}


//-------------------------------浠ヤ笅閮戒负 鏍囧噯 printf鍑芥暟杩炴帴--------------------------------------------------------------
//#################################################
//-----------------------------------------------
//printf 鍑芥暟杩炴帴
//-----------------------------------------------
void open_uart_debug (void)
{
	int status=0;
	status = add_device("uart", _MSA, my_open, my_close, my_read, my_write, my_lseek, my_unlink, my_rename);
	if (status == 0) {
		freopen("uart:", "w", stdout);		// open uart and redirect stdout to UART
		setvbuf(stdout, NULL, _IONBF, 0); 	// disable buffering for stdout
	}
}

int my_open(const char *path, unsigned flags, int fno)
{
	//scia_fifo_init();
	//scia_echoback_init();
	path = path;
	flags = flags;
	fno = fno;
	return 0;
}

int my_close(int fno)
{
	fno =fno;
	return 0;
}

int my_read(int fno, char *buffer, unsigned count)
{
	fno = fno;
	buffer = buffer;
	count = count;
	return 0;
}

int my_write(int fno, const char *buffer, unsigned count)
{
	int i=0;
	fno = fno;

	while(count-- > 0) {
		scia_xmit(buffer[i++]);
	}
	return count;
}

off_t my_lseek(int fno, off_t offset, int origin)
{
	fno = fno; offset = offset; origin = origin;
	return 0;
}

int my_unlink(const char *path)
{
	path = path;
	return 0;
}

int my_rename(const char *old_name, const char *new_name)
{
	old_name = old_name;
	new_name = new_name;
	return 0;
}




//####################################################################################################################################################################################################
//-----------------------------------------------
//涓插彛鍒濆鍖�
// 娉㈢壒鐜� baud = LSPCLK/8/((BRR+1)
//            baud @LSPCLK = 37.5MHz (150 MHz SYSCLK)/4锛�
//           鍏充簬LSPCLK鐨勫垵濮嬪寲锛屽湪main鍑芥暟绯荤粺鍒濆鍖栧嚱鏁� InitSysCtrl  閲岀殑 InitPeripheralClocks 瀹炵幇 LSPCLK 4鍒嗛 SYSLCK
// 921600   8N1
// P13 妗嗗浘浠嬬粛SCI
// P22 1.2.10.1 SCI FIFO Description锛屼粙缁岶IFO浣跨敤
//-----------------------------------------------
void SCIB_Init()
{
	EALLOW;
    GpioCtrlRegs.GPAPUD.bit.GPIO18 = 0;    // Enable pull-up for GPIO18 (SCITXDB)
    GpioCtrlRegs.GPAPUD.bit.GPIO19 = 0;    // Enable pull-up for GPIO19 (SCIRXDB)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO19 = 3;  // Asynch input GPIO19 (SCIRXDB)
	GpioCtrlRegs.GPAMUX2.bit.GPIO18 = 2;   // Configure GPIO18 for SCITXDB operation
	GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 2;   // Configure GPIO19 for SCIRXDB operation

	EDIS;

	ScibRegs.SCICTL1.bit.SWRESET = 0;
	ScibRegs.SCICCR.all =0x0007;   // 1 stop bit,  No loopback
                                   // No parity,8 char bits,
                                   // async mode, idle-line protocol

	 // --- 娉㈢壒鐜囪缃紙鏍规嵁 LOSPCP 鍊煎姩鎬侀�夋嫨锛屼笌 SCIA 閫昏緫涓�鑷达級---
	    if (SysCtrlRegs.LOSPCP.all == 2)
	    {
	        // LSPCLK = SYSCLKOUT/3 = 50MHz (鍋囪 SYSCLKOUT=150MHz) 鎴栧叾浠栧��
	        // 姝ゅ淇濈暀 SCIA 鐨勬敞閲婂拰鏁板�硷紝鍙牴鎹疄闄呴渶姹傝皟鏁�
	        ScibRegs.SCIHBAUD = 0;
	        ScibRegs.SCILBAUD = 6;      // 921600
	    }
	    else if (SysCtrlRegs.LOSPCP.all == 0)   // 褰撳墠 LOSPCP = 0锛岃蛋姝ゅ垎鏀�
	    {
	        // LSPCLK = SYSCLKOUT = 150MHz
	        //褰� SCIHBAUD = 0       娉㈢壒鐜嘼ps
	                    //   SCILBAUD =   162--> 115200 ;
	                    //            =   72-->  256000
	                    //            =   37  -->500000
	                    //            =   24  -->750000
	                    //            =   12     1450000
	                    //                4   -->3750000 (楂橀�熶覆鍙ｆā鍧楁敮鎸侊紝璇﹁瀹㈡湇)
	        ScibRegs.SCIHBAUD = 0;
	        ScibRegs.SCILBAUD = 162;     // 瀵瑰簲娉㈢壒鐜囩害 1.45Mbps (鏍规嵁 SCIA 娉ㄩ噴)
	    }

	ScibRegs.SCICTL1.bit.SWRESET = 1;     // Relinquish SCI from Reset

	ScibRegs.SCIFFTX.bit.SCIRST=1;
	ScibRegs.SCIFFRX.bit.RXFFIL = 4;     //璁剧疆鎺ユ敹FIFO娣卞害
	ScibRegs.SCICTL1.bit.TXENA = 1;       //浣胯兘鍙戦��
	ScibRegs.SCICTL1.bit.RXENA = 1;       //浣胯兘鎺ユ敹

//	ScibRegs.SCICTL2.bit.TXINTENA =1;
//	ScibRegs.SCICTL2.bit.RXBKINTENA =1;
//  ScibRegs.SCIFFTX.bit.TXFFIENA = 0; //绂佹鍙戦�佷腑鏂娇鑳�

	//涓柇閰嶇疆姝ラ-----1
    ScibRegs.SCIFFTX.bit.SCIFFENA = 1;       //浣胯兘FIFO涓柇
//  濡傛灉閲囩敤涓柇鏂瑰紡锛屾墦寮�涓嬮潰鍑犱釜娉ㄩ噴
	ScibRegs.SCIFFRX.bit.RXFFIENA=1;

	EALLOW;
	PieVectTable.SCIRXINTB = &uartRxB_isr;    //涓柇閰嶇疆姝ラ-----2
	EDIS;
	PieCtrlRegs.PIEIER9.bit.INTx3 = 1;           //涓柇閰嶇疆姝ラ-----3
	IER |= M_INT9;						         //涓柇閰嶇疆姝ラ-----4

	// --- FIFO 澶嶄綅涓庝紶杈撴帶鍒� ---
	ScibRegs.SCIFFCT.all = 0x00;                // 娓呴櫎 FIFO 浼犺緭鎺у埗锛堢鐢ㄨ嚜鍔ㄦ尝鐗圭巼锛�
	ScibRegs.SCIFFTX.bit.TXFIFOXRESET = 1;      // 澶嶄綅鍙戦�� FIFO 鎸囬拡
	ScibRegs.SCIFFRX.bit.RXFIFORESET = 1;       // 澶嶄綅鎺ユ敹 FIFO 鎸囬拡

    //--- 娓呯┖鍙兘娈嬬暀鐨勮剰鏁版嵁锛堜笂鐢垫瘺鍒猴級---
    volatile Uint16 dummy;
    while (ScibRegs.SCIFFRX.bit.RXFFST != 0) {
        dummy = ScibRegs.SCIRXBUF.all;
    }
}

//#################################################
//-----------------------------------------------
//鍙戦�佷竴涓瓧鑺�/瀛楃
//-----------------------------------------------
void scib_xmit(unsigned int data)
{
    /*
     * SCIB已经启用16级FIFO。
     * TXFFST达到16表示发送FIFO已满。
     */
    while (ScibRegs.SCIFFTX.bit.TXFFST >= 16U)
    {
    }

    ScibRegs.SCITXBUF = data & 0x00FFU;
}

void Scib_msg(char *msg)
{
    Uint16 len = 0;
    Uint16 i = 0;
    while(msg[len] != '\0'){
        len++;
    }
    for(i = 0; i < len; i++)
    {
        // 浣跨敤鎮ㄤ箣鍓嶅畾涔夌殑涓嶅甫瓒呮椂鐨勫彂閫佸嚱鏁�
        while (ScibRegs.SCICTL2.bit.TXRDY == 0) {}
        ScibRegs.SCITXBUF = msg[i];
    }

    }

char SCIBrevData[UartRxLEN]={0};  //鎺ユ敹鏁扮粍
Uint16 SCIBrevCnt=0;               //鎺ユ敹璁℃暟
Uint16 dataRdCnt=0;                //璇诲彇鏁扮粍璁℃暟
extern volatile Uint16 upload_enable;
extern volatile Uint16 upload_divider;

//#################################################
//485鎺ユ敹缂撳瓨澶勭悊鍑芥暟
//娴嬭瘯鍑芥暟锛屽悎娉曡寖鍥翠负 0--0x0f
//-----------------------------------------------

void SCIB_485RxFIFO(void)
{
	//鏁扮爜绠￠珮浣嶏紝鏄剧ず1涓瓧鑺傜殑鏁版嵁
	while( dataRdCnt != SCIBrevCnt)
	{
		//鍒ゆ柇鏄惁鍐欏叆涓� 0--0X0F
		if((SCIBrevData[dataRdCnt]>=0) && (SCIBrevData[dataRdCnt]<=0x0f))
		{
			TM1650_Send(DIG4,SEG7Table[SCIBrevData[dataRdCnt]]);
		}
		dataRdCnt=(++dataRdCnt)%(UartRxLEN);
	 }
}



//鍜屾牎楠岋紱 娉ㄦ剰杩斿洖鏄�8bit鏁�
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

// 杈呭姪鍑芥暟锛氫互鍗佸叚杩涘埗鏍煎紡鍙戦�佷竴涓瓧鑺傦紙渚嬪 0xF0 鍙戦�� 'F','0'锛�
void sendHex(Uint16 byte)
{
    Uint16 high = (byte >> 4) & 0xF;
    Uint16 low = byte & 0xF;
    scib_xmit((high < 10) ? ('0' + high) : ('A' + high - 10));
    scib_xmit((low < 10) ? ('0' + low) : ('A' + low - 10));
}

//#################################################
// 澶勭悊鏃嬪彉鏁版嵁
// 4涓瓧鑺�: AA甯уご 0xLL 0xHH 鍜屾牎楠�
//-----------------------------------------------

// CRC16-IBM 鏍囧噯锛屽椤瑰紡 0x8005锛屽垵濮嬪�� 0x0000
Uint16 calcCRC16(unsigned char *data, Uint16 len)
{
    Uint16 crc = 0;
    Uint16 i, j;
    for (i = 0; i < len; i++) {
        crc ^= (Uint16)data[i] << 8;
        for (j = 0; j < 8; j++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x8005;
            else
                crc <<= 1;
        }
    }
    return crc;
}
Uint16 sumCode;
extern char MotorDir;   // 0:鍋滄, 1:杩愯
extern char speedSorce;
Uint16 controlMode = 0;     // 0:閫熷害妯″紡, 1:杞煩妯″紡, 2:鍋滄満锛堢敱妯″紡鎸囦护鎺у埗锛�
void SCIB_485Res(void)
{
    static ParseState state = WAIT_HEADER;
    static unsigned char frame_buf[4];
    static unsigned char frame_len;

    while (dataRdCnt != SCIBrevCnt)
    {
        Uint16 idx = dataRdCnt;
        unsigned char curByte = SCIBrevData[idx];
        dataRdCnt = (dataRdCnt + 1) & (UartRxLEN - 1);

        switch (state)
        {
            case WAIT_HEADER:
                if (curByte == 0xAA) {
                    frame_buf[0] = curByte;
                    state = WAIT_SPEED_DATA;
                    frame_len = 1;
                }
                else if (curByte == 0xBB) {
                    frame_buf[0] = curByte;
                    state = WAIT_SPEED_DATA;
                    frame_len = 1;
                }
                else if (curByte == 0xCC) {
                    frame_buf[0] = curByte;
                    state = WAIT_MODE_DATA;
                    frame_len = 1;
                }
                else if (curByte == 0xDD) {
                    frame_buf[0] = curByte;
                    state = WAIT_UPLOAD_CTRL;
                    frame_len = 1;
                }
                else if (curByte == 0xDE) {
                    frame_buf[0] = curByte;
                    state = WAIT_UPLOAD_SPEED;
                    frame_len = 1;
                }
                break;

            case WAIT_SPEED_DATA:
                frame_buf[frame_len++] = curByte;
                if (frame_len == 3) state = WAIT_CHECKSUM;
                break;

            case WAIT_MODE_DATA:
            case WAIT_UPLOAD_CTRL:
                frame_buf[frame_len++] = curByte;
                if (frame_len == 2) state = WAIT_CHECKSUM;
                break;

            case WAIT_UPLOAD_SPEED:
                frame_buf[frame_len++] = curByte;
                if (frame_len == 3) state = WAIT_CHECKSUM;
                break;

            case WAIT_CHECKSUM:
            {
                unsigned char calcSum;
                if (frame_buf[0] == 0xAA) {
                    calcSum = (frame_buf[0] + frame_buf[1] + frame_buf[2]) & 0xFF;
                    if (calcSum == curByte) {
                        int16 cmd;
                        if(controlMode == 0x02) {
                            state = WAIT_HEADER;
                            break;
                        }
                        cmd = (int16)((Uint16)(frame_buf[2] << 8) | (Uint16)frame_buf[1]);
                        if(controlMode == 0){
                            SpeedCmd = cmd;
                        } else {
                            TorqueCmd = cmd;
                        }
                        speedSorce = 2;
                        MotorDir = 1;
                    }

                }
                else if (frame_buf[0] == 0xBB) {
                    calcSum = (frame_buf[0] + frame_buf[1] + frame_buf[2]) & 0xFF;
                    if (calcSum == curByte) {
                        if(controlMode != 0x02) {
                            FlowCmd = (int16)((Uint16)(frame_buf[2] << 8) | (Uint16)frame_buf[1]);
                            speedSorce = 2;
                            MotorDir = 1;
                        }
                    }
                }
                else if (frame_buf[0] == 0xCC) {
                    calcSum = (frame_buf[0] + frame_buf[1]) & 0xFF;
                    if (calcSum == curByte) {
                        controlMode = frame_buf[1];
                        if(controlMode == 0x00) TorqueCmd = 0;
                        else if(controlMode == 0x01) SpeedCmd = 0;
                        if (frame_buf[1] == 0x02) {
                            MotorDir = 0;
                            speedSorce = 0;
                            SpeedCmd = 0;
                            TorqueCmd = 0;
                            FlowCmd = 0;
                        } else {
                            speedSorce = 2;
                        }
                    }
                }
                else if (frame_buf[0] == 0xDD) {
                    calcSum = (frame_buf[0] + frame_buf[1]) & 0xFF;
                    if (calcSum == curByte) {
                        upload_enable = (frame_buf[1] == 0x01) ? 1 : 0;
                    }
                }
                else if (frame_buf[0] == 0xDE) {
                    calcSum = (frame_buf[0] + frame_buf[1] + frame_buf[2]) & 0xFF;
                    if (calcSum == curByte) {
                        Uint16 new_div = (frame_buf[1] << 8) | frame_buf[2];
                        if (new_div > 0) {
                            upload_divider = new_div;
                        }
                    }
                }
                state = WAIT_HEADER;
                break;
            }
            default:
                state = WAIT_HEADER;
                break;
        }
    }
}

//void SCIB_485Res(void)//璋冭瘯鐗堟湰
//{
//    while (dataRdCnt != SCIBrevCnt)
//    {
//        Uint16 idx = dataRdCnt;
//        Uint16 curByte = SCIBrevData[idx] & 0xFF;
//
//        if (curByte == 0xAA)
//        {
//            Uint16 remaining = (SCIBrevCnt - idx + UartRxLEN) % UartRxLEN;
//            if (remaining < 4) break;
//
//            Uint16 b1 = SCIBrevData[(idx + 1) % UartRxLEN] & 0xFF;
//            Uint16 b2 = SCIBrevData[(idx + 2) % UartRxLEN] & 0xFF;
//            Uint16 b3 = SCIBrevData[(idx + 3) % UartRxLEN] & 0xFF;
//
//            // ========== 璋冭瘯杈撳嚭锛氭墦鍗版帴鏀跺埌鐨勫師濮嬫暟鎹� ==========
//            scib_msg("RX: ");
//            sendHex(curByte); scib_xmit(' ');
//            sendHex(b1); scib_xmit(' ');
//            sendHex(b2); scib_xmit(' ');
//            sendHex(b3); scib_msg("\r\n");
//
//            // 鎵嬪姩璁＄畻鏍￠獙鍜岋紙绱姞鍚庡彇浣�8浣嶏級
//            Uint16 calcSum = (curByte + b1 + b2) & 0xFF;
//
//            // 鎵撳嵃璁＄畻鐨勬牎楠屽拰涓庢帴鏀剁殑鏍￠獙瀛楄妭
//            scib_msg("calcSum=");
//            sendHex(calcSum);
//            scib_msg(" recvSum=");
//            sendHex(b3);
//            scib_msg("\r\n");
//            // ========== 璋冭瘯杈撳嚭缁撴潫 ==========
//
//            if (calcSum == b3)   // 鏍￠獙閫氳繃
//            {
//                SpeedCmd = (b2 << 8) | b1;   // 缁勫悎閫熷害鍊�
//
//                // 鏁扮爜绠℃樉绀�
//                TM1650_Send(DIG4, SEG7Table[SpeedCmd / 1000]);
//                TM1650_Send(DIG3, SEG7Table[(SpeedCmd / 100) % 10]);
//                TM1650_Send(DIG2, SEG7Table[(SpeedCmd / 10) % 10]);
//                TM1650_Send(DIG1, SEG7Table[SpeedCmd % 10]);
//
//                dataRdCnt = (idx + 4) % UartRxLEN;   // 璺宠繃宸插鐞嗗抚
//            }
//            else
//            {
//                dataRdCnt = (idx + 1) % UartRxLEN;   // 鏍￠獙澶辫触锛屽悗绉�
//            }
//        }
//        else
//        {
//            dataRdCnt = (idx + 1) % UartRxLEN;       // 闈炲抚澶达紝鍚庣Щ
//        }
//    }
//}
//#################################################
//浣胯兘涓�娆′覆鍙ｆ帴鏀跺嚱鏁�
//鎺ユ敹鐩村埌婊′簡FIFO璁剧疆鐨勬繁搴�
//-----------------------------------------------
void enSCIBRevOnce(void)
{
	if(ScibRegs.SCIFFRX.bit.RXFFST >= 5 )   //鍒ゆ柇FIFO娣卞害
	{
        SCIBrevCnt = 0;
        dataRdCnt = 0;

        //璇诲彇FIFO涓殑鏁版嵁
        while(ScibRegs.SCIFFRX.bit.RXFFST)
        {
            SCIBrevData[SCIBrevCnt] = ScibRegs.SCIRXBUF.all;//浠庢帴鏀跺瘎瀛樺櫒涓彇鍑烘暟鎹�
            SCIBrevCnt++;       //鎺ユ敹鏁伴噺澧炲姞
        }
        //if(SCIBrevCnt>=4)
        if(SCIBrevCnt>=5)
        {
            for(;dataRdCnt < UartRxLEN;)
            {
                //鍒ゆ柇甯уご
                if(SCIBrevData[dataRdCnt] == 0xAA)
                {
                    //鍜屾牎楠岃绠�
                    sumCode = SUMcheck(&SCIBrevData[dataRdCnt],4);//3
                    sumCode &=0xff;

                    if( sumCode == (char)SCIBrevData[dataRdCnt+4])//3  鍒ゆ柇鏍￠獙鏄惁姝ｇ‘
                    {

                        SpeedCmd = SCIBrevData[dataRdCnt+1];
                        SpeedCmd <<= 8;
                        SpeedCmd += SCIBrevData[dataRdCnt+2];
                        SpeedCmd<<=8;
                        SpeedCmd += SCIBrevData[dataRdCnt+3];

                        break;
                    }
                    else
                    {
                        dataRdCnt++;

                    }

                }
                else
                    dataRdCnt++;
            }
        }

    }

}


//#################################################
//涓插彛鎺ユ敹涓柇鍑芥暟
//閲囩敤FIFO鏈哄埗锛堢紦瀛橈級
//-----------------------------------------------
interrupt void uartRxB_isr(void)
{
    //Uint16 revData[SCI_FIFO_LEN];  //鎺ユ敹鏁扮粍
    //Uint16 revCnt=0;               //鎺ユ敹璁�
    Uint16 rxData;


	while(ScibRegs.SCIFFRX.bit.RXFFST != 0)
	{
	    rxData = ScibRegs.SCIRXBUF.all & 0xFF;
	    SCIBrevData[SCIBrevCnt] = rxData;
	    //SCIBrevCnt++;       //鎺ユ敹鏁伴噺澧炲姞
	    if(++SCIBrevCnt >= UartRxLEN)
	       SCIBrevCnt = 0;
	    //scib_xmit(rxData);//灏嗘帴鏀跺埌鐨勬暟鎹師灏佷笉鍔ㄥ彂閫佸洖涓插彛鍔╂墜锛岃繘琛屾敹鍙戞祴璇�
	}

	if(ScibRegs.SCIFFRX.bit.RXFFOVF == 1)//鎺ユ敹FIFO婧㈠嚭
	{
	    ScibRegs.SCIFFRX.bit.RXFFOVRCLR = 1;
	    ScibRegs.SCIFFRX.bit.RXFIFORESET = 0;  //Write 0 to reset the FIFO pointer to zero, and hold in reset.
	    ScibRegs.SCIFFRX.bit.RXFIFORESET = 1 ; //Re-enable receive FIFO operation
	}
	 ScibRegs.SCIFFRX.bit.RXFFINTCLR = 1;
	    // 4. 搴旂瓟 PIE 鎺у埗鍣紙蹇呴』鏈�鍚庢墽琛岋級
	 PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

}








