#ifndef  __PRINTF_UART_H
#define  __PRINTF_UART_H

#include <stdio.h>
#include <file.h>

#define LSPCLK_FREQ  150000000UL   // LOSPCP=0 鏃� LSPCLK 棰戠巼
#define SCIBaudRate    115200UL
#define TIMEROUTSCI    ( (LSPCLK_FREQ * 10 / SCIBaudRate) / 5 + 1000 )//浼扮畻鐨勭瓑寰呰秴鏃舵椂闂达紝璇锋牴鎹疄闄呬慨鏀�

#define SCI_FIFO_LEN  16 //瀹氫箟DSP涓插彛FIFO娣卞害锛屾渶澶�16绾ф繁搴︼紝 1-16

#define UartRxLEN   128 //20  //鎺ユ敹缂撳瓨闀垮害
#define UartTxLEN 20   //鍙戦�佺紦瀛橀暱搴�



typedef struct Uart_Type{
	union
	  {
	    Uint16 All;
	    struct{
	            Uint16  UartRevFlag           :1;  //鎺ユ敹鍒版暟鎹爣蹇�
	            Uint16  rFifoDataflag          :1;  //鎺ユ敹鍐呭瓨闈炵┖
	    		}Status_Bits;
	  	}Mark_Para;
	char rxData[UartRxLEN];				 //鎺ユ敹缂撳瓨
	Uint16 rxReadIndex;                         //鎺ユ敹FIFO鍐欏叆绱㈠紩
	Uint16 rxWriteIndex;                        //鎺ユ敹FIFO璇诲嚭绱㈠紩
}
Uart_Msg; 

typedef enum {
    WAIT_HEADER,
    WAIT_SPEED_DATA,
    WAIT_MODE_DATA,
    WAIT_UPLOAD_CTRL,     // 0xDD 鍚仠
    WAIT_UPLOAD_SPEED,    // 0xDE 璁剧疆棰戠巼
    WAIT_CHECKSUM
} ParseState;

extern Uart_Msg SCI_Msg;

//--------------------------------------------------------------------
void handleRxFIFO(void);
void SCI_Init(void);
void SCIC_Init(void);
void scia_xmit(int a);
void scic_xmit(int a);
void HexPrintf(int d);
void sciPutString(char Enter1,char *s, char Enter2);

void SCIB_Init(void);
void SCIB_485RxFIFO(void);
void scib_xmit(unsigned int data);
void Scib_msg(char *msg);
void sendHex(Uint16 byte);
void SCIB_485Res(void);
void enSCIBRevOnce(void);
char SUMcheck(char *dataBuf,Uint16 len);
Uint16 calcCRC16(unsigned char *data, Uint16 len);

extern  Uint32 resCode;
extern  int16 SpeedCmd;
extern  int16 TorqueCmd;
extern  int16 FlowCmd;

void open_uart_debug (void);
int printf(const char* str, ...); 


//---------------------------------------------------------------------
int my_open(const char *path, unsigned flags, int fno);
int my_close(int fno);
int my_read(int fno, char *buffer, unsigned count);
int my_write(int fno, const char *buffer, unsigned count);
off_t my_lseek(int fno, off_t offset, int origin);
int my_unlink(const char *path);
int my_rename(const char *old_name, const char *new_name);


#endif//  __PRINTF_UART_H


