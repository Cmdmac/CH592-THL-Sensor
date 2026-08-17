#include "CH59x_common.h"

void USB_Log(const char *format, ...);           // 声明日志函数
UINT8 SendUSBData(UINT8 *p_send_dat, UINT16 send_len); // 声明发送函数
void InitUSBDevice(void);
void InitUSBDevPara(void);
void DebugInit( void );
void USB_IRQProcessHandler();
