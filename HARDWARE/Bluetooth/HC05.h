#ifndef __HC05_H
#define __HC05_H

extern char RxData[100];
extern uint8_t ly_signal;
extern uint8_t Last_ly_signal;
extern uint8_t RxSTA;


void HC05_Init(void);
void HC05_EnterAT(void);
void HC05_ExitAT(void);
void HC05_SendString(char *Buf);
//void HC05_GetData(char *Buf);
void HC05_GethexData(void);
void clearString(char *ch);


#endif
