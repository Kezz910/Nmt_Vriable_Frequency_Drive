#ifndef UART_H
#define UART_H

#define FCY 30000000UL
#include <libpic30.h>
#include <stdint.h>

#define MAX        6       
#define BUF_LENGTH 64       


extern volatile int16_t speed_six[MAX];   
extern volatile uint8_t speed_number;     
extern volatile uint8_t flag_run;         
extern volatile uint8_t flag_stop;        
extern volatile uint32_t time_ms; 

extern volatile float kp_far;
extern volatile float ki_far;
extern volatile float kp_near;
extern volatile float ki_near;

extern volatile uint8_t g_repeat_mode;

extern volatile uint8_t g_datalog_enable;


void UART1_Init(uint32_t baud);


void UART2_Init(uint32_t baud);


void UART1_TASK(void);
void UART2_TASK(void);


void UART_BYTE(uint8_t b);
void UART_STRING(const char *s);
void UART_ENDING(void);

void UART_SEND_RPM(int16_t rpm);
void UART_SEND_SET(int16_t set_rpm);
void UART_SEND_VOLTAGE(uint16_t voltage);
void UART_SEND_HZ(uint16_t fre);
void UART_SEND_WAVE(int16_t rpm, int16_t set_rpm);
void UART_SEND_GAUGE(int16_t rpm);


void UART2_BYTE(uint8_t b);
void UART2_STRING(const char *s);
void UART2_SEND_WAVE(int16_t rpm, int16_t set_rpm);
void UART2_SEND_DONE(void);



#endif
