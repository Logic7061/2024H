#include  "ti_msp_dl_config.h"
#include <string.h>

#define Direction 1
extern volatile bool ADC_flag;
extern volatile uint16_t ADC_val;

typedef struct {
    unsigned short Analog_value[8];       // 原始模拟量值
    unsigned short Normal_value[8];       // 归一化后的值
    unsigned short Calibrated_white[8];   // 白校准基准值
    unsigned short Calibrated_black[8];   // 黑校准基准值
    unsigned short Gray_white[8];         // 白平衡灰度值
    unsigned short Gray_black[8];         // 黑平衡灰度值
    double Normal_factor[8];              // 归一化系数
    double bits;                          // ADC分辨率对应位数
    unsigned char Digtal;                 // 数字输出状态
    unsigned char Time_out;               // 超时标志
    unsigned char Tick;                   // 时基计数器
    unsigned char ok;                     // 传感器就绪标志
} No_MCU_Sensor;



void Switch_Address_0(uint8_t val);
void Switch_Address_1(uint8_t val);
void Switch_Address_2(uint8_t val);

unsigned short Get_adc_of_user(void);
void Get_Analog_value(unsigned short *result);
void convertAnalogToDigital(unsigned short *adc_value,unsigned short *Gray_white,unsigned short *Gray_black,unsigned char *Digital);
void normalizeAnalogValues(unsigned short *adc_value,double *Normal_factor,unsigned short *Calibrated_black,unsigned short *result,double bits);
void No_MCU_Ganv_Sensor_Init_Frist(No_MCU_Sensor*sensor);
void No_MCU_Ganv_Sensor_Init(No_MCU_Sensor*sensor,unsigned short *Calibrated_white,unsigned short *Calibrated_black);
void No_Mcu_Ganv_Sensor_Task_Without_tick(No_MCU_Sensor*sensor);
void No_Mcu_Ganv_Sensor_Task_With_tick(No_MCU_Sensor*sensor);
void Task_tick(No_MCU_Sensor*sensor);
unsigned char Get_Digtal_For_User(No_MCU_Sensor*sensor);
unsigned char Get_Normalize_For_User(No_MCU_Sensor*sensor,unsigned short* result);
unsigned char Get_Anolog_Value(No_MCU_Sensor*sensor,unsigned short *result);

