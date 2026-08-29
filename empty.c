/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "motor.h"
#include "track.h"
#include "wit.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

int fputc(int _c, FILE *_fp) __attribute__ ((weak));
int fputs(const char *restrict s, FILE *restrict stream) __attribute__ ((weak));
int puts(const char *_ptr) __attribute__ ((weak));

int fputc(int _c, FILE *_fp) {
  DL_UART_Main_transmitDataBlocking(UART_0_INST, _c);
  return _c;
}

int fputs(const char *restrict s, FILE *restrict stream) {
  uint16_t i, len;
  len = strlen(s);
  for (i = 0; i < len; i++) {
    DL_UART_Main_transmitDataBlocking(UART_0_INST, s[i]);
  }
  return len;
}

int puts(const char *_ptr) {
  int cnt = fputs(_ptr, stdout);
  cnt += fputs("\n", stdout);
  return cnt;
}     

void delay_ms(uint16_t ms)
{
	while(ms--)
		delay_cycles(CPUCLK_FREQ/1000);
}

void beep_and_light(void)
{
    DL_GPIO_clearPins(LEDS_LED_SHOW_PORT,LEDS_LED_SHOW_PIN);
    DL_GPIO_clearPins(BEE_PORT,BEE_beep_PIN);
    DL_TimerG_startCounter(TIMER_0_INST);
}

typedef struct {
    float kp;
    float ki;
    float kd;
    float error;
    float last_error;
    float integral;
    float output;
    float max_output;
} PID_t;

// PID初始化函数
void PID_Init(PID_t *pid, float kp, float ki, float kd, float max_out) {
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->output = 0;
    pid->max_output = max_out;
}


void PID_Angle_Update(PID_t* pid, float target, float measured) {
    pid->error = (target+180) - (measured+180);
    pid->integral += pid->error;

    float derivative = pid->error - pid->last_error;

    pid->output = pid->kp * pid->error +
                  pid->ki * pid->integral +
                  pid->kd * derivative;

    // 限制输出范围
    if (pid->output > pid->max_output) pid->output = pid->max_output;
    if (pid->output < -pid->max_output) pid->output = -pid->max_output;

    pid->last_error = pid->error;
}

void Yaw_Control_Task(PID_t *pid, float target_yaw, float current_yaw,float st_speed) {
    float base_pwm = st_speed;    // 差速基础速度
    float max_pwm = 80.0f;

    PID_Angle_Update(pid, target_yaw, current_yaw);

    float pwm_L = base_pwm - pid->output;
    float pwm_R = base_pwm + pid->output;

    // PWM限幅处理
    if(pwm_L > max_pwm) pwm_L = max_pwm;
    if(pwm_L < 10)       pwm_L = 10;
    if(pwm_R > max_pwm) pwm_R = max_pwm;
    if(pwm_R < 10)       pwm_R = 10;

    motorL_ctrl(pwm_L);
    motorR_ctrl(pwm_R);
}

uint8_t mode_light = 0 , mode = 0 , startflag = 0,track_flag = 0 ,count = 10,count_flag = 0;
uint32_t rxdata ,txdata,s;


uint16_t white[8] = {763,2318,2522,2125,1750,1428,1534,2227};
uint16_t black[8] = {171,833,1042,790,581,477,432,767};


volatile bool ADC_flag;
volatile uint16_t ADC_val;

float yaw_start,target1,target2,yaw0;
unsigned short Anolog[8]={0};
unsigned short Normal[8]={0};
unsigned char Digtal;
No_MCU_Sensor sensor;
PID_t pid_car;

float yaw_target, yaw_now,track_error;

// 假设你已正确配置这8个引脚为输入模式，示例为 GPIO0 ~ GPIO7

// 封装函数：返回一个8位数据，每一位表示一个传感器状态
/*
unsigned char Read_Grayscale_Digital(void)
{
    unsigned char Digtal = 0;

    Digtal |= (DL_GPIO_readPins(yabo_x1_PORT,yabo_x1_PIN) ? 1 : 0) << 0;  // 最低位
    Digtal |= (DL_GPIO_readPins(yabo_x2_PORT,yabo_x2_PIN) ? 1 : 0) << 1;
    Digtal |= (DL_GPIO_readPins(yabo_x3_PORT,yabo_x3_PIN) ? 1 : 0) << 2;
    Digtal |= (DL_GPIO_readPins(yabo_x4_PORT,yabo_x4_PIN) ? 1 : 0) << 3;
    Digtal |= (DL_GPIO_readPins(yabo_x5_PORT,yabo_x5_PIN) ? 1 : 0) << 4;
    Digtal |= (DL_GPIO_readPins(yabo_x6_PORT,yabo_x6_PIN) ? 1 : 0) << 5;
    Digtal |= (DL_GPIO_readPins(yabo_x7_PORT,yabo_x7_PIN) ? 1 : 0) << 6;
    Digtal |= (DL_GPIO_readPins(yabo_x8_PORT,yabo_x8_PIN) ? 1 : 0) << 7;  // 最高位

    return Digtal;
}*/

void start_scan(void)
{
 if (DL_GPIO_readPins(KEY_S1_PORT, KEY_S1_PIN))
     {
         delay_ms(8);
         if (DL_GPIO_readPins(KEY_S1_PORT, KEY_S1_PIN))
       {
         startflag = 1;
         while (DL_GPIO_readPins(KEY_S1_PORT, KEY_S1_PIN));
       }
    }
}

 //权重表，反映每个传感器在路径中的位置
const int8_t weight_table[8] = { -15, -10, -5, 0,0 , 5, 10, 15 };

// 返回偏差值 offset，范围 [-15 ~ +15]
int Get_Digital_Offset(unsigned char Digtal)
{
    int active_count = 0;
    int weighted_sum = 0;

    for (int i = 0; i < 8; i++) {
        if (((Digtal>>i)&0x01) == 0) { // 0 表示检测到黑线
            weighted_sum += weight_table[i];
            active_count++;
        }
    }
    return weighted_sum / active_count;
}

void Digital_Line_Track_Task()
{

    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
    Digtal = Get_Digtal_For_User(&sensor);
    int offset = Get_Digital_Offset(Digtal);  // 偏差范围 [-15, 15]

    yaw_now = wit_data.yaw;                 // 当前角度
    float base_yaw = yaw_now ; 
    float yaw_target = base_yaw - offset * 1.0f; // 映射为目标角度，比例因子 1.0 可调

    Yaw_Control_Task(&pid_car, yaw_target, yaw_now,20);
    delay_ms(1);
}

void Digital_Line_Track_Task_1()
{
    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
    Digtal = Get_Digtal_For_User(&sensor);
    int offset = Get_Digital_Offset(Digtal);  // 偏差范围 [-15, 15]

    yaw_now = wit_data.yaw;                 // 当前角度
    float base_yaw = yaw_now ; 
    float yaw_target = base_yaw - offset * 1.0f; // 映射为目标角度，比例因子 1.0 可调

    Yaw_Control_Task(&pid_car, yaw_target, yaw_now,20);
    delay_ms(1);
}


/*
float Get_Analog_Offset(unsigned short *Normal)
{
    float offset_sum = 0.0f;
    float weight_sum = 0.0f;

    for (int i = 0; i < 8; i++) {
        // 将 Normal[i] 归一化到 0.0 ~ 1.0，黑为1，白为0
        float normalized = 1.0f - (Normal[i] / 4095.0f);  // 黑线=1，白=0

        float weight = i - 3.5f;  // 权重 [-3.5 ~ 3.5]
        offset_sum += normalized * weight;
        weight_sum += normalized;
    }
    return offset_sum / weight_sum;  // 输出偏差 [-3.5, 3.5]
}

float Get_Target_Yaw_From_Analog(float offset, float yaw_now)
{
    float max_angle = 15.0f;
    float yaw_offset = (offset / 3.5f) * max_angle;

    float yaw_target = yaw_now - yaw_offset;

    return yaw_target;
}

void Analog_Line_Track_Task(void)
{ 
    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
    Get_Normalize_For_User(&sensor,Normal);
    Digtal = Get_Digtal_For_User(&sensor);
    float offset = Get_Analog_Offset(Normal);
    yaw_now = wit_data.yaw;
    float yaw_target = Get_Target_Yaw_From_Analog(offset, yaw_now);
    Yaw_Control_Task(&pid_car,yaw_target,yaw_now,25);
    delay_ms(1);
}
*/
void turn_right(uint16_t ms)
{
    motorL_ctrl(30);
    motorR_ctrl(-30);
    delay_ms(ms);
}

void turn_left(uint16_t ms)
{
    motorL_ctrl(-30);
    motorR_ctrl(30);
    delay_ms(ms);
}
/*
void wit_turn_right(float angle)
{
   float yaw0 = wit_data.yaw + 180; 
   float now = 1000;
   while(yaw0 - now < angle) 
   {
    now = wit_data.yaw + 180 ;
    motorLF_ctrl(40);
    motorLB_ctrl(40);
    motorRF_ctrl(-40);
    motorRB_ctrl(-40);
   }
   move_stop();
}

void wit_turn_left(float angle)
{
   float yaw0 = wit_data.yaw + 180; 
   float now = -1000;
   while(now - yaw0 < angle)
   {
    now = wit_data.yaw + 180;
    motorLF_ctrl(-40);
    motorLB_ctrl(-40);
    motorRF_ctrl(40);
    motorRB_ctrl(40);
   }
   move_stop();
}
*/
void wit_turn_right(float angle)
{
    float yaw_start = wit_data.yaw;
    float yaw_now, yaw_diff;

    while (1)
    {
        yaw_now = wit_data.yaw;
        yaw_diff = yaw_now - yaw_start;

        if (yaw_diff > 180) yaw_diff -= 360;
        if (yaw_diff < -180) yaw_diff += 360;

        if (yaw_diff <= -angle) break;  // 右转：yaw_diff是负数

        // 右转运动：左轮前进，右轮后退
        motorL_ctrl(30);
        motorR_ctrl(-30);
    }

    motorL_ctrl(-15);
    motorR_ctrl(15);
    delay_ms(50);
    move_stop();
}

void wit_turn_left(float angle)
{
    float yaw_start = wit_data.yaw;
    float yaw_now, yaw_diff;

    while (1)
    {
        yaw_now = wit_data.yaw;
        yaw_diff = yaw_now - yaw_start;

        if (yaw_diff > 180) yaw_diff -= 360;
        if (yaw_diff < -180) yaw_diff += 360;

        if (yaw_diff >= angle) break;  // 左转：yaw_diff是正数

        // 左转运动：左轮后退，右轮前进
        motorL_ctrl(-30);
        motorR_ctrl(30);
    }

    motorL_ctrl(15);
    motorR_ctrl(-15);
    delay_ms(50);
    move_stop();
}


void move_ahead_encoder(uint32_t set,float speed)
{
    count_flag = 1;
    float yaw0 = wit_data.yaw;
    while (set > s)
    {
        yaw_now = wit_data.yaw;
        Yaw_Control_Task(&pid_car,yaw0,yaw_now,30);
    }
    move_stop();
    count_flag = 0;
    s =0 ;
}

int main(void)
{
    /*初始化*/
    SYSCFG_DL_init();
    DL_GPIO_setPins(LEDS_LED_SHOW_PORT,LEDS_LED_SHOW_PIN);
    DL_GPIO_setPins(BEE_PORT,BEE_beep_PIN);

    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);

    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(encoder_INT_IRQN);

    NVIC_EnableIRQ(ADC_track_INST_INT_IRQN);
    DL_TimerA_startCounter(PWM_0_INST);

    WIT_Init();
    delay_ms(3000);  // 上电后等待5秒
    DL_GPIO_clearPins(LEDS_LED_SHOW_PORT,LEDS_LED_SHOW_PIN);
    DL_TimerG_startCounter(TIMER_0_INST);
    track_flag = 0;
    int i = 0;
    //No_MCU_Ganv_Sensor_Init_Frist(&sensor);
    No_MCU_Ganv_Sensor_Init(&sensor,white,black);
    while (1) {
            //printf("Yaw:%.2f\r\n",  wit_data.yaw);
        //printf("Pitch:%.2f Roll:%.2f Yaw:%.2f\r\n", wit_data.pitch, wit_data.roll, wit_data.yaw);
        //printf("Gx:%.d Gy:%d Gz:%d\r\n", wit_data.gx, wit_data.gy, wit_data.gz);
        //No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
        //Digtal=Get_Digtal_For_User(&sensor);
		//printf("Digtal %d-%d-%d-%d-%d-%d-%d-%d\r\n",(Digtal>>0)&0x01,(Digtal>>1)&0x01,(Digtal>>2)&0x01,(Digtal>>3)&0x01,(Digtal>>4)&0x01,(Digtal>>5)&0x01,(Digtal>>6)&0x01,(Digtal>>7)&0x01);
      //Get_Anolog_Value(&sensor,Anolog);
      //printf("Anolog %d,%d,%d,%d,%d,%d,%d,%d\r\n",Anolog[0],Anolog[1],Anolog[2],Anolog[3],Anolog[4],Anolog[5],Anolog[6],Anolog[7]);
        if (DL_GPIO_readPins(KEY_S2_PORT, KEY_S2_PIN)==0)
        {
            delay_ms(8);
            if (DL_GPIO_readPins(KEY_S2_PORT, KEY_S2_PIN)==0)
            {
                mode = (mode + 1) % 6;
                mode_light = (mode_light + 1) % 6;
                while (DL_GPIO_readPins(KEY_S2_PORT, KEY_S2_PIN)==0);
            }
        }

        switch (mode_light) 
        {
        case 0:
            DL_GPIO_clearPins(LEDS_LED_B_PORT, LEDS_LED_B_PIN);
            DL_GPIO_clearPins(LEDS_PIN_R_PORT, LEDS_PIN_R_PIN);
            DL_GPIO_clearPins(LEDS_PIN_G_PORT, LEDS_PIN_G_PIN);
            break;
        case 1: 
            DL_GPIO_clearPins(LEDS_LED_B_PORT, LEDS_LED_B_PIN);
            DL_GPIO_setPins(LEDS_PIN_R_PORT, LEDS_PIN_R_PIN);
            DL_GPIO_clearPins(LEDS_PIN_G_PORT, LEDS_PIN_G_PIN);
            break;
        case 2: 
            DL_GPIO_clearPins(LEDS_LED_B_PORT, LEDS_LED_B_PIN);
            DL_GPIO_setPins(LEDS_PIN_R_PORT, LEDS_PIN_R_PIN);
            DL_GPIO_setPins(LEDS_PIN_G_PORT, LEDS_PIN_G_PIN);
            break;
        case 3:
            DL_GPIO_setPins(LEDS_LED_B_PORT, LEDS_LED_B_PIN);
            DL_GPIO_clearPins(LEDS_PIN_R_PORT, LEDS_PIN_R_PIN);
            DL_GPIO_clearPins(LEDS_PIN_G_PORT, LEDS_PIN_G_PIN);
            break; 
        case 4: 
            DL_GPIO_clearPins(LEDS_LED_B_PORT, LEDS_LED_B_PIN);
            DL_GPIO_clearPins(LEDS_PIN_R_PORT, LEDS_PIN_R_PIN);
            DL_GPIO_setPins(LEDS_PIN_G_PORT, LEDS_PIN_G_PIN);
            break;
        case 5: 
            DL_GPIO_setPins(LEDS_LED_B_PORT, LEDS_LED_B_PIN);
            DL_GPIO_setPins(LEDS_PIN_R_PORT, LEDS_PIN_R_PIN);
            DL_GPIO_setPins(LEDS_PIN_G_PORT, LEDS_PIN_G_PIN);
            break;
        }

        switch (mode) 
        {
         case 1: {
         start_scan();
         if (startflag == 1)
        {
            PID_Init(&pid_car, 1,0.0 , 0.1, 100);
            yaw_target = wit_data.yaw;
            while(startflag == 1)
         {
            No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
            Digtal=Get_Digtal_For_User(&sensor);
            delay_ms(1);
            yaw_now = wit_data.yaw;
            Yaw_Control_Task(&pid_car,yaw_target,yaw_now,50);
            if(Digtal != 255)
           {
             move_ahead(-15);
             delay_ms(50);
             move_stop();
             beep_and_light();
             startflag = 0 ;
            }
         }
        }break;}

         case 2: {
         start_scan();
         PID_Init(&pid_car, 1,0.0 , 0.1, 80);
         float yaw1 = wit_data.yaw;
         while (startflag == 1)
            {
                yaw_now = wit_data.yaw;
                Yaw_Control_Task(&pid_car,yaw1,yaw_now,30);
                No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
                Digtal = Get_Digtal_For_User(&sensor);
                delay_ms(1);
                if(Digtal != 255)
                {
                    beep_and_light();
                    PID_Init(&pid_car, 2,0.0 , 0.1, 100);
                    track_flag = 1;
                }
                while (track_flag ==1)
                {
                    //Analog_Line_Track_Task();
                    Digital_Line_Track_Task();
                    if(Digtal == 255)
                    {
                       beep_and_light();
                       PID_Init(&pid_car, 1,0.0 , 0.1, 80);
                       track_flag = 2;
                    }
                }
                while (track_flag ==2)
                {   
                    yaw_now = wit_data.yaw;
                    Yaw_Control_Task(&pid_car,yaw1+180,yaw_now,30);
                    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
                    Digtal = Get_Digtal_For_User(&sensor);
                    delay_ms(1);
                    if(Digtal != 255)
                    {
                        beep_and_light();
                        PID_Init(&pid_car, 2,0.0 , 0.1, 100);
                         track_flag = 3;
                    }
                }
                while (track_flag == 3)
                {
                     //Analog_Line_Track_Task();
                     Digital_Line_Track_Task();
                    if(Digtal == 255)
                    {
                       move_ahead(-15);
                       delay_ms(50);
                       move_stop();
                       beep_and_light();
                       startflag = 0 ;
                       track_flag = 0;
                    }
                }
            } 
        break;}
        
         case 3:{
            start_scan();
         PID_Init(&pid_car,0.5, 0,0.1, 80);
         if(startflag == 0 )
         {
            yaw_start = wit_data.yaw;
             target1 = yaw_start -35;
             target2 = yaw_start + 40 -180;
         }
         while (startflag == 1)
        {
            No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
            Digtal = Get_Digtal_For_User(&sensor);
            delay_ms(1);
            yaw_now = wit_data.yaw;
            Yaw_Control_Task(&pid_car,target1,yaw_now,30);
            if(Digtal != 255)
                {
                   beep_and_light();
                    delay_ms(200);
                    wit_turn_left(20);
                    PID_Init(&pid_car, 2,0.0 , 0.1, 100);
                    track_flag = 1;
                    mode = 6 ;
                    startflag = 0;
                }
        }
        break;}


         case 4:{
         start_scan();
         PID_Init(&pid_car,0.5, 0,0.1, 80);
         if(startflag == 0 )
         {
            yaw_start = wit_data.yaw;
             target1 = yaw_start -35;
             target2 = yaw_start + 40 -180;
         }
         while (startflag == 1)
        {
            No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
            Digtal = Get_Digtal_For_User(&sensor);
            delay_ms(1);
            yaw_now = wit_data.yaw;
            Yaw_Control_Task(&pid_car,target1,yaw_now,30);
            if(Digtal != 255)
                {
                   beep_and_light();
                    delay_ms(200);
                    wit_turn_left(20);
                    PID_Init(&pid_car, 2,0.0 , 0.1, 100);
                    track_flag = 1;
                    mode = 7 ;
                    startflag = 0;
                }
        }
        break;}
        
        case 5: {
         start_scan();
         PID_Init(&pid_car, 0.5,0.0 , 0.1, 100);
         yaw_target = wit_data.yaw;
        if (startflag == 1)
        {
         wit_turn_right(60);
         move_ahead_encoder(1420,30);
         wit_turn_left(64);
         mode = 8 ;
        }
        break;}

        case 6: {
                while (track_flag ==1)
                {
                    Digital_Line_Track_Task_1();
                    if(Digtal == 255)
                    {
                       beep_and_light();
                       PID_Init(&pid_car, 0.5,0.0 , 0.2, 100);
                       track_flag = 2;
                    }
                }
                while (track_flag ==2)
                {
                    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
                    Digtal = Get_Digtal_For_User(&sensor);
                    delay_ms(1);
                    yaw_now = wit_data.yaw;
                    Yaw_Control_Task(&pid_car,target2,yaw_now,30);
                    if(Digtal != 255)
                    {
                        beep_and_light();
                        delay_ms(200);
                        wit_turn_right(20);
                        PID_Init(&pid_car, 2,0.0 , 0.1, 100);
                        track_flag = 3;
                    }
                }
                while (track_flag ==3)
                {
                    Digital_Line_Track_Task_1();
                    if(Digtal == 255)
                    {
                        i++;
                        startflag = 1;
                        if(i >= 1)
                        {
                        startflag = 0 ;
                        delay_ms(50);
                        move_ahead(-15);
                        delay_ms(50);
                        move_stop();
                        i=0;
                        }
                        beep_and_light();
                        mode = 4 ;
                        track_flag = 0;
                    }
                }
        break;}

        case 7: {
                while (track_flag ==1)
                {
                    Digital_Line_Track_Task_1();
                    if(Digtal == 255)
                    {
                       beep_and_light();
                       PID_Init(&pid_car, 0.5,0.0 , 0.2, 100);
                       track_flag = 2;
                    }
                }
                while (track_flag ==2)
                {
                    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
                    Digtal = Get_Digtal_For_User(&sensor);
                    delay_ms(1);
                    yaw_now = wit_data.yaw;
                    Yaw_Control_Task(&pid_car,target2,yaw_now,30);
                    if(Digtal != 255)
                    {
                        beep_and_light();
                        delay_ms(200);
                        wit_turn_right(20);
                        PID_Init(&pid_car, 2,0.0 , 0.1, 100);
                        track_flag = 3;
                    }
                }
                while (track_flag ==3)
                {
                    Digital_Line_Track_Task_1();
                    if(Digtal == 255)
                    {
                        i++;
                        startflag = 1;
                        if(i >= 4)
                        {
                        startflag = 0 ;
                        delay_ms(50);
                        move_ahead(-15);
                        delay_ms(50);
                        move_stop();
                        }
                        beep_and_light();
                        mode = 4 ;
                        track_flag = 0;
                    }
                }
        break;}

        case 8: {
                yaw_target = wit_data.yaw;
                while (track_flag == 0)
                {
                PID_Init(&pid_car,0.5, 0,0.2, 50);
                No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
                Digtal = Get_Digtal_For_User(&sensor);
                delay_ms(1);
                yaw_now = wit_data.yaw;
                Yaw_Control_Task(&pid_car,yaw_target,yaw_now,30);
                if(Digtal != 255)
                 {
                   beep_and_light();
                   PID_Init(&pid_car, 1,0.0 , 0.1, 100);
                    track_flag = 1;
                 }
                }
                while (track_flag ==1)
                {
                    //Analog_Line_Track_Task();
                    Digital_Line_Track_Task();
                    if(Digtal == 255)
                    {
                       beep_and_light();
                       
                       track_flag = 2;
                    }
                }
                while (track_flag ==2)
                {
                    wit_turn_left(65);
                    move_ahead_encoder(1700,30);
                    wit_turn_right(54);
                    PID_Init(&pid_car, 0.5,0.0 , 0.1, 100);
                    track_flag = 3;
                }
                yaw_target = wit_data.yaw;
                while (track_flag ==3)
                {
                    No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
                    Digtal = Get_Digtal_For_User(&sensor);
                    delay_ms(1);
                    yaw_now = wit_data.yaw;
                    Yaw_Control_Task(&pid_car,yaw_target,yaw_now,30);
                    if(Digtal != 255)
                    {
                        beep_and_light();
                        PID_Init(&pid_car, 1,0.0 , 0.1, 100);
                         track_flag = 4;
                    }
                }
                while (track_flag == 4)
                {
                     //Analog_Line_Track_Task();
                     Digital_Line_Track_Task();
                    if(Digtal == 255)
                    {
                       move_ahead(-15);
                       delay_ms(50);
                       move_stop();
                       beep_and_light();
                       mode = 3 ;
                       startflag = 0 ;
                       track_flag = 0;
                    }
                }

        break;}
        
        }
    } 
}    


void TIMG0_IRQHandler(void)
{
    DL_TimerG_clearInterruptStatus(TIMER_0_INST,DL_TIMER_IIDX_ZERO);
    DL_GPIO_setPins(LEDS_LED_SHOW_PORT, LEDS_LED_SHOW_PIN);
    DL_GPIO_setPins(BEE_PORT, BEE_beep_PIN);
}

void UART_0_INST_IRQHandler(void)
{
    txdata = txdata + 1;
    DL_UART_Main_transmitData(UART_0_INST,txdata);
}

void ADC_track_INST_IRQHandler (void)
{
    switch (DL_ADC12_getPendingInterrupt(ADC_track_INST)) {
        case DL_ADC12_IIDX_MEM0_RESULT_LOADED:
            ADC_flag = true ;
            break;
        default:
            break;
    }
}

#if defined UART_WIT_INST_IRQHandler
void UART_WIT_INST_IRQHandler(void)
{
    uint8_t checkSum, packCnt = 0;
    extern uint8_t wit_dmaBuffer[33];

    DL_DMA_disableChannel(DMA, DMA_WIT_CHAN_ID);
    uint8_t rxSize = 32 - DL_DMA_getTransferSize(DMA, DMA_WIT_CHAN_ID);

    if(DL_UART_isRXFIFOEmpty(UART_WIT_INST) == false)
        wit_dmaBuffer[rxSize++] = DL_UART_receiveData(UART_WIT_INST);

    while(rxSize >= 11)
    {
        checkSum=0;
        for(int i=packCnt*11; i<(packCnt+1)*11-1; i++)
            checkSum += wit_dmaBuffer[i];

        if((wit_dmaBuffer[packCnt*11] == 0x55) && (checkSum == wit_dmaBuffer[packCnt*11+10]))
        {
            if(wit_dmaBuffer[packCnt*11+1] == 0x51)
            {
                wit_data.ax = (int16_t)((wit_dmaBuffer[packCnt*11+3]<<8)|wit_dmaBuffer[packCnt*11+2]) / 2.048; //mg
                wit_data.ay = (int16_t)((wit_dmaBuffer[packCnt*11+5]<<8)|wit_dmaBuffer[packCnt*11+4]) / 2.048; //mg
                wit_data.az = (int16_t)((wit_dmaBuffer[packCnt*11+7]<<8)|wit_dmaBuffer[packCnt*11+6]) / 2.048; //mg
                wit_data.temperature =  (int16_t)((wit_dmaBuffer[packCnt*11+9]<<8)|wit_dmaBuffer[packCnt*11+8]) / 100.0; //°C
            }
            else if(wit_dmaBuffer[packCnt*11+1] == 0x52)
            {
                wit_data.gx = (int16_t)((wit_dmaBuffer[packCnt*11+3]<<8)|wit_dmaBuffer[packCnt*11+2]) / 16.384; //°/S
                wit_data.gy = (int16_t)((wit_dmaBuffer[packCnt*11+5]<<8)|wit_dmaBuffer[packCnt*11+4]) / 16.384; //°/S
                wit_data.gz = (int16_t)((wit_dmaBuffer[packCnt*11+7]<<8)|wit_dmaBuffer[packCnt*11+6]) / 16.384; //°/S
            }
            else if(wit_dmaBuffer[packCnt*11+1] == 0x53)
            {
                wit_data.roll  = (int16_t)((wit_dmaBuffer[packCnt*11+3]<<8)|wit_dmaBuffer[packCnt*11+2]) / 32768.0 * 180.0; //°
                wit_data.pitch = (int16_t)((wit_dmaBuffer[packCnt*11+5]<<8)|wit_dmaBuffer[packCnt*11+4]) / 32768.0 * 180.0; //°
                wit_data.yaw   = (int16_t)((wit_dmaBuffer[packCnt*11+7]<<8)|wit_dmaBuffer[packCnt*11+6]) / 32768.0 * 180.0; //°
                wit_data.version = (int16_t)((wit_dmaBuffer[packCnt*11+9]<<8)|wit_dmaBuffer[packCnt*11+8]);
            }
        }

        rxSize -= 11;
        packCnt++;
    }
    
    uint8_t dummy[4];
    DL_UART_drainRXFIFO(UART_WIT_INST, dummy, 4);

    DL_DMA_setDestAddr(DMA, DMA_WIT_CHAN_ID, (uint32_t) &wit_dmaBuffer[0]);
    DL_DMA_setTransferSize(DMA, DMA_WIT_CHAN_ID, 32);
    DL_DMA_enableChannel(DMA, DMA_WIT_CHAN_ID);
}
#endif

void GROUP1_IRQHandler(void)
{
    uint32_t gpioA = DL_GPIO_getEnabledInterruptStatus(GPIOA, encoder_LFA_PIN);
    if (count_flag== 1) 
    {
        s++;
        DL_GPIO_clearInterruptStatus(encoder_PORT,encoder_LFA_PIN);
    }
}