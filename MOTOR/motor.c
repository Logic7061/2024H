#include "motor.h"

void motorL_ctrl(float speed)
{
    uint32_t compareValue = 0;
    if (speed > 0)
    {   
        compareValue = 1599 - 1599 * (speed/100.0);
        DL_GPIO_setPins(MOTOR_left_F1_PORT,MOTOR_left_F1_PIN);
        DL_GPIO_clearPins(MOTOR_left_F2_PORT,MOTOR_left_F2_PIN);

        DL_TimerA_setCaptureCompareValue(PWM_0_INST,compareValue,GPIO_PWM_0_C0_IDX);
    }
    if (speed < 0)
    {
        speed = -speed ;
        compareValue = 1599 - 1599 * (speed/100.0);
        DL_GPIO_setPins(MOTOR_left_F2_PORT,MOTOR_left_F2_PIN);
        DL_GPIO_clearPins(MOTOR_left_F1_PORT,MOTOR_left_F1_PIN);
        
        DL_TimerA_setCaptureCompareValue(PWM_0_INST,compareValue,GPIO_PWM_0_C0_IDX);
    }
    if (speed == 0)
    {
        DL_GPIO_clearPins(MOTOR_left_F1_PORT,MOTOR_left_F1_PIN);
        DL_GPIO_clearPins(MOTOR_left_F2_PORT,MOTOR_left_F2_PIN);
        
        DL_TimerA_setCaptureCompareValue(PWM_0_INST,0,GPIO_PWM_0_C0_IDX);
    }
}


void motorR_ctrl(float speed)
{
    uint32_t compareValue = 0;
    if (speed > 0)
    {
        compareValue = 1599 - 1599 * (speed/100.0);
        DL_GPIO_setPins(MOTOR_right_F1_PORT,MOTOR_right_F1_PIN);
        DL_GPIO_clearPins(MOTOR_right_F2_PORT,MOTOR_right_F2_PIN);
        
        DL_TimerA_setCaptureCompareValue(PWM_0_INST,compareValue,GPIO_PWM_0_C3_IDX);
    }
    if (speed < 0)
    {
        speed = -speed ;
        compareValue = 1599 - 1599 * (speed/100.0);
        DL_GPIO_setPins(MOTOR_right_F2_PORT,MOTOR_right_F2_PIN);
        DL_GPIO_clearPins(MOTOR_right_F1_PORT,MOTOR_right_F1_PIN);

        DL_TimerA_setCaptureCompareValue(PWM_0_INST,compareValue,GPIO_PWM_0_C3_IDX);
    }
    if (speed == 0)
    {
        DL_GPIO_clearPins(MOTOR_right_F1_PORT,MOTOR_right_F1_PIN);
        DL_GPIO_clearPins(MOTOR_right_F2_PORT,MOTOR_right_F2_PIN);

        DL_TimerA_setCaptureCompareValue(PWM_0_INST,0,GPIO_PWM_0_C3_IDX);
    }
}


void move_ahead(float speed)
{
   motorR_ctrl(speed);
   motorL_ctrl(speed);
}

void move_stop(void)
{
   motorR_ctrl(0);
   motorL_ctrl(0);
}