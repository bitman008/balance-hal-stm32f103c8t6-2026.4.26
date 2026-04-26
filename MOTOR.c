#include "MOTOR.h"
#include "main.h"

int PWM_MAX=7200, PWM_MIN=-7200; // PWM限幅变量
extern TIM_HandleTypeDef htim1;

void Limit(int *motoA,int *motoB)
{
    if(*motoA > PWM_MAX) *motoA = PWM_MAX;
    if(*motoA < PWM_MIN) *motoA = PWM_MIN;
	
    if(*motoB > PWM_MAX) *motoB = PWM_MAX;
    if(*motoB < PWM_MIN) *motoB = PWM_MIN;
}

int abs(int p)
{
    int q;
    q = p > 0 ? p : (-p);
    return q;
}
void Load(int moto1, int moto2) 
{
    // 1. 控制 AIN 电机 (moto1)
    if(moto1 < 0)	
    {
        HAL_GPIO_WritePin(AIN1_right_GPIO_Port, AIN1_right_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_right_GPIO_Port, AIN2_right_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(AIN1_right_GPIO_Port, AIN1_right_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_right_GPIO_Port, AIN2_right_Pin, GPIO_PIN_SET);
    }	
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, abs(moto1));


    // 2. 控制 BIN 电机 (moto2)
    if(moto2 < 0)	
    {
        // 这一部分 SET 和 RESET 互换了
        HAL_GPIO_WritePin(BIN1_left_GPIO_Port, BIN1_left_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_left_GPIO_Port, BIN2_left_Pin, GPIO_PIN_SET);
    }
    else
    {
        // 这一部分 SET 和 RESET 也互换了
        HAL_GPIO_WritePin(BIN1_left_GPIO_Port, BIN1_left_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_left_GPIO_Port, BIN2_left_Pin, GPIO_PIN_RESET);
    }	
    __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, abs(moto2));
}