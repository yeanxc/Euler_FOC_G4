/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stddef.h>
#include <math.h>

#define M1                      (uint8_t)(0x0)  /*!< Motor 1.*/
#define M2                      (uint8_t)(0x1)  /*!< Motor 2.*/
#define MOTOR_NUMBER            1
#define Motor_Np                2.0f              //Motor Pole Pairs

#define CTRL_Hig_Frequency      10000.f          //10kHz ~ 100kHz tested, by TIM1 CH4 ISR
#define CTRL_Med_Frequency      1000.f           //1kHz by Systick ISR
#define CTRL_HigFre_Cycle       1.0f / CTRL_Hig_Frequency
#define CTRL_MedFre_Cycle       1.0f / CTRL_Med_Frequency

#define false                   (0U)            /* Logical type definitions */
#define true                    (1U)            /* Logical type definitions */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef struct PI_Loop{
    float ref;                  //Reference value
    float val;                  //Actual value / feedback
    float err;                  //Reference value - Actual value
    float Kp;                   //Propotional Gain
    float Ki;                   //Integral Gain
    float Medi;                 //InterMediate variable
    float out;                  //Output value of PI loop
    float limit;                //Saturation limit
    float freq;                 //Control loop frequency cycle
}PI_Loop_t;

/* USER CODE BEGIN FOC Variables */

typedef struct El_Angle{
    float theta;      //Electrical Angle
    float sinth;      //sin(theta)
    float costh;      //cos(theta)
    float sinths;     //sin(theta-2*Pi/3)
    float sintha;     //sin(theta+2*Pi/3)
    float cosths;     //cos(theta-2*Pi/3)
    float costha;     //cos(theta+2*Pi/3)
}El_Angle_t;

typedef struct Current_Var{
    float ia;         //Sampled phase currents
    float ib;         //Sampled phase currents
    float ic;         //Sampled phase currents
    float id;
    float iq;
}Current_Var_t;

typedef struct Voltage_Var{
    float vdc;
    float div_vdc;
    float vd;
    float vq;
    float valpha;
    float vbeta;
    float va;
    float vb;
    float vc;
}Voltage_Var_t;

typedef struct PWM_Duty{
    float duty_a;
    float duty_b;
    float duty_c;
}PWM_Duty_t;

typedef struct FOC_Var{
    float         speed;
    El_Angle_t    pos;
    Current_Var_t curr;
    Voltage_Var_t vol;
    PWM_Duty_t    duty;
}FOC_Var_t;

/* USER CODE END FOC Variables */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
extern float    TIM1_PER_Val;
extern uint32_t Exec_Time; //For test purpose
extern uint32_t Exec_Time_2; //For test purpose

extern PI_Loop_t Tid;     //d-axix current loop, not work well for now
extern PI_Loop_t Tiq;     //q-axix current loop
extern PI_Loop_t Tspeed;  //speed loop

extern FOC_Var_t FOCVar[MOTOR_NUMBER];  //FOC Variables structure

extern DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Button3_Pin GPIO_PIN_13
#define Button3_GPIO_Port GPIOC
#define Button3_EXTI_IRQn EXTI15_10_IRQn
#define LED2_Pin GPIO_PIN_4
#define LED2_GPIO_Port GPIOC
#define LED1_Pin GPIO_PIN_6
#define LED1_GPIO_Port GPIOC
#define Button1_Pin GPIO_PIN_10
#define Button1_GPIO_Port GPIOC
#define Button1_EXTI_IRQn EXTI15_10_IRQn
#define PB3_Pin GPIO_PIN_3
#define PB3_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
