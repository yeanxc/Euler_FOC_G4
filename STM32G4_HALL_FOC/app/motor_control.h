/**
  ******************************************************************************
  * @file    motor_control.h
  * @author  Motor Control Team, Euler[https://space.bilibili.com/458115745?spm_id_from=333.337.0.0]
  * @brief   Motor Control can communicarion functions.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) [2024] [Euler].
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by Euler.
  *
  ******************************************************************************
  */

#ifndef MOTOR_BOARD_FUNC_H
#define MOTOR_BOARD_FUNC_H

#include "uart_comm_func.h"
#include "hall_speed_pos_fdbk.h"

/* USER CODE BEGIN DEFINE */

/* USER CODE END DEFINE */

  /**
  * @brief Calculate PIController loop
  * @param pHandle in, return_val out
  * @retval None
  */
float PIController(PI_Loop_t *pHandle);

  /**
  * @brief Calculate sin/cos value in float unit
  * @param angle in, sin/cos value out
  * @retval None
  */
void  Calculate_Float_Sin_Cos(float *angle, float *sin, float *cos);

void  FOC_SpeedController(FOC_Var_t *pHandle);
void  FOC_CurrentController(FOC_Var_t *pHandle);

void  FOC_High_Frequency_Task(void);
void  FOC_Medium_Frequency_Task(void);

#endif /*MOTOR_BOARD_FUNC_H*/
