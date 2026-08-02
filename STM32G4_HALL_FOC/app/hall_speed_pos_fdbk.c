/**
  ******************************************************************************
  * @file    hall_speed_pos_fdbk.c
  * @author  Euler
  * @brief   This file provides firmware functions that implement the features of
  *          the Hall Speed & Position Feedback.
  ******************************************************************************
  * @attention
  * This software component is licensed by Euler
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "hall_speed_pos_fdbk.h"
#include "motor_struct.h"

//#define PI					3.14159265358979f
//#define PHASE_SHIFT_ANGLE (float)(218.0f/360.0f*2.0f*PI)
#define STATE_0 (uint8_t)0
#define STATE_1 (uint8_t)1
#define STATE_2 (uint8_t)2
#define STATE_3 (uint8_t)3
#define STATE_4 (uint8_t)4
#define STATE_5 (uint8_t)5
#define STATE_6 (uint8_t)6
#define STATE_7 (uint8_t)7

#define NEGATIVE          (int8_t)-1
#define POSITIVE          (int8_t)1

void HALL_Get_Electrical_Angle(void *pHandleVoid)
{
	HALL_Handle_t *pHandle = (HALL_Handle_t *)pHandleVoid;
	pHandle->hHighSpeedCapture = htim4.Instance->CCR1;
	pHandle->bPrevHallState = pHandle->HallState;
	pHandle->HallState  = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
	pHandle->HallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) << 1;
	pHandle->HallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) << 2;
	switch (pHandle->HallState)
	{
	case STATE_5:
	{
		if (STATE_1 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE;
			pHandle->Direction = POSITIVE;
		}
		else if (STATE_4 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + PI_3;
			pHandle->Direction = NEGATIVE;
		}
		else
		{
		}; // nothing
		break;
	}
	case STATE_4:
	{
		if (STATE_5 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + PI_3;
			pHandle->Direction = POSITIVE;
		}
		else if (STATE_6 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + 2 * PI_3;
			pHandle->Direction = NEGATIVE;
		}
		else
		{
		}; // nothing
		break;
	}
	case STATE_6:
	{
		if (STATE_4 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + 2 * PI_3;
			pHandle->Direction = POSITIVE;
		}
		else if (STATE_2 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + PI;
			pHandle->Direction = NEGATIVE;
		}
		else
		{
		}; // nothing
		break;
	}
	case STATE_2:
	{
		if (STATE_6 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + PI;
			pHandle->Direction = POSITIVE;
		}
		else if (STATE_3 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + 4 * PI_3;
			pHandle->Direction = NEGATIVE;
		}
		else
		{
		}; // nothing
		break;
	}
	case STATE_3:
	{
		if (STATE_2 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + 4 * PI_3;
			pHandle->Direction = POSITIVE;
		}
		else if (STATE_1 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + 5 * PI_3;
			pHandle->Direction = NEGATIVE;
		}
		else
		{
		}; // nothing
		break;
	}
	case STATE_1:
	{
		if (STATE_3 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE + 5 * PI_3;
			pHandle->Direction = POSITIVE;
		}
		else if (STATE_5 == pHandle->bPrevHallState)
		{
			pHandle->MeasuredElAngle = PHASE_SHIFT_ANGLE;
			pHandle->Direction = NEGATIVE;
		}
		else
		{
		}; // nothing
		break;
	}
	default:
	{
		break;
	}
	}
	if (pHandle->MeasuredElAngle < 0.0f)
	{
		pHandle->MeasuredElAngle += 2.0f * PI;
	}
	else if (pHandle->MeasuredElAngle > (2.0f * PI))
	{
		pHandle->MeasuredElAngle -= 2.0f * PI;
	}
	pHandle->AvrElSpeedDpp = (PI_3)/((pHandle->hHighSpeedCapture/(SystemCoreClock/(htim4.Init.Prescaler +1)))*CTRL_Med_Frequency);	//在10k/1K电流环中累加得到速度
	pHandle->HallSpeed = (PI_3)/(pHandle->hHighSpeedCapture/(SystemCoreClock/(htim4.Init.Prescaler +1)))*60/Motor_Np/(2*PI);		//上一个PI/3速度 3200000=160M/50, TIM4分频系数为50，30/2pi将单位由rad/s换算为rpm
	pHandle->HallSpeed = pHandle->HallSpeed * pHandle->Direction;
	pHandle->AvrElSpeedDpp = pHandle->AvrElSpeedDpp * pHandle->Direction;
	pHandle->DeltaAngle = (pHandle->MeasuredElAngle - pHandle->HallElAngle) / CTRL_Med_Frequency; //10k or 1k
}

void HALL_Init_Electrical_Angle(void)
{
	HALL_Handle_t *pHandle = &Motor_App.HALL_Handle;
	pHandle->HallState = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8);
	pHandle->HallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) << 1;
	pHandle->HallState |= HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) << 2;
	switch (pHandle->HallState)
		{
			case STATE_5:
			{
				pHandle->HallElAngle = PHASE_SHIFT_ANGLE + PI/6;
				break;
			}
			case STATE_4:
			{
				pHandle->HallElAngle = (PI_3)+PHASE_SHIFT_ANGLE + PI/6;
				break;
			}
			case STATE_6:
			{
				pHandle->HallElAngle = (PI_3*2.0f)+PHASE_SHIFT_ANGLE + PI/6;
				break;
			}
			case STATE_2:
			{
				pHandle->HallElAngle = PI + PHASE_SHIFT_ANGLE + PI/6;
				break;
			}
			case STATE_3:
			{
				pHandle->HallElAngle = (PI_3*4.0f)+PHASE_SHIFT_ANGLE + PI/6;
				break;
			}
			case STATE_1:
			{
				pHandle->HallElAngle = (PI_3*5.0f)+PHASE_SHIFT_ANGLE + PI/6;
				break;
			}
			default:
		 {
			 break;
		 }
	 }
}
