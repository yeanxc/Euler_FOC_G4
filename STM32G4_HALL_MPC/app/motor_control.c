/**
  ******************************************************************************
  * @file    motor_control.c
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

#include "motor_control.h"
#include "adc.h"
#include "tim.h"
#include "main.h"

/* USER CODE BEGIN DEFINE */

#define Q31           0x80000000     /* Define Q31 */
#define RADIAN_Q31_f  683565275.6f   /* Define Q31 to float unit in RADIAN = Q31/PI */

float test_var = 1.0;

float   TIM1_PER_Val = 0.0f;
uint8_t motor_state = 0;

uint32_t Exec_Time_Start, Exec_Time_End;
uint32_t Exec_Time;

uint32_t Exec_Time_Start_2, Exec_Time_End_2;
uint32_t Exec_Time_2;

/*   PI Loop       ref   val  err   Kp        Ki       Medi out   limit      frequency   */
PI_Loop_t Tid    = {0.0,  0.0, 0.0, 0.26,     35.0,    0.0, 0.0, 12.4707661, CTRL_HigFre_Cycle};    //d-axix current loop
PI_Loop_t Tiq    = {0.0,  0.0, 0.0, 0.26,     35.0,    0.0, 0.0, 12.4707661, CTRL_HigFre_Cycle};    //q-axix current loop
PI_Loop_t Tspeed = {1200, 0.0, 0.0, 0.003389, 0.00144, 0.0, 0.0, 5.0,        CTRL_MedFre_Cycle};    //speed loop
PI_Loop_t Tpos   = {0.0,  0.0, 0.0, 0.75,     0.0,     0.0, 0.0, 0.0,        CTRL_MedFre_Cycle};    //position loop, not used

FOC_Var_t FOCVar[MOTOR_NUMBER];  //FOC Variables structure

/* USER CODE END DEFINE */

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(hadc);
  if (hadc == &hadc1)
  {
    FOC_High_Frequency_Task();
  }
  /* NOTE : This function should not be modified. When the callback is needed,
            function HAL_ADCEx_InjectedConvCpltCallback must be implemented in the user file.
  */
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(GPIO_Pin);
  if (Button3_Pin == GPIO_Pin)
  {
    Motor_App.Motor_UART_Control.Motor_UART_TurnOnOFF = (Motor_App.Motor_UART_Control.Motor_UART_TurnOnOFF==Motor_UART_Start) ? Motor_UART_Stop : Motor_UART_Start;
  }
  /* NOTE: This function should not be modified, when the callback is needed,
           the HAL_GPIO_EXTI_Callback could be implemented in the user file
   */
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(huart);
  if (huart->Instance == USART3)
  {
    __HAL_UNLOCK(huart);
    HAL_UART_Receive_IT(&huart3, &Motor_App.Motor_UART_RxBuff.uart_rx_data, 1);
  }
  /* NOTE : This function should not be modified, when the callback is needed,
            the HAL_UART_ErrorCallback can be implemented in the user file.
   */
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(huart);
  UNUSED(Size);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3, (uint8_t *)&Motor_App.Motor_UART_RxBuff, 20);
	Motor_App.Motor_UART_RxBuff.Data_Decoding_state = 1;
  /* NOTE : This function should not be modified, when the callback is needed,
            the HAL_UARTEx_RxEventCallback can be implemented in the user file.
   */
}

void motor_stop(void)
{
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Stop(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_HallSensor_Stop_IT(&htim4);
	Motor_App.HALL_Handle.DeltaAngle = 0;
  Motor_App.HALL_Handle.AvrElSpeedDpp = 0;
  Motor_App.HALL_Handle.HallSpeed = 0;
}

void motor_start(void)
{
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_HallSensor_Start_IT(&htim4);
  HALL_Init_Electrical_Angle();
}


__attribute__((section("ccmram"))) void FOC_Medium_Frequency_Task(void)
{
  FOC_SpeedController(&FOCVar[M1]);

	Motor_Load_UART_Tx_Buff();
	Motor_UART_Rx_Data_Decoding();

	if(motor_state != Motor_App.Motor_UART_Control.Motor_UART_TurnOnOFF){
		if(Motor_App.Motor_UART_Control.Motor_UART_TurnOnOFF == Motor_UART_Start){
			motor_start();
		}
		else{
			motor_stop();
		}
	}
	motor_state = Motor_App.Motor_UART_Control.Motor_UART_TurnOnOFF;
}


__attribute__((section("ccmram"))) void FOC_High_Frequency_Task(void)
{
  // HAL_GPIO_WritePin(PB3_GPIO_Port, PB3_Pin, GPIO_PIN_SET);

  Exec_Time_Start = SysTick->VAL;

  extern uint8_t ADC_cnt;
  extern uint8_t ADC_offset;
  static uint16_t IaU16, IbU16, IcU16;

  if (ADC_offset == 0){
    ADC_cnt++;
    Motor_App.Motor_UART_Control.IA_Offset += hadc1.Instance->JDR1;
    Motor_App.Motor_UART_Control.IB_Offset += hadc2.Instance->JDR1;
    Motor_App.Motor_UART_Control.IC_Offset += hadc1.Instance->JDR2;
    if (ADC_cnt >= 10){
      ADC_offset = 1;
      Motor_App.Motor_UART_Control.IA_Offset = Motor_App.Motor_UART_Control.IA_Offset * 0.1;
      Motor_App.Motor_UART_Control.IB_Offset = Motor_App.Motor_UART_Control.IB_Offset * 0.1;
      Motor_App.Motor_UART_Control.IC_Offset = Motor_App.Motor_UART_Control.IC_Offset * 0.1;
    }
  }else{
    IaU16 = hadc1.Instance->JDR1;
    IbU16 = hadc2.Instance->JDR1;
    IcU16 = hadc1.Instance->JDR2;

    Motor_App.Motor_UART_LoadData.Ia = (IaU16 - Motor_App.Motor_UART_Control.IA_Offset) * 0.02197265625f;
    Motor_App.Motor_UART_LoadData.Ib = (IbU16 - Motor_App.Motor_UART_Control.IB_Offset) * 0.02197265625f;
    Motor_App.Motor_UART_LoadData.Ic = (IcU16 - Motor_App.Motor_UART_Control.IC_Offset) * 0.02197265625f;

    FOCVar[M1].curr.ia = Motor_App.Motor_UART_LoadData.Ia;
    FOCVar[M1].curr.ib = Motor_App.Motor_UART_LoadData.Ib;
    FOCVar[M1].curr.ic = Motor_App.Motor_UART_LoadData.Ic;

    MPC_CurrentController(&FOCVar[M1]);
    
    TIM1->CCR1 = FOCVar[M1].duty.duty_a;
    TIM1->CCR2 = FOCVar[M1].duty.duty_b;
    TIM1->CCR3 = FOCVar[M1].duty.duty_c;

    Exec_Time_End = SysTick->VAL;

    Exec_Time = (Exec_Time_End < Exec_Time_Start) ? Exec_Time_Start - Exec_Time_End : Exec_Time; //Systick is downcounting

  //  HAL_GPIO_WritePin(PB3_GPIO_Port, PB3_Pin, GPIO_PIN_RESET);
  }
}


__attribute__((section("ccmram"))) float PIController (PI_Loop_t *pHandle) {
    float   return_val;
    uint8_t int_sat = false;        /*  integral saturated flag   */

    pHandle->err = pHandle->ref - pHandle->val;
    pHandle->out = pHandle->Kp * pHandle->err + pHandle->Medi;
    
    if (pHandle->out > pHandle->limit) {
        return_val = pHandle->limit;
        int_sat = (pHandle->err > 0.0f) ? true : false ;  // 误差方向与饱和方向一致
    } 
    else if (pHandle->out < -pHandle->limit) {
        return_val = -pHandle->limit;
        int_sat = (pHandle->err < 0.0f) ? true : false ;  // 误差方向与饱和方向一致
    }
    else {
        return_val = pHandle->out;                       // 线性工作区
    }

    if (!int_sat) {
        pHandle->Medi = pHandle->Medi + pHandle->Ki * pHandle->err * pHandle->freq;  /* 正常更新积分：Ki × error × Ts */
    } else {
        /* 抗饱和处理：冻结积分，即保持当前Medi值 */
    }
    return return_val;
}


__attribute__((section("ccmram"))) void Calculate_Float_Sin_Cos(float *angle, float *sin, float *cos) {
    /* Q31,two write, two read, sine calculate, 6 precision */
    CORDIC->CSR = 0x00180061;
    CORDIC->WDATA = (int32_t )((*angle) * RADIAN_Q31_f);  /* Write data into WDATA */
    CORDIC->WDATA = 0x7FFFFFFF;                 /* Modulus is m=1 */

    *sin = ((int32_t)CORDIC->RDATA)*1.0f/Q31;   /* Get sin value in float */
    *cos = ((int32_t)CORDIC->RDATA)*1.0f/Q31;   /* Get cos value in float */
}

__attribute__((section("ccmram"))) void FOC_SpeedController(FOC_Var_t *pHandle) {

    Exec_Time_Start_2 = SysTick->VAL;

    if (Motor_App.HALL_Handle.MeasuredElAngle == PHASE_SHIFT_ANGLE && Motor_App.HALL_Handle.Direction == 1){
      Motor_App.HALL_Handle.HallElAngle = Motor_App.HALL_Handle.MeasuredElAngle;
      Motor_App.HALL_Handle.MeasuredElAngle = Motor_App.HALL_Handle.MeasuredElAngle + Motor_App.HALL_Handle.AvrElSpeedDpp;
      Motor_App.HALL_Handle.HallElAngle = Motor_App.HALL_Handle.HallElAngle + Motor_App.HALL_Handle.AvrElSpeedDpp;
    }
    else if (Motor_App.HALL_Handle.MeasuredElAngle == PHASE_SHIFT_ANGLE + PI_3 && Motor_App.HALL_Handle.Direction == -1){
      Motor_App.HALL_Handle.HallElAngle = Motor_App.HALL_Handle.MeasuredElAngle;
      Motor_App.HALL_Handle.MeasuredElAngle = Motor_App.HALL_Handle.MeasuredElAngle + Motor_App.HALL_Handle.AvrElSpeedDpp;
      Motor_App.HALL_Handle.HallElAngle = Motor_App.HALL_Handle.HallElAngle + Motor_App.HALL_Handle.AvrElSpeedDpp;
    }else{
      Motor_App.HALL_Handle.MeasuredElAngle = Motor_App.HALL_Handle.MeasuredElAngle + Motor_App.HALL_Handle.AvrElSpeedDpp;
      Motor_App.HALL_Handle.HallElAngle = Motor_App.HALL_Handle.HallElAngle + Motor_App.HALL_Handle.AvrElSpeedDpp + Motor_App.HALL_Handle.DeltaAngle;
    }

    if( Motor_App.HALL_Handle.HallElAngle < -PI ){
        Motor_App.HALL_Handle.HallElAngle += 2.0f * PI;
    }
    else if( Motor_App.HALL_Handle.HallElAngle > PI ){
        Motor_App.HALL_Handle.HallElAngle -= 2.0f * PI;
    }else{
    }

    pHandle->pos.theta = Motor_App.HALL_Handle.HallElAngle; //Theta range: (-pi, pi)
    
    /*  Park and Clarke transform  */
    Calculate_Float_Sin_Cos(&pHandle->pos.theta, &pHandle->pos.sinth, &pHandle->pos.costh); //Electrical theta sine & cosine value

    pHandle->pos.sinths = -0.5f * pHandle->pos.sinth - 0.8660254f * pHandle->pos.costh;     //sin(Theta-2*Pi/3)
    pHandle->pos.cosths = -0.5f * pHandle->pos.costh + 0.8660254f * pHandle->pos.sinth;
    pHandle->pos.sintha = -0.5f * pHandle->pos.sinth + 0.8660254f * pHandle->pos.costh;     //sin(Theta+2*Pi/3)
    pHandle->pos.costha = -0.5f * pHandle->pos.costh - 0.8660254f * pHandle->pos.sinth;

    Tspeed.val = Motor_App.HALL_Handle.HallSpeed;
    pHandle->speed = Motor_App.HALL_Handle.HallSpeed;

    Tiq.ref = PIController(&Tspeed);
    
    if(test_var){
        Tiq.ref = test_var; //Edited Reference value 0.0436 from FOC algo
    }

    Exec_Time_End_2 = SysTick->VAL;
    Exec_Time_2 = (Exec_Time_End_2 < Exec_Time_Start_2) ? Exec_Time_Start_2 - Exec_Time_End_2 : Exec_Time_2; //Systick is downcounting
}

// #define Rs      6.8667f
// #define Ld      0.00535f
// #define Lq      0.00535f
#define Ke      6.13f

float Rs =      6.8667f;
float Ld =     0.00535f;
float Lq =     0.00535f;
float Fai_f  = -0.016884f;

uint16_t  Table[7] = {0, 4, 6, 2, 3, 1, 5};
float     TA[7] = {0, 2.0/3.0, 1.0/3.0, -1.0/3.0, -2.0/3.0, -1.0/3.0, 1.0/3.0};
float     TB[7] = {0, -1.0/3.0, 1.0/3.0, 2.0/3.0, 1.0/3.0, -1.0/3.0, -2.0/3.0};
float     TC[7] = {0, -1.0/3.0, -2.0/3.0, -1.0/3.0, 1.0/3.0, 2.0/3.0, 1.0/3.0};
uint16_t  Vabc = 0;
uint16_t  NP[3];

//Variables
float Ualpha,Ubeta;
float UA, UB, UC;
float UAP, UBP, UCP;
float Ud0,Uq0;
float Idd,Iqq;
float Te;
float costfunmin, costfunction;
float Ud, Uq;
float Idi,Iqi;
float omega_e; //rad/s

/*  pHandle = FOCVar[M1] */
__attribute__((section("ccmram"))) void MPC_CurrentController(FOC_Var_t *pHandle){

    /*  Park and Clarke transform  */
    pHandle->curr.id =  0.6666667f* (pHandle->pos.costh * pHandle->curr.ia + pHandle->pos.cosths * pHandle->curr.ib + pHandle->pos.costha * pHandle->curr.ic);
    pHandle->curr.iq = -0.6666667f* (pHandle->pos.sinth * pHandle->curr.ia + pHandle->pos.sinths * pHandle->curr.ib + pHandle->pos.sintha * pHandle->curr.ic); 

    //Delay compensation
    // Ualpha = Talpha[Vabc]* pHandle->vol.vdc;
    // Ubeta  = Tbeta[Vabc]* pHandle->vol.vdc;
    // Ud0 = Ualpha* pHandle->pos.costh + Ubeta* pHandle->pos.sinth;   //Ud0=Ualpha*cos(Theta_e_rad)+Ubeta*sin(Theta_e_rad);
    // Uq0 = Ubeta* pHandle->pos.costh - Ualpha* pHandle->pos.sinth;

    omega_e = pHandle->speed * (2 * PI / 60.0f) * Motor_Np;

    // UA = TA[Vabc] * pHandle->vol.vdc;
    // UB = TB[Vabc] * pHandle->vol.vdc;
    // UC = TC[Vabc] * pHandle->vol.vdc;

    // Ud0 = 0.6666667f* (pHandle->pos.costh * UA + pHandle->pos.cosths * UB + pHandle->pos.costha * UC);
    // Uq0 =-0.6666667f* (pHandle->pos.sinth * UA + pHandle->pos.sinths * UB + pHandle->pos.sintha * UC); 

    // Idd= pHandle->curr.id + (Ud0 - Rs * pHandle->curr.id + omega_e * Lq * pHandle->curr.iq) * CTRL_HigFre_Cycle / Ld;                         //Idd= Id_fdk+(Ud0-Rs*Id_fdk+Omiga*Lq*Iq_fdk)*T_delta/Ld;
    // Iqq= pHandle->curr.iq + (Uq0 - Rs * pHandle->curr.iq - omega_e * Ld * pHandle->curr.id - omega_e * Fai_f) * CTRL_HigFre_Cycle / Lq;       //Iqq= Iq_fdk+(Uq0-Rs*Iq_fdk-Omiga*Ld*Id_fdk-Omiga*Fai_f)*T_delta/Lq;

    // Te = 3*(Fai_f* pHandle->curr.iq - (Ld-Lq)* pHandle->curr.id * pHandle->curr.iq);

   Idd = pHandle->curr.id;
   Iqq = pHandle->curr.iq;

    costfunmin=10000;

    for(uint16_t ii=0; ii<7; ii++){ //from 0~6
        // Ualpha = Talpha[ii] * pHandle->vol.vdc;
        // Ubeta  = Tbeta[ii]  * pHandle->vol.vdc;
        // Ud = Ualpha* pHandle->pos.costh + Ubeta* pHandle->pos.sinth;    //Ud=Ualpha*cos(Theta_e_rad)+Ubeta*sin(Theta_e_rad);
        // Uq = Ubeta* pHandle->pos.costh - Ualpha* pHandle->pos.sinth;

        UAP = TA[ii] * pHandle->vol.vdc;
        UBP = TB[ii] * pHandle->vol.vdc;
        UCP = TC[ii] * pHandle->vol.vdc;

        Ud =  0.6666667f * (pHandle->pos.costh * UAP + pHandle->pos.cosths * UBP + pHandle->pos.costha * UCP);
        Uq = -0.6666667f * (pHandle->pos.sinth * UAP + pHandle->pos.sinths * UBP + pHandle->pos.sintha * UCP); 

        Idi = Idd + (Ud - Rs* Idd + omega_e* Lq* Iqq) * CTRL_HigFre_Cycle / Ld;                         //Idi=Idd+(Ud-Rs*Idd+Omiga*Lq*Iqq)*T_delta/Ld;
        Iqi = Iqq + (Uq - Rs* Iqq - omega_e* Ld* Idd - omega_e* Fai_f) * CTRL_HigFre_Cycle / Lq;        //Iqi=Iqq+(Uq-Rs*Iqq-Omiga*Ld*Idd-Omiga*Fai_f)*T_delta/Lq;
        
        costfunction = (Tid.ref - Idi) * (Tid.ref - Idi) + (Tiq.ref - Iqi) * (Tiq.ref -Iqi);

        if(costfunction < costfunmin){
          Vabc = ii;
          costfunmin = costfunction;
        }
    }//end for0-6

    // Vabc = test_var;

    uint16_t value = Table[Vabc];  // value 的低 3 位有效，高位为 0

    NP[0] = (value >> 2) & 1;
    NP[1] = (value >> 1) & 1;
    NP[2] = value & 1;

    pHandle->duty.duty_a = (NP[0]==1) ? TIM1_PER_Val : 0;
    pHandle->duty.duty_b = (NP[1]==1) ? TIM1_PER_Val : 0;
    pHandle->duty.duty_c = (NP[2]==1) ? TIM1_PER_Val : 0;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	/* Prevent unused argument(s) compilation warning */
	UNUSED(htim);
	if (htim == &htim4)
	{
		HALL_Get_Electrical_Angle(&Motor_App.HALL_Handle);
	}
}
