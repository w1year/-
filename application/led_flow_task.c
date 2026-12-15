//#include "cmsis_os.h"
//#include "main.h"
//#include "chassis_task.h"
//#include "cmsis_os.h"
//#include "INS_task.h"
//#include <stdio.h> 
//#include "main.h"
//#include "usart.h"
//#include "string.h"
//#include <math.h> 
//#include "CAN_receive.h"
//#include "cybergear.h"

//#ifndef M_PI
//#define M_PI 3.14159265358979323846
//#endif
//MI_Motor XMI_MOTOR[4];
//float MI_MotorTarget_angle[4];
//float TargetRightangle,TargetLeftangle,TargetRightlength,TargetLeftlength;
//float angle = 45.0; // 角度
//float radians; // 转换为弧度

///*
//Target_angle_calculation 目标电机角度计算函数
//angle目标角度
//length 目标长度
//Beforeangle 前目标电机角度
//Afteruangle 后目标电机角度
//*/


//void Target_angle_calculation(float angle,float length,float *Beforeangle,float *Afteruangle){
//	
//	int l0 = 40;
//	int l1 = 80;
//	int l2 = 150;
//	angle = M_PI * angle/180;
//	float l0p = length / tan(angle);
//	float lp = length / sin(angle);
//	float leb = sqrt(pow(lp, 2) + pow(l0, 2) - 2 * lp * l0 * cos(angle));
//	float jiaoeba = acos((pow(leb, 2) + pow(l0, 2) - pow(lp, 2)) / (2 * leb * l0));
//	float jiaoebc = acos((pow(l1, 2) + pow(leb, 2) - pow(l2, 2)) / (2 * leb * l1));
//	float lea = sqrt(pow(length, 2) + pow((l0 + l0p), 2));
//	float jiaoeab = acos((pow(lea, 2) + pow(2 * l0, 2) - pow(leb, 2)) / (4 * lea * l0));
//	float jiaoead = acos((pow(lea, 2) + pow(l1, 2) - pow(l2, 2)) / (2 * lea * l1));
//	
//	*Beforeangle = (jiaoeba + jiaoebc) * 180 / M_PI;
//	*Afteruangle = (jiaoeab + jiaoead) * 180 / M_PI;
//}

///*
//Mi_int 小米电机初始化函数
//*/
//void Mi_int(){
//	int i_number;
//		for(i_number=0;i_number<=3;i_number++){
//				XMI_MOTOR[i_number].CAN_ID=i_number;
//			 	init_cybergear(&XMI_MOTOR[i_number],i_number+1, 1);			
//		}
//		vTaskDelay(2000);
//	 for(i_number=0;i_number<=3;i_number++){
//				set_Limit_speed_cybergear(&XMI_MOTOR[i_number],0.5);
//				set_position_cybergear(&XMI_MOTOR[i_number],5);
//		}	 
//	 vTaskDelay(2000);
//	 for(i_number=0;i_number<=3;i_number++){
//				set_zero_cybergear(&XMI_MOTOR[i_number]);
//				set_Limit_speed_cybergear(&XMI_MOTOR[i_number],1);
//				set_position_cybergear(&XMI_MOTOR[i_number],0);
//		}
//	
//}
//void leg_controlint(){
//		Mi_int();
//}

//void led_RGB_flow_task(void const * argument)
//{		
//		leg_controlint();
//    while(1)
//    {
//			radians = angle * (M_PI / 180.0); // 转换为弧度
//			//set_Limit_speed_cybergear(&XMI_MOTOR[0],1);	
//			set_position_cybergear(&XMI_MOTOR[0],radians);
//        }
//}


