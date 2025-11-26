#include "gait.h"
#include "matrix.h"
#include "pwm.h"
#include "uart.h"
#include "timer.h"
#include "SV.h"
#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#define PI 3.1415926

#define StancePullHight 6				//10
#define StancePullHightDiag -4
#define transferForceX 5
#define TrialCorrectionHeight 5.0

#define ProbingDistanceX 0//5.0
#define ProbingDistanceYL 0//5.0
#define ProbingDistanceYR 0//-5.0
#define ProbingDistanceZ 5.0

#define ProbingDistanceX2 3.0
#define ProbingDistanceYL2 3.0
#define ProbingDistanceYR2 -3.0
#define ProbingDistanceZ2 3.0

//#define pressureThresholdLF 65535;
//#define pressureThresholdRF 65535;
//#define pressureThresholdLH 65535;
//#define pressureThresholdRH 65535;

#define pressureThresholdLF 40000;
#define pressureThresholdRF 40000;
#define pressureThresholdLH 40000;
#define pressureThresholdRH 40000;

#define ProbingTimes 20
struct CreepMotionControl mc, transition;
// 0-trot_90;	1-amble_90; 2-trot_180; 3-amble_180; 
// 4-tort Outer curved; 5-amble Outer curved; 6-tort Inner curved; 7-amble Inner curved;
// 8-amble_90 back; 9-tort_180 turn; 10-amble_180 turn;12-ground,13-20min
int gaitModeBuffer = 0X02;
uint16_t pressureThreshold[4];
int updateStatus, statusNum, runFlag,controlRunFlag;
float timeGaitBuffer, targetCoMVelocityBuffer[3], pressHightBuffer[4];
float lastZ[4];
bool isProbingMode;
bool isSecendTrial;
bool isSecendUp;
int manualControl;
float legv_rate[4]={0};
float ftsZeroSet[12]= {//0	 
2, 0, 6,
0, 0, 0,
0, -4,-2,
-2, 0, 0
};

float offset90[12]= {0

};
float offset180[12]={//0
/*
	涵道内曲面姿态-Y
 */
//-4, -4, -4,
//-4, -8, -4,
//12, -4, 0,
//8, -10, 0
//	
/*
	涵道内曲面姿态+X
 */
//-4, -4, 0,
//-4, -10, -8,
//12, -4,4,
//8, -10, -4
//	
	/* 
	前伸
	*/
	
//8, -4, 0,
//8, -10, -8,
//12, -4,4,
//8, -10, -4

/*
	180°倒置面姿态
	*/
-4, -4, 0,
-4, -8, 0,
8, -4, 0,
8, -8, 0
};
float offset180Turn[12]={	0

};
float offsetGround[12]={	0

};

float offsetkeep180[12]={	0

};

/**
 * @brief Initial of parameters, calculate offset of motors from offset of foot position and set joint position.
 * 
 * @param p 
 * @param gaitMode 
 */
void CLASSMC_initiation(struct_MC *p, int gaitMode)
{
float offset[12];
p->times = 0;
p->width = 35;//60.0;
p->length = 70.0;
p->L1 = 45;
p->L2 = 50;		
p->L2_f = 50;		//f
p->L2_h = 60;	//h
p->L3 = 22;  
p->timePeriod = 0.020;
p->presentTime = 0;
p->gaitMode = gaitMode;
for(int i=0;i<4;i++) p->isSuction[i]=3;
pressureThreshold[0]=pressureThresholdLF;
pressureThreshold[1]=pressureThresholdRF;
pressureThreshold[2]=pressureThresholdLH;
pressureThreshold[3]=pressureThresholdRH;
for(int i=0;i<4;i++)
	for(int j=0;j<3;j++)
		p->downwardProbingDis[i][j] = 0;
switch(p->gaitMode)
{
case 0x00:	//	offset of initial position	in 90 degrees	; Trot
	p->timeGait = 3.2;
	float timeForSwingPhase0[]={ 	8*p->timeGait/16, 	15*p->timeGait/16,	
																0, 		 							7*p->timeGait/16,		
																0, 	 	 							7*p->timeGait/16,		
																8*p->timeGait/16, 	15*p->timeGait/16};
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase0); 
	float pressHightBuffer0[4]={14, 14, 10, 10};	//16, 16, 12, 12
	float stepHightBuffer0[4]={20,20,25,25};		//20, 20, 25, 25
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer0[i];
		p->stepHight[i] = stepHightBuffer0[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset90[i];
	p->targetCoMVelocity.element[0][0] = 13;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x01:	//	offset of initial position	in 90 degrees	; Amble
	p->timeGait = 8;
	float timeForSwingPhase1[]={ 	8*p->timeGait/16, 		11*p->timeGait/16,		
																0,		 		 						3*p->timeGait/16,		
																12*p->timeGait/16, 		15*p->timeGait/16,		
																4*p->timeGait/16, 		7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase1); 
	float pressHightBuffer1[4]={14, 16, 16, 16};//16, 16, 12, 12
	float stepHightBuffer1[4]={35, 35, 25, 25};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer1[i];
		p->stepHight[i] = stepHightBuffer1[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset90[i];		
	p->targetCoMVelocity.element[0][0] = 3;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x02:	//	offset of initial position	in 180 degrees	; Tort
	p->timeGait = 4;
	float timeForSwingPhase2[]={ 	8*p->timeGait/16, 	16*p->timeGait/16,	
																0, 		 							8*p->timeGait/16,		
																0, 	 	 							8*p->timeGait/16,		
																8*p->timeGait/16, 	16*p->timeGait/16};
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase2); 
	float pressHightBuffer2[4]={10, 10, 12, 12};//{16, 18, 16, 18};
	float stepHightBuffer2[4]={12, 20, 22, 14};//{12, 12, 14, 14};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer2[i];
		p->stepHight[i] = stepHightBuffer2[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset180[i];
	p->targetCoMVelocity.element[0][0] = 10;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x03:	//	offset of initial position	in 180 degrees	; Amble
	p->timeGait = 8;
	float timeForSwingPhase3[]={ 	8*p->timeGait/16, 	11*p->timeGait/16,		
																0,		 		 					3*p->timeGait/16,		
																12*p->timeGait/16, 	15*p->timeGait/16,		
																4*p->timeGait/16, 	7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase3); 
	float pressHightBuffer3[4]={14, 22, 20, 16};//{16, 22, 16, 18};
	float stepHightBuffer3[4]={14, 14, 16, 16};//{16, 16, 18, 18};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer3[i];
		p->stepHight[i] = stepHightBuffer3[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset180[i];
	p->targetCoMVelocity.element[0][0] = 4;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x04:	//	outer curved surface with 90 degrees	; Tort
	p->timeGait = 4;
	float timeForSwingPhase4[]={ 	8*p->timeGait/16, 	15*p->timeGait/16,	
																0, 		 							7*p->timeGait/16,		
																0, 	 	 							7*p->timeGait/16,		
																8*p->timeGait/16, 	15*p->timeGait/16};
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase4); 
	float pressHightBuffer4[4]={10, 10, 10, 10};
	float stepHightBuffer4[4]={20, 29, 20, 25};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer4[i];
		p->stepHight[i] = stepHightBuffer4[i];
	}
	float tortOutCurve90[]={
	-2,0,-10,
	-2,-0,-10,
	-2,0,-10,
	-2,-0,-10 };
	for (int i = 0; i < 12; i++)
		offset[i] = offset90[i] + tortOutCurve90[i];		
	p->targetCoMVelocity.element[0][0] = 10;
	p->targetCoMVelocity.element[1][0] = 6;
	p->targetCoMVelocity.element[2][0] = 4.2 *3.1415/180.0;
	break;
case 0x05:	//	outer curved surface with 90 degrees	; Amble
	p->timeGait = 8;
	float timeForSwingPhase5[]={ 	8*p->timeGait/16, 		11*p->timeGait/16,		
																0,		 		 						3*p->timeGait/16,		
																12*p->timeGait/16, 		15*p->timeGait/16,		
																4*p->timeGait/16, 		7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase5); 
	float pressHightBuffer5[4]={12, 12, 12, 12};
	float stepHightBuffer5[4]={25, 25, 25, 25};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer5[i];
		p->stepHight[i] = stepHightBuffer5[i];
	}
	float ambleOutCurve90[]={
	-2,0,-10,
	-2,-0,-10,
	-2,0,-10,
	-2,-0,-10 };
	for (int i = 0; i < 12; i++)
		offset[i] = offset90[i] + ambleOutCurve90[i];		
	p->targetCoMVelocity.element[0][0] = 3;
	p->targetCoMVelocity.element[1][0] = 1;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x06:	// inner curved surface	; Tort
	p->timeGait = 4;
	float timeForSwingPhase6[]={ 	8*p->timeGait/16, 	15*p->timeGait/16,	
																0, 		 							7*p->timeGait/16,		
																0, 	 	 							7*p->timeGait/16,		
																8*p->timeGait/16, 	15*p->timeGait/16};
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase6); 
	float pressHightBuffer6[4]={12, 12, 12, 12};
	float stepHightBuffer6[4]={25, 25, 25, 25};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer6[i];
		p->stepHight[i] = stepHightBuffer6[i];
	}
	float tortInnerCurve[]={
	0,0,10,
	0,0,10,
	0,6,16,
	0,-6,16};
	for (int i = 0; i < 12; i++)
		offset[i] = offset90[i] + tortInnerCurve[i];		
	p->targetCoMVelocity.element[0][0] = 10;
	p->targetCoMVelocity.element[1][0] = 4;
	p->targetCoMVelocity.element[2][0] = 3.0 *3.1415/180.0;
	break;
case 0x07:	//	inner curved surface ; Amble
	p->timeGait = 8;
	float timeForSwingPhase7[]={ 	8*p->timeGait/16, 		11*p->timeGait/16,		
																0,		 		 						3*p->timeGait/16,		
																12*p->timeGait/16, 		15*p->timeGait/16,		
																4*p->timeGait/16, 		7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase7); 
	float pressHightBuffer7[4]={12, 12, 12, 12};
	float stepHightBuffer7[4]={25, 25, 25, 25};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer7[i];
		p->stepHight[i] = stepHightBuffer7[i];
	}
	float ambleInnerCurve[]={
	0,0,10,
	0,0,10,
	0,6,16,
	0,-6,16};
	for (int i = 0; i < 12; i++)
		offset[i] = offset90[i] + ambleInnerCurve[i];		
	p->targetCoMVelocity.element[0][0] = 3;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x08:		//	 90 degrees	; Amble ; back
	p->timeGait = 8;
	float timeForSwingPhase8[]={ 	8*p->timeGait/16, 		11*p->timeGait/16,		
																0,		 		 						3*p->timeGait/16,		
																12*p->timeGait/16, 		15*p->timeGait/16,		
																4*p->timeGait/16, 		7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase8); 
	float pressHightBuffer8[4]={16, 16, 16, 16};//16, 16, 12, 12
	float stepHightBuffer8[4]={25, 25, 25, 25};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer8[i];
		p->stepHight[i] = stepHightBuffer8[i];
	}
	for(int i = 0; i < 12; i++)
		offset[i] = offset90[i];		
	for(int i = 0; i < 4; i++)
		offset[i*3] = -1 * offset[i*3];
	p->targetCoMVelocity.element[0][0] = -3.0;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0x09:			//    180 degrees	; Tort	;	turn
	p->timeGait = 4;
	float timeForSwingPhase9[]={  8*p->timeGait/16, 	15*p->timeGait/16,	
																0, 		 							7*p->timeGait/16,		
																0, 	 	 							7*p->timeGait/16,		
																8*p->timeGait/16, 	15*p->timeGait/16};
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase9); 
	float pressHightBuffer9[4]={14, 14, 12, 12};
	float stepHightBuffer9[4]={19, 19, 8, 8};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer9[i];
		p->stepHight[i] = stepHightBuffer9[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset180Turn[i];
	p->targetCoMVelocity.element[0][0] = 0;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 8 *3.1415/180.0;	// alpha (radian)
	break;
case 0x0A:			//    180 degrees	; Amble	;	turn
	p->timeGait = 8;
	float timeForSwingPhase10[]={ 8*p->timeGait/16, 	11*p->timeGait/16,		
																0,		 		 					3*p->timeGait/16,		
																12*p->timeGait/16, 	15*p->timeGait/16,		
																4*p->timeGait/16, 	7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase10); 
	float pressHightBuffer10[4]={12, 12, 15, 16};	//12, 12, 12, 12
	float stepHightBuffer10[4]={14, 14, 16, 16};	//12, 12, 8, 8
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer10[i];
		p->stepHight[i] = stepHightBuffer10[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset180Turn[i];
	p->targetCoMVelocity.element[0][0] = 0;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0 *3.1415/180.0;	// alpha (radian)
	break;
case 0x0B:			//    ground gait;
p->timeGait = 8;
float timeForSwingPhase11[]={ 8*p->timeGait/16, 	11*p->timeGait/16,		
															0,		 		 					3*p->timeGait/16,		
															12*p->timeGait/16, 	15*p->timeGait/16,		
															4*p->timeGait/16, 	7*p->timeGait/16};	
MatSetVal(&p->timeForSwingPhase, timeForSwingPhase11); 
float pressHightBuffer11[4]={0, 0, 0, 0};	//12, 12, 12, 12
float stepHightBuffer11[4]={20, 20, 20, 20};	//12, 12, 8, 8
for(int i=0; i<4; i++)
{
	p->pressHight[i] = pressHightBuffer11[i];
	p->stepHight[i] = stepHightBuffer11[i];
}
for (int i = 0; i < 12; i++)
	offset[i] = offsetGround[i];
p->targetCoMVelocity.element[0][0] = 45.0;
p->targetCoMVelocity.element[1][0] = 0;
p->targetCoMVelocity.element[2][0] = 0;	// alpha (radian)
break;
case 0x0C:			//    ground gait TROT;
p->timeGait = 1.2;
float timeForSwingPhase12[]={ 8*p->timeGait/16, 	15*p->timeGait/16,	
																0, 		 							7*p->timeGait/16,		
																0, 	 	 							7*p->timeGait/16,		
																8*p->timeGait/16, 	15*p->timeGait/16};
MatSetVal(&p->timeForSwingPhase, timeForSwingPhase12); 
float pressHightBuffer12[4]={0, 0, 0, 0};	//12, 12, 12, 12
float stepHightBuffer12[4]={20, 20, 20, 20};	//12, 12, 8, 8
for(int i=0; i<4; i++)
{
	p->pressHight[i] = pressHightBuffer12[i];
	p->stepHight[i] = stepHightBuffer12[i];
}
for (int i = 0; i < 12; i++)
	offset[i] = offsetGround[i];
p->targetCoMVelocity.element[0][0] = 90.0;
p->targetCoMVelocity.element[1][0] = 0;
p->targetCoMVelocity.element[2][0] = 0.25;	// alpha (radian)
break;

case 0x0D:	//	offset of initial position	in 180 degrees	; Amble---20min test mode
	p->timeGait = 8;
	float timeForSwingPhase14[]={ 	8*p->timeGait/16, 	11*p->timeGait/16,		
																0,		 		 					3*p->timeGait/16,		
																12*p->timeGait/16, 	15*p->timeGait/16,		
																4*p->timeGait/16, 	7*p->timeGait/16};	
	MatSetVal(&p->timeForSwingPhase, timeForSwingPhase3); 
	float pressHightBuffer14[4]={10, 10, 10, 10};//{16, 22, 16, 18};
	float stepHightBuffer14[4]={14, 14, 16, 16};//{16, 16, 18, 18};
	for(int i=0; i<4; i++)
	{
		p->pressHight[i] = pressHightBuffer14[i];
		p->stepHight[i] = stepHightBuffer14[i];
	}
	for (int i = 0; i < 12; i++)
		offset[i] = offset180[i];
	p->targetCoMVelocity.element[0][0] = 1;
	p->targetCoMVelocity.element[1][0] = 0;
	p->targetCoMVelocity.element[2][0] = 0;
	break;
case 0xFF:	//	offset of initial position
	float offsetFF[12]={ 0 };
	for(int i=0; i<12; i++)
		offset[i] = offsetFF[i];
	break;
}

float t_shoulderPos[]={p->length/2, p->width/2, 0, p->length/2, -p->width/2, 0, -p->length/2, p->width/2, 0, -p->length/2, -p->width/2, 0}; // X-Y-Z-alpha: LF, RF, LH, RH
MatSetVal(&p->shoulderPos,t_shoulderPos);

float tempFtsPos[]={		
p->L2_f, p->L1, -p->L3, 
p->L2_f, -p->L1, -p->L3,
-p->L2_h, p->L1, -p->L3,
-p->L2_h, -p->L1, -p->L3};
MatSetVal(&p->ftsPos,tempFtsPos);
if(p->gaitMode==0x0B||p->gaitMode==0x0C)
{
p->swingStatusTimeFactor[0] = 0;
p->swingStatusTimeFactor[1] = 0;
p->swingStatusTimeFactor[2] = 0.5;
p->swingStatusTimeFactor[3] = 1;
p->swingStatusTimeFactor[4] = 1;
// p->swingStatusTimeFactor[1] = 0.5;
// p->swingStatusTimeFactor[2] = 0.9;
// p->swingStatusTimeFactor[3] = 0.94;
// p->swingStatusTimeFactor[4] = 0.96;
p->swingStatusTimeFactor[5] = 1;
p->swingStatusTimeFactor[6] = 1;
}
else if (p->gaitMode==0x0D)
{
p->swingStatusTimeFactor[0] = 0;
p->swingStatusTimeFactor[1] = 0.12;
p->swingStatusTimeFactor[2] = 0.52;
p->swingStatusTimeFactor[3] = 0.72;
p->swingStatusTimeFactor[4] = 0.80;
// p->swingStatusTimeFactor[1] = 0.5;
// p->swingStatusTimeFactor[2] = 0.9;
// p->swingStatusTimeFactor[3] = 0.94;
// p->swingStatusTimeFactor[4] = 0.96;
p->swingStatusTimeFactor[5] = 0.92;
p->swingStatusTimeFactor[6] = 1;
}
else 
{
p->swingStatusTimeFactor[0] = 0;
p->swingStatusTimeFactor[1] = 0;
p->swingStatusTimeFactor[2] = 0.4;
p->swingStatusTimeFactor[3] = 0.6;
p->swingStatusTimeFactor[4] = 0.68;
// p->swingStatusTimeFactor[1] = 0.5;
// p->swingStatusTimeFactor[2] = 0.9;
// p->swingStatusTimeFactor[3] = 0.94;
// p->swingStatusTimeFactor[4] = 0.96;
p->swingStatusTimeFactor[5] = 0.92;
p->swingStatusTimeFactor[6] = 1;
} 
for(int legNum=0; legNum<4; legNum++)	// time for swingphase 
{
	p->timeForSwing.element[legNum][0] = fabs(p->timeForSwingPhase.element[legNum][1] - p->timeForSwingPhase.element[legNum][0]); 
	p->angleForShoulder[legNum] =  0;
	p->legRunTimes[legNum] = 0;
	p->legRunTimesBuffer[legNum] = 0;
	for(int i=1; i<7; i++)
	p->statusTimesBuffer[legNum][i] = floor(p->timeForSwing.element[legNum][0] * (p->swingStatusTimeFactor[i] - p->swingStatusTimeFactor[i-1])/ p->timePeriod );
	p->statusTimesBuffer[legNum][0] = floor((p->timeGait - p->timeForSwing.element[legNum][0]) / p->timePeriod);
	if(p->presentTime - p->timeForSwingPhase.element[legNum][0] >=  0 &&  p->presentTime - p->timeForSwingPhase.element[legNum][0] <  p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[1] + p->timePeriod/2)
	{
		p->legStatus[legNum] = 1;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][0] +  p->timeForSwing.element[legNum][0]*(p->swingStatusTimeFactor[1] - p->swingStatusTimeFactor[0]) - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime - p->timeForSwingPhase.element[legNum][0] > p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[1] + p->timePeriod/2 && p->presentTime-p->timeForSwingPhase.element[legNum][0] < p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[2] + p->timePeriod/2)
	{
		p->legStatus[legNum] = 2;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][0] +  p->timeForSwing.element[legNum][0]*(p->swingStatusTimeFactor[2] - p->swingStatusTimeFactor[1]) - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime - p->timeForSwingPhase.element[legNum][0] > p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[2] + p->timePeriod/2 && p->presentTime-p->timeForSwingPhase.element[legNum][0] < p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[3] + p->timePeriod/2)
	{
		p->legStatus[legNum] = 3;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][0] +  p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[3]- p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime - p->timeForSwingPhase.element[legNum][0] > p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[3] + p->timePeriod/2 && p->presentTime - p->timeForSwingPhase.element[legNum][0] < p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[4] + p->timePeriod/2)
	{
		p->legStatus[legNum] = 4;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][0] +  p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[4] - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime - p->timeForSwingPhase.element[legNum][0] > p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[4] + p->timePeriod/2 && p->presentTime < p->timeForSwingPhase.element[legNum][1] + p->timePeriod/2)
	{  
		p->legStatus[legNum] = 5;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][1] - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime - p->timeForSwingPhase.element[legNum][0] > p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[5] + p->timePeriod/2 && p->presentTime < p->timeForSwingPhase.element[legNum][1] + p->timePeriod/2)
	{  
		p->legStatus[legNum] = 6;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][1] - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
		else if(p->presentTime - p->timeForSwingPhase.element[legNum][0] > p->timeForSwing.element[legNum][0] * p->swingStatusTimeFactor[6] + p->timePeriod/2 && p->presentTime < p->timeForSwingPhase.element[legNum][1] + p->timePeriod/2)
	{  
		p->legStatus[legNum] = 7;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][1] - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime  < p->timeForSwingPhase.element[legNum][0] + p->timePeriod/2)
	{
		p->legStatus[legNum] = 0;
		p->statusTimes[legNum] = floor((p->timeForSwingPhase.element[legNum][0] - p->presentTime) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	else if(p->presentTime > p->timeForSwingPhase.element[legNum][1] - p->timePeriod/2)
	{
		p->legStatus[legNum] = 0;
		p->statusTimes[legNum] = floor((p->timeGait - p->presentTime + p->timeForSwingPhase.element[legNum][0]) / p->timePeriod);
		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
	}
	for (int k = 0; k < 7; k++)
		p->legRunTimesBuffer[legNum] += p->statusTimesBuffer[legNum][k];
}
/*	calculate initial offset of motors and set initial position	*/
MatSetVal(&p->motorOffset,ftsZeroSet); 
MatAdd(&p->motorOffset, &p->ftsPos, &p->ftsPos);
MatZeros(&p->motorOffset);
CLASSMC_inverseKinematics(p);
MatCopy(&p->motorPos, &p->motorOffset);

MatSetVal(&p->ftsPosOffset,offset); 
MatSetVal(&p->ftsPos,tempFtsPos);
MatAdd(&p->ftsPosOffset, &p->ftsPos, &p->ftsPos);
MatAdd(&p->ftsPos, &p->shoulderPos, &p->footPos);
MatCopy(&p->ftsPos, &p->ftsPosOffset);
MatCopy(&p->ftsPos, &p->stancePhaseStartPos);
MatCopy(&p->ftsPos, &p->stancePhaseEndPos);
MatZeros(&p->comPos);
for(int i=0;i<4;i++)
	MatZeros(&p->legComPos[i]);
}

/**
 * @brief Allocate memory for matrix in struct_MC.
 * Must before initiation.
 * @param p 
 */
void CLASSMC_defMatrix(struct_MC *p)
{
MatCreate(&p->timeForSwingPhase, 4, 2);// startTime, endTime: LF, RF, LH, RH
MatCreate(&p->timeForSwing, 4, 1);  
MatCreate(&p->targetCoMVelocity, 3, 1);  // X, Y , alpha c in world cordinate 3x1
MatCreate(&p->comPos, 3, 1);  
for(int i=0;i<4;i++)
MatCreate(&p->legComPos[i],3,1);
MatCreate(&p->shoulderPos,4,3);  // X-Y: LF, RF, LH, RH
MatCreate(&p->footPos,4,3);
MatCreate(&p->ftsPosOffset, 4, 3);
MatCreate(&p->motorPos,4,3);
MatCreate(&p->motorOffset,4,3);
MatCreate(&p->ftsPos,4,3);
MatCreate(&p->stancePhaseStartPos,4,3);
MatCreate(&p->stancePhaseEndPos,4,3);
MatCreate(&p->swingPhaseVelocity, 4, 3);
}
/**
 * @brief Free the memory of struct_MC.
 * 
 * @param p 
 */
void CLASSMC_freeMatrix(struct_MC *p)
{
MatDelete(&p->timeForSwingPhase);// startTime, endTime: LF, RF, LH, RH
MatDelete(&p->timeForSwing);
MatDelete(&p->targetCoMVelocity);  // X, Y , alpha c in world cordinate
MatDelete(&p->comPos); 
for(int i=0;i<4;i++)
MatDelete(&p->legComPos[i]);
MatDelete(&p->shoulderPos);  // X-Y: LF, RF, LH, RH
MatDelete(&p->footPos);
MatDelete(&p->ftsPosOffset);
MatDelete(&p->motorPos);
MatDelete(&p->motorOffset);
MatDelete(&p->ftsPos);
MatDelete(&p->stancePhaseStartPos);
MatDelete(&p->stancePhaseEndPos);
MatDelete(&p->swingPhaseVelocity);
}
/**
 * @brief Set all three kinds of velocity to struct_MC *p, with amplitude limiting.
 * The limit depends on the max time of stance phase. 
 * @param p struct_MC
 * @param val Velocity of x,y,alpha
 */
void CLASSMC_setCoMVel(struct_MC *p, float* val)
{
float xMax, yMax, aMax, swingTimeMin=p->timeForSwing.element[0][0];
for(int i=1; i<4; i++)
	swingTimeMin = (p->timeForSwing.element[i][0] < swingTimeMin) ? p->timeForSwing.element[i][0] : swingTimeMin;

xMax = 39 / (p->timeGait - swingTimeMin); // 78*1*8/16
yMax = 26.0 / (p->timeGait - swingTimeMin);
aMax = 0.8 / (p->timeGait - swingTimeMin); // 0.8=20*3.14/180*4*9/16

if(val[0] > xMax) val[0] = xMax;
else if(val[0] < -xMax) val[0] = -xMax;
if(val[1] > yMax) val[1] = yMax;
else if(val[1] < -yMax) val[1] = -yMax;
if(val[2] > aMax) val[2] = aMax;
else if(val[2] < -aMax) val[2] = -aMax;

MatSetVal(&p->targetCoMVelocity,val);
}

/**
 * 
 * @brief Regulation and control of attitude in stance phase, with the gaitMode inside struct_MC *p.
 * changing footPos
 * @param p 
 * @param legNum 
 */
void CLASSMC_attitudeRegulation(struct_MC *p, int legNum)
{
//	make body close to the surface in tort 
if( p->gaitMode == 2 || p->gaitMode == 5 || p->gaitMode == 9)//
{
	if(p->legStatus[0] == 3 || p->legStatus[1] == 3 || p->legStatus[2] == 3 || p->legStatus[3] == 3)
		p->footPos.element[legNum][2] += (StancePullHight -2.0) / p->timeForSwing.element[legNum][0] / (p->statusTimesBuffer[legNum][3] + p->statusTimesBuffer[legNum][4]);
	if(p->legStatus[0] == 4 || p->legStatus[1] == 4 || p->legStatus[2] == 4 || p->legStatus[3] == 4)
		p->footPos.element[legNum][2] += (StancePullHight -2.0) / p->timeForSwing.element[legNum][0] / (p->statusTimesBuffer[legNum][3] + p->statusTimesBuffer[legNum][4]);
	if(p->legStatus[0] == 6 || p->legStatus[1] == 6 || p->legStatus[2] == 6 || p->legStatus[3] == 6)	
		p->footPos.element[legNum][2] -= (StancePullHight -2.0) / p->timeForSwing.element[legNum][0] / p->statusTimesBuffer[legNum][6]; 
}
//	make body close to the surface in amble 
if( p->gaitMode == 3 || p->gaitMode == 10||p->gaitMode ==0X0D )	// || p->gaitMode == 5
{
	float stancePull[4]={StancePullHight,StancePullHight,StancePullHight,StancePullHight};
	int swingLeg;
	for(int i=0;i<4;i++)
	{
		if(p->legStatus[i] != 0)
		{
				stancePull[3-i] = StancePullHightDiag;	// [3-legNum] mean to diagnal leg
				swingLeg=i;
		}
	}
	
	if(p->legStatus[swingLeg]==3&&p->statusTimes[swingLeg]>0)
		p->footPos.element[legNum][2] += stancePull[legNum] /  (p->statusTimesBuffer[swingLeg][3] + p->statusTimesBuffer[swingLeg][4]);
	if(p->legStatus[swingLeg]==4&&p->statusTimes[swingLeg]>0)
		p->footPos.element[legNum][2] += stancePull[legNum] /  (p->statusTimesBuffer[swingLeg][3] + p->statusTimesBuffer[swingLeg][4]);
	if(p->legStatus[swingLeg]==6&&p->statusTimes[swingLeg]>0)
		p->footPos.element[legNum][2] -= stancePull[legNum] /  p->statusTimesBuffer[swingLeg][6]; 
}
/*	Don't use p->presentTime.
// transfer force	for trot 90 
if( p->gaitMode == 0 )
if((p->legStatus[0] + p->legStatus[1] + p->legStatus[2] + p->legStatus[3]) == 0) // all foot in stance phase
{
	// cloud run in ini
	float max = p->timeForSwingPhase.element[0][1]; 
	int maxIndex = 0; 
	for(int n=1; n<4; n++)
	{
		if(p->timeForSwingPhase.element[n][1] > max)
		{
			max = p->timeForSwingPhase.element[n][1];
			maxIndex = n;
		}					
	}// cloud run in ini
	// find the leg that would in the swing phase
	if( p->presentTime > p->timeForSwingPhase.element[maxIndex][1] )	
	{
		if(maxIndex<2)
		{
			if(legNum == maxIndex + 2)
				p->footPos.element[legNum][0] +=  transferForceX / p->timeGait * p->timePeriod *16;
		}
		else
		{
			if(legNum == maxIndex - 2)
				p->footPos.element[legNum][0] +=  transferForceX / p->timeGait * p->timePeriod *16;
		}
	}
	else
	{
		float fmin = fabs(p->presentTime - p->timeForSwingPhase.element[0][0]);
		int minIndex=0;
		for(int n=1; n<4; n++)
		{
			if(fabs(p->presentTime - p->timeForSwingPhase.element[n][0]) < fmin)
			{
				fmin = fabs(p->presentTime - p->timeForSwingPhase.element[n][0]);
				minIndex = n;
			}					
		}
		if(legNum == minIndex )
			p->footPos.element[legNum][0] +=  transferForceX / p->timeGait * p->timePeriod *16;
	}
}
// transfer force	for amble 90 	
if( p->gaitMode == 1 )
{
	if((p->legStatus[0] + p->legStatus[1] + p->legStatus[2] + p->legStatus[3]) == 0) // all foot in stance phase
	{
		// cloud run in ini
		float max = p->timeForSwingPhase.element[0][1]; 
		int maxIndex = 0; 
		for(int n=1; n<4; n++)
		{
			if(p->timeForSwingPhase.element[n][1] > max)
			{
				max = p->timeForSwingPhase.element[n][1];
				maxIndex = n;
			}					
		}
		float min = p->timeForSwingPhase.element[0][1]; 
		int minIndex = 0; 
		for(int n=1; n<4; n++)
		{
			if(p->timeForSwingPhase.element[n][1] < min)
			{
				min = p->timeForSwingPhase.element[n][1];
				minIndex = n;
			}					
		}	// cloud run in ini
		// find the leg that would in the swing phase
		if( p->presentTime > p->timeForSwingPhase.element[maxIndex][1] )	
		{
			if(legNum == minIndex)
				p->footPos.element[legNum][0] +=  transferForceX / p->timeGait * p->timePeriod *16;
		}
		else
		{
			float fmin = fabs(p->presentTime - p->timeForSwingPhase.element[0][0]);
			int minIndex=0;
			for(int n=1; n<4; n++)
			{
				if(fabs(p->presentTime - p->timeForSwingPhase.element[n][0]) < fmin)
				{
					fmin = fabs(p->presentTime - p->timeForSwingPhase.element[n][0]);
					minIndex = n;
				}					
			}
			if(legNum == minIndex )
				p->footPos.element[legNum][0] +=  transferForceX / p->timeGait * p->timePeriod *16;
		}
	}
}
*/
}
/**
 * @brief Run next step per timePeriod.
 * 
 * @param p 
 */
void CLASSMC_nextStep(struct_MC *p)
{
int stopTimes=1;
int legNum=0;
if(p->times>=0)
{
float rate[3]={1};	
float v_rate[2]={1};
float velocitybias[2]={0};
for( legNum=0; legNum<4; legNum++)  // run all 4 legs
{   
	if(fabs(p->targetCoMVelocity.element[0][0])-0.1>0&&fabs(p->targetCoMVelocity.element[1][0])-0.1<0) // x
	{
		if(legNum==0)
		{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0; //-0.2y,  -0.7 xy=2,
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
		}
		if(legNum==1)
		{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
		}
		if(legNum==2)
		{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
		}
		if(legNum==3)
		{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0;   
		v_rate[1] = 0;   
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
		}
	}
	else if(fabs(p->targetCoMVelocity.element[0][0])-0.1<0&&fabs(p->targetCoMVelocity.element[1][0])-0.1>0){
		if(p->targetCoMVelocity.element[1][0]>0){//+Y
			if(legNum==0)
			{
			rate[0]=1.0;
			rate[1]=1.0;
			v_rate[0] = 0.6;
			v_rate[1] = 0; //-0.2y,  -0.7 xy=2,
			velocitybias[0]=p->timePeriod * 2;
			velocitybias[1]=p->timePeriod * 2;
			}
			if(legNum==1)
			{
			rate[0]=1;
			rate[1]=1.0;
			v_rate[0] = 0;
			v_rate[1] = -0.2;
			velocitybias[0]=p->timePeriod * 2;
			velocitybias[1]=p->timePeriod * 2;
			}
			if(legNum==2)
			{
				rate[0]=1;
				rate[1]=1;
				v_rate[0] = 0.6;
				v_rate[1] = 0.2;
				velocitybias[0]=p->timePeriod * 2;
				velocitybias[1]=p->timePeriod * 2;
			}
			if(legNum==3)
			{
				rate[0]=1;
				rate[1]=1;
				v_rate[0] = 0;   
				v_rate[1] = 0;   
				velocitybias[0]=p->timePeriod * 2;
				velocitybias[1]=p->timePeriod * 2;
			}
		}
	else if(p->targetCoMVelocity.element[1][0]<=0){//-Y
		if(legNum==0)
	{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0.5;
		v_rate[1] = 0; //-0.2y,  -0.7 xy=2,
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
		if(legNum==1)
	{
		rate[0]=1;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
		if(legNum==2)
	{
		rate[0]=1;
		rate[1]=1;
		v_rate[0] = 0.5;
		v_rate[1] = 0.25;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
		if(legNum==3)
	{
		rate[0]=1;
		rate[1]=1;
		v_rate[0] = 0;   
		v_rate[1] = 0.25;   
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
	}
}
else if(fabs(p->targetCoMVelocity.element[0][0])-0.1>0&&p->targetCoMVelocity.element[1][0]-0.1<0){
	if(legNum==0)
	{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0.5;
		v_rate[1] = 0; //-0.2y,  -0.7 xy=2,
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
	if(legNum==1)
	{
		rate[0]=1;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
			if(legNum==2)
	{
		rate[0]=1;
		rate[1]=1;
		v_rate[0] = 0.5;
		v_rate[1] = 0.2;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
	if(legNum==3)
	{
		rate[0]=1;
		rate[1]=1;
		v_rate[0] = 0;   
		v_rate[1] = 0.2;   
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
}
else{
			if(legNum==0)
	{
		rate[0]=1.0;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0; //-0.2y,  -0.7 xy=2,
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
	if(legNum==1)
	{
		rate[0]=1;
		rate[1]=1.0;
		v_rate[0] = 0;
		v_rate[1] = 0;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
			if(legNum==2)
	{
		rate[0]=1;
		rate[1]=1;
		v_rate[0] = 0;
		v_rate[1] = 0;
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
	if(legNum==3)
	{
		rate[0]=1;
		rate[1]=1;
		v_rate[0] = 0;   
		v_rate[1] = 0;   
		velocitybias[0]=p->timePeriod * 2;
		velocitybias[1]=p->timePeriod * 2;
	}
}
	for(int i=0; i<2; i++)
	p->legComPos[legNum].element[i][0] += rate[i]*p->timePeriod * p->targetCoMVelocity.element[i][0]+v_rate[i]*velocitybias[i];
	p->legComPos[legNum].element[2][0] += p->timePeriod * p->targetCoMVelocity.element[2][0];
	if(p->legStatus[legNum] == 1)  // swing up, for compensating the distance of the downwardProbing phase
	{	
		p->statusTimes[legNum]--;
		p->isSuction[legNum]=0;
		if(p->statusTimes[legNum] < 0)
		{
			p->legStatus[legNum] = 2;
			p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[2]-p->swingStatusTimeFactor[1]));
			p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
			goto NEXTLEG2;
		}
		p->ftsPos.element[legNum][0] -= p->downwardProbingDis[legNum][0]/p->statusTimesBuffer[legNum][p->legStatus[legNum]];
		p->ftsPos.element[legNum][1] -= p->downwardProbingDis[legNum][1]/p->statusTimesBuffer[legNum][p->legStatus[legNum]];// l-f different // need changed
		p->ftsPos.element[legNum][2] +=  TrialCorrectionHeight / p->statusTimesBuffer[legNum][p->legStatus[legNum]];
	}					
		else if(p->legStatus[legNum] == 2)  // swing down, for compensating the distance of the stance phase
		{
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 3;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[3]-p->swingStatusTimeFactor[2]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto NEXTLEG2;
			}
			float t = p->statusTimesBuffer[legNum][2] + p->statusTimesBuffer[legNum][3];
			for(int i=0; i<3; i++)
				p->swingPhaseVelocity.element[legNum][i] = (p->stancePhaseStartPos.element[legNum][i] - p->stancePhaseEndPos.element[legNum][i]) / t;
			float upStepX = fabsf(p->stancePhaseEndPos.element[legNum][0] - p->stancePhaseStartPos.element[legNum][0]) * p->statusTimesBuffer[legNum][2] / t;   
			float upStepY = fabsf(p->stancePhaseEndPos.element[legNum][1] - p->stancePhaseStartPos.element[legNum][1]) * p->statusTimesBuffer[legNum][2] / t;
			
			p->ftsPos.element[legNum][0] += p->swingPhaseVelocity.element[legNum][0] ;	// compress distance(Velocity) in swing phase to 0.6*Tsw 
			p->ftsPos.element[legNum][1] += p->swingPhaseVelocity.element[legNum][1] ;

			/*	ftsPos.element[legNum][2] absolute value control */
			float y=fabsf(p->ftsPos.element[legNum][1] - p->stancePhaseEndPos.element[legNum][1]) - upStepY;
			float x=fabsf(p->ftsPos.element[legNum][0] - p->stancePhaseEndPos.element[legNum][0]) - upStepX;
			if(upStepY == 0 && upStepX==0)
				p->ftsPos.element[legNum][2] += p->stepHight[legNum] / p->statusTimesBuffer[legNum][p->legStatus[legNum]];
			else
				p->ftsPos.element[legNum][2] = -1 * p->stepHight[legNum]/(pow(upStepX,2)+pow(upStepY,2))*(pow(x,2)+pow(y,2)) + p->stepHight[legNum] + p->stancePhaseEndPos.element[legNum][2];	

		}
		else if(p->legStatus[legNum] == 3)  // preAttach phase
		{	
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 4;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[4]-p->swingStatusTimeFactor[3]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto NEXTLEG2;
			}
			p->ftsPos.element[legNum][0] += p->swingPhaseVelocity.element[legNum][0];
			p->ftsPos.element[legNum][1] += p->swingPhaseVelocity.element[legNum][1];
			p->ftsPos.element[legNum][2] -= p->stepHight[legNum] / p->statusTimesBuffer[legNum][p->legStatus[legNum]];
		}
		else if(p->legStatus[legNum] == 4)  // Attach phase
		{				
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0 )
			{
				p->legStatus[legNum] = 5;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[5]-p->swingStatusTimeFactor[4]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto NEXTLEG2;
			}

			p->ftsPos.element[legNum][0] -= p->timePeriod * p->targetCoMVelocity.element[0][0];	//	make the foot stationary relative to the ground on x, y
			p->ftsPos.element[legNum][1] -= p->timePeriod * p->targetCoMVelocity.element[1][0];
			p->ftsPos.element[legNum][2] -= (p->pressHight[legNum]) / p->statusTimesBuffer[legNum][p->legStatus[legNum]];//	down	
		

			if(adc[legNum]<pressureThreshold[legNum])
			p->isSuction[legNum]++;
			else p->isSuction[legNum]=0; 
		}
		
//		else if(p->legStatus[legNum] == 5)
//	{
//    	// 添加子状态机实现完整摆动周期
//    	static int subStatus[4] = {0, 0, 0, 0}; // 为四条腿分别记录子状态: 0=初始, 1=抬起, 2=前进, 3=下落, 4=接触
//    	static int tryCounters[4] = {0, 0, 0, 0}; // 记录每条腿的尝试次数
//    	static float origPosition[4][3]; // 记录原始位置, 用于重置位置
//    	const int MAX_TRIES = 3; // 最大重试次数
//    
//    // 检测吸附状态
//    if(adc[legNum] < pressureThreshold[legNum])
//	 {
//        p->isSuction[legNum]++;
//        // 如果连续检测到3次以上，认为吸附成功
//        if(p->isSuction[legNum] >= 3) 
//		{
//        // 成功吸附，重置子状态和计数器，继续正常状态转换
//            subStatus[legNum] = 0;
//            tryCounters[legNum] = 0;
//            
//        // 正常的状态5处理逻辑
//            p->statusTimes[legNum]--;
//            if(p->statusTimes[legNum] < 0) {
//                if(p->gaitMode != 0x0C) {
//                    sendAdhesionOnInf(legNum);
//                }
//                p->legStatus[legNum] = 6;
//                p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * 
//                                       (p->swingStatusTimeFactor[6]-p->swingStatusTimeFactor[5]));
//                p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
//                goto NEXTLEG2;
//            }
//        }
//    } else {
//        // 未检测到吸附点，重置吸附计数器
//        p->isSuction[legNum] = 0;
//        
//        // 如果子状态为0，表示第一次失败，记录原始位置并初始化子状态机
//        if(subStatus[legNum] == 0) {
//            origPosition[legNum][0] = p->ftsPos.element[legNum][0];
//            origPosition[legNum][1] = p->ftsPos.element[legNum][1];
//            origPosition[legNum][2] = p->ftsPos.element[legNum][2];
//            subStatus[legNum] = 1; // 进入抬升状态
//            tryCounters[legNum]++; // 增加尝试次数
//        }
//        
//        // 执行子状态机逻辑 - 完整摆动周期
//        float liftHeight = 10.0 + tryCounters[legNum] * 2.0; // 根据尝试次数增加抬升高度
//        float forwardOffset = 5.0 + tryCounters[legNum] * 3.0; // 根据尝试次数增加前进距离
//        int subCycles = 10; // 每个子状态的周期数
//        
//        switch(subStatus[legNum]) {
//            case 1: // 抬升阶段
//                p->ftsPos.element[legNum][2] += liftHeight / subCycles;
//                if(--subCycles <= 0) {
//                    subStatus[legNum] = 2;
//                    subCycles = 10;
//                }
//                break;
//                
//            case 2: // 前进阶段
//                // 根据机器人行进方向计算位移
//                if(p->targetCoMVelocity.element[0][0] > 0) {
//                    p->ftsPos.element[legNum][0] += forwardOffset / subCycles;
//                } else if(p->targetCoMVelocity.element[0][0] < 0) {
//                    p->ftsPos.element[legNum][0] -= forwardOffset / subCycles;
//                }
//                
//                if(p->targetCoMVelocity.element[1][0] > 0) {
//                    p->ftsPos.element[legNum][1] += forwardOffset / subCycles * 0.5;
//                } else if(p->targetCoMVelocity.element[1][0] < 0) {
//                    p->ftsPos.element[legNum][1] -= forwardOffset / subCycles * 0.5;
//                }
//                
//                if(--subCycles <= 0) {
//                    subStatus[legNum] = 3;
//                    subCycles = 10;
//                }
//                break;
//                
//            case 3: // 下降阶段 - 使用抛物线轨迹
//                {
//                    float progress = (10.0 - subCycles) / 10.0; // 0->1的进度
//                    // 抛物线轨迹，保持较慢的下降速度
//                    p->ftsPos.element[legNum][2] = origPosition[legNum][2] + liftHeight * (1 - progress * progress);
//                    
//                    if(--subCycles <= 0) {
//                        subStatus[legNum] = 4;
//                        subCycles = 10;
//                    }
//                }
//                break;
//                
//            case 4: // 接触阶段 - 下压以增强吸附
//                p->ftsPos.element[legNum][2] -= 1.5; // 额外下压以寻找吸附点
//                
//                // 接触阶段结束，检查是否达到最大尝试次数
//                if(--subCycles <= 0) {
//                    if(tryCounters[legNum] >= MAX_TRIES) {
//                        // 多次尝试失败，放弃当前吸附
//                        subStatus[legNum] = 0;
//                        tryCounters[legNum] = 0;
//                        controlRunFlag = 0;
//                        
//                        // 强制进入下一状态
//                        p->legStatus[legNum] = 6;
//                        p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * 
//                                               (p->swingStatusTimeFactor[6]-p->swingStatusTimeFactor[5]));
//                        p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
//                        goto NEXTLEG2;
//                    } else {
//                        // 重置为初始状态，准备下一次尝试
//                        subStatus[legNum] = 0;
//                    }
//                }
//                break;
//        }
//        
//        // 安全限制：防止腿部移动超出安全范围
//        float maxExploreRange = 20.0; // 最大探测范围(mm)
//        float maxDepthRange = 25.0;   // 最大下压深度(mm)
//        
//        // 如果超出安全范围，重新尝试或放弃
//        if(fabsf(p->ftsPos.element[legNum][0] - origPosition[legNum][0]) > maxExploreRange ||
//           fabsf(p->ftsPos.element[legNum][1] - origPosition[legNum][1]) > maxExploreRange ||
//           (origPosition[legNum][2] - p->ftsPos.element[legNum][2]) > maxDepthRange) {
//            
//            // 重置位置
//            p->ftsPos.element[legNum][0] = origPosition[legNum][0];
//            p->ftsPos.element[legNum][1] = origPosition[legNum][1];
//            p->ftsPos.element[legNum][2] = origPosition[legNum][2];
//            
//            // 如果这是最后一次尝试，则放弃
//            if(tryCounters[legNum] >= MAX_TRIES) {
//                subStatus[legNum] = 0;
//                tryCounters[legNum] = 0;
//                controlRunFlag = 0;
//                
//                p->legStatus[legNum] = 6;
//                p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * 
//                                         (p->swingStatusTimeFactor[6]-p->swingStatusTimeFactor[5]));
//                p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
//                goto NEXTLEG2;
//            }
//        }
//    }
//    
////     // 不减少原始状态5的计时器，让子状态机有足够的时间完成摆动
////     // 只有在成功吸附或放弃尝试时才会减少计时器
		 else if(p->legStatus[legNum] == 5)
		{
		 	p->statusTimes[legNum]--;
		 	if(p->statusTimes[legNum] < 0)
		 	{
		 			if(p->gaitMode!=0x0C)
		 		{
		 			if(p->isSuction[legNum]<3)
		 				controlRunFlag=0;
		 			else
						sendAdhesionOnInf(legNum);
		 		}
		 		p->legStatus[legNum] = 6;
		 		p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[6]-p->swingStatusTimeFactor[5]));
		 		p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
		 		goto NEXTLEG2;
		 	}
			if(adc[legNum]<pressureThreshold[legNum]) ///????
		 	p->isSuction[legNum]++;
		 	else p->isSuction[legNum]=0;
		}
		else if(p->legStatus[legNum] == 6)
		{
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 0;
				p->angleForShoulder[legNum] =  0;
				p->statusTimes[legNum] = floor((p->timeGait - p->timeForSwing.element[legNum][0]) / p->timePeriod);
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				/*	record the fst position of stance phase on start		*/
				for(int i=0; i<3; i++)
					p->stancePhaseStartPos.element[legNum][i] = p->ftsPos.element[legNum][i];   
				p->footPos.element[legNum][0] = p->ftsPos.element[legNum][0] + p->shoulderPos.element[legNum][0] + p->legComPos[legNum].element[0][0];
				p->footPos.element[legNum][1] = p->ftsPos.element[legNum][1] + p->shoulderPos.element[legNum][1] + p->legComPos[legNum].element[1][0];	
				p->footPos.element[legNum][2] = p->ftsPos.element[legNum][2] + p->shoulderPos.element[legNum][2];	
				goto NEXTLEG2;
			}	
			p->ftsPos.element[legNum][0] += p->timePeriod * p->targetCoMVelocity.element[0][0];
			p->ftsPos.element[legNum][1] += p->timePeriod * p->targetCoMVelocity.element[1][0];
			p->ftsPos.element[legNum][2] += (p->pressHight[legNum]) / p->statusTimesBuffer[legNum][p->legStatus[legNum]];//					up				
		}		
		else if(p->legStatus[legNum] == 0)
		{  
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 1;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[1]-p->swingStatusTimeFactor[0]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				for(int i=0; i<3; i++)
					p->stancePhaseEndPos.element[legNum][i] = p->ftsPos.element[legNum][i];		
				goto NEXTLEG2;
			}				
			p->angleForShoulder[legNum] += p->timePeriod * p->targetCoMVelocity.element[2][0];
			Mat trans;
			MatCreate(&trans, 4, 4);		
			float t_trans[]={cos(p->angleForShoulder[legNum]), -sin(p->angleForShoulder[legNum]), 0, p->legComPos[legNum].element[0][0],
					sin(p->angleForShoulder[legNum]), cos(p->angleForShoulder[legNum]), 0, p->legComPos[legNum].element[1][0],
					0, 0, 1, 0,
					0, 0, 0, 1};
			MatSetVal(&trans,t_trans);	
											
			Mat tempMat_4x1;
			MatCreate(&tempMat_4x1, 4, 1);
			float oneShoulderPos_4x1[]={p->shoulderPos.element[legNum][0], p->shoulderPos.element[legNum][1], 0, 1};
			MatSetVal(&tempMat_4x1,oneShoulderPos_4x1);
			MatMul(&trans, &tempMat_4x1, &tempMat_4x1);		

		/*	pull back the distance that press on z in the end of swing phase 	*/
		// if(p->times !=0)		
		// {
		// 	if(p->presentTime > p->timeForSwingPhase.element[legNum][1] + (p->timeGait - p->timeForSwing.element[legNum][0]) * 0.1 && p->presentTime  < p->timeForSwingPhase.element[legNum][1] + (p->timeGait - p->timeForSwing.element[legNum][0]) * 0.2)
		// 		p->footPos.element[legNum][2] += p->pressHight[legNum] / (0.2-0.1) / (p->timeGait - p->timeForSwing.element[legNum][0]) * p->timePeriod; // 7.5 / 0.2 / (p->timeGait - p->timeForSwing.element[legNum][0]) 
		// 	else if(p->presentTime > p->timeForSwingPhase.element[legNum][0] - (p->timeGait - p->timeForSwing.element[legNum][0]) * 0.9 && p->presentTime  < p->timeForSwingPhase.element[legNum][0] - (p->timeGait - p->timeForSwing.element[legNum][0]) * 0.8)
		// 		p->footPos.element[legNum][2] += p->pressHight[legNum] / (0.9-0.8) / (p->timeGait - p->timeForSwing.element[legNum][0]) * p->timePeriod;
		// }
			CLASSMC_attitudeRegulation(p, legNum);
			
			/*	update ftsPos	*/
			p->ftsPos.element[legNum][0] = p->footPos.element[legNum][0] - tempMat_4x1.element[0][0];  // X
			p->ftsPos.element[legNum][1] = p->footPos.element[legNum][1] - tempMat_4x1.element[1][0];  // Y
			p->ftsPos.element[legNum][2] = p->footPos.element[legNum][2] - p->shoulderPos.element[legNum][2];	
			
			MatDelete(&tempMat_4x1);
			MatDelete(&trans);
		} // stance phase
		NEXTLEG2:
		p->legRunTimes[legNum]++;
		p->legRunTimesBuffer[legNum] = 0;
		for (int k = 0; k < 7; k++)
			p->legRunTimesBuffer[legNum] += p->statusTimesBuffer[legNum][k];
	} 
}	
p->presentTime += p->timePeriod;
if(p->legRunTimes[0] >= p->legRunTimesBuffer[0])
if(p->legRunTimes[1] >= p->legRunTimesBuffer[1])
if(p->legRunTimes[2] >= p->legRunTimesBuffer[2])
if(p->legRunTimes[3] >= p->legRunTimesBuffer[3])
{
	for (int i = 0; i < 4; i++)
		p->legRunTimes[i] = 0;
	p->presentTime = 0.0;
	p->times++;
}
}


/**
 * @brief Deliver parameters from p to trans, and init the gait of p with gaitMode
 * 
 * @param p 
 * @param trans the struct_MC of transitionStep
 * @param gaitMode init the gait of p
 */
void CLASSMC_transParamDeliver(struct_MC *p, struct_MC *trans, int gaitMode)
{
MatCopy(&p->ftsPos, &trans->ftsPos);
MatAdd(&trans->ftsPos, &trans->shoulderPos, &trans->footPos);
MatCopy(&trans->ftsPos, &trans->stancePhaseEndPos);
CLASSMC_initiation(p, gaitMode);	
MatCopy(&p->ftsPosOffset, &trans->stancePhaseStartPos);
MatCopy(&p->ftsPosOffset, &trans->ftsPosOffset);
for(int i=0; i<3; i++)
	targetCoMVelocityBuffer[i] = trans->targetCoMVelocity.element[i][0];
}

/**
 * @brief Tasnsit ftsPos from stancePhaseEndPos to stancePhaseStartPos.
 * 
 * @param p struct_MC*
 */
void CLASSMC_transitionStep(struct_MC *p)
{ 
	for(int legNum=0; legNum<4; legNum++)  // run all 4 legs
	{   			
		float t = p->statusTimesBuffer[legNum][1] + p->statusTimesBuffer[legNum][2];
		for(int i=0; i<3; i++)
			p->swingPhaseVelocity.element[legNum][i] = (p->stancePhaseStartPos.element[legNum][i] - p->stancePhaseEndPos.element[legNum][i]) / t;				
		if(p->legStatus[legNum] == 1)
		{
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 2;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[2]-p->swingStatusTimeFactor[1]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto T_NEXTLEG;
			}
			for(int i=0; i<3; i++)
				p->ftsPos.element[legNum][i] += p->swingPhaseVelocity.element[legNum][i];
			p->ftsPos.element[legNum][2] += p->stepHight[legNum] / p->statusTimesBuffer[legNum][1];
		}
		else if(p->legStatus[legNum] == 2)
		{				
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 3;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[3]-p->swingStatusTimeFactor[2]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto T_NEXTLEG;
			}
			for(int i=0; i<3; i++)
				p->ftsPos.element[legNum][i] += p->swingPhaseVelocity.element[legNum][i];
			p->ftsPos.element[legNum][2] -= p->stepHight[legNum] / p->statusTimesBuffer[legNum][2];
		}
		else if(p->legStatus[legNum] == 3)
		{							
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 4;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[4]-p->swingStatusTimeFactor[3]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto T_NEXTLEG;
			}	
			p->ftsPos.element[legNum][2] -= p->pressHight[legNum] / p->statusTimesBuffer[legNum][3];//	down			
		}
		else if(p->legStatus[legNum] == 4)
		{
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 5;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[5]-p->swingStatusTimeFactor[4]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto T_NEXTLEG;
			}
		}
		else if(p->legStatus[legNum] == 5)
		{
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 0;
				p->angleForShoulder[legNum] =  0;
				p->statusTimes[legNum] = floor((p->timeGait - p->timeForSwing.element[legNum][0]) / p->timePeriod);

				p->footPos.element[legNum][0] = p->ftsPos.element[legNum][0] + p->shoulderPos.element[legNum][0] + p->legComPos[legNum].element[0][0];
				p->footPos.element[legNum][1] = p->ftsPos.element[legNum][1] + p->shoulderPos.element[legNum][1] + p->legComPos[legNum].element[1][0];	
				p->footPos.element[legNum][2] = p->ftsPos.element[legNum][2] + p->shoulderPos.element[legNum][2];	
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto T_NEXTLEG;
			}
			p->ftsPos.element[legNum][2] += p->pressHight[legNum] / p->statusTimesBuffer[legNum][5];//					up				
		}		
		else if(p->legStatus[legNum] == 0)
		{      
			p->statusTimes[legNum]--;
			if(p->statusTimes[legNum] < 0)
			{
				p->legStatus[legNum] = 1;
				p->statusTimes[legNum] = floor(p->timeForSwing.element[legNum][0] / p->timePeriod * (p->swingStatusTimeFactor[1]-p->swingStatusTimeFactor[0]));
				p->statusTimesBuffer[legNum][p->legStatus[legNum]] = p->statusTimes[legNum];
				goto T_NEXTLEG;
			}
			CLASSMC_attitudeRegulation(p, legNum);
			/*	update ftsPos	*/
			for(int i=0; i<3; i++)
				p->ftsPos.element[legNum][i] = p->footPos.element[legNum][i] - p->shoulderPos.element[legNum][i];
		} // stance phase
		T_NEXTLEG:
		p->legRunTimes[legNum]++;
		p->legRunTimesBuffer[legNum] = 0;
		for (int k = 0; k <7; k++)
			p->legRunTimesBuffer[legNum] += p->statusTimesBuffer[legNum][k];
	} 
	
p->presentTime += p->timePeriod;
// if(fabs(p->presentTime - p->timeGait) < 1e-3)  // check if present time has reach the gait period                                                               
// {                                                    
// 	p->presentTime = 0.0;
// 	p->times++;
// }
if(p->legRunTimes[0] >= p->legRunTimesBuffer[0])
if(p->legRunTimes[1] >= p->legRunTimesBuffer[1])
if(p->legRunTimes[2] >= p->legRunTimesBuffer[2])
if(p->legRunTimes[3] >= p->legRunTimesBuffer[3])
{
	for (int i = 0; i < 4; i++)
		p->legRunTimes[i] = 0;
	p->presentTime = 0.0;
	p->times++;
}
}

void fts(struct_MC *p)
{
for(int i = 0; i<4; i++)
{
	for(int j = 0; j<3; j++)
	{
		p->ftsPosition[i*3+j] = p->ftsPos.element[i][j];
	}
}
}
/**
 * @brief Calculate motorPos with ftsPos and motorOffset
 * 
 * @param p 
 */
void CLASSMC_inverseKinematics(struct_MC *p) //ftsPos -> motorPos
{   
for(uint8_t legNum=0; legNum<4; legNum++)  // LF RF LH RH
{
	float factor_y, factor_x, factor_xc, factor_yc, factor_zc;  // factor for x/y; factor for whole formula
	if(legNum==0)
	{
		factor_xc=-1;
		factor_yc=1;
		factor_zc=1;
		factor_x=1;
		factor_y=1;
		p->L2 = p->L2_f;
	}
	if(legNum==1)
	{
		factor_xc=1;
		factor_yc=-1;
		factor_zc=-1;
		factor_x=1;
		factor_y=-1;
		p->L2 = p->L2_f;
	}
	if(legNum==2)
	{
		factor_xc=-1;
		factor_yc=-1;
		factor_zc=-1;
		factor_x=-1;
		factor_y=1;
		p->L2 = p->L2_h;
	}
	if(legNum==3)
	{
		factor_xc=1;
		factor_yc=1;
		factor_zc=1;
		factor_x=-1;
		factor_y=-1;
		p->L2 = p->L2_h;
	}
	p->motorPos.element[legNum][1] = p->motorOffset.element[legNum][1] - factor_xc * (asin(p->L3 / sqrtf( p->ftsPos.element[legNum][2]* p->ftsPos.element[legNum][2] + p->ftsPos.element[legNum][1]* p->ftsPos.element[legNum][1] )) + atan2( p->ftsPos.element[legNum][2],factor_y * p->ftsPos.element[legNum][1]) );     
	p->motorPos.element[legNum][0] = p->motorOffset.element[legNum][0] - factor_yc * (asin(( p->ftsPos.element[legNum][1] * p->ftsPos.element[legNum][1] + p->ftsPos.element[legNum][0] *  p->ftsPos.element[legNum][0] + p->ftsPos.element[legNum][2] * p->ftsPos.element[legNum][2] + p->L1 * p->L1 - p->L2 * p->L2 - p->L3 * p->L3) / ( 2 * p->L1 * sqrtf ( p->ftsPos.element[legNum][1] * p->ftsPos.element[legNum][1] + p->ftsPos.element[legNum][0] * p->ftsPos.element[legNum][0] + p->ftsPos.element[legNum][2] * p->ftsPos.element[legNum][2] - p->L3 * p->L3)))
					- atan2(sqrtf( p->ftsPos.element[legNum][1] * p->ftsPos.element[legNum][1] + p->ftsPos.element[legNum][2] * p->ftsPos.element[legNum][2] - p->L3 * p->L3) , factor_x * p->ftsPos.element[legNum][0]));
	p->motorPos.element[legNum][2] = p->motorOffset.element[legNum][2] - factor_zc * asin((p->L1 * p->L1 + p->L2 * p->L2 + p->L3 * p->L3 - p->ftsPos.element[legNum][1] * p->ftsPos.element[legNum][1] - p->ftsPos.element[legNum][0] * p->ftsPos.element[legNum][0] - p->ftsPos.element[legNum][2] * p->ftsPos.element[legNum][2]) / (2 * p->L1 * p->L2));
}
}
void CLASSMC_setJointPosition(struct_MC *p)
{
float theta[4][2]={0};

theta[0][0]=(p->motorPos.element[0][0]+p->motorPos.element[0][1]);
theta[0][1]=(p->motorPos.element[0][0]-p->motorPos.element[0][1]);
theta[1][0]=(p->motorPos.element[1][0]+p->motorPos.element[1][1]);
theta[1][1]=(p->motorPos.element[1][0]-p->motorPos.element[1][1]);
theta[2][0]=(p->motorPos.element[2][0]-p->motorPos.element[2][1]);
theta[2][1]=(p->motorPos.element[2][0]+p->motorPos.element[2][1]);
theta[3][0]=(p->motorPos.element[3][0]-p->motorPos.element[3][1]);
theta[3][1]=(p->motorPos.element[3][0]+p->motorPos.element[3][1]);
int16_t ArrValue[12] = {0};
int16_t angle[12] = {0};
for(int i = 0; i<4; i++)
{
	for(int j = 0; j<2; j++)
	{
		p->jointPos[i*3+j] = theta[i][j];       
	}
}

for(int i = 0; i<4; i++)
{
	p->jointPos[i*3+2] = p->motorPos.element[i][2];  
}

for(int i=0; i<12; i++)
{
	angle[i] =  p->jointPos[i]*180/PI;  // minus for inverse direction
}	


for(int i=0; i<12; i++)
{
	// ArrValue[i] = (int32_t) (angle[i] * 5.56 + 750);	// HS-5065: 0-180, 2.5%-12.5%.  minus
	ArrValue[i] = (int32_t) (angle[i] * 43.05 + 5125);	// Coreless motor A1: 0-180, 12.5%-90%. 
}

/*	PCB_3.3	*/
// TIM_SetCompare1(&TIM4_Handler,ArrValue[2]);	//LF
// TIM_SetCompare2(&TIM4_Handler,ArrValue[1]);
// TIM_SetCompare3(&TIM4_Handler,ArrValue[0]);
// TIM_SetCompare1(&TIM12_Handler,ArrValue[8]);	//LH
// TIM_SetCompare2(&TIM12_Handler,ArrValue[7]);
// TIM_SetCompare1(&TIM15_Handler,ArrValue[6]);
// TIM_SetCompare1(&TIM1_Handler,ArrValue[5]);	//RF
// TIM_SetCompare2(&TIM1_Handler,ArrValue[4]);
// TIM_SetCompare3(&TIM1_Handler,ArrValue[3]);
// TIM_SetCompare1(&TIM3_Handler,ArrValue[11]);	//RH
// TIM_SetCompare2(&TIM3_Handler,ArrValue[10]);
// TIM_SetCompare3(&TIM3_Handler,ArrValue[9]);

/*	PCB_3.4	*/
//	 TIM_SetCompare1(&TIM4_Handler,ArrValue[2]);	//LF
//	 TIM_SetCompare2(&TIM4_Handler,ArrValue[1]);
//	 TIM_SetCompare3(&TIM4_Handler,ArrValue[0]);
//	 TIM_SetCompare1(&TIM12_Handler,ArrValue[5]);	//RF
//	 TIM_SetCompare2(&TIM12_Handler,ArrValue[4]);
//	 TIM_SetCompare1(&TIM15_Handler,ArrValue[3]);
//	 TIM_SetCompare1(&TIM1_Handler,ArrValue[8]);	//LH
//	 TIM_SetCompare2(&TIM1_Handler,ArrValue[7]);
//	 TIM_SetCompare3(&TIM1_Handler,ArrValue[6]);
//	 TIM_SetCompare1(&TIM3_Handler,ArrValue[11]);	//RH
//	 TIM_SetCompare2(&TIM3_Handler,ArrValue[10]);
//	 TIM_SetCompare3(&TIM3_Handler,ArrValue[9]);
	/*	PCB_3.5	*/
//	TIM_SetCompare1(&TIM4_Handler,ArrValue[8]);	//LF
//	TIM_SetCompare2(&TIM4_Handler,ArrValue[7]);
//	TIM_SetCompare3(&TIM4_Handler,ArrValue[6]);
//	TIM_SetCompare1(&TIM12_Handler,ArrValue[11]);	//RF
//	TIM_SetCompare2(&TIM12_Handler,ArrValue[10]);
//	TIM_SetCompare1(&TIM15_Handler,ArrValue[9]);
//	TIM_SetCompare1(&TIM1_Handler,ArrValue[2]);	//LH
//	TIM_SetCompare2(&TIM1_Handler,ArrValue[1]);
//	TIM_SetCompare3(&TIM1_Handler,ArrValue[0]);
//	TIM_SetCompare1(&TIM3_Handler,ArrValue[5]);	//RH
//	TIM_SetCompare2(&TIM3_Handler,ArrValue[4]);
//	TIM_SetCompare3(&TIM3_Handler,ArrValue[3]);
	/* PCB_3.6_V6 */
	TIM_SetCompare1(&TIM4_Handler,ArrValue[5]);	//LF
	TIM_SetCompare2(&TIM4_Handler,ArrValue[4]);
	TIM_SetCompare3(&TIM4_Handler,ArrValue[3]);
	TIM_SetCompare1(&TIM12_Handler,ArrValue[2]);	//RF
	TIM_SetCompare2(&TIM12_Handler,ArrValue[1]);
	TIM_SetCompare1(&TIM15_Handler,ArrValue[0]);
	TIM_SetCompare1(&TIM1_Handler,ArrValue[11]);	//LH
	TIM_SetCompare2(&TIM1_Handler,ArrValue[10]);
	TIM_SetCompare3(&TIM1_Handler,ArrValue[9]);
	TIM_SetCompare1(&TIM3_Handler,ArrValue[8]);	//RH
	TIM_SetCompare2(&TIM3_Handler,ArrValue[7]);
	TIM_SetCompare3(&TIM3_Handler,ArrValue[6]);
}

/**
 * @brief Update parameter of gait with Global Variables which extern declare in gait.h, 
 * at the beginning of a new cycle, and the commands come from VOFA+.
 * 
 * @param p the address of struct CreepMotionControl p
 */
void updateGaitParameter(struct_MC *p)
{
float offset[12];

switch (statusNum)
{
// case 1:
// 	p->targetCoMVelocity.element[0][0] = targetCoMVelocityBuffer[0];	//x
// 	break;
// case 2:
// 	p->targetCoMVelocity.element[1][0] = targetCoMVelocityBuffer[1];	//y
// 	break;
// case 3:
// 	p->targetCoMVelocity.element[2][0] = targetCoMVelocityBuffer[1];	//y
// 	break;
case 4:
	p->timeGait = timeGaitBuffer;
	break;
case 5:
	for(int i=0; i<4; i++)
		p->pressHight[i] = pressHightBuffer[i];
	break;
case 6:
	CLASSMC_initiation(&transition, gaitModeBuffer);
	CLASSMC_transParamDeliver(p, &transition, gaitModeBuffer);
	break;
default:
	break;
}
}
/**
 * @brief air pressure control, inverse kinematics and set joint position of motors 
 * 
 * @param p 
 */
void runOneStep(struct_MC *p)
{
//	if(p->gaitMode == 0 || p->gaitMode == 2 || p->gaitMode == 4 || p->gaitMode == 6
//		|| p->gaitMode == 9 )
//		air_control_trot(p);
//	if(p->gaitMode == 1 || p->gaitMode == 3 || p->gaitMode == 5 || p->gaitMode == 7
//		|| p->gaitMode == 8 || p->gaitMode == 10)
//		air_control_amble(p);
air_control_status(p,0);
CLASSMC_inverseKinematics(p);
CLASSMC_setJointPosition(p);
	
}


void downwardProbing(struct_MC *p)
{
static int probingTimesLeft=ProbingTimes;
if(adc[p->swingLeg]<pressureThreshold[p->swingLeg]) //judge
p->isSuction[p->swingLeg]++;
else p->isSuction[p->swingLeg]=0;
if(p->isSuction[p->swingLeg]<3)
{
	if(isSecendTrial==0)
	{
	p->ftsPos.element[p->swingLeg][0] += ProbingDistanceX/ProbingTimes;
	p->downwardProbingDis[p->swingLeg][0] += ProbingDistanceX/ProbingTimes;
	if(p->swingLeg==0||p->swingLeg==2)
	{
	p->ftsPos.element[p->swingLeg][1] += ProbingDistanceYL/ProbingTimes;
	p->downwardProbingDis[p->swingLeg][1] += ProbingDistanceYL/ProbingTimes;
	}
	else
	{
	p->ftsPos.element[p->swingLeg][1] += ProbingDistanceYR/ProbingTimes;
	p->downwardProbingDis[p->swingLeg][1] += ProbingDistanceYR/ProbingTimes;
	}

	p->ftsPos.element[p->swingLeg][2] -= ProbingDistanceZ/ProbingTimes;
	p->downwardProbingDis[p->swingLeg][2] += ProbingDistanceZ/ProbingTimes;
	probingTimesLeft--;
	if(probingTimesLeft==0) {isSecendTrial=1;isSecendUp=1;probingTimesLeft=ProbingTimes;}
	}
	else
	{
		if(isSecendUp==1)
		{
			p->ftsPos.element[p->swingLeg][0] -= p->downwardProbingDis[p->swingLeg][0]/ProbingTimes;
			p->ftsPos.element[p->swingLeg][1] -= p->downwardProbingDis[p->swingLeg][1] /ProbingTimes;
			p->ftsPos.element[p->swingLeg][2] += p->downwardProbingDis[p->swingLeg][2]/ProbingTimes;
			probingTimesLeft--;
			if(probingTimesLeft==0) {isSecendUp=0;probingTimesLeft=ProbingTimes;
				p->downwardProbingDis[p->swingLeg][0]=0;
				p->downwardProbingDis[p->swingLeg][1]=0;
				p->downwardProbingDis[p->swingLeg][2]=0;
			}
		}
		else
		{
		p->ftsPos.element[p->swingLeg][0] += ProbingDistanceX2/ProbingTimes;
		p->downwardProbingDis[p->swingLeg][0] += ProbingDistanceX2/ProbingTimes;
		if(p->swingLeg==0||p->swingLeg==2)
		{
		p->ftsPos.element[p->swingLeg][1] += ProbingDistanceYL2/ProbingTimes;
		p->downwardProbingDis[p->swingLeg][1] += ProbingDistanceYL2/ProbingTimes;
		}
		else
		{
		p->ftsPos.element[p->swingLeg][1] += ProbingDistanceYR2/ProbingTimes;
		p->downwardProbingDis[p->swingLeg][1] += ProbingDistanceYR2/ProbingTimes;
		}

		p->ftsPos.element[p->swingLeg][2] -= ProbingDistanceZ2/ProbingTimes;
		p->downwardProbingDis[p->swingLeg][2] += ProbingDistanceZ2/ProbingTimes;
		probingTimesLeft--;
		if(probingTimesLeft==0) {isSecendTrial=0;isSecendUp=0;probingTimesLeft=ProbingTimes;controlRunFlag=0;isProbingMode=0;
			//debug open
			//isProbingMode=false;controlRunFlag=1;
		}
	}
}
}
else
{
	isProbingMode=false;
	sendAdhesionOnInf(p->swingLeg);
	probingTimesLeft=ProbingTimes;
	isSecendTrial=0;
	isSecendUp=0;
}
}