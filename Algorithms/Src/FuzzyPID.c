/**
 * @file FuzzyPID.c
 * @author Why
 * @brief ����ĺ�������뷨��д��PID�ļ����ڲ�ȥ��ʵ��Fuzzy���ߵ���PID����
 *		  ��Ҫ������ֻ��PID�ı����ı���
 * @version 0.1
 * @date 2023-09-28
 *
 */
#include "FuzzyPID.h"

#define NB   -3
#define NM	 -2
#define NS	 -1
#define ZO	 0
#define PS	 1
#define PM	 2
#define PB	 3

/* ����� */
static const float ruleKp[7][7] = {
    PB,	PB,	PM,	PM,	PS,	ZO,	ZO,
    PB,	PB,	PM,	PS,	PS,	ZO,	NS,
    PM,	PM,	PM,	PS,	ZO,	NS,	NS,
    PM,	PS,	PS,	ZO,	NS,	NM,	NM,
    PS,	PS,	ZO,	NS,	NS,	NM,	NM,
    PS,	ZO,	NS,	NM,	NM,	NM,	NB,
    ZO,	ZO,	NM,	NM,	NM,	NB,	NB
};

static const float ruleKi[7][7] = {
    NB,	NB,	NM,	NM,	NS,	ZO,	ZO,
    NB,	NB,	NM,	NS,	NS,	ZO,	ZO,
    NB,	NM,	NS,	NS,	ZO,	PS,	PS,
    NM,	NS,	NS,	ZO,	PS,	PM,	PM,
    NS,	NS,	ZO,	PS,	PS,	PM,	PB,
    ZO,	ZO,	PS,	PS,	PM,	PB,	PB,
    ZO,	ZO,	PS,	PM,	PM,	PB,	PB
};

static const float ruleKd[7][7] = {
    PS,	NS,	NB,	NB,	NB,	NM,	PS,
    PS,	NS,	NB,	NM,	NM,	NS,	ZO,
    ZO,	NS,	NM,	NM,	NS,	NS,	ZO,
    ZO,	NS,	NS,	NS,	NS,	NS,	ZO,
    ZO,	ZO,	ZO,	ZO,	ZO,	ZO,	ZO,
    PB,	NS,	PS,	PS,	PS,	PS,	PB,
    PB,	PM,	PM,	PM,	PS,	PS,	PB
};

FUZZYPID_Data_t FuzzyPID_Yaw = FUZZYPID_Yaw_GroupInit;
FUZZYPID_Data_t FuzzyPID_AimYaw = FUZZYPID_AimYaw_GroupInit;
#undef FUZZYPID_Yaw_GroupInit
#undef FUZZYPID_AimYaw_GroupInit

/**
  * @brief  ���������ı仯��ת����-3��3�������ϣ�����e����ec
  * @param  FUZZYPID_Data_t *vPID --��Ӧ��FuzzyPID�ṹ��ָ��
			float thisError       --��ε����
			float lastError       --��һ�ε����
			float *qValue         --��E��EC�����������׵�ַָ��
  * @retval None
  */
static void Linear_Quantization(FUZZYPID_Data_t *vPID, float thisError, float lastError, float *qValue)
{
    float deltaError;
    deltaError = thisError - lastError;   //����ƫ������

    //E��EC������
    qValue[0] = 3.0f * thisError / (vPID->maximum - vPID->minimum);
    qValue[1] = 3.0f * deltaError / (vPID->maximum - vPID->minimum);

}

/**
  * @brief  �����ȼ��㺯����ʹ�ô����Ե�����
  * @param  float *ms 		--��Ӧģ���Ӽ���������
			float qv      	--�������ģ����
			int *index      --���ݴ�С�������±�������׵�ַ
  * @retval None
  */
static void Membership_Calc(float *ms, float qv, int *index)
{
    if((qv >= NB) && (qv < NM))
    {
        index[0] = 0;
        index[1] = 1;
        ms[0] = -1 * qv - 2.0f; 	//y=-1x-2.0
        ms[1] = qv + 3.0f;  	   	//y=0.5x+3.0
    }
    else if((qv >= NM) && (qv < NS))
    {
        index[0] = 1;
        index[1] = 2;
        ms[0] = -1 * qv - 1.0f; 	//y=-1x-1.0
        ms[1] = qv + 2.0f;  	   	//y=0.5x+2.0
    }
    else if((qv >= NS) && (qv < ZO))
    {
        index[0] = 2;
        index[1] = 3;
        ms[0] = -1 * qv;  	   		//y=-1x
        ms[1] = qv + 1.0f; 	   		//y=0.5x+1.0
    }
    else if((qv >= ZO) && (qv < PS))
    {
        index[0] = 3;
        index[1] = 4;
        ms[0] = -1 * qv + 1.0f; 	//y=-1x+1.0
        ms[1] = qv;   	 	   		//y=0.5x
    }
    else if((qv >= PS) && (qv < PM))
    {
        index[0] = 4;
        index[1] = 5;
        ms[0] = -1 * qv + 2.0f; 	//y=-1x+2.0
        ms[1] = qv - 1.0f; 	 	  	//y=0.5x-1.0
    }
    else if((qv >= PM) && (qv <= PB))
    {
        index[0] = 5;
        index[1] = 6;
        ms[0] = -1 * qv + 3.0f; 	//y=-1x+3.0
        ms[1] = qv - 2.0f;  	   	//y=0.5x-2.0
    }
}

/**
  * @brief  ����FuzzyPID�����PID�����ĸı�ֵ
  * @param  FUZZYPID_Data_t *vPID --��Ӧ��ģ��PID�ṹ��
			float thisError       --��ε����
			float lastError       --�ϴε����
  * @retval None
  */
void FuzzyComputation (FUZZYPID_Data_t *vPID, float thisError, float lastError)
{
    /* ����ֵ */
    float qValue[2] = {0, 0};

    int indexE[2] = {0, 0};  //e�ڹ�����е�����
    float msE[2] = {0, 0};   //e��������

    int indexEC[2] = {0, 0}; //ec�ڹ�����е�����
    float msEC[2] = {0, 0};  //ec��������

    /* pid����ֵ */
    float pidvalue[3];

    /* ���� */
    Linear_Quantization(vPID, thisError, lastError, qValue);
    //����e�������Ⱥ����� */
    Membership_Calc(msE, qValue[0], indexE);
    /* ����ec�������Ⱥ����� */
    Membership_Calc(msEC, qValue[1], indexEC);

    /* �������ķ�����pid����ֵ */
    pidvalue[0] = msE[0] * (msEC[0] * ruleKp[indexE[0]][indexEC[0]] + msEC[1] * ruleKp[indexE[0]][indexEC[1]])\
                  + msE[1] * (msEC[0] * ruleKp[indexE[1]][indexEC[0]] + msEC[1] * ruleKp[indexE[1]][indexEC[1]]);
    pidvalue[1] = msE[0] * (msEC[0] * ruleKi[indexE[0]][indexEC[0]] + msEC[1] * ruleKi[indexE[0]][indexEC[1]])\
                  + msE[1] * (msEC[0] * ruleKi[indexE[1]][indexEC[0]] + msEC[1] * ruleKi[indexE[1]][indexEC[1]]);
    pidvalue[2] = msE[0] * (msEC[0] * ruleKd[indexE[0]][indexEC[0]] + msEC[1] * ruleKd[indexE[0]][indexEC[1]])\
                  + msE[1] * (msEC[0] * ruleKd[indexE[1]][indexEC[0]] + msEC[1] * ruleKd[indexE[1]][indexEC[1]]);

    /* pid�������� */
    vPID->delta_kp = vPID->qKp * pidvalue[0];
    vPID->delta_ki = vPID->qKi * pidvalue[1];
    vPID->delta_kd = vPID->qKd * pidvalue[2];
}
