#include "PID.h"
#include "string.h"
#include "limits.h"

#undef  PID_READ_DATA_MAX_CONUT
#undef  PID_EN_BITF
#undef  PID_MUTEX_LOCK
#undef  PID_DEACTIVE
#undef  PID_ENABLE_P
#undef  PID_ENABLE_I
#undef  PID_ENABLE_D
#undef  PID_ENABLE_F
#undef  PID_FLOAT_EPSILON
#undef  PID_RECP_FLOAT_EPSILON

#define PID_READ_DATA_MAX_CONUT                     PID_READ_DATA_RETRY_CONUT_MAX
#define PID_EN_BITF                                 0x0F000000U
#define PID_MUTEX_LOCK                              0x00100000U
#define PID_DEACTIVE                                0x00200000U
#define PID_ENABLE_P                                0x01000000U
#define PID_ENABLE_I                                0x02000000U
#define PID_ENABLE_D                                0x04000000U
#define PID_ENABLE_F                                0x08000000U
#define PID_FLOAT_EPSILON                           1.0E-6f
#define PID_RECP_FLOAT_EPSILON                      1.0E6f

/*--------------------------------------------------------------------------------------------*/
struct PID_InstanceTypeDef
{
  volatile unsigned int Flag;                       // 各项的使能标志位
  volatile float  dt;                               // 采样时间,unit: s
  volatile float  recp_dt;                          // 采样时间的倒数,unit: 1/s
  Forward_func_t  Forward;                          // 前馈回调函数
  SumDecay_func_t SumDecay;                         // 积分衰减回调函数
  volatile float  Sum;                              // 积分求和
	volatile float  last_Err;                         // 上次误差
	volatile float  Err;                              // 本次误差
	volatile float  Change;                           // 两次误差之间的改变量
  volatile float  Change_filt;                      // 一阶滤波后的Change
	volatile float  F_term;                           // 前馈项
	volatile float  P_term;                           // 比例项
	volatile float  I_term;                           // 积分项
	volatile float  D_term;                           // 微分项
  PID_InstPub_t Public;                             // 公开部分，成员在PID.h文件中声明。
};

/*--------------------------------------------------------------------------------------------*/
static float DefaultForwardInit(const float Target, const PID_Inst_t* const pInst)
{ return 0.0f;  }

static float DefaultSumDecayInit(const PID_Inst_t* const pInst)
{ return 0.0f;  }

static inline float PID_CLAMP(float value, float max_abs)
{
  if((!isfinite(value))||(!isfinite(max_abs))||(max_abs < 0.0f))
  { return 0.0f; }
  else
  {
    if(value >= max_abs)
    { return max_abs; }
    else if(value <= -max_abs)
    { return -max_abs; }
    else
    { return value; }
  }
}

static inline int PID_INT_CLAMP(float value)
{
  if(isfinite(value))
  {
    float Value = roundf(value);
    if(Value >= (float)INT_MAX)
    { return INT_MAX; }
    else if(Value <= (float)INT_MIN)
    { return INT_MIN; }
    else
    { return (int)Value;  }
  }
  else
  { return 0; }
}

/*--------------------------------------------------------------------------------------------*/
PID_Status PID_Control(float SP, float PV, PID_t pPID_Instance, int *pCO)
{
  /* 定义变量并初始化. */
  PID_Status tReturn = PID_OK;  // 状态变量.
  float Tmp = 0.0f;
  /* 检查参数,参数检验无误。*/
  if(!((pPID_Instance == NULL)||(!isfinite(SP))||(!isfinite(PV))))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      /* 检查互斥锁 */
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁，互斥锁必须在此处上锁。
        /* 检查使能,如果使能位不全为空，则继续执行；否则，清空输出,并返回错误码. */
        if(pPID_Instance->Flag & PID_EN_BITF)
        {
          /* 以下开始为PID控制的核心部分. */
          pPID_Instance->Err = SP - PV;  // 计算误差.
          /* 误差死区. */
          if((pPID_Instance->Err <= pPID_Instance->Public.Epsilon)
              &&(pPID_Instance->Err >= -pPID_Instance->Public.Epsilon))
          { pPID_Instance->Err = 0.0f; }
          /* 检验F项参数有效与使能位. */
          if((pPID_Instance->Public.Kf >= PID_FLOAT_EPSILON)
              &&(pPID_Instance->Flag & PID_ENABLE_F))
          {
            /* 检验自定义前馈回调函数指针 */
            if(pPID_Instance->Forward != NULL)
            {
              float f_tmp = pPID_Instance->Forward(SP,pPID_Instance);
              pPID_Instance->F_term = f_tmp * pPID_Instance->Public.Kf;
              Tmp += pPID_Instance->F_term;
            }
            else
            {
              /* 清空前馈项. */
              pPID_Instance->F_term = 0.0f;
              /* 前馈项失能. */
              (pPID_Instance->Flag) &= (~PID_ENABLE_F);
              tReturn |= PID_WARN_1;
            }
          }
          /* 检验P项参数有效与使能位. */
          if((pPID_Instance->Public.Kp >= PID_FLOAT_EPSILON)
              &&(pPID_Instance->Flag & PID_ENABLE_P))
          {
            pPID_Instance->P_term = pPID_Instance->Public.Kp * pPID_Instance->Err;
            Tmp += pPID_Instance->P_term;
          }
          /* 检验I项参数有效与使能位. */
          if((pPID_Instance->Public.Ki >= PID_FLOAT_EPSILON)
              &&(pPID_Instance->Flag & PID_ENABLE_I))
          {
            /* 积分有效区间. */
            if((pPID_Instance->Err <= pPID_Instance->Public.SumOp_region)
                &&(pPID_Instance->Err >= -pPID_Instance->Public.SumOp_region))
            { pPID_Instance->Sum += pPID_Instance->Err;  }
            else
            {
              /* 检验自定义积分衰减回调函数指针. */
              if(pPID_Instance->SumDecay != NULL)
              { pPID_Instance->Sum = pPID_Instance->SumDecay(pPID_Instance); }
              else
              {
                if((pPID_Instance->Sum < 1.0f)
                    &&(pPID_Instance->Sum > -1.0f))
                { pPID_Instance->Sum = 0.0f; }
                else
                { pPID_Instance->Sum *= 0.5f; }
                tReturn |= PID_WARN_2;
              }
            }
            /* 积分限幅. */
            pPID_Instance->Sum =
            PID_CLAMP(pPID_Instance->Sum , pPID_Instance->Public.Summax);
            pPID_Instance->I_term = pPID_Instance->Public.Ki * 
            pPID_Instance->Sum * pPID_Instance->dt;
            Tmp += pPID_Instance->I_term;
          }
          /* 检验D项参数有效与使能位. */
          if((pPID_Instance->Public.Kd >= PID_FLOAT_EPSILON)
              && (pPID_Instance->Flag & PID_ENABLE_D))
          {
            pPID_Instance->Change = pPID_Instance->Err - pPID_Instance->last_Err;
            /* 检验滤波系数有效性. */
            if((pPID_Instance->Public.Alpha > PID_FLOAT_EPSILON)
                &&(pPID_Instance->Public.Alpha < 1.0f))
            {
              pPID_Instance->Change_filt =
              ((1.0f - pPID_Instance->Public.Alpha) * pPID_Instance->Change_filt) +
              (pPID_Instance->Public.Alpha * pPID_Instance->Change);
              pPID_Instance->D_term = pPID_Instance->Public.Kd *
              pPID_Instance->Change_filt * pPID_Instance->recp_dt;
            }
            else
            {
              pPID_Instance->D_term = pPID_Instance->Public.Kd * 
              pPID_Instance->Change * pPID_Instance->recp_dt;
              tReturn |= PID_WARN_0;
            }
            Tmp += pPID_Instance->D_term;
            pPID_Instance->last_Err = pPID_Instance->Err;
          }
          /* 输出限幅. */
          pPID_Instance->Public.Output_f = PID_CLAMP(Tmp , pPID_Instance->Public.Outputmax);
          /* 转化为整型,安全输出 */
          if(pCO != NULL)
          { *pCO = PID_INT_CLAMP(pPID_Instance->Public.Output_f); }
          (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
          return tReturn;
        }
        else
        {
          if(pCO != NULL)
          { *pCO = 0; }
          pPID_Instance->Public.Output_f = 0.0f;
          (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
          return PID_ERR_1;
        }
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else
    {
      return PID_ERR_2;
    }
  }
  /*如果指针为NULL,或float型参数有问题,返回错误码. */
  else
  {
    if(pCO != NULL)
    { *pCO = 0; } // 如果pCO不为空,则清空输出.
    return PID_ERR_0;
  }
}

/*--------------------------------------------------------------------------------------------*/
size_t PID_Sizeof_Instance(void)
{
  return (sizeof(struct PID_InstanceTypeDef));
}

#if (!PID_OUTPUT_F_IS_STRICT_READ_ONLY)
PID_pub_t PID_GetPublic(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    //pPID_Instance->Flag |= PID_EN_BITF;
    return (&(pPID_Instance->Public));
  }
  else {
    return NULL;
  }
}
#endif

void PID_InstanceReset(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
    pPID_Instance->Public.Outputmax = 0.0f;
    pPID_Instance->Public.Output_f = 0.0f;
    pPID_Instance->Public.Alpha = 0.1f;
    pPID_Instance->Change = 0.0f;
    pPID_Instance->Change_filt = 0.0f;
    pPID_Instance->dt = 1.0f;
    pPID_Instance->D_term = 0.0f;
    pPID_Instance->Public.Epsilon = 0.0f;
    pPID_Instance->Err = 0.0f;
    pPID_Instance->Forward = DefaultForwardInit;
    pPID_Instance->F_term = 0.0f;
    pPID_Instance->I_term = 0.0f;
    pPID_Instance->Public.Kd = 0.0f;
    pPID_Instance->Public.Kf = 0.0f;
    pPID_Instance->Public.Ki = 0.0f;
    pPID_Instance->Public.Kp = 0.0f;
    pPID_Instance->last_Err = 0.0f;
    pPID_Instance->P_term = 0.0f;
    pPID_Instance->recp_dt = 1.0f;
    pPID_Instance->SumDecay = DefaultSumDecayInit;
    pPID_Instance->Public.Summax = 0.0f;
    pPID_Instance->Public.SumOp_region = 0.0f;
    pPID_Instance->Sum = 0.0f;
    // (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
    pPID_Instance->Flag = 0U;
  }
}

void PID_MutexForceUnLock(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
  }
}

PID_Status PID_InstanceSafeReset(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Alpha = 0.1f;
        pPID_Instance->Change = 0.0f;
        pPID_Instance->Change_filt = 0.0f;
        pPID_Instance->dt = 1.0f;
        pPID_Instance->D_term = 0.0f;
        pPID_Instance->Public.Epsilon = 0.0f;
        pPID_Instance->Err = 0.0f;
        pPID_Instance->Forward = DefaultForwardInit;
        pPID_Instance->F_term = 0.0f;
        pPID_Instance->I_term = 0.0f;
        pPID_Instance->Public.Kd = 0.0f;
        pPID_Instance->Public.Kf = 0.0f;
        pPID_Instance->Public.Ki = 0.0f;
        pPID_Instance->Public.Kp = 0.0f;
        pPID_Instance->last_Err = 0.0f;
        pPID_Instance->Public.Outputmax = 0.0f;
        pPID_Instance->Public.Output_f = 0.0f;
        pPID_Instance->P_term = 0.0f;
        pPID_Instance->recp_dt = 1.0f;
        pPID_Instance->SumDecay = DefaultSumDecayInit;
        pPID_Instance->Public.Summax = 0.0f;
        pPID_Instance->Public.SumOp_region = 0.0f;
        pPID_Instance->Sum = 0.0f;
        // (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        pPID_Instance->Flag = 0U;
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else
    {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

void PID_Instance_MemInit(void *p)
{
  PID_Inst_t *ptr = (PID_Inst_t*)p;
  PID_InstanceReset(ptr);
}

void PID_Instance_Deactive(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    pPID_Instance->Flag |= PID_DEACTIVE;
  }
}

void PID_Instance_Active(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    (pPID_Instance->Flag) &= (~PID_DEACTIVE);
  }
}

void Free_PID_Only(PID_Inst_t *p)
{
  PID_Instance_Deactive(p);
  while(p->Flag & PID_MUTEX_LOCK)
  { }
  Free_Only(p);
}

/*------------------------------  Instance   -------------------------------*/
PID_t New_PID_Instance(void)
{
  PID_t tmp = (PID_t)MALLOC(sizeof(PID_Inst_t));
  if(tmp != NULL)
  {
    PID_InstanceReset(tmp);
    return tmp;
  }
  else
  {
    return NULL;
  }
}

/*-----------------------------  SetParam   ------------------------------*/
PID_Status PID_SetBasicParam(PID_Inst_t *pPID_Instance, const PID_Basic_Param_t *pParam_t)
{
  if((pPID_Instance != NULL) && (pParam_t != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Alpha = pParam_t->Alpha;
        pPID_Instance->Public.Epsilon = pParam_t->Epsilon;
        pPID_Instance->Public.Kd = pParam_t->Kd;
        pPID_Instance->Public.Kf = pParam_t->Kf;
        pPID_Instance->Public.Ki = pParam_t->Ki;
        pPID_Instance->Public.Kp = pParam_t->Kp;
        pPID_Instance->Public.Outputmax = pParam_t->Outputmax;
        pPID_Instance->Public.Summax = pParam_t->Summax;
        pPID_Instance->Public.SumOp_region = pParam_t->SumOp_region;
        //pPID_Instance->Flag |= PID_EN_BITF;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else
    {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Alpha(PID_Inst_t *pPID_Instance, const float Alpha)
{
  if((pPID_Instance != NULL)
      && (isfinite(Alpha)) && (Alpha >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Alpha = Alpha;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else
    {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Epsilon(PID_Inst_t *pPID_Instance, const float Epsilon)
{
  if((pPID_Instance != NULL)
      && (isfinite(Epsilon)) && (Epsilon >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Epsilon = Epsilon;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Kd(PID_Inst_t *pPID_Instance, const float Kd)
{
  if((pPID_Instance != NULL)
      && (isfinite(Kd)) && (Kd >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Kd = Kd;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Kf(PID_Inst_t *pPID_Instance, const float Kf)
{
  if((pPID_Instance != NULL)
      && (isfinite(Kf)) && (Kf >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Kf = Kf;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Ki(PID_Inst_t *pPID_Instance, const float Ki)
{
  if((pPID_Instance != NULL)
      && (isfinite(Ki)) && (Ki >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Ki = Ki;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Kp(PID_Inst_t *pPID_Instance, const float Kp)
{
  if((pPID_Instance != NULL)
      && (isfinite(Kp)) && (Kp >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Kp = Kp;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Outputmax(PID_Inst_t *pPID_Instance, const float Outputmax)
{
  if((pPID_Instance != NULL)
      && (isfinite(Outputmax)) && (Outputmax >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Outputmax = Outputmax;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Summax(PID_Inst_t *pPID_Instance, const float Summax)
{
  if((pPID_Instance != NULL)
      && (isfinite(Summax)) && (Summax >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Summax = Summax;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_SumOp_region(PID_Inst_t *pPID_Instance, const float SumOp_region)
{
  if((pPID_Instance != NULL)
      && (isfinite(SumOp_region)) && (SumOp_region >= 0))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.SumOp_region = SumOp_region;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

/*--------------------------------------------------------------------------------------------*/
PID_Status PID_SetParam_dt(PID_Inst_t *pPID_Instance, const float dt)
{
  if((pPID_Instance != NULL) && (dt < PID_RECP_FLOAT_EPSILON)
      && (isfinite(dt)) && (dt > PID_FLOAT_EPSILON))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->dt = dt;
        pPID_Instance->recp_dt = (1.0f/dt);
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_ResetParam_dt(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->dt = 1.0f;
        pPID_Instance->recp_dt = 1.0f;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_SumDecay(PID_Inst_t *pPID_Instance, SumDecay_func_t SumDecay)
{
  if((pPID_Instance != NULL) && (SumDecay != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->SumDecay = SumDecay;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_ResetParam_SumDecay(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->SumDecay = DefaultSumDecayInit;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_SetParam_Forward(PID_Inst_t *pPID_Instance, Forward_func_t Forward)
{
  if((pPID_Instance != NULL) && (Forward != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Forward = Forward;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_ResetParam_Forward(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Forward = DefaultForwardInit;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

/*--------------------------------------------------------------------------------------------*/

PID_Status PID_ResetBasicParam(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Public.Alpha = 0.1f;
        pPID_Instance->Public.Epsilon = 0.0f;
        pPID_Instance->Public.Kd = 0.0f;
        pPID_Instance->Public.Kf = 0.0f;
        pPID_Instance->Public.Ki = 0.0f;
        pPID_Instance->Public.Kp = 0.0f;
        pPID_Instance->Public.Outputmax = 0.0f;
        pPID_Instance->Public.Summax = 0.0f;
        pPID_Instance->Public.SumOp_region = 0.0f;
        pPID_Instance->Flag &= (~PID_EN_BITF);
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

/*----------------------------------  GetParam   ------------------------------------*/
PID_Status PID_GetBasicParam(const PID_Inst_t *pPID_Instance, PID_Basic_Param_t *pParam_t)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pParam_t != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        pParam_t->Alpha = pPID_Instance->Public.Alpha;
        pParam_t->Epsilon = pPID_Instance->Public.Epsilon;
        pParam_t->Kd = pPID_Instance->Public.Kd;
        pParam_t->Kf = pPID_Instance->Public.Kf;
        pParam_t->Ki = pPID_Instance->Public.Ki;
        pParam_t->Kp = pPID_Instance->Public.Kp;
        pParam_t->Outputmax = pPID_Instance->Public.Outputmax;
        pParam_t->Summax = pPID_Instance->Public.Summax;
        pParam_t->SumOp_region = pPID_Instance->Public.SumOp_region;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Alpha(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Alpha;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Epsilon(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Epsilon;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Kd(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Kd;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Kf(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Kf;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Ki(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Ki;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Kp(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Kp;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Outputmax(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Outputmax;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_Summax(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Summax;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_SumOp_region(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.SumOp_region;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetParam_dt(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->dt;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

_Bool PID_CmpParam_SumDecay(const PID_Inst_t *pPID_Instance, SumDecay_func_t SumDecay)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(pPID_Instance->SumDecay == SumDecay)
      { return 1; }
      else
      { return 0; }
    }
    else {
      return 0;
    }
  }
  else
  { return 0; }
}

_Bool PID_CmpParam_Forward(const PID_Inst_t *pPID_Instance, Forward_func_t Forward)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(pPID_Instance->Forward == Forward)
      { return 1; }
      else
      { return 0; }
    }
    else {
      return 0;
    }
  }
  else
  { return 0; }
}

/*----------------------------------  Enable or Disable  ------------------------------*/
void PID_Enable_All(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag |= PID_EN_BITF; }
}

void PID_Enable_P(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag |= PID_ENABLE_P; }
}

void PID_Enable_I(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag |= PID_ENABLE_I; }
}

void PID_Enable_D(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag |= PID_ENABLE_D; }
}

void PID_Enable_F(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag |= PID_ENABLE_F; }
}

void PID_Disable_All(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag &= (~PID_EN_BITF); }
}

void PID_Disable_P(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag &= (~PID_ENABLE_P); }
}

void PID_Disable_I(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag &= (~PID_ENABLE_I); }
}

void PID_Disable_D(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag &= (~PID_ENABLE_D); }
}

void PID_Disable_F(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {pPID_Instance->Flag &= (~PID_ENABLE_F); }
}

/*---------------------------------  GetContainer -------------------------------*/
PID_Status PID_GetContainer(const PID_Inst_t *pPID_Instance, PID_Container_t *pContainer_t)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pContainer_t != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        pContainer_t->Change = pPID_Instance->Change;
        pContainer_t->Change_filt = pPID_Instance->Change_filt;
        pContainer_t->D_term = pPID_Instance->D_term;
        pContainer_t->Err = pPID_Instance->Err;
        pContainer_t->F_term = pPID_Instance->F_term;
        pContainer_t->I_term = pPID_Instance->I_term;
        pContainer_t->last_Err = pPID_Instance->last_Err;
        pContainer_t->Output_f = pPID_Instance->Public.Output_f;
        pContainer_t->P_term = pPID_Instance->P_term;
        pContainer_t->Sum = pPID_Instance->Sum;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_Change(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Change;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_Change_filt(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Change_filt;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_D_term(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->D_term;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_Err(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Err;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_F_term(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->F_term;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_I_term(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->I_term;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_last_Err(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->last_Err;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetOutput_f(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Public.Output_f;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_P_term(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->P_term;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_GetContainer_Sum(const PID_Inst_t *pPID_Instance, float *pResult)
{
  PID_Status tmp = PID_OK;
  int8_t counter = PID_READ_DATA_MAX_CONUT;
  if((pPID_Instance != NULL) && (pResult != NULL))
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      do {
        tmp = PID_OK;
        --counter;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
        *pResult = pPID_Instance->Sum;
        if(pPID_Instance->Flag & PID_MUTEX_LOCK)
        { tmp = PID_WARN; }
      } while((tmp != PID_OK) && (counter > 0));
      return tmp;
    }
    else {
      if(pResult != NULL)
      { *pResult = 0.0f;  }
      return PID_ERR_2;
    }
  }
  else
  {
    if(pResult != NULL)
    { *pResult = 0.0f;  }
    return PID_ERR_0;
  }
}

PID_Status PID_ResetContainer(PID_Inst_t *pPID_Instance)
{
  if(pPID_Instance != NULL)
  {
    if(!(pPID_Instance->Flag & PID_DEACTIVE))
    {
      if(!(pPID_Instance->Flag & PID_MUTEX_LOCK))
      {
        pPID_Instance->Flag |= PID_MUTEX_LOCK; //  互斥锁上锁.
        pPID_Instance->Change = 0.0f;
        pPID_Instance->Change_filt = 0.0f;
        pPID_Instance->D_term = 0.0f;
        pPID_Instance->Err = 0.0f;
        pPID_Instance->F_term = 0.0f;
        pPID_Instance->I_term = 0.0f;
        pPID_Instance->last_Err = 0.0f;
        pPID_Instance->Public.Output_f = 0.0f;
        pPID_Instance->P_term = 0.0f;
        pPID_Instance->Sum = 0.0f;
        (pPID_Instance->Flag) &= (~PID_MUTEX_LOCK);  //  互斥锁解锁.
        return PID_OK;
      }
      else
      {
        return PID_BUSY;  //  互斥锁已锁,什么也不做,直接返回.
      }
    }
    else {
      return PID_ERR_2;
    }
  }
  else
  {
    return PID_ERR_0;
  }
}

#undef  PID_READ_DATA_MAX_CONUT
#undef  PID_EN_BITF
#undef  PID_MUTEX_LOCK
#undef  PID_DEACTIVE
#undef  PID_ENABLE_P
#undef  PID_ENABLE_I
#undef  PID_ENABLE_D
#undef  PID_ENABLE_F
#undef  PID_FLOAT_EPSILON
#undef  PID_RECP_FLOAT_EPSILON
