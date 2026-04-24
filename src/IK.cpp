#include "IK.h"






float ArcToAngle(float arc)//弧度转角度
{
  float angle = arc * (180 / PI);
  return angle;
}

float AngleToArc(float angle)//角度转弧度
{
  float art = angle * (PI / 180);
  return art;
}

//五连杆动学逆解
int RightInverseKinematics(float x, float y, float p, float* ax)
{ 
  x = constrain(x, -ConfigurationParameter.PostureRestrictions_x, ConfigurationParameter.PostureRestrictions_x);
  y = constrain(y, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);

  int error = 0;//坐标设置异常
  float AB = ConfigurationParameter.thigh;// 大腿长度m AB=ED
  float BC = ConfigurationParameter.shank;// 小腿长度m BC=DC

  float OA = ConfigurationParameter.MotorSpacing/2.0f; //
  float aOCF = 0;
  float aOCF2 = 0;
  float aAOC = 0;
  float OC = 0;
  float OF = 0;
  float FC = 0;
  float AC = 0;
  float aOAC = 0;
  float aOCA = 0;
  float aBAC = 0;
  float aBAG = 0;
  float OE = OA; //
  float aEOC = 0;
  float EC = 0;
  float aOCE = 0;
  float aOEC = 0;
  float aDEC = 0;
  float aDEH = 0;

  float pitch, x1, y1;

  pitch = AngleToArc(p);  //俯仰角

  x1 = x * cosf(pitch) - y * sinf(pitch);
  y1 = x * sinf(pitch) + y * cosf(pitch);
  
  OF = x1;
  FC = y1;

  //关节1
  OC = sqrtf(pow(OF, 2) + pow(FC, 2)); //https://zh.numberempire.com/right_triangle_calculator.php
  if (AC >= (AB + BC))  //超出结构最大范围
    return error = 1;
  aOCF = asinf(OF / OC);
  aAOC = AngleToArc(90) + aOCF;

  AC = sqrtf(pow(OA, 2) + pow(OC, 2) - 2 * OA * OC * cos(aAOC)); //https://zh.numberempire.com/arbitrary_triangle_calculator.php?__cf_chl_tk=vr4WMdDsGMhU1V4wG4xVXMisQ2Q6fSgLDuKK6VlnV4o-1734502544-1.0.1.1-CoxTBWpWtqs3CDDFrz5boHxA3INdl0yYHMOzF5kZz8w
  aOCA = acosf((pow(OC, 2) + pow(AC, 2) - pow(OA, 2)) / (2 * OC * AC));
  aOAC = PI - aOCA - aAOC;
  aBAC = acos((pow(AB, 2) + pow(AC, 2) - pow(BC, 2)) / (2 * AB * AC));
  aBAG = PI - aBAC - aOAC;
  //ax[0] = ArcToAngle(aBAG);//关节1角度

  //关节2
  aOCF2 = -aOCF;
  aEOC = AngleToArc(90) + aOCF2;

  EC = sqrtf(pow(OE, 2) + pow(OC, 2) - 2 * OE * OC * cos(aEOC));
  if (EC >= (AB + BC)) //超出结构最大范围
    return error = 2;
  aOCE = acosf((pow(OC, 2) + pow(EC, 2) - pow(OE, 2)) / (2 * OC * EC));
  aOEC = PI - aOCE - aEOC;
  aDEC = acos((pow(AB, 2) + pow(EC, 2) - pow(BC, 2)) / (2 * AB * EC));
  aDEH = PI - aDEC - aOEC;
  ax[1] = ArcToAngle(aDEH);//关节2角度
  ax[0] = ArcToAngle(aBAG);//关节1角度

  return error;
}



int LeftInverseKinematics(float x, float y, float p, float* ax)
{
  x = constrain(x, -ConfigurationParameter.PostureRestrictions_x, ConfigurationParameter.PostureRestrictions_x);
  y = constrain(y, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);
  
  x = -x;
  p = -p;
  int error = 0;//坐标设置异常
  float AB = ConfigurationParameter.thigh;// 大腿长度m AB=ED
  float BC = ConfigurationParameter.shank;// 小腿长度m BC=DC

  float OA = ConfigurationParameter.MotorSpacing/2.0f; //
  float aOCF = 0;
  float aOCF2 = 0;
  float aAOC = 0;
  float OC = 0;
  float OF = 0;
  float FC = 0;
  float AC = 0;
  float aOAC = 0;
  float aOCA = 0;
  float aBAC = 0;
  float aBAG = 0;
  float OE = OA; //
  float aEOC = 0;
  float EC = 0;
  float aOCE = 0;
  float aOEC = 0;
  float aDEC = 0;
  float aDEH = 0;

  float pitch, x1, y1;

  pitch = AngleToArc(p);  //俯仰角

  x1 = x * cosf(pitch) - y * sinf(pitch);
  y1 = x * sinf(pitch) + y * cosf(pitch);


  OF = -x1;
  FC = y1;

  //关节1
  OC = sqrtf(pow(OF, 2) + pow(FC, 2)); //https://zh.numberempire.com/right_triangle_calculator.php
  aOCF = asinf(OF / OC);
  aAOC = AngleToArc(90) + aOCF;

  AC = sqrtf(pow(OA, 2) + pow(OC, 2) - 2 * OA * OC * cos(aAOC)); //https://zh.numberempire.com/arbitrary_triangle_calculator.php?__cf_chl_tk=vr4WMdDsGMhU1V4wG4xVXMisQ2Q6fSgLDuKK6VlnV4o-1734502544-1.0.1.1-CoxTBWpWtqs3CDDFrz5boHxA3INdl0yYHMOzF5kZz8w
  if (AC >= (AB + BC))  //超出结构最大范围
  return error = 1;
  
  aOCA = acosf((pow(OC, 2) + pow(AC, 2) - pow(OA, 2)) / (2 * OC * AC));
  aOAC = PI - aOCA - aAOC;
  aBAC = acos((pow(AB, 2) + pow(AC, 2) - pow(BC, 2)) / (2 * AB * AC));
  aBAG = PI - aBAC - aOAC;
  //ax[0] = ArcToAngle(aBAG);//关节1角度

  //关节2
  aOCF2 = -aOCF;
  aEOC = AngleToArc(90) + aOCF2;

  EC = sqrtf(pow(OE, 2) + pow(OC, 2) - 2 * OE * OC * cos(aEOC));
  if (EC >= (AB + BC)) //超出结构最大范围
    return error = 2;
    
  aOCE = acosf((pow(OC, 2) + pow(EC, 2) - pow(OE, 2)) / (2 * OC * EC));
  aOEC = PI - aOCE - aEOC;
  aDEC = acos((pow(AB, 2) + pow(EC, 2) - pow(BC, 2)) / (2 * AB * EC));
  aDEH = PI - aDEC - aOEC;
  ax[1] = ArcToAngle(aDEH);//关节1角度
  ax[0] = ArcToAngle(aBAG);//关节1角度
  
  return error;
}
