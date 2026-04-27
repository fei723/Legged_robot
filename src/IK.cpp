#include "IK.h"

// ========================
// 这里定义实体 + 填参数
// ========================
ConfigurationParameter_t ConfigurationParameter = {
    .LimitPitchAngle = 35.0,
    .LimitRollAngle = 15.0,
    .MaxHigh = 0.37,
    .MinLow = 0.13,
    .PostureRestrictions_x = 0.08,
    .DefaultHeight = 0.25,
    .ParallelHigh = 0.143331,

    .BodyWeight = 3.0,
    .WheelTrack = 0.4118,
    .thigh = 0.15,
    .shank = 0.24,
    .MotorSpacing = 0.085,

    .PayloadWeight = 0,
    .PitchControlCompensation = 85,
    .AccOffsetX = 0,
    .JumpingState = 0
};

float ArcToAngle(float arc) {
    return arc * (180.0f / PI);
}

float AngleToArc(float angle) {
    return angle * (PI / 180.0f);
}

int RightInverseKinematics(float x, float y, float p, float* ax) {
    x = constrain(x, -ConfigurationParameter.PostureRestrictions_x, ConfigurationParameter.PostureRestrictions_x);
    y = constrain(y, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);

    int error = 0;
    float AB = ConfigurationParameter.thigh;
    float BC = ConfigurationParameter.shank;
    float OA = ConfigurationParameter.MotorSpacing / 2.0f;

    float aOCF = 0, aOCF2 = 0, aAOC = 0, OC = 0, OF = 0, FC = 0;
    float AC = 0, aOAC = 0, aOCA = 0, aBAC = 0, aBAG = 0;
    float OE = OA, aEOC = 0, EC = 0, aOCE = 0, aOEC = 0, aDEC = 0, aDEH = 0;

    float pitch = AngleToArc(p);
    float x1 = x * cosf(pitch) - y * sinf(pitch);
    float y1 = x * sinf(pitch) + y * cosf(pitch);

    OF = x1;
    FC = y1;

    OC = sqrtf(OF * OF + FC * FC);
    if (AC >= AB + BC) return 1;

    aOCF = asinf(OF / OC);
    aAOC = AngleToArc(90) + aOCF;
    AC = sqrtf(OA * OA + OC * OC - 2 * OA * OC * cosf(aAOC));

    aOCA = acosf((OC * OC + AC * AC - OA * OA) / (2 * OC * AC));
    aOAC = PI - aOCA - aAOC;
    aBAC = acosf((AB * AB + AC * AC - BC * BC) / (2 * AB * AC));
    aBAG = PI - aBAC - aOAC;

    aOCF2 = -aOCF;
    aEOC = AngleToArc(90) + aOCF2;
    EC = sqrtf(OE * OE + OC * OC - 2 * OE * OC * cosf(aEOC));

    if (EC >= AB + BC) return 2;

    aOCE = acosf((OC * OC + EC * EC - OE * OE) / (2 * OC * EC));
    aOEC = PI - aOCE - aEOC;
    aDEC = acosf((AB * AB + EC * EC - BC * BC) / (2 * AB * EC));
    aDEH = PI - aDEC - aOEC;



    ax[0] = -aBAG;
    ax[1] = aDEH;
    // ax[0] = ArcToAngle(aBAG);
    // ax[1] = ArcToAngle(aDEH);

    return 0;
}

int LeftInverseKinematics(float x, float y, float p, float* ax) {
    x = -x;
    p = -p;

    x = constrain(x, -ConfigurationParameter.PostureRestrictions_x, ConfigurationParameter.PostureRestrictions_x);
    y = constrain(y, ConfigurationParameter.MinLow, ConfigurationParameter.MaxHigh);

    int error = 0;
    float AB = ConfigurationParameter.thigh;
    float BC = ConfigurationParameter.shank;
    float OA = ConfigurationParameter.MotorSpacing / 2.0f;

    float aOCF = 0, aOCF2 = 0, aAOC = 0, OC = 0, OF = 0, FC = 0;
    float AC = 0, aOAC = 0, aOCA = 0, aBAC = 0, aBAG = 0;
    float OE = OA, aEOC = 0, EC = 0, aOCE = 0, aOEC = 0, aDEC = 0, aDEH = 0;

    float pitch = AngleToArc(p);
    float x1 = x * cosf(pitch) - y * sinf(pitch);
    float y1 = x * sinf(pitch) + y * cosf(pitch);

    OF = -x1;
    FC = y1;

    OC = sqrtf(OF * OF + FC * FC);
    aOCF = asinf(OF / OC);
    aAOC = AngleToArc(90) + aOCF;
    AC = sqrtf(OA * OA + OC * OC - 2 * OA * OC * cosf(aAOC));

    if (AC >= AB + BC) return 1;

    aOCA = acosf((OC * OC + AC * AC - OA * OA) / (2 * OC * AC));
    aOAC = PI - aOCA - aAOC;
    aBAC = acosf((AB * AB + AC * AC - BC * BC) / (2 * AB * AC));
    aBAG = PI - aBAC - aOAC;

    aOCF2 = -aOCF;
    aEOC = AngleToArc(90) + aOCF2;
    EC = sqrtf(OE * OE + OC * OC - 2 * OE * OC * cosf(aEOC));

    if (EC >= AB + BC) return 2;

    aOCE = acosf((OC * OC + EC * EC - OE * OE) / (2 * OC * EC));
    aOEC = PI - aOCE - aEOC;
    aDEC = acosf((AB * AB + EC * EC - BC * BC) / (2 * AB * EC));
    aDEH = PI - aDEC - aOEC;


    ax[0] = -aBAG;
    ax[1] = aDEH;
    // ax[0] = ArcToAngle(aBAG);
    // ax[1] = ArcToAngle(aDEH);

    return 0;
}