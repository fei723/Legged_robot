#ifndef FILTER_H
#define FILTER_H

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// PT1滤波器结构体
typedef struct {
    float state;
    float k;
} pt1Filter_t;

// 二阶滤波器类型
typedef enum {
    FILTER_LPF,
    FILTER_NOTCH,
    FILTER_BPF
} biquadFilterType_e;

// 二阶滤波器结构体
typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} biquadFilter_t;

// PT1低通滤波器
float pt1FilterGain(float f_cut, float dT);
void pt1FilterInit(pt1Filter_t *filter, float k);
void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k);
float pt1FilterApply(pt1Filter_t *filter, float input);

// 二阶滤波器
float filterGetNotchQ(float centerFreq, float cutoffFreq);
void biquadFilterInit(biquadFilter_t *filter, float filterFreq, unsigned int refreshRate, float Q, biquadFilterType_e filterType);
void biquadFilterUpdate(biquadFilter_t *filter, unsigned int filterFreq, unsigned int refreshRate, float Q, biquadFilterType_e filterType);
void biquadFilterInitLPF(biquadFilter_t *filter, unsigned int filterFreq, unsigned int samplingFreq);
void biquadFilterInitNotch(biquadFilter_t *filter, unsigned int samplingFreq, unsigned int filterFreq, unsigned int cutoffHz);
float biquadFilterApply(biquadFilter_t *filter, float input);

#endif