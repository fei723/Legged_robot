#include "filter.h"

// ================= PT1 一阶低通滤波器 =================
float pt1FilterGain(float f_cut, float dT) {
    float RC = 1.0f / (2.0f * M_PI * f_cut);
    return dT / (RC + dT);
}

void pt1FilterInit(pt1Filter_t *filter, float k) {
    filter->state = 0.0f;
    filter->k = k;
}

void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k) {
    filter->k = k;
}

float pt1FilterApply(pt1Filter_t *filter, float input) {
    filter->state = filter->state + filter->k * (input - filter->state);
    return filter->state;
}

// ================= Biquad 二阶滤波器 =================
float filterGetNotchQ(float centerFreq, float cutoffFreq) {
    float octaves = log2f(centerFreq / cutoffFreq) * 2.0f;
    return sqrtf(powf(2.0f, octaves)) / (powf(2.0f, octaves) - 1.0f);
}

void biquadFilterInit(biquadFilter_t *filter, float filterFreq, unsigned int refreshRate, float Q, biquadFilterType_e filterType) {
    float omega = 2.0f * M_PI * filterFreq / refreshRate;
    float sn = sinf(omega);
    float cs = cosf(omega);
    float alpha = sn / (2.0f * Q);
    float a0 = 0;

    switch (filterType) {
        case FILTER_LPF:
            filter->b0 = (1.0f - cs) / 2.0f;
            filter->b1 = 1.0f - cs;
            filter->b2 = (1.0f - cs) / 2.0f;
            a0 = 1.0f + alpha;
            filter->a1 = -2.0f * cs;
            filter->a2 = 1.0f - alpha;
            break;
        case FILTER_NOTCH:
            filter->b0 = 1.0f;
            filter->b1 = -2.0f * cs;
            filter->b2 = 1.0f;
            a0 = 1.0f + alpha;
            filter->a1 = -2.0f * cs;
            filter->a2 = 1.0f - alpha;
            break;
        case FILTER_BPF:
            filter->b0 = alpha;
            filter->b1 = 0.0f;
            filter->b2 = -alpha;
            a0 = 1.0f + alpha;
            filter->a1 = -2.0f * cs;
            filter->a2 = 1.0f - alpha;
            break;
    }

    // 系数归一化
    filter->b0 /= a0;
    filter->b1 /= a0;
    filter->b2 /= a0;
    filter->a1 /= a0;
    filter->a2 /= a0;

    // 清除历史状态
    filter->x1 = filter->x2 = 0;
    filter->y1 = filter->y2 = 0;
}

void biquadFilterUpdate(biquadFilter_t *filter, unsigned int filterFreq, unsigned int refreshRate, float Q, biquadFilterType_e filterType) {
    biquadFilterInit(filter, (float)filterFreq, refreshRate, Q, filterType);
}

void biquadFilterInitLPF(biquadFilter_t *filter, unsigned int filterFreq, unsigned int samplingFreq) {
    biquadFilterInit(filter, (float)filterFreq, samplingFreq, 0.707f, FILTER_LPF); // 0.707 为 Butterworth Q值
}

void biquadFilterInitNotch(biquadFilter_t *filter, unsigned int samplingFreq, unsigned int filterFreq, unsigned int cutoffHz) {
    float Q = filterGetNotchQ((float)filterFreq, (float)cutoffHz);
    biquadFilterInit(filter, (float)filterFreq, samplingFreq, Q, FILTER_NOTCH);
}

float biquadFilterApply(biquadFilter_t *filter, float input) {
    // Direct Form 1
    float result = filter->b0 * input + filter->b1 * filter->x1 + filter->b2 * filter->x2 
                 - filter->a1 * filter->y1 - filter->a2 * filter->y2;

    // 状态更新
    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = result;

    return result;
}