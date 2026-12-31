/* Simple 2-parameter RLS for k1/k2 */
#ifndef SUPER_RLS_H
#define SUPER_RLS_H

#include <stdint.h>

typedef struct {
    float lambda; //遗忘因子
    float delta; // 初始协方差
    float P00, P01, P10, P11; // 协方差矩阵元素
    float theta0, theta1; // 参数向量
} rls2_t;

void rls2_init(rls2_t *r, float delta, float lambda, float theta0, float theta1);
void rls2_reset(rls2_t *r);
void rls2_update(rls2_t *r, float x0, float x1, float y);

#endif
