#include "rls.h"

// 设置对角矩阵 先假设参数之间不相关
void rls2_reset(rls2_t *r)
{
    if (!r)
        return;
    r->P00 = r->delta;
    r->P01 = 0.0f;
    r->P10 = 0.0f;
    r->P11 = r->delta;
}

// 生成P矩阵和初始参数 协方差矩阵
void rls2_init(rls2_t *r, float delta, float lambda, float theta0, float theta1)
{
    if (!r)
        return;
    r->delta = delta;
    r->lambda = lambda;
    rls2_reset(r);
    r->theta0 = theta0;
    r->theta1 = theta1;
}

// 更新RLS
void rls2_update(rls2_t *r, float x0, float x1, float y)
{
    if (!r)
        return;

    //计算增益K = (P*x) / denom  (当前参数不确定性与当前样本的耦合程度)    P矩阵*[x0, x1]^T
    const float px0 = r->P00 * x0 + r->P01 * x1; 
    const float px1 = r->P10 * x0 + r->P11 * x1;
    const float denom = r->lambda + x0 * px0 + x1 * px1; // 决定更新步长

    if (denom == 0.0f)
        return;

    const float k0 = px0 / denom;
    const float k1 = px1 / denom;

    const float y_hat = r->theta0 * x0 + r->theta1 * x1; // 预测
    const float err = y - y_hat;

    // 更新后验
    r->theta0 += k0 * err;
    r->theta1 += k1 * err;

    // 更新协方差矩阵 P = (P - K*x^T*P) / lambda
    r->P00 = (r->P00 - k0 * px0) / r->lambda;
    r->P01 = (r->P01 - k0 * px1) / r->lambda;
    r->P10 = (r->P10 - k1 * px0) / r->lambda;
    r->P11 = (r->P11 - k1 * px1) / r->lambda;
}
