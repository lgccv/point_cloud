#ifndef MATH_NUMERIC_H_
#define MATH_NUMERIC_H_
#include <math.h>
#include <functional>
#include <iomanip>
#include <iostream>
#include <type_traits>
#include <vector>

namespace math {

/**
 * @brief 高斯-勒让德积分公式
 *
 * @param t0 积分区间
 * @param t1 积分区间
 * @param fx 被积函数
 * @return double
 */
double gaussLegendre(double t0, double t1, const std::function<double(double)> &fx);

constexpr float g_limit_zero = 1e-6f;

// 判断是否为0
static bool isZero(const float value) { return std::abs(value) < g_limit_zero; }

}  // namespace math

#endif