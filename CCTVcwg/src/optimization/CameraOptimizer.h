#pragma once

#include "CandidateGenerator.h"

#include <chrono>

// Задаёт предельное время выбора из подготовленных установок.
struct OptimizationOptions
{
    std::chrono::milliseconds timeLimit{2000};
};

// Выбирает комплект камер с полным покрытием контрольных точек.
class CameraOptimizer
{
public:
    // Возвращает комплект, его цену и состояние доказательства оптимальности.
    static OptimizationResult solve(const CandidateResult& input,
                                    const OptimizationOptions& options = {},
                                    const std::atomic_bool* cancelled = nullptr);
};
