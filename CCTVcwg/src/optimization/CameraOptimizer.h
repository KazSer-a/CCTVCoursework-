#pragma once

#include "CandidateGenerator.h"

#include <chrono>

// Задаёт предельное время выбора из подготовленных установок.
struct OptimizationOptions
{
    std::chrono::milliseconds timeLimit{2000};
};

// Покрывает достижимые точки, минимизируя число камер, затем стоимость.
class CameraOptimizer
{
public:
    // Возвращает комплект, его цену, непокрытые точки и состояние доказательства оптимальности.
    static OptimizationResult solve(const CandidateResult& input,
                                    const OptimizationOptions& options = {},
                                    const std::atomic_bool* cancelled = nullptr);
};
