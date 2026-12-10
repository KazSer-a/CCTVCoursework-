#pragma once

#include "../model/CameraTypes.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

class Project;

// Задаёт дискретизацию установок и пределы одного расчёта.
struct CandidateOptions
{
    double facadeStepMeters = 5.0;
    double azimuthStepDegrees = 10.0;
    std::vector<double> facadeHeightsMeters{3.0};
    std::vector<double> tiltsDegrees{-15.0, 0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0};
    std::size_t maxSamples = 16384;
    std::size_t maxMountPositions = 100000;
    std::size_t maxCandidates = 250000;
    std::size_t maxWork = 50000000;
};

// Хранит установку и маску покрытия в порядке контрольных точек результата.
struct CameraCandidate
{
    CameraPlacement placement;
    std::vector<std::uint64_t> coverage;
};

// Показывает, завершилось ли формирование полного набора вариантов.
enum class CandidateStatus
{
    Completed,
    InvalidInput,
    LimitReached,
    SampleLimitReached,
    Cancelled
};

// Передаёт оптимизатору контрольные точки и варианты установки.
struct CandidateResult
{
    CandidateStatus status = CandidateStatus::InvalidInput;
    std::vector<CoverageSample> samples;
    std::vector<CameraCandidate> candidates;
};

// Генерирует установки на фасадах и опорах для неизменяемого плана.
class CandidateGenerator
{
public:
    // Возвращает варианты для точек, ещё не покрытых вручную, либо статус прерывания.
    static CandidateResult generate(const Project& project, const std::vector<CameraModel>& models,
                                    const CandidateOptions& options = {},
                                    const std::atomic_bool* cancelled = nullptr);
};