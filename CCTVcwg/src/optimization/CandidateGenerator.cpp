#include "CandidateGenerator.h"

#include "../geometry/VisibilityCalculator.h"
#include "../model/Project.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>

namespace
{
using VisibilityCalculator::ObstacleIndex;
using VisibilityCalculator::TargetDirection;

constexpr std::size_t maxMaskWords = 8000000;
constexpr double angleTolerance = 1e-10;

// Связывает рассчитанное направление с индексом контрольной точки.
struct Hit
{
    std::size_t sampleIndex;
    TargetDirection direction;
};

// Хранит монтажную позицию и цели с незагороженной линией видимости.
struct Mount
{
    CameraPose pose;
    std::vector<Hit> hits;
};

// Ограничивает работу и проверяет запрос на отмену.
struct Work
{
    std::size_t remaining;
    const std::atomic_bool* cancelled;
    CandidateStatus status = CandidateStatus::Completed;

    // Резервирует одну операцию в пределах оставшегося бюджета.
    bool step()
    {
        if (cancelled && cancelled->load(std::memory_order_relaxed))
            status = CandidateStatus::Cancelled;
        else if (remaining == 0)
            status = CandidateStatus::LimitReached;
        else
            --remaining;
        return status == CandidateStatus::Completed;
    }
};

// Проверяет параметры дискретизации и пределы выделения памяти.
bool validOptions(const CandidateOptions& options)
{
    const auto validHeight = [](double height) { return std::isfinite(height) && height > 0.0; };
    const auto validTilt = [](double tilt) { return std::isfinite(tilt) && std::abs(tilt) <= 90.0; };
    return std::isfinite(options.facadeStepMeters) && options.facadeStepMeters > 0.0 &&
           options.azimuthStepDegrees >= 1.0 && options.azimuthStepDegrees <= 360.0 &&
           !options.facadeHeightsMeters.empty() && options.facadeHeightsMeters.size() <= 32 &&
           !options.tiltsDegrees.empty() && options.tiltsDegrees.size() <= 181 &&
           options.maxSamples > 0 && options.maxMountPositions > 0 &&
           options.maxCandidates > 0 && options.maxWork > 0 &&
           std::all_of(options.facadeHeightsMeters.begin(), options.facadeHeightsMeters.end(), validHeight) &&
           std::all_of(options.tiltsDegrees.begin(), options.tiltsDegrees.end(), validTilt);
}

// Проверяет расчётные характеристики модели камеры.
bool validModel(const CameraModel& model)
{
    return std::isfinite(model.rangeMeters) && model.rangeMeters > 0.0 &&
           model.horizontalFovDegrees > 0.0 && model.horizontalFovDegrees <= 360.0 &&
           model.verticalFovDegrees > 0.0 && model.verticalFovDegrees <= 180.0;
}

// Формирует контрольные точки в порядке целей модели плана.
CandidateStatus collectSamples(const Project& project, const CandidateOptions& options, Work& work,
                               std::vector<CoverageSample>& samples)
{
    for (const auto& target : project.targets())
    {
        if (!work.step())
            return work.status;

        if (const auto* point = std::get_if<ObservationPoint>(&target.geometry))
        {
            if (samples.size() == options.maxSamples)
                return CandidateStatus::LimitReached;
            samples.push_back({target.id, point->position, point->heightMeters});
            continue;
        }

        const auto points = Project::sampleLine(std::get<ObservationLine>(target.geometry));
        if (points.empty() || points.size() > options.maxSamples - samples.size())
            return CandidateStatus::LimitReached;

        for (const auto& point : points)
            samples.push_back({target.id, point.position, point.heightMeters});
    }
    return CandidateStatus::Completed;
}

// Добавляет позиции на допустимых участках одного контура.
CandidateStatus collectRing(const Project& project, const ObstacleIndex& obstacles,
                            const Building& building, const std::vector<PlanPoint>& ring,
                            const CandidateOptions& options, Work& work, std::vector<Mount>& mounts)
{
    for (std::size_t edge = 0; edge < ring.size(); ++edge)
    {
        const auto a = ring[edge];
        const auto b = ring[(edge + 1) % ring.size()];
        const double dx = b.xMeters - a.xMeters;
        const double dy = b.yMeters - a.yMeters;
        const double count = std::ceil(std::hypot(dx, dy) / options.facadeStepMeters);
        if (!work.step())
            return work.status;
        if (!std::isfinite(count) || count >= static_cast<double>(std::numeric_limits<std::size_t>::max()) ||
            count > static_cast<double>(work.remaining))
            return CandidateStatus::LimitReached;

        // Середины интервалов дают точки на коротких рёбрах и не дублируют углы.
        for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i)
        {
            if (!work.step())
                return work.status;

            const double fraction = (static_cast<double>(i) + 0.5) / count;
            const PlanPoint point{a.xMeters + dx * fraction, a.yMeters + dy * fraction};
            if (project.isMountForbidden(point) || obstacles.containsBuildingInterior(point))
                continue;

            for (const double height : options.facadeHeightsMeters)
            {
                if (building.heightMeters && height > *building.heightMeters)
                    continue;
                if (mounts.size() == options.maxMountPositions)
                    return CandidateStatus::LimitReached;
                mounts.push_back({CameraPose{point, height}, {}});
            }
        }
    }
    return CandidateStatus::Completed;
}

// Собирает опоры, наружные фасады и фасады внутренних дворов.
CandidateStatus collectMounts(const Project& project, const ObstacleIndex& obstacles,
                              const CandidateOptions& options, Work& work, std::vector<Mount>& mounts)
{
    for (const auto& pole : project.poles())
    {
        if (!work.step())
            return work.status;
        if (project.isMountForbidden(pole.position) || obstacles.containsBuildingInterior(pole.position))
            continue;
        if (mounts.size() == options.maxMountPositions)
            return CandidateStatus::LimitReached;
        mounts.push_back({CameraPose{pole.position, pole.heightMeters}, {}});
    }

    for (const auto& building : project.buildings())
    {
        for (const auto& part : building.footprints)
        {
            auto status = collectRing(project, obstacles, building, part.outerRing, options, work, mounts);
            if (status != CandidateStatus::Completed)
                return status;

            for (const auto& hole : part.innerRings)
            {
                status = collectRing(project, obstacles, building, hole, options, work, mounts);
                if (status != CandidateStatus::Completed)
                    return status;
            }
        }
    }

    // Совпадающие координаты и высоты дают одну и ту же линию видимости.
    const auto key = [](const Mount& mount) {
        return std::tie(mount.pose.position.xMeters, mount.pose.position.yMeters, mount.pose.heightMeters);
    };
    std::sort(mounts.begin(), mounts.end(), [&](const Mount& a, const Mount& b) {
        return key(a) < key(b);
    });
    mounts.erase(std::unique(mounts.begin(), mounts.end(), [&](const Mount& a, const Mount& b) {
                     return key(a) == key(b);
                 }), mounts.end());
    return CandidateStatus::Completed;
}

// Проверяет, подходит ли направление хотя бы для одной модели и допустимого наклона.
bool hasOrientation(const TargetDirection& direction, const std::vector<CameraModel>& models,
                    const std::vector<double>& tilts, double azimuthStep, Work& work)
{
    const double offset = std::abs(std::remainder(direction.azimuthDegrees, azimuthStep));
    const auto upper = std::lower_bound(tilts.begin(), tilts.end(), direction.tiltDegrees);
    const auto lower = upper == tilts.begin() ? upper : std::prev(upper);
    const double tilt = upper == tilts.end() ||
                                std::abs(*lower - direction.tiltDegrees) < std::abs(*upper - direction.tiltDegrees)
                            ? *lower : *upper;
    for (const auto& model : models)
    {
        if (!work.step())
            return false;
        if (offset <= model.horizontalFovDegrees / 2.0 + angleTolerance &&
            VisibilityCalculator::inVerticalField(model, tilt, direction))
            return true;
    }
    return false;
}

// Отбирает крепления от каждой цели и трассирует только достижимые пары.
CandidateStatus collectHits(const std::vector<CoverageSample>& samples,
                            const std::vector<CameraModel>& models, const std::vector<double>& tilts,
                            const ObstacleIndex& obstacles, double azimuthStep,
                            Work& work, std::vector<Mount>& mounts)
{
    constexpr std::size_t maxHits = 2000000;
    const auto best = std::max_element(models.begin(), models.end(), [](const CameraModel& a, const CameraModel& b) {
        return a.rangeMeters < b.rangeMeters;
    });
    const double range = best->rangeMeters;
    std::size_t hitCount = 0;

    for (std::size_t i = 0; i < samples.size(); ++i)
    {
        if (!work.step())
            return work.status;
        const auto& sample = samples[i];
        const ObservationPoint target{sample.position, sample.heightMeters};
        const double upperX = target.position.xMeters + range;
        const auto first = std::lower_bound(mounts.begin(), mounts.end(),
                                            target.position.xMeters - range, [](const Mount& mount, double x) {
                                                return mount.pose.position.xMeters < x;
                                            });

        for (auto mount = first; mount != mounts.end() && mount->pose.position.xMeters <= upperX; ++mount)
        {
            if (!work.step())
                return work.status;
            if (std::abs(target.position.yMeters - mount->pose.position.yMeters) > range)
                continue;

            const auto direction = VisibilityCalculator::directionTo(mount->pose, target);
            if (!direction || direction->distanceMeters > range ||
                !hasOrientation(*direction, models, tilts, azimuthStep, work))
            {
                if (work.status != CandidateStatus::Completed)
                    return work.status;
                continue;
            }
            if (!obstacles.unobstructed(mount->pose, target))
                continue;

            if (hitCount == maxHits)
                return CandidateStatus::LimitReached;
            ++hitCount;
            mount->hits.push_back({i, *direction});
        }
    }
    return CandidateStatus::Completed;
}

// Заполняет маски вариантов одной модели на одной позиции.
CandidateStatus emitCandidates(const Mount& mount, const CameraModel& model,
                               const CandidateOptions& options, int headings,
                               Work& work, CandidateResult& result)
{
    const double step = 360.0 / headings;
    const std::size_t words = (result.samples.size() - 1) / 64 + 1;
    const std::size_t limit = std::min(options.maxCandidates, maxMaskWords / words);
    std::map<std::size_t, std::vector<std::uint64_t>> masks;

    for (const auto& hit : mount.hits)
    {
        const double half = model.horizontalFovDegrees / 2.0 + angleTolerance;
        const auto first = static_cast<int>(std::ceil((hit.direction.azimuthDegrees - half) / step));
        const auto last = static_cast<int>(std::floor((hit.direction.azimuthDegrees + half) / step));
        for (std::size_t i = 0; i < options.tiltsDegrees.size(); ++i)
        {
            if (!work.step())
                return work.status;
            if (!VisibilityCalculator::inVerticalField(model, options.tiltsDegrees[i], hit.direction))
                continue;

            for (int angle = first; angle <= last && angle < first + headings; ++angle)
            {
                if (!work.step())
                    return work.status;
                const int azimuth = (angle % headings + headings) % headings;
                const auto key = i * headings + azimuth;
                auto [mask, created] = masks.try_emplace(key, words, std::uint64_t{0});
                if (created && masks.size() > maxMaskWords / words)
                    return CandidateStatus::LimitReached;
                mask->second[hit.sampleIndex / 64] |= std::uint64_t{1} << (hit.sampleIndex % 64);
            }
        }
    }

    // Одинаковое покрытие одной модели в одной позиции имеет одинаковую стоимость.
    std::set<std::vector<std::uint64_t>> emitted;
    for (auto& [key, mask] : masks)
    {
        if (!work.step())
            return work.status;
        if (!emitted.insert(mask).second)
            continue;
        if (result.candidates.size() == limit)
            return CandidateStatus::LimitReached;

        CameraPose pose = mount.pose;
        pose.azimuthDegrees = (key % headings) * step;
        pose.tiltDegrees = options.tiltsDegrees[key / headings];
        result.candidates.push_back({CameraPlacement{model, pose}, std::move(mask)});
    }
    return CandidateStatus::Completed;
}
}

// Генерирует покрытие с однократной проверкой препятствий для каждой пары.
CandidateResult CandidateGenerator::generate(const Project& project, const std::vector<CameraModel>& models,
                                             const CandidateOptions& options, const std::atomic_bool* cancelled)
{
    if (!validOptions(options) || models.empty() ||
        !std::all_of(models.begin(), models.end(), validModel))
        return {};

    Work work{options.maxWork, cancelled};
    if (!work.step())
        return {work.status, {}, {}};

    CandidateResult result;
    auto status = collectSamples(project, options, work, result.samples);
    if (status != CandidateStatus::Completed)
        return {status, {}, {}};
    if (result.samples.empty())
        return {CandidateStatus::Completed, {}, {}};

    const ObstacleIndex obstacles(project.buildings(), project.fences());
    std::vector<Mount> mounts;
    status = collectMounts(project, obstacles, options, work, mounts);
    if (status != CandidateStatus::Completed)
        return {status, {}, {}};

    const auto headings = static_cast<int>(std::ceil(360.0 / options.azimuthStepDegrees));
    auto tilts = options.tiltsDegrees;
    std::sort(tilts.begin(), tilts.end());
    status = collectHits(result.samples, models, tilts, obstacles, 360.0 / headings, work, mounts);
    if (status != CandidateStatus::Completed)
        return {status, {}, {}};

    for (const auto& mount : mounts)
    {
        if (!work.step())
            return {work.status, {}, {}};
        if (mount.hits.empty())
            continue;
        for (const auto& model : models)
        {
            status = emitCandidates(mount, model, options, headings, work, result);
            if (status != CandidateStatus::Completed)
                return {status, {}, {}};
        }
    }

    result.status = CandidateStatus::Completed;
    return result;
}