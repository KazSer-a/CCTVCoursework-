#include "CandidateGenerator.h"

#include "../geometry/VisibilityCalculator.h"
#include "../model/Project.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <unordered_map>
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

// Ограничивает сбор креплений окрестностями контрольных точек.
struct TargetRange
{
    const std::vector<PlanPoint>& positions;
    double meters;

    // Проверяет, попадает ли хотя бы одна точка в расширенные границы отрезка.
    bool near(PlanPoint a, PlanPoint b, Work& work) const
    {
        const double lowX = std::min(a.xMeters, b.xMeters) - meters;
        const double highX = std::max(a.xMeters, b.xMeters) + meters;
        const double lowY = std::min(a.yMeters, b.yMeters) - meters;
        const double highY = std::max(a.yMeters, b.yMeters) + meters;
        const auto first = std::lower_bound(positions.begin(), positions.end(), lowX,
                                            [](PlanPoint point, double x) { return point.xMeters < x; });
        for (auto it = first; it != positions.end() && it->xMeters <= highX; ++it)
        {
            if (!work.step())
                return false;
            if (it->yMeters >= lowY && it->yMeters <= highY)
                return true;
        }
        return false;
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

// Формирует контрольные точки, исключая покрытые допустимыми ручными камерами до проверки общего лимита.
CandidateStatus collectSamples(const Project& project, const ObstacleIndex& obstacles,
                               const CandidateOptions& options, Work& work,
                               std::vector<CoverageSample>& samples)
{
    std::vector<const CameraPlacement*> manualCameras;
    for (const auto& camera : project.cameras())
    {
        if (!work.step())
            return work.status;
        if (!camera.automatic && !project.isMountForbidden(camera.pose.position))
            manualCameras.push_back(&camera);
    }

    const auto add = [&](PlanObjectId id, const ObservationPoint& point) {
        if (!work.step())
            return work.status;
        for (const auto* camera : manualCameras)
        {
            if (!work.step())
                return work.status;
            if (VisibilityCalculator::visible(*camera, point, obstacles))
                return CandidateStatus::Completed;
        }

        if (samples.size() == options.maxSamples)
            return CandidateStatus::SampleLimitReached;
        samples.push_back({id, point.position, point.heightMeters});
        return CandidateStatus::Completed;
    };

    for (const auto& target : project.targets())
    {
        if (const auto* point = std::get_if<ObservationPoint>(&target.geometry))
        {
            const auto status = add(target.id, *point);
            if (status != CandidateStatus::Completed)
                return status;
            continue;
        }

        for (const auto& point : Project::sampleLine(std::get<ObservationLine>(target.geometry)))
        {
            const auto status = add(target.id, point);
            if (status != CandidateStatus::Completed)
                return status;
        }
    }
    return CandidateStatus::Completed;
}

// Возвращает свободные интервалы ребра после вычитания запретов.
std::vector<std::pair<double, double>> allowedIntervals(const Project& project, const FacadeEdge& edge)
{
    std::vector<std::pair<double, double>> blocked;
    for (const auto& ban : project.facadeBans())
        if (ban.facade.buildingId == edge.buildingId && ban.facade.footprint == edge.footprint &&
            ban.facade.ring == edge.ring && ban.facade.edge == edge.edge)
            blocked.emplace_back(ban.from, ban.to);

    std::sort(blocked.begin(), blocked.end());
    std::vector<std::pair<double, double>> intervals;
    double begin = 0.0;
    for (const auto& [from, to] : blocked)
    {
        if (from > begin)
            intervals.emplace_back(begin, from);
        begin = std::max(begin, to);
    }
    if (begin < 1.0)
        intervals.emplace_back(begin, 1.0);
    return intervals;
}

// Добавляет позиции на допустимых участках одного контура.
CandidateStatus collectRing(const Project& project, const ObstacleIndex& obstacles,
                            const Building& building, const std::vector<PlanPoint>& ring,
                            std::size_t footprint, std::size_t ringIndex, const CandidateOptions& options, const TargetRange& reach,
                            Work& work, std::vector<Mount>& mounts)
{
    for (std::size_t edge = 0; edge < ring.size(); ++edge)
    {
        const auto a = ring[edge];
        const auto b = ring[(edge + 1) % ring.size()];
        const double dx = b.xMeters - a.xMeters;
        const double dy = b.yMeters - a.yMeters;
        if (!work.step())
            return work.status;
        if (!reach.near(a, b, work))
        {
            if (work.status != CandidateStatus::Completed)
                return work.status;
            continue;
        }

        const double length = std::hypot(dx, dy);
        const auto intervals = allowedIntervals(project, {building.id, footprint, ringIndex, edge});
        for (const auto& [from, to] : intervals)
        {
            const double count = std::ceil(length * (to - from) / options.facadeStepMeters);
            if (!std::isfinite(count) || count >= static_cast<double>(std::numeric_limits<std::size_t>::max()) ||
                count > static_cast<double>(work.remaining))
                return CandidateStatus::LimitReached;

            // Каждая свободная часть получает хотя бы одну позицию даже на коротком ребре.
            for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i)
            {
                if (!work.step())
                    return work.status;

                const double fraction = from + (to - from) * (static_cast<double>(i) + 0.5) / count;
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
    }
    return CandidateStatus::Completed;
}

// Собирает опоры, наружные фасады и фасады внутренних дворов.
CandidateStatus collectMounts(const Project& project, const ObstacleIndex& obstacles,
                              const CandidateOptions& options, const TargetRange& reach,
                              Work& work, std::vector<Mount>& mounts)
{
    for (const auto& pole : project.poles())
    {
        if (!work.step())
            return work.status;
        if (!reach.near(pole.position, pole.position, work))
        {
            if (work.status != CandidateStatus::Completed)
                return work.status;
            continue;
        }

        if (project.isMountForbidden(pole.position) || obstacles.containsBuildingInterior(pole.position))
            continue;
        if (mounts.size() == options.maxMountPositions)
            return CandidateStatus::LimitReached;
        mounts.push_back({CameraPose{pole.position, pole.heightMeters, 0.0, 0.0, pole.id}, {}});
    }

    for (const auto& building : project.buildings())
    {
        for (std::size_t footprint = 0; footprint < building.footprints.size(); ++footprint)
        {
            const auto& part = building.footprints[footprint];
            auto status = collectRing(project, obstacles, building, part.outerRing, footprint, 0,
                                      options, reach, work, mounts);
            if (status != CandidateStatus::Completed)
                return status;

            for (std::size_t hole = 0; hole < part.innerRings.size(); ++hole)
            {
                status = collectRing(project, obstacles, building, part.innerRings[hole], footprint,
                                     hole + 1, options, reach, work, mounts);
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
        if (key(a) != key(b))
            return key(a) < key(b);
        return a.pose.poleId != 0 && (b.pose.poleId == 0 || a.pose.poleId < b.pose.poleId);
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
        if (direction.distanceMeters > model.rangeMeters)
            continue;
        if (model.horizontalFovDegrees < 180.0 && model.verticalFovDegrees < 180.0)
        {
            // Полууглы в сумме ограничивают диагональный полуугол камеры сверху.
            const double bound = std::min(90.0, (model.horizontalFovDegrees + model.verticalFovDegrees) / 2.0);
            if (std::abs(tilt - direction.tiltDegrees) <= bound + angleTolerance)
                return true;
        }
        else if ((direction.vertical || offset <= model.horizontalFovDegrees / 2.0 + angleTolerance) &&
                 VisibilityCalculator::inVerticalField(model, tilt, direction))
        {
            return true;
        }
    }
    return false;
}

// Отбирает крепления от каждой цели и трассирует только достижимые пары.
CandidateStatus collectHits(const std::vector<CoverageSample>& samples,
                            const std::vector<CameraModel>& models, const std::vector<double>& tilts,
                            const ObstacleIndex& obstacles, double azimuthStep, double range,
                            Work& work, std::vector<Mount>& mounts)
{
    constexpr std::size_t maxHits = 2000000;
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

// Индексирует маски без хранения второй копии их содержимого.
using CoverageIndex = std::unordered_multimap<std::size_t, std::size_t>;

// Возвращает хеш маски. При совпадении хеша сравниваются полные маски.
std::size_t coverageHash(const std::vector<std::uint64_t>& coverage)
{
    std::size_t result = 0;
    for (const auto word : coverage)
        result ^= std::hash<std::uint64_t>{}(word) + 0x9e3779b9U + (result << 6) + (result >> 2);
    return result;
}

// Заполняет маски вариантов одной модели на одной позиции.
CandidateStatus emitCandidates(const Mount& mount, const CameraModel& model,
                               const CandidateOptions& options,
                               const std::vector<VisibilityCalculator::CameraField>& fields, int headings,
                               Work& work, CandidateResult& result, CoverageIndex& emitted)
{
    const double step = 360.0 / headings;
    const std::size_t words = (result.samples.size() - 1) / 64 + 1;
    const std::size_t limit = std::min(options.maxCandidates, maxMaskWords / words);
    std::map<std::size_t, std::vector<std::uint64_t>> masks;

    for (const auto& hit : mount.hits)
    {
        if (hit.direction.distanceMeters > model.rangeMeters)
            continue;

        for (std::size_t i = 0; i < fields.size(); ++i)
        {
            if (!work.step())
                return work.status;

            const auto& field = fields[i];
            const auto base = hit.direction.azimuthDegrees;

            // Записывает видимость для ориентаций внутри одной угловой полосы.
            const auto record = [&](double low, double high) {
                const auto first = static_cast<int>(std::ceil((base + low - angleTolerance) / step));
                const auto last = static_cast<int>(std::floor((base + high + angleTolerance) / step));
                for (int angle = first; angle <= last && angle < first + headings; ++angle)
                {
                    if (!work.step())
                        return false;
                    const int azimuth = (angle % headings + headings) % headings;
                    if (!VisibilityCalculator::inCameraField(field, azimuth * step, hit.direction))
                        continue;
                    const auto key = i * headings + azimuth;
                    auto [mask, created] = masks.try_emplace(key, words, std::uint64_t{0});
                    if (created && masks.size() > maxMaskWords / words)
                    {
                        work.status = CandidateStatus::LimitReached;
                        return false;
                    }
                    mask->second[hit.sampleIndex / 64] |= std::uint64_t{1} << (hit.sampleIndex % 64);
                }
                return true;
            };

            for (const auto band : VisibilityCalculator::allowedAzimuths(field, hit.direction))
            {
                if (band.minDegrees > band.maxDegrees)
                    continue;
                if (band.minDegrees == 0.0)
                {
                    if (!record(-band.maxDegrees, band.maxDegrees))
                        return work.status;
                }
                else if (!record(-band.maxDegrees, -band.minDegrees) ||
                         !record(band.minDegrees, band.maxDegrees))
                {
                    return work.status;
                }
            }
        }
    }

    // Среди вариантов с одинаковым покрытием сохраняем самый дешёвый.
    for (auto& [key, mask] : masks)
    {
        if (!work.step())
            return work.status;

        const auto hash = coverageHash(mask);
        const auto matches = emitted.equal_range(hash);
        const auto same = std::find_if(matches.first, matches.second, [&](const auto& entry) {
            return result.candidates[entry.second].coverage == mask;
        });

        CameraPose pose = mount.pose;
        pose.azimuthDegrees = (key % headings) * step;
        pose.tiltDegrees = options.tiltsDegrees[key / headings];
        if (same != matches.second)
        {
            auto& candidate = result.candidates[same->second];
            if (model.priceKopecks < candidate.placement.model.priceKopecks)
                candidate.placement = {model, pose};
            continue;
        }

        if (result.candidates.size() == limit)
            return CandidateStatus::LimitReached;

        emitted.emplace(hash, result.candidates.size());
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
    const ObstacleIndex obstacles(project.buildings(), project.fences());
    auto status = collectSamples(project, obstacles, options, work, result.samples);
    if (status != CandidateStatus::Completed)
        return {status, {}, {}};
    if (result.samples.empty())
        return {CandidateStatus::Completed, {}, {}};

    const auto longestRange = std::max_element(models.begin(), models.end(),
                                               [](const CameraModel& a, const CameraModel& b) {
                                                   return a.rangeMeters < b.rangeMeters;
                                               })->rangeMeters;
    std::vector<PlanPoint> targetPositions;
    targetPositions.reserve(result.samples.size());
    for (const auto& sample : result.samples)
        targetPositions.push_back(sample.position);
    std::sort(targetPositions.begin(), targetPositions.end(),
              [](PlanPoint a, PlanPoint b) { return a.xMeters < b.xMeters; });

    std::vector<Mount> mounts;
    const TargetRange reach{targetPositions, longestRange + 1e-6};
    status = collectMounts(project, obstacles, options, reach, work, mounts);
    if (status != CandidateStatus::Completed)
        return {status, {}, {}};

    const auto headings = static_cast<int>(std::ceil(360.0 / options.azimuthStepDegrees));
    auto tilts = options.tiltsDegrees;
    std::sort(tilts.begin(), tilts.end());
    status = collectHits(result.samples, models, tilts, obstacles, 360.0 / headings, longestRange, work, mounts);
    if (status != CandidateStatus::Completed)
        return {status, {}, {}};

    std::vector<std::vector<VisibilityCalculator::CameraField>> fields(models.size());
    for (std::size_t i = 0; i < models.size(); ++i)
        for (const auto tilt : options.tiltsDegrees)
            fields[i].push_back(VisibilityCalculator::prepareField(models[i], tilt));

    CoverageIndex emitted;
    for (const auto& mount : mounts)
    {
        if (!work.step())
            return {work.status, {}, {}};
        if (mount.hits.empty())
            continue;
        for (std::size_t i = 0; i < models.size(); ++i)
        {
            status = emitCandidates(mount, models[i], options, fields[i], headings, work, result, emitted);
            if (status != CandidateStatus::Completed)
                return {status, {}, {}};
        }
    }

    result.status = CandidateStatus::Completed;
    return result;
}