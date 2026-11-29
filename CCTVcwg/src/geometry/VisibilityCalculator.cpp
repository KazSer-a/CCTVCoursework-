#include "VisibilityCalculator.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>

namespace
{
using VisibilityCalculator::Span;
using RingPoints = std::vector<PlanPoint>;

constexpr double radiansToDegrees = 57.29577951308232;
constexpr double eps = 1e-8;

// Вычисляет разность координат.
PlanPoint difference(PlanPoint a, PlanPoint b)
{
    return {a.xMeters - b.xMeters, a.yMeters - b.yMeters};
}

// Вычисляет скалярное произведение.
double dot(PlanPoint a, PlanPoint b)
{
    return a.xMeters * b.xMeters + a.yMeters * b.yMeters;
}

// Вычисляет ориентированную площадь параллелограмма.
double cross(PlanPoint a, PlanPoint b)
{
    return a.xMeters * b.yMeters - a.yMeters * b.xMeters;
}

// Возвращает ближайшую к точке позицию на отрезке.
PlanPoint closest(PlanPoint point, PlanPoint a, PlanPoint b)
{
    const PlanPoint edge = difference(b, a);
    const double lengthSquared = dot(edge, edge);

    if (lengthSquared == 0.0)
        return a;

    const double t = std::clamp(
        dot(difference(point, a), edge) / lengthSquared, 0.0, 1.0);

    return {a.xMeters + t * edge.xMeters, a.yMeters + t * edge.yMeters};
}

// Обходит внешний контур части здания и контуры дворов.
template<class Function>
void eachRing(const BuildingFootprint& part, Function visit)
{
    visit(part.outerRing);

    for (const auto& hole : part.innerRings)
        visit(hole);
}

// Проверяет принадлежность точки внутренней части основания здания.
bool strictlyInside(PlanPoint point, const BuildingFootprint& part)
{
    bool inside = false;
    bool boundary = false;

    eachRing(part, [&](const RingPoints& ring) {
        for (std::size_t i = 0; i < ring.size(); ++i)

        {
            const PlanPoint a = ring[i];
            const PlanPoint b = ring[(i + 1) % ring.size()];
            const PlanPoint offset = difference(point, closest(point, a, b));

            if (dot(offset, offset) <= eps * eps)
                boundary = true;

            if ((a.yMeters > point.yMeters) == (b.yMeters > point.yMeters))
                continue;

            const double x = a.xMeters + (point.yMeters - a.yMeters) *
                                             (b.xMeters - a.xMeters) / (b.yMeters - a.yMeters);

            if (point.xMeters < x)
                inside = !inside;
        }
    });

    return inside && !boundary;
}

// Проверяет внутренность всех частей зданий.
bool insideBuilding(PlanPoint point, const std::vector<Building>& buildings)
{
    for (const auto& building : buildings)
    {
        for (const auto& part : building.footprints)
        {
            if (strictlyInside(point, part))
                return true;
        }
    }

    return false;
}

// Проецирует перекрытый препятствием интервал на плоскость целей.
std::optional<Span> shadowSpan(double entry, double exit, double roof,
                               double cameraZ, double targetZ, double limit)
{
    if (exit <= eps || entry > limit || std::min(cameraZ, targetZ) > roof)
        return std::nullopt;

    double first = 0.0;
    double last = 1.0;
    if (cameraZ > roof)
        first = (cameraZ - roof) / (cameraZ - targetZ);
    else if (targetZ > roof)
        last = (roof - cameraZ) / (targetZ - cameraZ);

    if (last <= 0.0)
        return std::nullopt;

    const double begin = std::max(0.0, entry) / last;
    const double end = first > 0.0 ? std::min(limit, exit / first) : limit;
    if (begin <= end)
        return Span{begin, end};
    return std::nullopt;
}

// Возвращает пересечения прямой с внешним контуром и контурами дворов.
std::vector<double> buildingHits(const BuildingFootprint& part, PlanPoint origin, PlanPoint direction)
{
    std::vector<double> hits;
    eachRing(part, [&](const RingPoints& ring) {
        for (std::size_t i = 0; i < ring.size(); ++i)

        {
            const PlanPoint a = difference(ring[i], origin);
            const PlanPoint b = difference(ring[(i + 1) % ring.size()], origin);
            const double y1 = cross(direction, a);
            const double y2 = cross(direction, b);
            if ((y1 > 0.0) == (y2 > 0.0))
                continue;

            const double t = y1 / (y1 - y2);
            hits.push_back(dot(a, direction) + t * dot(difference(b, a), direction));
        }
    });
    std::sort(hits.begin(), hits.end());
    return hits;
}

// Возвращает точку пересечения с ограждением или коллинеарный интервал.
std::optional<Span> fenceHit(const Fence& fence, PlanPoint origin, PlanPoint direction)
{
    const auto a = difference(fence.segment.start, origin);
    const auto b = difference(fence.segment.end, origin);
    const double y1 = cross(direction, a);
    const double y2 = cross(direction, b);
    if (std::abs(y1) < eps && std::abs(y2) < eps)
    {
        const double x1 = dot(a, direction);
        const double x2 = dot(b, direction);
        return Span{std::min(x1, x2), std::max(x1, x2)};
    }

    if ((y1 < 0.0 && y2 < 0.0) || (y1 > 0.0 && y2 > 0.0))
        return std::nullopt;

    const double t = std::clamp(y1 / (y1 - y2), 0.0, 1.0);
    const double x = dot(a, direction) + t * dot(difference(b, a), direction);
    return Span{x, x};
}

constexpr double cellSize = 32.0;

// Координаты ячейки пространственной сетки.
struct Cell
{
    int x;
    int y;
};

// Представляет точку в сетке в пределах поддерживаемого диапазона.
std::optional<Cell> cellAt(PlanPoint point)
{
    constexpr double bound = cellSize * 1000000.0;
    if (!(std::abs(point.xMeters) < bound && std::abs(point.yMeters) < bound))
        return std::nullopt;

    return Cell{static_cast<int>(std::floor(point.xMeters / cellSize)),
                static_cast<int>(std::floor(point.yMeters / cellSize))};
}

// Кодирует пару знаковых координат в ключ ячейки.
std::uint64_t cellKey(int x, int y)
{
    return (std::uint64_t{static_cast<std::uint32_t>(x)} << 32) |
           static_cast<std::uint32_t>(y);
}
}

namespace VisibilityCalculator

{
// Возвращает направление от первой точки ко второй в градусах.
std::optional<double> bearing(const PlanPoint& from, const PlanPoint& to)
{
    const PlanPoint delta = difference(to, from);

    if (!std::isfinite(delta.xMeters) || !std::isfinite(delta.yMeters) ||
        (delta.xMeters == 0.0 && delta.yMeters == 0.0))
    {
        return std::nullopt;
    }

    const double angle = std::atan2(delta.xMeters, delta.yMeters) * radiansToDegrees;
    return angle < 0.0 ? angle + 360.0 : angle;
}

// Проверяет попадание точки в горизонтальный сектор камеры.
bool inSector(const CameraPlacement& camera, const PlanPoint& target)
{
    const double range = camera.model.rangeMeters;
    const double width = camera.model.horizontalFovDegrees;
    const double azimuth = camera.pose.azimuthDegrees;

    if (!std::isfinite(range) || range <= 0.0 ||
        !std::isfinite(width) || width <= 0.0 || width > 360.0 ||
        !std::isfinite(azimuth))
    {
        return false;
    }

    const PlanPoint delta = difference(target, camera.pose.position);
    const double distance = std::hypot(delta.xMeters, delta.yMeters);

    if (!std::isfinite(distance) || distance > range)
        return false;

    const auto angle = bearing(camera.pose.position, target);

    if (!angle)
        return false;

    const double differenceDegrees =
        std::remainder(*angle - std::remainder(azimuth, 360.0), 360.0);

    return std::abs(differenceDegrees) <= width / 2.0 + 1e-10;
}

// Отклоняет внутреннюю точку и привязывает наружную к ближайшему фасаду.
std::optional<PlanPoint> mountPoint(
    PlanPoint point, const std::vector<Building>& buildings, double snapMeters)
{
    if (!std::isfinite(point.xMeters) || !std::isfinite(point.yMeters) ||
        !std::isfinite(snapMeters) || snapMeters < 0.0 ||
        insideBuilding(point, buildings))
    {
        return std::nullopt;
    }

    if (snapMeters == 0.0)
        return point;

    PlanPoint result = point;
    double best = snapMeters * snapMeters;

    for (const auto& building : buildings)
    {
        for (const auto& part : building.footprints)

        {
            eachRing(part, [&](const RingPoints& ring) {
                for (std::size_t i = 0; i < ring.size(); ++i)
                {
                    const auto a = ring[i];
                    const auto b = ring[(i + 1) % ring.size()];
                    const auto candidate = closest(point, a, b);
                    const auto delta = difference(candidate, point);
                    const double distanceSquared = dot(delta, delta);

                    if (distanceSquared <= best && !insideBuilding(candidate, buildings))
                    {
                        best = distanceSquared;
                        result = candidate;
                    }
                }
            });
        }
    }

    return result;
}

// Вычитает тени препятствий из интервала вертикального поля зрения.
std::vector<Span> visibleRay(
    const CameraPlacement& camera, double angle, double targetZ,
    const std::vector<Building>& buildings, const std::vector<Fence>& fences)
{
    const CameraPose& pose = camera.pose;
    const CameraModel& model = camera.model;
    const double dz = pose.heightMeters - targetZ;

    if (!std::isfinite(angle) || !std::isfinite(targetZ) || targetZ < 0.0 ||
        !std::isfinite(dz) || !std::isfinite(model.rangeMeters) ||
        model.rangeMeters <= std::abs(dz) || !std::isfinite(pose.tiltDegrees) ||
        !std::isfinite(model.verticalFovDegrees) ||
        model.verticalFovDegrees <= 0.0 || model.verticalFovDegrees > 180.0)
    {
        return {};
    }

    const double low = std::max(-90.0, pose.tiltDegrees - model.verticalFovDegrees / 2.0);
    const double high = std::min(90.0, pose.tiltDegrees + model.verticalFovDegrees / 2.0);

    double start = 0.0;
    double end = std::sqrt((model.rangeMeters - std::abs(dz)) *
                           (model.rangeMeters + std::abs(dz)));

    const double lower = dz < 0.0 ? -high : low;
    const double upper = dz < 0.0 ? -low : high;

    if (dz == 0.0 && (low > 0.0 || high < 0.0))
        return {};

    if (dz != 0.0)
    {
        if (upper <= 0.0 || lower >= 90.0)
            return {};

        if (upper < 90.0)
            start = std::abs(dz) / std::tan(upper / radiansToDegrees);

        if (lower > 0.0)
            end = std::min(end, std::abs(dz) / std::tan(lower / radiansToDegrees));
    }

    if (start > end)

    return {};

    const PlanPoint direction{
        std::sin(angle / radiansToDegrees),
        std::cos(angle / radiansToDegrees)
    };

    std::vector<Span> shadows;

    // Сохраняет исходный способ построения видимого сектора редактора.
    const auto add = [&](double first, double last, double height) {
        if (const auto shadow = shadowSpan(first, last, height, pose.heightMeters, targetZ, end))
            shadows.push_back(*shadow);
    };

    for (const auto& building : buildings)
    {
        const double roof = building.heightMeters.value_or(std::numeric_limits<double>::infinity());
        for (const auto& part : building.footprints)
        {
            const auto hits = buildingHits(part, pose.position, direction);
            for (std::size_t i = 1; i < hits.size(); i += 2)
                if (hits[i] - hits[i - 1] > eps)
                    add(hits[i - 1], hits[i], roof);
        }
    }

    for (const auto& fence : fences)
        if (const auto hit = fenceHit(fence, pose.position, direction))
            add(hit->nearMeters, hit->farMeters, fence.heightMeters);

    std::sort(shadows.begin(), shadows.end(), [](Span a, Span b) {
        return a.nearMeters < b.nearMeters;
    });

    std::vector<Span> result;

    for (const auto& shadow : shadows)
    {
        if (shadow.nearMeters > start + eps)
            result.push_back({start, std::min(end, shadow.nearMeters - eps)});

        start = std::max(start, shadow.farMeters + eps);

        if (start > end)
            break;
    }

    if (start <= end)
        result.push_back({start, end});

    return result;
}

// Проверяет цель по её собственным координатам и высоте.
bool visible(const CameraPlacement& camera, const ObservationPoint& target,
             const std::vector<Building>& buildings, const std::vector<Fence>& fences)
{
    const ObstacleIndex obstacles(buildings, fences);
    return visible(camera, target, obstacles);
}

// Вычисляет направление, общее для всех моделей в точке крепления.
std::optional<TargetDirection> directionTo(const CameraPose& pose, const ObservationPoint& target)
{
    const auto azimuth = bearing(pose.position, target.position);
    const auto delta = difference(target.position, pose.position);

    const double horizontal = std::hypot(delta.xMeters, delta.yMeters);
    const double height = pose.heightMeters - target.heightMeters;
    const double distance = std::hypot(horizontal, height);
    if (!azimuth || !std::isfinite(distance) || !(target.heightMeters >= 0.0))
        return std::nullopt;

    return TargetDirection{*azimuth, std::atan2(height, horizontal) * radiansToDegrees, distance};
}

// Проверяет пространственную дальность и вертикальное поле зрения.
bool inVerticalField(const CameraModel& model, double tilt, const TargetDirection& direction)
{
    return std::isfinite(model.rangeMeters) && direction.distanceMeters <= model.rangeMeters &&
           std::isfinite(model.verticalFovDegrees) && model.verticalFovDegrees > 0.0 &&
           model.verticalFovDegrees <= 180.0 &&
           std::abs(direction.tiltDegrees - tilt) <= model.verticalFovDegrees / 2.0 + 1e-10;
}

// Индексирует внешний контур каждой части здания и отрезки ограждений.
ObstacleIndex::ObstacleIndex(const std::vector<Building>& buildings, const std::vector<Fence>& fences)
{
    for (const auto& building : buildings)
    {
        for (const auto& part : building.footprints)
        {
            if (part.outerRing.empty())
                continue;

            auto low = part.outerRing.front();
            auto high = low;
            for (const auto vertex : part.outerRing)
            {
                low.xMeters = std::min(low.xMeters, vertex.xMeters);
                low.yMeters = std::min(low.yMeters, vertex.yMeters);
                high.xMeters = std::max(high.xMeters, vertex.xMeters);
                high.yMeters = std::max(high.yMeters, vertex.yMeters);
            }
            insert({&part, nullptr, building.heightMeters.value_or(
                                        std::numeric_limits<double>::infinity())}, low, high);
        }
    }
    for (const auto& fence : fences)
    {
        const auto a = fence.segment.start;
        const auto b = fence.segment.end;
        insert({nullptr, &fence, fence.heightMeters},
               {std::min(a.xMeters, b.xMeters), std::min(a.yMeters, b.yMeters)},
               {std::max(a.xMeters, b.xMeters), std::max(a.yMeters, b.yMeters)});
    }
}

// Ограничивает число копий длинного препятствия в списках ячеек.
void ObstacleIndex::insert(Obstacle obstacle, PlanPoint low, PlanPoint high)
{
    constexpr double padding = eps * 4;
    const auto first = cellAt({low.xMeters - padding, low.yMeters - padding});
    const auto last = cellAt({high.xMeters + padding, high.yMeters + padding});
    const std::size_t index = obstacles_.size();
    obstacles_.push_back(obstacle);
    if (!first || !last ||
        std::int64_t{last->x - first->x + 1} * (last->y - first->y + 1) > 256)
    {
        largeObstacles_.push_back(index);
        return;
    }

    for (int x = first->x; x <= last->x; ++x)

        for (int y = first->y; y <= last->y; ++y)
            cells_[cellKey(x, y)].push_back(index);
}

// Обходит пересечённые отрезком ячейки в порядке пересечения их границ.
std::vector<std::size_t> ObstacleIndex::along(PlanPoint start, PlanPoint end) const
{
    auto cell = cellAt(start);
    const auto last = cellAt(end);
    if (!cell || !last || std::abs(cell->x - last->x) + std::abs(cell->y - last->y) > 4096)
    {
        std::vector<std::size_t> all(obstacles_.size());
        std::iota(all.begin(), all.end(), std::size_t{0});
        return all;
    }

    std::vector<std::size_t> result = largeObstacles_;
    const auto delta = difference(end, start);
    const int stepX = delta.xMeters > 0 ? 1 : -1;
    const int stepY = delta.yMeters > 0 ? 1 : -1;
    const double infinity = std::numeric_limits<double>::infinity();
    while (true)
    {
        if (const auto found = cells_.find(cellKey(cell->x, cell->y)); found != cells_.end())
            result.insert(result.end(), found->second.begin(), found->second.end());
        if (cell->x == last->x && cell->y == last->y)
            break;

        const double nextX = cell->x == last->x ? infinity
                                                : ((cell->x + (stepX > 0)) * cellSize - start.xMeters) / delta.xMeters;
        const double nextY = cell->y == last->y ? infinity
                                                : ((cell->y + (stepY > 0)) * cellSize - start.yMeters) / delta.yMeters;
        if (nextX <= nextY)
            cell->x += stepX;
        else
            cell->y += stepY;
    }

    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

// Использует индекс для проверки внутренних областей зданий.
bool ObstacleIndex::containsBuildingInterior(PlanPoint point) const
{
    const auto contains = [&](const Obstacle& obstacle) {
        return obstacle.footprint && strictlyInside(point, *obstacle.footprint);
    };
    const auto cell = cellAt(point);
    if (!cell)
        return std::any_of(obstacles_.begin(), obstacles_.end(), contains);

    const auto containsIndex = [&](std::size_t index) { return contains(obstacles_[index]); };
    const auto bucket = cells_.find(cellKey(cell->x, cell->y));
    return (bucket != cells_.end() && std::any_of(bucket->second.begin(), bucket->second.end(), containsIndex)) ||
           std::any_of(largeObstacles_.begin(), largeObstacles_.end(), containsIndex);
}

// Проверяет перекрытие луча в точке цели с учётом высот.
bool ObstacleIndex::unobstructed(const CameraPose& pose, const ObservationPoint& target) const
{
    const auto delta = difference(target.position, pose.position);
    const double length = std::hypot(delta.xMeters, delta.yMeters);
    if (!(length > 0.0) || !std::isfinite(length) ||
        !std::isfinite(pose.heightMeters) || !std::isfinite(target.heightMeters))
        return false;


    const PlanPoint direction{delta.xMeters / length, delta.yMeters / length};
    for (auto index : along(target.position, pose.position))
    {
        const auto& obstacle = obstacles_[index];
        if (std::min(pose.heightMeters, target.heightMeters) > obstacle.height)
            continue;

        const auto blocks = [&](double first, double last) {
            const auto shadow = shadowSpan(first, last, obstacle.height,
                                           pose.heightMeters, target.heightMeters, length);
            return shadow && shadow->nearMeters <= length && length <= shadow->farMeters;
        };
        if (obstacle.fence)
        {
            const auto hit = fenceHit(*obstacle.fence, pose.position, direction);
            if (hit && blocks(hit->nearMeters, hit->farMeters))
                return false;
            continue;
        }

        const auto hits = buildingHits(*obstacle.footprint, pose.position, direction);
        for (std::size_t i = 1; i < hits.size(); i += 2)
            if (hits[i] - hits[i - 1] > eps && blocks(hits[i - 1], hits[i]))
                return false;
    }
    return true;
}

// Проверяет углы, пространственную дальность и препятствия по индексу плана.
bool visible(const CameraPlacement& camera, const ObservationPoint& target,
             const ObstacleIndex& obstacles)
{
    const auto direction = directionTo(camera.pose, target);
    return direction && inSector(camera, target.position) &&
           inVerticalField(camera.model, camera.pose.tiltDegrees, *direction) &&
           obstacles.unobstructed(camera.pose, target);
}

}
