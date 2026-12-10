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
constexpr double fieldEpsilon = 2e-12;
constexpr double circleDegrees = 360.0;
constexpr double pi = 180.0 / radiansToDegrees;

// Пересекает интервал с полупрямой, заданной линейным неравенством.
bool clipLinear(double coefficient, double constant, double& low, double& high)
{
    if (std::abs(coefficient) <= fieldEpsilon)
        return constant >= -fieldEpsilon;
    if (coefficient > 0.0)
        low = std::max(low, -constant / coefficient);
    else
        high = std::min(high, -constant / coefficient);
    return low <= high;
}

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

// Возвращает интервалы внутри здания и вдоль его стен.
std::vector<Span> buildingSpans(const BuildingFootprint& part, PlanPoint origin, PlanPoint direction)
{
    std::vector<double> hits;
    std::vector<Span> spans;
    eachRing(part, [&](const RingPoints& ring) {
        for (std::size_t i = 0; i < ring.size(); ++i)

        {
            const PlanPoint a = difference(ring[i], origin);
            const PlanPoint b = difference(ring[(i + 1) % ring.size()], origin);
            const double y1 = cross(direction, a);
            const double y2 = cross(direction, b);
            if (std::abs(y1) <= eps && std::abs(y2) <= eps)
            {
                const auto limits = std::minmax({dot(a, direction), dot(b, direction)});
                if (limits.second - limits.first > eps)
                    spans.push_back({limits.first, limits.second});
            }
            if ((y1 > 0.0) == (y2 > 0.0))
                continue;

            const double t = y1 / (y1 - y2);
            hits.push_back(dot(a, direction) + t * dot(difference(b, a), direction));
        }
    });
    std::sort(hits.begin(), hits.end());
    for (std::size_t i = 1; i < hits.size(); i += 2)
        if (hits[i] - hits[i - 1] > eps)
            spans.push_back({hits[i - 1], hits[i]});
    return spans;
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

    const auto field = prepareField(model, pose.tiltDegrees);
    if (!std::isfinite(pose.azimuthDegrees) || !std::isfinite(model.horizontalFovDegrees) ||
        model.horizontalFovDegrees <= 0.0 || model.horizontalFovDegrees > 360.0)
        return {};

    const double reducedAngle = std::remainder(angle, circleDegrees);
    const double reducedAzimuth = std::remainder(pose.azimuthDegrees, circleDegrees);
    const double offset = std::remainder(reducedAngle - reducedAzimuth, circleDegrees);
    const double range = model.rangeMeters;
    const double vertical = std::abs(dz);
    double start = 0.0;
    double end = range * std::sqrt(std::min(1.0, ((range - vertical) / range) * (1.0 + vertical / range)));

    if (field.rectilinear)
    {
        const double delta = offset / radiansToDegrees;
        const double ahead = std::cos(delta);
        const double right = std::sin(delta);
        for (const auto& plane : field.planes)
            if (!clipLinear(plane.ahead * ahead + plane.right * right, plane.down * dz, start, end))
                return {};
    }
    else
    {
        // Для широкоугольных моделей сохраняет независимые угловые ограничения.
        if (std::abs(offset) > field.horizontalHalfDegrees + 1e-10)
            return {};

        const double low = std::max(-90.0, pose.tiltDegrees - field.verticalHalfDegrees);
        const double high = std::min(90.0, pose.tiltDegrees + field.verticalHalfDegrees);
        if (dz == 0.0 && (low > 0.0 || high < 0.0))
            return {};

        if (dz != 0.0)
        {
            const double lower = dz < 0.0 ? -high : low;
            const double upper = dz < 0.0 ? -low : high;
            if (upper <= 0.0 || lower >= 90.0)
                return {};
            if (upper < 90.0)
                start = std::abs(dz) / std::tan(upper / radiansToDegrees);
            if (lower > 0.0)
                end = std::min(end, std::abs(dz) / std::tan(lower / radiansToDegrees));
        }
    }

    if (start > end)
        return {};

    const PlanPoint direction{
        std::sin(reducedAngle / radiansToDegrees),
        std::cos(reducedAngle / radiansToDegrees)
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
            for (const auto span : buildingSpans(part, pose.position, direction))
                add(span.nearMeters, span.farMeters, roof);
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
    if (!std::isfinite(distance) || !(target.heightMeters >= 0.0) ||
        distance == 0.0 || (!azimuth && horizontal != 0.0))
        return std::nullopt;

    return TargetDirection{azimuth.value_or(0.0),
                           std::atan2(height, horizontal) * radiansToDegrees,
                           distance, !azimuth, horizontal / distance, height / distance};
}

// Проверяет пространственную дальность и вертикальное поле зрения.
bool inVerticalField(const CameraModel& model, double tilt, const TargetDirection& direction)
{
    return std::isfinite(model.rangeMeters) && direction.distanceMeters <= model.rangeMeters &&
           std::isfinite(model.verticalFovDegrees) && model.verticalFovDegrees > 0.0 &&
           model.verticalFovDegrees <= 180.0 &&
           std::abs(direction.tiltDegrees - tilt) <= model.verticalFovDegrees / 2.0 + 1e-10;
}

// Преобразует плоскости объектива в горизонтальную систему координат камеры.
CameraField prepareField(const CameraModel& model, double tilt)
{
    const double h = model.horizontalFovDegrees / 2.0;
    const double v = model.verticalFovDegrees / 2.0;
    CameraField field{{}, model.rangeMeters, h, v, tilt, h < 90.0 && v < 90.0};
    if (!field.rectilinear)
        return field;

    const double sinTilt = std::sin(tilt / radiansToDegrees);
    const double cosTilt = std::cos(tilt / radiansToDegrees);
    const double sinH = std::sin(h / radiansToDegrees);
    const double cosH = std::cos(h / radiansToDegrees);
    const double sinV = std::sin(v / radiansToDegrees);
    const double cosV = std::cos(v / radiansToDegrees);

    field.planes = {{
        {cosTilt, 0.0, sinTilt},
        {sinV * cosTilt + cosV * sinTilt, 0.0, sinV * sinTilt - cosV * cosTilt},
        {sinV * cosTilt - cosV * sinTilt, 0.0, sinV * sinTilt + cosV * cosTilt},
        {sinH * cosTilt, cosH, sinH * sinTilt},
        {sinH * cosTilt, -cosH, sinH * sinTilt}
    }};
    return field;
}

// Проверяет дальность и попадание в поле зрения через скалярные произведения.
bool inCameraField(const CameraField& field, double azimuth, const TargetDirection& direction)
{
    if (!(direction.distanceMeters <= field.rangeMeters) || !std::isfinite(azimuth) ||
        !(field.horizontalHalfDegrees > 0.0 && field.horizontalHalfDegrees <= 180.0) ||
        !(field.verticalHalfDegrees > 0.0 && field.verticalHalfDegrees <= 90.0))
        return false;

    const double delta = std::remainder(direction.azimuthDegrees -
                                        std::remainder(azimuth, circleDegrees), circleDegrees);
    if (!field.rectilinear)
        return (direction.vertical || std::abs(delta) <= field.horizontalHalfDegrees + 1e-10) &&
               std::abs(direction.tiltDegrees - field.tiltDegrees) <= field.verticalHalfDegrees + 1e-10;

    const double ahead = direction.horizontal * std::cos(delta / radiansToDegrees);
    const double right = direction.horizontal * std::sin(delta / radiansToDegrees);
    return std::all_of(field.planes.begin(), field.planes.end(), [&](const FieldPlane& plane) {
        return plane.ahead * ahead + plane.right * right + plane.down * direction.down >= -fieldEpsilon;
    });
}

// Ограничивает отклонение азимута вертикальными и боковыми плоскостями поля зрения.
std::array<AzimuthBand, 2> allowedAzimuths(const CameraField& field, const TargetDirection& direction)
{
    std::array<AzimuthBand, 2> result{};
    if (direction.distanceMeters > field.rangeMeters)
        return result;
    if (direction.vertical || !field.rectilinear)
    {
        if (inCameraField(field, direction.azimuthDegrees, direction))
            result[0] = {0.0, direction.vertical ? 180.0 : field.horizontalHalfDegrees};
        return result;
    }

    double lowCos = -1.0;
    double highCos = 1.0;
    for (std::size_t i = 0; i < 3; ++i)
    {
        const auto& plane = field.planes[i];
        if (!clipLinear(plane.ahead * direction.horizontal,
                        plane.down * direction.down + fieldEpsilon, lowCos, highCos))
            return result;
    }

    const double low = std::acos(std::clamp(highCos, -1.0, 1.0));
    const double high = std::acos(std::clamp(lowCos, -1.0, 1.0));
    const auto& horizontal = field.planes[3];
    const double a = horizontal.ahead * direction.horizontal;
    const double b = horizontal.right * direction.horizontal;
    const double c = horizontal.down * direction.down + fieldEpsilon;
    const double amplitude = std::hypot(a, b);

    // Для положительного отклонения ограничивающая сторона задаёт A cos(δ) - B sin(δ) + C ≥ 0.
    if (c >= amplitude)
    {
        result[0] = {low * radiansToDegrees, high * radiansToDegrees};
    }
    else if (c >= -amplitude)
    {
        const double phase = std::atan2(b, a);
        const double limit = std::acos(std::clamp(-c / amplitude, -1.0, 1.0));
        result[0] = {low * radiansToDegrees, std::min(high, limit - phase) * radiansToDegrees};
        result[1] = {std::max(low, 2.0 * pi - limit - phase) * radiansToDegrees,
                     high * radiansToDegrees};
    }
    return result;
}

// Оценивает угловые границы проекции всех углов поля зрения.
double sliceAzimuthWidth(const CameraPlacement& camera)
{
    const double h = camera.model.horizontalFovDegrees / 2.0;
    const double v = camera.model.verticalFovDegrees / 2.0;
    if (h >= 90.0 || v >= 90.0)
        return camera.model.horizontalFovDegrees;

    const double tilt = camera.pose.tiltDegrees / radiansToDegrees;
    const double minAhead = std::cos(tilt) - std::abs(std::sin(tilt)) * std::tan(v / radiansToDegrees);
    if (minAhead <= fieldEpsilon)
        return circleDegrees;
    return 2.0 * std::atan2(std::tan(h / radiansToDegrees), minAhead) * radiansToDegrees;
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
    if (!std::isfinite(length) || !std::isfinite(pose.heightMeters) ||
        !std::isfinite(target.heightMeters))
        return false;

    if (length == 0.0)
    {
        const double low = std::min(pose.heightMeters, target.heightMeters);
        for (const auto index : along(target.position, pose.position))
        {
            const auto& obstacle = obstacles_[index];
            if (low > obstacle.height)
                continue;
            if (obstacle.footprint && strictlyInside(pose.position, *obstacle.footprint))
                return false;
            if (obstacle.fence)
            {
                const auto offset = difference(pose.position, closest(pose.position,
                    obstacle.fence->segment.start, obstacle.fence->segment.end));
                if (dot(offset, offset) <= eps * eps)
                    return false;
            }
        }
        return true;
    }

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

        for (const auto span : buildingSpans(*obstacle.footprint, pose.position, direction))
            if (blocks(span.nearMeters, span.farMeters))
                return false;
    }
    return true;
}

// Проверяет углы, пространственную дальность и препятствия по индексу плана.
bool visible(const CameraPlacement& camera, const ObservationPoint& target,
             const ObstacleIndex& obstacles)
{
    const auto direction = directionTo(camera.pose, target);
    return direction &&
           inCameraField(prepareField(camera.model, camera.pose.tiltDegrees), camera.pose.azimuthDegrees, *direction) &&
           obstacles.unobstructed(camera.pose, target);
}

}
