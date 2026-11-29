#pragma once

#include "../model/CameraTypes.h"

#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

namespace VisibilityCalculator
{
// Видимый интервал вдоль луча в горизонтальной плоскости.
struct Span
{
    double nearMeters;
    double farMeters;
};

// Вычисляет азимут от севера по часовой стрелке.
std::optional<double> bearing(const PlanPoint& from, const PlanPoint& to);

// Проверяет горизонтальное поле зрения и дальность на плане.
bool inSector(const CameraPlacement& camera, const PlanPoint& target);

// Проверяет место установки и привязывает наружную точку к фасаду.
std::optional<PlanPoint> mountPoint(
    PlanPoint point, const std::vector<Building>& buildings, double snapMeters);

// Вычисляет видимые интервалы на заданной высоте и направлении.
std::vector<Span> visibleRay(
    const CameraPlacement& camera, double bearingDegrees, double targetHeight,
    const std::vector<Building>& buildings, const std::vector<Fence>& fences);

// Проверяет видимость конкретной точки с учётом её высоты.
bool visible(const CameraPlacement& camera, const ObservationPoint& target,
             const std::vector<Building>& buildings, const std::vector<Fence>& fences);

// Хранит направление и расстояние от крепления до контрольной точки.
struct TargetDirection
{
    double azimuthDegrees;
    double tiltDegrees;
    double distanceMeters;
};

// Вычисляет азимут, наклон и пространственное расстояние до цели.
std::optional<TargetDirection> directionTo(const CameraPose& pose, const ObservationPoint& target);

// Проверяет дальность и вертикальный угол для вычисленного направления.
bool inVerticalField(const CameraModel& model, double tiltDegrees, const TargetDirection& direction);

// Индексирует препятствия неизменяемого плана. План должен существовать весь срок работы индекса.
class ObstacleIndex
{
public:
    // Строит пространственную сетку для частей зданий и ограждений.
    ObstacleIndex(const std::vector<Building>& buildings, const std::vector<Fence>& fences);

    // Проверяет, находится ли точка внутри здания.
    bool containsBuildingInterior(PlanPoint point) const;

    // Проверяет отрезок до цели независимо от модели и ориентации камеры.
    bool unobstructed(const CameraPose& pose, const ObservationPoint& target) const;

private:
    // Ссылается на одну часть здания или одно ограждение.
    struct Obstacle

    {
        const BuildingFootprint* footprint;
        const Fence* fence;
        double height;
    };

    // Добавляет препятствие в ячейки его ограничивающего прямоугольника.
    void insert(Obstacle obstacle, PlanPoint low, PlanPoint high);

    // Возвращает уникальные препятствия вдоль отрезка.
    std::vector<std::size_t> along(PlanPoint start, PlanPoint end) const;

    std::vector<Obstacle> obstacles_;
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> cells_;
    std::vector<std::size_t> largeObstacles_;
};

// Проверяет видимость точки по готовому индексу препятствий.
bool visible(const CameraPlacement& camera, const ObservationPoint& target,
             const ObstacleIndex& obstacles);
}
