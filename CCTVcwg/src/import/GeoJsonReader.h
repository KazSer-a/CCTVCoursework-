#pragma once

#include "../model/Project.h"

#include <QString>

#include <cstddef>
#include <optional>
#include <vector>

// Содержит объекты плана, подложку и границы импортированной области.
struct ImportedMap
{
    Project project;
    std::vector<std::vector<PlanPoint>> roads;
    std::vector<BuildingFootprint> water;
    std::vector<std::vector<PlanPoint>> waterways;
    PlanSegment bounds;
    std::size_t skippedObjects = 0;
    std::size_t unknownBuildingHeights = 0;
};

// Читает локальный GeoJSON и формирует план в метрических координатах.
class GeoJsonReader
{
public:
    // Возвращает проверенный план или сообщает причину отказа.
    static std::optional<ImportedMap> read(const QString& path, QString& error);
};
