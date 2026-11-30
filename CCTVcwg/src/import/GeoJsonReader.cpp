#include "GeoJsonReader.h"

#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace
{
constexpr auto maxFileBytes = 24 * 1024 * 1024;
constexpr auto maxFeatures = 50000;
constexpr std::size_t maxVertices = 300000;
constexpr std::size_t maxBuildingVertices = 2048;
constexpr std::uint64_t maxBuildingWork = 50000000;
constexpr double degreesToRadians = 0.017453292519943295;
constexpr double halfExtentMeters = 100000.0;

// Хранит координаты позиции GeoJSON в градусах.
struct GeoPoint
{
    double longitude;
    double latitude;
};

using GeoLine = std::vector<GeoPoint>;
using GeoPolygon = std::vector<GeoLine>;

// Хранит проверенную исходную геометрию тематического объекта.
struct Feature
{
    enum class Kind { Building, Road, Water };

    Kind kind;
    std::vector<GeoPolygon> shapes;
    std::optional<double> heightMeters;
    std::size_t vertices = 0;
};

// Преобразует координаты относительно центра области в метры.
struct Projection
{
    MapReference reference;
    double metersPerLongitudeDegree;
    double metersPerLatitudeDegree;

    // Проецирует точку с учётом перехода через антимеридиан.
    PlanPoint toPlan(GeoPoint point) const
    {
        return {std::remainder(point.longitude - reference.originLongitudeDegrees, 360.0)
            * metersPerLongitudeDegree,
                (point.latitude - reference.originLatitudeDegrees) * metersPerLatitudeDegree};
    }
};

// Возвращает тематические свойства плоского или вложенного экспорта.
QJsonValue property(const QJsonObject& properties, const QString& key)
{
    const auto value = properties.value(key);
    return value.isUndefined() ? properties.value(QStringLiteral("tags")).toObject().value(key) : value;
}

// Проверяет наличие положительного признака объекта OSM.
bool tagged(const QJsonObject& properties, const QString& key)
{
    const auto value = property(properties, key);
    return value.isString() && !value.toString().isEmpty() && value.toString() != QStringLiteral("no");
}

// Читает явную высоту здания в метрах.
std::optional<double> buildingHeight(const QJsonObject& properties)
{
    const auto value = property(properties, QStringLiteral("height"));
    if (value.isDouble() && value.toDouble() > 0.0 && std::isfinite(value.toDouble()))
        return value.toDouble();
    auto text = value.toString().trimmed();
    if (text.endsWith(QLatin1Char('m')))
        text.chop(1);
    bool ok = false;
    const double height = text.trimmed().toDouble(&ok);
    if (ok && std::isfinite(height) && height > 0.0)
        return height;
    return std::nullopt;
}

// Читает пару долгота-широта в порядке GeoJSON.
std::optional<GeoPoint> readPoint(const QJsonValue& value)
{
    const auto coordinates = value.toArray();
    if (coordinates.size() < 2 || !coordinates[0].isDouble() || !coordinates[1].isDouble())
        return std::nullopt;
    const GeoPoint point{coordinates[0].toDouble(), coordinates[1].toDouble()};
    if (!std::isfinite(point.longitude) || !std::isfinite(point.latitude) ||
        std::abs(point.longitude) > 180.0 || std::abs(point.latitude) > 90.0)
        return std::nullopt;
    return point;
}

// Читает линию либо замкнутое кольцо без дублирующей вершины.
bool readLine(const QJsonArray& values, bool ring, std::size_t limit, Feature& feature, GeoLine& line)
{
    if (values.size() < (ring ? 4 : 2) ||
        static_cast<std::size_t>(values.size()) > limit - feature.vertices + (ring ? 1 : 0))
        return false;

    for (const auto value : values)
    {
        const auto point = readPoint(value);
        if (!point)
            return false;
        if (line.empty() || line.back().longitude != point->longitude || line.back().latitude != point->latitude)
            line.push_back(*point);
    }

    if (ring)
    {
        if (line.size() < 4 || line.front().longitude != line.back().longitude ||
            line.front().latitude != line.back().latitude)
            return false;
        line.pop_back();
    }
    if (line.size() < (ring ? 3u : 2u))
        return false;
    feature.vertices += line.size();
    return true;
}

// Читает один полигон с внешним контуром и внутренними кольцами.
bool readPolygon(const QJsonArray& values, std::size_t limit, Feature& feature)
{
    if (values.isEmpty())
        return false;
    GeoPolygon polygon;
    for (const auto value : values)
    {
        GeoLine line;
        if (!readLine(value.toArray(), true, limit, feature, line))
            return false;
        polygon.push_back(std::move(line));
    }
    feature.shapes.push_back(std::move(polygon));
    return true;
}

// Разбирает поддерживаемые типы геометрии одного объекта.
bool readShape(const QJsonObject& geometry, std::size_t limit, Feature& feature)
{
    const auto type = geometry.value(QStringLiteral("type")).toString();
    const auto values = geometry.value(QStringLiteral("coordinates")).toArray();
    if (feature.kind == Feature::Kind::Road)
    {
        QJsonArray lines;
        if (type == QStringLiteral("LineString"))
            lines.append(QJsonValue(values));
        else if (type == QStringLiteral("MultiLineString"))
            lines = values;
        for (const auto line : lines)
        {
            GeoLine parsed;
            if (!readLine(line.toArray(), false, limit, feature, parsed))
                return false;
            feature.shapes.emplace_back();
            feature.shapes.back().push_back(std::move(parsed));
        }
        return !feature.shapes.empty();
    }

    if (type == QStringLiteral("Polygon"))
        return readPolygon(values, limit, feature);
    if (type != QStringLiteral("MultiPolygon") || values.isEmpty())
        return false;
    for (const auto polygon : values)
        if (!readPolygon(polygon.toArray(), limit, feature))
            return false;
    return true;
}

// Выбирает тип объекта по тегам OpenStreetMap.
std::optional<Feature::Kind> featureKind(const QJsonObject& properties)
{
    if (tagged(properties, QStringLiteral("building")))
        return Feature::Kind::Building;
    if (tagged(properties, QStringLiteral("highway")) &&
        property(properties, QStringLiteral("area")).toString() != QStringLiteral("yes"))
        return Feature::Kind::Road;
    if (property(properties, QStringLiteral("natural")).toString() == QStringLiteral("water") ||
        property(properties, QStringLiteral("waterway")).toString() == QStringLiteral("riverbank"))
        return Feature::Kind::Water;
    return std::nullopt;
}

// Вычисляет масштаб по эллипсоиду WGS 84 в центре области.
Projection localProjection(MapReference reference)
{
    constexpr double semiMajor = 6378137.0;
    constexpr double eccentricitySquared = 0.0066943799901413165;
    const double latitude = reference.originLatitudeDegrees * degreesToRadians;
    const double sine = std::sin(latitude);
    const double denominator = std::sqrt(1.0 - eccentricitySquared * sine * sine);
    return {reference,
            semiMajor * std::cos(latitude) / denominator * degreesToRadians,
            semiMajor * (1.0 - eccentricitySquared) / (denominator * denominator * denominator)
                * degreesToRadians};
}

// Формирует метрический контур из географической линии.
std::vector<PlanPoint> projectLine(const GeoLine& line, const Projection& projection)
{
    std::vector<PlanPoint> result;
    result.reserve(line.size());
    for (const auto point : line)
        result.push_back(projection.toPlan(point));
    return result;
}

// Сохраняет внешний контур и внутренние кольца полигона.
BuildingFootprint projectPolygon(const GeoPolygon& polygon, const Projection& projection)
{
    BuildingFootprint footprint;
    footprint.outerRing = projectLine(polygon.front(), projection);
    for (std::size_t i = 1; i < polygon.size(); ++i)
        footprint.innerRings.push_back(projectLine(polygon[i], projection));
    return footprint;
}
}

// Читает файл, устанавливает геопривязку и проверяет импортируемые здания.
std::optional<ImportedMap> GeoJsonReader::read(const QString& path, QString& error)
{
    error.clear();
    const auto fail = [&](const char* message) -> std::optional<ImportedMap> {
        error = QCoreApplication::translate("GeoJsonReader", message);
        return std::nullopt;
    };

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        return fail("Не удалось открыть файл GeoJSON.");
    if (file.size() > maxFileBytes)
        return fail("Файл больше 24 МБ. Выберите меньшую область карты.");

    const auto bytes = file.read(maxFileBytes + 1);
    if (file.error() != QFileDevice::NoError)
        return fail("Не удалось прочитать файл GeoJSON.");
    if (bytes.size() > maxFileBytes)
        return fail("Файл больше 24 МБ. Выберите меньшую область карты.");

    QJsonParseError parseError;
    const auto root = QJsonDocument::fromJson(bytes, &parseError).object();
    if (parseError.error != QJsonParseError::NoError ||
        root.value(QStringLiteral("type")).toString() != QStringLiteral("FeatureCollection") ||
        !root.value(QStringLiteral("features")).isArray())
        return fail("Ожидается файл GeoJSON типа FeatureCollection.");
    if (root.contains(QStringLiteral("crs")))
        return fail("Экспортируйте GeoJSON с долготой и широтой в WGS 84.");

    const auto values = root.value(QStringLiteral("features")).toArray();
    if (values.size() > maxFeatures)
        return fail("В файле больше 50 000 объектов. Выберите меньшую область карты.");

    ImportedMap result;
    std::vector<Feature> features;
    std::size_t vertices = 0;
    std::uint64_t buildingWork = 0;
    for (const auto value : values)
    {
        const auto object = value.toObject();
        const auto properties = object.value(QStringLiteral("properties")).toObject();
        const auto kind = featureKind(properties);
        if (!kind || object.value(QStringLiteral("type")).toString() != QStringLiteral("Feature"))
        {
            ++result.skippedObjects;
            continue;
        }
        const bool building = *kind == Feature::Kind::Building;
        Feature feature{*kind, {}, building ? buildingHeight(properties) : std::nullopt};
        if (!readShape(object.value(QStringLiteral("geometry")).toObject(),
                       building ? maxBuildingVertices : maxVertices, feature))
        {
            ++result.skippedObjects;
            continue;
        }

        vertices += feature.vertices;
        if (building)
            buildingWork += std::uint64_t(feature.vertices) * feature.vertices;
        if (vertices > maxVertices || buildingWork > maxBuildingWork)
            return fail("Слишком сложная геометрия. Выберите меньшую область карты.");
        features.push_back(std::move(feature));
    }
    if (features.empty())
        return fail("В файле нет поддерживаемых зданий, дорог или водоёмов с корректной геометрией.");

    const auto first = features.front().shapes.front().front().front();
    GeoPoint low = first;
    GeoPoint high = first;
    for (const auto& feature : features)
        for (const auto& polygon : feature.shapes)
            for (const auto& line : polygon)
                for (const auto point : line)
                {
                    const double lon = first.longitude + std::remainder(point.longitude - first.longitude, 360.0);
                    low.longitude = std::min(low.longitude, lon);
                    high.longitude = std::max(high.longitude, lon);
                    low.latitude = std::min(low.latitude, point.latitude);
                    high.latitude = std::max(high.latitude, point.latitude);
                }

    const auto projection = localProjection({
        (low.latitude + high.latitude) / 2.0,
        std::remainder((low.longitude + high.longitude) / 2.0, 360.0)
    });
    const double halfWidth = (high.longitude - low.longitude) / 2.0 * projection.metersPerLongitudeDegree;
    const double halfHeight = (high.latitude - low.latitude) / 2.0 * projection.metersPerLatitudeDegree;
    if (high.longitude - low.longitude >= 180.0 || projection.metersPerLongitudeDegree < 1e-6 ||
        halfWidth > halfExtentMeters || halfHeight > halfExtentMeters)
        return fail("Область выходит за пределы локального плана. Выберите участок до 200 × 200 км.");

    result.bounds = {{-halfWidth, -halfHeight}, {halfWidth, halfHeight}};
    result.project.setMapReference(projection.reference);
    for (const auto& feature : features)
    {
        switch (feature.kind)
        {
        case Feature::Kind::Building:
        {
            Building building;
            building.heightMeters = feature.heightMeters;
            for (const auto& polygon : feature.shapes)
                building.footprints.push_back(projectPolygon(polygon, projection));
            if (!result.project.addBuilding(std::move(building)))
                ++result.skippedObjects;
            else if (!feature.heightMeters)
                ++result.unknownBuildingHeights;
            break;
        }
        case Feature::Kind::Road:
            for (const auto& line : feature.shapes)
                result.roads.push_back(projectLine(line.front(), projection));
            break;
        case Feature::Kind::Water:
            for (const auto& polygon : feature.shapes)
                result.water.push_back(projectPolygon(polygon, projection));
            break;
        }
    }
    if (result.project.buildings().empty() && result.roads.empty() && result.water.empty())
        return fail("Не удалось добавить ни одного объекта. Проверьте геометрию GeoJSON.");
    return result;
}
