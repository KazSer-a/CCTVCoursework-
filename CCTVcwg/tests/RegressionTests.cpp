#include "../src/geometry/VisibilityCalculator.h"
#include "../src/import/GeoJsonReader.h"
#include "../src/optimization/CameraOptimizer.h"
#include "../src/ui/PlanView.h"

#include <QApplication>
#include <QGraphicsPathItem>
#include <QGraphicsScene>
#include <QTemporaryFile>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
// Завершает проверку при нарушении ожидаемого поведения.
void check(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

// Формирует модель камеры для тестовых планов.
CameraModel model()
{
    return {1, "Model", 100, 100.0, 90.0, 60.0};
}

// Формирует прямоугольный контур со стеной вдоль заданного отрезка.
Building wall(double left, double right, double bottom, double top, double height)
{
    return {0, {{{{left, bottom}, {right, bottom}, {right, top}, {left, top}}, {}}}, height};
}

// Проверяет симметрию касания фасада и вертикальное направление камеры.
void visibilityEdges()
{
    const CameraPlacement camera{model(), {{0, 0}, 3, 0, 0}};
    for (const double side : {-4.0, 4.0})
    {
        Project plan;
        check(plan.addBuilding(wall(std::min(0.0, side), std::max(0.0, side), 5, 10, 5)).has_value(),
              "add wall");
        const ObservationPoint target{{0, 20}, 3};
        check(!VisibilityCalculator::visible(camera, target, plan.buildings(), plan.fences()),
              "both mirror walls block a ray along the facade");
    }

    Project plan;
    const auto pole = plan.addPole({0, {0, 0}, 3});
    check(pole.has_value(), "add vertical camera pole");
    const ObservationPoint under{{0, 0}, 1.5};
    const CameraPlacement down{model(), {{0, 0}, 3, 270, 90, *pole}};
    check(VisibilityCalculator::visible(down, under, plan.buildings(), plan.fences()),
          "target directly below a downward camera");
    check(!VisibilityCalculator::visible(camera, under, plan.buildings(), plan.fences()),
          "level camera does not see directly below itself");
    check(plan.addTarget({0, "", under}).has_value(), "add vertical target");
    CandidateOptions options;
    options.tiltsDegrees = {90};
    const auto candidates = CandidateGenerator::generate(plan, {model()}, options);
    const auto result = CameraOptimizer::solve(candidates);
    check(result.placements.size() == 1 && result.placements.front().pose.poleId == *pole &&
          result.uncoveredSamples.empty(), "generator covers a directly below target");
}

// Проверяет защиту занятых фасадов, свободный интервал и высоту установки.
void facadeMounts()
{
    Project plan;
    const auto building = plan.addBuilding(wall(0, 4, 0, 4, 4));
    check(building.has_value(), "add short building");
    const auto edge = plan.facadeAt({2, 0}, 0, *building);
    check(edge.has_value(), "find south facade");
    const auto camera = plan.addCamera({model(), {{2, 0}, 3, 180, 0}});
    check(camera.has_value(), "add facade camera");
    check(!plan.addFacadeBan({0, *edge, 0.25, 1}), "reject a ban on an occupied installation");
    check(!plan.snapCameraMount({2, -0.1}, 8, 0.5) &&
          !plan.addCamera({model(), {{2, 0}, 8, 180, 0}}) &&
          !plan.setHeight(*camera, 8) && !plan.setHeight(*building, 2),
          "facade height validated on placement and editing");
    check(plan.deleteObject(*camera) && plan.addFacadeBan({0, *edge, 0.25, 1}).has_value(),
          "ban accepted on free facade");
    check(plan.addTarget({0, "", ObservationPoint{{0.5, -10}, 1.5}}).has_value(),
          "add target in front of free interval");
    const auto candidates = CandidateGenerator::generate(plan, {model()});
    const auto result = CameraOptimizer::solve(candidates);
    check(result.placements.size() == 1 && result.uncoveredSamples.empty() &&
          result.placements.front().pose.position.xMeters < 1.0,
          "a free interval shorter than the sampling step is searched");
}

// Проверяет изменение и удаление опоры с восстановлением обеих операций.
void linkedPole()
{
    Project plan;
    const auto pole = plan.addPole({0, {0, 0}, 3});
    const auto mount = plan.snapCameraMount({0, 0}, 5, 0.5);
    check(pole && mount && mount->poleId == *pole, "snapping retains the pole ID");
    check(plan.replaceAutomaticCameras({{model(), *mount}}), "install automatic kit on pole");
    check(plan.addCamera({model(), *mount}).has_value(), "install manual camera on pole");
    check(plan.setHeight(*pole, 7) && plan.cameras().size() == 2 &&
          plan.cameras().front().pose.heightMeters == 7 &&
          plan.cameras().back().pose.heightMeters == 7, "pole edit updates both cameras");
    check(plan.deleteObject(*pole) && plan.cameras().empty(), "pole deletion removes attached cameras");
    check(plan.undoLastAction() && plan.poles().size() == 1 && plan.cameras().size() == 2,
          "undo restores pole and both cameras");
    check(plan.undoLastAction() && plan.cameras().front().pose.heightMeters == 3 &&
          plan.cameras().back().pose.heightMeters == 3, "undo restores both camera heights");
}

// Проверяет промежуточную тень на линии и отдельный статус превышения лимита.
void observationLines()
{
    Project line;
    check(line.addTarget({0, "", ObservationLine{{{-4, 20}, {4, 20}}, 3, 8}}).has_value() &&
          line.addPole({0, {0, 0}, 3}).has_value() &&
          line.addFence({0, {{-0.5, 10}, {0.5, 10}}, 5}).has_value(), "create test line");
    const auto result = CameraOptimizer::solve(CandidateGenerator::generate(line, {model()}));
    check(std::any_of(result.uncoveredSamples.begin(), result.uncoveredSamples.end(), [](const auto& sample) {
        return sample.position.xMeters == 0 && sample.position.yMeters == 20;
    }), "the midpoint in the shadow is reported");

    Project large;
    check(large.addTarget({0, "", ObservationLine{{{0, 0}, {4095, 0}}, 1.5, 1}}).has_value() &&
          large.addTarget({0, "", ObservationPoint{{5, -10}, 1.5}}).has_value(), "create 4097 samples");
    const auto accepted = CandidateGenerator::generate(large, {model()});
    check(accepted.status == CandidateStatus::Completed && accepted.samples.size() == 4097,
          "4097 samples accepted");
    CandidateOptions options;
    options.maxSamples = 4096;
    const auto limited = CameraOptimizer::solve(CandidateGenerator::generate(large, {model()}, options));
    check(limited.status == OptimizationStatus::SampleLimitReached, "specific sample-limit result");
}

// Проверяет перебор совпадающих маркеров без изменения положения курсора.
void overlappingObjects()
{
    PlanView view;
    Project plan;
    view.drawCamera(CameraPlacement{model(), {{0, 0}, 3, 0, 0}, 1}, false, plan, 1.5);
    view.drawObservationPoint(ObservationPoint{{0, 0}, 1.5}, true, 2, 1.5);
    const PlanPoint point{0, 0};
    check(view.objectAt(point) == 1 && view.objectAt(point, 1) == 2 && view.objectAt(point, 2) == 1,
          "selection cycles between coincident camera and target");
}

// Проверяет пересечение, прилегание и расположение частей здания во дворе.
void multipartBuildings()
{
    Project plan;
    const auto rectangle = [](double x0, double x1, double y0, double y1) {
        return wall(x0, x1, y0, y1, 4).footprints.front();
    };
    Building shared = wall(0, 4, 0, 4, 6);
    shared.footprints.push_back(rectangle(2, 6, 0, 4));
    check(!plan.addBuilding(shared) && plan.buildings().empty(), "reject overlapping footprint parts");

    shared.footprints.back() = rectangle(1, 3, 1, 3);
    check(!plan.addBuilding(shared), "reject one footprint contained in solid of another");
    shared.footprints.back() = rectangle(4, 8, 0, 4);
    check(!plan.addBuilding(shared), "reject shared edge between parts");

    shared.footprints.back() = rectangle(4, 8, 4, 8);
    check(plan.addBuilding(shared).has_value(), "allow contact at one point");

    shared.footprints.front().innerRings.push_back(rectangle(0.5, 3.5, 0.5, 3.5).outerRing);
    shared.footprints.back() = rectangle(1, 3, 1, 3);
    check(plan.addBuilding(shared).has_value(), "allow separate footprint inside a courtyard");

    shared.footprints.back() = {{{0.5, 1.5}, {3.5, 1.5}, {0.5, 2.5}}, {}};
    check(!plan.addBuilding(shared), "reject parts sharing a segment of a courtyard boundary");
}

// Читает временный документ GeoJSON.
std::optional<ImportedMap> import(const QByteArray& data)
{
    QTemporaryFile file;
    check(file.open() && file.write(data) == data.size() && file.flush(), "write map fixture");
    QString error;
    return GeoJsonReader::read(file.fileName(), error);
}

// Проверяет отсев удалённого неверного здания и импорт линейной реки.
void geoJson()
{
    const auto map = import(R"({"type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"waterway":"river"},"geometry":{"type":"LineString",
          "coordinates":[[82.9,55],[82.91,55.01]]}},
        {"type":"Feature","properties":{"building":"yes"},"geometry":{"type":"Polygon",
          "coordinates":[[[0,0],[0.01,0.01],[0,0.01],[0.01,0],[0,0]]]}}
    ]})");
    check(map && map->waterways.size() == 1 && map->project.buildings().empty() &&
          map->skippedObjects == 1 && std::abs(map->bounds.end.xMeters) < 1000,
          "linear river imports and bad distant building does not expand the map");
}

// Проверяет, что некорректный водоём не влияет на границы области импорта.
void importedWater()
{
    const auto map = import(R"({"type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"waterway":"river"},"geometry":{"type":"LineString",
         "coordinates":[[82.9,55],[82.91,55.01]]}},
        {"type":"Feature","properties":{"natural":"water"},"geometry":{"type":"Polygon",
         "coordinates":[[[0,0],[0.01,0.01],[0,0.01],[0.01,0],[0,0]]]}},
        {"type":"Feature","properties":{"natural":"water"},"geometry":{"type":"Polygon",
         "coordinates":[[[82.90,55],[82.91,55],[82.91,55.01],[82.90,55.01],[82.90,55]],
                        [[82.902,55.002],[82.906,55.002],[82.906,55.006],[82.902,55.006],[82.902,55.002]]]}}
    ]})");
    check(map && map->waterways.size() == 1 && map->water.size() == 1 &&
          map->water.front().innerRings.size() == 1 && map->skippedObjects == 1 &&
          std::abs(map->bounds.end.xMeters) < 1000 && std::abs(map->bounds.end.yMeters) < 1000,
          "bad distant water polygon is skipped and a valid lake keeps its island");
}

// Проверяет приоритет явной высоты и оценку высоты по этажности.
void importedBuildingHeights()
{
    const auto map = import(R"({"type":"FeatureCollection","features":[
        {"type":"Feature","properties":{"building":"yes","height":"12.5 m","building:levels":"9"},
         "geometry":{"type":"Polygon","coordinates":[[[82.90,55],[82.901,55],[82.901,55.001],[82.90,55]]]}},
        {"type":"Feature","properties":{"tags":{"building":"yes","building:levels":5}},
         "geometry":{"type":"Polygon","coordinates":[[[82.91,55],[82.911,55],[82.911,55.001],[82.91,55]]]}},
        {"type":"Feature","properties":{"building":"yes","height":"unknown","building:levels":"9"},
         "geometry":{"type":"Polygon","coordinates":[[[82.92,55],[82.921,55],[82.921,55.001],[82.92,55]]]}},
        {"type":"Feature","properties":{"building":"yes","building:levels":1.5},
         "geometry":{"type":"Polygon","coordinates":[[[82.93,55],[82.931,55],[82.931,55.001],[82.93,55]]]}},
        {"type":"Feature","properties":{"building":"yes"},
         "geometry":{"type":"Polygon","coordinates":[[[82.94,55],[82.941,55],[82.941,55.001],[82.94,55]]]}}
    ]})");
    check(map && map->project.buildings().size() == 5 && map->unknownBuildingHeights == 2,
          "five buildings, two use the default height");
    const auto& buildings = map->project.buildings();
    check(buildings[0].heightMeters == 12.5 && buildings[1].heightMeters == 15 &&
          buildings[2].heightMeters == 27 && buildings[3].heightMeters == 15 && buildings[4].heightMeters == 15,
          "explicit height, level estimate, and default value");
}

// Возвращает нарисованный контур выбранной камеры из графической сцены.
QPainterPath renderedCoverage(PlanView& view, const CameraPlacement& camera,
                              const Project& plan, double height)
{
    view.clearPlan();
    view.drawCamera(camera, true, plan, height);
    for (auto* item : view.scene()->items())
        if (item->zValue() == 0.5)
            return static_cast<QGraphicsPathItem*>(item)->path();
    return {};
}

// Проверяет согласованность подбора и нарисованной зоны при вертикальной камере.
void downwardCameraCoverage()
{
    Project plan;
    check(plan.addPole({0, {0, 0}, 3}).has_value(), "nadir camera support");
    const PlanPoint targets[]{{0.2, 0.0}, {-0.2, 0.0}, {0.0, 0.2}, {0.0, -0.2}};
    for (const auto point : targets)
        check(plan.addTarget({0, "nadir", ObservationPoint{point, 1.5}}).has_value(), "nadir target");

    CandidateOptions options;
    options.tiltsDegrees = {90.0};
    const auto candidates = CandidateGenerator::generate(plan, {model()}, options, nullptr);
    check(candidates.status == CandidateStatus::Completed &&
          std::any_of(candidates.candidates.begin(), candidates.candidates.end(), [](const auto& candidate) {
              return candidate.coverage.front() == 0xF;
          }), "one nadir candidate covers all four directions");

    PlanView view;
    const CameraPlacement camera{model(), {{0, 0}, 3, 0, 90}};
    const auto outline = renderedCoverage(view, camera, plan, 1.5);
    for (const auto point : targets)
        check(outline.contains({point.xMeters, -point.yMeters}), "draw covers all four nadir directions");
}

// Проверяет границу тени, дальнюю дугу сектора и стиль экспорта.
void renderedShadow()
{
    PlanView view;
    const CameraPlacement camera{model(), {{0, 0}, 3, 0, 0}};
    Project plan;
    check(plan.addFence({0, {{28.73, 34.01}, {39.36, 41.91}}, 2.19}).has_value(), "add angled fence");
    const ObservationPoint probe{{35.3181, 39.1546}, 1.5};
    const auto shaded = renderedCoverage(view, camera, plan, 1.5);
    check(!VisibilityCalculator::visible(camera, probe, plan.buildings(), plan.fences()) &&
          !shaded.contains({probe.position.xMeters, -probe.position.yMeters}),
          "the rendered sector excludes the known occluded point");
    Project empty;
    empty.setMapReference({55, 83});
    check(empty.addCamera(camera).has_value(), "add export camera");
    const auto open = renderedCoverage(view, camera, empty, 3);
    const double bearing = 0.5 * 0.017453292519943295;
    const auto limit = QPointF(99.999 * std::sin(bearing), -99.999 * std::cos(bearing));
    check(open.contains(limit), "outer arc stays accurate near camera range");
    const auto html = view.satelliteMapHtml(empty, 3);
    check(html.contains("stroke: false") && html.contains("fillRule: 'nonzero'"),
          "export does not stroke internal wedge edges");
}
}

// Запускает проверки ранее воспроизведённых ошибок.
int main(int argc, char** argv)
{
    QApplication application(argc, argv);
    try
    {
        visibilityEdges();
        facadeMounts();
        linkedPole();
        observationLines();
        overlappingObjects();
        multipartBuildings();
        geoJson();
        importedWater();
        importedBuildingHeights();
        renderedShadow();
        downwardCameraCoverage();
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
