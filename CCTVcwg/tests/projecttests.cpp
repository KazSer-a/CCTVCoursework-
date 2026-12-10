#include "Project.h"

#include <algorithm>
#include <exception>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace
{
// Вершины тестового контура.
using Points = std::vector<PlanPoint>;

// Формирует тестовое здание по внешнему контуру и контурам дворов.
Building building(Points outer, std::vector<Points> holes = {})
{
    return {0, {{std::move(outer), std::move(holes)}}, std::nullopt};
}

// Прерывает выполнение тестов при нарушении проверяемого условия.
void check(bool condition, const char* name)
{
    if (!condition)
        throw std::runtime_error(name);
}

// Проверяет замену и отмену автоподбора при сохранении ручных камер.
void automaticKits()
{
    Project plan;
    CameraPlacement camera{{1, "Test", 100, 30, 60, 45}, {{0, 0}, 3, 0, 0}};
    const auto manual = plan.addCamera(camera);
    check(manual.has_value(), "add manual camera");
    check(plan.replaceAutomaticCameras({camera, camera}), "first automatic kit");
    check(plan.cameras().size() == 3 && plan.cameras().back().automatic, "mark automatic cameras");
    const auto previous = plan.cameras().back().id;

    auto invalid = camera;
    invalid.model.rangeMeters = 0.0;
    check(!plan.replaceAutomaticCameras({camera, invalid}) && plan.cameras().back().id == previous &&
              plan.cameras().size() == 3, "replacement with invalid camera is atomic");
    check(plan.replaceAutomaticCameras({camera}) && plan.cameras().size() == 2 &&
              plan.cameras().front().id == *manual, "new kit replaces old cameras");
    check(plan.undoLastAction() && plan.cameras().size() == 3 &&
              plan.cameras().back().id == previous, "undo restores the whole old kit");
    check(plan.replaceAutomaticCameras({}) && plan.cameras().size() == 1 &&
              plan.cameras().front().id == *manual, "empty kit keeps manual camera");
    check(plan.undoLastAction() && plan.undoLastAction() && plan.cameras().size() == 1 &&
              plan.cameras().front().id == *manual, "successive undo restores manual-only plan");
}

// Проверяет установку на общей границе фасадов разной высоты.
void sharedFacadeMounts()
{
    for (const bool tallFirst : {true, false})
    {
        Project plan;
        auto tall = building({{0, 0}, {4, 0}, {4, 4}, {0, 4}});
        tall.heightMeters = 6;
        auto low = building({{0, -4}, {4, -4}, {4, 0}, {0, 0}});
        low.heightMeters = 2;
        if (!tallFirst)
            std::swap(tall, low);
        check(plan.addBuilding(tall).has_value() && plan.addBuilding(low).has_value(),
              "adjacent building fixtures");

        CameraPlacement camera{{1, "Test", 100, 30, 60, 45}, {{2, 0}, 3, 180, 0}};
        check(plan.snapCameraMount(camera.pose.position, 3, 0).has_value(),
              "shared wall supports manual mount");
        check(plan.replaceAutomaticCameras({camera}), "shared wall supports automatic mount");
        check(plan.cameras().size() == 1 && plan.cameras().front().automatic,
              "automatic camera remains on shared wall");
        const auto lowId = plan.buildings()[tallFirst ? 1 : 0].id;
        const auto tallId = plan.buildings()[tallFirst ? 0 : 1].id;
        check(plan.setHeight(lowId, 1), "lowering other wall keeps valid support");
        check(!plan.setHeight(tallId, 2), "cannot remove last facade support");
        camera.pose.heightMeters = 7;
        check(!plan.addCamera(camera), "height above all matching facades is rejected");
    }
}

// Проверяет положение камер относительно нового контура при изменении здания.
void resizedFacadeMounts()
{
    Project plan;
    auto shape = building({{0, 0}, {4, 0}, {4, 4}, {0, 4}});
    shape.heightMeters = 4;
    const auto id = plan.addBuilding(shape);
    check(id.has_value(), "resized building fixture");
    CameraPlacement camera{{1, "Test", 100, 30, 60, 45}, {{6, 2}, 8, 180, 0}};
    check(plan.addCamera(camera).has_value(), "camera outside original footprint");
    check(!plan.resizeBuilding(*id, 6, 4, 4), "new facade cannot be below existing camera");
    const auto bounds = Project::rectangleBounds(plan.buildings().front());
    check(bounds && bounds->end.xMeters == 4 && plan.cameras().size() == 1,
          "rejected resize leaves plan unchanged");
    check(plan.resizeBuilding(*id, 6, 4, 8), "new facade supports existing camera at equal height");
    check(!plan.setHeight(*id, 4), "height edit keeps mounted camera valid");
}

// Проверяет добавление зданий и целей, отказ при ошибке и выдачу ID.
void runTests()
{
    const Points square{{0, 0}, {20, 0}, {20, 20}, {0, 20}};
    const Points hole{{2, 2}, {4, 2}, {4, 4}, {2, 4}};

    Project plan;
    check(plan.addBuilding(building(square, {hole})) == 1, "valid courtyard");

    // Проверяет отказ в добавлении и сохранение исходного числа зданий.
    auto reject = [&](Building b, const char* name) {
        check(!plan.addBuilding(std::move(b)) && plan.buildings().size() == 1, name);
    };

    reject(building({{0, 0}, {1, 0}, {2, 0}}), "collinear");
    reject(building({{0, 0}, {2, 2}, {0, 2}, {2, 0}}), "self intersection");
    reject(building({{0, 0}, {0.0001, 0}, {1, 1}}), "collapsed edge");

    reject(building(square, {{{21, 2}, {22, 2}, {21, 3}}}), "outside");
    reject(building(square, {{{0, 2}, {2, 2}, {2, 3}}}), "touching wall");
    reject(building(square, {hole, hole}), "overlapping holes");
    reject(building(square, {hole, {{2.5, 2.5}, {3, 2.5}, {3, 3}}}), "nested holes");

    reject(building(Points(2049)), "vertex budget");
    reject(building({{0, 0}, {100001, 0}, {0, 2}}), "coordinate limit");
    reject(building({{0, 0}, {std::numeric_limits<double>::quiet_NaN(), 0}, {0, 2}}), "NaN");

    auto reversed = square;
    std::reverse(reversed.begin(), reversed.end());
    check(plan.addBuilding(building(reversed)) == 2, "next building ID");

    ObservationTarget target;
    ObservationLine line{{{1, 1}, {1, 1}}, 0, 1};
    target.geometry = line;
    check(!plan.addTarget(target) && plan.targets().empty(), "zero length");

    line.centerline.back().yMeters = 2;
    target.geometry = line;
    check(plan.addTarget(target) == 3, "next target ID");
}
}

// Запускает тесты и возвращает код завершения для CTest.
int main()
{
    try
    {
        runTests();
        automaticKits();
        sharedFacadeMounts();
        resizedFacadeMounts();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
