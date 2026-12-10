#include "../src/geometry/VisibilityCalculator.h"
#include "../src/model/Project.h"
#include "../src/optimization/CandidateGenerator.h"

#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
// Останавливает тест с сообщением об условии проверки.
void check(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

// Создаёт модель камеры с заданными углами обзора.
CameraModel cameraModel()
{
    return {1, "Test", 5000, 120.0, 60.0, 50.0};
}

// Добавляет точечную цель и возвращает её идентификатор.
PlanObjectId addPoint(Project& project, PlanPoint point, double height)
{
    const auto id = project.addTarget({0, "", ObservationPoint{point, height}});
    check(id.has_value(), "add target");
    return *id;
}

// Проверяет маску, включая переход на следующее 64-битное слово.
void coverage()
{
    Project project;
    check(project.addPole({0, {0, 0}, 3.0}).has_value(), "add pole");
    for (int i = 0; i < 65; ++i)
        addPoint(project, {0.0, 15.0 + i}, 1.0);
    addPoint(project, {0.0, 150.0}, 1.0);
    check(project.addFence({0, {{-1.0, 10.0}, {1.0, 10.0}}, 1.0}).has_value(), "add low fence");

    const auto result = CandidateGenerator::generate(project, {cameraModel()});
    check(result.status == CandidateStatus::Completed && result.samples.size() == 66,
          "successful generation");
    check(!result.candidates.empty(), "candidates exist");
    bool coversAllInRange = false;
    for (const auto& candidate : result.candidates)
    {
        check(candidate.coverage.size() == 2, "two words");
        coversAllInRange |= candidate.coverage[0] == std::numeric_limits<std::uint64_t>::max() &&
                            candidate.coverage[1] == 1;
        for (std::size_t i = 0; i < result.samples.size(); ++i)
        {
            const auto& sample = result.samples[i];
            const bool covered = (candidate.coverage[i / 64] >> (i % 64)) & 1;
            const bool visible = VisibilityCalculator::visible(
                candidate.placement, {sample.position, sample.heightMeters},
                project.buildings(), project.fences());
            check(covered == visible, "coverage equals editor visibility");
        }
    }
    check(coversAllInRange, "all in-range samples covered");

    check(project.setHeight(project.fences().front().id, 4.0), "raise fence");
    const auto blocked = CandidateGenerator::generate(project, {cameraModel()});
    check(blocked.status == CandidateStatus::Completed && blocked.candidates.empty(),
          "high fence blocks all reachable samples");
}

// Проверяет фасадный запрет и осмысленный дискретный набор креплений.
void facadeBan()
{
    Project project;
    Building building;
    building.heightMeters = 5.0;
    building.footprints = {{{{-4, -4}, {4, -4}, {4, 0}, {-4, 0}}, {}}};
    const auto id = project.addBuilding(building);
    check(id.has_value(), "add building");
    addPoint(project, {0, 12}, 1.0);
    CandidateOptions options;
    options.facadeStepMeters = 10.0;
    options.tiltsDegrees = {0.0};
    const auto allowed = CandidateGenerator::generate(project, {cameraModel()}, options);
    check(allowed.status == CandidateStatus::Completed && !allowed.candidates.empty(),
          "allowed facade is sampled");
    const auto facade = project.facadeAt({0, 0}, 0.0, *id);
    check(facade && project.addFacadeBan({0, *facade, 0.0, 1.0}).has_value(), "add facade ban");
    const auto forbidden = CandidateGenerator::generate(project, {cameraModel()}, options);
    check(forbidden.status == CandidateStatus::Completed && forbidden.candidates.empty(),
          "forbidden facade is excluded");
}

// Проверяет линию наблюдения, отмену и остановку по лимиту.
void lineAndLimits()
{
    Project project;
    check(project.addPole({0, {0, 0}, 3.0}).has_value(), "add pole");
    const auto id = project.addTarget({0, "", ObservationLine{{{0, 10}, {0, 20}}, 1.0, 5.0}});
    check(id.has_value(), "add line");
    CandidateOptions options;
    const auto full = CandidateGenerator::generate(project, {cameraModel()}, options);
    check(full.status == CandidateStatus::Completed && full.samples.size() == 11 &&
              full.samples.back().targetId == *id && !full.candidates.empty(), "line samples");

    options.maxSamples = 2;
    const auto limited = CandidateGenerator::generate(project, {cameraModel()}, options);
    check(limited.status == CandidateStatus::SampleLimitReached && limited.samples.empty(), "sample limit");
    options = {};
    options.maxWork = 1;
    check(CandidateGenerator::generate(project, {cameraModel()}, options).status ==
              CandidateStatus::LimitReached, "work limit");
    std::atomic_bool cancelled{true};
    check(CandidateGenerator::generate(project, {cameraModel()}, {}, &cancelled).status ==
              CandidateStatus::Cancelled, "cancellation");
}

// Проверяет, что удалённые фасады не занимают бюджет монтажных позиций.
void distantMounts()
{
    Project project;
    Building building;
    building.heightMeters = 5.0;
    building.footprints = {{{{1000, 1000}, {1050, 1000}, {1050, 1050}, {1000, 1050}}, {}}};
    check(project.addBuilding(building).has_value(), "add distant building");
    check(project.addPole({0, {0, 0}, 3.0}).has_value(), "add nearby pole");
    addPoint(project, {0, 20}, 1.0);
    CandidateOptions options;
    options.maxMountPositions = 1;
    const auto result = CandidateGenerator::generate(project, {cameraModel()}, options);
    check(result.status == CandidateStatus::Completed && !result.candidates.empty(),
          "distant facades do not consume mount limit");
}

// Проверяет учёт ручной камеры и выбор дешёвой установки при равном покрытии.
void equivalentCandidates()
{
    Project project;
    check(project.addPole({0, {0, 0}, 3.0}).has_value(), "add first pole");
    check(project.addPole({0, {1, 0}, 3.0}).has_value(), "add second pole");
    const auto manualTarget = addPoint(project, {40, 0}, 1.0);
    const auto remainingTarget = addPoint(project, {0, 20}, 1.0);
    auto expensive = cameraModel();
    expensive.priceKopecks = 10000;
    auto cheap = expensive;
    cheap.id = 2;
    cheap.priceKopecks = 5000;
    check(project.addCamera({expensive, {{0, 0}, 3, 90, 0}}).has_value(), "add manual camera");
    check(project.replaceAutomaticCameras({{expensive, {{0, 0}, 3, 0, 0}}}), "add old automatic camera");

    CandidateOptions options;
    options.maxCandidates = 1;
    const auto result = CandidateGenerator::generate(project, {expensive, cheap}, options);
    check(result.status == CandidateStatus::Completed && result.samples.size() == 1 &&
              result.samples.front().targetId == remainingTarget &&
              result.samples.front().targetId != manualTarget, "only manual coverage excludes a target");
    check(result.candidates.size() == 1 && result.candidates.front().placement.model.id == cheap.id,
          "equal masks share one slot across locations and models");
}

// Проверяет пересечение границ сетки и открытый двор.
void grid()
{
    const std::vector<Fence> fences{
        {1, {{32, 32}, {32, 41}}, 5.0},
        {2, {{0, 500}, {9000, 500}}, 5.0}
    };
    std::vector<Building> buildings(1);
    buildings.front().heightMeters = 8.0;
    buildings.front().footprints = {{{{-30, -30}, {-5, -30}, {-5, -5}, {-30, -5}},
                                     {{{-24, -24}, {-10, -24}, {-10, -10}, {-24, -10}}}}};
    const VisibilityCalculator::ObstacleIndex index(buildings, fences);
    check(!index.unobstructed({{20, 20}, 1.0}, {{42, 42}, 1.0}), "cell corner crossing");
    check(!index.unobstructed({{6000, 489}, 1.0}, {{6000, 520}, 1.0}), "oversize fence");
    check(index.unobstructed({{-21, -21}, 1.0}, {{-15, -15}, 1.0}), "open courtyard");
    check(!index.unobstructed({{-21, -21}, 1.0}, {{-2, -2}, 1.0}), "courtyard wall");
    check(index.containsBuildingInterior({-28, -28}), "building interior");
    check(!index.containsBuildingInterior({-15, -15}), "courtyard interior");
    const std::vector<Fence> lowFence{{1, {{-1, 1}, {1, 1}}, 2.0}};
    const std::vector<Building> emptyPlan;
    const VisibilityCalculator::ObstacleIndex relative(emptyPlan, lowFence);
    check(relative.unobstructed({{0, 0}, 4.0}, {{0, 20}, 0.0}), "ray clears nearby fence");
}
}

// Запускает проверки генерации и пространственного индекса.
int main()
{
    try
    {
        coverage();
        facadeBan();
        lineAndLimits();
        distantMounts();
        equivalentCandidates();
        grid();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
