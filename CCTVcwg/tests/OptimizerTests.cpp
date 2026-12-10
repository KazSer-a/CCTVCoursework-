#include "../src/optimization/CameraOptimizer.h"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace
{
// Останавливает тест с сообщением об условии проверки.
void check(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

// Создаёт установку с заданной ценой и покрытием.
CameraCandidate candidate(std::uint64_t cost, std::uint64_t coverage)
{
    CameraCandidate value;
    value.placement.model.priceKopecks = cost;
    value.coverage = {coverage};
    return value;
}

// Проверяет приоритет размера комплекта при наличии недоступной точки линии.
void partialCoverage()
{
    CandidateResult input;
    input.status = CandidateStatus::Completed;
    input.samples = {{11, {0, 0}, 1}, {12, {0, 1}, 1}, {11, {0, 2}, 1}};
    input.candidates = {candidate(20, 0b110), candidate(7, 0b010), candidate(8, 0b100)};

    const auto result = CameraOptimizer::solve(input);
    check(result.status == OptimizationStatus::Optimal, "partial coverage proved optimal");
    check(result.totalPriceKopecks == 20 && result.placements.size() == 1, "minimum partial kit");
    check(result.uncoveredSamples.size() == 1 && result.uncoveredSamples.front().targetId == 11 &&
              result.uncoveredSamples.front().position.yMeters == 0,
          "only the unreachable sample of the line is reported");
}

// Проверяет подбор без недоступных точек и результат без единого кандидата.
void fullAndAbsentCoverage()
{
    CandidateResult input;
    input.status = CandidateStatus::Completed;
    input.samples = {{11, {}, 1}, {12, {}, 1}};
    input.candidates = {candidate(30, 0b11), candidate(7, 0b01), candidate(8, 0b10), candidate(20, 0b11)};

    const auto full = CameraOptimizer::solve(input);
    check(full.status == OptimizationStatus::Optimal && full.totalPriceKopecks == 20 && full.placements.size() == 1 &&
              full.uncoveredSamples.empty(), "full coverage");

    input.candidates.clear();
    const auto absent = CameraOptimizer::solve(input);
    check(absent.status == OptimizationStatus::Infeasible && absent.placements.empty() &&
              absent.uncoveredSamples.size() == 2, "no targets are coverable");
}

// Проверяет сокращение жадного комплекта из трёх камер до двух.
void improveGreedyKit()
{
    CandidateResult input;
    input.status = CandidateStatus::Completed;
    input.samples.resize(6);
    input.candidates = {candidate(0, 0b001111), candidate(0, 0b010000),
                        candidate(0, 0b100000), candidate(10, 0b010011),
                        candidate(10, 0b101100)};
    const auto result = CameraOptimizer::solve(input);
    check(result.status == OptimizationStatus::Optimal && result.totalPriceKopecks == 20 &&
              result.placements.size() == 2, "two cameras beat three free cameras");
}

// Проверяет покрытие большого набора точек с тысячами мелких вариантов.
void denseCoverage()
{
    constexpr std::size_t words = 16;
    CandidateResult input;
    input.status = CandidateStatus::Completed;
    input.samples.resize(words * 64);
    for (std::size_t word = 0; word < words; ++word)
    {
        for (std::size_t bit = 0; bit < 64; ++bit)
        {
            auto single = candidate(1, 0);
            single.coverage.resize(words);
            single.coverage[word] = std::uint64_t{1} << bit;
            input.candidates.push_back(std::move(single));
        }
        auto wide = candidate(100, 0);
        wide.coverage.resize(words);
        wide.coverage[word] = ~std::uint64_t{0};
        input.candidates.push_back(std::move(wide));
    }
    const auto result = CameraOptimizer::solve(input);
    check(result.status == OptimizationStatus::Optimal && result.placements.size() == words &&
              result.totalPriceKopecks == words * 100 && result.uncoveredSamples.empty(),
          "a dense plan uses one camera per group");
}

// Проверяет, что предельные цены не подменяют минимум числа камер.
void priceOverflow()
{
    CandidateResult input;
    input.status = CandidateStatus::Completed;
    input.samples.resize(4);
    constexpr auto max = std::numeric_limits<std::uint64_t>::max();
    input.candidates = {candidate(max, 0b0011), candidate(max, 0b1100), candidate(1, 0b0101),
                        candidate(1, 0b0010), candidate(1, 0b1000)};
    const auto overflow = CameraOptimizer::solve(input);
    check(overflow.status == OptimizationStatus::CostOverflow && overflow.placements.empty(),
          "a larger affordable kit must not be reported as optimal");

    input.candidates.push_back(candidate(0, 0b1100));
    const auto exact = CameraOptimizer::solve(input);
    check(exact.status == OptimizationStatus::Optimal && exact.placements.size() == 2 &&
          exact.totalPriceKopecks == max, "the maximum representable total remains valid");
}

// Проверяет различие между непокрытой целью и прерванным расчётом.
void interruptedSearch()
{
    CandidateResult input;
    input.status = CandidateStatus::LimitReached;
    const auto limited = CameraOptimizer::solve(input);
    check(limited.status == OptimizationStatus::TimedOut && limited.uncoveredSamples.empty(),
          "work limit is not treated as missing coverage");

    std::atomic_bool cancelled{true};
    check(CameraOptimizer::solve(input, {}, &cancelled).status == OptimizationStatus::Cancelled,
          "cancelled optimization");
}
}

// Запускает проверки полного и частичного покрытия.
int main()
{
    try
    {
        partialCoverage();
        fullAndAbsentCoverage();
        improveGreedyKit();
        denseCoverage();
        priceOverflow();
        interruptedSearch();
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
