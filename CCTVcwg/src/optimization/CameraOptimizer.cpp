#include "CameraOptimizer.h"

#include <algorithm>
#include <limits>
#include <numeric>
#include <utility>

namespace
{
using Mask = std::vector<std::uint64_t>;
using Clock = std::chrono::steady_clock;
constexpr auto maxCost = std::numeric_limits<std::uint64_t>::max();

// Хранит лучший комплект и различает отсутствие решения и нулевую цену.
struct Best
{
    std::uint64_t cost = 0;
    bool found = false;
    std::vector<std::size_t> indices;
};

// Хранит состояние одной вершины поиска и позицию следующего ответвления.
struct Frame
{
    Mask missing;
    std::uint64_t cost;
    std::size_t sample;
    std::size_t next = 0;
};

// Проверяет запрос на отмену из других потоков.
bool isCancelled(const std::atomic_bool* flag)
{
    return flag && flag->load(std::memory_order_relaxed);
}

// Создаёт маску всех допустимых индексов контрольных точек.
Mask fullMask(std::size_t samples)
{
    Mask mask(samples / 64 + (samples % 64 != 0), maxCost);
    if (samples % 64)
        mask.back() = (std::uint64_t{1} << (samples % 64)) - 1;
    return mask;
}

// Возвращает число ещё не покрытых точек, видимых новой камере.
std::size_t gain(const Mask& missing, const Mask& coverage)
{
    std::size_t count = 0;
    for (std::size_t i = 0; i < missing.size(); ++i)
    {
        auto bits = missing[i] & coverage[i];
        while (bits)
        {
            bits &= bits - 1;
            ++count;
        }
    }
    return count;
}

// Исключает покрытые выбранной установкой контрольные точки.
void removeCovered(Mask& missing, const Mask& coverage)
{
    for (std::size_t i = 0; i < missing.size(); ++i)
        missing[i] &= ~coverage[i];
}


// Проверяет, остались ли точки вне покрытия.
bool emptyMask(const Mask& missing)
{
    return std::all_of(missing.begin(), missing.end(), [](auto word) { return word == 0; });
}

// Записывает новый минимум при полном покрытии.
void improve(Best& best, std::uint64_t cost, const std::vector<std::size_t>& indices)
{
    if (!best.found || cost < best.cost)
        best = {cost, true, indices};
}

// Собирает первый комплект одним проходом по кандидатам.
void firstCover(const CandidateResult& input, Mask missing, Best& best,
                Clock::time_point deadline, const std::atomic_bool* cancelled)
{
    std::vector<std::size_t> selected;
    std::uint64_t cost = 0;
    for (std::size_t i = 0; i < input.candidates.size(); ++i)
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return;
        const auto& candidate = input.candidates[i];
        const auto price = candidate.placement.model.priceKopecks;
        if (price > maxCost - cost || gain(missing, candidate.coverage) == 0)
            continue;

        cost += price;
        selected.push_back(i);
        removeCovered(missing, candidate.coverage);
        if (emptyMask(missing))
        {
            improve(best, cost, selected);
            return;
        }
    }
}

// Уменьшает начальную цену, выбирая камеру по цене новой точки покрытия.
void greedyCover(const CandidateResult& input, Mask missing, Best& best,
                 Clock::time_point deadline, const std::atomic_bool* cancelled)
{
    std::vector<std::size_t> selected;
    std::uint64_t cost = 0;
    while (!emptyMask(missing))
    {
        std::size_t choice = input.candidates.size();
        long double ratio = std::numeric_limits<long double>::infinity();
        for (std::size_t i = 0; i < input.candidates.size(); ++i)
        {
            if (isCancelled(cancelled) || Clock::now() >= deadline)
                return;
            const auto& candidate = input.candidates[i];
            const auto price = candidate.placement.model.priceKopecks;
            if (price > maxCost - cost || (best.found && price >= best.cost - cost))
                continue;
            const auto added = gain(missing, candidate.coverage);
            if (added == 0)
                continue;
            const long double score = static_cast<long double>(price) / added;
            if (score < ratio)
            {
                ratio = score;
                choice = i;
            }

        }
        if (choice == input.candidates.size())
            return;

        const auto& candidate = input.candidates[choice];
        cost += candidate.placement.model.priceKopecks;
        selected.push_back(choice);
        removeCovered(missing, candidate.coverage);
    }
    improve(best, cost, selected);
}

// Индексирует установки по точкам. Ограничивает объём списков точного поиска.
bool indexCoverage(const CandidateResult& input, const std::vector<std::size_t>& order,
                   std::vector<std::vector<std::size_t>>& choices, Clock::time_point deadline,
                   const std::atomic_bool* cancelled)
{
    constexpr std::size_t maxLinks = 4000000;
    std::size_t links = 0;
    for (auto i : order)
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return false;
        const auto& coverage = input.candidates[i].coverage;
        for (std::size_t word = 0; word < coverage.size(); ++word)
        {
            auto bits = coverage[word];
            for (std::size_t bit = 0; bits != 0; ++bit, bits >>= 1)
            {
                if ((bits & 1) == 0)
                    continue;
                if (links == maxLinks)
                    return false;
                choices[word * 64 + bit].push_back(i);
                ++links;
            }
        }
    }
    return true;
}

// Выбирает непокрытую точку с минимальным числом допустимых установок.
std::size_t nextSample(const Mask& missing, const std::vector<std::size_t>& order)
{
    for (auto sample : order)
        if (missing[sample / 64] & (std::uint64_t{1} << (sample % 64)))
            return sample;
    return order.size();
}

// Перебирает покрытия с отсечением ветвей, которые не могут улучшить цену.
bool exactCover(const CandidateResult& input, const Mask& required, Best& best,
                Clock::time_point deadline, const std::atomic_bool* cancelled)
{
    if (isCancelled(cancelled) || Clock::now() >= deadline)
        return false;
    std::vector<std::size_t> byPrice(input.candidates.size());
    std::iota(byPrice.begin(), byPrice.end(), std::size_t{0});
    const auto price = [&](std::size_t i) { return input.candidates[i].placement.model.priceKopecks; };
    std::stable_sort(byPrice.begin(), byPrice.end(), [&](auto a, auto b) { return price(a) < price(b); });

    std::vector<std::vector<std::size_t>> choices(input.samples.size());
    if (!indexCoverage(input, byPrice, choices, deadline, cancelled))
        return false;

    std::vector<std::size_t> byCount(choices.size());
    std::iota(byCount.begin(), byCount.end(), std::size_t{0});

    std::stable_sort(byCount.begin(), byCount.end(), [&](auto a, auto b) {
        return choices[a].size() < choices[b].size();
    });

    std::vector<Frame> stack{{required, 0, byCount.front(), 0}};
    std::vector<std::size_t> selected;
    while (!stack.empty())
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return false;

        auto& frame = stack.back();
        const auto& candidates = choices[frame.sample];
        if (frame.next == candidates.size() ||
            (best.found && frame.cost >= best.cost))
        {
            stack.pop_back();
            if (!selected.empty())
                selected.pop_back();
            continue;
        }

        const auto i = candidates[frame.next++];
        const auto addedPrice = price(i);
        if (addedPrice > maxCost - frame.cost ||
            (best.found && addedPrice >= best.cost - frame.cost))
        {
            // Последующие кандидаты стоят не меньше текущего.
            frame.next = candidates.size();
            continue;
        }

        auto missing = frame.missing;
        removeCovered(missing, input.candidates[i].coverage);
        const auto cost = frame.cost + addedPrice;
        const auto sample = nextSample(missing, byCount);
        selected.push_back(i);
        if (sample == byCount.size())
        {
            improve(best, cost, selected);
            selected.pop_back();
        }
        else
        {
            stack.push_back({std::move(missing), cost, sample, 0});
        }
    }
    return true;
}

// Формирует внешний результат из индексов выбранных установок.
OptimizationResult makeResult(const CandidateResult& input, const Best& best, OptimizationStatus status)
{
    OptimizationResult result;
    result.status = status;
    result.totalPriceKopecks = best.cost;
    result.placements.reserve(best.indices.size());
    for (auto index : best.indices)
        result.placements.push_back(input.candidates[index].placement);
    return result;
}
}

// Проверяет покрываемость и ищет минимальную представимую стоимость.
OptimizationResult CameraOptimizer::solve(const CandidateResult& input,
                                          const OptimizationOptions& options,
                                          const std::atomic_bool* cancelled)

{
    if (isCancelled(cancelled) || input.status == CandidateStatus::Cancelled)
        return makeResult(input, {}, OptimizationStatus::Cancelled);
    if (input.status == CandidateStatus::LimitReached)
        return makeResult(input, {}, OptimizationStatus::TimedOut);
    if (input.status != CandidateStatus::Completed || options.timeLimit.count() < 0)
        return {};

    const auto start = Clock::now();
    const auto maxDelay = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::time_point::max() - start);
    const auto limit = std::min(options.timeLimit, maxDelay);
    const auto deadline = start + limit;
    const auto required = fullMask(input.samples.size());
    auto missing = required;
    for (const auto& candidate : input.candidates)
    {
        if (isCancelled(cancelled))
            return makeResult(input, {}, OptimizationStatus::Cancelled);
        if (Clock::now() >= deadline)
            return makeResult(input, {}, OptimizationStatus::TimedOut);
        if (candidate.coverage.size() != required.size() ||
            (!required.empty() && (candidate.coverage.back() & ~required.back()) != 0))
            return {};
        removeCovered(missing, candidate.coverage);
    }

    if (!emptyMask(missing))
    {
        auto result = makeResult(input, {}, OptimizationStatus::Infeasible);
        for (std::size_t i = 0; i < input.samples.size(); ++i)
            if (missing[i / 64] & (std::uint64_t{1} << (i % 64)))
                result.uncoveredSamples.push_back(input.samples[i]);
        return result;
    }
    if (input.samples.empty())
        return makeResult(input, {}, OptimizationStatus::Optimal);

    Best best;
    const auto afterValidation = Clock::now();
    const auto greedyDeadline = afterValidation + (deadline - afterValidation) / 3;
    firstCover(input, required, best, greedyDeadline, cancelled);
    if (!best.found || best.cost != 0)
        greedyCover(input, required, best, greedyDeadline, cancelled);
    if (isCancelled(cancelled))
        return makeResult(input, {}, OptimizationStatus::Cancelled);

    const bool proved = (best.found && best.cost == 0) ||
                        exactCover(input, required, best, deadline, cancelled);
    if (isCancelled(cancelled))
        return makeResult(input, {}, OptimizationStatus::Cancelled);
    if (best.found)
        return makeResult(input, best, proved ? OptimizationStatus::Optimal : OptimizationStatus::Feasible);
    return makeResult(input, {}, proved ? OptimizationStatus::CostOverflow : OptimizationStatus::TimedOut);
}
