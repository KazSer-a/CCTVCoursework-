#include "CameraOptimizer.h"

#include <algorithm>
#include <limits>
#include <numeric>
#include <queue>
#include <utility>

namespace
{
using Mask = std::vector<std::uint64_t>;
using Clock = std::chrono::steady_clock;
constexpr auto maxCost = std::numeric_limits<std::uint64_t>::max();

// Хранит сумму цен без потери старших разрядов до формирования результата.
struct Sum
{
    std::uint64_t low = 0;
    std::uint64_t high = 0;

    // Возвращает сумму с учётом переноса между разрядами.
    Sum plus(std::uint64_t amount) const
    {
        const auto next = low + amount;
        return {next, high + (next < low)};
    }

    // Вычитает цену камеры, которая уже учтена в сумме.
    void subtract(std::uint64_t amount)
    {
        high -= low < amount;
        low -= amount;
    }

    // Сравнивает суммы сначала по старшим разрядам.
    bool operator<(Sum other) const
    {
        return high == other.high ? low < other.low : high < other.high;
    }
};

// Хранит лучший комплект и различает отсутствие решения и нулевую цену.
struct Best
{
    Sum cost;
    bool found = false;
    std::vector<std::size_t> indices;
};

// Хранит состояние одной вершины поиска и позицию следующего ответвления.
struct Frame
{
    Mask missing;
    Sum cost;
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
void improve(Best& best, Sum cost, const std::vector<std::size_t>& indices)
{
    if (!best.found || indices.size() < best.indices.size() ||
        (indices.size() == best.indices.size() && cost < best.cost))
        best = {cost, true, indices};
}

// Собирает первый комплект одним проходом по кандидатам.
void firstCover(const CandidateResult& input, Mask missing, Best& best,
                Clock::time_point deadline, const std::atomic_bool* cancelled)
{
    std::vector<std::size_t> selected;
    Sum cost;
    for (std::size_t i = 0; i < input.candidates.size(); ++i)
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return;
        const auto& candidate = input.candidates[i];
        const auto price = candidate.placement.model.priceKopecks;
        if (gain(missing, candidate.coverage) == 0)
            continue;

        cost = cost.plus(price);
        selected.push_back(i);
        removeCovered(missing, candidate.coverage);
        if (emptyMask(missing))
        {
            improve(best, cost, selected);
            return;
        }
    }
}

// Перечисляет индексы ненулевых битов в маске покрытия.
template<class Visit>
void forEachSample(const Mask& coverage, Visit visit)
{
    for (std::size_t word = 0; word < coverage.size(); ++word)
    {
        auto bits = coverage[word];
        for (std::size_t bit = 0; bits != 0; ++bit, bits >>= 1)
            if (bits & 1)
                visit(word * 64 + bit);
    }
}

// Убирает камеры, покрытие которых уже обеспечено оставшимся комплектом.
void removeRedundant(const CandidateResult& input, Best& best)
{
    if (!best.found)
        return;

    std::vector<std::size_t> counts(input.samples.size());
    for (const auto index : best.indices)
        forEachSample(input.candidates[index].coverage, [&](auto sample) { ++counts[sample]; });

    const auto price = [&](auto index) { return input.candidates[index].placement.model.priceKopecks; };
    std::stable_sort(best.indices.begin(), best.indices.end(),
                     [&](auto a, auto b) { return price(a) > price(b); });
    const auto redundant = [&](auto index) {
        const auto& coverage = input.candidates[index].coverage;
        bool needed = false;
        forEachSample(coverage, [&](auto sample) { needed |= counts[sample] == 1; });
        if (needed)
            return false;

        forEachSample(coverage, [&](auto sample) { --counts[sample]; });
        best.cost.subtract(price(index));
        return true;
    };
    best.indices.erase(std::remove_if(best.indices.begin(), best.indices.end(), redundant),
                       best.indices.end());
}

// Описывает верхнюю оценку числа новых точек, видимых установке.
struct Choice
{
    std::size_t index;
    std::size_t added;
    std::uint64_t price;

    // Сначала отдаёт предпочтение большему охвату, затем меньшей цене.
    bool operator<(const Choice& other) const
    {
        if (added != other.added)
            return added < other.added;
        if (price != other.price)
            return price > other.price;
        return index > other.index;
    }
};

// Выбирает камеры по наибольшему приросту покрытия, обновляя оценки по мере необходимости.
void greedyCover(const CandidateResult& input, Mask missing, Best& best,
                 Clock::time_point deadline, const std::atomic_bool* cancelled)
{
    std::vector<Choice> choices;
    choices.reserve(input.candidates.size());
    for (std::size_t i = 0; i < input.candidates.size(); ++i)
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return;
        const auto& candidate = input.candidates[i];
        const auto added = gain(missing, candidate.coverage);
        if (added != 0)
            choices.push_back({i, added, candidate.placement.model.priceKopecks});
    }

    std::priority_queue<Choice> queue(std::less<Choice>{}, std::move(choices));
    std::vector<std::size_t> selected;
    Sum cost;
    while (!queue.empty())
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return;

        auto choice = queue.top();
        queue.pop();
        const auto& coverage = input.candidates[choice.index].coverage;
        const auto added = gain(missing, coverage);
        if (added == 0)
            continue;
        if (added != choice.added)
        {
            choice.added = added;
            queue.push(choice);
            continue;
        }

        selected.push_back(choice.index);
        cost = cost.plus(choice.price);
        removeCovered(missing, coverage);
        if (emptyMask(missing))
        {
            Best greedy{cost, true, std::move(selected)};
            removeRedundant(input, greedy);
            improve(best, greedy.cost, greedy.indices);
            return;
        }
    }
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

// Перебирает покрытия с отсечением ветвей, которые не могут сократить комплект или уменьшить цену при равном числе камер.
bool exactCover(const CandidateResult& input, const Mask& required, Best& best,
                Clock::time_point deadline, const std::atomic_bool* cancelled)
{
    if (isCancelled(cancelled) || Clock::now() >= deadline)
        return false;
    std::vector<Choice> order;
    order.reserve(input.candidates.size());
    for (std::size_t i = 0; i < input.candidates.size(); ++i)
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return false;
        const auto& candidate = input.candidates[i];
        order.push_back({i, gain(required, candidate.coverage), candidate.placement.model.priceKopecks});
    }
    std::sort(order.rbegin(), order.rend());

    std::vector<std::size_t> byGain;
    byGain.reserve(order.size());
    for (const auto& item : order)
        byGain.push_back(item.index);

    const auto maximumGain = order.front().added;
    const auto price = [&](std::size_t i) { return input.candidates[i].placement.model.priceKopecks; };

    std::vector<std::vector<std::size_t>> choices(input.samples.size());
    if (!indexCoverage(input, byGain, choices, deadline, cancelled))
        return false;

    std::vector<std::size_t> byCount(choices.size());
    std::iota(byCount.begin(), byCount.end(), std::size_t{0});

    std::stable_sort(byCount.begin(), byCount.end(), [&](auto a, auto b) {
        return choices[a].size() < choices[b].size();
    });

    std::vector<Frame> stack{{required, {}, nextSample(required, byCount), 0}};
    std::vector<std::size_t> selected;
    while (!stack.empty())
    {
        if (isCancelled(cancelled) || Clock::now() >= deadline)
            return false;

        auto& frame = stack.back();
        const auto& candidates = choices[frame.sample];
        if (frame.next == candidates.size() ||
            (best.found && (selected.size() >= best.indices.size() ||
                            (selected.size() + 1 == best.indices.size() && !(frame.cost < best.cost)))))
        {
            stack.pop_back();
            if (!selected.empty())
                selected.pop_back();
            continue;
        }

        const auto i = candidates[frame.next++];
        const auto cost = frame.cost.plus(price(i));
        if (best.found && selected.size() + 1 == best.indices.size() && !(cost < best.cost))
            continue;

        auto missing = frame.missing;
        removeCovered(missing, input.candidates[i].coverage);
        const auto sample = nextSample(missing, byCount);
        if (sample == byCount.size())
        {
            selected.push_back(i);
            improve(best, cost, selected);
            selected.pop_back();
            continue;
        }

        if (best.found)
        {
            const auto remaining = gain(missing, missing);
            const auto minimumExtra = 1 + (remaining - 1) / maximumGain;
            const auto slots = best.indices.size() - selected.size() - 1;
            if (minimumExtra > slots || (minimumExtra == slots && !(cost < best.cost)))
                continue;
        }

        selected.push_back(i);
        stack.push_back({std::move(missing), cost, sample, 0});
    }
    return true;
}

// Формирует внешний результат из индексов выбранных установок.
OptimizationResult makeResult(const CandidateResult& input, const Best& best, OptimizationStatus status)
{
    OptimizationResult result;
    result.status = status;
    result.totalPriceKopecks = best.cost.low;
    result.placements.reserve(best.indices.size());
    for (auto index : best.indices)
        result.placements.push_back(input.candidates[index].placement);
    return result;
}
}

// Ищет самый компактный комплект и сравнивает равные по размеру комплекты по цене.
OptimizationResult CameraOptimizer::solve(const CandidateResult& input,
                                          const OptimizationOptions& options,
                                          const std::atomic_bool* cancelled)
{
    if (isCancelled(cancelled) || input.status == CandidateStatus::Cancelled)
        return makeResult(input, {}, OptimizationStatus::Cancelled);
    if (input.status == CandidateStatus::SampleLimitReached)
        return makeResult(input, {}, OptimizationStatus::SampleLimitReached);
    if (input.status == CandidateStatus::LimitReached)
        return makeResult(input, {}, OptimizationStatus::TimedOut);
    if (input.status != CandidateStatus::Completed || options.timeLimit.count() < 0)
        return {};

    const auto start = Clock::now();
    const auto maxDelay = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::time_point::max() - start);
    const auto limit = std::min(options.timeLimit, maxDelay);
    const auto deadline = start + limit;
    auto required = fullMask(input.samples.size());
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

    std::vector<CoverageSample> uncovered;
    for (std::size_t i = 0; i < input.samples.size(); ++i)
        if (missing[i / 64] & (std::uint64_t{1} << (i % 64)))
            uncovered.push_back(input.samples[i]);

    removeCovered(required, missing);
    if (emptyMask(required))
    {
        auto result = makeResult(input, {}, uncovered.empty() ? OptimizationStatus::Optimal
                                                              : OptimizationStatus::Infeasible);
        result.uncoveredSamples = std::move(uncovered);
        return result;
    }

    Best best;
    const auto afterValidation = Clock::now();
    const auto remainingTime = deadline - afterValidation;
    firstCover(input, required, best, afterValidation + remainingTime / 8, cancelled);
    if (isCancelled(cancelled))
        return makeResult(input, {}, OptimizationStatus::Cancelled);
    removeRedundant(input, best);
    greedyCover(input, required, best, afterValidation + (remainingTime / 3) * 2, cancelled);
    if (isCancelled(cancelled))
        return makeResult(input, {}, OptimizationStatus::Cancelled);

    const bool proved = (best.found && best.indices.size() == 1 && best.cost < Sum{1, 0}) ||
                        exactCover(input, required, best, deadline, cancelled);
    if (isCancelled(cancelled))
        return makeResult(input, {}, OptimizationStatus::Cancelled);
    if (best.found)
    {
        if (best.cost.high != 0)
            return makeResult(input, {}, proved ? OptimizationStatus::CostOverflow : OptimizationStatus::TimedOut);
        auto result = makeResult(input, best, proved ? OptimizationStatus::Optimal : OptimizationStatus::Feasible);
        result.uncoveredSamples = std::move(uncovered);
        return result;
    }
    return makeResult(input, {}, proved ? OptimizationStatus::CostOverflow : OptimizationStatus::TimedOut);
}
