// Measures repeated 2-opt Optimization for growing input sizes and writes one CSV row per run.
//
// Each run builds the algorithm (preprocessing included in the time) and applies best
// moves until the tour is 2-optimal or --max-moves is reached. All algorithms of one
// (size, iteration) pair get the same instance and start tour.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <malloc.h>
#include <map>
#include <new>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "algorithm/naive_two_opt.hpp"
#include "algorithm/repeated_two_opt.hpp"
#include "data_structure/b_tree_sequence.hpp"
#include "data_structure/red_black_sequence.hpp"
#include "data_structure/treap_sequence.hpp"
#include "data_structure/two_level_list_sequence.hpp"
#include "twoopt/util/generators.hpp"

using namespace twoopt;

namespace {

constexpr const char* kUsage =
    "usage: benchmark [options]\n"
    "  --algorithms <list>   comma-separated: treap,redblack,twolevel,btree,naive (default treap,naive)\n"
    "  --min-size <n>        smallest input size                     (default = --step)\n"
    "  --max-size <n>        largest input size                      (default 1000)\n"
    "  --step <n>            size increment                          (default 100)\n"
    "  --iterations <k>      measured runs per size and algorithm    (default 5)\n"
    "  --warmup <k>          unmeasured runs before each size        (default 0)\n"
    "  --instance <kind>     uniform|metric|euclidean|clustered|circle|grid (default euclidean)\n"
    "  --clusters <c>        clusters for --instance clustered       (default 5)\n"
    "  --tour <kind>         random|identity start tour              (default random)\n"
    "  --seed <s>            base seed; run i of size n uses a seed derived from (s, n, i) (default 1)\n"
    "  --max-moves <m>       stop each run after m moves, 0 = until 2-optimal (default 0)\n"
    "  --time-limit <sec>    drop an algorithm for larger sizes once one run took longer, 0 = never (default 0)\n"
    "  --output <file>       CSV file (default stdout); progress and summary go to stderr\n";

struct Options {
  std::vector<std::string> algorithms = {"treap", "naive"};
  int minSize = 0;
  int maxSize = 1000;
  int step = 100;
  int iterations = 5;
  int warmup = 0;
  std::string instance = "euclidean";
  int clusters = 5;
  std::string tour = "random";
  std::uint64_t seed = 1;
  long long maxMoves = 0;
  double timeLimit = 0;
  std::string output;
};

std::vector<std::string> splitList(const std::string& text) {
  std::vector<std::string> parts;
  std::stringstream stream(text);
  for (std::string part; std::getline(stream, part, ',');)
    if (!part.empty()) parts.push_back(part);
  return parts;
}

Options parse(const std::vector<std::string>& args) {
  Options o;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& name = args[i];
    if (name == "--help" || name == "-h") {
      std::cout << kUsage;
      std::exit(0);
    }
    if (++i == args.size()) throw std::invalid_argument("missing value for " + name);
    const std::string& value = args[i];
    if (name == "--algorithms") o.algorithms = splitList(value);
    else if (name == "--min-size") o.minSize = std::stoi(value);
    else if (name == "--max-size") o.maxSize = std::stoi(value);
    else if (name == "--step") o.step = std::stoi(value);
    else if (name == "--iterations") o.iterations = std::stoi(value);
    else if (name == "--warmup") o.warmup = std::stoi(value);
    else if (name == "--instance") o.instance = value;
    else if (name == "--clusters") o.clusters = std::stoi(value);
    else if (name == "--tour") o.tour = value;
    else if (name == "--seed") o.seed = std::stoull(value);
    else if (name == "--max-moves") o.maxMoves = std::stoll(value);
    else if (name == "--time-limit") o.timeLimit = std::stod(value);
    else if (name == "--output") o.output = value;
    else throw std::invalid_argument("unknown option: " + name);
  }
  if (o.minSize == 0) o.minSize = o.step;
  if (o.step < 1 || o.minSize < 5 || o.maxSize < o.minSize || o.iterations < 1 || o.warmup < 0 || o.maxMoves < 0)
    throw std::invalid_argument("invalid sizes or counts (need step >= 1, 5 <= min-size <= max-size, iterations >= 1)");
  if (o.algorithms.empty()) throw std::invalid_argument("no algorithm given");
  for (const auto& a : o.algorithms)
    if (a != "treap" && a != "redblack" && a != "twolevel" && a != "btree" && a != "naive") throw std::invalid_argument("unknown algorithm: " + a);
  if (o.tour != "random" && o.tour != "identity") throw std::invalid_argument("unknown tour kind: " + o.tour);
  return o;
}

Instance makeInstance(const Options& o, int n, std::uint64_t seed) {
  constexpr Weight kMaxWeight = 1000;
  if (o.instance == "uniform") return uniformRandomInstance(n, kMaxWeight, seed);
  if (o.instance == "metric") return randomMetricInstance(n, kMaxWeight, seed);
  if (o.instance == "euclidean") return euclideanInstance(uniformPoints(n, seed));
  if (o.instance == "clustered") return euclideanInstance(clusteredPoints(n, o.clusters, seed));
  if (o.instance == "circle") return euclideanInstance(circlePoints(n));
  if (o.instance == "grid") return euclideanInstance(gridPoints(n));
  throw std::invalid_argument("unknown instance kind: " + o.instance);
}

std::uint64_t runSeed(std::uint64_t base, int n, int iteration) {
  // splitmix-style mixing so that neighbouring (n, iteration) pairs get unrelated seeds
  std::uint64_t z = base ^ (static_cast<std::uint64_t>(n) << 32) ^ static_cast<std::uint64_t>(iteration);
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}

// Live heap bytes, counted by the replaced operator new/delete below. Unlike the resident set
// size, this is not lowered by memory that the previous run freed and malloc kept for reuse,
// nor by pages that were swapped out.
std::size_t liveBytes = 0;
std::size_t peakBytes = 0;

double toMiB(std::size_t bytes) { return static_cast<double>(bytes) / (1024.0 * 1024.0); }

struct Result {
  long long moves = 0;
  Weight initialLength = 0;
  Weight finalLength = 0;
  double seconds = 0;       // build and all moves
  double buildSeconds = 0;  // constructor only (preprocessing)
  double memoryMiB = 0;  // peak heap memory of the algorithm object during the run
  bool reachedOptimum = false;
};

template <class Algorithm>
Result measure(const Instance& instance, const Tour& start, long long maxMoves) {
  Result r;
  r.initialLength = start.length(instance);
  const std::size_t before = liveBytes;
  peakBytes = liveBytes;
  const auto t0 = std::chrono::steady_clock::now();
  Algorithm algorithm(instance, start);
  r.buildSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  r.reachedOptimum = true;
  while (const auto move = algorithm.bestMove()) {
    if (maxMoves > 0 && r.moves == maxMoves) {
      r.reachedOptimum = false;
      break;
    }
    algorithm.apply(*move);
    ++r.moves;
  }
  const auto t1 = std::chrono::steady_clock::now();
  r.seconds = std::chrono::duration<double>(t1 - t0).count();
  r.memoryMiB = toMiB(peakBytes - before);
  r.finalLength = algorithm.tour().length(instance);
  return r;
}

Result run(const std::string& algorithm, const Instance& instance, const Tour& start, long long maxMoves) {
  if (algorithm == "treap") return measure<RepeatedTwoOpt<TreapSequence>>(instance, start, maxMoves);
  if (algorithm == "redblack") return measure<RepeatedTwoOpt<RedBlackSequence>>(instance, start, maxMoves);
  if (algorithm == "btree") return measure<RepeatedTwoOpt<BTreeSequence>>(instance, start, maxMoves);
  if (algorithm == "twolevel") return measure<RepeatedTwoOpt<TwoLevelListSequence>>(instance, start, maxMoves);
  return measure<NaiveTwoOpt>(instance, start, maxMoves);
}

double median(std::vector<double> values) {
  std::sort(values.begin(), values.end());
  const std::size_t m = values.size() / 2;
  return values.size() % 2 ? values[m] : (values[m - 1] + values[m]) / 2;
}

}  // namespace

// Counting allocator for the memory column. The library's other operator new/delete forms
// (array, nothrow) forward to these.
void* operator new(std::size_t size) {
  void* p = std::malloc(size == 0 ? 1 : size);
  if (!p) throw std::bad_alloc();
  liveBytes += malloc_usable_size(p);
  peakBytes = std::max(peakBytes, liveBytes);
  return p;
}

void operator delete(void* p) noexcept {
  if (!p) return;
  liveBytes -= malloc_usable_size(p);
  std::free(p);
}

void operator delete(void* p, std::size_t) noexcept { ::operator delete(p); }

int main(int argc, char** argv) {
  try {
    const Options o = parse(std::vector<std::string>(argv + 1, argv + argc));
    std::ofstream file;
    if (!o.output.empty()) {
      file.open(o.output);
      if (!file) throw std::runtime_error("cannot open " + o.output);
    }
    std::ostream& csv = o.output.empty() ? std::cout : file;

    csv << "# benchmark";
    for (int i = 1; i < argc; ++i) csv << ' ' << argv[i];
    csv << "\nalgorithm,instance,tour,n,iteration,seed,moves,reached_optimum,initial_length,final_length,"
           "time_s,time_per_move_ms,memory_mib,build_s,move_ms\n";
    csv << std::setprecision(6);

    std::vector<std::string> active = o.algorithms;
    std::cerr << std::fixed << std::setprecision(3);
    std::cerr << "n       algorithm  median_ms median_moves  median_ms/move  median_build_ms  median_move_ms\n";

    for (int n = o.minSize; n <= o.maxSize && !active.empty(); n += o.step) {
      std::map<std::string, std::vector<double>> times, moves, perMove, builds, moveOnly;
      std::vector<std::string> tooSlow;

      for (int iteration = -o.warmup; iteration < o.iterations; ++iteration) {
        const bool measured = iteration >= 0;
        const std::uint64_t seed = runSeed(o.seed, n, iteration);
        const Instance instance = makeInstance(o, n, seed);
        const Tour start(o.tour == "random" ? randomOrder(n, seed) : identityOrder(n));

        Weight reference = -1;
        for (const auto& algorithm : active) {
          const Result r = run(algorithm, instance, start, o.maxMoves);
          if (!measured) continue;
          if (reference < 0) reference = r.finalLength;
          else if (r.finalLength != reference)
            std::cerr << "warning: n=" << n << " iteration=" << iteration << ": " << algorithm
                      << " ends with length " << r.finalLength << ", expected " << reference << '\n';
          const double msPerMove = r.moves > 0 ? 1000.0 * r.seconds / static_cast<double>(r.moves) : 0;
          // Per move without preprocessing; with --max-moves the build would otherwise dominate.
          const double moveMs =
              r.moves > 0 ? 1000.0 * (r.seconds - r.buildSeconds) / static_cast<double>(r.moves) : 0;
          csv << algorithm << ',' << o.instance << ',' << o.tour << ',' << n << ',' << iteration << ',' << seed
              << ',' << r.moves << ',' << r.reachedOptimum << ',' << r.initialLength << ',' << r.finalLength << ','
              << r.seconds << ',' << msPerMove << ',' << r.memoryMiB << ',' << r.buildSeconds << ',' << moveMs << '\n';
          csv.flush();
          times[algorithm].push_back(r.seconds);
          moves[algorithm].push_back(static_cast<double>(r.moves));
          perMove[algorithm].push_back(msPerMove);
          builds[algorithm].push_back(1000.0 * r.buildSeconds);
          moveOnly[algorithm].push_back(moveMs);
          if (o.timeLimit > 0 && r.seconds > o.timeLimit &&
              std::find(tooSlow.begin(), tooSlow.end(), algorithm) == tooSlow.end())
            tooSlow.push_back(algorithm);
        }
      }

      for (const auto& algorithm : active)
        std::cerr << std::left << std::setw(8) << n << std::setw(11) << algorithm << std::right << std::setw(8)
                  << 1000 * median(times[algorithm]) << std::setw(14) << median(moves[algorithm]) << std::setw(16)
                  << median(perMove[algorithm]) << std::setw(17) << median(builds[algorithm]) << std::setw(16)
                  << median(moveOnly[algorithm]) << '\n';
      for (const auto& algorithm : tooSlow) {
        std::cerr << "note: " << algorithm << " exceeded the time limit at n=" << n << ", skipping larger sizes\n";
        std::erase(active, algorithm);
      }
    }
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << '\n' << kUsage;
    return 1;
  }
}
