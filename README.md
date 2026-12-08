# Repeated 2-opt in O(n log n) per iteration

C++20 implementation of repeated **2-opt Optimization** from

> M. de Berg, K. Buchin, B. M. P. Jansen, G. Woeginger.
> *Fine-Grained Complexity Analysis of Two Classic TSP Variants.*
> ACM Transactions on Algorithms 17(1), 2021 (Theorem 9); arXiv:1607.02725 (Theorem 7).

After O(n²) preprocessing and with O(n²) storage, every iteration finds the best
2-move on a complete graph and applies it in O(n log n) time.
A naive Θ(n²)-per-iteration search is included as a reference.

## Build and test

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Usage

```bash
build/generate instance euclidean 1000 42 > instance.txt   # uniform|metric|euclidean|clustered|circle|grid
build/generate tour random 1000 42 > tour.txt               # identity|random
build/two_opt instance.txt --tour tour.txt --algorithm treap   # or redblack, twolevel, btree, naive; --max-moves m; --print-tour
```

Benchmark (one CSV row per run; build in Release):

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release -j
build-release/benchmark --max-size 2000 --step 200 --iterations 5 --warmup 1 \
    --instance euclidean --time-limit 120 --output results.csv --trace moves.csv
build-release/benchmark --help   # all options: algorithms, min size, seed, start tour, max moves, ...
```

Preparation and moves are measured separately. `build_s` and `build_memory_mib` cover the
constructor (the O(n²) preprocessing) alone. Every `bestMove()` and `apply()` call is timed on
its own: `moves_s` is their sum, and `move_ms = search_ms + apply_ms` per move (the final
2-optimality check counts as search). `peak_memory_mib` is the peak heap use of the whole run,
`total_s = build_s + moves_s`. With `--trace`, a second CSV gets one row per move
(`move, delta, search_ms, apply_ms`), e.g. to see how the cost of a move changes during a run.
Memory is counted by a replaced `operator new`, not from the resident set size.

Plot any of these CSV files (results or trace, also from older benchmark versions; Python 3
standard library only). Every chart becomes its own SVG file:

```bash
scripts/plot_results.py results.csv moves.csv          # -> results/*.svg and moves/*.svg
scripts/plot_results.py results.csv -o figures/ --log-x --log-y --no-title
scripts/plot_results.py --help   # --metrics, --algorithms, ...
```

For LaTeX, convert with `inkscape figure.svg -o figure.pdf` (or use the `svg` package).

Instance file: `n`, then the symmetric n×n weight matrix. Tour file: `n`, then the vertices
in tour order. `#` starts a comment. Weights are integers, so all comparisons are exact.

## How it works

For every tour edge e = a→b there is one sequence T(e) over the path P(e) from b to a.
For an edge c→d on that path, the 2-move replacing a→b, c→d by a→c, b→d changes the
tour length by w(a,c) + w(b,d) − w(a,b) − w(c,d). T(e) keeps the minimum of this value,
so the best move overall is the minimum over the n sequences.

After a move, the two sequences of the removed edges are rebuilt in O(n). Every other
sequence is updated in O(log n): split off the part between the two removed edges,
reverse it lazily, insert the two new edges, and join.

## Code layout

![Files, interfaces and implementations](docs/architecture.svg)

`include/` holds only interfaces; every implementation lives in `src/`.

```
include/twoopt/                   src/
  data_structure/                   data_structure/
    edge_sequence.hpp                 treap_sequence.hpp/.cpp      T(e) as a treap with lazy reversal
                                      red_black_sequence.hpp/.cpp  red-black tree, join-based split/join
                                      two_level_list_sequence.*    Fredman et al.'s two-level list, O(√n)
                                      b_tree_sequence.hpp/.cpp     B+-tree with fat leaves, cache-friendly
  algorithm/                        algorithm/
    two_opt_algorithm.hpp             repeated_two_opt.hpp/.cpp    Theorem 7/9, templated on T(e)
                                      naive_two_opt.hpp/.cpp       Θ(n²) reference search
  util/                             util/
    tour.hpp                          tour.cpp                     tour array with stable edge ids
    instance.hpp                      instance.cpp                 weight matrix
    two_move.hpp                                                   TwoMove, its order, delta formula
    generators.hpp                    generators.cpp               instances and start tours
    types.hpp                         random.hpp, io.hpp           RNG, file parsing
apps/                                                              command-line programs
tests/                                                             checks against the naive search and rebuilt T(e)
```

### Adding another sequence implementation

Implement the four operations of `EdgeSequence` (`build`, `best`, `oriented`,
`applyTwoMove`; see `include/twoopt/data_structure/edge_sequence.hpp`). Then add one line
`template class RepeatedTwoOpt<YourSequence>;` at the end of
`src/algorithm/repeated_two_opt.cpp`, and one test call each in
`tests/test_treap_sequence.cpp` and `tests/test_repeated_two_opt.cpp`. The algorithm
itself does not change: `RepeatedTwoOpt<YourSequence>`.
A new algorithm implements `TwoOptAlgorithm` (`include/twoopt/algorithm/two_opt_algorithm.hpp`) and is
compared with `NaiveTwoOpt` in `tests/test_repeated_two_opt.cpp`.

## Differences from the paper

- The paper uses red-black trees (worst-case O(log n)); `RedBlackSequence` follows it,
  `TreapSequence` gives expected O(log n) per operation. Split and concatenation of the
  red-black tree use join(L, k, R) as in Blelloch, Ferizovic, Sun, "Just Join for Parallel
  Ordered Sets" (SPAA 2016).
- `RedBlackSequence` stores an edge in every node; the paper stores edges only in the
  leaves. Both give O(log n) depth and the same subtree minima.
- `TwoLevelListSequence` is not in the paper: the two-level doubly-linked list of Fredman,
  Johnson, McGeoch, Ostheimer (J. Algorithms 18, 1995) with per-segment minima, giving
  O(√n) per update and O(n√n) per iteration.
- `BTreeSequence` is not in the paper either: a B+-tree (leaves of up to 32 edges stored
  inline with their deltas, inner nodes of up to 16 children), O(B log_B n) per update.
  It is built to touch little memory: an inner node stores each child's size, minima and
  pending reversal bit next to the child pointer, so updating or reversing a node never
  reads its children; splits and merges move only the smaller part of a node, because every
  moved child needs its parent pointer rewritten; and a move reverses the piece from x to y
  as a whole and overwrites its two end entries, so it needs two splits instead of four.
- Each of the n² tree nodes takes about 80 bytes; n = 1500 needs about 200 MB.
