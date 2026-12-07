#pragma once

#include <cstdint>
#include <span>
#include <tuple>
#include <vector>

#include "twoopt/data_structure/edge_sequence.hpp"
#include "twoopt/util/instance.hpp"
#include "twoopt/util/types.hpp"

namespace twoopt {

// T(e) as a red-black tree, as in the paper: worst-case O(log n) per update.
// In-order = order along P(e). Like TreapSequence, every subtree stores the minimum
// delta for its current orientation and for the reversed one, and a reversal is a lazy
// flag that swaps the two.
//
// Split and concatenation use join(L, k, R) (Tarjan; Blelloch, Ferizovic, Sun 2016):
// walk down the spine of the taller tree to a black node of the other tree's black
// height, hang the two trees below k (red), and repair red-red violations on the way
// back up. join costs O(|bh(L) - bh(R)| + 1), so split costs O(log n) in total.
//
// Unlike the paper, edges are stored in every node, not only in the leaves; node i
// holds the tour edge with id i, so no lookup table is needed.
class RedBlackSequence {
 public:
  void build(const Instance& instance, Edge reference, std::span<const Edge> path);
  Candidate best() const;
  Edge oriented(EdgeId id) const;
  void applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB);

  Edge reference() const { return reference_; }

  // Red-black properties, black heights, sizes, parents and subtree minima. O(n), for tests.
  bool isValid() const;

 private:
  using Index = std::int32_t;
  static constexpr Index kNone = -1;

  struct Node {
    Index left = kNone;
    Index right = kNone;
    Index parent = kNone;
    std::int32_t size = 1;
    std::int16_t blackHeight = 1;  // black nodes on every path down to a null, this one included
    bool red = false;
    bool reversed = false;  // subtree still to be reversed; best/bestReversed already swapped
    Vertex from = 0;
    Vertex to = 0;
    Weight delta = 0;          // this edge as from→to
    Weight deltaReversed = 0;  // this edge as to→from
    Candidate best;            // subtree minimum
    Candidate bestReversed;    // subtree minimum after reversing the subtree
  };

  void makeLeaf(Index v, Vertex from, Vertex to);  // single black node, no children
  Index buildRange(std::span<const Edge> path, int depth, int redDepth);
  void flip(Index v);
  void push(Index v);
  void pull(Index v);
  void setLeft(Index v, Index child);
  void setRight(Index v, Index child);
  Index rotateLeft(Index v);
  Index rotateRight(Index v);
  bool isRed(Index v) const { return v != kNone && nodes_[v].red; }
  int blackHeightOf(Index v) const { return v == kNone ? 0 : nodes_[v].blackHeight; }
  std::int32_t sizeOf(Index v) const { return v == kNone ? 0 : nodes_[v].size; }
  std::int32_t positionOf(Index v);

  Index join(Index left, Index middle, Index right);
  Index joinRight(Index left, Index middle, Index right);
  Index joinLeft(Index left, Index middle, Index right);
  // Splits around the node at `position`: (edges before it, that node, edges after it).
  std::tuple<Index, Index, Index> split(Index v, std::int32_t position);

  int checkSubtree(Index v, Index parent, bool& ok) const;  // returns the black height

  const Instance* instance_ = nullptr;
  Edge reference_;
  Index root_ = kNone;
  std::vector<Node> nodes_;
  std::vector<Index> scratch_;
};

static_assert(EdgeSequence<RedBlackSequence>);

}  // namespace twoopt
