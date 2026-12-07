#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "twoopt/data_structure/edge_sequence.hpp"
#include "twoopt/util/instance.hpp"
#include "twoopt/util/types.hpp"

namespace twoopt {

// T(e) as a B+-tree, laid out to touch little memory per update. The edges of P(e) sit in
// leaves of up to kLeafMax entries, stored in path order with their two deltas (one array per
// field). An inner node of up to kInnerMax children stores, next to every child pointer, the
// child's size, its minimum delta in the current orientation and in the reversed one, and a
// pending reversal bit for the child. Hence
//   - recomputing a node reads only the node itself, not its children,
//   - reversing a node (push) reverses its own arrays, swaps the two minima arrays and toggles
//     the children's bits, again without touching the children,
// and a child is read only when an operation descends into it.
//
// All leaves are on the same level; every node except the root has between Min and Max
// entries/children. Split and concatenation work like join for red-black trees: two trees
// of heights h1 > h2 are concatenated by walking down the spine of the taller one to height
// h2 + 1, merging or redistributing there, and splitting overfull nodes on the way back up.
// This costs O(B (h1 - h2 + 1)), so a split costs O(B log_B n) in total.
//
// A 2-move cuts out the piece x Y y, reverses it lazily and overwrites its first entry
// (now y) and last entry (now x) by the new edges.
//
//   applyTwoMove   O(B log_B n)
//   oriented       O(B log_B n)
//   best           O(1)
class BTreeSequence {
 public:
  void build(const Instance& instance, Edge reference, std::span<const Edge> path);
  Candidate best() const { return best_; }
  Edge oriented(EdgeId id) const;
  void applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB);

  Edge reference() const { return reference_; }

  // Equal leaf depth, node fill, parents, stored child summaries and the leaf of every edge.
  // For tests.
  bool isValid() const;

 private:
  using Index = std::int32_t;
  static constexpr Index kNone = -1;
  static constexpr int kLeafMax = 32;
  static constexpr int kLeafMin = kLeafMax / 4;
  static constexpr int kInnerMax = 16;
  static constexpr int kInnerMin = kInnerMax / 4;
  static constexpr int kSlots = kInnerMax + 1;  // one extra slot before an overflow split

  struct Entry {
    EdgeId id = 0;
    Vertex from = 0;
    Vertex to = 0;
    Weight delta = 0;          // this edge as from→to
    Weight deltaReversed = 0;  // this edge as to→from
  };

  // Size and minima of a subtree in its current orientation.
  struct Summary {
    std::int32_t size = 0;
    Candidate best;
    Candidate bestReversed;
  };

  // One child of an inner node with everything the node stores about it.
  struct Slot {
    Index child = kNone;
    std::int32_t size = 0;
    Candidate best;  // child's minima, with the slot's pending reversal already applied
    Candidate bestReversed;
    bool flip = false;  // child still has to be reversed
  };

  struct Leaf {
    Index parent = kNone;
    std::int32_t count = 0;
    bool reversed = false;  // entries are stored back to front, every edge turned around
    std::array<EdgeId, kLeafMax> id;
    std::array<Vertex, kLeafMax> from;
    std::array<Vertex, kLeafMax> to;
    std::array<Weight, kLeafMax> delta;
    std::array<Weight, kLeafMax> deltaReversed;

    Entry get(int i) const { return {id[i], from[i], to[i], delta[i], deltaReversed[i]}; }
    void set(int i, const Entry& e) {
      id[i] = e.id;
      from[i] = e.from;
      to[i] = e.to;
      delta[i] = e.delta;
      deltaReversed[i] = e.deltaReversed;
    }
  };

  struct Inner {
    Index parent = kNone;
    std::int32_t count = 0;
    std::int32_t height = 1;  // leaves have height 0
    bool reversed = false;    // children still to be reversed (order, bits and minima)
    std::array<Index, kSlots> child;
    std::array<std::int32_t, kSlots> size;
    std::array<Candidate, kSlots> best;
    std::array<Candidate, kSlots> bestReversed;
    std::array<bool, kSlots> flip;

    Slot get(int i) const { return {child[i], size[i], best[i], bestReversed[i], flip[i]}; }
  };

  // A subtree: a leaf if height == 0, otherwise an inner node.
  struct Tree {
    Index node = kNone;
    std::int32_t height = 0;
    bool empty() const { return node == kNone; }
  };

  Entry makeEntry(EdgeId id, Vertex from, Vertex to) const;
  Index newLeaf();
  Index newInner(std::int32_t height);
  void freeLeaf(Index v) { freeLeaves_.push_back(v); }
  void freeInner(Index v) { freeInners_.push_back(v); }

  Summary summarize(Tree t) const;
  std::int32_t sizeOf(Tree t) const;
  void setParent(Tree t, Index parent);
  void flip(Tree t);
  void push(Tree t);
  Tree descend(Index v, int i);
  void setSlot(Index v, int i, const Slot& slot);
  void writeChild(Index v, int i, Tree child);
  void insertChild(Index v, int i, Tree child);
  void refresh(Index v, int i);
  Tree collapse(Index v);
  void replaceEnd(Tree t, bool front, const Entry& entry);

  std::pair<Tree, Tree> split(Tree t, std::int32_t count);
  Tree concat(Tree left, Tree right);
  Index insertRight(Index v, Tree right);
  Index insertLeft(Tree left, Index v);
  Index finishInsert(Index v);
  std::pair<Index, Index> mergeEqual(Tree a, Tree b);
  void shiftSlots(Index v, int from, int to, int count);
  void shiftEntries(Index leaf, int from, int to, int count);
  void moveSlots(Index dst, int dstPos, Index src, int srcPos, int count);
  void moveEntries(Index dst, int dstPos, Index src, int srcPos, int count);

  std::int32_t positionOf(EdgeId id);
  int slotOf(Index leaf, EdgeId id) const;
  int childSlot(Index v, Index child) const;

  Summary checkSubtree(Tree t, Index parent, bool isRoot, bool flipAbove, bool& ok) const;

  const Instance* instance_ = nullptr;
  Edge reference_;
  Tree root_;
  Candidate best_;
  std::vector<Leaf> leaves_;
  std::vector<Inner> inners_;
  std::vector<Index> freeLeaves_;
  std::vector<Index> freeInners_;
  std::vector<Index> leafOf_;  // leaf holding each edge id
  std::vector<Index> scratch_;
  std::vector<std::pair<Index, int>> path_;
};

static_assert(EdgeSequence<BTreeSequence>);

}  // namespace twoopt
