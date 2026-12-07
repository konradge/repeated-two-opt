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

// T(e) as a B+-tree, meant to be cache-friendly: the edges of P(e) sit in leaves of up to
// kLeafMax entries, stored inline in path order together with their two deltas (one array
// per field, so that finding an edge in a leaf scans only the ids), and inner
// nodes hold up to kInnerMax children. Every node has a lazy reversal bit and the minimum
// delta for its current orientation and for the reversed one, as in TreapSequence.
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
//   oriented       O(B + log_B n)
//   best           O(1)
class BTreeSequence {
 public:
  void build(const Instance& instance, Edge reference, std::span<const Edge> path);
  Candidate best() const;
  Edge oriented(EdgeId id) const;
  void applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB);

  Edge reference() const { return reference_; }

  // Equal leaf depth, node fill, parents, sizes, minima and the leaf of every edge. For tests.
  bool isValid() const;

 private:
  using Index = std::int32_t;
  static constexpr Index kNone = -1;
  static constexpr int kLeafMax = 32;
  static constexpr int kLeafMin = kLeafMax / 4;
  static constexpr int kInnerMax = 16;
  static constexpr int kInnerMin = kInnerMax / 4;

  struct Entry {
    EdgeId id = 0;
    Vertex from = 0;
    Vertex to = 0;
    Weight delta = 0;          // this edge as from→to
    Weight deltaReversed = 0;  // this edge as to→from
  };

  struct Leaf {
    Index parent = kNone;
    std::int32_t count = 0;
    bool reversed = false;  // entries still to be reversed; best/bestReversed already swapped
    Candidate best;
    Candidate bestReversed;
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
    std::int32_t size = 0;    // edges below this node
    bool reversed = false;
    Candidate best;
    Candidate bestReversed;
    std::array<Index, kInnerMax + 1> children;  // one extra slot before an overflow split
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

  std::int32_t sizeOf(Tree t) const;
  void setParent(Tree t, Index parent);
  void setChild(Index v, int slot, Index child);
  void insertChild(Index v, int slot, Index child);
  void flip(Tree t);
  void push(Tree t);
  void pull(Tree t);
  Tree collapse(Index v);
  void replaceEnd(Tree t, bool front, const Entry& entry);

  std::pair<Tree, Tree> split(Tree t, std::int32_t count);
  Tree concat(Tree left, Tree right);
  Index insertRight(Index v, Tree right);
  Index insertLeft(Tree left, Index v);
  Index finishInsert(Index v);
  std::pair<Index, Index> mergeEqual(Tree a, Tree b);

  std::int32_t positionOf(EdgeId id);
  int slotOf(Index leaf, EdgeId id) const;

  int checkSubtree(Tree t, Index parent, bool isRoot, bool& ok) const;

  const Instance* instance_ = nullptr;
  Edge reference_;
  Tree root_;
  std::vector<Leaf> leaves_;
  std::vector<Inner> inners_;
  std::vector<Index> freeLeaves_;
  std::vector<Index> freeInners_;
  std::vector<Index> leafOf_;  // leaf holding each edge id
  std::vector<Index> scratch_;
};

static_assert(EdgeSequence<BTreeSequence>);

}  // namespace twoopt
