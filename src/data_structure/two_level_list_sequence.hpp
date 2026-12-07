#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "twoopt/data_structure/edge_sequence.hpp"
#include "twoopt/util/instance.hpp"
#include "twoopt/util/types.hpp"

namespace twoopt {

// T(e) as a two-level list (Fredman, Johnson, McGeoch, Ostheimer, "Data Structures for
// Traveling Salesmen", J. Algorithms 18, 1995): P(e) is cut into segments of about
// B = √n edges. Every segment has a reversal bit and stores the minimum delta for its
// current orientation and for the reversed one, so reversing a run of whole segments
// flips bits and reverses their order in the segment list. The (at most two) segments
// that contain the removed edges are rewritten edge by edge.
//
//   applyTwoMove   O(B + n/B) = O(√n)
//   oriented       O(1)
//   best           O(1), cached after every update
//
// Segment sizes stay within [B/2, 2B]: a segment that grows beyond 2B is halved, one
// that shrinks below B/2 is merged with a neighbour (and halved again if too big).
class TwoLevelListSequence {
 public:
  void build(const Instance& instance, Edge reference, std::span<const Edge> path);
  Candidate best() const { return best_; }
  Edge oriented(EdgeId id) const;
  void applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB);

  Edge reference() const { return reference_; }

  // Segment sizes, back pointers, ranks and minima. O(n), for tests.
  bool isValid() const;

 private:
  using Index = std::int32_t;

  struct Element {
    Vertex from = 0;  // direction when the segment is not reversed
    Vertex to = 0;
    Weight delta = 0;          // this edge as from→to
    Weight deltaReversed = 0;  // this edge as to→from
    Index segment = -1;
    Index index = 0;  // position in segment.items
  };

  struct Segment {
    std::vector<EdgeId> items;
    bool reversed = false;  // items are read back to front, every edge turned around
    Candidate best;         // minimum in the current orientation
    Candidate bestReversed;
    Index rank = -1;  // position in order_, -1 if unused
  };

  void makeElement(EdgeId id, Vertex from, Vertex to);
  std::int32_t logicalIndex(EdgeId id) const;
  void readSegment(Index s, std::vector<Edge>& out) const;  // edges in current order and direction
  void assign(Index s, std::span<const Edge> edges);       // edges must be directed along P(e)
  void computeMinima(Index s);
  void flipSegment(Index s);
  Index newSegment();
  void renumber();
  void rebalance(Index s);
  void updateBest();

  const Instance* instance_ = nullptr;
  Edge reference_;
  std::int32_t target_ = 1;  // B
  std::vector<Element> elements_;
  std::vector<Segment> segments_;
  std::vector<Index> order_;  // segment ids along P(e)
  std::vector<Index> free_;   // unused segment ids
  Candidate best_;
  std::vector<Edge> first_, second_, out_, other_;  // scratch
};

static_assert(EdgeSequence<TwoLevelListSequence>);

}  // namespace twoopt
