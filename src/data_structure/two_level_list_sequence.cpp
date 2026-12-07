#include "data_structure/two_level_list_sequence.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <utility>

#include "twoopt/util/two_move.hpp"

namespace twoopt {

namespace {

bool connects(const Edge& edge, Vertex u, Vertex v) {
  return (edge.from == u && edge.to == v) || (edge.from == v && edge.to == u);
}

// Appends edges[lo, hi) in order.
void appendRange(std::vector<Edge>& out, const std::vector<Edge>& edges, std::size_t lo, std::size_t hi) {
  out.insert(out.end(), edges.begin() + static_cast<std::ptrdiff_t>(lo), edges.begin() + static_cast<std::ptrdiff_t>(hi));
}

// Appends edges[lo, hi) back to front, every edge turned around.
void appendReversed(std::vector<Edge>& out, const std::vector<Edge>& edges, std::size_t lo, std::size_t hi) {
  for (std::size_t i = hi; i > lo; --i) {
    const Edge& edge = edges[i - 1];
    out.push_back({edge.id, edge.to, edge.from});
  }
}

}  // namespace

void TwoLevelListSequence::build(const Instance& instance, Edge reference, std::span<const Edge> path) {
  instance_ = &instance;
  reference_ = reference;
  elements_.assign(static_cast<std::size_t>(instance.size()), Element{});
  segments_.clear();
  order_.clear();
  free_.clear();

  const auto m = static_cast<std::int32_t>(path.size());
  target_ = std::max<std::int32_t>(1, static_cast<std::int32_t>(std::sqrt(static_cast<double>(m))));
  const std::int32_t count = m == 0 ? 0 : (m + target_ - 1) / target_;
  for (std::int32_t k = 0; k < count; ++k) {
    const std::int32_t lo = static_cast<std::int32_t>(static_cast<std::int64_t>(k) * m / count);
    const std::int32_t hi = static_cast<std::int32_t>(static_cast<std::int64_t>(k + 1) * m / count);
    const Index s = newSegment();
    for (std::int32_t i = lo; i < hi; ++i) makeElement(path[i].id, path[i].from, path[i].to);
    assign(s, path.subspan(lo, hi - lo));
    order_.push_back(s);
  }
  renumber();
  updateBest();
}

Edge TwoLevelListSequence::oriented(EdgeId id) const {
  const Element& element = elements_[id];
  return segments_[element.segment].reversed ? Edge{id, element.to, element.from}
                                             : Edge{id, element.from, element.to};
}

void TwoLevelListSequence::applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB) {
  Index sx = elements_[x].segment;
  Index sy = elements_[y].segment;
  std::int32_t ix = logicalIndex(x);
  std::int32_t iy = logicalIndex(y);
  if (std::pair(segments_[sx].rank, ix) > std::pair(segments_[sy].rank, iy)) {
    std::swap(x, y);
    std::swap(sx, sy);
    std::swap(ix, iy);
  }
  const Edge first = oriented(x);   // p→q
  const Edge second = oriented(y);  // r→s
  if (!connects(newA, first.from, second.from)) std::swap(newA, newB);
  assert(connects(newA, first.from, second.from) && connects(newB, first.to, second.to));
  newA = {newA.id, first.from, second.from};
  newB = {newB.id, first.to, second.to};

  const auto i = static_cast<std::size_t>(ix);
  const auto j = static_cast<std::size_t>(iy);
  if (sx == sy) {
    // X x Y y Z inside one segment.
    readSegment(sx, first_);
    out_.clear();
    appendRange(out_, first_, 0, i);
    out_.push_back(newA);
    appendReversed(out_, first_, i + 1, j);
    out_.push_back(newB);
    appendRange(out_, first_, j + 1, first_.size());
    makeElement(newA.id, newA.from, newA.to);
    makeElement(newB.id, newB.from, newB.to);
    assign(sx, out_);
  } else {
    // sx = A x B, sy = C y D, segments M strictly between them.
    // A (p→r) reverse(C) | reverse(M) | reverse(B) (q→s) D.
    readSegment(sx, first_);
    readSegment(sy, second_);
    out_.clear();
    appendRange(out_, first_, 0, i);
    out_.push_back(newA);
    appendReversed(out_, second_, 0, j);
    other_.clear();
    appendReversed(other_, first_, i + 1, first_.size());
    other_.push_back(newB);
    appendRange(other_, second_, j + 1, second_.size());

    const Index rx = segments_[sx].rank;
    const Index ry = segments_[sy].rank;
    std::reverse(order_.begin() + rx + 1, order_.begin() + ry);
    for (Index r = rx + 1; r < ry; ++r) flipSegment(order_[r]);
    renumber();

    makeElement(newA.id, newA.from, newA.to);
    makeElement(newB.id, newB.from, newB.to);
    assign(sx, out_);
    assign(sy, other_);
    rebalance(sx);
    if (segments_[sy].rank >= 0) rebalance(sy);
  }
  updateBest();
}

void TwoLevelListSequence::makeElement(EdgeId id, Vertex from, Vertex to) {
  const Instance& w = *instance_;
  Element& element = elements_[id];
  element.from = from;
  element.to = to;
  element.delta = twoMoveDelta(w, reference_.from, reference_.to, from, to);
  element.deltaReversed = twoMoveDelta(w, reference_.from, reference_.to, to, from);
}

std::int32_t TwoLevelListSequence::logicalIndex(EdgeId id) const {
  const Element& element = elements_[id];
  const Segment& segment = segments_[element.segment];
  return segment.reversed ? static_cast<std::int32_t>(segment.items.size()) - 1 - element.index : element.index;
}

void TwoLevelListSequence::readSegment(Index s, std::vector<Edge>& out) const {
  const Segment& segment = segments_[s];
  out.clear();
  if (segment.reversed) {
    for (auto it = segment.items.rbegin(); it != segment.items.rend(); ++it) {
      const Element& element = elements_[*it];
      out.push_back({*it, element.to, element.from});
    }
  } else {
    for (const EdgeId id : segment.items) {
      const Element& element = elements_[id];
      out.push_back({id, element.from, element.to});
    }
  }
}

void TwoLevelListSequence::assign(Index s, std::span<const Edge> edges) {
  Segment& segment = segments_[s];
  segment.items.clear();
  segment.reversed = false;
  for (const Edge& edge : edges) {
    Element& element = elements_[edge.id];
    if (element.from != edge.from) {
      std::swap(element.from, element.to);
      std::swap(element.delta, element.deltaReversed);
    }
    assert(element.from == edge.from && element.to == edge.to);
    element.segment = s;
    element.index = static_cast<Index>(segment.items.size());
    segment.items.push_back(edge.id);
  }
  computeMinima(s);
}

void TwoLevelListSequence::computeMinima(Index s) {
  Segment& segment = segments_[s];
  constexpr Candidate kInfinity{std::numeric_limits<Weight>::max(), 0};
  Candidate best = kInfinity;
  Candidate bestReversed = kInfinity;
  for (const EdgeId id : segment.items) {
    best = std::min(best, Candidate{elements_[id].delta, id});
    bestReversed = std::min(bestReversed, Candidate{elements_[id].deltaReversed, id});
  }
  segment.best = segment.reversed ? bestReversed : best;
  segment.bestReversed = segment.reversed ? best : bestReversed;
}

void TwoLevelListSequence::flipSegment(Index s) {
  Segment& segment = segments_[s];
  segment.reversed = !segment.reversed;
  std::swap(segment.best, segment.bestReversed);
}

TwoLevelListSequence::Index TwoLevelListSequence::newSegment() {
  if (!free_.empty()) {
    const Index s = free_.back();
    free_.pop_back();
    return s;
  }
  segments_.emplace_back();
  return static_cast<Index>(segments_.size()) - 1;
}

void TwoLevelListSequence::renumber() {
  for (std::size_t r = 0; r < order_.size(); ++r) segments_[order_[r]].rank = static_cast<Index>(r);
}

void TwoLevelListSequence::rebalance(Index s) {
  const auto size = [&](Index t) { return static_cast<std::int32_t>(segments_[t].items.size()); };

  if (2 * size(s) < target_ && order_.size() > 1) {
    // Merge with the next segment, or with the previous one if s is the last.
    const Index r = segments_[s].rank;
    const bool last = r + 1 == static_cast<Index>(order_.size());
    const Index neighbour = order_[last ? r - 1 : r + 1];
    readSegment(last ? neighbour : s, out_);
    readSegment(last ? s : neighbour, other_);
    out_.insert(out_.end(), other_.begin(), other_.end());
    assign(s, out_);
    order_.erase(order_.begin() + segments_[neighbour].rank);
    segments_[neighbour].items.clear();
    segments_[neighbour].rank = -1;
    free_.push_back(neighbour);
    renumber();
  }

  if (size(s) > 2 * target_) {
    readSegment(s, out_);
    const std::size_t half = out_.size() / 2;
    const Index t = newSegment();
    assign(s, std::span<const Edge>(out_).first(half));
    assign(t, std::span<const Edge>(out_).subspan(half));
    order_.insert(order_.begin() + segments_[s].rank + 1, t);
    renumber();
  }
}

void TwoLevelListSequence::updateBest() {
  best_ = {std::numeric_limits<Weight>::max(), 0};
  for (const Index s : order_) best_ = std::min(best_, segments_[s].best);
}

bool TwoLevelListSequence::isValid() const {
  constexpr Candidate kInfinity{std::numeric_limits<Weight>::max(), 0};
  Candidate overall = kInfinity;
  for (std::size_t r = 0; r < order_.size(); ++r) {
    const Index s = order_[r];
    const Segment& segment = segments_[s];
    const auto size = static_cast<std::int32_t>(segment.items.size());
    if (segment.rank != static_cast<Index>(r) || size < 1 || size > 2 * target_) return false;
    if (order_.size() > 1 && 2 * size < target_) return false;
    Candidate best = kInfinity;
    Candidate bestReversed = kInfinity;
    for (std::size_t k = 0; k < segment.items.size(); ++k) {
      const EdgeId id = segment.items[k];
      const Element& element = elements_[id];
      if (element.segment != s || element.index != static_cast<Index>(k)) return false;
      const Weight forward = segment.reversed ? element.deltaReversed : element.delta;
      const Weight backward = segment.reversed ? element.delta : element.deltaReversed;
      best = std::min(best, Candidate{forward, id});
      bestReversed = std::min(bestReversed, Candidate{backward, id});
    }
    if (!(segment.best == best) || !(segment.bestReversed == bestReversed)) return false;
    overall = std::min(overall, best);
  }
  return order_.empty() || best_ == overall;
}

}  // namespace twoopt
