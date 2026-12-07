#include "data_structure/b_tree_sequence.hpp"

#include <algorithm>
#include <cassert>
#include <limits>

#include "twoopt/util/two_move.hpp"

namespace twoopt {

namespace {

constexpr Candidate kInfinity{std::numeric_limits<Weight>::max(), 0};

bool connects(const Edge& edge, Vertex u, Vertex v) {
  return (edge.from == u && edge.to == v) || (edge.from == v && edge.to == u);
}

// Splits `total` items into `parts` nearly equal groups; returns the start of group i.
std::size_t groupStart(std::size_t i, std::size_t total, std::size_t parts) { return i * total / parts; }

}  // namespace

void BTreeSequence::build(const Instance& instance, Edge reference, std::span<const Edge> path) {
  instance_ = &instance;
  reference_ = reference;
  leaves_.clear();
  inners_.clear();
  freeLeaves_.clear();
  freeInners_.clear();
  leafOf_.assign(static_cast<std::size_t>(instance.size()), kNone);
  root_ = {};
  if (path.empty()) return;

  // Nodes about 3/4 full, so that the first updates rarely split or merge.
  std::vector<Index> level;
  const std::size_t leafCount = (path.size() + kLeafMax * 3 / 4 - 1) / (kLeafMax * 3 / 4);
  // Room for leaves created by later splits, so that the pool rarely doubles its capacity.
  leaves_.reserve(leafCount + leafCount / 2 + 1);
  for (std::size_t i = 0; i < leafCount; ++i) {
    const Index v = newLeaf();
    Leaf& leaf = leaves_[v];
    for (std::size_t k = groupStart(i, path.size(), leafCount); k < groupStart(i + 1, path.size(), leafCount); ++k) {
      leaf.set(leaf.count++, makeEntry(path[k].id, path[k].from, path[k].to));
      leafOf_[path[k].id] = v;
    }
    pull({v, 0});
    level.push_back(v);
  }
  std::int32_t height = 0;
  std::vector<Index> next;
  while (level.size() > 1) {
    ++height;
    next.clear();
    const std::size_t count = (level.size() + kInnerMax * 3 / 4 - 1) / (kInnerMax * 3 / 4);
    for (std::size_t i = 0; i < count; ++i) {
      const Index v = newInner(height);
      for (std::size_t k = groupStart(i, level.size(), count); k < groupStart(i + 1, level.size(), count); ++k) {
        setChild(v, inners_[v].count++, level[k]);
      }
      pull({v, height});
      next.push_back(v);
    }
    std::swap(level, next);
  }
  root_ = {level.front(), height};
  setParent(root_, kNone);
}

Candidate BTreeSequence::best() const {
  assert(!root_.empty());
  return root_.height == 0 ? leaves_[root_.node].best : inners_[root_.node].best;
}

Edge BTreeSequence::oriented(EdgeId id) const {
  const Index leaf = leafOf_[id];
  bool reversed = leaves_[leaf].reversed;
  for (Index u = leaves_[leaf].parent; u != kNone; u = inners_[u].parent) reversed ^= inners_[u].reversed;
  const Entry entry = leaves_[leaf].get(slotOf(leaf, id));
  return reversed ? Edge{id, entry.to, entry.from} : Edge{id, entry.from, entry.to};
}

void BTreeSequence::applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB) {
  std::int32_t px = positionOf(x);
  std::int32_t py = positionOf(y);
  if (px > py) {
    std::swap(x, y);
    std::swap(px, py);
  }
  const Edge first = oriented(x);   // p→q
  const Edge second = oriented(y);  // r→s
  if (!connects(newA, first.from, second.from)) std::swap(newA, newB);
  assert(connects(newA, first.from, second.from) && connects(newB, first.to, second.to));

  // X x Y y Z: reverse the whole piece x Y y, which then starts with y and ends with x,
  // and overwrite those two by the new edges. Two splits instead of four.
  const auto [before, rest] = split(root_, px);
  const auto [piece, after] = split(rest, py - px + 1);
  flip(piece);
  replaceEnd(piece, true, makeEntry(newA.id, first.from, second.from));
  replaceEnd(piece, false, makeEntry(newB.id, first.to, second.to));

  root_ = concat(concat(before, piece), after);
  setParent(root_, kNone);
}

// Overwrites the first (front) or last entry of t and updates the minima on the path.
void BTreeSequence::replaceEnd(Tree t, bool front, const Entry& entry) {
  scratch_.clear();
  while (t.height > 0) {
    push(t);
    scratch_.push_back(t.node);
    const Inner& inner = inners_[t.node];
    t = {inner.children[front ? 0 : inner.count - 1], t.height - 1};
  }
  push(t);
  Leaf& leaf = leaves_[t.node];
  leaf.set(front ? 0 : leaf.count - 1, entry);
  leafOf_[entry.id] = t.node;
  pull(t);
  for (auto it = scratch_.rbegin(); it != scratch_.rend(); ++it) pull({*it, inners_[*it].height});
}

BTreeSequence::Entry BTreeSequence::makeEntry(EdgeId id, Vertex from, Vertex to) const {
  const Instance& w = *instance_;
  return {id, from, to, twoMoveDelta(w, reference_.from, reference_.to, from, to),
          twoMoveDelta(w, reference_.from, reference_.to, to, from)};
}

BTreeSequence::Index BTreeSequence::newLeaf() {
  if (!freeLeaves_.empty()) {
    const Index v = freeLeaves_.back();
    freeLeaves_.pop_back();
    Leaf& leaf = leaves_[v];
    leaf.parent = kNone;
    leaf.count = 0;
    leaf.reversed = false;
    return v;
  }
  leaves_.emplace_back();
  return static_cast<Index>(leaves_.size()) - 1;
}

BTreeSequence::Index BTreeSequence::newInner(std::int32_t height) {
  Index v;
  if (!freeInners_.empty()) {
    v = freeInners_.back();
    freeInners_.pop_back();
  } else {
    inners_.emplace_back();
    v = static_cast<Index>(inners_.size()) - 1;
  }
  Inner& inner = inners_[v];
  inner.parent = kNone;
  inner.count = 0;
  inner.height = height;
  inner.size = 0;
  inner.reversed = false;
  return v;
}

std::int32_t BTreeSequence::sizeOf(Tree t) const {
  if (t.empty()) return 0;
  return t.height == 0 ? leaves_[t.node].count : inners_[t.node].size;
}

void BTreeSequence::setParent(Tree t, Index parent) {
  if (t.empty()) return;
  if (t.height == 0) leaves_[t.node].parent = parent;
  else inners_[t.node].parent = parent;
}

void BTreeSequence::setChild(Index v, int slot, Index child) {
  inners_[v].children[slot] = child;
  setParent({child, inners_[v].height - 1}, v);
}

void BTreeSequence::insertChild(Index v, int slot, Index child) {
  Inner& inner = inners_[v];
  for (int i = inner.count; i > slot; --i) inner.children[i] = inner.children[i - 1];
  ++inner.count;
  setChild(v, slot, child);
}

void BTreeSequence::flip(Tree t) {
  if (t.empty()) return;
  if (t.height == 0) {
    Leaf& leaf = leaves_[t.node];
    leaf.reversed = !leaf.reversed;
    std::swap(leaf.best, leaf.bestReversed);
  } else {
    Inner& inner = inners_[t.node];
    inner.reversed = !inner.reversed;
    std::swap(inner.best, inner.bestReversed);
  }
}

void BTreeSequence::push(Tree t) {
  if (t.height == 0) {
    Leaf& leaf = leaves_[t.node];
    if (!leaf.reversed) return;
    const int n = leaf.count;
    std::reverse(leaf.id.begin(), leaf.id.begin() + n);
    // Reversing the order and turning every edge around: from/to and the deltas trade places.
    std::reverse(leaf.from.begin(), leaf.from.begin() + n);
    std::reverse(leaf.to.begin(), leaf.to.begin() + n);
    std::swap_ranges(leaf.from.begin(), leaf.from.begin() + n, leaf.to.begin());
    std::reverse(leaf.delta.begin(), leaf.delta.begin() + n);
    std::reverse(leaf.deltaReversed.begin(), leaf.deltaReversed.begin() + n);
    std::swap_ranges(leaf.delta.begin(), leaf.delta.begin() + n, leaf.deltaReversed.begin());
    leaf.reversed = false;
  } else {
    Inner& inner = inners_[t.node];
    if (!inner.reversed) return;
    std::reverse(inner.children.begin(), inner.children.begin() + inner.count);
    for (int i = 0; i < inner.count; ++i) flip({inner.children[i], inner.height - 1});
    inner.reversed = false;
  }
}

// Recomputes size and minima from the entries or children. t must be pushed.
void BTreeSequence::pull(Tree t) {
  if (t.height == 0) {
    Leaf& leaf = leaves_[t.node];
    Candidate best = kInfinity;
    Candidate bestReversed = kInfinity;
    for (int i = 0; i < leaf.count; ++i) {
      best = std::min(best, Candidate{leaf.delta[i], leaf.id[i]});
      bestReversed = std::min(bestReversed, Candidate{leaf.deltaReversed[i], leaf.id[i]});
    }
    leaf.best = best;
    leaf.bestReversed = bestReversed;
    return;
  }
  Inner& inner = inners_[t.node];
  inner.size = 0;
  inner.best = kInfinity;
  inner.bestReversed = kInfinity;
  for (int i = 0; i < inner.count; ++i) {
    const Index c = inner.children[i];
    if (inner.height == 1) {
      const Leaf& child = leaves_[c];
      inner.size += child.count;
      inner.best = std::min(inner.best, child.best);
      inner.bestReversed = std::min(inner.bestReversed, child.bestReversed);
    } else {
      const Inner& child = inners_[c];
      inner.size += child.size;
      inner.best = std::min(inner.best, child.best);
      inner.bestReversed = std::min(inner.bestReversed, child.bestReversed);
    }
  }
}

// Turns an inner node whose children were changed into a tree root: empty if it has no
// children, its only child if it has one.
BTreeSequence::Tree BTreeSequence::collapse(Index v) {
  const std::int32_t height = inners_[v].height;
  if (inners_[v].count == 0) {
    freeInner(v);
    return {};
  }
  if (inners_[v].count == 1) {
    const Tree child{inners_[v].children[0], height - 1};
    freeInner(v);
    setParent(child, kNone);
    return child;
  }
  pull({v, height});
  return {v, height};
}

// (first `count` edges, the rest). Roots may be underfull and have stale parents.
std::pair<BTreeSequence::Tree, BTreeSequence::Tree> BTreeSequence::split(Tree t, std::int32_t count) {
  if (t.empty() || count <= 0) return {{}, t};
  if (count >= sizeOf(t)) return {t, {}};
  push(t);

  if (t.height == 0) {
    const Index w = newLeaf();
    Leaf& a = leaves_[t.node];
    Leaf& b = leaves_[w];
    for (int i = count; i < a.count; ++i) {
      b.set(b.count++, a.get(i));
      leafOf_[a.id[i]] = w;
    }
    a.count = count;
    pull(t);
    pull({w, 0});
    return {t, {w, 0}};
  }

  const Index v = t.node;
  const std::int32_t height = t.height;
  int c = 0;
  std::int32_t before = 0;
  for (;; ++c) {
    const std::int32_t size = sizeOf({inners_[v].children[c], height - 1});
    if (count < before + size) break;
    before += size;
  }
  const Index child = inners_[v].children[c];
  const Index w = newInner(height);
  const int firstRight = count == before ? c : c + 1;  // children moved to w
  for (int i = firstRight; i < inners_[v].count; ++i) setChild(w, inners_[w].count++, inners_[v].children[i]);
  inners_[v].count = c;
  if (count == before) return {collapse(v), collapse(w)};

  const auto [childLeft, childRight] = split({child, height - 1}, count - before);
  const Tree left = concat(collapse(v), childLeft);
  const Tree right = concat(childRight, collapse(w));
  return {left, right};
}

// Concatenation of two trees; the result's root may have a stale parent.
BTreeSequence::Tree BTreeSequence::concat(Tree left, Tree right) {
  if (left.empty()) return right;
  if (right.empty()) return left;
  Index a = left.node;
  Index b = kNone;
  std::int32_t height = left.height;
  if (left.height == right.height) {
    std::tie(a, b) = mergeEqual(left, right);
  } else if (left.height > right.height) {
    b = insertRight(left.node, right);
  } else {
    a = right.node;
    height = right.height;
    b = insertLeft(left, right.node);
  }
  if (b == kNone) return {a, height};
  const Index root = newInner(height + 1);
  setChild(root, 0, a);
  setChild(root, 1, b);
  inners_[root].count = 2;
  pull({root, height + 1});
  return {root, height + 1};
}

// Adds `right` (lower than v) at the right end of v's subtree. Returns a new right sibling
// of v if v overflowed, else kNone.
BTreeSequence::Index BTreeSequence::insertRight(Index v, Tree right) {
  const std::int32_t height = inners_[v].height;
  push({v, height});
  const int last = inners_[v].count - 1;
  const Tree child{inners_[v].children[last], height - 1};
  if (child.height == right.height) {
    const auto [a, b] = mergeEqual(child, right);
    setChild(v, last, a);
    if (b != kNone) insertChild(v, last + 1, b);
  } else if (const Index extra = insertRight(child.node, right); extra != kNone) {
    insertChild(v, last + 1, extra);
  }
  return finishInsert(v);
}

// Adds `left` (lower than v) at the left end of v's subtree. Returns a new right sibling
// of v if v overflowed, else kNone.
BTreeSequence::Index BTreeSequence::insertLeft(Tree left, Index v) {
  const std::int32_t height = inners_[v].height;
  push({v, height});
  const Tree child{inners_[v].children[0], height - 1};
  if (child.height == left.height) {
    const auto [a, b] = mergeEqual(left, child);
    setChild(v, 0, a);
    if (b != kNone) insertChild(v, 1, b);
  } else if (const Index extra = insertLeft(left, child.node); extra != kNone) {
    insertChild(v, 1, extra);
  }
  return finishInsert(v);
}

BTreeSequence::Index BTreeSequence::finishInsert(Index v) {
  const std::int32_t height = inners_[v].height;
  if (inners_[v].count <= kInnerMax) {
    pull({v, height});
    return kNone;
  }
  const Index w = newInner(height);
  const int half = inners_[v].count / 2;
  for (int i = half; i < inners_[v].count; ++i) setChild(w, inners_[w].count++, inners_[v].children[i]);
  inners_[v].count = half;
  pull({v, height});
  pull({w, height});
  return w;
}

// a followed by b, both of the same height: merged into a if everything fits, else spread
// evenly over a and b (so both are at least half full). Returns (a, b or kNone).
std::pair<BTreeSequence::Index, BTreeSequence::Index> BTreeSequence::mergeEqual(Tree a, Tree b) {
  push(a);
  push(b);
  if (a.height == 0) {
    Leaf& left = leaves_[a.node];
    Leaf& right = leaves_[b.node];
    const int total = left.count + right.count;
    if (total <= kLeafMax) {
      for (int i = 0; i < right.count; ++i) {
        left.set(left.count++, right.get(i));
        leafOf_[right.id[i]] = a.node;
      }
      freeLeaf(b.node);
      pull(a);
      return {a.node, kNone};
    }
    std::array<Entry, 2 * kLeafMax> all;
    for (int i = 0; i < left.count; ++i) all[i] = left.get(i);
    for (int i = 0; i < right.count; ++i) all[left.count + i] = right.get(i);
    const int half = total / 2;
    left.count = half;
    right.count = total - half;
    for (int i = 0; i < half; ++i) left.set(i, all[i]);
    for (int i = half; i < total; ++i) right.set(i - half, all[i]);
    for (int i = 0; i < right.count; ++i) leafOf_[right.id[i]] = b.node;
    for (int i = 0; i < left.count; ++i) leafOf_[left.id[i]] = a.node;
    pull(a);
    pull(b);
    return {a.node, b.node};
  }

  const int total = inners_[a.node].count + inners_[b.node].count;
  std::array<Index, 2 * (kInnerMax + 1)> all;
  std::copy_n(inners_[a.node].children.begin(), inners_[a.node].count, all.begin());
  std::copy_n(inners_[b.node].children.begin(), inners_[b.node].count, all.begin() + inners_[a.node].count);
  const int half = total <= kInnerMax ? total : total / 2;
  inners_[a.node].count = half;
  inners_[b.node].count = total - half;
  for (int i = 0; i < half; ++i) setChild(a.node, i, all[i]);
  for (int i = half; i < total; ++i) setChild(b.node, i - half, all[i]);
  pull(a);
  if (total <= kInnerMax) {
    freeInner(b.node);
    return {a.node, kNone};
  }
  pull(b);
  return {a.node, b.node};
}

std::int32_t BTreeSequence::positionOf(EdgeId id) {
  // Push pending reversals top-down so that the order of children on the path is final.
  const Index leaf = leafOf_[id];
  scratch_.clear();
  for (Index u = leaves_[leaf].parent; u != kNone; u = inners_[u].parent) scratch_.push_back(u);
  for (auto it = scratch_.rbegin(); it != scratch_.rend(); ++it) push({*it, inners_[*it].height});
  push({leaf, 0});

  std::int32_t position = slotOf(leaf, id);
  Index child = leaf;
  for (const Index u : scratch_) {
    const Inner& inner = inners_[u];
    for (int i = 0; inner.children[i] != child; ++i) position += sizeOf({inner.children[i], inner.height - 1});
    child = u;
  }
  return position;
}

int BTreeSequence::slotOf(Index leaf, EdgeId id) const {
  const Leaf& node = leaves_[leaf];
  int slot = 0;
  while (node.id[slot] != id) ++slot;
  return slot;
}

bool BTreeSequence::isValid() const {
  bool ok = true;
  if (!root_.empty()) {
    if (root_.height == 0 ? leaves_[root_.node].parent != kNone : inners_[root_.node].parent != kNone) ok = false;
    checkSubtree(root_, kNone, true, ok);
  }
  return ok;
}

// Returns the subtree's number of edges.
int BTreeSequence::checkSubtree(Tree t, Index parent, bool isRoot, bool& ok) const {
  Candidate best = kInfinity;
  Candidate bestReversed = kInfinity;
  bool reversed;
  int size = 0;
  if (t.height == 0) {
    const Leaf& leaf = leaves_[t.node];
    if (!isRoot && (leaf.parent != parent || leaf.count < kLeafMin)) ok = false;
    if (leaf.count < 1 || leaf.count > kLeafMax) ok = false;
    for (int i = 0; i < leaf.count; ++i) {
      const Entry entry = leaf.get(i);
      if (leafOf_[entry.id] != t.node) ok = false;
      best = std::min(best, Candidate{entry.delta, entry.id});
      bestReversed = std::min(bestReversed, Candidate{entry.deltaReversed, entry.id});
    }
    size = leaf.count;
    reversed = leaf.reversed;
    if (reversed) std::swap(best, bestReversed);
    if (!(leaf.best == best) || !(leaf.bestReversed == bestReversed)) ok = false;
    return size;
  }
  const Inner& inner = inners_[t.node];
  if (inner.height != t.height) ok = false;
  if (!isRoot && (inner.parent != parent || inner.count < kInnerMin)) ok = false;
  if (inner.count < 2 || inner.count > kInnerMax) ok = false;
  for (int i = 0; i < inner.count; ++i) {
    const Tree child{inner.children[i], t.height - 1};
    size += checkSubtree(child, t.node, false, ok);
    const Candidate childBest = child.height == 0 ? leaves_[child.node].best : inners_[child.node].best;
    const Candidate childBestReversed =
        child.height == 0 ? leaves_[child.node].bestReversed : inners_[child.node].bestReversed;
    best = std::min(best, childBest);
    bestReversed = std::min(bestReversed, childBestReversed);
  }
  if (inner.reversed) std::swap(best, bestReversed);
  if (inner.size != size || !(inner.best == best) || !(inner.bestReversed == bestReversed)) ok = false;
  return size;
}

}  // namespace twoopt
