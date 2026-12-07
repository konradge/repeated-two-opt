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
  best_ = kInfinity;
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
        writeChild(v, inners_[v].count++, {level[k], height - 1});
      }
      next.push_back(v);
    }
    std::swap(level, next);
  }
  root_ = {level.front(), height};
  setParent(root_, kNone);
  best_ = summarize(root_).best;
}

Edge BTreeSequence::oriented(EdgeId id) const {
  const Index leaf = leafOf_[id];
  bool reversed = leaves_[leaf].reversed;
  Index child = leaf;
  for (Index u = leaves_[leaf].parent; u != kNone; child = u, u = inners_[u].parent) {
    reversed ^= inners_[u].reversed ^ inners_[u].flip[childSlot(u, child)];
  }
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
  best_ = summarize(root_).best;
}

// Overwrites the first (front) or last entry of t and updates the summaries on the path.
void BTreeSequence::replaceEnd(Tree t, bool front, const Entry& entry) {
  path_.clear();
  while (t.height > 0) {
    push(t);
    const int i = front ? 0 : inners_[t.node].count - 1;
    path_.push_back({t.node, i});
    t = descend(t.node, i);
  }
  // The leaf keeps its direction flag: write the entry where the flag puts it, turned around
  // if the leaf is reversed.
  Leaf& leaf = leaves_[t.node];
  const int slot = front != leaf.reversed ? 0 : leaf.count - 1;
  leaf.set(slot, leaf.reversed ? Entry{entry.id, entry.to, entry.from, entry.deltaReversed, entry.delta} : entry);
  leafOf_[entry.id] = t.node;
  for (auto it = path_.rbegin(); it != path_.rend(); ++it) refresh(it->first, it->second);
}

BTreeSequence::Entry BTreeSequence::makeEntry(EdgeId id, Vertex from, Vertex to) const {
  const Instance& w = *instance_;
  return {id, from, to, twoMoveDelta(w, reference_.from, reference_.to, from, to),
          twoMoveDelta(w, reference_.from, reference_.to, to, from)};
}

BTreeSequence::Index BTreeSequence::newLeaf() {
  Index v;
  if (!freeLeaves_.empty()) {
    v = freeLeaves_.back();
    freeLeaves_.pop_back();
  } else {
    leaves_.emplace_back();
    v = static_cast<Index>(leaves_.size()) - 1;
  }
  Leaf& leaf = leaves_[v];
  leaf.parent = kNone;
  leaf.count = 0;
  leaf.reversed = false;
  return v;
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
  inner.reversed = false;
  return v;
}

// Reads only the node itself.
BTreeSequence::Summary BTreeSequence::summarize(Tree t) const {
  Summary s{0, kInfinity, kInfinity};
  if (t.empty()) return s;
  bool reversed;
  if (t.height == 0) {
    const Leaf& leaf = leaves_[t.node];
    for (int i = 0; i < leaf.count; ++i) {
      s.best = std::min(s.best, Candidate{leaf.delta[i], leaf.id[i]});
      s.bestReversed = std::min(s.bestReversed, Candidate{leaf.deltaReversed[i], leaf.id[i]});
    }
    s.size = leaf.count;
    reversed = leaf.reversed;
  } else {
    const Inner& inner = inners_[t.node];
    for (int i = 0; i < inner.count; ++i) {
      s.size += inner.size[i];
      s.best = std::min(s.best, inner.best[i]);
      s.bestReversed = std::min(s.bestReversed, inner.bestReversed[i]);
    }
    reversed = inner.reversed;
  }
  if (reversed) std::swap(s.best, s.bestReversed);
  return s;
}

std::int32_t BTreeSequence::sizeOf(Tree t) const {
  if (t.empty()) return 0;
  if (t.height == 0) return leaves_[t.node].count;
  const Inner& inner = inners_[t.node];
  std::int32_t size = 0;
  for (int i = 0; i < inner.count; ++i) size += inner.size[i];
  return size;
}

void BTreeSequence::setParent(Tree t, Index parent) {
  if (t.empty()) return;
  if (t.height == 0) leaves_[t.node].parent = parent;
  else inners_[t.node].parent = parent;
}

// Marks the whole subtree as reversed. Its summary in a parent slot, if any, is the caller's.
void BTreeSequence::flip(Tree t) {
  if (t.empty()) return;
  if (t.height == 0) leaves_[t.node].reversed = !leaves_[t.node].reversed;
  else inners_[t.node].reversed = !inners_[t.node].reversed;
}

// Carries out a pending reversal on the node's own arrays; children are not touched.
// Leaves are reordered only here, i.e. only before entries move between leaves (split,
// mergeEqual); everywhere else a reversed leaf is read through its flag.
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
    return;
  }
  Inner& inner = inners_[t.node];
  if (!inner.reversed) return;
  const int n = inner.count;
  std::reverse(inner.child.begin(), inner.child.begin() + n);
  std::reverse(inner.size.begin(), inner.size.begin() + n);
  std::reverse(inner.best.begin(), inner.best.begin() + n);
  std::reverse(inner.bestReversed.begin(), inner.bestReversed.begin() + n);
  std::swap_ranges(inner.best.begin(), inner.best.begin() + n, inner.bestReversed.begin());
  std::reverse(inner.flip.begin(), inner.flip.begin() + n);
  for (int i = 0; i < n; ++i) inner.flip[i] = !inner.flip[i];
  inner.reversed = false;
}

// Child i of the pushed node v, with the slot's pending reversal moved into the child.
BTreeSequence::Tree BTreeSequence::descend(Index v, int i) {
  Inner& inner = inners_[v];
  const Tree child{inner.child[i], inner.height - 1};
  if (inner.flip[i]) {
    inner.flip[i] = false;
    flip(child);
  }
  return child;
}

void BTreeSequence::setSlot(Index v, int i, const Slot& slot) {
  Inner& inner = inners_[v];
  inner.child[i] = slot.child;
  inner.size[i] = slot.size;
  inner.best[i] = slot.best;
  inner.bestReversed[i] = slot.bestReversed;
  inner.flip[i] = slot.flip;
  setParent({slot.child, inner.height - 1}, v);
}

void BTreeSequence::writeChild(Index v, int i, Tree child) {
  const Summary s = summarize(child);
  setSlot(v, i, {child.node, s.size, s.best, s.bestReversed, false});
}

void BTreeSequence::insertChild(Index v, int i, Tree child) {
  Inner& inner = inners_[v];
  for (int k = inner.count; k > i; --k) {
    inner.child[k] = inner.child[k - 1];
    inner.size[k] = inner.size[k - 1];
    inner.best[k] = inner.best[k - 1];
    inner.bestReversed[k] = inner.bestReversed[k - 1];
    inner.flip[k] = inner.flip[k - 1];
  }
  ++inner.count;
  writeChild(v, i, child);
}

// Recomputes the stored summary of child i after it changed. Its slot bit must be clear.
void BTreeSequence::refresh(Index v, int i) {
  Inner& inner = inners_[v];
  assert(!inner.flip[i]);
  const Summary s = summarize({inner.child[i], inner.height - 1});
  inner.size[i] = s.size;
  inner.best[i] = s.best;
  inner.bestReversed[i] = s.bestReversed;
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
    push({v, height});
    const Tree child = descend(v, 0);
    freeInner(v);
    setParent(child, kNone);
    return child;
  }
  return {v, height};
}

// (first `count` edges, the rest). Roots may be underfull and have stale parents.
// Of the two parts of a node, the smaller one moves to a new node; the larger one stays.
std::pair<BTreeSequence::Tree, BTreeSequence::Tree> BTreeSequence::split(Tree t, std::int32_t count) {
  if (t.empty() || count <= 0) return {{}, t};
  if (count >= sizeOf(t)) return {t, {}};
  push(t);

  if (t.height == 0) {
    const int rightCount = leaves_[t.node].count - count;
    const Index w = newLeaf();
    if (rightCount <= count) {
      moveEntries(w, 0, t.node, count, rightCount);
      leaves_[w].count = rightCount;
      leaves_[t.node].count = count;
      return {t, {w, 0}};
    }
    moveEntries(w, 0, t.node, 0, count);
    leaves_[w].count = count;
    shiftEntries(t.node, count, 0, rightCount);
    leaves_[t.node].count = rightCount;
    return {{w, 0}, t};
  }

  const Index v = t.node;
  const std::int32_t height = t.height;
  int c = 0;
  std::int32_t before = 0;
  while (count >= before + inners_[v].size[c]) before += inners_[v].size[c++];
  const Tree child = descend(v, c);
  const int firstRight = count == before ? c : c + 1;  // c itself goes to neither side otherwise
  const int rightCount = inners_[v].count - firstRight;
  const Index w = newInner(height);
  Index leftNode = v;
  Index rightNode = w;
  if (rightCount <= c) {
    moveSlots(w, 0, v, firstRight, rightCount);
    inners_[w].count = rightCount;
    inners_[v].count = c;
  } else {
    moveSlots(w, 0, v, 0, c);
    inners_[w].count = c;
    shiftSlots(v, firstRight, 0, rightCount);
    inners_[v].count = rightCount;
    std::swap(leftNode, rightNode);
  }
  if (count == before) return {collapse(leftNode), collapse(rightNode)};

  const auto [childLeft, childRight] = split(child, count - before);
  const Tree left = concat(collapse(leftNode), childLeft);
  const Tree right = concat(childRight, collapse(rightNode));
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
  writeChild(root, 0, {a, height});
  writeChild(root, 1, {b, height});
  inners_[root].count = 2;
  return {root, height + 1};
}

// Adds `right` (lower than v) at the right end of v's subtree. Returns a new right sibling
// of v if v overflowed, else kNone.
BTreeSequence::Index BTreeSequence::insertRight(Index v, Tree right) {
  const std::int32_t height = inners_[v].height;
  push({v, height});
  const int last = inners_[v].count - 1;
  const Tree child = descend(v, last);
  if (child.height == right.height) {
    const auto [a, b] = mergeEqual(child, right);
    writeChild(v, last, {a, child.height});
    if (b != kNone) insertChild(v, last + 1, {b, child.height});
  } else {
    const Index extra = insertRight(child.node, right);
    refresh(v, last);
    if (extra != kNone) insertChild(v, last + 1, {extra, child.height});
  }
  return finishInsert(v);
}

// Adds `left` (lower than v) at the left end of v's subtree. Returns a new right sibling
// of v if v overflowed, else kNone.
BTreeSequence::Index BTreeSequence::insertLeft(Tree left, Index v) {
  const std::int32_t height = inners_[v].height;
  push({v, height});
  const Tree child = descend(v, 0);
  if (child.height == left.height) {
    const auto [a, b] = mergeEqual(left, child);
    writeChild(v, 0, {a, child.height});
    if (b != kNone) insertChild(v, 1, {b, child.height});
  } else {
    const Index extra = insertLeft(left, child.node);
    refresh(v, 0);
    if (extra != kNone) insertChild(v, 1, {extra, child.height});
  }
  return finishInsert(v);
}

// Splits v in halves if it overflowed; returns the right half or kNone.
BTreeSequence::Index BTreeSequence::finishInsert(Index v) {
  if (inners_[v].count <= kInnerMax) return kNone;
  const Index w = newInner(inners_[v].height);
  const int half = inners_[v].count / 2;
  moveSlots(w, 0, v, half, inners_[v].count - half);
  inners_[w].count = inners_[v].count - half;
  inners_[v].count = half;
  return w;
}

// a followed by b, both of the same height: merged into one node if everything fits (the
// smaller node's items move into the larger one), else balanced by moving only the items
// needed. Returns (left node, right node or kNone).
std::pair<BTreeSequence::Index, BTreeSequence::Index> BTreeSequence::mergeEqual(Tree a, Tree b) {
  push(a);
  push(b);
  if (a.height == 0) {
    const int na = leaves_[a.node].count;
    const int nb = leaves_[b.node].count;
    const int total = na + nb;
    if (total <= kLeafMax) {
      if (nb <= na) {
        moveEntries(a.node, na, b.node, 0, nb);
        leaves_[a.node].count = total;
        freeLeaf(b.node);
        return {a.node, kNone};
      }
      shiftEntries(b.node, 0, na, nb);
      moveEntries(b.node, 0, a.node, 0, na);
      leaves_[b.node].count = total;
      freeLeaf(a.node);
      return {b.node, kNone};
    }
    const int half = total / 2;
    if (na > half) {
      const int k = na - half;
      shiftEntries(b.node, 0, k, nb);
      moveEntries(b.node, 0, a.node, half, k);
      leaves_[b.node].count = nb + k;
    } else {
      const int k = half - na;
      moveEntries(a.node, na, b.node, 0, k);
      shiftEntries(b.node, k, 0, nb - k);
      leaves_[b.node].count = nb - k;
    }
    leaves_[a.node].count = half;
    return {a.node, b.node};
  }

  const int na = inners_[a.node].count;
  const int nb = inners_[b.node].count;
  const int total = na + nb;
  if (total <= kInnerMax) {
    if (nb <= na) {
      moveSlots(a.node, na, b.node, 0, nb);
      inners_[a.node].count = total;
      freeInner(b.node);
      return {a.node, kNone};
    }
    shiftSlots(b.node, 0, na, nb);
    moveSlots(b.node, 0, a.node, 0, na);
    inners_[b.node].count = total;
    freeInner(a.node);
    return {b.node, kNone};
  }
  const int half = total / 2;
  if (na > half) {
    const int k = na - half;
    shiftSlots(b.node, 0, k, nb);
    moveSlots(b.node, 0, a.node, half, k);
    inners_[b.node].count = nb + k;
  } else {
    const int k = half - na;
    moveSlots(a.node, na, b.node, 0, k);
    shiftSlots(b.node, k, 0, nb - k);
    inners_[b.node].count = nb - k;
  }
  inners_[a.node].count = half;
  return {a.node, b.node};
}

// Moves `count` slots/entries inside one node; parents and leafOf_ stay valid.
void BTreeSequence::shiftSlots(Index v, int from, int to, int count) {
  Inner& inner = inners_[v];
  const auto shift = [&](auto& array) {
    if (to < from) std::copy(array.begin() + from, array.begin() + from + count, array.begin() + to);
    else std::copy_backward(array.begin() + from, array.begin() + from + count, array.begin() + to + count);
  };
  shift(inner.child);
  shift(inner.size);
  shift(inner.best);
  shift(inner.bestReversed);
  shift(inner.flip);
}

void BTreeSequence::shiftEntries(Index leaf, int from, int to, int count) {
  Leaf& node = leaves_[leaf];
  const auto shift = [&](auto& array) {
    if (to < from) std::copy(array.begin() + from, array.begin() + from + count, array.begin() + to);
    else std::copy_backward(array.begin() + from, array.begin() + from + count, array.begin() + to + count);
  };
  shift(node.id);
  shift(node.from);
  shift(node.to);
  shift(node.delta);
  shift(node.deltaReversed);
}

// Copies `count` slots/entries to another node and points the moved children/edges at it.
void BTreeSequence::moveSlots(Index dst, int dstPos, Index src, int srcPos, int count) {
  for (int i = 0; i < count; ++i) setSlot(dst, dstPos + i, inners_[src].get(srcPos + i));
}

void BTreeSequence::moveEntries(Index dst, int dstPos, Index src, int srcPos, int count) {
  Leaf& to = leaves_[dst];
  const Leaf& from = leaves_[src];
  for (int i = 0; i < count; ++i) {
    to.set(dstPos + i, from.get(srcPos + i));
    leafOf_[from.id[srcPos + i]] = dst;
  }
}

std::int32_t BTreeSequence::positionOf(EdgeId id) {
  // Push pending reversals top-down so that the order on the path is final.
  const Index leaf = leafOf_[id];
  scratch_.clear();
  for (Index u = leaves_[leaf].parent; u != kNone; u = inners_[u].parent) scratch_.push_back(u);
  for (std::size_t k = scratch_.size(); k-- > 0;) {
    const Index u = scratch_[k];
    push({u, inners_[u].height});
    descend(u, childSlot(u, k > 0 ? scratch_[k - 1] : leaf));
  }
  // The leaf is not reordered; its flag only mirrors the index.
  const int slot = slotOf(leaf, id);
  std::int32_t position = leaves_[leaf].reversed ? leaves_[leaf].count - 1 - slot : slot;
  Index child = leaf;
  for (const Index u : scratch_) {
    const Inner& inner = inners_[u];
    for (int i = 0; inner.child[i] != child; ++i) position += inner.size[i];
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

int BTreeSequence::childSlot(Index v, Index child) const {
  const Inner& inner = inners_[v];
  int slot = 0;
  while (inner.child[slot] != child) ++slot;
  return slot;
}

bool BTreeSequence::isValid() const {
  if (root_.empty()) return true;
  bool ok = true;
  if (root_.height == 0 ? leaves_[root_.node].parent != kNone : inners_[root_.node].parent != kNone) ok = false;
  const Summary s = checkSubtree(root_, kNone, true, false, ok);
  return ok && s.best == best_;
}

// Returns the subtree's summary computed from its entries, after a pending reversal
// `flipAbove` from the parent's slot.
BTreeSequence::Summary BTreeSequence::checkSubtree(Tree t, Index parent, bool isRoot, bool flipAbove,
                                                   bool& ok) const {
  Summary s{0, kInfinity, kInfinity};
  bool reversed;
  if (t.height == 0) {
    const Leaf& leaf = leaves_[t.node];
    if (!isRoot && (leaf.parent != parent || leaf.count < kLeafMin)) ok = false;
    if (leaf.count < 1 || leaf.count > kLeafMax) ok = false;
    for (int i = 0; i < leaf.count; ++i) {
      if (leafOf_[leaf.id[i]] != t.node) ok = false;
      s.best = std::min(s.best, Candidate{leaf.delta[i], leaf.id[i]});
      s.bestReversed = std::min(s.bestReversed, Candidate{leaf.deltaReversed[i], leaf.id[i]});
    }
    s.size = leaf.count;
    reversed = leaf.reversed;
  } else {
    const Inner& inner = inners_[t.node];
    if (inner.height != t.height) ok = false;
    if (!isRoot && (inner.parent != parent || inner.count < kInnerMin)) ok = false;
    if (inner.count < 2 || inner.count > kInnerMax) ok = false;
    for (int i = 0; i < inner.count; ++i) {
      const Summary c = checkSubtree({inner.child[i], t.height - 1}, t.node, false, inner.flip[i], ok);
      if (c.size != inner.size[i] || !(c.best == inner.best[i]) || !(c.bestReversed == inner.bestReversed[i])) {
        ok = false;
      }
      s.size += c.size;
      s.best = std::min(s.best, c.best);
      s.bestReversed = std::min(s.bestReversed, c.bestReversed);
    }
    reversed = inner.reversed;
  }
  if (reversed != flipAbove) std::swap(s.best, s.bestReversed);
  return s;
}

}  // namespace twoopt
