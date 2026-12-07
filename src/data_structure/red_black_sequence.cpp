#include "data_structure/red_black_sequence.hpp"

#include <algorithm>
#include <bit>
#include <cassert>

#include "twoopt/util/two_move.hpp"

namespace twoopt {

namespace {

bool connects(const Edge& edge, Vertex u, Vertex v) {
  return (edge.from == u && edge.to == v) || (edge.from == v && edge.to == u);
}

}  // namespace

void RedBlackSequence::build(const Instance& instance, Edge reference, std::span<const Edge> path) {
  instance_ = &instance;
  reference_ = reference;
  nodes_.assign(static_cast<std::size_t>(instance.size()), Node{});
  // Perfectly balanced tree in O(n): levels 0..h-1 are full and black, the nodes
  // on the deepest level h = floor(log2 m) are red.
  const int deepest = path.empty() ? 0 : std::bit_width(path.size()) - 1;
  root_ = buildRange(path, 0, deepest);
  if (root_ != kNone) nodes_[root_].parent = kNone;
}

RedBlackSequence::Index RedBlackSequence::buildRange(std::span<const Edge> path, int depth, int redDepth) {
  if (path.empty()) return kNone;
  const std::size_t mid = path.size() / 2;
  const Edge& edge = path[mid];
  makeLeaf(edge.id, edge.from, edge.to);
  nodes_[edge.id].red = depth == redDepth;
  setLeft(edge.id, buildRange(path.first(mid), depth + 1, redDepth));
  setRight(edge.id, buildRange(path.subspan(mid + 1), depth + 1, redDepth));
  pull(edge.id);
  return edge.id;
}

Candidate RedBlackSequence::best() const {
  assert(root_ != kNone);
  return nodes_[root_].best;
}

Edge RedBlackSequence::oriented(EdgeId id) const {
  bool reversed = false;
  for (Index v = id; v != kNone; v = nodes_[v].parent) reversed ^= nodes_[v].reversed;
  const Node& node = nodes_[id];
  return reversed ? Edge{id, node.to, node.from} : Edge{id, node.from, node.to};
}

void RedBlackSequence::applyTwoMove(EdgeId x, EdgeId y, Edge newA, Edge newB) {
  std::int32_t px = positionOf(x);
  std::int32_t py = positionOf(y);
  if (px > py) {
    std::swap(x, y);
    std::swap(px, py);
  }
  const Edge first = oriented(x);   // p→q
  const Edge second = oriented(y);  // r→s

  const auto [before, firstNode, rest] = split(root_, px);
  const auto [middle, secondNode, after] = split(rest, py - px - 1);
  assert(firstNode == x && secondNode == y);
  (void)firstNode;
  (void)secondNode;

  flip(middle);
  if (!connects(newA, first.from, second.from)) std::swap(newA, newB);
  assert(connects(newA, first.from, second.from) && connects(newB, first.to, second.to));
  makeLeaf(newA.id, first.from, second.from);
  makeLeaf(newB.id, first.to, second.to);

  root_ = join(join(before, newA.id, middle), newB.id, after);
  nodes_[root_].parent = kNone;
}

void RedBlackSequence::makeLeaf(Index v, Vertex from, Vertex to) {
  const Instance& w = *instance_;
  const Vertex a = reference_.from;
  const Vertex b = reference_.to;
  Node& node = nodes_[v];
  node = Node{};
  node.from = from;
  node.to = to;
  node.delta = twoMoveDelta(w, a, b, from, to);
  node.deltaReversed = twoMoveDelta(w, a, b, to, from);
  node.best = {node.delta, v};
  node.bestReversed = {node.deltaReversed, v};
}

void RedBlackSequence::flip(Index v) {
  if (v == kNone) return;
  Node& node = nodes_[v];
  std::swap(node.best, node.bestReversed);
  node.reversed = !node.reversed;
}

void RedBlackSequence::push(Index v) {
  Node& node = nodes_[v];
  if (!node.reversed) return;
  std::swap(node.left, node.right);
  std::swap(node.from, node.to);
  std::swap(node.delta, node.deltaReversed);
  flip(node.left);
  flip(node.right);
  node.reversed = false;
}

// Recomputes size, black height and minima from the children. v must be pushed.
void RedBlackSequence::pull(Index v) {
  Node& node = nodes_[v];
  node.size = 1;
  node.blackHeight = static_cast<std::int16_t>(blackHeightOf(node.left) + (node.red ? 0 : 1));
  node.best = {node.delta, v};
  node.bestReversed = {node.deltaReversed, v};
  for (const Index child : {node.left, node.right}) {
    if (child == kNone) continue;
    const Node& c = nodes_[child];
    node.size += c.size;
    node.best = std::min(node.best, c.best);
    node.bestReversed = std::min(node.bestReversed, c.bestReversed);
  }
}

void RedBlackSequence::setLeft(Index v, Index child) {
  nodes_[v].left = child;
  if (child != kNone) nodes_[child].parent = v;
}

void RedBlackSequence::setRight(Index v, Index child) {
  nodes_[v].right = child;
  if (child != kNone) nodes_[child].parent = v;
}

// Colors are left to the caller. The returned root may have a stale parent.
RedBlackSequence::Index RedBlackSequence::rotateLeft(Index v) {
  push(v);
  const Index r = nodes_[v].right;
  push(r);
  setRight(v, nodes_[r].left);
  setLeft(r, v);
  pull(v);
  pull(r);
  return r;
}

RedBlackSequence::Index RedBlackSequence::rotateRight(Index v) {
  push(v);
  const Index l = nodes_[v].left;
  push(l);
  setLeft(v, nodes_[l].right);
  setRight(l, v);
  pull(v);
  pull(l);
  return l;
}

std::int32_t RedBlackSequence::positionOf(Index v) {
  // Push pending reversals top-down so that left/right on the path are final.
  scratch_.clear();
  for (Index u = v; u != kNone; u = nodes_[u].parent) scratch_.push_back(u);
  for (auto it = scratch_.rbegin(); it != scratch_.rend(); ++it) push(*it);

  std::int32_t position = sizeOf(nodes_[v].left);
  for (Index child = v, u = nodes_[v].parent; u != kNone; child = u, u = nodes_[u].parent) {
    if (nodes_[u].right == child) position += sizeOf(nodes_[u].left) + 1;
  }
  return position;
}

// In-order: left, middle, right. `middle` is a single detached node; its children and
// color are overwritten. The returned root may be red and may have a stale parent.
RedBlackSequence::Index RedBlackSequence::join(Index left, Index middle, Index right) {
  // A red root may always be recolored black; afterwards both roots are black.
  for (const Index root : {left, right}) {
    if (isRed(root)) {
      push(root);
      nodes_[root].red = false;
      pull(root);
    }
  }
  nodes_[middle].left = nodes_[middle].right = kNone;
  const int leftHeight = blackHeightOf(left);
  const int rightHeight = blackHeightOf(right);
  if (leftHeight > rightHeight) {
    const Index root = joinRight(left, middle, right);
    if (isRed(root) && isRed(nodes_[root].right)) {
      nodes_[root].red = false;
      pull(root);
    }
    return root;
  }
  if (rightHeight > leftHeight) {
    const Index root = joinLeft(left, middle, right);
    if (isRed(root) && isRed(nodes_[root].left)) {
      nodes_[root].red = false;
      pull(root);
    }
    return root;
  }
  setLeft(middle, left);
  setRight(middle, right);
  nodes_[middle].red = false;
  pull(middle);
  return middle;
}

// bh(left) >= bh(right), right has a black root (or is empty). Walks down the right
// spine of `left` to a black node of black height bh(right) and replaces it by a red
// `middle` with children (that node, right). A red-red pair is repaired one level up
// by a rotation, which may move the violation further up.
RedBlackSequence::Index RedBlackSequence::joinRight(Index left, Index middle, Index right) {
  if (!isRed(left) && blackHeightOf(left) == blackHeightOf(right)) {
    setLeft(middle, left);
    setRight(middle, right);
    nodes_[middle].red = true;
    pull(middle);
    return middle;
  }
  push(left);
  setRight(left, joinRight(nodes_[left].right, middle, right));
  pull(left);
  const Index child = nodes_[left].right;
  if (!nodes_[left].red && isRed(child) && isRed(nodes_[child].right)) {
    const Index grandchild = nodes_[child].right;
    push(grandchild);
    nodes_[grandchild].red = false;
    pull(grandchild);
    return rotateLeft(left);
  }
  return left;
}

RedBlackSequence::Index RedBlackSequence::joinLeft(Index left, Index middle, Index right) {
  if (!isRed(right) && blackHeightOf(right) == blackHeightOf(left)) {
    setLeft(middle, left);
    setRight(middle, right);
    nodes_[middle].red = true;
    pull(middle);
    return middle;
  }
  push(right);
  setLeft(right, joinLeft(left, middle, nodes_[right].left));
  pull(right);
  const Index child = nodes_[right].left;
  if (!nodes_[right].red && isRed(child) && isRed(nodes_[child].left)) {
    const Index grandchild = nodes_[child].left;
    push(grandchild);
    nodes_[grandchild].red = false;
    pull(grandchild);
    return rotateRight(right);
  }
  return right;
}

// The returned roots may be red and may have stale parents.
std::tuple<RedBlackSequence::Index, RedBlackSequence::Index, RedBlackSequence::Index>
RedBlackSequence::split(Index v, std::int32_t position) {
  assert(v != kNone);
  push(v);
  const Index left = nodes_[v].left;
  const Index right = nodes_[v].right;
  const std::int32_t leftSize = sizeOf(left);
  if (position < leftSize) {
    const auto [before, node, after] = split(left, position);
    return {before, node, join(after, v, right)};
  }
  if (position == leftSize) return {left, v, right};
  const auto [before, node, after] = split(right, position - leftSize - 1);
  return {join(left, v, before), node, after};
}

bool RedBlackSequence::isValid() const {
  bool ok = true;
  if (root_ != kNone) checkSubtree(root_, kNone, ok);
  return ok;
}

int RedBlackSequence::checkSubtree(Index v, Index parent, bool& ok) const {
  if (v == kNone) return 0;
  const Node& node = nodes_[v];
  if (node.parent != parent) ok = false;
  const int leftHeight = checkSubtree(node.left, v, ok);
  const int rightHeight = checkSubtree(node.right, v, ok);
  if (leftHeight != rightHeight) ok = false;
  if (node.red && (isRed(node.left) || isRed(node.right))) ok = false;
  const int height = leftHeight + (node.red ? 0 : 1);
  if (node.blackHeight != height) ok = false;
  if (node.size != 1 + sizeOf(node.left) + sizeOf(node.right)) ok = false;

  // Minima as pull() would compute them after a push().
  const bool r = node.reversed;
  Candidate best{r ? node.deltaReversed : node.delta, v};
  Candidate bestReversed{r ? node.delta : node.deltaReversed, v};
  for (const Index child : {node.left, node.right}) {
    if (child == kNone) continue;
    best = std::min(best, r ? nodes_[child].bestReversed : nodes_[child].best);
    bestReversed = std::min(bestReversed, r ? nodes_[child].best : nodes_[child].bestReversed);
  }
  if (!(node.best == best) || !(node.bestReversed == bestReversed)) ok = false;
  return height;
}

}  // namespace twoopt
