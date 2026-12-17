#pragma once

#include <vector>
#include <array>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <glm/glm.hpp>

struct AABB {
    glm::vec2 center;
    glm::vec2 halfDim;

    [[nodiscard]] bool contains(const glm::vec2& p) const {
        return std::abs(p.x - center.x) <= halfDim.x &&
               std::abs(p.y - center.y) <= halfDim.y;
    }

    [[nodiscard]] bool intersectsCircle(const glm::vec2& circleCenter, float radius) const {
        float closestX = std::clamp(circleCenter.x, center.x - halfDim.x, center.x + halfDim.x);
        float closestY = std::clamp(circleCenter.y, center.y - halfDim.y, center.y + halfDim.y);

        float dx = circleCenter.x - closestX;
        float dy = circleCenter.y - closestY;

        return (dx * dx + dy * dy) <= (radius * radius);
    }
};

class QuadTree {
public:
    struct Element {
        glm::vec2 pos;
        int index; //original cone index
    };

private:
    static constexpr size_t MAX_CAPACITY = 4; //cones before spli
    size_t maxDepth_;  //without this in some cases can give infinite loops. Don't try it, it was painful enough the first 4 times.

    struct Node {
        AABB boundary{};
        std::array<Element, MAX_CAPACITY> points{};
        uint8_t count = 0;
        bool isLeaf = true;
        int children[4] = {-1, -1, -1, -1}; //index for the nodes vect
    };

    std::vector<Node> nodes_;
    std::vector<Element> overflowPoints_;

    int getQuadrant(const AABB& boundary, const glm::vec2& pos) const {
        bool right = pos.x >= boundary.center.x;
        bool top   = pos.y >= boundary.center.y;
        if (!right && top)  return 0;
        if (right && top)   return 1;
        if (!right && !top) return 2;
        return 3;
    }

    //leaf node gets split into 4 parts
    void subdivide(int nodeIdx) {
        Node& node = nodes_[nodeIdx];
        glm::vec2 c = node.boundary.center;
        glm::vec2 h = node.boundary.halfDim * 0.5f;

        //this preallocation is needed to avoid reference invalidation
        int baseIdx = static_cast<int>(nodes_.size());
        node.children[0] = baseIdx;     // NW
        node.children[1] = baseIdx + 1; // NE
        node.children[2] = baseIdx + 2; // SW
        node.children[3] = baseIdx + 3; // SE
        node.isLeaf = false;

        Node nw, ne, sw, se;
        nw.boundary = {{c.x - h.x, c.y + h.y}, h};
        ne.boundary = {{c.x + h.x, c.y + h.y}, h};
        sw.boundary = {{c.x - h.x, c.y - h.y}, h};
        se.boundary = {{c.x + h.x, c.y - h.y}, h};

        nodes_.push_back(nw);
        nodes_.push_back(ne);
        nodes_.push_back(sw);
        nodes_.push_back(se);
    }

public:

    QuadTree(const glm::vec2& center, const glm::vec2& halfDim, size_t expectedCones = 256, size_t maxDepth = 10)
        : maxDepth_(maxDepth) {
        nodes_.reserve(expectedCones);
        overflowPoints_.reserve(32);
        clear(center, halfDim);
    }

    [[nodiscard]] size_t getMaxDepth() const { return maxDepth_; }

    void clear(const glm::vec2& center, const glm::vec2& halfDim) {
        nodes_.clear();
        overflowPoints_.clear();
        Node root;
        root.boundary = {center, halfDim};
        nodes_.push_back(root);
    }

    bool insert(const glm::vec2& pos, int originalIndex) {
        if (!nodes_[0].boundary.contains(pos)) {
            return false;
        }

        int currIdx = 0;
        size_t depth = 0;

        while (true) {
            if (nodes_[currIdx].isLeaf) {
                if (nodes_[currIdx].count < MAX_CAPACITY) {
                    nodes_[currIdx].points[nodes_[currIdx].count++] = {pos, originalIndex};
                    return true;
                }

                if (depth >= maxDepth_) {
                    overflowPoints_.push_back({pos, originalIndex});
                    return true;
                }

                subdivide(currIdx);

                auto oldPoints = nodes_[currIdx].points;
                uint8_t oldCount = nodes_[currIdx].count;
                nodes_[currIdx].count = 0;

                for (uint8_t i = 0; i < oldCount; ++i) {
                    int q = getQuadrant(nodes_[currIdx].boundary, oldPoints[i].pos);
                    int childIdx = nodes_[currIdx].children[q];
                    nodes_[childIdx].points[nodes_[childIdx].count++] = oldPoints[i];
                }
            }

            //goes into right quadrant
            int q = getQuadrant(nodes_[currIdx].boundary, pos);
            currIdx = nodes_[currIdx].children[q];
            depth++;
        }
    }

    //circular query with a template to avoid any overhead
    template <typename Callback>
    void InRange(const glm::vec2& center, float radius, Callback&& callback) const {
        if (nodes_.empty()) return;

        float radiusSq = radius * radius;

        //64 is enough for trees of sizes over 20 so I hope we don't have to change it...
        std::array<int, 64> stack{};
        int stackPtr = 0;
        stack[stackPtr++] = 0; // Push root

        while (stackPtr > 0) {
            int currIdx = stack[--stackPtr];
            const Node& node = nodes_[currIdx];

            // if the circle doesn't touch, discard
            if (!node.boundary.intersectsCircle(center, radius)) {
                continue;
            }

            if (node.isLeaf) {
                for (uint8_t i = 0; i < node.count; ++i) {
                    glm::vec2 diff = node.points[i].pos - center;
                    float distSq = diff.x * diff.x + diff.y * diff.y;

                    if (distSq <= radiusSq) {
                        callback(node.points[i].index);
                    }
                }
            } else {
                for (int c : node.children) {
                    if (c != -1 && stackPtr < 64) {
                        stack[stackPtr++] = c;
                    }
                }
            }
        }

        for (const auto& el : overflowPoints_) {
            glm::vec2 diff = el.pos - center;
            float distSq = diff.x * diff.x + diff.y * diff.y;
            if (distSq <= radiusSq) {
                callback(el.index);
            }
        }
    }
};
