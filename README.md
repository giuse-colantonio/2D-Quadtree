# 2D QuadTree (`quadtree.hpp`)

This is a header only 2D QuadTree implementation library written in C++20 for real-time applications. As rapid querying of points within a circle is often required in real-time applications, recursion and dynamic memory allocation are avoided, and instead, nodes are stored contiguously in a pool. A fixed-size stack is used to traverse trees and compare squared distances.

## Requirements

* A C++20 compiler (it should work on 17 as well, but better safe than sorry)
* The GLM library (for `glm::vec2`)

## Features

* Allows both insertion of points and querying of points via a loop.
* Nodes are stored contiguously within a `std::vector` to allow fast access by the CPU.
* Using a fixed size stack during queries means that no dynamic memory is allocated when querying.
* Where multiple points have identical positions and descend to the lowest level of the QuadTree, they are saved in an additional ‘holding’ storage area (rather than being discarded).
* The `InRange` function allows definition of a generic function to be called, enabling the compiler to optimise out function calls (and avoiding the extra processing associated with `std::function`).

## Usage

To use this library you:

1. Construct a `QuadTree` specifying the centre point and half dimension(s) of the region to be searched, and optionally provide an estimated number of points to allow pre-allocated memory to be created.
2. At the beginning of each frame, call `clear` to reset (but not re-allocate) the `QuadTree`.
3. Insert points (using `insert`) specifying both their 2D position and original point index. This function returns `false` if a point is not contained within the square defined by the root node.
4. Finally, call `InRange` specifying a centre point and circle radius. For each point index contained within this circle, the specified function is executed.

```cpp
#include "quadtree.hpp"
#include <vector>
#include <glm/glm.hpp>

void updateFrame(const std::vector<glm::vec2>& points,
                 const glm::vec2& origin,
                 const glm::vec2& targetPoint,
                 float radius) {
    static QuadTree qtree(origin, glm::vec2(40.0f, 40.0f), 256);
    qtree.clear(origin, glm::vec2(40.0f, 40.0f));

    for (size_t i = 0; i < points.size(); ++i) {
        qtree.insert(points[i], static_cast<int>(i));
    }

    std::vector<int> results;
    qtree.InRange(targetPoint, radius, [&](int idx) {
        results.push_back(idx);
    });
}
```

Within a frame, a static (or class member) `QuadTree` is typically maintained – positioned with its centre at the origin of an agent (or sensor). `clear` is then called (using for example a 40×40 unit bounding box) to reset this `QuadTree`. Points (along with their indexes) are then inserted into the `QuadTree`. Finally, `InRange` is called around a point of interest to collect the indexes of points contained within a circle – storing these in a local vector.

## Performance & Testing

According to the unit tests, for 500 circle searches, including instances where numerous points were co-located, exactly the same results were obtained using both approaches. On average, the complete `QuadTree` could be constructed in 68 microseconds. Queries (for circles of 3.0 units radius) were very fast, taking just \~78ns on average.
