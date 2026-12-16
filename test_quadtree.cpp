#include <iostream>
#include <vector>
#include <random>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <glm/glm.hpp>
#include "quadtree.hpp"

std::vector<int> bruteForceInRange(const std::vector<glm::vec2>& cones,
                                   const glm::vec2& center,
                                   float radius) {
    std::vector<int> result;
    for (size_t i = 0; i < cones.size(); ++i) {
        if (glm::distance(cones[i], center) <= radius) {
            result.push_back(static_cast<int>(i));
        }
    }
    return result;
}

int main() { //dataset
    const size_t NUM_CONES = 500;
    std::mt19937 gen(42);
    std::uniform_real_distribution<float> distX(-50.0f, 50.0f);
    std::uniform_real_distribution<float> distY(-50.0f, 50.0f);

    std::vector<glm::vec2> cones;
    cones.reserve(NUM_CONES + 20);
    for (size_t i = 0; i < NUM_CONES; ++i) {
        cones.emplace_back(distX(gen), distY(gen));
    }

    //edge case of 10 cones in the same place to verify if MAX_DEPTH works
    for (int i = 0; i < 10; ++i) {
        cones.emplace_back(10.0f, 10.0f);
    }

    glm::vec2 vehicle(0.0f, 0.0f);
    QuadTree qtree(vehicle, glm::vec2(60.0f, 60.0f), cones.size());

    auto t0 = std::chrono::high_resolution_clock::now();
    for (size_t i = 0; i < cones.size(); ++i) {
        qtree.insert(cones[i], static_cast<int>(i));
    }
    auto t1 = std::chrono::high_resolution_clock::now();

    std::uniform_real_distribution<float> queryRadius(0.5f, 10.0f);

    for (int q = 0; q < 500; ++q) {
        glm::vec2 punto_fine(distX(gen), distY(gen));
        float raggio = (q % 3 == 0) ? 3.0f : queryRadius(gen); // Testa anche raggio_curva_stretta = 3.0f

        std::vector<int> qtIdx;
        qtree.InRange(punto_fine, raggio, [&](int idx) {
            qtIdx.push_back(idx);
        });

        std::vector<int> bfIdx = bruteForceInRange(cones, punto_fine, raggio);

        std::sort(qtIdx.begin(), qtIdx.end());
        std::sort(bfIdx.begin(), bfIdx.end());

        if (qtIdx != bfIdx) {
            std::cerr << "ERROR: Discrepany int query " << q
                      << "! QuadTree: " << qtIdx.size()
                      << " vs BruteForce: " << bfIdx.size() << "\n";
            return 1;
        }
    }

    std::cout << "[OK] 500/500 queries are the same as the bruteforce\n";

    //test to reuse freame
    qtree.clear(glm::vec2(5.0f, 2.0f), glm::vec2(60.0f, 60.0f));
    for (size_t i = 0; i < cones.size(); ++i) {
        qtree.insert(cones[i], static_cast<int>(i));
    }
    std::cout << "[Reset  clear() and refill working\n";

    // 5. Benchmark su 10.000 query
    glm::vec2 target(12.0f, -5.0f);
    float r = 3.0f;
    volatile size_t sink = 0;

    auto t2 = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < 10000; ++i) {
        qtree.InRange(target, r, [&](int idx) { sink += idx; });
    }
    auto t3 = std::chrono::high_resolution_clock::now();

    auto buildUs = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    auto queryNs = std::chrono::duration_cast<std::chrono::nanoseconds>(t3 - t2).count() / 10000;

    std::cout << "Build time (" << cones.size() << " cones): " << buildUs << " us\n";
    std::cout << "Average time query InRange(3.0m): " << queryNs << " ns\n";

    return 0;
}
