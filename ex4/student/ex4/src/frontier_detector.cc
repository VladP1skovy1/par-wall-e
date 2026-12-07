/*
 * File name: frontier_detector.cc
 */

#include "frontier_detector.h"

#include <cmath>
#include <limits>
#include <queue>

#include "planner.h"  // OCCUPIED_THRESHOLD

using namespace imr;

namespace {
    constexpr double FREE_THRESHOLD = 0.3;
    constexpr int MIN_FRONTIER_CELLS = 5;

    struct Offset {
        int dx;
        int dy;
    };

    constexpr Offset SIDE_NEIGHBOURS[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    constexpr Offset ALL_NEIGHBOURS[] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
    };
} // namespace

CFrontierDetector::CFrontierDetector(CMapGrid &map)
    : map(map), width(map.getWidth()), height(map.getHeight()),
      isFrontier(width * height, false), visited(width * height, false) {
}

std::vector<CFrontier> CFrontierDetector::detect() {
    markFrontierCells();

    std::vector<CFrontier> frontiers;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (!isFrontier[index(x, y)] || visited[index(x, y)]) continue;

            const std::vector<GridCell> region = collectRegion({x, y});
            if (static_cast<int>(region.size()) < MIN_FRONTIER_CELLS) continue;

            const GridCell goal = cellClosestToCentroid(region);
            frontiers.push_back({goal.x, goal.y, static_cast<int>(region.size())});
        }
    }
    return frontiers;
}

int CFrontierDetector::index(int x, int y) const { return y * width + x; }

bool CFrontierDetector::inside(int x, int y) const {
    return x >= 0 && x < width && y >= 0 && y < height;
}

bool CFrontierDetector::isFree(int x, int y) { return map.getCell(x, y) < FREE_THRESHOLD; }

bool CFrontierDetector::isUnknown(int x, int y) {
    const double occupancy = map.getCell(x, y);
    return occupancy >= FREE_THRESHOLD && occupancy < OCCUPIED_THRESHOLD;
}

bool CFrontierDetector::touchesUnknown(int x, int y) {
    for (const Offset &offset: SIDE_NEIGHBOURS) {
        const int nx = x + offset.dx;
        const int ny = y + offset.dy;
        if (inside(nx, ny) && isUnknown(nx, ny)) return true;
    }
    return false;
}

void CFrontierDetector::markFrontierCells() {
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            isFrontier[index(x, y)] = isFree(x, y) && touchesUnknown(x, y);
        }
    }
}

std::vector<CFrontierDetector::GridCell> CFrontierDetector::collectRegion(GridCell seed) {
    std::vector<GridCell> region;
    std::queue<GridCell> open;
    open.push(seed);
    visited[index(seed.x, seed.y)] = true;

    while (!open.empty()) {
        const GridCell cell = open.front();
        open.pop();
        region.push_back(cell);

        for (const Offset &offset: ALL_NEIGHBOURS) {
            const int nx = cell.x + offset.dx;
            const int ny = cell.y + offset.dy;
            if (!inside(nx, ny) || !isFrontier[index(nx, ny)] || visited[index(nx, ny)]) continue;
            visited[index(nx, ny)] = true;
            open.push({nx, ny});
        }
    }
    return region;
}

CFrontierDetector::GridCell CFrontierDetector::cellClosestToCentroid(const std::vector<GridCell> &region) {
    double sumX = 0.0;
    double sumY = 0.0;
    for (const GridCell &cell: region) {
        sumX += cell.x;
        sumY += cell.y;
    }
    const double centroidX = sumX / region.size();
    const double centroidY = sumY / region.size();

    GridCell closest = region.front();
    double closestDistance = std::numeric_limits<double>::max();
    for (const GridCell &cell: region) {
        const double distance = std::hypot(cell.x - centroidX, cell.y - centroidY);
        if (distance < closestDistance) {
            closestDistance = distance;
            closest = cell;
        }
    }
    return closest;
}


