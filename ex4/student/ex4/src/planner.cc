/*
 * File name: planner.cc
 * Date:      2016-11-01
 * Author:    Miroslav Kulich, Lukáš Bertl
 */

#include "planner.h"

#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>

#include "imr-h/logging.h"

using namespace imr;

CPlanner::CPlanner() {}

/**
    Non-member method. Swaps two integer values.
*/
static void SWAP(int &x, int &y) {
    int p = x;
    x = y;
    y = p;
}

bool CPlanner::blocked(int x, int y) {
    return map->getCell(x, y) >= OCCUPIED_THRESHOLD;
}

bool CPlanner::bresenham(int x0, int y0, int x1, int y1) {
    const int endX = x1, endY = y1;
    int dx = x1 - x0;
    int dy = y1 - y0;
    int steep = (std::abs(dy) >= std::abs(dx));
    if (steep) {
        SWAP(x0, y0);
        SWAP(x1, y1);
        dx = x1 - x0;
        dy = y1 - y0;
    }
    int xstep = 1;
    if (dx < 0) {
        xstep = -1;
        dx = -dx;
    }
    int ystep = 1;
    if (dy < 0) {
        ystep = -1;
        dy = -dy;
    }
    int twoDy = 2 * dy;
    int twoDyTwoDx = twoDy - 2 * dx;  // 2*Dy - 2*Dx
    int e = twoDy - dx;               // 2*Dy - Dx
    int y = y0;
    int xDraw, yDraw;
    for (int x = x0; x != x1; x += xstep) {
        if (steep) {
            xDraw = y;
            yDraw = x;
        } else {
            xDraw = x;
            yDraw = y;
        }
        if (blocked(xDraw, yDraw)) return false;
        if (e > 0) {
            e += twoDyTwoDx;
            y = y + ystep;
        } else {
            e += twoDy;
        }
    }
    return !blocked(endX, endY);
}

void CPlanner::setMap(CMapGrid &new_map, int robot_radius) {
    map.reset(new CMapGrid(new_map));
    inflateMap(robot_radius);
}

void CPlanner::inflateMap(int radius) {
    const int w = map->getWidth();
    const int h = map->getHeight();

    CMapGrid original(*map);

    RobotPath offsets;
    for (int dy = -radius; dy <= radius; dy++) {
        for (int dx = -radius; dx <= radius; dx++) {
            if (dx * dx + dy * dy > radius * radius) continue;
            offsets.emplace_back(dx, dy);
        }
    }

    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            if (original.getCell(x, y) < OCCUPIED_THRESHOLD) continue;
            for (const auto &offset : offsets) {
                int nx = x + offset.first;
                int ny = y + offset.second;
                if (nx >= 0 && nx < w && ny >= 0 && ny < h) {
                    map->setCell(nx, ny, CMapGrid::WALL);
                }
            }
        }
    }
}

CPlanner::SearchResult CPlanner::search(std::pair<int, int> start,
                                        const std::pair<int, int> *finish) {
    const int width = map->getWidth();
    const int height = map->getHeight();
    auto index = [width](int x, int y) { return y * width + x; };

    SearchResult result{std::vector<int>(width * height, UNREACHABLE),
                        std::vector<int>(width * height, -1)};

    // (cost, cell index) min-heap
    using QueueEntry = std::pair<int, int>;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry> > open;

    result.cost[index(start.first, start.second)] = 0;
    open.emplace(0, index(start.first, start.second));

    while (!open.empty()) {
        const QueueEntry top = open.top();
        const int cost = top.first;
        const int cell = top.second;
        open.pop();
        if (cost > result.cost[cell]) continue;

        const int x = cell % width;
        const int y = cell / width;
        if (finish != nullptr && x == finish->first && y == finish->second) break;

        for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
                if (dx == 0 && dy == 0) continue;
                const int nx = x + dx;
                const int ny = y + dy;
                if (nx < 0 || nx >= width || ny < 0 || ny >= height || blocked(nx, ny)) continue;

                const int newCost = cost + ((dx != 0 && dy != 0) ? DIAGONAL_COST : STRAIGHT_COST);
                const int neighbour = index(nx, ny);
                if (newCost < result.cost[neighbour]) {
                    result.cost[neighbour] = newCost;
                    result.parent[neighbour] = cell;
                    open.emplace(newCost, neighbour);
                }
            }
        }
    }
    return result;
}

bool CPlanner::nearestFreeCell(int x, int y, std::pair<int, int> &freeCellOut) {
    const int width = map->getWidth();
    const int height = map->getHeight();
    if (x < 0 || x >= width || y < 0 || y >= height) return false;
    if (!blocked(x, y)) {
        freeCellOut = std::make_pair(x, y);
        return true;
    }

    // Breadth-first search outwards until a free cell is found
    std::vector<bool> visited(width * height, false);
    std::queue<std::pair<int, int> > open;
    open.emplace(x, y);
    visited[y * width + x] = true;

    while (!open.empty()) {
        const std::pair<int, int> current = open.front();
        const int cx = current.first;
        const int cy = current.second;
        open.pop();
        if (!blocked(cx, cy)) {
            freeCellOut = std::make_pair(cx, cy);
            return true;
        }

        for (int dy = -1; dy <= 1; dy++) {
            for (int dx = -1; dx <= 1; dx++) {
                const int nx = cx + dx;
                const int ny = cy + dy;
                if (nx < 0 || nx >= width || ny < 0 || ny >= height || visited[ny * width + nx]) continue;
                visited[ny * width + nx] = true;
                open.emplace(nx, ny);
            }
        }
    }
    return false;
}

std::vector<int> CPlanner::costsFrom(int x, int y) {
    std::pair<int, int> start;
    if (!nearestFreeCell(x, y, start)) return std::vector<int>(map->getWidth() * map->getHeight(), UNREACHABLE);
    return search(start, nullptr).cost;
}

RobotPath CPlanner::dijkstra(std::pair<int, int> start, std::pair<int, int> finish) {
    const int width = map->getWidth();
    const int height = map->getHeight();
    RobotPath path;

    std::pair<int, int> freeStart;
    if (!nearestFreeCell(start.first, start.second, freeStart)) return path;
    if (finish.first < 0 || finish.first >= width || finish.second < 0 || finish.second >= height) return path;
    if (blocked(finish.first, finish.second)) return path;

    const SearchResult result = search(freeStart, &finish);
    int cell = finish.second * width + finish.first;
    if (result.cost[cell] == UNREACHABLE) return path;

    for (; cell != -1; cell = result.parent[cell]) {
        path.emplace_back(cell % width, cell / width);
    }
    return path;
}

RobotPath CPlanner::smooth_path(const RobotPath &path) {
    if (path.size() <= 2) return path;

    RobotPath smooth;
    size_t anchor = 0;
    smooth.push_back(path[anchor]);

    for (size_t i = 1; i < path.size(); i++) {
        if (bresenham(path[anchor].first, path[anchor].second,
                      path[i].first, path[i].second) || i - 1 == anchor)
            continue;
        anchor = i - 1;
        smooth.push_back(path[anchor]);
    }
    smooth.push_back(path.back());
    return smooth;
}

std::pair<RobotPath, RobotPath> CPlanner::plan(int x0, int y0, int x1, int y1) {
    if (!map) {
        WARN("plan() called before setMap()");
        return {};
    }
    auto path = dijkstra(std::make_pair(x0, y0), std::make_pair(x1, y1));
    auto smoothed_path = smooth_path(path);
    return std::make_pair(path, smoothed_path);
}
