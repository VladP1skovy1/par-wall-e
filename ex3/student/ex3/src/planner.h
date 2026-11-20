/*
 * File name: planner.h
 * Date:      2016-09-27
 * Author:    Miroslav Kulich, Lukáš Bertl
 */

#ifndef IMR_PLANNER
#define IMR_PLANNER

#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "map_grid.h"

constexpr int STRAIGHT_COST = 10;
constexpr int DIAGONAL_COST = 14;
constexpr double OCCUPIED_THRESHOLD = 0.7;

using RobotPath = std::vector<std::pair<int, int> >;

namespace imr {

class CPlanner {
    private:

        std::unique_ptr<CMapGrid> map;

        void inflateMap(int radius);
        bool blocked(int x, int y);

        /**
            Dijkstra's algorithm over the inflated map.
            @return path from finish (first element) to start (last), empty if unreachable
        */
        RobotPath dijkstra(std::pair<int, int> start, std::pair<int, int> finish);

        /**
            Dijkstra from start over the whole inflated map (or until finish
            is settled, if given). Costs and parents are indexed y * width + x.
        */
        struct SearchResult {
            std::vector<int> cost;    // UNREACHABLE if not reached
            std::vector<int> parent;  // -1 for start / not reached
        };
        SearchResult search(std::pair<int, int> start, std::optional<std::pair<int, int> > finish);

        /**
            The robot's own cell can end up inside inflated obstacles when it
            drives close to a wall. Search then starts from the nearest free cell.
        */
        std::optional<std::pair<int, int> > nearestFreeCell(int x, int y);

        /**
            Removes intermediate points that are in direct line of sight.
        */
        RobotPath smooth_path(const RobotPath &path);

    public:
        CPlanner();

        /**
            Takes a snapshot of the given map and inflates obstacles by
            robot_radius cells. Call once per planning cycle.
        */
        void setMap(CMapGrid &new_map, int robot_radius);

        /**
            Plans over the inflated map from setMap().
            @return {raw dijkstra path, smoothed path}; both empty if unreachable.
                    Goal is the first element, start the last one.
        */
        std::pair<RobotPath, RobotPath> plan(int x0, int y0, int x1, int y1);

        /**
            @return true if there is no obstacle on the line between the points
        */
        bool bresenham(int x0, int y0, int x1, int y1);

        static constexpr int UNREACHABLE = std::numeric_limits<int>::max();

        /**
            Path cost from (x, y) to every cell of the inflated map, indexed
            y * width + x; UNREACHABLE where no path exists.
        */
        std::vector<int> costsFrom(int x, int y);

        CMapGrid &getMap() { return *map; }
};

}  // namespace imr

#endif
