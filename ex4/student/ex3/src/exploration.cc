/*
* File name: exploration.cc
* Date:      2016-09-27
* Author:    Miroslav Kulich
*/

#include <queue>
#include <cmath>
#include <limits>
#include <fstream>
#include <unistd.h> //usleep


#include "exploration.h"
#include "frontier_detector.h"
#include "logging.h"

using namespace imr;


/// ----------------------------------------------------------------------------
/// Class CExploration



/// ----------------------------------------------------------------------------
CExploration::CExploration(CMapGrid& gridMap, CControl &control) :
    control(control), gridMap(gridMap), quit(false)
{
}

/// ----------------------------------------------------------------------------
CExploration::~CExploration()
{
    stop();
}




/// ----------------------------------------------------------------------------
void CExploration::stop(void)
{
    std::lock_guard<std::mutex> lk(mtx);
    quit = true;
}



/// - public method ---------------------------------------------------------
void CExploration::main(void)
{
    bool q = quit;

    while (!q) {
        // sleep 1500 ms
        usleep(1500000);
        INFO("EXPLORER");

        CMapGrid mapSnapshot = control.getMapSnapshot();
        planner.setMap(mapSnapshot, ROBOT_RADIUS_CELLS);

        const std::vector<CFrontier> frontiers = CFrontierDetector(planner.getMap()).detect();
        INFO("Frontiers found: " << frontiers.size());

        CPose robotPose;
        if (control.getPose(robotPose)) {
            const std::optional<CFrontier> target = pickNearestFrontier(frontiers, robotPose);
            if (target) {
                INFO("Nearest frontier: [" << target->x << ", " << target->y << "], size " << target->size);
                const std::vector<CPoint> path = planPathTo(*target, robotPose);
                if (path.empty()) {
                    INFO("No path to frontier");
                }
                control.setPath(path);
            } else {
                INFO("No reachable frontier, exploration finished");
                control.setPath({});
            }
        }

        std::lock_guard<std::mutex> lk(mtx);
        q = quit;
    }
}


std::optional<CFrontier> CExploration::pickNearestFrontier(const std::vector<CFrontier> &frontiers,
                                                           const CPose &robotPose) {
    CMapGrid &map = planner.getMap();
    const auto [robotX, robotY] = robotCell(robotPose);
    const std::vector<int> costs = planner.costsFrom(robotX, robotY);
    const int width = map.getWidth();
    std::optional<CFrontier> nearest;
    int nearestCost = CPlanner::UNREACHABLE;
    for (const CFrontier &frontier : frontiers) {
        const int cost = costs[frontier.y * width + frontier.x];
        if (cost < nearestCost) {
            nearestCost = cost;
            nearest = frontier;
        }
    }
    return nearest;
}


std::vector<CPoint> CExploration::planPathTo(const CFrontier &frontier, const CPose &robotPose) {
    const auto [robotX, robotY] = robotCell(robotPose);
    const RobotPath smoothed = planner.plan(robotX, robotY, frontier.x, frontier.y).second;

    CMapGrid &map = planner.getMap();
    const double cellSize = map.getPosX(1) - map.getPosX(0);

    std::vector<CPoint> waypoints;
    for (auto cell = smoothed.rbegin(); cell != smoothed.rend(); ++cell) {
        waypoints.emplace_back(map.getPosX(cell->first) + cellSize / 2.0,
                               map.getPosY(cell->second) + cellSize / 2.0);
    }
    return waypoints;
}

std::pair<int, int> CExploration::robotCell(const CPose &robotPose) {
    CMapGrid &map = planner.getMap();
    const double cellSize = map.getPosX(1) - map.getPosX(0);
    return {static_cast<int>(std::floor(robotPose.x / cellSize)),
            static_cast<int>(std::floor(robotPose.y / cellSize))};
}


