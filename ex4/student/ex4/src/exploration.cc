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
        usleep(500000);

        CPose robotPose;
        if (control.getPose(robotPose)) {
            switch (control.getTaskState()) {
                case TaskState::SEARCHING:
                    runSearching(robotPose);
                    break;
                case TaskState::APPROACHING:
                    runApproaching(robotPose);
                    break;
                case TaskState::PUSHING:
                    break;
                case TaskState::DONE:
                    control.setPath(std::vector<CPoint>());
                    control.clearStagingPoint();
                    break;
            }
        }

        std::lock_guard<std::mutex> lk(mtx);
        q = quit;
    }
}

void CExploration::runSearching(const CPose &robotPose) {
    CPoint cylinderPos(0.0, 0.0);
    if (control.getCylinderPosition(cylinderPos)) {
        INFO("Cylinder found at [" << cylinderPos.x << ", " << cylinderPos.y
             << "], switching to APPROACHING");
        control.setPath(std::vector<CPoint>());
        control.setTaskState(TaskState::APPROACHING);
        return;
    }

    CMapGrid mapSnapshot = control.getMapSnapshot();
    planner.setMap(mapSnapshot, ROBOT_RADIUS_CELLS);

    const std::vector<CFrontier> frontiers = CFrontierDetector(planner.getMap()).detect();
    CFrontier target;
    if (pickNearestFrontier(frontiers, robotPose, target)) {
        INFO("Searching - nearest frontier: [" << target.x << ", " << target.y
             << "], size " << target.size);
        const std::vector<CPoint> path = planPathToCell(target.x, target.y, robotPose);
        control.setSearchRotation(path.empty());
        control.setPath(path);
    } else {
        INFO("No reachable frontier yet while searching; rotating in place");
        control.setPath(std::vector<CPoint>());
        control.setSearchRotation(true);
    }
}

void CExploration::runApproaching(const CPose &robotPose) {
    CPoint cylinderPos(0.0, 0.0);
    if (!control.getCylinderPosition(cylinderPos)) {
        control.clearStagingPoint();
        control.setTaskState(TaskState::SEARCHING);
        return;
    }

    const CPoint &goalPos = control.getGoal();
    if (std::hypot(goalPos.x - cylinderPos.x, goalPos.y - cylinderPos.y) <= GOAL_REACHED_TOLERANCE) {
        control.setPath(std::vector<CPoint>());
        control.clearStagingPoint();
        control.setTaskState(TaskState::DONE);
        return;
    }

    CMapGrid mapSnapshot = control.getMapSnapshot();
    planner.setMap(mapSnapshot, ROBOT_RADIUS_CELLS);

    CPoint staging(0.0, 0.0);
    std::vector<CPoint> path;
    if (!findApproachPath(cylinderPos, goalPos, robotPose, staging, path)) {
        INFO("No reachable approach path behind cylinder yet");
        control.setPath(std::vector<CPoint>());
        return;
    }

    control.setStagingPoint(staging);

    const double distToStaging = std::hypot(staging.x - robotPose.x, staging.y - robotPose.y);
    if (distToStaging < 0.20) {
        // CControl is aligning in place at staging; do not overwrite the path.
        return;
    }

    INFO("Approach path planned to staging [" << staging.x << ", " << staging.y
         << "] (" << path.size() << " waypoints)");
    control.setPath(path);
}

bool CExploration::findApproachPath(const CPoint &cylinderPos,
                                    const CPoint &goalPos,
                                    const CPose &robotPose,
                                    CPoint &stagingOut,
                                    std::vector<CPoint> &pathOut) {
    const double dx = goalPos.x - cylinderPos.x;
    const double dy = goalPos.y - cylinderPos.y;
    const double pushAngle = std::atan2(dy, dx);
    const double behindAngle = pushAngle + M_PI;

    const double distances[] = {0.78, 0.72, 0.85, 0.66, 0.95};
    const double angleOffsets[] = {0.0, 0.25, -0.25, 0.50, -0.50};

    CMapGrid &inflatedMap = planner.getMap();
    for (size_t a = 0; a < sizeof(angleOffsets) / sizeof(angleOffsets[0]); ++a) {
        const double angle = behindAngle + angleOffsets[a];
        const size_t dLimit = (a == 0) ? (sizeof(distances) / sizeof(distances[0])) : 1;
        for (size_t d = 0; d < dLimit; ++d) {
            const CPoint candidate(
                cylinderPos.x + distances[d] * std::cos(angle),
                cylinderPos.y + distances[d] * std::sin(angle)
            );
            const int cx = inflatedMap.worldToCellX(candidate.x);
            const int cy = inflatedMap.worldToCellY(candidate.y);
            if (!inflatedMap.isInside(cx, cy)) continue;
            if (inflatedMap.getCell(cx, cy) >= OCCUPIED_THRESHOLD) continue;

            std::vector<CPoint> candidatePath = planPathToCell(cx, cy, robotPose);
            if (!candidatePath.empty()) {
                stagingOut = candidate;
                pathOut = candidatePath;
                return true;
            }
        }
    }
    return false;
}


bool CExploration::pickNearestFrontier(const std::vector<CFrontier> &frontiers,
                                         const CPose &robotPose,
                                         CFrontier &nearestOut) {
    CMapGrid &map = planner.getMap();
    const std::pair<int, int> robot = robotCell(robotPose);
    const std::vector<int> costs = planner.costsFrom(robot.first, robot.second);
    const int width = map.getWidth();
    bool found = false;
    int nearestCost = CPlanner::UNREACHABLE;
    for (const CFrontier &frontier : frontiers) {
        const int cost = costs[frontier.y * width + frontier.x];
        if (cost < nearestCost) {
            nearestCost = cost;
            nearestOut = frontier;
            found = true;
        }
    }
    return found;
}


std::vector<CPoint> CExploration::planPathToCell(int targetX, int targetY, const CPose &robotPose) {
    const std::pair<int, int> robot = robotCell(robotPose);
    const RobotPath smoothed = planner.plan(robot.first, robot.second, targetX, targetY).second;

    CMapGrid &map = planner.getMap();
    const double cellSize = map.getCellSize();

    std::vector<CPoint> waypoints;
    for (auto cell = smoothed.rbegin(); cell != smoothed.rend(); ++cell) {
        waypoints.emplace_back(map.getPosX(cell->first) + cellSize / 2.0,
                               map.getPosY(cell->second) + cellSize / 2.0);
    }
    return waypoints;
}

std::pair<int, int> CExploration::robotCell(const CPose &robotPose) {
    CMapGrid &map = planner.getMap();
    return {map.worldToCellX(robotPose.x), map.worldToCellY(robotPose.y)};
}


