/*
 * File name: control.cc
 * Date:      2018-11-27
 * Author:    Miroslav Kulich
 */
#include "control.h"

#include <unistd.h> //usleep
#include <fstream>
#include <cmath>

#include "canvas.h"
#include "imr-h/logging.h"
#include "imr-h/imr_exceptions.h"
#include "snd.h"
#include "occupancy_grid_updater.h"


enum CellStates {
    OCCUPIED,
    UNDEFINED,
    EMPTY,
};


using namespace imr;

namespace {
    constexpr double WAYPOINT_REACHED_DISTANCE = 0.15;

    double distance(const CPose &pose, const CPoint &point) {
        return std::hypot(point.x - pose.x, point.y - pose.y);
    }

    double direction(const CPoint &from, const CPoint &to) {
        return std::atan2(to.y - from.y, to.x - from.x);
    }
} // namespace


/// ----------------------------------------------------------------------------
/// Class CControl

/// ----------------------------------------------------------------------------
CControl::CControl(CMapGrid &map) : quit(false), map(map) {
}

/// ----------------------------------------------------------------------------
CControl::~CControl() {
    stop();
}

/// ----------------------------------------------------------------------------
void CControl::stop(void) {
    std::lock_guard<std::mutex> lk(mtx);
    quit = true;
}

/// - public method ---------------------------------------------------------
void CControl::main(void) {
    CRobotClientConfiguration cfg;
    cfg.waitForInitialization = true;
    robot.enableRequestResponseServices();
    //robot.setAsyncMode();
    if (!robot.initialize(&cfg)) {
        std::cerr << "Failed to initialize robot!" << std::endl;
        return;
    }
    std::cerr << "Robot initialized." << std::endl;

    bool res = robot.getLaserSensorConfiguration(lacfg);
    if (lacfg.maxRange <= 0.0) {
        // SICK LMS1xx driver reports maxRange = -1 and leaves x/y/z uninitialized
        lacfg.maxRange = 5.0;
        lacfg.x = 0.0;
        lacfg.y = 0.0;
        lacfg.z = 0.0;
    }

    std::cout << "Res " << res << std::endl;
    std::cout << "Range " << lacfg.maxRange << std::endl;
    std::cout << "Angle resolution " << lacfg.angularResolution << std::endl;
    std::cout << "Min angle " << lacfg.minAngle << std::endl;
    std::cout << "Count " << lacfg.scanSampleCount << std::endl;
    std::cout << "Frequency " << lacfg.frequency << std::endl;

    imr::CCanvas &canvas = imr::CCanvas::getInstance();

    // draw a map
    canvas.draw(map);


    bool q = quit;

    CPose pose{0.0, 0.0, 0.0};
    CLaserScan scan;
    SNDNavigation snd(robot);


    while (!q) {
        bool fresh = false;
        if (robot.isFresh(ROBOT_DATA_ODOMETRY)) {
            if (robot.getOdometry(pose)) {
                if (!hasPose) {
                    const double cellSize = map.getPosX(1) - map.getPosX(0);
                    offsetX = (map.getWidth() * cellSize) / 2.0 - pose.x;
                    offsetY = (map.getHeight() * cellSize) / 2.0 - pose.y;
                }
                pose.x += offsetX;
                pose.y += offsetY;
                {
                    std::lock_guard<std::mutex> lock(poseMutex);
                    latestPose = pose;
                    hasPose = true;
                }
                std::cout << "odometry: [" << pose.x << ", " << pose.y << ", " << pose.heading << "]" << std::endl;
                recordTrajectory(pose);
            }
            fresh = true;
        }
        if (robot.isFresh(ROBOT_DATA_LASER)) {
            if (robot.getLaserSensorData(scan) && hasPose) {
                std::cout << "scan " << scan.range.size() << std::endl;
                updateMap(pose, scan);
                canvas.draw(map);
            }
            fresh = true;

            if (hasPose) {
                followPath(pose, snd);
                drawPaths(canvas, pose);
                canvas.redraw();
            }
        }
        if (!fresh) {
            usleep(100000);
        }

        std::lock_guard<std::mutex> lk(mtx);
        q = quit;
    }
}


bool CControl::getPose(CPose &pose) {
    std::lock_guard<std::mutex> lock(poseMutex);
    if (!hasPose) return false;
    pose = latestPose;
    return true;
}

void CControl::setPath(const std::vector<CPoint> &waypoints) {
    std::lock_guard<std::mutex> lock(pathMutex);
    path = waypoints;
    nextWaypoint = path.size() > 1 ? 1 : 0;
}

void CControl::followPath(const CPose &pose, SNDNavigation &snd) {
    CPoint target;
    double targetHeading;
    bool isFinalWaypoint;
    {
        std::lock_guard<std::mutex> lock(pathMutex);
        while (nextWaypoint < path.size() && distance(pose, path[nextWaypoint]) < WAYPOINT_REACHED_DISTANCE) {
            ++nextWaypoint;
        }
        if (nextWaypoint >= path.size()) {
            robot.setVelocities(0.0, 0.0);
            return;
        }

        target = path[nextWaypoint];
        isFinalWaypoint = nextWaypoint + 1 == path.size();

        targetHeading = isFinalWaypoint
                            ? (nextWaypoint > 0 ? direction(path[nextWaypoint - 1], target) : pose.heading)
                            : direction(target, path[nextWaypoint + 1]);
    }
    snd.GoTo(target.x - offsetX, target.y - offsetY, targetHeading, isFinalWaypoint);
}

void CControl::recordTrajectory(const CPose &pose) {
    const double cellSize = map.getPosX(1) - map.getPosX(0);
    const CPoint position(pose.x, pose.y);
    if (trajectory.empty() || std::hypot(position.x - trajectory.back().x,
                                         position.y - trajectory.back().y) >= cellSize) {
        trajectory.push_back(position);
    }
}

void CControl::drawPaths(CCanvas &canvas, const CPose &pose) {
    const double cellSize = map.getPosX(1) - map.getPosX(0);
    auto drawSegment = [&](const CPoint &from, const CPoint &to, Color color) {
        canvas.drawLine(static_cast<int>(from.x / cellSize), static_cast<int>(from.y / cellSize),
                        static_cast<int>(to.x / cellSize), static_cast<int>(to.y / cellSize), color);
    };

    canvas.clearLines();

    for (size_t i = 1; i < trajectory.size(); ++i) {
        drawSegment(trajectory[i - 1], trajectory[i], Color::Blue);
    }

    std::lock_guard<std::mutex> lock(pathMutex);
    CPoint previous(pose.x, pose.y);
    for (size_t i = nextWaypoint; i < path.size(); ++i) {
        drawSegment(previous, path[i], Color::Red);
        previous = path[i];
    }
}

CMapGrid CControl::getMapSnapshot() {
    std::lock_guard<std::mutex> lock(mapMutex);
    return map;
}

void CControl::updateMap(const CPose &pose, const CLaserScan &scan) {
    std::lock_guard<std::mutex> lock(mapMutex);
    COccupancyGridUpdater(map, lacfg).integrateScan(pose, scan);
}
