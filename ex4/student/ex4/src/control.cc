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
    constexpr double STAGING_REACHED_DISTANCE = 0.18;
    constexpr double SEARCH_SPIN_ANGULAR_VEL = 0.4;
    constexpr double ALIGN_ANGULAR_GAIN = 1.8;
    constexpr double ALIGN_MAX_ANGULAR_VEL = 0.8;
    constexpr double ALIGN_TOLERANCE_RAD = 0.10;

    constexpr double PUSH_CONTACT_DIST = 0.54;
    constexpr double PUSH_AIM_STANDOFF = 0.48;
    constexpr double PUSH_AXIS_CORRECTION_GAIN = 1.25;
    constexpr double PUSH_SPEED_MAX = 0.22;
    constexpr double PUSH_ANGULAR_GAIN = 1.8;
    constexpr double PUSH_MAX_ANGULAR_VEL = 0.7;
    constexpr double PUSH_ROTATE_ONLY_ERROR_RAD = 0.45;
    constexpr double MAX_PUSH_AXIS_ERROR_RAD = 0.45;
    constexpr double MAX_PUSH_SEPARATION = 1.15;
    constexpr int MAX_PUSH_MISSED_SCANS = 10;

    double clampValue(double value, double low, double high) {
        return std::max(low, std::min(value, high));
    }

    double normalizeAngle(double angle) {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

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
CControl::CControl(CMapGrid &map, const CPoint &goal)
    : quit(false), map(map), goal(goal) {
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

    std::cout << "Res " << res << std::endl;
    std::cout << "Range " << lacfg.maxRange << std::endl;
    std::cout << "Angle resolution " << lacfg.angularResolution << std::endl;
    std::cout << "Min angle " << lacfg.minAngle << std::endl;
    std::cout << "Count " << lacfg.scanSampleCount << std::endl;
    std::cout << "Frequency " << lacfg.frequency << std::endl;

    imr::CCanvas &canvas = imr::CCanvas::getInstance();

    // draw a map
    canvas.draw(map);
    canvas.clearLines();
    canvas.drawCross(map.worldToCellX(goal.x), map.worldToCellY(goal.y), Color::Lime);
    canvas.redraw();


    bool q = quit;

    CPose pose;
    bool localHasPose = false;
    CLaserScan scan;
    SNDNavigation snd(robot);


    while (!q) {
        bool fresh = false;
        if (robot.isFresh(ROBOT_DATA_ODOMETRY)) {
            if (robot.getOdometry(pose)) {
                localHasPose = true;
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
            if (robot.getLaserSensorData(scan) && localHasPose) {
                std::cout << "scan " << scan.range.size() << std::endl;
                updateCylinderDetection(pose, scan);
                if (getTaskState() != TaskState::PUSHING) {
                    updateMap(pose, scan);
                }
                canvas.draw(map);

                executeStateBehavior(pose, snd);
                drawPaths(canvas, pose);
                canvas.redraw();
            }
            fresh = true;
        }
        if (!fresh) {
            usleep(100000);
        }

        std::lock_guard<std::mutex> lk(mtx);
        q = quit;
    }

    robot.setVelocities(0.0, 0.0);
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
    nextWaypoint = 0;
}

const CPoint &CControl::getGoal() const {
    return goal;
}

TaskState CControl::getTaskState() {
    std::lock_guard<std::mutex> lock(stateMutex);
    return taskState;
}

void CControl::setTaskState(TaskState state) {
    std::lock_guard<std::mutex> lock(stateMutex);
    if (taskState != state) {
        INFO("State transition: " << taskStateName(taskState) << " -> " << taskStateName(state));
        taskState = state;
        if (taskState != TaskState::SEARCHING) {
            searchRotation = false;
        }
    }
}

void CControl::setSearchRotation(bool enabled) {
    std::lock_guard<std::mutex> lock(stateMutex);
    searchRotation = enabled;
}

bool CControl::getCylinderPosition(CPoint &pos) {
    std::lock_guard<std::mutex> lock(cylinderMutex);
    if (!hasCylinder) return false;
    pos = latestCylinder;
    return true;
}

bool CControl::getCylinderStatus(CPoint &pos, bool &visibleNow, int &missedScans) {
    std::lock_guard<std::mutex> lock(cylinderMutex);
    if (!hasCylinder) return false;
    pos = latestCylinder;
    visibleNow = cylinderVisibleNow;
    missedScans = cylinderMissedScans;
    return true;
}

void CControl::setStagingPoint(const CPoint &point) {
    std::lock_guard<std::mutex> lock(stagingMutex);
    stagingPoint = point;
    hasStagingPoint = true;
}

void CControl::clearStagingPoint() {
    std::lock_guard<std::mutex> lock(stagingMutex);
    hasStagingPoint = false;
}

bool CControl::getStagingPoint(CPoint &point) {
    std::lock_guard<std::mutex> lock(stagingMutex);
    if (!hasStagingPoint) return false;
    point = stagingPoint;
    return true;
}

void CControl::executeStateBehavior(const CPose &pose, SNDNavigation &snd) {
    TaskState state = TaskState::SEARCHING;
    bool spinSearch = false;
    {
        std::lock_guard<std::mutex> lock(stateMutex);
        state = taskState;
        spinSearch = searchRotation;
    }

    switch (state) {
        case TaskState::SEARCHING:
            if (!followPath(pose, snd) && spinSearch) {
                robot.setVelocities(0.0, SEARCH_SPIN_ANGULAR_VEL);
            }
            break;
        case TaskState::APPROACHING: {
            CPoint staging(0.0, 0.0);
            CPoint cylinderPos(0.0, 0.0);
            if (getStagingPoint(staging) && getCylinderPosition(cylinderPos) &&
                distance(pose, staging) < STAGING_REACHED_DISTANCE) {
                alignAtStaging(pose, cylinderPos);
            } else {
                followPath(pose, snd);
            }
            break;
        }
        case TaskState::PUSHING:
            pushControl(pose);
            break;
        case TaskState::DONE:
            robot.setVelocities(0.0, 0.0);
            break;
    }
}

void CControl::alignAtStaging(const CPose &pose, const CPoint &cylinderPos) {
    const double pushHeading = direction(cylinderPos, goal);
    const double headingError = normalizeAngle(pushHeading - pose.heading);

    if (std::abs(headingError) <= ALIGN_TOLERANCE_RAD) {
        robot.setVelocities(0.0, 0.0);
        setPath(std::vector<CPoint>());
        clearStagingPoint();
        setTaskState(TaskState::PUSHING);
        return;
    }

    const double angularVel = clampValue(ALIGN_ANGULAR_GAIN * headingError,
                                         -ALIGN_MAX_ANGULAR_VEL,
                                         ALIGN_MAX_ANGULAR_VEL);
    robot.setVelocities(0.0, angularVel);
}

void CControl::pushControl(const CPose &pose) {
    CPoint cylinderPos(0.0, 0.0);
    bool visibleNow = false;
    int missedScans = 0;
    if (!getCylinderStatus(cylinderPos, visibleNow, missedScans) ||
        missedScans > MAX_PUSH_MISSED_SCANS) {
        WARN("Lost cylinder during PUSHING, re-approaching");
        robot.setVelocities(0.0, 0.0);
        setTaskState(TaskState::APPROACHING);
        return;
    }

    const double distToGoal = std::hypot(goal.x - cylinderPos.x, goal.y - cylinderPos.y);
    if (distToGoal <= GOAL_REACHED_TOLERANCE) {
        INFO("Cylinder reached goal [" << goal.x << ", " << goal.y << "]!");
        robot.setVelocities(0.0, 0.0);
        setTaskState(TaskState::DONE);
        return;
    }

    const double pushHeading = direction(cylinderPos, goal);
    const CPoint robotPt(pose.x, pose.y);
    const double cylBearing = direction(robotPt, cylinderPos);
    const double axisError = normalizeAngle(cylBearing - pushHeading);
    const double robotToCylDist = distance(pose, cylinderPos);

    if (std::abs(axisError) > MAX_PUSH_AXIS_ERROR_RAD || robotToCylDist > MAX_PUSH_SEPARATION) {
        WARN("Cylinder off push axis (err=" << axisError << " rad, dist=" << robotToCylDist
             << " m), re-approaching");
        robot.setVelocities(0.0, 0.0);
        setTaskState(TaskState::APPROACHING);
        return;
    }

    double desiredHeading = pushHeading;
    if (robotToCylDist > PUSH_CONTACT_DIST) {
        // Closing the remaining gap: steer toward the point right behind the cylinder.
        const double ux = std::cos(pushHeading);
        const double uy = std::sin(pushHeading);
        const CPoint behindPoint(cylinderPos.x - PUSH_AIM_STANDOFF * ux,
                                 cylinderPos.y - PUSH_AIM_STANDOFF * uy);
        desiredHeading = (distance(pose, behindPoint) > 0.08)
                             ? direction(robotPt, behindPoint)
                             : cylBearing;
    } else {
        // In contact: bias heading slightly toward the cylinder side to stay centered behind it.
        desiredHeading = normalizeAngle(pushHeading + PUSH_AXIS_CORRECTION_GAIN * axisError);
    }

    const double headingError = normalizeAngle(desiredHeading - pose.heading);
    const double angularVel = clampValue(PUSH_ANGULAR_GAIN * headingError,
                                         -PUSH_MAX_ANGULAR_VEL,
                                         PUSH_MAX_ANGULAR_VEL);

    double forwardVel = 0.0;
    if (std::abs(headingError) < PUSH_ROTATE_ONLY_ERROR_RAD) {
        const double alignFactor = 1.0 - std::abs(headingError) / PUSH_ROTATE_ONLY_ERROR_RAD;
        forwardVel = PUSH_SPEED_MAX * (0.35 + 0.65 * alignFactor);
    }

    robot.setVelocities(forwardVel, angularVel);
}

bool CControl::followPath(const CPose &pose, SNDNavigation &snd) {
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
            return false;
        }

        target = path[nextWaypoint];
        isFinalWaypoint = nextWaypoint + 1 == path.size();

        targetHeading = isFinalWaypoint
                            ? (nextWaypoint > 0 ? direction(path[nextWaypoint - 1], target) : pose.heading)
                            : direction(target, path[nextWaypoint + 1]);
    }
    snd.GoTo(target.x, target.y, targetHeading, isFinalWaypoint);
    return true;
}

void CControl::recordTrajectory(const CPose &pose) {
    const double cellSize = map.getCellSize();
    const CPoint position(pose.x, pose.y);
    if (trajectory.empty() || std::hypot(position.x - trajectory.back().x,
                                         position.y - trajectory.back().y) >= cellSize) {
        trajectory.push_back(position);
    }
}

void CControl::drawPaths(CCanvas &canvas, const CPose &pose) {
    auto drawSegment = [&](const CPoint &from, const CPoint &to, Color color) {
        canvas.drawLine(map.worldToCellX(from.x), map.worldToCellY(from.y),
                        map.worldToCellX(to.x), map.worldToCellY(to.y), color);
    };

    canvas.clearLines();

    for (size_t i = 1; i < trajectory.size(); ++i) {
        drawSegment(trajectory[i - 1], trajectory[i], Color::Blue);
    }

    {
        std::lock_guard<std::mutex> lock(pathMutex);
        CPoint previous(pose.x, pose.y);
        for (size_t i = nextWaypoint; i < path.size(); ++i) {
            drawSegment(previous, path[i], Color::Red);
            previous = path[i];
        }
    }

    CPoint cylinderPos(0.0, 0.0);
    if (getCylinderPosition(cylinderPos)) {
        canvas.drawCross(map.worldToCellX(cylinderPos.x), map.worldToCellY(cylinderPos.y), Color::Orange);
    }

    CPoint staging(0.0, 0.0);
    if (getStagingPoint(staging)) {
        canvas.drawCross(map.worldToCellX(staging.x), map.worldToCellY(staging.y), Color::Cyan);
    }

    canvas.drawCross(map.worldToCellX(goal.x), map.worldToCellY(goal.y), Color::Lime);
}

CMapGrid CControl::getMapSnapshot() {
    std::lock_guard<std::mutex> lock(mapMutex);
    return map;
}

void CControl::updateMap(const CPose &pose, const CLaserScan &scan) {
    std::lock_guard<std::mutex> lock(mapMutex);
    COccupancyGridUpdater(map, lacfg).integrateScan(pose, scan);
}

void CControl::updateCylinderDetection(const CPose &pose, const CLaserScan &scan) {
    CylinderObservation obs;
    const bool detected = cylinderDetector.detect(pose, scan, lacfg, obs);
    const bool wasConfirmed = cylinderTracker.isConfirmed();
    cylinderTracker.update(detected, obs);

    if (!wasConfirmed && cylinderTracker.isConfirmed()) {
        const CPoint pos = cylinderTracker.getPosition();
        INFO("Cylinder confirmed at [" << pos.x << ", " << pos.y << "]");
    }

    std::lock_guard<std::mutex> lock(cylinderMutex);
    hasCylinder = cylinderTracker.isConfirmed();
    cylinderVisibleNow = cylinderTracker.isVisibleNow();
    cylinderMissedScans = cylinderTracker.getMissedScans();
    if (hasCylinder) {
        latestCylinder = cylinderTracker.getPosition();
    }
}
