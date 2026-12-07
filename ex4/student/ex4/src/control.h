/*
 * File name: control.h
 * Date:      2018-11-27
 * Author:    Miroslav Kulich
 */

#ifndef __ROBOT_H__
#define __ROBOT_H__

#include <vector>
#include <mutex>

#include "map_grid.h"
#include "point.h"
#include "task_state.h"
#include "cylinder_detector.h"
#include "robot_client/robot_client.h"

class SNDNavigation;

/**
    Class CControl provides communication with the robot (in simulator or the
    real one). Position and other sensor data are available here. Also the
    commands for SND driver (robot motion controller) are send from here.
*/

namespace imr {

class CCanvas;

class CControl {


    public:

        /**
            Constructor. Initialze all sensors and drivers. After initialization
            the variables are checked, if everything was successful.
        */
        CControl(CMapGrid &map, const CPoint &goal = CPoint(DEFAULT_GOAL_X, DEFAULT_GOAL_Y));

        /**
            Destructor.
        */
        ~CControl();

        /**
            Request to stop the control loop. Flag quit is set to true. When this
            is recognized in navigation loop, it stops.
        */
        void stop(void);




        /**
            Thread execution method. Whenever the execution of the thread (robot)
            is called, this method is raised. In this case threadBody calls a
            navigation method where the robot is controlled.

            Main control loop. Position and sensors are read here and robot motion
            is driven from here.

            Implement YOUR own control law here.
            The main idea what happens in this method is following:
                - Read and update robot's position
                - Read laser data and update your map (occupancy grid)
                - The first two steps provide new data for planner
                - Read current plan (output from the planner)
                - Drive robot to next node from the plan
        */
        void main(void);

        /**
            Thread-safe copy of the current occupancy grid (for the planner).
        */
        CMapGrid getMapSnapshot();

        /**
            Thread-safe copy of the latest odometry pose.
            @return false if no odometry has been received yet
        */
        bool getPose(CPose &pose);

        /**
            Replaces the path the robot follows. Waypoints are in world
            coordinates [m], ordered from the robot to the goal. An empty
            path stops the robot.
        */
        void setPath(const std::vector<CPoint> &waypoints);

        const CPoint &getGoal() const;

        TaskState getTaskState();
        void setTaskState(TaskState state);
        void setSearchRotation(bool enabled);

        /**
            Thread-safe copy of the confirmed cylinder center in world (odometry) coordinates.
            @return false if the cylinder has not been confirmed yet
        */
        bool getCylinderPosition(CPoint &pos);
        bool getCylinderStatus(CPoint &pos, bool &visibleNow, int &missedScans);

        void setStagingPoint(const CPoint &point);
        void clearStagingPoint();
        bool getStagingPoint(CPoint &point);


    private:
        bool quit;        // Flag of quit request
        CMapGrid &map;    // map used during exploration
        std::mutex mtx;         // mutex to lock the quit variable
        std::mutex mapMutex;    // guards map between control and exploration threads
        std::mutex poseMutex;   // guards latestPose
        CPose latestPose;
        bool hasPose = false;

        std::mutex pathMutex;   // guards path and nextWaypoint
        std::vector<CPoint> path;
        size_t nextWaypoint = 0;

        const CPoint goal;
        std::mutex stateMutex;
        TaskState taskState = TaskState::SEARCHING;
        bool searchRotation = false;

        CCylinderDetector cylinderDetector;
        CCylinderTracker cylinderTracker;
        std::mutex cylinderMutex;
        CPoint latestCylinder;
        bool hasCylinder = false;
        bool cylinderVisibleNow = false;
        int cylinderMissedScans = 0;

        std::mutex stagingMutex;
        CPoint stagingPoint;
        bool hasStagingPoint = false;

        std::vector<CPoint> trajectory;  // driven path, used by the control thread only
        CRobotClient robot;
        CLaserSensorConfiguration lacfg;

        /**
            Fuses one laser scan into the occupancy grid (Bayes update with
            the laser sensor model from the mapping lecture).
        */
        void updateMap(const CPose &pose, const CLaserScan &scan);

        /**
            Detects and tracks the target cylinder in the latest laser scan.
        */
        void updateCylinderDetection(const CPose &pose, const CLaserScan &scan);

        /**
            Executes motion control according to the current TaskState.
        */
        void executeStateBehavior(const CPose &pose, SNDNavigation &snd);

        /**
            Rotates the robot in place toward the cylinder->goal push direction
            once it has arrived at the staging point.
        */
        void alignAtStaging(const CPose &pose, const CPoint &cylinderPos);

        /**
            Closed-loop controller that pushes the cylinder toward the goal
            using live laser-detected cylinder observations.
        */
        void pushControl(const CPose &pose);

        /**
            Drives the robot along the path: passes the next waypoint to SND
            and moves on to the following one once the robot is close enough.
            @return true if a waypoint was actively pursued
        */
        bool followPath(const CPose &pose, SNDNavigation &snd);

        /**
            Remembers where the robot has driven (one point per map cell).
        */
        void recordTrajectory(const CPose &pose);

        /**
            Draws the driven trajectory (blue) and the remaining planned
            path from the robot to the goal (red).
        */
        void drawPaths(CCanvas &canvas, const CPose &pose);

};

} //end namespace imr

#endif

/* end of robot.h */
