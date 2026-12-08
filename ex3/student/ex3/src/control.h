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
        CControl(CMapGrid &map);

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


    private:
        bool quit;        // Flag of quit request
        CMapGrid &map;    // map used during exploration
        std::mutex mtx;         // mutex to lock the quit variable
        std::mutex mapMutex;    // guards map between control and exploration threads
        std::mutex poseMutex;   // guards latestPose
        CPose latestPose;
        bool hasPose = false;
        double offsetX = 0.0;
        double offsetY = 0.0;

        std::mutex pathMutex;   // guards path and nextWaypoint
        std::vector<CPoint> path;
        size_t nextWaypoint = 0;

        std::vector<CPoint> trajectory;  // driven path, used by the control thread only
        CRobotClient robot;
        CLaserSensorConfiguration lacfg;

        /**
            Fuses one laser scan into the occupancy grid (Bayes update with
            the laser sensor model from the mapping lecture).
        */
        void updateMap(const CPose &pose, const CLaserScan &scan);

        /**
            Drives the robot along the path: passes the next waypoint to SND
            and moves on to the following one once the robot is close enough.
        */
        void followPath(const CPose &pose, SNDNavigation &snd);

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
