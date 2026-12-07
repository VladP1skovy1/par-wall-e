/*
 * File name: exploration.h
 * Date:      2018-11-27
 * Author:    Miroslav Kulich
 */

#ifndef __EXPLORATION_H__
#define __EXPLORATION_H__

#include <mutex>
#include <vector>

// #include "robot_types.h"
#include "map_grid.h"
#include "planner.h"
#include "control.h"
#include "frontier_detector.h"

/**
    Class of exploration represents another thread, which is executed
    simultaneously with robot control and data acquisition. It is
    supposed to seek frontiers, plan new path for robot in dynamicaly
    changing map and give new objectives to the robot.
*/


namespace imr {

// Obstacle inflation radius in cells (map is 0.05 m/cell -> 6 cells = 0.30 m).
// Should be >= robot radius (0.178 m) + safety margin so smoothed paths clear corners.
constexpr int ROBOT_RADIUS_CELLS = 6;




class CExploration  {

    public:
        /**
            Constructor for exploration class. The class needs a robot, which it
            will control, a map to which it will write new data (explored space)
            and basic configuration. Method assigns parameters to private variables

            @param cfg  exploration configuration
            @param gridMap  a clear map
            @param robot    instance of controlled robot
        */
        CExploration(CMapGrid& gridMap, CControl &control);
        ~CExploration();

        /**
            Stop the exploration. This method only locks the mutex (ScopedLock)
            and sets quit variable to true
        */
        void stop(void);

        /**
            Main method of this class for users. Here the controll loop is implemented.
            User shall seek the frontiers, make new plan and pass the new plan to
            the robot and many other useful stuff.
        */
        void main(void);

    private:
        CControl &control;            // robot controlled by the instance (allows acces to the robot to change the plan, read data etc.)
        CMapGrid& gridMap;        // map of the environment, explored world
        bool quit;                // quit flag - if set to true, threadBody is stopped
        std::mutex mtx;                // mutex for quit flag
        CPlanner planner;          // holds the inflated planning map

        void runSearching(const CPose &robotPose);
        void runApproaching(const CPose &robotPose);

        bool findApproachPath(const CPoint &cylinderPos,
                              const CPoint &goalPos,
                              const CPose &robotPose,
                              CPoint &stagingOut,
                              std::vector<CPoint> &pathOut);

        /**
            Picks the frontier with the shortest path from the robot over the
            inflated map. Frontiers with no path are skipped.
            @return false if no frontier is reachable
        */
        bool pickNearestFrontier(const std::vector<CFrontier> &frontiers,
                                 const CPose &robotPose,
                                 CFrontier &nearestOut);

        /**
            Plans a smoothed path from the robot to the target cell.
            @return waypoints in world coordinates, robot first; empty if no path
        */
        std::vector<CPoint> planPathToCell(int targetX, int targetY, const CPose &robotPose);

        std::pair<int, int> robotCell(const CPose &robotPose);
};

} //namespace imr
#endif

/* end of exploration.h */
