#ifndef IMR_OCCUPANCY_GRID_UPDATER
#define IMR_OCCUPANCY_GRID_UPDATER

#include "map_grid.h"
#include "robot_client/robot_client.h"

namespace imr {
    class COccupancyGridUpdater {
    public:
        COccupancyGridUpdater(CMapGrid &map, const CLaserSensorConfiguration &laser);

        void integrateScan(const CPose &robotPose, const CLaserScan &scan);

    private:
        struct WorldPoint {
            double x;
            double y;
        };

        struct LaserBeam;

        CMapGrid &map;
        const CLaserSensorConfiguration &laser;

        void integrateBeam(const LaserBeam &beam);

        WorldPoint laserPositionInWorld(const CPose &robotPose) const;

        double cellSize() const;
    };
}

#endif
