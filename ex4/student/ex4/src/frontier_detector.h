/*
 * File name: frontier_detector.h
 *
 * Frontier detection for exploration: free cells next to unknown space,
 * grouped into connected regions.
 */

#ifndef IMR_FRONTIER_DETECTOR
#define IMR_FRONTIER_DETECTOR

#include <vector>

#include "map_grid.h"

namespace imr {

/**
    One frontier region: the goal cell (the region's cell closest to its
    centroid, so it lies on the frontier) and the region size in cells.
*/
struct CFrontier {
    int x;
    int y;
    int size;
};

class CFrontierDetector {
public:
    /**
        @param map  map to search; use the inflated planning map so that
                    frontiers the robot cannot reach are ignored
    */
    explicit CFrontierDetector(CMapGrid &map);

    /**
        @return frontier regions; regions smaller than MIN_FRONTIER_CELLS are dropped
    */
    std::vector<CFrontier> detect();

private:
    struct GridCell {
        int x;
        int y;
    };

    CMapGrid &map;
    int width;
    int height;
    std::vector<bool> isFrontier;
    std::vector<bool> visited;

    int index(int x, int y) const;
    bool inside(int x, int y) const;
    bool isFree(int x, int y);
    bool isUnknown(int x, int y);
    bool touchesUnknown(int x, int y);

    void markFrontierCells();
    std::vector<GridCell> collectRegion(GridCell seed);
    static GridCell cellClosestToCentroid(const std::vector<GridCell> &region);
};

}

#endif
