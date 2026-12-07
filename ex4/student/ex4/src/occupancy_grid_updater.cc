#include "occupancy_grid_updater.h"

#include <algorithm>
#include <cmath>

using namespace imr;

namespace {
    constexpr double HIT_BAND_HALF_WIDTH = 0.1;
    constexpr double MIN_VALID_RANGE = 0.02;
    constexpr double MIN_LIKELIHOOD = 0.05;
    constexpr double MAX_LIKELIHOOD = 0.95;
    constexpr double MIN_OCCUPANCY = 0.01;
    constexpr double MAX_OCCUPANCY = 0.99;

    struct GridCell {
        int x;
        int y;

        bool operator==(const GridCell &other) const { return x == other.x && y == other.y; }
    };

    double square(double value) { return value * value; }

    bool isValidRange(double range) { return std::isfinite(range) && range > MIN_VALID_RANGE; }

    double clampValue(double value, double low, double high) {
        return std::max(low, std::min(value, high));
    }

    double bayesUpdate(double priorOccupancy, double likelihood) {
        const double occupiedWeight = likelihood * priorOccupancy;
        const double freeWeight = (1.0 - likelihood) * (1.0 - priorOccupancy);
        const double posterior = occupiedWeight / (occupiedWeight + freeWeight);
        return clampValue(posterior, MIN_OCCUPANCY, MAX_OCCUPANCY);
    }
}

struct COccupancyGridUpdater::LaserBeam {
    WorldPoint origin;
    double angle;
    double range;
    double maxRange;

    bool hitObstacle() const { return range < maxRange; }

    WorldPoint pointAt(double distance) const {
        return {origin.x + distance * std::cos(angle), origin.y + distance * std::sin(angle)};
    }

    double freeSpaceEvidence(double cellDistance) const {
        const bool beforeHit = cellDistance >= 0.0 && cellDistance <= range - HIT_BAND_HALF_WIDTH;
        return beforeHit ? 1.0 - square(cellDistance / range) : 0.0;
    }

    double obstacleEvidence(double cellDistance) const {
        const double offsetFromHit = cellDistance - range;
        const bool nearHit = std::abs(offsetFromHit) <= HIT_BAND_HALF_WIDTH;
        return hitObstacle() && nearHit ? 1.0 - square(offsetFromHit / HIT_BAND_HALF_WIDTH) : 0.0;
    }

    double measurementLikelihood(double cellDistance) const {
        const double likelihood =
                (1.0 + obstacleEvidence(cellDistance) - freeSpaceEvidence(cellDistance)) / 2.0;
        return clampValue(likelihood, MIN_LIKELIHOOD, MAX_LIKELIHOOD);
    }
};

COccupancyGridUpdater::COccupancyGridUpdater(CMapGrid &map, const CLaserSensorConfiguration &laser)
    : map(map), laser(laser) {
}

void COccupancyGridUpdater::integrateScan(const CPose &robotPose, const CLaserScan &scan) {
    const WorldPoint laserPosition = laserPositionInWorld(robotPose);
    const int beamCount = std::min<int>(scan.range.size(), laser.scanSampleCount);

    for (int beamIndex = 0; beamIndex < beamCount; ++beamIndex) {
        const double measuredRange = scan.range[beamIndex];
        if (!isValidRange(measuredRange)) continue;

        const LaserBeam beam{
            laserPosition,
            robotPose.heading + laser.minAngle + beamIndex * laser.angularResolution,
            std::min(measuredRange, laser.maxRange),
            laser.maxRange,
        };
        integrateBeam(beam);
    }
}

void COccupancyGridUpdater::integrateBeam(const LaserBeam &beam) {
    const double size = cellSize();
    const double traceLength = std::min(beam.range + HIT_BAND_HALF_WIDTH, beam.maxRange);
    const double stepLength = size / 2.0;

    auto toGridCell = [&](const WorldPoint &point, GridCell &cell) -> bool {
        cell = GridCell{map.worldToCellX(point.x), map.worldToCellY(point.y)};
        return map.isInside(cell.x, cell.y);
    };

    auto distanceToCellCenter = [&](const GridCell &cell) {
        const double centerX = map.getPosX(cell.x) + size / 2.0;
        const double centerY = map.getPosY(cell.y) + size / 2.0;
        return std::hypot(centerX - beam.origin.x, centerY - beam.origin.y);
    };

    bool hasPreviousCell = false;
    GridCell previousCell{0, 0};
    for (double distance = 0.0; distance <= traceLength; distance += stepLength) {
        GridCell cell{0, 0};
        if (!toGridCell(beam.pointAt(distance), cell)) break;
        if (hasPreviousCell && cell == previousCell) continue;
        previousCell = cell;
        hasPreviousCell = true;

        const double likelihood = beam.measurementLikelihood(distanceToCellCenter(cell));
        const double prior = map.getCell(cell.x, cell.y);
        map.setCell(cell.x, cell.y, bayesUpdate(prior, likelihood));
    }
}

COccupancyGridUpdater::WorldPoint COccupancyGridUpdater::laserPositionInWorld(const CPose &robotPose) const {
    const double cosHeading = std::cos(robotPose.heading);
    const double sinHeading = std::sin(robotPose.heading);
    return {
        robotPose.x + cosHeading * laser.x - sinHeading * laser.y,
        robotPose.y + sinHeading * laser.x + cosHeading * laser.y
    };
}

double COccupancyGridUpdater::cellSize() const { return map.getCellSize(); }


