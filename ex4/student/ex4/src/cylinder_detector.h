/*
 * File name: cylinder_detector.h
 *
 * Detects a cylinder of known radius in 2D laser scan data using
 * jump-distance clustering, fixed-radius Gauss-Newton circle fitting,
 * and arc-vs-line geometric validation.
 */

#ifndef IMR_CYLINDER_DETECTOR
#define IMR_CYLINDER_DETECTOR

#include <vector>

#include "point.h"
#include "robot/laser_sensor.h"
#include "robot/pose.h"
#include "task_state.h"

namespace imr {

struct CylinderObservation {
    CPoint center;
    double residualRms;
    int pointCount;
};

class CCylinderDetector {
public:
    explicit CCylinderDetector(double radius = CYLINDER_RADIUS);

    /**
        Scans laser hits for a circular arc matching the expected cylinder radius.
        @return true if a valid cylinder candidate was found; fills bestOut with
                the lowest-residual candidate in world (odometry) coordinates.
    */
    bool detect(const CPose &robotPose,
                const CLaserScan &scan,
                const CLaserSensorConfiguration &laserCfg,
                CylinderObservation &bestOut) const;

private:
    double targetRadius;

    std::vector<std::vector<CPoint> > segmentClusters(
        const CPose &robotPose,
        const CLaserScan &scan,
        const CLaserSensorConfiguration &laserCfg,
        CPoint &laserOriginOut) const;

    bool evaluateCluster(const std::vector<CPoint> &cluster,
                         const CPoint &laserOrigin,
                         CylinderObservation &observationOut) const;

    bool fitFixedRadiusCircle(const std::vector<CPoint> &cluster,
                              const CPoint &laserOrigin,
                              CPoint &centerOut,
                              double &rmsErrorOut) const;

    static double lineFitRms(const std::vector<CPoint> &cluster);
    static double arcAngularSpan(const std::vector<CPoint> &cluster, const CPoint &center);
};

/**
    Smooths single-scan detections and requires consecutive consistent hits
    before reporting the cylinder as confirmed.
*/
class CCylinderTracker {
public:
    CCylinderTracker();

    void update(bool detected, const CylinderObservation &observation);

    bool isConfirmed() const;
    bool isVisibleNow() const;
    CPoint getPosition() const;
    int getMissedScans() const;

private:
    bool confirmed;
    bool visibleNow;
    CPoint position;
    CPoint candidate;
    int candidateHits;
    int missedScans;
};

} // namespace imr

#endif
