/*
 * File name: cylinder_detector.cc
 */

#include "cylinder_detector.h"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace imr;

namespace {
    constexpr double MIN_VALID_RANGE = 0.05;
    constexpr double MAX_RANGE_MARGIN = 0.05;
    constexpr double CLUSTER_JUMP_THRESHOLD = 0.15;

    constexpr int MIN_CLUSTER_POINTS = 6;
    constexpr double MIN_CHORD_LENGTH = 0.12;
    constexpr double MAX_CHORD_MARGIN = 0.08;
    constexpr double MIN_ARC_SPAN_RAD = 0.60;

    constexpr double MAX_CIRCLE_RMS = 0.030;
    constexpr double MIN_LINE_RMS = 0.012;
    constexpr double MAX_CIRCLE_TO_LINE_RMS_RATIO = 0.50;

    constexpr int GAUSS_NEWTON_ITERS = 10;
    constexpr double GAUSS_NEWTON_STEP_TOL = 1e-5;

    constexpr int CONFIRM_HITS_REQUIRED = 3;
    constexpr double CONSISTENCY_DISTANCE = 0.25;
    constexpr double TRACK_SMOOTHING_ALPHA = 0.60;
    constexpr double MAX_SINGLE_FRAME_JUMP = 0.50;

    double distSq(const CPoint &a, const CPoint &b) {
        const double dx = a.x - b.x;
        const double dy = a.y - b.y;
        return dx * dx + dy * dy;
    }

    double dist(const CPoint &a, const CPoint &b) {
        return std::sqrt(distSq(a, b));
    }

    bool isValidBeam(double range, double maxRange) {
        return std::isfinite(range) &&
               range > MIN_VALID_RANGE &&
               range < (maxRange - MAX_RANGE_MARGIN);
    }

    CPoint initialCircleCenterGuess(const std::vector<CPoint> &cluster,
                                    const CPoint &laserOrigin,
                                    double radius) {
        const CPoint &first = cluster.front();
        const CPoint &last = cluster.back();
        const CPoint mid(0.5 * (first.x + last.x), 0.5 * (first.y + last.y));
        const double vx = last.x - first.x;
        const double vy = last.y - first.y;
        const double chord = std::sqrt(vx * vx + vy * vy);

        // Two candidate centers lie on the chord perpendicular bisector; pick the one behind the arc.
        if (chord > 1e-4 && chord < 2.0 * radius) {
            const double offset = std::sqrt(radius * radius - 0.25 * chord * chord);
            const double nx = -vy / chord;
            const double ny = vx / chord;
            const CPoint c1(mid.x + offset * nx, mid.y + offset * ny);
            const CPoint c2(mid.x - offset * nx, mid.y - offset * ny);
            return (distSq(c1, laserOrigin) > distSq(c2, laserOrigin)) ? c1 : c2;
        }

        const double dx = mid.x - laserOrigin.x;
        const double dy = mid.y - laserOrigin.y;
        const double len = std::sqrt(dx * dx + dy * dy);
        if (len > 1e-6) {
            return CPoint(mid.x + radius * dx / len, mid.y + radius * dy / len);
        }
        return mid;
    }
} // namespace

CCylinderDetector::CCylinderDetector(double radius) : targetRadius(radius) {
}

bool CCylinderDetector::detect(const CPose &robotPose,
                               const CLaserScan &scan,
                               const CLaserSensorConfiguration &laserCfg,
                               CylinderObservation &bestOut) const {
    CPoint laserOrigin(0.0, 0.0);
    const std::vector<std::vector<CPoint> > clusters =
            segmentClusters(robotPose, scan, laserCfg, laserOrigin);

    bool found = false;
    double bestRms = std::numeric_limits<double>::max();

    for (size_t i = 0; i < clusters.size(); ++i) {
        CylinderObservation candidate;
        if (evaluateCluster(clusters[i], laserOrigin, candidate) &&
            candidate.residualRms < bestRms) {
            bestRms = candidate.residualRms;
            bestOut = candidate;
            found = true;
        }
    }
    return found;
}

std::vector<std::vector<CPoint> > CCylinderDetector::segmentClusters(
        const CPose &robotPose,
        const CLaserScan &scan,
        const CLaserSensorConfiguration &laserCfg,
        CPoint &laserOriginOut) const {
    const double cosH = std::cos(robotPose.heading);
    const double sinH = std::sin(robotPose.heading);
    laserOriginOut = CPoint(
        robotPose.x + cosH * laserCfg.x - sinH * laserCfg.y,
        robotPose.y + sinH * laserCfg.x + cosH * laserCfg.y
    );

    const size_t beamCount = std::min(scan.range.size(),
                                      static_cast<size_t>(laserCfg.scanSampleCount));
    const double jumpSq = CLUSTER_JUMP_THRESHOLD * CLUSTER_JUMP_THRESHOLD;

    std::vector<std::vector<CPoint> > clusters;
    std::vector<CPoint> current;

    for (size_t i = 0; i < beamCount; ++i) {
        const double r = scan.range[i];
        if (!isValidBeam(r, laserCfg.maxRange)) {
            if (current.size() >= static_cast<size_t>(MIN_CLUSTER_POINTS)) {
                clusters.push_back(current);
            }
            current.clear();
            continue;
        }

        const double angle = robotPose.heading + laserCfg.minAngle +
                             static_cast<double>(i) * laserCfg.angularResolution;
        const CPoint point(
            laserOriginOut.x + r * std::cos(angle),
            laserOriginOut.y + r * std::sin(angle)
        );

        if (!current.empty() && distSq(current.back(), point) > jumpSq) {
            if (current.size() >= static_cast<size_t>(MIN_CLUSTER_POINTS)) {
                clusters.push_back(current);
            }
            current.clear();
        }
        current.push_back(point);
    }

    if (current.size() >= static_cast<size_t>(MIN_CLUSTER_POINTS)) {
        clusters.push_back(current);
    }
    return clusters;
}

bool CCylinderDetector::evaluateCluster(const std::vector<CPoint> &cluster,
                                        const CPoint &laserOrigin,
                                        CylinderObservation &observationOut) const {
    if (static_cast<int>(cluster.size()) < MIN_CLUSTER_POINTS) {
        return false;
    }

    const double chord = dist(cluster.front(), cluster.back());
    if (chord < MIN_CHORD_LENGTH || chord > (2.0 * targetRadius + MAX_CHORD_MARGIN)) {
        return false;
    }

    CPoint center(0.0, 0.0);
    double circleRms = 0.0;
    if (!fitFixedRadiusCircle(cluster, laserOrigin, center, circleRms)) {
        return false;
    }
    if (circleRms > MAX_CIRCLE_RMS) {
        return false;
    }

    // Reject straight walls or flat segments that happen to graze a circle of radius R.
    const double lineRms = lineFitRms(cluster);
    if (lineRms < MIN_LINE_RMS || circleRms > MAX_CIRCLE_TO_LINE_RMS_RATIO * lineRms) {
        return false;
    }

    // Center must lie behind the visible surface relative to the laser (rejects concave corners).
    double avgRange = 0.0;
    for (size_t i = 0; i < cluster.size(); ++i) {
        avgRange += dist(cluster[i], laserOrigin);
    }
    avgRange /= static_cast<double>(cluster.size());
    if (dist(center, laserOrigin) <= avgRange) {
        return false;
    }

    if (arcAngularSpan(cluster, center) < MIN_ARC_SPAN_RAD) {
        return false;
    }

    observationOut.center = center;
    observationOut.residualRms = circleRms;
    observationOut.pointCount = static_cast<int>(cluster.size());
    return true;
}

bool CCylinderDetector::fitFixedRadiusCircle(const std::vector<CPoint> &cluster,
                                             const CPoint &laserOrigin,
                                             CPoint &centerOut,
                                             double &rmsErrorOut) const {
    CPoint center = initialCircleCenterGuess(cluster, laserOrigin, targetRadius);

    for (int iter = 0; iter < GAUSS_NEWTON_ITERS; ++iter) {
        double jtJ00 = 0.0;
        double jtJ01 = 0.0;
        double jtJ11 = 0.0;
        double jtE0 = 0.0;
        double jtE1 = 0.0;

        for (size_t i = 0; i < cluster.size(); ++i) {
            const double dx = center.x - cluster[i].x;
            const double dy = center.y - cluster[i].y;
            const double r = std::sqrt(dx * dx + dy * dy);
            if (r < 1e-6) {
                continue;
            }
            const double ux = dx / r;
            const double uy = dy / r;
            const double err = r - targetRadius;

            jtJ00 += ux * ux;
            jtJ01 += ux * uy;
            jtJ11 += uy * uy;
            jtE0 += ux * err;
            jtE1 += uy * err;
        }

        const double det = jtJ00 * jtJ11 - jtJ01 * jtJ01;
        if (std::abs(det) < 1e-9) {
            return false;
        }

        const double stepX = -(jtJ11 * jtE0 - jtJ01 * jtE1) / det;
        const double stepY = -(-jtJ01 * jtE0 + jtJ00 * jtE1) / det;
        center.x += stepX;
        center.y += stepY;

        if (stepX * stepX + stepY * stepY < GAUSS_NEWTON_STEP_TOL * GAUSS_NEWTON_STEP_TOL) {
            break;
        }
    }

    double sumSqErr = 0.0;
    for (size_t i = 0; i < cluster.size(); ++i) {
        const double err = dist(cluster[i], center) - targetRadius;
        sumSqErr += err * err;
    }
    centerOut = center;
    rmsErrorOut = std::sqrt(sumSqErr / static_cast<double>(cluster.size()));
    return true;
}

double CCylinderDetector::lineFitRms(const std::vector<CPoint> &cluster) {
    double meanX = 0.0;
    double meanY = 0.0;
    for (size_t i = 0; i < cluster.size(); ++i) {
        meanX += cluster[i].x;
        meanY += cluster[i].y;
    }
    const double invN = 1.0 / static_cast<double>(cluster.size());
    meanX *= invN;
    meanY *= invN;

    double cxx = 0.0;
    double cxy = 0.0;
    double cyy = 0.0;
    for (size_t i = 0; i < cluster.size(); ++i) {
        const double dx = cluster[i].x - meanX;
        const double dy = cluster[i].y - meanY;
        cxx += dx * dx;
        cxy += dx * dy;
        cyy += dy * dy;
    }
    cxx *= invN;
    cxy *= invN;
    cyy *= invN;

    const double trace = cxx + cyy;
    const double diff = cxx - cyy;
    const double disc = std::sqrt(std::max(0.0, diff * diff + 4.0 * cxy * cxy));
    const double minEigenvalue = std::max(0.0, 0.5 * (trace - disc));
    return std::sqrt(minEigenvalue);
}

double CCylinderDetector::arcAngularSpan(const std::vector<CPoint> &cluster, const CPoint &center) {
    double prevAngle = std::atan2(cluster[0].y - center.y, cluster[0].x - center.x);
    double minOffset = 0.0;
    double maxOffset = 0.0;
    double unwrapped = 0.0;

    for (size_t i = 1; i < cluster.size(); ++i) {
        const double angle = std::atan2(cluster[i].y - center.y, cluster[i].x - center.x);
        double delta = angle - prevAngle;
        while (delta > M_PI) delta -= 2.0 * M_PI;
        while (delta < -M_PI) delta += 2.0 * M_PI;
        unwrapped += delta;
        prevAngle = angle;
        minOffset = std::min(minOffset, unwrapped);
        maxOffset = std::max(maxOffset, unwrapped);
    }
    return maxOffset - minOffset;
}

CCylinderTracker::CCylinderTracker()
    : confirmed(false),
      visibleNow(false),
      position(0.0, 0.0),
      candidate(0.0, 0.0),
      candidateHits(0),
      missedScans(0) {
}

void CCylinderTracker::update(bool detected, const CylinderObservation &observation) {
    if (!detected) {
        visibleNow = false;
        ++missedScans;
        if (!confirmed) {
            candidateHits = 0;
        }
        return;
    }

    if (confirmed && missedScans == 0 &&
        dist(position, observation.center) > MAX_SINGLE_FRAME_JUMP) {
        visibleNow = false;
        ++missedScans;
        return;
    }

    visibleNow = true;
    missedScans = 0;

    if (!confirmed) {
        if (candidateHits == 0 || dist(candidate, observation.center) > CONSISTENCY_DISTANCE) {
            candidate = observation.center;
            candidateHits = 1;
        } else {
            candidate.x = 0.5 * (candidate.x + observation.center.x);
            candidate.y = 0.5 * (candidate.y + observation.center.y);
            ++candidateHits;
            if (candidateHits >= CONFIRM_HITS_REQUIRED) {
                position = candidate;
                confirmed = true;
            }
        }
        return;
    }

    position.x = TRACK_SMOOTHING_ALPHA * observation.center.x + (1.0 - TRACK_SMOOTHING_ALPHA) * position.x;
    position.y = TRACK_SMOOTHING_ALPHA * observation.center.y + (1.0 - TRACK_SMOOTHING_ALPHA) * position.y;
}

bool CCylinderTracker::isConfirmed() const { return confirmed; }

bool CCylinderTracker::isVisibleNow() const { return visibleNow; }

CPoint CCylinderTracker::getPosition() const { return position; }

int CCylinderTracker::getMissedScans() const { return missedScans; }
