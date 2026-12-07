/*
 * File name: task_state.h
 *
 * Shared task state and physical constants for Ex4 object manipulation.
 */

#ifndef IMR_TASK_STATE
#define IMR_TASK_STATE

namespace imr {

enum class TaskState {
    SEARCHING,
    APPROACHING,
    PUSHING,
    DONE
};

inline const char *taskStateName(TaskState state) {
    switch (state) {
        case TaskState::SEARCHING:   return "SEARCHING";
        case TaskState::APPROACHING: return "APPROACHING";
        case TaskState::PUSHING:     return "PUSHING";
        case TaskState::DONE:        return "DONE";
    }
    return "UNKNOWN";
}

// Physical dimensions from par_lab_valec.world and kobuki.sdf [m].
constexpr double CYLINDER_RADIUS = 0.30;
constexpr double ROBOT_RADIUS = 0.178;

// Default drop-off target inside the [-5, 5] x [-5, 5] m arena.
constexpr double DEFAULT_GOAL_X = 2.5;
constexpr double DEFAULT_GOAL_Y = 2.5;
constexpr double GOAL_REACHED_TOLERANCE = 0.20;

} // namespace imr

#endif
