/*
 * Exercise 2 - Author: Benny Bitran
 */
#ifndef EX2_NAVIGATION_HPP
#define EX2_NAVIGATION_HPP

#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_differential_drive_actuator.h>

#include "blackboard.hpp"

namespace argos {

   namespace nav {

      /* Maximum single-wheel speed supported by the Pi-Puck actuator (m/s) */
      inline constexpr Real MAX_WHEEL_SPEED = CCI_PiPuckDifferentialDriveActuator::MAX_WHEEL_VELOCITY;

      /* Nominal forward cruise speed leaving steering headroom below MAX_WHEEL_SPEED (m/s) */
      inline constexpr Real CRUISE_SPEED = 0.135;

      /* Convert forward speed v and differential turn u (u > 0 turns left/CCW) into
       * wheel velocities, prioritizing angular turn rate u when saturating. */
      void SetCurvaturePreservingWheels(SBlackboard& s_blackboard,
                                        Real f_forward_speed,
                                        Real f_turn_diff) noexcept;

      /* Check whether the active goal lies closer than any obstacle in the forward sector */
      bool IsGoalCloserThanFrontObstacle(const SBlackboard& s_blackboard,
                                         const CVector2& c_goal_world) noexcept;

      /* Closed-loop heading P-controller combined with soft rangefinder repulsion */
      void DriveTowardPoint(SBlackboard& s_blackboard,
                            const CVector2& c_goal_world,
                            Real f_cruise_speed = CRUISE_SPEED) noexcept;

      /* Select the earliest reachable point along the reversed breadcrumb trail toward HomePos */
      CVector2 SelectBreadcrumbLookahead(const SBlackboard& s_blackboard,
                                         Real f_lookahead_radius = 0.26) noexcept;

   }

}

#endif
