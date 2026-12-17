/*
 * Exercise 2 - Author: Benny Bitran
 */
#include "navigation.hpp"

#include <algorithm>
#include <cmath>

namespace argos::nav {

   namespace {

      constexpr Real KP_HEADING = 0.12;
      constexpr Real TURN_IN_PLACE_ANGLE = 0.65;      // rad (~37 deg)
      constexpr Real SOFT_REP_RANGE = 0.15;           // m gentle grazing band
      constexpr Real SOFT_REP_WEIGHT = 0.08;          // m/s mild nudge (cannot stall pull outside BLOCK_FRONT_DIST)
      constexpr Real EMERGENCY_CONTACT_DIST = 0.035;  // m hard bumper contact guard
      constexpr Real PIVOT_WHEEL_SPEED = 0.085;       // m/s when spinning in place

   }

   /****************************************/
   /****************************************/

   void SetCurvaturePreservingWheels(SBlackboard& s_blackboard,
                                     Real f_forward_speed,
                                     Real f_turn_diff) noexcept {
      const Real fClampedTurn = std::clamp(f_turn_diff, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);
      const Real fMaxForward = MAX_WHEEL_SPEED - std::abs(fClampedTurn);
      const Real fClampedForward = std::clamp(f_forward_speed, -fMaxForward, fMaxForward);

      s_blackboard.Command.LeftWheel = fClampedForward - fClampedTurn;
      s_blackboard.Command.RightWheel = fClampedForward + fClampedTurn;
   }

   /****************************************/
   /****************************************/

   bool IsGoalCloserThanFrontObstacle(const SBlackboard& s_blackboard,
                                      const CVector2& c_goal_world) noexcept {
      const CVector2 cToGoal = c_goal_world - s_blackboard.Position;
      const Real fGoalDist = cToGoal.Length();
      const Real fMinFrontSurface =
         std::min(s_blackboard.Rangefinders[0].Proximity + s_blackboard.Rangefinders[0].MountRadius,
                  s_blackboard.Rangefinders[7].Proximity + s_blackboard.Rangefinders[7].MountRadius);
      const Real fMinDiagSurface =
         std::min(s_blackboard.Rangefinders[1].Proximity + s_blackboard.Rangefinders[1].MountRadius,
                  s_blackboard.Rangefinders[6].Proximity + s_blackboard.Rangefinders[6].MountRadius);
      const Real fClosestForwardObs = std::min(fMinFrontSurface, fMinDiagSurface);

      if (fGoalDist >= fClosestForwardObs) {
         return false;
      }
      /* Ensure the bearing to the goal itself is not blocked at contact range */
      return s_blackboard.IsSectorClearToward(c_goal_world, CRadians(0.65), EMERGENCY_CONTACT_DIST);
   }

   /****************************************/
   /****************************************/

   void DriveTowardPoint(SBlackboard& s_blackboard,
                         const CVector2& c_goal_world,
                         Real f_cruise_speed) noexcept {
      const CVector2 cToGoal = c_goal_world - s_blackboard.Position;
      const Real fDistToGoal = cToGoal.Length();
      if (fDistToGoal < 1e-5) {
         SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return;
      }

      /* Close-range bumper guard (< 0.035 m); normal wall following is triggered
       * earlier at 0.092 m by CIsObstacleBlocking -> CAvoidObstacle. */
      const Real fMinFront = s_blackboard.MinFrontDistance();
      if (fMinFront < EMERGENCY_CONTACT_DIST) {
         const Real fLeftClearance =
            s_blackboard.Rangefinders[7].Proximity +
            s_blackboard.Rangefinders[6].Proximity +
            s_blackboard.Rangefinders[5].Proximity;
         const Real fRightClearance =
            s_blackboard.Rangefinders[0].Proximity +
            s_blackboard.Rangefinders[1].Proximity +
            s_blackboard.Rangefinders[2].Proximity;
         const Real fTurnDir = (fLeftClearance >= fRightClearance) ? 1.0 : -1.0;
         SetCurvaturePreservingWheels(s_blackboard, 0.0, fTurnDir * PIVOT_WHEEL_SPEED);
         return;
      }

      /* Pull vector toward the goal in robot frame (+X forward, +Y left), slowing near arrival */
      const CRadians cRelGoalAngle = (cToGoal.Angle() - s_blackboard.Heading).SignedNormalize();
      const Real fDesiredSpeed = std::clamp(0.65 * fDistToGoal, 0.04, f_cruise_speed);
      const CVector2 cPull(fDesiredSpeed, cRelGoalAngle);

      /* Soft repulsion from close rangefinders, faded near the goal so walls next to lights don't block entry */
      const Real fGoalAttenuation = std::clamp((fDistToGoal - 0.10) / 0.20, 0.0, 1.0);
      CVector2 cPush(0.0, 0.0);
      for (const SRangeReading& sSensor : s_blackboard.Rangefinders) {
         if (sSensor.Proximity >= sSensor.MaxRange - 1e-4 || sSensor.Proximity >= SOFT_REP_RANGE) {
            continue;
         }
         const Real fObsSurfaceDist = sSensor.Proximity + sSensor.MountRadius;
         /* Ignore obstacles lying farther away than the goal unless at contact range */
         if (fDistToGoal < fObsSurfaceDist && sSensor.Proximity > EMERGENCY_CONTACT_DIST) {
            continue;
         }
         const Real fNorm = (SOFT_REP_RANGE - sSensor.Proximity) / SOFT_REP_RANGE;
         const Real fScale = (sSensor.Proximity < 0.045) ? 1.0 : fGoalAttenuation;
         const Real fMag = SOFT_REP_WEIGHT * fScale * fNorm * fNorm;
         cPush -= CVector2(fMag, sSensor.Angle);
      }

      /* Combine pull + push and steer proportionally toward the resulting heading */
      const CVector2 cCombined = cPull + cPush;
      if (cCombined.SquareLength() < 1e-8) {
         /* If pull and push cancel out symmetrically, spin in place toward the goal */
         const Real fTurnDir = (cRelGoalAngle.GetValue() >= 0.0) ? 1.0 : -1.0;
         SetCurvaturePreservingWheels(s_blackboard, 0.0, fTurnDir * PIVOT_WHEEL_SPEED);
         return;
      }

      const CRadians cSteerAngle = cCombined.Angle();
      const Real fTurnDiff = KP_HEADING * cSteerAngle.GetValue();
      if (Abs(cSteerAngle) > CRadians(TURN_IN_PLACE_ANGLE)) {
         SetCurvaturePreservingWheels(s_blackboard, 0.0, fTurnDiff);
         return;
      }

      const Real fForward =
         std::min(cCombined.Length(), f_cruise_speed) * std::cos(cSteerAngle.GetValue());
      SetCurvaturePreservingWheels(s_blackboard, std::max(0.0, fForward), fTurnDiff);
   }

   /****************************************/
   /****************************************/

   CVector2 SelectBreadcrumbLookahead(const SBlackboard& s_blackboard,
                                      Real f_lookahead_radius) noexcept {
      if (s_blackboard.Breadcrumbs.size() <= 1) {
         return s_blackboard.HomePos;
      }
      /* Walk from HomePos (index 0) up to size - 2 so we pick the earliest pin
       * along the trail that is currently reachable without obstacles. */
      const size_t unLimit = s_blackboard.Breadcrumbs.size() - 1;
      for (size_t k = 0; k < unLimit; ++k) {
         const CVector2& cPin = s_blackboard.Breadcrumbs[k];
         const Real fDist = (s_blackboard.Position - cPin).Length();
         if (fDist <= f_lookahead_radius &&
             s_blackboard.IsSectorClearToward(cPin, CRadians(0.55), 0.09)) {
            return cPin;
         }
      }
      return s_blackboard.Breadcrumbs[unLimit - 1];
   }

}
