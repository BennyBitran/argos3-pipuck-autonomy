/*
 * Exercise 2 - Author: Benny Bitran
 */
#include "leaves.hpp"

#include <argos3/core/utility/math/range.h>

#include <array>
#include <limits>

#include "navigation.hpp"

namespace argos {

   namespace {

      constexpr Real HOME_ARRIVAL_RADIUS = 0.10;       // m (< 0.15 m charger/home ring)
      constexpr Real CHARGER_HOLD_RADIUS = 0.14;       // m safety band while charging
      constexpr Real HOME_HOLD_RADIUS = 0.13;          // m safety band while holding home
      constexpr Real LIGHT_ARRIVAL_RADIUS = 0.06;      // m (< 0.15 m visit ring)
      constexpr Real LIGHT_HOLD_RADIUS = 0.12;         // m safety band while holding visit
      constexpr Real REMEMBERED_CLEAR_RADIUS = 0.18;   // m (< 0.25 m box-free light zone)
      constexpr Real SWEEP_REACHED_RADIUS = 0.28;      // m waypoint capture radius
      constexpr Real FULL_BATTERY_LEVEL = 99.0;        // % resume threshold
      constexpr Real STILL_SPEED_THRESHOLD = 0.005;    // m/s (< 0.01 m/s referee threshold)
      constexpr UInt32 REQUIRED_STILL_TICKS = 25;      // 2.5 s (> 2.0 s referee requirement)
      constexpr Real WANDER_DURATION = 3.5;            // s unstick walk duration

      constexpr Real BLOCK_FRONT_DIST = 0.092;         // m front rangefinder trigger
      constexpr Real BLOCK_DIAG_DIST = 0.078;          // m front-diagonal trigger
      constexpr Real CONTACT_GUARD_DIST = 0.035;       // m unconditional bumper stop
      constexpr Real WALL_DESIRED_DIST = 0.095;        // m PD wall-follower target standoff
      constexpr Real WALL_KP = 0.85;                   // PD proportional gain ((m/s)/m)
      constexpr Real WALL_KD = 3.0;                    // PD derivative gain ((m/s)/m per step)
      constexpr Real AVOID_MIN_COMMIT_TIME = 0.6;      // s minimum wall-following commitment
      constexpr Real AVOID_MAX_DURATION = 14.0;        // s contour timeout along long walls

      const std::array<CVector2, 5> PASS0_WAYPOINTS = {{
         CVector2(-1.1, -1.1),
         CVector2( 1.1, -1.1),
         CVector2( 1.1,  1.1),
         CVector2(-1.1,  1.1),
         CVector2( 0.0,  0.0)
      }};

      const std::array<CVector2, 8> PASS1_WAYPOINTS = {{
         CVector2(-1.55, -1.55),
         CVector2( 0.00, -1.55),
         CVector2( 1.55, -1.55),
         CVector2( 1.55,  0.00),
         CVector2( 1.55,  1.55),
         CVector2( 0.00,  1.55),
         CVector2(-1.55,  1.55),
         CVector2(-1.55,  0.00)
      }};

      /* Resolve the live world-frame target of the enclosing navigation branch */
      CVector2 ResolveContextGoal(const SBlackboard& s_blackboard, EGoalContext e_context) noexcept {
         if (e_context == EGoalContext::HOME) {
            return s_blackboard.UsingHomeBreadcrumbs
               ? s_blackboard.DesiredGoalPos
               : s_blackboard.HomePos;
         }
         if (s_blackboard.IsCurrentTargetVisible()) {
            return s_blackboard.GetCurrentVisibleLight().WorldPos;
         }
         if (s_blackboard.HasCurrentTargetMemory()) {
            return s_blackboard.GetCurrentRememberedLightPos();
         }
         return s_blackboard.DesiredGoalPos;
      }

   }

   /****************************************/
   /* Condition Nodes                      */
   /****************************************/

   bool CNeedRecharge::Check(const SBlackboard& s_blackboard) const {
      if (s_blackboard.CurrentTargetIndex >= s_blackboard.Order.size()) {
         return false;
      }
      if (s_blackboard.RechargingLatch && s_blackboard.BatteryLevel < FULL_BATTERY_LEVEL) {
         return true;
      }
      return (s_blackboard.BatteryLevel < s_blackboard.DynamicLowThreshold()) ||
             s_blackboard.ShouldTopUpBeforeKnownLight();
   }

   bool CIsAtCharger::Check(const SBlackboard& s_blackboard) const {
      if (s_blackboard.DistToHome < HOME_ARRIVAL_RADIUS) {
         return true;
      }
      return s_blackboard.RechargingLatch &&
             (s_blackboard.DistToHome < CHARGER_HOLD_RADIUS) &&
             (s_blackboard.MeasuredSpeed < 0.01);
   }

   bool CAllLightsVisited::Check(const SBlackboard& s_blackboard) const {
      return s_blackboard.CurrentTargetIndex >= s_blackboard.Order.size();
   }

   bool CIsAtHome::Check(const SBlackboard& s_blackboard) const {
      if (s_blackboard.DistToHome < HOME_ARRIVAL_RADIUS) {
         return true;
      }
      return (s_blackboard.DistToHome < HOME_HOLD_RADIUS) &&
             (s_blackboard.MeasuredSpeed < STILL_SPEED_THRESHOLD);
   }

   bool CIsAtTargetLight::Check(const SBlackboard& s_blackboard) const {
      return s_blackboard.IsCurrentTargetVisible() &&
             (s_blackboard.GetCurrentVisibleLight().Distance < LIGHT_ARRIVAL_RADIUS);
   }

   bool CIsTargetVisible::Check(const SBlackboard& s_blackboard) const {
      return s_blackboard.IsCurrentTargetVisible();
   }

   bool CHasRememberedTargetPos::Check(const SBlackboard& s_blackboard) const {
      return s_blackboard.HasCurrentTargetMemory();
   }

   bool CIsObstacleBlocking::Check(const SBlackboard& s_blackboard) const {
      const Real fMinFront = s_blackboard.MinFrontDistance();
      if (fMinFront < CONTACT_GUARD_DIST) {
         return true;
      }
      const bool bForwardHit =
         (fMinFront < BLOCK_FRONT_DIST) ||
         (s_blackboard.MinFrontDiagonalDistance() < BLOCK_DIAG_DIST);
      if (!bForwardHit) {
         return false;
      }

      const CVector2 cGoal = ResolveContextGoal(s_blackboard, m_eContext);
      if (nav::IsGoalCloserThanFrontObstacle(s_blackboard, cGoal)) {
         return false;
      }
      /* If the bearing toward cGoal is in an open sector (e.g. departing a wall toward a
       * target behind the robot) and front clearance > 4.5 cm, let heading control pivot cleanly. */
      if (fMinFront > 0.045 &&
          s_blackboard.IsSectorClearToward(cGoal, CRadians(0.75), 0.125)) {
         return false;
      }
      return true;
   }

   /****************************************/
   /* CAvoidObstacle                       */
   /****************************************/

   void CAvoidObstacle::OnStart(SBlackboard& s_blackboard) {
      m_fStartTime = s_blackboard.Time;
      m_cEntryPos = s_blackboard.Position;
      const CVector2 cGoal = ResolveContextGoal(s_blackboard, m_eContext);
      m_fEntryGoalDist = (s_blackboard.Position - cGoal).Length();
      m_bHadSideWall = false;
      m_bFirstPD = true;
      m_fPrevError = 0.0;

      /* Keep the same wall-following side if we re-enter right away (< 2.0 s after
       * exiting) so corners along one obstacle don't make the robot flip directions. */
      if (s_blackboard.Time - m_fLastSuccessTime < 2.0) {
         m_bWallOnRight = m_bLastSuccessWallOnRight;
         return;
      }

      /* Choose whether to pass keeping the obstacle on the right (turn left/CCW initially)
       * or keeping the obstacle on the left (turn right/CW initially). */
      const CRadians cRelGoal =
         ((cGoal - s_blackboard.Position).Angle() - s_blackboard.Heading).SignedNormalize();
      const Real fLeftSpace =
         s_blackboard.Rangefinders[7].Proximity +
         s_blackboard.Rangefinders[6].Proximity +
         s_blackboard.Rangefinders[5].Proximity;
      const Real fRightSpace =
         s_blackboard.Rangefinders[0].Proximity +
         s_blackboard.Rangefinders[1].Proximity +
         s_blackboard.Rangefinders[2].Proximity;

      Real fTurnLeftScore = fLeftSpace + ((cRelGoal.GetValue() >= 0.0) ? 0.12 : 0.0);
      Real fTurnRightScore = fRightSpace + ((cRelGoal.GetValue() < 0.0) ? 0.12 : 0.0);

      /* Near arena perimeter walls, strongly prefer turning inward rather than into the boundary */
      const CVector2 cProbeLeft =
         s_blackboard.Position + CVector2(0.35, s_blackboard.Heading + CRadians::PI_OVER_TWO);
      const CVector2 cProbeRight =
         s_blackboard.Position + CVector2(0.35, s_blackboard.Heading - CRadians::PI_OVER_TWO);
      if (std::abs(cProbeLeft.GetX()) > 1.80 || std::abs(cProbeLeft.GetY()) > 1.80) {
         fTurnLeftScore -= 0.50;
      }
      if (std::abs(cProbeRight.GetX()) > 1.80 || std::abs(cProbeRight.GetY()) > 1.80) {
         fTurnRightScore -= 0.50;
      }

      m_bWallOnRight = (fTurnLeftScore >= fTurnRightScore);
   }

   EStatus CAvoidObstacle::OnStep(SBlackboard& s_blackboard) {
      const CVector2 cGoal = ResolveContextGoal(s_blackboard, m_eContext);
      const Real fElapsed = s_blackboard.Time - m_fStartTime;
      const Real fGoalDist = (s_blackboard.Position - cGoal).Length();

      const bool bExploringBlindWaypoint =
         (m_eContext == EGoalContext::MISSION_TARGET) &&
         !s_blackboard.IsCurrentTargetVisible() &&
         !s_blackboard.HasCurrentTargetMemory();

      /* Check distance specifically to ActiveSweepWaypoint (not CWanderUnstick's virtual goal):
       * if an exploratory waypoint lies inside the box we are skirting, advance immediately. */
      if (bExploringBlindWaypoint && s_blackboard.SweepInitialized &&
          (s_blackboard.Position - s_blackboard.ActiveSweepWaypoint).Length() < 0.42) {
         s_blackboard.AdvanceSweepWaypoint(PASS0_WAYPOINTS.size(), PASS1_WAYPOINTS.size());
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::SUCCESS;
      }

      /* Exit wall following once past the obstacle with a clear path toward the goal */
      if (fElapsed >= AVOID_MIN_COMMIT_TIME) {
         const bool bCorridorClear =
            s_blackboard.IsSectorClearToward(cGoal, CRadians(0.80), 0.16);
         const bool bMadeProgress = (fGoalDist < m_fEntryGoalDist - 0.03);
         const bool bLiveSighting =
            (m_eContext == EGoalContext::MISSION_TARGET) && s_blackboard.IsCurrentTargetVisible();
         const bool bOpenSpace =
            (fElapsed >= 0.8) && (s_blackboard.MinAnyRangefinderDistance() >= 0.175);

         if ((bCorridorClear && (bMadeProgress || bLiveSighting)) || bOpenSpace) {
            m_fLastSuccessTime = s_blackboard.Time;
            m_bLastSuccessWallOnRight = m_bWallOnRight;
            return EStatus::SUCCESS;
         }
      }

      /* Full-island-loop check (> 5 s and back near entry point) or max duration timeout */
      const bool bCompletedIslandLoop =
         (fElapsed > 5.0) && ((s_blackboard.Position - m_cEntryPos).Length() < 0.15);
      if (bCompletedIslandLoop || fElapsed > AVOID_MAX_DURATION) {
         if (bExploringBlindWaypoint && s_blackboard.SweepInitialized) {
            s_blackboard.AdvanceSweepWaypoint(PASS0_WAYPOINTS.size(), PASS1_WAYPOINTS.size());
         }
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      /* PD wall follower: if a wall blocks the front (concave corner), spin away from the tracked wall */
      if (s_blackboard.MinFrontDistance() < 0.075) {
         const Real fAwaySign = m_bWallOnRight ? 1.0 : -1.0;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, fAwaySign * 0.085);
         m_bFirstPD = true;
         return EStatus::RUNNING;
      }

      /* Estimate distance to the wall on the tracked side using side and front-diagonal rays */
      const Real fSide = m_bWallOnRight
         ? s_blackboard.Rangefinders[2].Proximity
         : s_blackboard.Rangefinders[5].Proximity;
      const Real fDiag = m_bWallOnRight
         ? s_blackboard.Rangefinders[1].Proximity
         : s_blackboard.Rangefinders[6].Proximity;
      const Real fMeasured = (fDiag < 0.195) ? std::min(fSide, 0.75 * fDiag) : fSide;

      if (fMeasured < 0.185) {
         m_bHadSideWall = true;
         const Real fError = WALL_DESIRED_DIST - fMeasured;
         const Real fDeriv = m_bFirstPD ? 0.0 : (fError - m_fPrevError);
         m_bFirstPD = false;
         m_fPrevError = fError;

         const Real fAwaySign = m_bWallOnRight ? 1.0 : -1.0;
         const Real fSteer = std::clamp(fAwaySign * (WALL_KP * fError + WALL_KD * fDeriv),
                                        -0.075, 0.075);
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.11, fSteer);
      } else if (m_bHadSideWall) {
         /* Wrap around a convex corner when the side wall ends */
         m_bFirstPD = true;
         const Real fTowardWallSign = m_bWallOnRight ? -1.0 : 1.0;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.095, fTowardWallSign * 0.042);
      } else {
         /* Turn away until the side sensor picks up the wall */
         m_bFirstPD = true;
         const Real fAwaySign = m_bWallOnRight ? 1.0 : -1.0;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.03, fAwaySign * 0.075);
      }

      return EStatus::RUNNING;
   }

   /****************************************/
   /* CNavigateHomeBase                    */
   /****************************************/

   void CNavigateHomeBase::OnStart(SBlackboard& s_blackboard) {
      if (m_bLatchRecharge) {
         s_blackboard.RechargingLatch = true;
      }
      /* Start tracking this home trip only on initial entry; HomeLegStallTime counts
       * active steps here so obstacle avoidance or unstick episodes don't trigger a false stall. */
      if (!s_blackboard.HomeLegActive) {
         s_blackboard.HomeLegActive = true;
         s_blackboard.UsingHomeBreadcrumbs = false;
         s_blackboard.HomeLegStallCount = 0;
         s_blackboard.HomeLegBestDist = s_blackboard.DistToHome;
         s_blackboard.HomeLegBestTrail = s_blackboard.RemainingBreadcrumbLength();
         s_blackboard.HomeLegStallEntryDist = s_blackboard.DistToHome;
         s_blackboard.HomeLegStallTime = 0.0;
      }
   }

   EStatus CNavigateHomeBase::OnStep(SBlackboard& s_blackboard) {
      s_blackboard.DesiredGoalPos = s_blackboard.HomePos;

      if (s_blackboard.DistToHome < HOME_ARRIVAL_RADIUS) {
         s_blackboard.HomeLegActive = false;
         s_blackboard.UsingHomeBreadcrumbs = false;
         s_blackboard.HomeLegStallCount = 0;
         s_blackboard.HomeLegStallTime = 0.0;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::SUCCESS;
      }

      s_blackboard.HomeLegStallTime += s_blackboard.Dt;
      const Real fTrailLen = s_blackboard.RemainingBreadcrumbLength();

      if (s_blackboard.DistToHome < s_blackboard.HomeLegBestDist - 0.10) {
         s_blackboard.HomeLegBestDist = s_blackboard.DistToHome;
         s_blackboard.HomeLegStallTime = 0.0;
      }
      if (s_blackboard.UsingHomeBreadcrumbs) {
         if (fTrailLen < s_blackboard.HomeLegBestTrail - 0.12) {
            s_blackboard.HomeLegBestTrail = fTrailLen;
            s_blackboard.HomeLegStallTime = 0.0;
         }
         /* Release breadcrumb detour once closer to Home with a clear direct corridor */
         const bool bCloserAndClear =
            (s_blackboard.DistToHome < s_blackboard.HomeLegStallEntryDist - 0.15) &&
            s_blackboard.IsSectorClearToward(s_blackboard.HomePos, CRadians(0.65), 0.19);
         if (bCloserAndClear) {
            s_blackboard.UsingHomeBreadcrumbs = false;
            s_blackboard.HomeLegBestDist = s_blackboard.DistToHome;
            s_blackboard.HomeLegStallTime = 0.0;
         }
      }

      if (!s_blackboard.UsingHomeBreadcrumbs && s_blackboard.HomeLegStallTime > 4.5) {
         ++s_blackboard.HomeLegStallCount;
         /* On the first stall, only engage breadcrumbs if the trail is compact; on repeated
          * stalls (e.g. a room-dividing wall where unstick also stalled), allow any trail
          * that safely fits in the remaining battery budget. */
         const bool bCompactDetour =
            (s_blackboard.HomeLegStallCount >= 2) ||
            (fTrailLen <= 2.5 * s_blackboard.DistToHome + 0.80);
         const bool bBatteryFits = (6.8 * fTrailLen + 3.0 <= s_blackboard.BatteryLevel);
         if (s_blackboard.Breadcrumbs.size() > 1 && bCompactDetour && bBatteryFits) {
            s_blackboard.UsingHomeBreadcrumbs = true;
            s_blackboard.HomeLegStallEntryDist = s_blackboard.DistToHome;
            s_blackboard.HomeLegBestTrail = fTrailLen;
            s_blackboard.HomeLegStallTime = 0.0;
         } else {
            s_blackboard.HomeLegStallTime = 0.0;
            nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
            return EStatus::FAILURE;
         }
      } else if (s_blackboard.UsingHomeBreadcrumbs && s_blackboard.HomeLegStallTime > 4.5) {
         s_blackboard.UsingHomeBreadcrumbs = false;
         s_blackboard.HomeLegStallTime = 0.0;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      const CVector2 cSteerTarget = s_blackboard.UsingHomeBreadcrumbs
         ? nav::SelectBreadcrumbLookahead(s_blackboard)
         : s_blackboard.HomePos;
      s_blackboard.DesiredGoalPos = cSteerTarget;
      nav::DriveTowardPoint(s_blackboard, cSteerTarget, nav::CRUISE_SPEED);
      return EStatus::RUNNING;
   }

   /****************************************/
   /* CRechargeBattery                     */
   /****************************************/

   void CRechargeBattery::OnStart(SBlackboard& s_blackboard) {
      s_blackboard.RechargingLatch = true;
   }

   EStatus CRechargeBattery::OnStep(SBlackboard& s_blackboard) {
      s_blackboard.DesiredGoalPos = s_blackboard.HomePos;
      nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);

      if (s_blackboard.DistToHome >= CHARGER_HOLD_RADIUS) {
         return EStatus::FAILURE;
      }

      if (s_blackboard.BatteryLevel >= FULL_BATTERY_LEVEL) {
         s_blackboard.RechargingLatch = false;
         s_blackboard.HomeLegActive = false;
         s_blackboard.UsingHomeBreadcrumbs = false;
         s_blackboard.HomeLegStallCount = 0;
         s_blackboard.HomeLegStallTime = 0.0;
         s_blackboard.LastFullChargeTime = s_blackboard.Time;
         return EStatus::SUCCESS;
      }

      return EStatus::RUNNING;
   }

   /****************************************/
   /* CApproachLight                       */
   /****************************************/

   EStatus CApproachLight::OnStep(SBlackboard& s_blackboard) {
      if (!s_blackboard.IsCurrentTargetVisible()) {
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      const SVisibleLight& sLight = s_blackboard.GetCurrentVisibleLight();
      s_blackboard.DesiredGoalPos = sLight.WorldPos;

      if (sLight.Distance < LIGHT_ARRIVAL_RADIUS) {
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::SUCCESS;
      }

      nav::DriveTowardPoint(s_blackboard, sLight.WorldPos, nav::CRUISE_SPEED);
      return EStatus::RUNNING;
   }

   /****************************************/
   /* CGoToRememberedLight                 */
   /****************************************/

   void CGoToRememberedLight::OnStart(SBlackboard& s_blackboard) {
      m_fBestDist = (s_blackboard.Position - s_blackboard.GetCurrentRememberedLightPos()).Length();
      m_fLastProgressTime = s_blackboard.Time;
   }

   EStatus CGoToRememberedLight::OnStep(SBlackboard& s_blackboard) {
      if (!s_blackboard.HasCurrentTargetMemory()) {
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      if (s_blackboard.IsCurrentTargetVisible() &&
          s_blackboard.GetCurrentVisibleLight().Distance < LIGHT_ARRIVAL_RADIUS) {
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::SUCCESS;
      }

      const CVector2 cTarget = s_blackboard.GetCurrentRememberedLightPos();
      s_blackboard.DesiredGoalPos = cTarget;
      const Real fDist = (s_blackboard.Position - cTarget).Length();

      /* Within 0.18 m no obstacle can occlude a real light (LIGHT_CLEARANCE = 0.25 m);
       * if still unseen, clear stale entry so search takes over. */
      if (fDist < REMEMBERED_CLEAR_RADIUS && !s_blackboard.IsCurrentTargetVisible()) {
         if (s_blackboard.CurrentTargetIndex < SBlackboard::NUM_LIGHTS) {
            s_blackboard.RememberedLights[s_blackboard.CurrentTargetIndex].Seen = false;
         }
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      if (fDist < m_fBestDist - 0.10) {
         m_fBestDist = fDist;
         m_fLastProgressTime = s_blackboard.Time;
      } else if (s_blackboard.Time - m_fLastProgressTime > 5.0) {
      /* If stuck twice behind a wide wall, pause using the cached coordinates for 18 s
       * so SweepSearch can swing around to a better viewing angle without erasing the cache. */
         if (s_blackboard.CurrentTargetIndex < SBlackboard::NUM_LIGHTS) {
            SLightMemory& sMem = s_blackboard.RememberedLights[s_blackboard.CurrentTargetIndex];
            ++sMem.StallCount;
            if (sMem.StallCount >= 2) {
               sMem.StallCount = 0;
               sMem.CooldownUntil = s_blackboard.Time + 18.0;
            }
         }
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      nav::DriveTowardPoint(s_blackboard, cTarget, nav::CRUISE_SPEED);
      return EStatus::RUNNING;
   }

   /****************************************/
   /* CSweepSearch                         */
   /****************************************/

   CVector2 CSweepSearch::SelectOrAdvanceWaypoint(SBlackboard& s_blackboard, bool b_advance) {
      if (!s_blackboard.SweepInitialized) {
         size_t unNearest = 0;
         Real fBest = std::numeric_limits<Real>::max();
         for (size_t i = 0; i < PASS0_WAYPOINTS.size(); ++i) {
            const Real fDist = (s_blackboard.Position - PASS0_WAYPOINTS[i]).Length();
            if (fDist < fBest) {
               fBest = fDist;
               unNearest = i;
            }
         }
         s_blackboard.SweepPass = 0;
         s_blackboard.SweepWaypointIndex = unNearest;
         s_blackboard.SweepInitialized = true;
         return PASS0_WAYPOINTS[unNearest];
      }

      if (b_advance) {
         s_blackboard.AdvanceSweepWaypoint(PASS0_WAYPOINTS.size(), PASS1_WAYPOINTS.size());
      }

      if (s_blackboard.SweepPass == 0) {
         return PASS0_WAYPOINTS[s_blackboard.SweepWaypointIndex % PASS0_WAYPOINTS.size()];
      }
      if (s_blackboard.SweepPass == 1) {
         return PASS1_WAYPOINTS[s_blackboard.SweepWaypointIndex % PASS1_WAYPOINTS.size()];
      }

      /* Pass 2+: sample an exploratory point across the arena away from current pose */
      const CRange<Real> cArenaRange(-1.55, 1.55);
      for (UInt32 unTry = 0; unTry < 20 && s_blackboard.RNG != nullptr; ++unTry) {
         const CVector2 cCandidate(s_blackboard.RNG->Uniform(cArenaRange),
                                   s_blackboard.RNG->Uniform(cArenaRange));
         if ((cCandidate - s_blackboard.Position).Length() >= 1.1) {
            return cCandidate;
         }
      }
      return CVector2(0.0, 0.0);
   }

   void CSweepSearch::OnStart(SBlackboard& s_blackboard) {
      m_cCurrentWaypoint = SelectOrAdvanceWaypoint(s_blackboard, false);
      s_blackboard.ActiveSweepWaypoint = m_cCurrentWaypoint;
      m_fBestDist = (s_blackboard.Position - m_cCurrentWaypoint).Length();
      m_fLastProgressTime = s_blackboard.Time;
   }

   EStatus CSweepSearch::OnStep(SBlackboard& s_blackboard) {
      if (s_blackboard.IsCurrentTargetVisible() &&
          s_blackboard.GetCurrentVisibleLight().Distance < LIGHT_ARRIVAL_RADIUS) {
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::SUCCESS;
      }

      Real fDist = (s_blackboard.Position - m_cCurrentWaypoint).Length();
      if (fDist < SWEEP_REACHED_RADIUS) {
         m_cCurrentWaypoint = SelectOrAdvanceWaypoint(s_blackboard, true);
         s_blackboard.ActiveSweepWaypoint = m_cCurrentWaypoint;
         fDist = (s_blackboard.Position - m_cCurrentWaypoint).Length();
         m_fBestDist = fDist;
         m_fLastProgressTime = s_blackboard.Time;
      } else if (fDist < m_fBestDist - 0.12) {
         m_fBestDist = fDist;
         m_fLastProgressTime = s_blackboard.Time;
      } else if (s_blackboard.Time - m_fLastProgressTime > 5.0) {
         /* Current waypoint is likely inside an obstacle; advance cursor and trigger unstick */
         m_cCurrentWaypoint = SelectOrAdvanceWaypoint(s_blackboard, true);
         s_blackboard.ActiveSweepWaypoint = m_cCurrentWaypoint;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::FAILURE;
      }

      s_blackboard.ActiveSweepWaypoint = m_cCurrentWaypoint;
      s_blackboard.DesiredGoalPos = m_cCurrentWaypoint;
      nav::DriveTowardPoint(s_blackboard, m_cCurrentWaypoint, nav::CRUISE_SPEED);
      return EStatus::RUNNING;
   }

   /****************************************/
   /* CWanderUnstick                       */
   /****************************************/

   void CWanderUnstick::OnStart(SBlackboard& s_blackboard) {
      m_fStartTime = s_blackboard.Time;

      /* Bias away from obstacles and away from outer walls toward open arena interior */
      CVector2 cOpenDir(0.0, 0.0);
      for (const SRangeReading& sSensor : s_blackboard.Rangefinders) {
         cOpenDir += CVector2(sSensor.Proximity, sSensor.Angle);
      }
      CRadians cBaseWorldHeading = (s_blackboard.Heading + cOpenDir.Angle()).SignedNormalize();
      if (std::abs(s_blackboard.Position.GetX()) > 1.60 ||
          std::abs(s_blackboard.Position.GetY()) > 1.60) {
         cBaseWorldHeading = (-s_blackboard.Position).Angle();
      }
      const Real fJitter = (s_blackboard.RNG != nullptr)
         ? s_blackboard.RNG->Uniform(CRange<Real>(-0.9, 0.9))
         : 0.5;
      m_cTargetHeading = (cBaseWorldHeading + CRadians(fJitter)).SignedNormalize();
   }

   EStatus CWanderUnstick::OnStep(SBlackboard& s_blackboard) {
      if (s_blackboard.Time - m_fStartTime >= WANDER_DURATION) {
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
         return EStatus::SUCCESS;
      }

      /* Hard contact check only (< 0.040 m); regular obstacles are handled by AvoidObstacle */
      if (s_blackboard.MinFrontDistance() < 0.040) {
         const Real fLeft =
            s_blackboard.Rangefinders[7].Proximity +
            s_blackboard.Rangefinders[6].Proximity +
            s_blackboard.Rangefinders[5].Proximity;
         const Real fRight =
            s_blackboard.Rangefinders[0].Proximity +
            s_blackboard.Rangefinders[1].Proximity +
            s_blackboard.Rangefinders[2].Proximity;
         const Real fDir = (fLeft >= fRight) ? 1.0 : -1.0;
         nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, fDir * 0.09);
         m_cTargetHeading = (s_blackboard.Heading + CRadians(fDir * 0.8)).SignedNormalize();
         return EStatus::RUNNING;
      }

      const CVector2 cVirtualGoal = s_blackboard.Position + CVector2(1.0, m_cTargetHeading);
      nav::DriveTowardPoint(s_blackboard, cVirtualGoal, 0.12);
      return EStatus::RUNNING;
   }

   /****************************************/
   /* CHoldAtLight                         */
   /****************************************/

   void CHoldAtLight::OnStart(SBlackboard& s_blackboard) {
      m_unStillTicks = 0;
      s_blackboard.HoldingAtLight = true;
   }

   void CHoldAtLight::OnHalt(SBlackboard& s_blackboard) {
      s_blackboard.HoldingAtLight = false;
      m_unStillTicks = 0;
   }

   EStatus CHoldAtLight::OnStep(SBlackboard& s_blackboard) {
      nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);

      CVector2 cLightPos;
      if (s_blackboard.IsCurrentTargetVisible()) {
         cLightPos = s_blackboard.GetCurrentVisibleLight().WorldPos;
      } else if (s_blackboard.HasCurrentTargetMemory()) {
         cLightPos = s_blackboard.GetCurrentRememberedLightPos();
      } else {
         s_blackboard.HoldingAtLight = false;
         return EStatus::FAILURE;
      }

      s_blackboard.DesiredGoalPos = cLightPos;
      if ((s_blackboard.Position - cLightPos).Length() >= LIGHT_HOLD_RADIUS) {
         s_blackboard.HoldingAtLight = false;
         return EStatus::FAILURE;
      }

      if (s_blackboard.MeasuredSpeed < STILL_SPEED_THRESHOLD) {
         ++m_unStillTicks;
      } else {
         m_unStillTicks = 0;
      }

      if (m_unStillTicks >= REQUIRED_STILL_TICKS) {
         s_blackboard.HoldingAtLight = false;
         return EStatus::SUCCESS;
      }

      return EStatus::RUNNING;
   }

   /****************************************/
   /* CAdvanceTarget                       */
   /****************************************/

   EStatus CAdvanceTarget::OnStep(SBlackboard& s_blackboard) {
      nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);
      if (s_blackboard.CurrentTargetIndex >= s_blackboard.Order.size()) {
         return EStatus::FAILURE;
      }

      ++s_blackboard.CurrentTargetIndex;
      s_blackboard.SweepInitialized = false;
      s_blackboard.SweepPass = 0;
      s_blackboard.SweepWaypointIndex = 0;
      return EStatus::SUCCESS;
   }

   /****************************************/
   /* CHoldAtHome                          */
   /****************************************/

   void CHoldAtHome::OnStart(SBlackboard& /*s_blackboard*/) {
      m_unStillTicks = 0;
   }

   EStatus CHoldAtHome::OnStep(SBlackboard& s_blackboard) {
      s_blackboard.DesiredGoalPos = s_blackboard.HomePos;
      nav::SetCurvaturePreservingWheels(s_blackboard, 0.0, 0.0);

      if (s_blackboard.DistToHome >= HOME_HOLD_RADIUS) {
         return EStatus::FAILURE;
      }

      if (s_blackboard.MeasuredSpeed < STILL_SPEED_THRESHOLD) {
         ++m_unStillTicks;
      } else {
         m_unStillTicks = 0;
      }

      if (m_unStillTicks >= REQUIRED_STILL_TICKS) {
         return EStatus::SUCCESS;
      }

      return EStatus::RUNNING;
   }

}
