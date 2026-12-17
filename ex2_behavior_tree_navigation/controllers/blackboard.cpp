/*
 * Exercise 2 - Author: Benny Bitran
 */
#include "blackboard.hpp"

#include <argos3/core/utility/math/quaternion.h>
#include <argos3/core/utility/math/vector3.h>

#include <algorithm>
#include <cmath>

namespace argos {

   void SBlackboard::Init(const std::vector<SLightInfo>& vec_order, CRandom::CRNG* pc_rng) {
      Order = vec_order;
      RNG = pc_rng;
      Reset();
   }

   void SBlackboard::Reset() {
      Time = 0.0;
      Dt = 0.1;
      Position = CVector2();
      Heading = CRadians::ZERO;
      MeasuredSpeed = 0.0;

      BatteryLevel = 100.0;
      HomePos = CVector2();
      DistToHome = 0.0;

      Rangefinders = {};
      VisibleLights = {};

      CurrentTargetIndex = 0;
      RememberedLights = {};
      Breadcrumbs.clear();
      RechargingLatch = false;
      LastFullChargeTime = 0.0;
      HoldingAtLight = false;
      HomeLegActive = false;
      UsingHomeBreadcrumbs = false;
      HomeLegStallCount = 0;
      HomeLegBestDist = 0.0;
      HomeLegBestTrail = 0.0;
      HomeLegStallEntryDist = 0.0;
      HomeLegStallTime = 0.0;
      DesiredGoalPos = CVector2();
      ActiveSweepWaypoint = CVector2();
      SweepWaypointIndex = 0;
      SweepPass = 0;
      SweepInitialized = false;

      ResetStepCommand();

      m_bPoseInitialized = false;
      m_cPrevPosition = CVector2();
      m_fPrevTime = 0.0;
   }

   void SBlackboard::ResetStepCommand() {
      Command.LeftWheel = 0.0;
      Command.RightWheel = 0.0;
      Command.LEDColor = CColor::BLACK;
   }

   void SBlackboard::AdvanceSweepWaypoint(size_t un_pass0_count, size_t un_pass1_count) noexcept {
      ++SweepWaypointIndex;
      if (SweepPass == 0 && SweepWaypointIndex >= un_pass0_count) {
         SweepPass = 1;
         SweepWaypointIndex = 0;
      } else if (SweepPass == 1 && SweepWaypointIndex >= un_pass1_count) {
         SweepPass = 2;
         SweepWaypointIndex = 0;
      }
   }

   /****************************************/
   /****************************************/

   void SBlackboard::UpdateFromSensors(CCI_PositioningSensor* pc_positioning,
                                       CCI_PiPuckSystemSensor* pc_system,
                                       CCI_PiPuckRangefindersSensor* pc_rangefinders,
                                       CCI_ColoredBlobOmnidirectionalCameraSensor* pc_camera,
                                       const CBattery& c_battery) {
      /* Simulation clock and 2D robot pose */
      const Real fNow = pc_system->GetTime();
      const CCI_PositioningSensor::SReading& sPosReading = pc_positioning->GetReading();
      const CVector2 cCurrentPos(sPosReading.Position.GetX(), sPosReading.Position.GetY());

      CRadians cYaw, cPitch, cRoll;
      sPosReading.Orientation.ToEulerAngles(cYaw, cPitch, cRoll);

      /* Synchronize initial previous position with Home() just as the referee's Reset() does */
      if (!m_bPoseInitialized) {
         m_cPrevPosition = c_battery.Home();
         m_fPrevTime = 0.0;
         DesiredGoalPos = c_battery.Home();
         m_bPoseInitialized = true;
      }

      Dt = (fNow > m_fPrevTime) ? (fNow - m_fPrevTime) : 0.1;
      Time = fNow;
      Position = cCurrentPos;
      Heading = cYaw;
      MeasuredSpeed = (Position - m_cPrevPosition).Length() / Dt;

      m_cPrevPosition = Position;
      m_fPrevTime = Time;

      /* Battery level and charger position */
      BatteryLevel = c_battery.Level();
      HomePos = c_battery.Home();
      DistToHome = (Position - HomePos).Length();

      /* Rangefinders: rotate Z by each sensor's mount orientation to get its body-frame angle */
      pc_rangefinders->Visit([this](const CCI_PiPuckRangefindersSensor::SInterface& s_sensor) {
         if (s_sensor.Label >= NUM_RANGEFINDERS) {
            return;
         }
         const auto& [pchAnchor, cMountPos, cMountOri, fMaxRange] = s_sensor.Configuration;
         (void)pchAnchor;

         CVector3 cRayDir = CVector3::Z;
         cRayDir.Rotate(cMountOri);

         SRangeReading& sOut = Rangefinders[s_sensor.Label];
         sOut.Proximity = s_sensor.Proximity;
         sOut.MaxRange = fMaxRange;
         sOut.MountRadius = std::hypot(cMountPos.GetX(), cMountPos.GetY());
         sOut.Angle = ATan2(cRayDir.GetY(), cRayDir.GetX());
      });

      /* Camera blobs: convert cm to meters and save world coordinates of any light we spot */
      for (auto& sVis : VisibleLights) {
         sVis = SVisibleLight{};
      }
      const auto& vecBlobs = pc_camera->GetReadings().BlobList;
      for (const auto* psBlob : vecBlobs) {
         if (psBlob == nullptr) {
            continue;
         }
         for (size_t i = 0; i < Order.size() && i < NUM_LIGHTS; ++i) {
            if (psBlob->Color != Order[i].Color) {
               continue;
            }
            const Real fDistMeters = psBlob->Distance * 0.01;
            if (!VisibleLights[i].Visible || fDistMeters < VisibleLights[i].Distance) {
               const CRadians cWorldBearing = (Heading + psBlob->Angle).SignedNormalize();
               const CVector2 cWorldPos = Position + CVector2(fDistMeters, cWorldBearing);

               VisibleLights[i].Visible = true;
               VisibleLights[i].Angle = psBlob->Angle;
               VisibleLights[i].Distance = fDistMeters;
               VisibleLights[i].WorldPos = cWorldPos;

               RememberedLights[i].Seen = true;
               RememberedLights[i].WorldPos = cWorldPos;
               RememberedLights[i].StallCount = 0;
               RememberedLights[i].CooldownUntil = 0.0;
            }
         }
      }

      /* Update the breadcrumb trail back to the charger */
      UpdateBreadcrumbs();
   }

   /****************************************/
   /****************************************/

   void SBlackboard::UpdateBreadcrumbs() {
      if (DistToHome < 0.12 || Breadcrumbs.empty()) {
         Breadcrumbs.clear();
         Breadcrumbs.push_back(HomePos);
         return;
      }

      /* Erase loops when we return near an older pin (skipping the last two pins so we
       * don't collapse the segment we just walked):
       * - Within 0.14 m: smaller than a thin wall plus both robot radii (0.10 + 0.07 = 0.17 m),
       *   so no wall can be between us and that pin.
       * - Within 0.22 m with a clear +/-43 deg cone: inside the 0.235 m sensor horizon with
       *   nothing blocking the shortcut. */
      for (size_t k = 0; k + 2 < Breadcrumbs.size(); ++k) {
         const Real fDist = (Position - Breadcrumbs[k]).Length();
         const bool bCloseLoop = (fDist < 0.14);
         const bool bClearShortcut =
            (fDist <= 0.22) && IsSectorClearToward(Breadcrumbs[k], CRadians(0.75), 0.195);

         if (bCloseLoop || bClearShortcut) {
            Breadcrumbs.resize(k + 1);
            if (fDist >= 0.18) {
               Breadcrumbs.push_back(Position);
            }
            return;
         }
      }

      /* Also pop the trailing pin when retracing backwards toward the penultimate pin */
      if (Breadcrumbs.size() >= 2 &&
          (Position - Breadcrumbs[Breadcrumbs.size() - 2]).Length() < 0.16) {
         Breadcrumbs.pop_back();
         return;
      }

      if (!UsingHomeBreadcrumbs && (Position - Breadcrumbs.back()).Length() >= 0.18) {
         Breadcrumbs.push_back(Position);
      }
   }

   /****************************************/
   /****************************************/

   bool SBlackboard::IsCurrentTargetVisible() const noexcept {
      return (CurrentTargetIndex < Order.size()) &&
             (CurrentTargetIndex < NUM_LIGHTS) &&
             VisibleLights[CurrentTargetIndex].Visible;
   }

   const SVisibleLight& SBlackboard::GetCurrentVisibleLight() const noexcept {
      static const SVisibleLight sEmpty{};
      if (CurrentTargetIndex < NUM_LIGHTS) {
         return VisibleLights[CurrentTargetIndex];
      }
      return sEmpty;
   }

   bool SBlackboard::HasCurrentTargetMemory() const noexcept {
      if (CurrentTargetIndex >= Order.size() || CurrentTargetIndex >= NUM_LIGHTS) {
         return false;
      }
      const SLightMemory& sMem = RememberedLights[CurrentTargetIndex];
      return sMem.Seen && (Time >= sMem.CooldownUntil);
   }

   const CVector2& SBlackboard::GetCurrentRememberedLightPos() const noexcept {
      static const CVector2 cZero{};
      if (CurrentTargetIndex < NUM_LIGHTS) {
         return RememberedLights[CurrentTargetIndex].WorldPos;
      }
      return cZero;
   }

   /****************************************/
   /****************************************/

   Real SBlackboard::MinFrontDistance() const noexcept {
      return std::min(Rangefinders[0].Proximity, Rangefinders[7].Proximity);
   }

   Real SBlackboard::MinFrontDiagonalDistance() const noexcept {
      return std::min(Rangefinders[1].Proximity, Rangefinders[6].Proximity);
   }

   Real SBlackboard::MinAnyRangefinderDistance() const noexcept {
      Real fMin = Rangefinders[0].Proximity;
      for (size_t i = 1; i < NUM_RANGEFINDERS; ++i) {
         fMin = std::min(fMin, Rangefinders[i].Proximity);
      }
      return fMin;
   }

   bool SBlackboard::IsSectorClearToward(const CVector2& c_world_target,
                                         const CRadians& c_half_cone,
                                         Real f_min_clearance) const noexcept {
      const CVector2 cToTarget = c_world_target - Position;
      if (cToTarget.SquareLength() < 1e-8) {
         return true;
      }
      const CRadians cRelBearing = (cToTarget.Angle() - Heading).SignedNormalize();
      for (const SRangeReading& sSensor : Rangefinders) {
         const CRadians cDiff = NormalizedDifference(sSensor.Angle, cRelBearing);
         if (Abs(cDiff) <= c_half_cone && sSensor.Proximity < f_min_clearance) {
            return false;
         }
      }
      return true;
   }

   /****************************************/
   /****************************************/

   Real SBlackboard::DynamicLowThreshold() const noexcept {
      const Real fHoldAllowance = HoldingAtLight ? 2.0 : 0.0;
      /* Cap the breadcrumb reserve at 2.0 m (~36%) so a doorway detour around a dividing
       * wall is covered without forcing pointless early recharges above 36%. */
      const Real fTrailEquivDist = std::min(RemainingBreadcrumbLength() * 0.55, 2.0);
      const Real fEffectiveDist = std::max(DistToHome, fTrailEquivDist);
      return std::max(20.0, 13.0 + 11.5 * fEffectiveDist - fHoldAllowance);
   }

   Real SBlackboard::RemainingBreadcrumbLength() const noexcept {
      if (Breadcrumbs.empty()) {
         return DistToHome;
      }
      Real fLength = (Position - Breadcrumbs.back()).Length();
      for (size_t k = 1; k < Breadcrumbs.size(); ++k) {
         fLength += (Breadcrumbs[k] - Breadcrumbs[k - 1]).Length();
      }
      return fLength;
   }

   bool SBlackboard::ShouldTopUpBeforeKnownLight() const noexcept {
      if (CurrentTargetIndex >= Order.size() || CurrentTargetIndex >= NUM_LIGHTS) {
         return false;
      }
      /* Avoid topping up right after leaving a full charge or when battery is already healthy */
      if (HoldingAtLight || RechargingLatch || BatteryLevel >= 65.0) {
         return false;
      }
      if (Time - LastFullChargeTime < 45.0) {
         return false;
      }
      if (!RememberedLights[CurrentTargetIndex].Seen) {
         return false;
      }
      const CVector2& cLightPos = RememberedLights[CurrentTargetIndex].WorldPos;
      const Real fDistToLight = (Position - cLightPos).Length();
      if (DistToHome > 0.85 || DistToHome >= 0.5 * fDistToLight) {
         return false;
      }
      const Real fLightToHome = (cLightPos - HomePos).Length();
      const Real fPostVisitReserve = std::max(20.0, 13.0 + 11.5 * fLightToHome);
      const Real fLegRequirement = 9.0 * fDistToLight + 2.5 + fPostVisitReserve;
      return BatteryLevel < fLegRequirement;
   }

   /****************************************/
   /****************************************/

   EStatus CLeafControllerNode::Tick() {
      if (!m_bActive) {
         m_bActive = true;
         OnStart(m_sBlackboard);
      }
      const EStatus eStatus = OnStep(m_sBlackboard);
      m_sBlackboard.Command.LEDColor = m_cLEDColor;
      if (eStatus != EStatus::RUNNING) {
         m_bActive = false;
      }
      return eStatus;
   }

   void CLeafControllerNode::Halt() {
      if (m_bActive) {
         /* Keep Command intact in case a higher-priority leaf already wrote to it this step */
         const SActuatorCommand sSavedCommand = m_sBlackboard.Command;
         OnHalt(m_sBlackboard);
         m_sBlackboard.Command = sSavedCommand;
         m_bActive = false;
      }
   }

}
