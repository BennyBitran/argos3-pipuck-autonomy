/*
 * Exercise 2 - Author: Benny Bitran
 */
#ifndef EX2_BLACKBOARD_HPP
#define EX2_BLACKBOARD_HPP

#include <argos3/core/utility/datatypes/color.h>
#include <argos3/core/utility/datatypes/datatypes.h>
#include <argos3/core/utility/math/angles.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/core/utility/math/vector2.h>
#include <argos3/plugins/robots/generic/control_interface/ci_colored_blob_omnidirectional_camera_sensor.h>
#include <argos3/plugins/robots/generic/control_interface/ci_positioning_sensor.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_rangefinders_sensor.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_system_sensor.h>

#include <array>
#include <string>
#include <vector>

#include "battery.hpp"
#include "bt_engine.hpp"
#include "light_order.hpp"

namespace argos {

   /* Single IR rangefinder reading normalized to meters and robot-frame radians */
   struct SRangeReading {
      Real Proximity = 0.20;
      Real MaxRange = 0.20;
      Real MountRadius = 0.035;
      CRadians Angle;
   };

   /* Current-step camera observation of one ordered light (distance in meters) */
   struct SVisibleLight {
      bool Visible = false;
      CRadians Angle;
      Real Distance = 0.0;
      CVector2 WorldPos;
   };

   /* Cached world-frame coordinates of a light seen at least once by the camera */
   struct SLightMemory {
      bool Seen = false;
      CVector2 WorldPos;
      UInt32 StallCount = 0;
      Real CooldownUntil = 0.0;
   };

   /* Wheel and LED command written by the active leaf controller on each step */
   struct SActuatorCommand {
      Real LeftWheel = 0.0;
      Real RightWheel = 0.0;
      CColor LEDColor = CColor::BLACK;
   };

   /*
    * Shared state passed down the tree: holds this step's sensor readings (in SI units)
    * along with mission progress that needs to survive branch interrupts (like recharging).
    */
   struct SBlackboard {
      static constexpr size_t NUM_RANGEFINDERS = 8;
      static constexpr size_t NUM_LIGHTS = 3;

      /* Mission configuration & RNG */
      std::vector<SLightInfo> Order;
      CRandom::CRNG* RNG = nullptr;

      /* Current-step sensor snapshot (meters, radians, seconds) */
      Real Time = 0.0;
      Real Dt = 0.1;
      CVector2 Position;
      CRadians Heading;
      Real MeasuredSpeed = 0.0;

      Real BatteryLevel = 100.0;
      CVector2 HomePos;
      Real DistToHome = 0.0;

      std::array<SRangeReading, NUM_RANGEFINDERS> Rangefinders{};
      std::array<SVisibleLight, NUM_LIGHTS> VisibleLights{};

      /* Persistent mission state */
      size_t CurrentTargetIndex = 0;
      std::array<SLightMemory, NUM_LIGHTS> RememberedLights{};
      std::vector<CVector2> Breadcrumbs;
      bool RechargingLatch = false;
      Real LastFullChargeTime = 0.0;
      bool HoldingAtLight = false;
      bool HomeLegActive = false;
      bool UsingHomeBreadcrumbs = false;
      UInt32 HomeLegStallCount = 0;
      Real HomeLegBestDist = 0.0;
      Real HomeLegBestTrail = 0.0;
      Real HomeLegStallEntryDist = 0.0;
      Real HomeLegStallTime = 0.0;
      CVector2 DesiredGoalPos;
      CVector2 ActiveSweepWaypoint;
      size_t SweepWaypointIndex = 0;
      size_t SweepPass = 0;
      bool SweepInitialized = false;

      /* Step output command */
      SActuatorCommand Command;

      /* Lifecycle helpers */
      void Init(const std::vector<SLightInfo>& vec_order, CRandom::CRNG* pc_rng);
      void Reset();
      void ResetStepCommand();
      void AdvanceSweepWaypoint(size_t un_pass0_count, size_t un_pass1_count) noexcept;

      void UpdateFromSensors(CCI_PositioningSensor* pc_positioning,
                             CCI_PiPuckSystemSensor* pc_system,
                             CCI_PiPuckRangefindersSensor* pc_rangefinders,
                             CCI_ColoredBlobOmnidirectionalCameraSensor* pc_camera,
                             const CBattery& c_battery);

      /* Read-only perception & battery queries */
      bool IsCurrentTargetVisible() const noexcept;
      const SVisibleLight& GetCurrentVisibleLight() const noexcept;
      bool HasCurrentTargetMemory() const noexcept;
      const CVector2& GetCurrentRememberedLightPos() const noexcept;

      Real MinFrontDistance() const noexcept;
      Real MinFrontDiagonalDistance() const noexcept;
      Real MinAnyRangefinderDistance() const noexcept;
      bool IsSectorClearToward(const CVector2& c_world_target,
                               const CRadians& c_half_cone,
                               Real f_min_clearance) const noexcept;

      Real DynamicLowThreshold() const noexcept;
      bool ShouldTopUpBeforeKnownLight() const noexcept;
      Real RemainingBreadcrumbLength() const noexcept;

   private:

      void UpdateBreadcrumbs();

      bool m_bPoseInitialized = false;
      CVector2 m_cPrevPosition;
      Real m_fPrevTime = 0.0;
   };

   /*
    * Read-only condition node. Uses a const SBlackboard reference so conditions
    * cannot modify robot commands or mission state.
    */
   class CConditionNode : public CBTNode {

   public:

      CConditionNode(std::string str_name, const SBlackboard& s_blackboard) :
         CBTNode(std::move(str_name)),
         m_sBlackboard(s_blackboard) {}

      EStatus Tick() final {
         return Check(m_sBlackboard) ? EStatus::SUCCESS : EStatus::FAILURE;
      }

   protected:

      virtual bool Check(const SBlackboard& s_blackboard) const = 0;

   private:

      const SBlackboard& m_sBlackboard;
   };

   /*
    * Base class for action leaves: runs OnStart() when first activated, OnStep()
    * on each tick, OnHalt() if interrupted, and sets the leaf's LED ring color.
    */
   class CLeafControllerNode : public CBTNode {

   public:

      CLeafControllerNode(std::string str_name,
                          SBlackboard& s_blackboard,
                          const CColor& c_led_color) :
         CBTNode(std::move(str_name)),
         m_sBlackboard(s_blackboard),
         m_cLEDColor(c_led_color) {}

      EStatus Tick() final;
      void Halt() final;

   protected:

      virtual void OnStart(SBlackboard& /*s_blackboard*/) {}
      virtual EStatus OnStep(SBlackboard& s_blackboard) = 0;
      /* Clean up leaf-local state when interrupted without overwriting s_blackboard.Command */
      virtual void OnHalt(SBlackboard& /*s_blackboard*/) {}

   private:

      SBlackboard& m_sBlackboard;
      CColor m_cLEDColor;
      bool m_bActive = false;
   };

}

#endif
