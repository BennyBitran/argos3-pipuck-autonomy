/*
 * Exercise 2 - Author: Benny Bitran
 */
#include "controller2.hpp"

#include "leaves.hpp"

namespace argos {

   void Controller2::Init(TConfigurationNode& t_tree) {
      m_pcWheels = GetActuator<CCI_PiPuckDifferentialDriveActuator>("pipuck_differential_drive");
      m_pcColoredLEDs = GetActuator<CCI_PiPuckColorLEDsActuator>("pipuck_leds");
      m_pcRangefinders = GetSensor<CCI_PiPuckRangefindersSensor>("pipuck_rangefinders");
      m_pcCamera = GetSensor<CCI_ColoredBlobOmnidirectionalCameraSensor>("colored_blob_omnidirectional_camera");
      m_pcPositioning = GetSensor<CCI_PositioningSensor>("positioning");
      m_pcSystem = GetSensor<CCI_PiPuckSystemSensor>("pipuck_system");
      m_pcCamera->Enable();
      m_vecOrder = ReadLightOrder(t_tree);

      m_sBlackboard.Init(m_vecOrder, CRandom::CreateRNG("argos"));
      BuildMissionTree();
   }

   void Controller2::ControlStep() {
      m_sBlackboard.UpdateFromSensors(m_pcPositioning, m_pcSystem, m_pcRangefinders, m_pcCamera, Battery());
      m_sBlackboard.ResetStepCommand();
      if (m_pcTreeRoot != nullptr) {
         m_pcTreeRoot->Tick();
      }
      m_pcWheels->SetLinearVelocity(m_sBlackboard.Command.LeftWheel, m_sBlackboard.Command.RightWheel);
      m_pcColoredLEDs->SetRingLEDs(m_sBlackboard.Command.LEDColor);
   }

   void Controller2::Reset() {
      if (m_pcTreeRoot != nullptr) {
         m_pcTreeRoot->Halt();
      }
      m_sBlackboard.Reset();
   }

   void Controller2::BuildMissionTree() {
      /* Helper that builds the obstacle-avoidance branch (wrapped in ForceFailure so
       * finishing a wall contour lets the enclosing fallback keep driving to the goal) */
      auto fnMakeAvoidBranch = [this](const std::string& str_label, EGoalContext e_ctx) {
         return std::make_unique<CForceFailure>(
            str_label,
            MakeComposite<CSequence>(
               str_label + "Seq",
               std::make_unique<CIsObstacleBlocking>(m_sBlackboard, e_ctx),
               std::make_unique<CAvoidObstacle>(m_sBlackboard, e_ctx)));
      };

      /* Highest-priority branch: return to charger and top up when battery is low */
      auto pcDriveToCharger = std::make_unique<CRetryUntilSuccessful>(
         "RetryDriveToCharger", 100,
         MakeComposite<CFallback>(
            "DriveToChargerOrUnstick",
            std::make_unique<CGoToCharger>(m_sBlackboard),
            std::make_unique<CForceFailure>(
               "ForceFailChargerUnstick",
               std::make_unique<CWanderUnstick>(m_sBlackboard))));

      auto pcSafeNavigateCharger = MakeComposite<CReactiveFallback>(
         "SafeNavigateToCharger",
         fnMakeAvoidBranch("AvoidOnChargerTrip", EGoalContext::HOME),
         std::move(pcDriveToCharger));

      auto pcEnsureAtCharger = MakeComposite<CFallback>(
         "EnsureAtCharger",
         std::make_unique<CIsAtCharger>(m_sBlackboard),
         std::move(pcSafeNavigateCharger));

      auto pcBatteryBranch = MakeComposite<CSequence>(
         "BatteryGuardAndRecharge",
         std::make_unique<CNeedRecharge>(m_sBlackboard),
         std::move(pcEnsureAtCharger),
         std::make_unique<CRechargeBattery>(m_sBlackboard));

      /* Final return-home branch once all three lights have been visited in order */
      auto pcDriveHome = std::make_unique<CRetryUntilSuccessful>(
         "RetryDriveHome", 100,
         MakeComposite<CFallback>(
            "DriveHomeOrUnstick",
            std::make_unique<CReturnHome>(m_sBlackboard),
            std::make_unique<CForceFailure>(
               "ForceFailHomeUnstick",
               std::make_unique<CWanderUnstick>(m_sBlackboard))));

      auto pcSafeNavigateHome = MakeComposite<CReactiveFallback>(
         "SafeNavigateHome",
         fnMakeAvoidBranch("AvoidOnHomeTrip", EGoalContext::HOME),
         std::move(pcDriveHome));

      auto pcEnsureAtHome = MakeComposite<CFallback>(
         "EnsureAtHome",
         std::make_unique<CIsAtHome>(m_sBlackboard),
         std::move(pcSafeNavigateHome));

      auto pcReturnHomeBranch = MakeComposite<CSequence>(
         "ReturnHomePhase",
         std::make_unique<CAllLightsVisited>(m_sBlackboard),
         std::move(pcEnsureAtHome),
         std::make_unique<CHoldAtHome>(m_sBlackboard));

      /* Main mission branch: find/approach the current target light, hold 2.5 s, and advance */
      auto pcTrackVisible = MakeComposite<CReactiveSequence>(
         "TrackVisibleTarget",
         std::make_unique<CIsTargetVisible>(m_sBlackboard),
         std::make_unique<CApproachLight>(m_sBlackboard));

      auto pcPursueRemembered = MakeComposite<CReactiveSequence>(
         "PursueRememberedTarget",
         std::make_unique<CHasRememberedTargetPos>(m_sBlackboard),
         std::make_unique<CRetryUntilSuccessful>(
            "RetryRememberedLight", 2,
            MakeComposite<CFallback>(
               "RememberedOrUnstick",
               std::make_unique<CGoToRememberedLight>(m_sBlackboard),
               std::make_unique<CForceFailure>(
                  "ForceFailRememberedUnstick",
                  std::make_unique<CWanderUnstick>(m_sBlackboard)))));

      auto pcSearchOccluded = std::make_unique<CRetryUntilSuccessful>(
         "RetrySearchOccluded", 100,
         MakeComposite<CFallback>(
            "SearchOccludedTarget",
            std::make_unique<CSweepSearch>(m_sBlackboard),
            std::make_unique<CForceFailure>(
               "ForceFailSearchUnstick",
               std::make_unique<CWanderUnstick>(m_sBlackboard))));

      auto pcAcquireAndApproach = MakeComposite<CReactiveFallback>(
         "AcquireAndApproachLight",
         fnMakeAvoidBranch("AvoidOnMission", EGoalContext::MISSION_TARGET),
         std::move(pcTrackVisible),
         std::move(pcPursueRemembered),
         std::move(pcSearchOccluded));

      auto pcEnsureAtTargetLight = MakeComposite<CFallback>(
         "EnsureAtTargetLight",
         std::make_unique<CIsAtTargetLight>(m_sBlackboard),
         std::move(pcAcquireAndApproach));

      auto pcVisitLightBranch = MakeComposite<CSequence>(
         "VisitNextLightPhase",
         std::make_unique<CInverter>(
            "NotAllLightsVisited",
            std::make_unique<CAllLightsVisited>(m_sBlackboard)),
         std::move(pcEnsureAtTargetLight),
         std::make_unique<CHoldAtLight>(m_sBlackboard),
         std::make_unique<CAdvanceTarget>(m_sBlackboard));

      m_pcTreeRoot = MakeComposite<CReactiveFallback>(
         "ExecutiveRoot",
         std::move(pcBatteryBranch),
         std::move(pcReturnHomeBranch),
         std::move(pcVisitLightBranch));
   }

   REGISTER_CONTROLLER(Controller2, "controller2");

}
