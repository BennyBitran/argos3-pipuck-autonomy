/*
 * Exercise 2 - Author: Benny Bitran
 */
#ifndef EX2_LEAVES_HPP
#define EX2_LEAVES_HPP

#include "blackboard.hpp"

namespace argos {

   /* Context selector so obstacle-avoidance nodes evaluate the live objective of their branch */
   enum class EGoalContext {
      HOME,
      MISSION_TARGET
   };

   /****************************************/
   /* Condition Nodes (Pure const checks)  */
   /****************************************/

   class CNeedRecharge : public CConditionNode {
   public:
      CNeedRecharge(const SBlackboard& s_blackboard) :
         CConditionNode("NeedRecharge?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CIsAtCharger : public CConditionNode {
   public:
      CIsAtCharger(const SBlackboard& s_blackboard) :
         CConditionNode("IsAtCharger?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CAllLightsVisited : public CConditionNode {
   public:
      CAllLightsVisited(const SBlackboard& s_blackboard) :
         CConditionNode("AllLightsVisited?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CIsAtHome : public CConditionNode {
   public:
      CIsAtHome(const SBlackboard& s_blackboard) :
         CConditionNode("IsAtHome?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CIsAtTargetLight : public CConditionNode {
   public:
      CIsAtTargetLight(const SBlackboard& s_blackboard) :
         CConditionNode("IsAtTargetLight?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CIsTargetVisible : public CConditionNode {
   public:
      CIsTargetVisible(const SBlackboard& s_blackboard) :
         CConditionNode("IsTargetVisible?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CHasRememberedTargetPos : public CConditionNode {
   public:
      CHasRememberedTargetPos(const SBlackboard& s_blackboard) :
         CConditionNode("HasRememberedTargetPos?", s_blackboard) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   };

   class CIsObstacleBlocking : public CConditionNode {
   public:
      CIsObstacleBlocking(const SBlackboard& s_blackboard, EGoalContext e_context) :
         CConditionNode("IsObstacleBlocking?", s_blackboard),
         m_eContext(e_context) {}
   protected:
      bool Check(const SBlackboard& s_blackboard) const override;
   private:
      EGoalContext m_eContext;
   };

   /****************************************/
   /* Action Leaf Controllers              */
   /****************************************/

   /* Wall-following obstacle avoidance (LED: ORANGE) */
   class CAvoidObstacle : public CLeafControllerNode {
   public:
      CAvoidObstacle(SBlackboard& s_blackboard, EGoalContext e_context) :
         CLeafControllerNode("AvoidObstacle", s_blackboard, CColor::ORANGE),
         m_eContext(e_context) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;

   private:
      EGoalContext m_eContext;
      bool m_bWallOnRight = true;
      bool m_bLastSuccessWallOnRight = true;
      bool m_bHadSideWall = false;
      bool m_bFirstPD = true;
      CVector2 m_cEntryPos;
      Real m_fStartTime = 0.0;
      Real m_fLastSuccessTime = -100.0;
      Real m_fEntryGoalDist = 0.0;
      Real m_fPrevError = 0.0;
   };

   /* Shared implementation for driving back to HomePos (subclassed by GoToCharger & ReturnHome) */
   class CNavigateHomeBase : public CLeafControllerNode {
   public:
      CNavigateHomeBase(std::string str_name,
                        SBlackboard& s_blackboard,
                        const CColor& c_led_color,
                        bool b_latch_recharge) :
         CLeafControllerNode(std::move(str_name), s_blackboard, c_led_color),
         m_bLatchRecharge(b_latch_recharge) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;

   private:
      bool m_bLatchRecharge = false;
   };

   /* Low-battery trip back to the charger (LED: PURPLE) */
   class CGoToCharger : public CNavigateHomeBase {
   public:
      explicit CGoToCharger(SBlackboard& s_blackboard) :
         CNavigateHomeBase("GoToCharger", s_blackboard, CColor::PURPLE, true) {}
   };

   /* Final trip home after all lights are visited (LED: WHITE) */
   class CReturnHome : public CNavigateHomeBase {
   public:
      explicit CReturnHome(SBlackboard& s_blackboard) :
         CNavigateHomeBase("ReturnHome", s_blackboard, CColor::WHITE, false) {}
   };

   /* Wait stationary on the charger until battery is full (LED: YELLOW) */
   class CRechargeBattery : public CLeafControllerNode {
   public:
      explicit CRechargeBattery(SBlackboard& s_blackboard) :
         CLeafControllerNode("RechargeBattery", s_blackboard, CColor::YELLOW) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;
   };

   /* Drive toward the currently visible target light (LED: CYAN) */
   class CApproachLight : public CLeafControllerNode {
   public:
      explicit CApproachLight(SBlackboard& s_blackboard) :
         CLeafControllerNode("ApproachLight", s_blackboard, CColor::CYAN) {}

   protected:
      EStatus OnStep(SBlackboard& s_blackboard) override;
   };

   /* Drive toward the cached position of a light seen earlier (LED: MAGENTA) */
   class CGoToRememberedLight : public CLeafControllerNode {
   public:
      explicit CGoToRememberedLight(SBlackboard& s_blackboard) :
         CLeafControllerNode("GoToRememberedLight", s_blackboard, CColor::MAGENTA) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;

   private:
      Real m_fBestDist = 0.0;
      Real m_fLastProgressTime = 0.0;
   };

   /* Sweep across arena vantage points to find hidden lights (LED: Spring Green) */
   class CSweepSearch : public CLeafControllerNode {
   public:
      explicit CSweepSearch(SBlackboard& s_blackboard) :
         CLeafControllerNode("SweepSearch", s_blackboard, CColor(0, 230, 110)) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;

   private:
      CVector2 SelectOrAdvanceWaypoint(SBlackboard& s_blackboard, bool b_advance);

      CVector2 m_cCurrentWaypoint;
      Real m_fBestDist = 0.0;
      Real m_fLastProgressTime = 0.0;
   };

   /* Short walk toward open space to recover from a stall (LED: BROWN) */
   class CWanderUnstick : public CLeafControllerNode {
   public:
      explicit CWanderUnstick(SBlackboard& s_blackboard) :
         CLeafControllerNode("WanderUnstick", s_blackboard, CColor::BROWN) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;

   private:
      Real m_fStartTime = 0.0;
      CRadians m_cTargetHeading;
   };

   /* Stand still inside the target light ring for 2.5 s (LED: Hot Pink) */
   class CHoldAtLight : public CLeafControllerNode {
   public:
      explicit CHoldAtLight(SBlackboard& s_blackboard) :
         CLeafControllerNode("HoldAtLight", s_blackboard, CColor(255, 105, 180)) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;
      void OnHalt(SBlackboard& s_blackboard) override;

   private:
      UInt32 m_unStillTicks = 0;
   };

   /* Move to the next light in the order after a verified visit (LED: Gold) */
   class CAdvanceTarget : public CLeafControllerNode {
   public:
      explicit CAdvanceTarget(SBlackboard& s_blackboard) :
         CLeafControllerNode("AdvanceTarget", s_blackboard, CColor(255, 200, 100)) {}

   protected:
      EStatus OnStep(SBlackboard& s_blackboard) override;
   };

   /* Stand still on the home charger for 2.5 s at the end (LED: Teal) */
   class CHoldAtHome : public CLeafControllerNode {
   public:
      explicit CHoldAtHome(SBlackboard& s_blackboard) :
         CLeafControllerNode("HoldAtHome", s_blackboard, CColor(0, 160, 160)) {}

   protected:
      void OnStart(SBlackboard& s_blackboard) override;
      EStatus OnStep(SBlackboard& s_blackboard) override;

   private:
      UInt32 m_unStillTicks = 0;
   };

}

#endif
