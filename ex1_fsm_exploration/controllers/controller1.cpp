/* ID: <your ID here> */

#include "controller1.hpp"
#include <algorithm>

namespace argos {

   /****************************************/
   /****************************************/

   void Controller1::Init(TConfigurationNode& t_tree) {
      /* point all actuators and sensors */
      m_pcWheels      = GetActuator<CCI_PiPuckDifferentialDriveActuator>("pipuck_differential_drive");
      m_pcColoredLEDs = GetActuator<CCI_PiPuckColorLEDsActuator>("pipuck_leds");
      m_pcSystem      = GetSensor<CCI_PiPuckSystemSensor>("pipuck_system");
      m_pcRangefinders = GetSensor<CCI_PiPuckRangefindersSensor>("pipuck_rangefinders");
      m_pcNoisy = std::make_unique<CNoisyRangefinders>(m_pcRangefinders);
      m_pcRNG   = CRandom::CreateRNG("argos");

      /* Assume all sensors start at max range so the robot drives forward */
      m_fDist.fill(CNoisyRangefinders::RANGE);

      /* Start by driving forward */
      SetState(EState::DRIVE_FORWARD);
   }

   /****************************************/
   /****************************************/

   /* Read all sensors and smooth out noise with an EMA.
    * formula: filtered = alpha * new_reading + (1 - alpha) * previous_filtered */
   void Controller1::UpdateSensors() {
      for (UInt8 i = 0; i < 8; ++i) {
         Real fRaw = m_pcNoisy->Distance(i);
         m_fDist[i] = FILTER_ALPHA * fRaw + (1.0f - FILTER_ALPHA) * m_fDist[i];
      }
   }

   /****************************************/
   /****************************************/

   /* Change state and update the LED to the matching color */
   void Controller1::SetState(EState eNewState) {
      m_eState = eNewState;
      switch (m_eState) {
         case EState::DRIVE_FORWARD:
            m_pcColoredLEDs->SetRingLEDs(CColor::GREEN);
            m_unDriftTimer = m_pcRNG->Uniform(CRange<UInt32>(DRIFT_TICKS - 10, DRIFT_TICKS + 10));
            break;
         case EState::TURN_LEFT:
            m_pcColoredLEDs->SetRingLEDs(CColor::YELLOW);
            break;
         case EState::TURN_RIGHT:
            m_pcColoredLEDs->SetRingLEDs(CColor::MAGENTA);
            break;
      }
   }

   void Controller1::ControlStep() {
      UpdateSensors();

      /* Named aliases for readability */
      Real fFrontL = m_fDist[7]; /* front-left  */
      Real fFrontR = m_fDist[0]; /* front-right */
      Real fDiagL  = m_fDist[6]; /* diagonal-left  */
      Real fDiagR  = m_fDist[1]; /* diagonal-right */
      Real fSideL  = m_fDist[5]; /* side-left  */
      Real fSideR  = m_fDist[2]; /* side-right */

      switch (m_eState) {
         case EState::DRIVE_FORWARD: {
            // check if there is an obstacle in front of the robot
            bool isObstacleAhead = (fFrontL < FRONT_THRESHOLD) ||
                                  (fFrontR < FRONT_THRESHOLD) ||
                                  (fDiagL  < DIAG_THRESHOLD)  ||
                                  (fDiagR  < DIAG_THRESHOLD)  ||
                                  (fSideL  < SIDE_THRESHOLD)  ||
                                  (fSideR  < SIDE_THRESHOLD);

            if (isObstacleAhead) {
               /* Pick turn direction: turn away from the closer side */
               Real fClosestLeft  = std::min({fFrontL, fDiagL, fSideL});
               Real fClosestRight = std::min({fFrontR, fDiagR, fSideR});
               m_unTurnTimer = MIN_TURN_TICKS;
               if (fClosestLeft < fClosestRight) {
                  SetState(EState::TURN_RIGHT); /* obstacle on left, turn right */
               } else {
                  SetState(EState::TURN_LEFT);  /* obstacle on right, turn left */
               }
            } else {
               /* S-like drift across open space */
               if (m_unDriftTimer > 0) {
                  --m_unDriftTimer;
               } else {
                  m_unDriftTimer = m_pcRNG->Uniform(CRange<UInt32>(DRIFT_TICKS - 10, DRIFT_TICKS + 10));
                  m_bDriftLeft   = !m_bDriftLeft;
               }

               Real fLeftWheel  = m_bDriftLeft ? (FORWARD_SPEED - DRIFT_DELTA) : FORWARD_SPEED;
               Real fRightWheel = m_bDriftLeft ? FORWARD_SPEED : (FORWARD_SPEED - DRIFT_DELTA);
               m_pcWheels->SetLinearVelocity(fLeftWheel, fRightWheel);
            }
            break;
         }

         case EState::TURN_LEFT: {
            m_pcWheels->SetLinearVelocity(-TURN_SPEED, TURN_SPEED);
            /* Burn down the minimum turn time first, then wait for a clear front */
            if (m_unTurnTimer > 0) {
               --m_unTurnTimer;
            } else if (fFrontL > FRONT_THRESHOLD && fFrontR > FRONT_THRESHOLD) {
               SetState(EState::DRIVE_FORWARD);
            }
            break;
         }

         case EState::TURN_RIGHT: {
            m_pcWheels->SetLinearVelocity(TURN_SPEED, -TURN_SPEED);
            if (m_unTurnTimer > 0) {
               --m_unTurnTimer;
            } else if (fFrontL > FRONT_THRESHOLD && fFrontR > FRONT_THRESHOLD) {
               SetState(EState::DRIVE_FORWARD);
            }
            break;
         }
      }
   }

   /****************************************/
   /****************************************/

   REGISTER_CONTROLLER(Controller1, "controller1");

}
