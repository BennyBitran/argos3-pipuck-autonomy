/* ID: <your ID here> */

#ifndef CONTROLLER1_HPP
#define CONTROLLER1_HPP

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_differential_drive_actuator.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_color_leds_actuator.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_rangefinders_sensor.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_system_sensor.h>
#include <array>
#include <memory>

/* The rangefinders with noise. Read the rangefinders only through this. */
#include "noisy_rangefinders.hpp"

namespace argos {

   class Controller1 : public CCI_Controller {

   public:

      /* The 5 FSM states.
       * LED colors: DRIVE_FORWARD=Green, TURN_LEFT=Yellow, TURN_RIGHT=Magenta,
       *             FOLLOW_WALL_LEFT=Cyan, FOLLOW_WALL_RIGHT=Orange */
      enum class EState {
         DRIVE_FORWARD,
         TURN_LEFT,
         TURN_RIGHT,
         FOLLOW_WALL_LEFT,
         FOLLOW_WALL_RIGHT
      };

      /* --- Tunable parameters (adjust here to experiment) --- */

      /* Sensor noise filter: how much to trust the new reading vs. the history.
       * Higher = reacts faster but noisier. Range: (0, 1] */
      static constexpr Real   FILTER_ALPHA    = 0.35f;

      /* Driving speed when exploring (m/s). Max is 0.154. */
      static constexpr Real   FORWARD_SPEED   = 0.15f;

      /* Rotation speed during a turn (m/s). Slower = smoother turns. */
      static constexpr Real   TURN_SPEED      = 0.08f;

      /* How close an obstacle must be before we react, per sensor group.
       * Front sensors see head-on threats so they get the highest threshold. */
      static constexpr Real   FRONT_THRESHOLD = 0.135f; /* sensors 0 (front-right), 7 (front-left) */
      static constexpr Real   DIAG_THRESHOLD  = 0.075f; /* sensors 1 (diag-right),  6 (diag-left)  */
      static constexpr Real   SIDE_THRESHOLD  = 0.045f; /* sensors 2 (side-right),  5 (side-left)  */

      /* How many ticks we must turn before we're allowed to check if the front is clear.
       * Prevents the robot from stopping while still parallel to a wall. */
      static constexpr UInt32 MIN_TURN_TICKS  = 6;

      /* Serpentine drift: speed reduction on one wheel and duration per side */
      static constexpr Real   DRIFT_DELTA     = 0.015f; /* m/s */
      static constexpr UInt32 DRIFT_TICKS     = 30;     /* 2.5 seconds (at 10 ticks/sec) */

      /* Wall following: target distance from wall, P-controller gain, and max following duration */
      static constexpr Real   WALL_TARGET_DIST  = 0.075f; /* meters */
      static constexpr Real   WALL_FOLLOW_KP    = 0.35f;  /* gentle steering gain to prevent swinging */
      static constexpr Real   MIN_WALL_SPEED    = 0.06f;  /* minimum speed of slowed wheel */
      static constexpr UInt32 WALL_FOLLOW_TICKS = 100;     /* 3.5 seconds, then break free */

      /* ------------------------------------------------------- */

      Controller1() {}

      virtual ~Controller1() {}

      void Init(TConfigurationNode& t_tree) override;

      void ControlStep() override;

   private:

      /* Actuators */
      CCI_PiPuckDifferentialDriveActuator* m_pcWheels     = nullptr;
      CCI_PiPuckColorLEDsActuator*         m_pcColoredLEDs = nullptr;

      /* Sensors */
      CCI_PiPuckRangefindersSensor* m_pcRangefinders = nullptr;
      CCI_PiPuckSystemSensor*       m_pcSystem       = nullptr;

      /* Noisy rangefinder wrapper (use this, not m_pcRangefinders directly) */
      std::unique_ptr<CNoisyRangefinders> m_pcNoisy;

      /* Random number generator */
      CRandom::CRNG* m_pcRNG = nullptr;

      /* Reads all 8 sensors and updates m_fDist with EMA filtering */
      void UpdateSensors();

      /* Switches state and immediately updates the LED ring color */
      void SetState(EState eNewState);

      /* Which mode the robot is currently in */
      EState m_eState = EState::DRIVE_FORWARD;

      /* Counts down the minimum ticks the robot must turn before it can go forward again */
      UInt32 m_unTurnTimer = 0;

      /* Counts down the remaining wall-follow ticks before breaking free to open exploration */
      UInt32 m_unWallTimer = 0;

      /* Serpentine drift timer and current side flag */
      UInt32 m_unDriftTimer = DRIFT_TICKS;
      bool   m_bDriftLeft   = true;

      /* Filtered distance readings for sensors 0-7 (meters) */
      std::array<Real, 8> m_fDist;
   };
}

#endif
