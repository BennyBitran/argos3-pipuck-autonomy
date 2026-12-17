#ifndef EX1_NOISY_RANGEFINDERS_HPP
#define EX1_NOISY_RANGEFINDERS_HPP

/*
 * Exercise 1: the Pi-puck's rangefinders, with sensor noise. DO NOT MODIFY.
 *
 * The simulated rangefinders are perfect; real ones are not. Read the
 * rangefinders ONLY through this class. Every reading is the true distance
 * plus Gaussian noise with a standard deviation of 1 cm, just like
 * CarefulBot in Tutorial 3. The test setup uses its own copy of this file.
 *
 * Rangefinder labels (seen from above, the robot's front is up):
 *
 *            7   0
 *         6         1
 *        5           2
 *           4     3
 */

#include <argos3/core/utility/math/rng.h>
#include <argos3/plugins/robots/pi-puck/control_interface/ci_pipuck_rangefinders_sensor.h>
#include <algorithm>

namespace argos {

   class CNoisyRangefinders {

   public:

      /* The farthest a rangefinder can see, in meters (set in the .argos file) */
      static constexpr Real RANGE = 0.2;
      /* Standard deviation of the noise, in meters */
      static constexpr Real NOISE_STDDEV = 0.01;

      explicit CNoisyRangefinders(CCI_PiPuckRangefindersSensor* pc_sensor) :
         m_pcSensor(pc_sensor),
         m_pcRNG(CRandom::CreateRNG("argos")) {}

      /*
       * The distance seen by one rangefinder (label 0 to 7), in meters, with
       * noise. When nothing is in range it returns about RANGE.
       * Every call draws new noise, so read each sensor once per step.
       */
      Real Distance(UInt8 un_label) {
         Real fTrue = RANGE;
         m_pcSensor->Visit([&](const CCI_PiPuckRangefindersSensor::SInterface& s_sensor) {
            if (s_sensor.Label == un_label) fTrue = s_sensor.Proximity;
         });
         Real fNoisy = fTrue + m_pcRNG->Gaussian(NOISE_STDDEV);
         return std::clamp(fNoisy, 0.0, RANGE);
      }

   private:

      CCI_PiPuckRangefindersSensor* m_pcSensor;
      CRandom::CRNG* m_pcRNG;
   };
}

#endif
