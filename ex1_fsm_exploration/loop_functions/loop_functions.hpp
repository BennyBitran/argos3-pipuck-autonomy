#ifndef EX1_LOOP_FUNCTIONS_H
#define EX1_LOOP_FUNCTIONS_H

#include <argos3/core/simulator/loop_functions.h>
#include <argos3/core/utility/math/vector3.h>
#include <vector>

namespace argos {

   class CPiPuckEntity;

   /*
    * The Exercise 1 referee. DO NOT MODIFY.
    *
    * At the start it puts the robot at a random free place, facing a random
    * direction (change random_seed in the .argos file for another one).
    *
    * Then, for 5 minutes of simulated time, it records:
    *   - which cells of the arena the robot visited. The arena is split into
    *     16 x 16 cells of 25 cm; a cell counts as visited when the center of
    *     the robot has been inside it. Cells under an obstacle don't count.
    *   - every time the robot touches a wall or an obstacle.
    *
    * At the end it prints the score:
    *   score = (percent of the free cells visited) - 5 x (number of touches)
    */
   class CEx1LoopFunctions : public CLoopFunctions {

   public:

      static const SInt32 GRID_SIZE = 16;

      void Init(TConfigurationNode& t_tree) override;
      void Reset() override;
      void PostStep() override;
      bool IsExperimentFinished() override;
      void PostExperiment() override;

      /* For drawing (see qt_user_functions.cpp) */
      bool IsFree(SInt32 n_col, SInt32 n_row) const { return m_bFree[n_col][n_row]; }
      bool IsVisited(SInt32 n_col, SInt32 n_row) const { return m_bVisited[n_col][n_row]; }
      const std::vector<CVector3>& GetTouches() const { return m_vecTouches; }
      static Real CellCenter(SInt32 n_index);
      static Real CellSize();

   private:

      void PlaceRobot();
      Real Coverage() const;

      CPiPuckEntity* m_pcRobot = nullptr;
      bool m_bFree[GRID_SIZE][GRID_SIZE] = {};
      bool m_bVisited[GRID_SIZE][GRID_SIZE] = {};
      bool m_bWasTouching = false;
      std::vector<CVector3> m_vecTouches;
   };
}

#endif
