#include "loop_functions.hpp"
#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/utility/logging/argos_log.h>
#include <argos3/core/utility/math/rng.h>
#include <argos3/plugins/robots/pi-puck/simulator/pipuck_entity.h>
#include <argos3/plugins/simulator/entities/box_entity.h>
#include <cmath>

namespace argos {

   /* The robot has this much simulated time, in seconds */
   static const Real TIME_LIMIT = 300.0;
   /* The arena: 4 m x 4 m, from (-2,-2) to (2,2) */
   static const Real ARENA_MIN = -2.0;
   static const Real ARENA_SIZE = 4.0;
   /* The random start keeps at least this far from walls and obstacles, in meters */
   static const Real START_CLEARANCE = 0.15;

   /****************************************/
   /****************************************/

   Real CEx1LoopFunctions::CellSize() {
      return ARENA_SIZE / GRID_SIZE;
   }

   Real CEx1LoopFunctions::CellCenter(SInt32 n_index) {
      return ARENA_MIN + (n_index + 0.5) * CellSize();
   }

   static SInt32 ToCell(Real f_coordinate) {
      SInt32 n = SInt32(std::floor((f_coordinate - ARENA_MIN) / CEx1LoopFunctions::CellSize()));
      return std::min(std::max(n, SInt32(0)), CEx1LoopFunctions::GRID_SIZE - 1);
   }

   /* Distance from a point to a box seen from above. All boxes are axis-aligned. */
   static Real DistanceToBox(Real f_x, Real f_y, CBoxEntity& c_box) {
      const CVector3& cCenter = c_box.GetEmbodiedEntity().GetOriginAnchor().Position;
      const CVector3& cSize = c_box.GetSize();
      Real fDX = std::max(Abs(f_x - cCenter.GetX()) - cSize.GetX() / 2, 0.0);
      Real fDY = std::max(Abs(f_y - cCenter.GetY()) - cSize.GetY() / 2, 0.0);
      return std::hypot(fDX, fDY);
   }

   /****************************************/
   /****************************************/

   void CEx1LoopFunctions::Init(TConfigurationNode& t_tree) {
      /* The robot: the first (and only) Pi-puck in the arena */
      CSpace::TMapPerType& tRobots = GetSpace().GetEntitiesByType("pipuck");
      m_pcRobot = any_cast<CPiPuckEntity*>(tRobots.begin()->second);
      /* A cell is free when its center is not under a box */
      CSpace::TMapPerType& tBoxes = GetSpace().GetEntitiesByType("box");
      for (SInt32 nCol = 0; nCol < GRID_SIZE; ++nCol) {
         for (SInt32 nRow = 0; nRow < GRID_SIZE; ++nRow) {
            m_bFree[nCol][nRow] = true;
            for (auto& tPair : tBoxes) {
               if (DistanceToBox(CellCenter(nCol), CellCenter(nRow), *any_cast<CBoxEntity*>(tPair.second)) == 0.0) {
                  m_bFree[nCol][nRow] = false;
               }
            }
         }
      }
      Reset();
   }

   /****************************************/
   /****************************************/

   void CEx1LoopFunctions::PlaceRobot() {
      CRandom::CRNG* pcRNG = CRandom::CreateRNG("argos");
      CSpace::TMapPerType& tBoxes = GetSpace().GetEntitiesByType("box");
      CRange<Real> cRange(ARENA_MIN + START_CLEARANCE, ARENA_MIN + ARENA_SIZE - START_CLEARANCE);
      for (UInt32 unTry = 0; unTry < 10000; ++unTry) {
         Real fX = pcRNG->Uniform(cRange), fY = pcRNG->Uniform(cRange);
         bool bClear = true;
         for (auto& tPair : tBoxes) {
            if (DistanceToBox(fX, fY, *any_cast<CBoxEntity*>(tPair.second)) < START_CLEARANCE) {
               bClear = false;
               break;
            }
         }
         if (!bClear) continue;
         CRadians cHeading = pcRNG->Uniform(CRadians::UNSIGNED_RANGE);
         CQuaternion cOrientation(cHeading, CVector3::Z);
         if (MoveEntity(m_pcRobot->GetEmbodiedEntity(), CVector3(fX, fY, 0), cOrientation)) return;
      }
      THROW_ARGOSEXCEPTION("Exercise 1 referee: could not find a free start position");
   }

   /****************************************/
   /****************************************/

   void CEx1LoopFunctions::Reset() {
      PlaceRobot();
      for (auto& tColumn : m_bVisited) for (bool& b : tColumn) b = false;
      m_bWasTouching = false;
      m_vecTouches.clear();
   }

   /****************************************/
   /****************************************/

   void CEx1LoopFunctions::PostStep() {
      const CVector3& cPosition = m_pcRobot->GetEmbodiedEntity().GetOriginAnchor().Position;
      /* Visited cells */
      m_bVisited[ToCell(cPosition.GetX())][ToCell(cPosition.GetY())] = true;
      /* Touches: count each new contact once, however long it lasts */
      bool bTouching = m_pcRobot->GetEmbodiedEntity().IsCollidingWithSomething();
      if (bTouching && !m_bWasTouching) {
         m_vecTouches.push_back(cPosition);
         Real fTime = GetSpace().GetSimulationClock() * CPhysicsEngine::GetSimulationClockTick();
         LOG << "[EX1] touched something after " << fTime << " s" << std::endl;
      }
      m_bWasTouching = bTouching;
   }

   /****************************************/
   /****************************************/

   bool CEx1LoopFunctions::IsExperimentFinished() {
      return GetSpace().GetSimulationClock() * CPhysicsEngine::GetSimulationClockTick() >= TIME_LIMIT;
   }

   /****************************************/
   /****************************************/

   Real CEx1LoopFunctions::Coverage() const {
      UInt32 unFree = 0, unVisited = 0;
      for (SInt32 nCol = 0; nCol < GRID_SIZE; ++nCol) {
         for (SInt32 nRow = 0; nRow < GRID_SIZE; ++nRow) {
            if (!m_bFree[nCol][nRow]) continue;
            ++unFree;
            if (m_bVisited[nCol][nRow]) ++unVisited;
         }
      }
      return 100.0 * unVisited / unFree;
   }

   /****************************************/
   /****************************************/

   void CEx1LoopFunctions::PostExperiment() {
      Real fTime = GetSpace().GetSimulationClock() * CPhysicsEngine::GetSimulationClockTick();
      Real fCoverage = Coverage();
      LOG << "[EX1] ---------------- result ----------------" << std::endl;
      LOG << "[EX1] time:            " << fTime << " s" << std::endl;
      LOG << "[EX1] free cells visited: " << fCoverage << " %" << std::endl;
      LOG << "[EX1] touches:         " << m_vecTouches.size() << std::endl;
      LOG.Flush();
   }

   /****************************************/
   /****************************************/

   REGISTER_LOOP_FUNCTIONS(CEx1LoopFunctions, "ex1_loop_functions");

}
