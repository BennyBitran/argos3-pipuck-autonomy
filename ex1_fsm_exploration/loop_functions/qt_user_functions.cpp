#include "qt_user_functions.hpp"
#include "loop_functions.hpp"
#include <argos3/core/simulator/simulator.h>

namespace argos {

   CEx1QTUserFunctions::CEx1QTUserFunctions() :
      m_cLoopFunctions(dynamic_cast<CEx1LoopFunctions&>(
         CSimulator::GetInstance().GetLoopFunctions())) {}

   /****************************************/
   /****************************************/

   void CEx1QTUserFunctions::DrawInWorld() {
      /* Visited cells, as squares slightly smaller than the cell */
      Real fHalf = CEx1LoopFunctions::CellSize() / 2 - 0.01;
      std::vector<CVector2> vecSquare = {
         CVector2(-fHalf, -fHalf), CVector2(fHalf, -fHalf), CVector2(fHalf, fHalf), CVector2(-fHalf, fHalf)
      };
      for (SInt32 nCol = 0; nCol < CEx1LoopFunctions::GRID_SIZE; ++nCol) {
         for (SInt32 nRow = 0; nRow < CEx1LoopFunctions::GRID_SIZE; ++nRow) {
            if (m_cLoopFunctions.IsFree(nCol, nRow) && m_cLoopFunctions.IsVisited(nCol, nRow)) {
               CVector3 cCenter(CEx1LoopFunctions::CellCenter(nCol), CEx1LoopFunctions::CellCenter(nRow), 0.005);
               DrawPolygon(cCenter, CQuaternion(), vecSquare, CColor(150, 230, 190), true);
            }
         }
      }
      /* Touches */
      for (CVector3 cTouch : m_cLoopFunctions.GetTouches()) {
         cTouch.SetZ(0.006);
         DrawCircle(cTouch, CQuaternion(), 0.06, CColor::RED, true);
      }
   }

   /****************************************/
   /****************************************/

   REGISTER_QTOPENGL_USER_FUNCTIONS(CEx1QTUserFunctions, "ex1_qt_user_functions")

}
