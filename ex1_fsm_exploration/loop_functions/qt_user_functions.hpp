#ifndef EX1_QT_USER_FUNCTIONS_H
#define EX1_QT_USER_FUNCTIONS_H

#include <argos3/plugins/simulator/visualizations/qt-opengl/qtopengl_user_functions.h>

namespace argos {

   class CEx1LoopFunctions;

   /*
    * Draws, in the ARGoS window:
    *   - every cell the robot has visited, in green,
    *   - a red ring wherever the robot touched something.
    *
    * DO NOT MODIFY.
    */
   class CEx1QTUserFunctions : public CQTOpenGLUserFunctions {

   public:

      CEx1QTUserFunctions();

      void DrawInWorld() override;

   private:

      CEx1LoopFunctions& m_cLoopFunctions;
   };
}

#endif
