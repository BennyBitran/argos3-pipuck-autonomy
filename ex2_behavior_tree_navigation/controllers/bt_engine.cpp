/*
 * Exercise 2 - Author: Benny Bitran
 */
#include "bt_engine.hpp"

namespace argos {

   EStatus CSequence::Tick() {
      while (m_unCurrent < m_vecChildren.size()) {
         const EStatus eStatus = m_vecChildren[m_unCurrent]->Tick();
         if (eStatus == EStatus::RUNNING) {
            return EStatus::RUNNING;
         }
         if (eStatus == EStatus::FAILURE) {
            m_unCurrent = 0;
            return EStatus::FAILURE;
         }
         ++m_unCurrent;
      }
      m_unCurrent = 0;
      return EStatus::SUCCESS;
   }

   void CSequence::Halt() {
      if (m_unCurrent < m_vecChildren.size()) {
         m_vecChildren[m_unCurrent]->Halt();
      }
      m_unCurrent = 0;
   }

   /****************************************/
   /****************************************/

   EStatus CFallback::Tick() {
      while (m_unCurrent < m_vecChildren.size()) {
         const EStatus eStatus = m_vecChildren[m_unCurrent]->Tick();
         if (eStatus == EStatus::RUNNING) {
            return EStatus::RUNNING;
         }
         if (eStatus == EStatus::SUCCESS) {
            m_unCurrent = 0;
            return EStatus::SUCCESS;
         }
         ++m_unCurrent;
      }
      m_unCurrent = 0;
      return EStatus::FAILURE;
   }

   void CFallback::Halt() {
      if (m_unCurrent < m_vecChildren.size()) {
         m_vecChildren[m_unCurrent]->Halt();
      }
      m_unCurrent = 0;
   }

   /****************************************/
   /****************************************/

   EStatus CReactiveFallback::Tick() {
      for (size_t i = 0; i < m_vecChildren.size(); ++i) {
         const EStatus eStatus = m_vecChildren[i]->Tick();
         if (eStatus == EStatus::FAILURE) {
            continue;
         }
         if (m_nRunning >= 0 && static_cast<size_t>(m_nRunning) > i) {
            m_vecChildren[static_cast<size_t>(m_nRunning)]->Halt();
         }
         m_nRunning = (eStatus == EStatus::RUNNING) ? static_cast<int>(i) : -1;
         return eStatus;
      }
      m_nRunning = -1;
      return EStatus::FAILURE;
   }

   void CReactiveFallback::Halt() {
      if (m_nRunning >= 0 && static_cast<size_t>(m_nRunning) < m_vecChildren.size()) {
         m_vecChildren[static_cast<size_t>(m_nRunning)]->Halt();
      }
      m_nRunning = -1;
   }

   /****************************************/
   /****************************************/

   EStatus CReactiveSequence::Tick() {
      for (size_t i = 0; i < m_vecChildren.size(); ++i) {
         const EStatus eStatus = m_vecChildren[i]->Tick();
         if (eStatus == EStatus::SUCCESS) {
            continue;
         }
         if (m_nRunning >= 0 && static_cast<size_t>(m_nRunning) > i) {
            m_vecChildren[static_cast<size_t>(m_nRunning)]->Halt();
         }
         m_nRunning = (eStatus == EStatus::RUNNING) ? static_cast<int>(i) : -1;
         return eStatus;
      }
      m_nRunning = -1;
      return EStatus::SUCCESS;
   }

   void CReactiveSequence::Halt() {
      if (m_nRunning >= 0 && static_cast<size_t>(m_nRunning) < m_vecChildren.size()) {
         m_vecChildren[static_cast<size_t>(m_nRunning)]->Halt();
      }
      m_nRunning = -1;
   }

   /****************************************/
   /****************************************/

   EStatus CInverter::Tick() {
      const EStatus eStatus = m_pcChild->Tick();
      if (eStatus == EStatus::SUCCESS) {
         return EStatus::FAILURE;
      }
      if (eStatus == EStatus::FAILURE) {
         return EStatus::SUCCESS;
      }
      return EStatus::RUNNING;
   }

   /****************************************/
   /****************************************/

   EStatus CForceFailure::Tick() {
      const EStatus eStatus = m_pcChild->Tick();
      return (eStatus == EStatus::RUNNING) ? EStatus::RUNNING : EStatus::FAILURE;
   }

   /****************************************/
   /****************************************/

   EStatus CRetryUntilSuccessful::Tick() {
      /* Allow at most one immediate retry in the same ControlStep() when a child
       * finishes with FAILURE. If the retry also fails right away, wait until the
       * next tick (keeping Command at its (0, 0, BLACK) default) instead of spinning. */
      for (UInt32 unIntraTickTries = 0; unIntraTickTries < 2; ++unIntraTickTries) {
         const EStatus eStatus = m_pcChild->Tick();
         if (eStatus == EStatus::RUNNING) {
            return EStatus::RUNNING;
         }
         if (eStatus == EStatus::SUCCESS) {
            m_unAttempts = 0;
            return EStatus::SUCCESS;
         }
         ++m_unAttempts;
         if (m_unAttempts >= m_unMaxAttempts) {
            m_unAttempts = 0;
            return EStatus::FAILURE;
         }
      }
      return EStatus::RUNNING;
   }

   void CRetryUntilSuccessful::Halt() {
      CDecoratorNode::Halt();
      m_unAttempts = 0;
   }

}
