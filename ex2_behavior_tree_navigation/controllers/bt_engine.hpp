/*
 * Exercise 2 - Author: Benny Bitran
 */
#ifndef EX2_BT_ENGINE_HPP
#define EX2_BT_ENGINE_HPP

#include <argos3/core/utility/datatypes/datatypes.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace argos {

   /* Return status of every Behavior Tree node tick */
   enum class EStatus {
      SUCCESS,
      FAILURE,
      RUNNING
   };

   /*
    * Base interface for all Behavior Tree nodes.
    */
   class CBTNode {

   public:

      explicit CBTNode(std::string str_name) :
         m_strName(std::move(str_name)) {}

      virtual ~CBTNode() = default;

      CBTNode(const CBTNode&) = delete;
      CBTNode& operator=(const CBTNode&) = delete;

      /* Advance this node by one simulation control step */
      virtual EStatus Tick() = 0;

      /* Abort an in-progress node and reset its internal execution state */
      virtual void Halt() {}

      const std::string& GetName() const noexcept {
         return m_strName;
      }

   private:

      std::string m_strName;
   };

   /*
    * Base class for composite control-flow nodes with ordered children.
    */
   class CCompositeNode : public CBTNode {

   public:

      using CBTNode::CBTNode;

      void AddChild(std::unique_ptr<CBTNode> pc_child) {
         m_vecChildren.push_back(std::move(pc_child));
      }

   protected:

      std::vector<std::unique_ptr<CBTNode>> m_vecChildren;
   };

   /*
    * Stateful Sequence: ticks children from m_unCurrent left-to-right.
    * Remembers the running child across ticks and resets on failure or completion.
    */
   class CSequence : public CCompositeNode {

   public:

      using CCompositeNode::CCompositeNode;

      EStatus Tick() override;
      void Halt() override;

   private:

      size_t m_unCurrent = 0;
   };

   /*
    * Stateful Fallback: ticks children from m_unCurrent left-to-right.
    * Remembers the running child across ticks and resets on success or when all fail.
    */
   class CFallback : public CCompositeNode {

   public:

      using CCompositeNode::CCompositeNode;

      EStatus Tick() override;
      void Halt() override;

   private:

      size_t m_unCurrent = 0;
   };

   /*
    * ReactiveFallback: checks children from index 0 on every tick.
    * Halts a running lower-priority child whenever an earlier child stops returning FAILURE.
    */
   class CReactiveFallback : public CCompositeNode {

   public:

      using CCompositeNode::CCompositeNode;

      EStatus Tick() override;
      void Halt() override;

   private:

      int m_nRunning = -1;
   };

   /*
    * ReactiveSequence: checks children from index 0 on every tick.
    * Halts a running later child right away if an earlier condition stops returning SUCCESS.
    */
   class CReactiveSequence : public CCompositeNode {

   public:

      using CCompositeNode::CCompositeNode;

      EStatus Tick() override;
      void Halt() override;

   private:

      int m_nRunning = -1;
   };

   /*
    * Base class for single-child decorator nodes.
    */
   class CDecoratorNode : public CBTNode {

   public:

      CDecoratorNode(std::string str_name, std::unique_ptr<CBTNode> pc_child) :
         CBTNode(std::move(str_name)),
         m_pcChild(std::move(pc_child)) {}

      void Halt() override {
         if (m_pcChild != nullptr) {
            m_pcChild->Halt();
         }
      }

   protected:

      std::unique_ptr<CBTNode> m_pcChild;
   };

   /*
    * Inverter: flips SUCCESS and FAILURE while leaving RUNNING unchanged.
    */
   class CInverter : public CDecoratorNode {

   public:

      using CDecoratorNode::CDecoratorNode;

      EStatus Tick() override;
   };

   /*
    * ForceFailure: returns RUNNING while child is RUNNING, and FAILURE once child finishes.
    */
   class CForceFailure : public CDecoratorNode {

   public:

      using CDecoratorNode::CDecoratorNode;

      EStatus Tick() override;
   };

   /*
    * RetryUntilSuccessful(N): retries its child on FAILURE, up to N attempts.
    * Limits immediate retries within a single tick so a fast failure cannot loop forever.
    */
   class CRetryUntilSuccessful : public CDecoratorNode {

   public:

      CRetryUntilSuccessful(std::string str_name,
                            UInt32 un_max_attempts,
                            std::unique_ptr<CBTNode> pc_child) :
         CDecoratorNode(std::move(str_name), std::move(pc_child)),
         m_unMaxAttempts(un_max_attempts) {}

      EStatus Tick() override;
      void Halt() override;

   private:

      UInt32 m_unMaxAttempts = 1;
      UInt32 m_unAttempts = 0;
   };

   /* Convenience variadic builder for composite nodes */
   template <typename TComposite, typename... TChildren>
   std::unique_ptr<TComposite> MakeComposite(std::string str_name, TChildren&&... pc_children) {
      auto pcNode = std::make_unique<TComposite>(std::move(str_name));
      (pcNode->AddChild(std::forward<TChildren>(pc_children)), ...);
      return pcNode;
   }

}

#endif
