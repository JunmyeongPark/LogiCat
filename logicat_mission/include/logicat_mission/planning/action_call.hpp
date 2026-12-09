// One outstanding goal of one action, with the result rules of docs/state-machine-design.md 9.2.2:
//   - the server is not ready within `server_wait` seconds, or rejects the goal -> on_error
//   - SUCCEEDED or ABORTED                                                    -> on_done (caller reads the result)
//   - CANCELED although we did not cancel (someone else did)                    -> on_error
//   - results of a goal we cancelled or replaced are dropped (rule 2)
// All callbacks run in the node's executor; the module that owns the call must not block in them.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace logicat_mission
{

template<typename ActionT>
class ActionCall
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using Result = typename GoalHandle::WrappedResult;
  using Goal = typename ActionT::Goal;
  using FeedbackPtr = std::shared_ptr<const typename ActionT::Feedback>;
  using DoneFn = std::function<void(const Result &)>;
  using ErrorFn = std::function<void(const std::string &)>;
  using FeedbackFn = std::function<void(FeedbackPtr)>;

  ActionCall(rclcpp::Node & node, const std::string & name, double server_wait = 2.0)
  : node_(node), name_(name), server_wait_(server_wait)
  {
    client_ = rclcpp_action::create_client<ActionT>(&node_, name_);
  }

  const std::string & name() const {return name_;}
  bool active() const {return active_;}

  // Send a goal. A goal still running from an earlier send() is not cancelled, only forgotten (its result is
  // dropped); this is how a Nav2 goal is preempted with a new one. Call cancel() first to stop it instead.
  void send(const Goal & goal, DoneFn on_done, ErrorFn on_error, FeedbackFn on_feedback = nullptr)
  {
    const uint64_t s = ++seq_;
    active_ = true;
    handle_.reset();
    if (wait_timer_) {
      wait_timer_->cancel();
      wait_timer_.reset();
    }
    if (client_->action_server_is_ready()) {
      dispatch(s, goal, on_done, on_error, on_feedback);
      return;
    }
    const auto deadline = node_.now() + rclcpp::Duration::from_seconds(server_wait_);
    wait_timer_ = node_.create_wall_timer(
      std::chrono::milliseconds(100), [this, s, goal, on_done, on_error, on_feedback, deadline]() {
        if (s != seq_) {
          return;
        }
        if (client_->action_server_is_ready()) {
          wait_timer_->cancel();
          dispatch(s, goal, on_done, on_error, on_feedback);
        } else if (server_wait_ > 0.0 && node_.now() > deadline) {   // server_wait 0: wait as long as it takes
          wait_timer_->cancel();
          active_ = false;
          on_error("action server " + name_ + " not available");
        }
      });
  }

  // Stop the goal on the server and drop its result.
  void cancel()
  {
    ++seq_;
    active_ = false;
    if (wait_timer_) {
      wait_timer_->cancel();
      wait_timer_.reset();
    }
    if (handle_) {
      try {
        client_->async_cancel_goal(handle_);
      } catch (const std::exception &) {
        // the goal finished in the meantime
      }
      handle_.reset();
    }
  }

private:
  void dispatch(uint64_t s, const Goal & goal, DoneFn on_done, ErrorFn on_error, FeedbackFn on_feedback)
  {
    typename Client::SendGoalOptions opt;
    opt.goal_response_callback = [this, s, on_error](typename GoalHandle::SharedPtr h) {
        if (s != seq_) {
          if (h) {  // accepted after we cancelled or replaced it: stop it now
            try {
              client_->async_cancel_goal(h);
            } catch (const std::exception &) {
            }
          }
          return;
        }
        if (!h) {
          active_ = false;
          on_error("goal rejected by " + name_);
          return;
        }
        handle_ = h;
      };
    opt.result_callback = [this, s, on_done, on_error](const Result & r) {
        if (s != seq_) {
          return;
        }
        active_ = false;
        handle_.reset();
        switch (r.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
          case rclcpp_action::ResultCode::ABORTED:
            on_done(r);
            break;
          case rclcpp_action::ResultCode::CANCELED:
            on_error(name_ + " goal canceled by someone else");
            break;
          default:
            on_error(name_ + " returned an unknown result code");
        }
      };
    if (on_feedback) {
      opt.feedback_callback = [this, s, on_feedback](typename GoalHandle::SharedPtr, FeedbackPtr f) {
          if (s == seq_) {
            on_feedback(f);
          }
        };
    }
    client_->async_send_goal(goal, opt);
  }

  rclcpp::Node & node_;
  std::string name_;
  double server_wait_;
  typename Client::SharedPtr client_;
  typename GoalHandle::SharedPtr handle_;
  rclcpp::TimerBase::SharedPtr wait_timer_;
  uint64_t seq_{0};
  bool active_{false};
};

}  // namespace logicat_mission
